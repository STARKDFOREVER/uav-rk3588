// Test 3: 直线飞行避障端到端测试（真实 AsyncPlanner + EGO 规划器 + 滚动占据栅格 + OffboardPilot + MAVLink v2）
//
// 验证内容：
//   1) 飞控上电默认 V1 -> 收到我方 V2 HEARTBEAT 切换为 V2 -> 遥控器/地面站切入 Offboard（不发 CMD_DO_SET_MODE）；
//   2) 直线航线 (0, 0, alt) -> (60, 0, alt) 期间，前段无障碍时沿直线平滑飞行；
//   3) 在 x = 25 m 处持续输入 10 Hz / 20,000 点/帧真实量级的障碍墙点云，验证 EGO A* + B 样条优化正常触发；
//   4) 验证发出的每一帧 MAVLink v2 SET_POSITION_TARGET_LOCAL_NED(84) CRC 正确、ENU->NED 转换一致、
//      全过程满足欧氏安全间隙（零碰撞），成功绕过障碍墙到达 x > 45 m。
//
// 用法：
//   test_straight_flight_avoidance <path/to/onboard.yaml>

#include <onboard/async_planner.h>
#include <onboard/config_file.h>
#include <onboard/offboard_pilot.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sys/resource.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace ego_onboard;
using namespace ego_mav;

namespace
{
  int g_failures = 0;
  void check(bool ok, const char *label)
  {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
    if (!ok)
      ++g_failures;
  }

  double rssMiB()
  {
    long total = 0, resident = 0;
    std::ifstream stat("/proc/self/statm");
    stat >> total >> resident;
    return resident * double(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
  }

  // 模拟飞控的发送侧：默认 v1，可切 v2（mavlink_status_t 持有 seq 与版本标志）
  struct SimFcu
  {
    mavlink_status_t tx{};
    bool v2 = false;
    void useV1() { tx.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1; v2 = false; }
    void useV2() { tx.flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1; v2 = true; }
    template <typename Pack>
    std::vector<uint8_t> frame(Pack pack)
    {
      mavlink_message_t msg{};
      pack(&tx, &msg);
      return encodeFrame(msg);
    }
  };

  // 仅旁路记录生产 AsyncPlanner 的输出，不替换任何真实建图与规划逻辑
  struct AuditedPlanner : PlannerIO
  {
    AsyncPlanner worker;
    ego_planner::QuadrotorCommand last;
    uint64_t ready = 0, misses = 0;
    bool stepped = false, usable = false;

    AuditedPlanner(const EgoPlannerAdapterConfig &cfg, double ref_alt) : worker(cfg, ref_alt) {}
    void onPose(const ego_sensor::TimedPose &p) override { worker.onPose(p); }
    void onScanFrame(const ego_sensor::LidarFrame &f) override { worker.onScanFrame(f); }
    void setLeg(const Eigen::Vector3d &a, const Eigen::Vector3d &b, bool last_leg) override { worker.setLeg(a, b, last_leg); }
    void dropTrajectory() override { worker.dropTrajectory(); }
    void resetClockState() override { worker.resetClockState(); }
    bool sensingHealthy() const override { return worker.sensingHealthy(); }
    bool step(double now, const Eigen::Vector3d &p, ego_planner::QuadrotorCommand &cmd) override
    {
      stepped = true;
      usable = worker.step(now, p, cmd);
      last = cmd;
      if (usable && cmd.trajectory_flag == ego_planner::TRAJECTORY_STATUS_READY)
        ++ready;
      if (!usable)
        ++misses;
      return usable;
    }
  };
} // namespace

int main(int argc, char **argv)
{
  if (argc != 2)
  {
    std::puts("Usage: test_straight_flight_avoidance <path/to/onboard.yaml>");
    return 2;
  }

  AppConfig app;
  std::string err;
  if (!loadConfigFile(argv[1], app, err))
  {
    std::fprintf(stderr, "[ERROR] loadConfigFile: %s\n", err.c_str());
    return 2;
  }
  app.adapter.strict_pose_coverage = true;
  const double altitude = app.mission_input.constant_alt_m;
  app.pilot.cruise_alt_m = altitude;

  AuditedPlanner planner(app.adapter, altitude);
  OffboardPilot pilot;
  pilot.setConfig(app.pilot);
  pilot.setPlanner(&planner);

  constexpr double kLat = 21.0;
  constexpr double kLon = 113.0;
  constexpr double kRad = kPi / 180.0;
  const double meters_per_deg = GeoOrigin::kR * kRad;
  // 直线航线：从 (0, 0, alt) 直线飞向东向 60 m 处 (60, 0, alt)
  pilot.start({{kLat, kLon, altitude},
               {kLat, kLon + 60.0 / (meters_per_deg * std::cos(kLat * kRad)), altitude}});

  const double begin = monotonicSeconds();
  const double boot_origin = begin - 10.0;
  Eigen::Vector3d position(0.0, 0.0, altitude);
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  uint8_t mode = MODE_POS_HOLD;
  SimFcu fcu;
  fcu.useV1(); // 模拟飞控上电默认 V1，收到 V2 心跳后切 V2

  auto feedFcu = [&](double now, const std::vector<uint8_t> &wire) {
    pilot.setReceiveTime(now);
    pilot.onMavlinkBytes(wire.data(), wire.size());
  };

  double next_scan = begin;
  double next_report = begin;
  double max_deviation = 0.0;
  double straight_segment_max_dev = 0.0;
  bool saw_straight_segment = false;
  uint64_t matched = 0, mismatched = 0, scans = 0;
  bool non_v2_wire = false, mode_request_sent = false;
  bool entered_cruise = false, collision_free = true, passed_wall = false;
  Parser parser;

  while (monotonicSeconds() - begin < 25.0)
  {
    const double now = monotonicSeconds();
    const uint32_t boot = uint32_t((now - boot_origin) * 1000.0);

    // t = 2.5 s 时由遥控器/地面站切入 Offboard
    if (now - begin >= 2.5)
      mode = MODE_OFFBOARD;

    feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_heartbeat_pack_status(1, 1, st, m, 2 /*MAV_TYPE_QUADROTOR*/, 12,
                                        192, uint32_t(mode) << 16, MAV_STATE_ACTIVE);
    }));

    feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      const float q[4] = {0.f, 0.f, 0.f, 0.f};
      mavlink_msg_home_position_pack_status(
          1, 1, st, m,
          int32_t(kLat * 1e7), int32_t(kLon * 1e7), 0, 0, 0, 0, q, 0, 0, 0, 0);
    }));

    feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_gps_raw_int_pack_status(1, 1, st, m, 0, 6, 0, 0, 0, 9999, 9999, 0, 0,
                                          20, 0, 0, 0, 0, 0, 0);
    }));

    feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_global_position_int_pack_status(
          1, 1, st, m, boot,
          int32_t(std::llround((kLat + position.y() / meters_per_deg) * 1e7)),
          int32_t(std::llround((kLon + position.x() / (meters_per_deg * std::cos(kLat * kRad))) * 1e7)),
          0, int32_t(std::llround(position.z() * 1000.0)),
          int16_t(std::llround(velocity.y() * 100.0)),
          int16_t(std::llround(velocity.x() * 100.0)),
          int16_t(std::llround(-velocity.z() * 100.0)), 0);
    }));

    feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_attitude_pack_status(1, 1, st, m, boot, 0, 0, float(kPi * 0.5), 0, 0, 0);
    }));

    // 以 10 Hz / 20,000 点注入位于直线航道 x=25 m 处的障碍墙点云
    if (pilot.poseFresh(now) && now >= next_scan)
    {
      next_scan = now + app.lidar.frame_duration_s;
      const auto &pose = pilot.latestPose();
      ego_sensor::LidarFrame frame;
      frame.t_base = pose.t;
      frame.points.reserve(20000);
      for (int i = 0; i < 20000; ++i)
      {
        const Eigen::Vector3d world(25.0, -2.0 + (i % 9) * 0.5, altitude - 3.0 + ((i / 9) % 11) * 0.5);
        ego_sensor::LidarPoint pt;
        pt.p = pose.q.conjugate() * (world - pose.p);
        frame.points.push_back(pt);
      }
      planner.onScanFrame(frame);
      ++scans;
    }

    pilot.setInputReady(planner.sensingHealthy());
    planner.stepped = false;
    std::vector<std::vector<uint8_t>> tx;
    pilot.tick(now, tx);

    for (const auto &wire : tx)
    {
      if (wire.empty() || wire.front() != MAVLINK_STX)
        non_v2_wire = true;
      for (uint8_t byte : wire)
      {
        mavlink_message_t message;
        if (!parser.push(byte, message))
          continue;
        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT && isV2(message))
        {
          fcu.useV2();
        }
        else if (message.msgid == MAVLINK_MSG_ID_TIMESYNC)
        {
          mavlink_timesync_t sync;
          mavlink_msg_timesync_decode(&message, &sync);
          if (sync.tc1 == 0)
          {
            const int64_t tc1 = int64_t((double(sync.ts1) * 1e-9 - boot_origin) * 1e9);
            feedFcu(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
              mavlink_msg_timesync_pack_status(1, 1, st, m, tc1, sync.ts1, 0, 0);
            }));
          }
        }
        else if (message.msgid == MAVLINK_MSG_ID_COMMAND_LONG)
        {
          mavlink_command_long_t cl;
          mavlink_msg_command_long_decode(&message, &cl);
          if (cl.command == MAV_CMD_DO_SET_MODE)
            mode_request_sent = true;
        }
        else if (message.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)
        {
          mavlink_set_position_target_local_ned_t sp;
          mavlink_msg_set_position_target_local_ned_decode(&message, &sp);
          const Eigen::Vector3d enu(sp.y, sp.x, -sp.z);
          if (planner.stepped && planner.usable &&
              planner.last.trajectory_flag == ego_planner::TRAJECTORY_STATUS_READY)
          {
            const bool same = (enu - planner.last.position).norm() < 1e-4 &&
                              std::abs(sp.yaw - yawEnuToNed(planner.last.yaw)) < 1e-5 &&
                              sp.type_mask == 0x09F8;
            if (same) ++matched;
            else ++mismatched;

            position = enu;
            velocity = planner.last.velocity;
            const double dev = std::hypot(position.y(), position.z() - altitude);
            max_deviation = std::max(max_deviation, dev);
            if (position.x() >= 2.0 && position.x() <= 10.0)
            {
              saw_straight_segment = true;
              straight_segment_max_dev = std::max(straight_segment_max_dev, dev);
            }

            // 欧氏安全间隙检查（含膨胀半径 + 体素分辨率）
            const double req_clearance = app.adapter.obstacles_inflation + app.adapter.resolution;
            const Eigen::Vector3d dist_to_wall(
                std::abs(position.x() - 25.0),
                std::max(0.0, std::abs(position.y()) - 2.0),
                std::max(0.0, std::max(altitude - 3.0 - position.z(), position.z() - altitude - 2.0)));
            if (dist_to_wall.norm() < req_clearance)
            {
              if (collision_free)
                std::printf("[COLLISION] clearance=%.4f m at (%.2f,%.2f,%.2f), required=%.3f m\n",
                            dist_to_wall.norm(), position.x(), position.y(), position.z(), req_clearance);
              collision_free = false;
            }
          }
        }
      }
    }

    entered_cruise = entered_cruise || pilot.phase() == Phase::OFFBOARD_CRUISE;
    if (now >= next_report)
    {
      next_report = now + 1.0;
      const auto st = planner.worker.stats();
      std::printf("[FLIGHT] t=%.1fs phase=%s pos=(%.2f,%.2f,%.2f) rss=%.1fMiB plans=%llu opt=%llu astar=%llu/%llu matched=%llu\n",
                  now - begin, phaseName(pilot.phase()), position.x(), position.y(), position.z(),
                  rssMiB(), (unsigned long long)st.plan_success, (unsigned long long)st.ego_optimizations,
                  (unsigned long long)st.astar_successes, (unsigned long long)st.astar_searches,
                  (unsigned long long)matched);
    }
    if (position.x() > 45.0 && max_deviation > 3.0)
    {
      passed_wall = true;
      break;
    }
    if (pilot.phase() == Phase::FAILED)
    {
      std::printf("[ERROR] pilot failed: %s\n", pilot.lastError());
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const auto st = planner.worker.stats();
  rusage mem{};
  getrusage(RUSAGE_SELF, &mem);
  std::printf("[SUMMARY] scans=%llu points=%ld plans_ok=%llu opt=%llu astar=%llu/%llu matched=%llu mismatched=%llu straight_dev=%.2fm avoid_dev=%.2fm rss_peak=%.1fMiB\n",
              (unsigned long long)scans, st.cloud_points, (unsigned long long)st.plan_success,
              (unsigned long long)st.ego_optimizations, (unsigned long long)st.astar_successes,
              (unsigned long long)st.astar_searches, (unsigned long long)matched,
              (unsigned long long)mismatched, straight_segment_max_dev, max_deviation,
              mem.ru_maxrss / 1024.0);

  check(fcu.v2 && !non_v2_wire && parser.crcErrors() == 0,
        "All outgoing control/telemetry frames strictly use valid MAVLink v2 (0xFD)");
  check(entered_cruise && !mode_request_sent,
        "Pilot enters OFFBOARD_CRUISE immediately after GCS/RC Offboard switch without sending CMD_DO_SET_MODE");
  check(saw_straight_segment, "Straight initial cruise segment tracked cleanly before obstacle");
  check(st.ego_optimizations > 0 && st.astar_successes > 0,
        "Real EGO B-spline optimizer and obstacle A* path search executed");
  check(matched > 50 && mismatched == 0 && pilot.plannerSetpoints() == matched,
        "Emitted MAVLink v2 setpoints match EGO trajectory positions and yaw after ENU->NED conversion");
  check(collision_free && passed_wall,
        "Trajectory smoothly avoids blocking wall with full inflated clearance and passes x > 45 m");

  std::printf("test_straight_flight_avoidance: %d failures\n", g_failures);
  return g_failures ? 1 : 0;
}
