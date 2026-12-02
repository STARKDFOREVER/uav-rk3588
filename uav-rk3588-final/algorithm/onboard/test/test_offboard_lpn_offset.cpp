// 验证：飞控 LOCAL_POSITION_NED 零点与 HOME 不一致时（气压漂移导致地面 LPN.z=-6.04 m，
// 水平原点差约 0.93 m），发往 MAV_FRAME_LOCAL_NED 的目标必须平移到飞控局部系。
//
// 场景与实飞日志 20261127_120101_9d701ff3 对应：
//   地面  LPN.z = -6.04 m，relative_alt = 0
//   空中  LPN.z = -11.30 m，relative_alt = 5.26 m
// 期望：
//   1) 切入悬停时目标 z ≈ -11.30 m（等于当前 LPN.z），且锁存后不随时间下移；
//   2) KML 规定高度 5.0 m 时目标 z ≈ z_ground_lpn - 5.0 = -11.04 m，而不是 -5.0 m；
//   3) 水平同样带上 LPN 原点平移。

#include <onboard/offboard_pilot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace ego_onboard;
using namespace ego_mav;

namespace
{
  int g_failures = 0;
  void check(bool ok, const char *label, double got, double want)
  {
    std::printf("[%s] %s (got=%.4f want=%.4f)\n", ok ? "PASS" : "FAIL", label, got, want);
    if (!ok)
      ++g_failures;
  }

  // 模拟飞控发送侧（独占 seq 状态）。
  struct SimFcu
  {
    mavlink_status_t tx{};
    template <typename Pack>
    std::vector<uint8_t> frame(Pack pack)
    {
      mavlink_message_t msg{};
      pack(&tx, &msg);
      return encodeFrame(msg);
    }
  };

  // 规划器只输出一个固定目标（KML 规定高度的巡航点），用于检验发点换算。
  struct FixedTargetPlanner : PlannerIO
  {
    Eigen::Vector3d target = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    void setLeg(const Eigen::Vector3d &, const Eigen::Vector3d &end, bool) override { target = end; }
    void onPose(const ego_sensor::TimedPose &) override {}
    void onScanFrame(const ego_sensor::LidarFrame &) override {}
    bool step(double now, const Eigen::Vector3d &, ego_planner::QuadrotorCommand &cmd) override
    {
      cmd.position = target;
      cmd.velocity.setZero();
      cmd.acceleration.setZero();
      cmd.yaw = yaw;
      cmd.yaw_dot = 0.0;
      cmd.stamp = now;
      cmd.trajectory_flag = ego_planner::TRAJECTORY_STATUS_READY;
      return true;
    }
  };
} // namespace

int main()
{
  constexpr double kHomeLat = 22.5, kHomeLon = 113.9;
  constexpr double kGroundLpnZ = -6.04; // 地面时飞控 LPN.z（气压漂移）
  constexpr double kFlyUp = 5.26;       // 空中 relative_alt
  constexpr double kLpnDx = 0.60;       // LPN 水平原点相对 HOME 的北向偏移
  constexpr double kLpnDy = -0.93;      // LPN 水平原点相对 HOME 的东向偏移
  constexpr double kCruiseAlt = 5.0;    // KML 规定高度
  constexpr double kYawEnu = 1.2;       // 当前 ENU 偏航
  constexpr double kBootOffset = 20.0;
  const double meters_per_deg = GeoOrigin::kR * kPi / 180.0;
  const double cos_lat = std::cos(kHomeLat * kPi / 180.0);

  OffboardPilot pilot;
  OffboardPilot::Config cfg;
  cfg.cruise_alt_m = kCruiseAlt;
  cfg.gps_min_fix = 6;
  cfg.setpoint_hz = 20.0;
  pilot.setConfig(cfg);
  pilot.setInputReady(true);

  FixedTargetPlanner planner;
  pilot.setPlanner(&planner);

  // 航线：HOME + 10 m 东侧航点；start() 会补一个返航点。
  const double wp1_lon = kHomeLon + 10.0 / (meters_per_deg * cos_lat);
  pilot.start({{kHomeLat, kHomeLon, kCruiseAlt}, {kHomeLat, wp1_lon, kCruiseAlt}});

  SimFcu fcu;
  double up = 0.0;          // 相对地面的高度（内部 ENU z）
  uint8_t fix = 6;
  uint8_t mode = MODE_POS_HOLD;
  double t = 30.0;

  auto feed = [&](double now, const std::vector<uint8_t> &wire) {
    pilot.setReceiveTime(now);
    pilot.onMavlinkBytes(wire.data(), wire.size());
  };

  auto telemetry = [&](double now) {
    const uint32_t boot_ms = uint32_t(std::llround((now - kBootOffset) * 1000.0));
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_heartbeat_pack_status(1, 1, st, m, 2 /*QUADROTOR*/, 12, 192,
                                        uint32_t(mode) << 16, MAV_STATE_ACTIVE);
    }));
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      const float q[4] = {0.f, 0.f, 0.f, 0.f};
      mavlink_msg_home_position_pack_status(
          1, 1, st, m, int32_t(std::llround(kHomeLat * 1e7)), int32_t(std::llround(kHomeLon * 1e7)),
          0, 0, 0, 0, q, 0, 0, 0, 0);
    }));
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_gps_raw_int_pack_status(1, 1, st, m, 0, fix, 0, 0, 0, 9999, 9999, 0, 0,
                                          20, 0, 0, 0, 0, 0, 0);
    }));
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_global_position_int_pack_status(
          1, 1, st, m, boot_ms, int32_t(std::llround(kHomeLat * 1e7)),
          int32_t(std::llround(kHomeLon * 1e7)), 0, int32_t(std::llround(up * 1000.0)), 0, 0, 0, 0);
    }));
    // 飞控局部系：水平原点与 HOME 有固定差；z 随气压漂移以地面 -6.04 m 为基准。
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_local_position_ned_pack_status(
          1, 1, st, m, boot_ms, float(kLpnDx), float(kLpnDy), float(kGroundLpnZ - up), 0, 0, 0);
    }));
    feed(now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
      mavlink_msg_attitude_pack_status(1, 1, st, m, boot_ms, 0, 0,
                                       float(kPi * 0.5 - kYawEnu), 0, 0, 0);
    }));
  };

  Parser tx_parser;
  mavlink_set_position_target_local_ned_t last_sp{};
  bool have_sp = false;

  // 推进一拍：喂遥测 -> tick -> 回对时 -> 记录本拍发点。
  auto cycle = [&](double now) {
    telemetry(now);
    std::vector<std::vector<uint8_t>> tx;
    pilot.tick(now, tx);
    for (const auto &wire : tx)
    {
      for (uint8_t b : wire)
      {
        mavlink_message_t m;
        if (!tx_parser.push(b, m))
          continue;
        if (m.msgid == MAVLINK_MSG_ID_TIMESYNC)
        {
          mavlink_timesync_t ts;
          mavlink_msg_timesync_decode(&m, &ts);
          if (ts.tc1 == 0)
          {
            const int64_t tc1 = int64_t((now + 0.002 - kBootOffset) * 1e9);
            feed(now + 0.004, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
              mavlink_msg_timesync_pack_status(1, 1, st, out, tc1, ts.ts1, 0, 0);
            }));
          }
        }
        else if (m.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)
        {
          mavlink_msg_set_position_target_local_ned_decode(&m, &last_sp);
          have_sp = true;
        }
      }
    }
  };

  // ---- 阶段 1：地面等待，直到链路/对时就绪并进入 WAIT_OFFBOARD ----
  bool wait_ok = false;
  for (int i = 0; i < 60 && !wait_ok; ++i)
  {
    cycle(t);
    t += 0.1;
    wait_ok = pilot.phase() == Phase::WAIT_OFFBOARD && pilot.clockReady(t);
  }
  check(wait_ok, "pilot waits in WAIT_OFFBOARD with aligned clock", pilot.clockReady(t) ? 1 : 0, 1);
  check(pilot.localNedOffsetValid(), "LOCAL_POSITION_NED offset calibrated", pilot.localNedOffsetValid(), 1);
  check(std::abs(pilot.localNedOffset().z() - kGroundLpnZ) < 0.02,
        "z_off = z_ground_lpn", pilot.localNedOffset().z(), kGroundLpnZ);
  check(std::abs(pilot.localNedOffset().x() - kLpnDx) < 0.02 &&
            std::abs(pilot.localNedOffset().y() - kLpnDy) < 0.02,
        "horizontal offset calibrated", pilot.localNedOffset().head<2>().norm(),
        Eigen::Vector2d(kLpnDx, kLpnDy).norm());

  // ---- 阶段 2：起飞到 5.26 m，切入 Offboard，检查 KML 5.0 m 目标 ----
  up = kFlyUp;
  for (int i = 0; i < 5; ++i)
  {
    cycle(t);
    t += 0.1;
  }
  mode = MODE_OFFBOARD;
  cycle(t);
  t += 0.1;
  check(pilot.phase() == Phase::OFFBOARD_CRUISE, "FCU Offboard triggers immediate cruise", (int)pilot.phase(), 3);
  check(have_sp, "setpoint emitted on takeover", have_sp, 1);
  const double kKmlZ = kGroundLpnZ - kCruiseAlt; // -11.04
  check(std::abs(last_sp.z - kKmlZ) < 0.05, "KML 5.0 m -> z = z_ground_lpn - 5.0", last_sp.z, kKmlZ);
  check(std::abs(last_sp.z - (-kCruiseAlt)) > 5.0, "KML height is NOT sent as z = -5.0", last_sp.z, -kCruiseAlt);
  check(std::abs(last_sp.x - kLpnDx) < 0.05 && std::abs(last_sp.y - (10.0 + kLpnDy)) < 0.05,
        "KML waypoint translated into LPN horizontals", last_sp.y, 10.0 + kLpnDy);

  // ---- 阶段 3：GPS 丢失 -> 安全悬停，目标必须等于当前 LPN.z（不瞬间下坠） ----
  fix = 0;
  double hold_z = 1e9, hold_x = 0.0, hold_y = 0.0, hold_yaw = 0.0;
  bool got_hold = false;
  for (int i = 0; i < 15 && !got_hold; ++i)
  {
    cycle(t);
    t += 0.1;
    if (pilot.phase() == Phase::HOLD)
    {
      got_hold = true;
      hold_z = last_sp.z;
      hold_x = last_sp.x;
      hold_y = last_sp.y;
      hold_yaw = last_sp.yaw;
    }
  }
  const double kHoldZ = kGroundLpnZ - kFlyUp; // -11.30
  check(got_hold && pilot.holdReason() == HoldReason::GPS_LOST, "GPS loss enters HOLD", got_hold, 1);
  check(std::abs(hold_z - kHoldZ) < 0.05, "hold target z equals current LPN.z", hold_z, kHoldZ);
  check(std::abs(hold_x - kLpnDx) < 0.05 && std::abs(hold_y - kLpnDy) < 0.05,
        "hold target translated into LPN horizontals", hold_y, kLpnDy);
  check(std::abs(hold_yaw - (kPi * 0.5 - kYawEnu)) < 0.02, "hold yaw continuous (no jump)",
        hold_yaw, kPi * 0.5 - kYawEnu);

  // ---- 阶段 4：模拟机体继续下沉，锁存的悬停目标不得跟随下移 ----
  double max_dev = 0.0;
  for (int i = 0; i < 10; ++i)
  {
    up -= 0.02; // 机体下沉，LPN.z 与 relative_alt 同步变化
    cycle(t);
    t += 0.1;
    if (pilot.phase() == Phase::HOLD)
      max_dev = std::max(max_dev, std::abs(last_sp.z - hold_z));
  }
  check(max_dev < 0.005, "hold target latched (does not chase descent)", max_dev, 0.0);

  std::printf("test_offboard_lpn_offset: %d failures\n", g_failures);
  return g_failures ? 1 : 0;
}
