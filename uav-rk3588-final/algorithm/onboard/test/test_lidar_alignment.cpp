// Test 1: 检测雷达点云能否对齐（时间轴统一 + 逐点运动去畸变 + FLU/ENU 坐标对齐 + 地图落点验证）
//
// 支持两种运行方式：
//   1) 离线自测（默认，接入 ctest，无需硬件）：
//        test_lidar_alignment [--config <onboard.yaml>]
//   2) 实机联调（连接真实飞控串口与 Mid-360S 雷达，只观察不下发控制指令）：
//        test_lidar_alignment --live --serial <dev> --config <onboard.yaml>
//                             --livox-config <mid360s.json> --lidar-ip <ip>
//                             [--baud 921600] [--duration 15]

#include <onboard/async_planner.h>
#include <onboard/config_file.h>
#include <onboard/ego_planner_adapter.h>
#include <onboard/livox_source.h>
#include <onboard/offboard_pilot.h>
#include <onboard/time_alignment.h>
#include <sensor/scan_assembler.h>
#include "serial_port.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace ego_onboard;
using namespace ego_mav;
using namespace ego_sensor;

namespace
{
  volatile std::sig_atomic_t g_stopped = 0;
  void onSignal(int) { g_stopped = 1; }

  int g_failures = 0;
  void check(bool ok, const char *label)
  {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
    if (!ok)
      ++g_failures;
  }

  void feedFrame(OffboardPilot &pilot, double now, const std::vector<uint8_t> &wire)
  {
    pilot.setReceiveTime(now);
    pilot.onMavlinkBytes(wire.data(), wire.size());
  }

  // 模拟飞控的 MAVLink v2 发送侧（独占 seq 状态）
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

  int runOffline(const std::string &config_path)
  {
    AppConfig app;
    if (!config_path.empty())
    {
      std::string err;
      if (!loadConfigFile(config_path, app, err))
      {
        std::fprintf(stderr, "[ERROR] failed to load config %s: %s\n", config_path.c_str(), err.c_str());
        return 2;
      }
    }
    app.adapter.strict_pose_coverage = true;

    // 1. 验证 PTP EpochBridge（Unix epoch -> 单调时钟 & 跳变检测）
    EpochBridge epoch;
    check(epoch.sample(100.0, 1760000100.0), "EpochBridge initializes Unix->monotonic mapping");
    check(std::abs(epoch.toMonotonic(1760000101.25) - 101.25) < 1e-9,
          "EpochBridge maps PTP Unix timestamp accurately onto host monotonic axis");
    check(!epoch.sample(101.25, 1760000102.0), "EpochBridge detects >5 ms host wall-clock step");

    // 2. 验证 MAVLink v2 TIMESYNC（含末尾零截断）对时 + 飞控位姿入队
    OffboardPilot pilot;
    OffboardPilot::Config pcfg = app.pilot;
    pcfg.pose_timeout_s = 0.25;
    pcfg.position_extrapolation_s = 0.25;
    pilot.setConfig(pcfg);
    pilot.startObserving();

    EgoPlannerAdapter adapter;
    adapter.init(app.adapter);
    adapter.prepareMap(5.0);
    pilot.setPlanner(&adapter);

    constexpr double kBootOffset = 40.0; // host_mono = fcu_boot + 40.0
    SimFcu fcu;
    for (int i = 0; i < 10; ++i)
    {
      const double sent = 100.0 + i * 0.21;
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(sent, tx);
      Parser p;
      mavlink_message_t m;
      for (const auto &wire : tx)
      {
        for (uint8_t b : wire)
        {
          if (p.push(b, m) && m.msgid == MAVLINK_MSG_ID_TIMESYNC)
          {
            mavlink_timesync_t req;
            mavlink_msg_timesync_decode(&m, &req);
            if (req.tc1 == 0)
            {
              const int64_t tc1 = int64_t((sent + 0.002 - kBootOffset) * 1e9);
              feedFrame(pilot, sent + 0.004, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_timesync_pack_status(1, 1, st, out, tc1, req.ts1, 0, 0);
              }));
            }
          }
        }
      }
    }
    check(pilot.clockReady(102.0), "MAVLink v2 TIMESYNC converges and maps FCU boot clock to monotonic axis");
    check(std::abs(pilot.timeAlignment().hostTime(62.0) - 102.0) < 1e-4,
          "FCU boot time -> host monotonic time error is sub-millisecond");

    // 3. 构造高速运动 + 旋转下的 100 ms Mid-360S 点云帧，验证逐点去畸变与世界系对齐精度
    constexpr double kHomeLat = 22.5000000;
    constexpr double kHomeLon = 113.9000000;
    constexpr double kRad = kPi / 180.0;
    const double meters_per_deg = GeoOrigin::kR * kRad;

    feedFrame(pilot, 102.0, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
      const float q[4] = {0.f, 0.f, 0.f, 0.f};
      mavlink_msg_home_position_pack_status(
          1, 1, st, out,
          int32_t(std::llround(kHomeLat * 1e7)), int32_t(std::llround(kHomeLon * 1e7)), 0,
          0, 0, 0, q, 0, 0, 0, 0);
    }));

    // 无人机以 v_enu = (4.0, 2.0, 0.5) m/s 飞行，同时以 0.5 rad/s 偏航旋转
    const Eigen::Vector3d p0(0.0, 0.0, 5.0);
    const Eigen::Vector3d v_enu(4.0, 2.0, 0.5);
    const double yaw0_enu = 0.2;
    const double yaw_rate_enu = 0.5;
    const double t_scan_start = 102.10;
    const double scan_dur = 0.10;

    auto truePoseAt = [&](double t, Eigen::Vector3d &p, Eigen::Quaterniond &q, double &yaw_ned) {
      const double dt = t - t_scan_start;
      p = p0 + v_enu * dt;
      const double yaw_enu = yaw0_enu + yaw_rate_enu * dt;
      yaw_ned = yawEnuToNed(yaw_enu);
      q = attitudeNedToEnuBody(0.0, 0.0, yaw_ned);
    };

    // 按 50 Hz GLOBAL_POSITION_INT + 100 Hz ATTITUDE 喂入 [102.06, 102.24] 区间的位姿流
    for (int step = 0; step <= 18; ++step)
    {
      const double t_host = 102.06 + step * 0.01;
      const double t_boot = t_host - kBootOffset;
      const uint32_t boot_ms = uint32_t(std::llround(t_boot * 1000.0));
      Eigen::Vector3d p;
      Eigen::Quaterniond q;
      double yaw_ned = 0.0;
      truePoseAt(t_host, p, q, yaw_ned);

      if (step % 2 == 0)
      {
        const Eigen::Vector3d v_ned = enuToNed(v_enu);
        feedFrame(pilot, t_host + 0.002, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
          mavlink_msg_global_position_int_pack_status(
              1, 1, st, m, boot_ms,
              int32_t(std::llround((kHomeLat + p.y() / meters_per_deg) * 1e7)),
              int32_t(std::llround((kHomeLon + p.x() / (meters_per_deg * std::cos(kHomeLat * kRad))) * 1e7)),
              0, int32_t(std::llround(p.z() * 1000.0)),
              int16_t(std::llround(v_ned.x() * 100.0)),
              int16_t(std::llround(v_ned.y() * 100.0)),
              int16_t(std::llround(v_ned.z() * 100.0)), 0);
        }));
      }

      feedFrame(pilot, t_host + 0.002, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
        mavlink_msg_attitude_pack_status(1, 1, st, m, boot_ms, 0, 0, float(yaw_ned), 0, 0, 0);
      }));
    }

    // 静止世界系障碍物点 P_world = (18, 4, 5.5)，生成 100 ms 内 101 个带运动畸变的雷达 FLU 原始点
    const Eigen::Vector3d target_world(18.0, 4.0, 5.5);
    LidarFrame frame;
    frame.t_base = t_scan_start;
    frame.time_type = 1;
    frame.payload_crc_present = true;
    const Extrinsic &ext = app.adapter.extrinsic;
    for (int i = 0; i <= 100; ++i)
    {
      const double t_rel = scan_dur * (double(i) / 100.0);
      Eigen::Vector3d p;
      Eigen::Quaterniond q;
      double yaw_ned = 0.0;
      truePoseAt(t_scan_start + t_rel, p, q, yaw_ned);
      const Eigen::Vector3d p_body = q.conjugate() * (target_world - p);
      LidarPoint lp;
      lp.p = ext.R.transpose() * (p_body - ext.t);
      lp.t_rel = t_rel;
      lp.reflectivity = 120.0f;
      frame.points.push_back(lp);
    }

    check(adapter.frameCovered(frame), "PoseBuffer strictly brackets both scan start and scan end timestamps");

    // 对比逐点去畸变对齐精度 vs 不去畸变误差
    PoseBuffer verify_poses;
    verify_poses.setStrictCoverage(true);
    for (int step = 0; step <= 18; ++step)
    {
      const double t_host = 102.06 + step * 0.01;
      TimedPose tp;
      tp.t = t_host;
      double yaw_ned = 0.0;
      truePoseAt(t_host, tp.p, tp.q, yaw_ned);
      tp.position_anchor.t = t_host;
      tp.position_anchor.p = tp.p;
      tp.position_anchor.v = v_enu;
      tp.position_anchor.max_extrapolation_s = 0.25;
      tp.position_anchor.valid = true;
      verify_poses.add(tp);
    }
    ScanAssembler asm_check;
    asm_check.setExtrinsic(ext);
    std::vector<Eigen::Vector3d> deskewed, no_deskew;
    check(asm_check.toWorld(frame, verify_poses, deskewed) && deskewed.size() == frame.points.size(),
          "ScanAssembler::toWorld aligns all per-point timestamps to world ENU");
    asm_check.toWorldNoDeskew(frame, verify_poses, no_deskew);
    double max_err_deskew = 0.0, max_err_raw = 0.0;
    for (size_t i = 0; i < deskewed.size(); ++i)
    {
      max_err_deskew = std::max(max_err_deskew, (deskewed[i] - target_world).norm());
      max_err_raw = std::max(max_err_raw, (no_deskew[i] - target_world).norm());
    }
    std::printf("[INFO] alignment error: deskewed_max=%.4f m, without_deskew_max=%.4f m\n",
                max_err_deskew, max_err_raw);
    check(max_err_deskew < 0.02 && max_err_raw > 0.30,
          "Per-point motion deskew collapses moving-platform distortion (< 2 cm vs > 30 cm raw)");

    // 实际入图并检查目标体素与空闲体素
    adapter.onScanFrame(frame);
    const auto st = adapter.stats();
    check(st.inflate_samples == 1 && st.frames_dropped == 0 && st.cloud_points == (long)frame.points.size(),
          "Aligned frame enters EgoPlannerAdapter GridMap with zero drops");
    check(adapter.gridMap()->getInflateOccupancy(target_world) == 1 &&
              adapter.gridMap()->getInflateOccupancy(Eigen::Vector3d(0.0, 0.0, 5.0)) == 0,
          "GridMap marks true obstacle world coordinate as occupied and leaves free space clear");

    // 4. 验证未覆盖未来位姿的帧被严格拒收，不会污染地图
    LidarFrame uncovered = frame;
    uncovered.t_base = 102.22; // end = 102.32 > newest pose 102.24
    check(!adapter.frameCovered(uncovered), "Uncovered future scan frame is rejected by strict pose coverage");
    adapter.onScanFrame(uncovered);
    check(adapter.stats().frames_dropped == 1, "Uncovered frame increments dropped counter instead of corrupting map");

    std::printf("test_lidar_alignment (offline): %d failures\n", g_failures);
    return g_failures ? 1 : 0;
  }

  int runLive(const std::string &serial_dev, int baud, const std::string &config_path,
              const std::string &livox_cfg, const std::string &lidar_ip, double duration_s)
  {
    AppConfig app;
    std::string err;
    if (!loadConfigFile(config_path, app, err))
    {
      std::fprintf(stderr, "[ERROR] loadConfigFile: %s\n", err.c_str());
      return 2;
    }
    app.adapter.strict_pose_coverage = true;
    app.pilot.observe_only = true;

    SerialPort serial;
    if (!serial.open(serial_dev, baud, err))
    {
      std::fprintf(stderr, "[ERROR] serial open: %s\n", err.c_str());
      return 2;
    }
    LivoxSource lidar;
    if (!lidar.start(livox_cfg, lidar_ip, err, false, &app.lidar))
    {
      std::fprintf(stderr, "[ERROR] lidar start: %s\n", err.c_str());
      return 2;
    }

    std::unique_ptr<AsyncPlanner> planner(new AsyncPlanner(app.adapter, app.mission_input.constant_alt_m));
    OffboardPilot pilot;
    pilot.setConfig(app.pilot);
    pilot.setPlanner(planner.get());
    pilot.startObserving();

    EpochBridge epoch;
    epoch.sample(monotonicSeconds(), unixSeconds());
    const double begin = monotonicSeconds();
    double clock_stable_since = begin;
    double last_report = -1e9;
    uint64_t sync_gen = 0, aligned = 0, rejected = 0;
    bool ever_ptp = false, ever_clock = false, ever_pose = false, ever_v2 = false;

    std::printf("[LIVE] Testing real Mid-360S + ACFly alignment for %.1fs (observe-only, no motion commands)\n",
                duration_s);

    while (!g_stopped && monotonicSeconds() - begin < duration_s)
    {
      const double now = monotonicSeconds();
      pilot.setReceiveTime(now);
      if (!serial.isOpen())
      {
        std::fprintf(stderr, "[ERROR] serial disconnected\n");
        return 1;
      }
      std::vector<uint8_t> rx;
      serial.take(rx);
      if (!rx.empty())
        pilot.onMavlinkBytes(rx.data(), rx.size());

      const bool stable = epoch.sample(monotonicSeconds(), unixSeconds());
      if (!stable || sync_gen != pilot.timeAlignment().generation())
      {
        clock_stable_since = now;
        sync_gen = pilot.timeAlignment().generation();
        planner->resetClockState();
      }

      const auto ls = lidar.stats();
      const double last_sync = epoch.toMonotonic(ls.last_sync_ns * 1e-9);
      const bool ptp_ready = ls.sync_type == 1 && now - ls.state_rx < 2.0 &&
                             now - last_sync >= -0.005 && now - last_sync < 2.0;

      LidarFrame frame;
      while (lidar.pop(frame))
      {
        frame.t_base = epoch.toMonotonic(frame.t_base);
        const double end = frame.points.empty() ? frame.t_base : frame.t_base + frame.points.back().t_rel;
        const bool timing_ready = ptp_ready && stable && now - clock_stable_since >= 2.0 &&
                                  frame.time_type == 1 && !frame.points.empty() &&
                                  pilot.clockReady(now) && pilot.poseFresh(now) &&
                                  now - end < app.adapter.sensing_timeout_s && end <= now + 0.005;
        const bool policy_ok = frame.payload_crc_present || app.lidar.allow_zero_crc;
        if (timing_ready && policy_ok)
        {
          planner->onScanFrame(frame);
          ++aligned;
        }
        else
          ++rejected;
      }

      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      for (const auto &f : tx)
        if (!serial.write(f.data(), f.size()))
        {
          std::fprintf(stderr, "[ERROR] serial write failed\n");
          return 1;
        }

      ever_ptp = ever_ptp || ptp_ready;
      ever_clock = ever_clock || pilot.clockReady(now);
      ever_pose = ever_pose || pilot.poseFresh(now);
      ever_v2 = ever_v2 || pilot.fcuUsingV2();

      if (now - last_report >= 1.0)
      {
        last_report = now;
        const auto st = planner->stats();
        std::printf("[LIVE] t=%.1fs fcu_v2=%d crc_err=%llu sync=%d pose=%d ptp=%d lidar_pkts=%llu aligned=%llu rejected=%llu map_frames=%d map_pts=%ld\n",
                    now - begin, ever_v2, (unsigned long long)pilot.crcErrors(), pilot.clockReady(now),
                    pilot.poseFresh(now), ptp_ready, (unsigned long long)ls.packets,
                    (unsigned long long)aligned, (unsigned long long)rejected,
                    st.inflate_samples, st.cloud_points);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    const auto st = planner->stats();
    lidar.stop();
    serial.close();

    check(ever_v2, "FCU responded in MAVLink v2 after receiving v2 HEARTBEAT");
    check(pilot.crcErrors() == 0, "Zero MAVLink CRC errors on live FCU link");
    check(ever_clock, "FCU TIMESYNC clock alignment converged");
    check(ever_pose, "FCU HOME + GLOBAL_POSITION_INT + ATTITUDE produced fresh poses");
    check(ever_ptp, "Mid-360S PTP time sync locked (sync_type=1)");
    check(aligned >= 5 && st.inflate_samples >= 5 && st.cloud_points > 0,
          "Live Mid-360S frames aligned with FCU poses and inserted into GridMap");
    std::printf("test_lidar_alignment (live): %d failures\n", g_failures);
    return g_failures ? 1 : 0;
  }
} // namespace

int main(int argc, char **argv)
{
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  bool live = false;
  std::string serial, config, livox_cfg, lidar_ip;
  int baud = 921600;
  double duration = 15.0;

  try
  {
    for (int i = 1; i < argc; ++i)
    {
      const std::string a = argv[i];
      auto val = [&]() -> std::string {
        if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
        return argv[++i];
      };
      if (a == "--live") live = true;
      else if (a == "--serial") serial = val();
      else if (a == "--baud") baud = std::stoi(val());
      else if (a == "--config") config = val();
      else if (a == "--livox-config") livox_cfg = val();
      else if (a == "--lidar-ip") lidar_ip = val();
      else if (a == "--duration") duration = std::stod(val());
      else if (a == "--help" || a == "-h")
      {
        std::puts("Usage:\n"
                  "  test_lidar_alignment [--config <onboard.yaml>]\n"
                  "  test_lidar_alignment --live --serial <dev> --config <yaml> --livox-config <json> --lidar-ip <ip> [--baud 921600] [--duration 15]");
        return 0;
      }
      else throw std::runtime_error("unknown option: " + a);
    }
    if (live)
    {
      if (serial.empty() || config.empty() || livox_cfg.empty() || lidar_ip.empty())
        throw std::runtime_error("--live requires --serial, --config, --livox-config, and --lidar-ip");
      return runLive(serial, baud, config, livox_cfg, lidar_ip, duration);
    }
    return runOffline(config);
  }
  catch (const std::exception &e)
  {
    std::fprintf(stderr, "[FATAL] %s\n", e.what());
    return 2;
  }
}
