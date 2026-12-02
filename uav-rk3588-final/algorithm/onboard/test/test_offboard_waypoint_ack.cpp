// Test 2: 切 Offboard 之后能否正常发送航点信息，并验证飞控 ACK / 反馈
//
// 全部收发都走 mavlink-gbp-release（common.xml）生成的官方 MAVLink C 库。
//   - 飞控上电默认 MAVLink v1，收到我方 v2 HEARTBEAT 后切换至 MAVLink v2 且不再支持 v1；
//   - 切 Offboard 由地面站/遥控器触发，板载无限等待（不设超时、不发 CMD_DO_SET_MODE）；
//   - COMMAND_LONG(76)（如请求 HOME_POSITION）由飞控回复 COMMAND_ACK(77, result=0)；
//   - SET_POSITION_TARGET_LOCAL_NED(84) 为周期性设定点（协议 2.4.10 注：周期性命令不回 COMMAND_ACK），
//     飞控接收确认通过 POSITION_TARGET_LOCAL_NED(85) 回显（若固件开启）及 HEARTBEAT 持续维持 Offboard、
//     无 STATUSTEXT 拒绝报文、零 CRC 错误来判定。
//
// 支持两种运行方式：
//   1) 离线自测（默认，接入 ctest）：
//        test_offboard_waypoint_ack
//   2) 实机联调：
//        test_offboard_waypoint_ack --live --serial <dev> --config <onboard.yaml> [--kml <path>]
//                                   [--baud 921600] [--setpoint-seconds 5]

#include <onboard/config_file.h>
#include <onboard/mission_input.h>
#include <onboard/offboard_pilot.h>
#include <onboard/route_utils.h>
#include <onboard/time_alignment.h>
#include "serial_port.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace ego_onboard;
using namespace ego_mav;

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

  // 模拟飞控的发送侧：独占一个 mavlink_status_t（seq/flags），可切换 v1/v2。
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

  // 轻量直飞规划器（仅用于验证 OffboardPilot 切模式后立即按航段目标发航点设定点）
  struct WaypointStepper : PlannerIO
  {
    Eigen::Vector3d leg_end = Eigen::Vector3d::Zero();
    bool has_leg = false;
    void setLeg(const Eigen::Vector3d &, const Eigen::Vector3d &end, bool) override
    {
      leg_end = end;
      has_leg = true;
    }
    void onPose(const ego_sensor::TimedPose &) override {}
    void onScanFrame(const ego_sensor::LidarFrame &) override {}
    bool step(double now, const Eigen::Vector3d &cur_pos, ego_planner::QuadrotorCommand &cmd) override
    {
      if (!has_leg) return false;
      const Eigen::Vector3d diff = leg_end - cur_pos;
      const double dist = diff.norm();
      const double step_m = std::min(dist, 2.0);
      cmd.position = dist > 1e-6 ? cur_pos + diff * (step_m / dist) : leg_end;
      cmd.velocity.setZero();
      cmd.acceleration.setZero();
      cmd.yaw = dist > 1e-3 ? std::atan2(diff.y(), diff.x()) : 0.0;
      cmd.yaw_dot = 0.0;
      cmd.stamp = now;
      cmd.trajectory_flag = ego_planner::TRAJECTORY_STATUS_READY;
      return true;
    }
  };

  void feedWire(OffboardPilot &pilot, double now, const std::vector<uint8_t> &wire)
  {
    pilot.setReceiveTime(now);
    pilot.onMavlinkBytes(wire.data(), wire.size());
  }

  int runOffline()
  {
    // 校验生成库里的 CRC_EXTRA 与协议表一致
    check(MAVLINK_MSG_ID_MISSION_SET_CURRENT_CRC == 28, "ID=41 MISSION_SET_CURRENT CRC_EXTRA=28");
    check(MAVLINK_MSG_ID_HOME_POSITION_CRC == 104, "ID=242 HOME_POSITION CRC_EXTRA=104");
    check(MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED_CRC == 140, "ID=85 POSITION_TARGET_LOCAL_NED CRC_EXTRA=140");

    OffboardPilot pilot;
    OffboardPilot::Config cfg;
    cfg.cruise_alt_m = 5.0;
    cfg.gps_min_fix = 6;
    cfg.setpoint_hz = 20.0;
    pilot.setConfig(cfg);
    pilot.setInputReady(true);

    WaypointStepper stepper;
    pilot.setPlanner(&stepper);

    constexpr double kHomeLat = 22.5000000;
    constexpr double kHomeLon = 113.9000000;
    constexpr double kRad = kPi / 180.0;
    const double meters_per_deg = GeoOrigin::kR * kRad;
    const double wp1_lon = kHomeLon + 10.0 / (meters_per_deg * std::cos(kHomeLat * kRad));
    pilot.start({{kHomeLat, kHomeLon, 5.0}, {kHomeLat, wp1_lon, 5.0}});

    // 模拟真实 ACFly 飞控：上电默认 V1，收到 V2 HEARTBEAT 后切 V2 并拒收 V1
    SimFcu fcu;
    fcu.useV1();
    bool v1_sent_after_switch = false;
    bool any_non_v2_tx = false;
    bool mode_cmd_sent = false;
    bool home_cmd_acked = false;
    uint64_t setpoints_sent = 0;
    uint64_t setpoint_echo_acked = 0;
    uint8_t fcu_mode = MODE_POS_HOLD;
    Eigen::Vector3d fcu_pos(0.0, 0.0, 5.0);
    constexpr double kBootOffset = 10.0;

    auto sendFcuTelemetry = [&](double now, bool send_home) {
      const uint32_t boot_ms = uint32_t(std::llround((now - kBootOffset) * 1000.0));
      feedWire(pilot, now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
        mavlink_msg_heartbeat_pack_status(1, 1, st, m, 2 /*MAV_TYPE_QUADROTOR*/, 12,
                                          192, uint32_t(fcu_mode) << 16, MAV_STATE_ACTIVE);
      }));

      if (send_home)
      {
        const float q[4] = {0.f, 0.f, 0.f, 0.f};
        feedWire(pilot, now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
          mavlink_msg_home_position_pack_status(
              1, 1, st, m,
              int32_t(std::llround(kHomeLat * 1e7)), int32_t(std::llround(kHomeLon * 1e7)), 0,
              0, 0, 0, q, 0, 0, 0, 0);
        }));
      }

      feedWire(pilot, now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
        mavlink_msg_gps_raw_int_pack_status(1, 1, st, m, 0, 6, 0, 0, 0, 9999, 9999, 0, 0,
                                            20, 0, 0, 0, 0, 0, 0);
      }));

      feedWire(pilot, now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
        mavlink_msg_global_position_int_pack_status(
            1, 1, st, m, boot_ms,
            int32_t(std::llround((kHomeLat + fcu_pos.y() / meters_per_deg) * 1e7)),
            int32_t(std::llround((kHomeLon + fcu_pos.x() / (meters_per_deg * std::cos(kHomeLat * kRad))) * 1e7)),
            0, int32_t(std::llround(fcu_pos.z() * 1000.0)), 0, 0, 0, 0);
      }));

      feedWire(pilot, now, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *m) {
        mavlink_msg_attitude_pack_status(1, 1, st, m, boot_ms, 0, 0, float(kPi * 0.5), 0, 0, 0);
      }));
    };

    Parser fcu_rx_parser; // 解析板载发出的帧
    Parser ack_rx_parser; // 校验飞控自己构造的 ACK/回显
    auto processOnboardTx = [&](double now, const std::vector<std::vector<uint8_t>> &tx, bool &got_sp_this_tick) {
      got_sp_this_tick = false;
      for (const auto &wire : tx)
      {
        if (wire.empty() || wire.front() != MAVLINK_STX)
        {
          any_non_v2_tx = true;
          if (fcu.v2) v1_sent_after_switch = true;
          continue;
        }
        for (uint8_t b : wire)
        {
          mavlink_message_t m;
          if (!fcu_rx_parser.push(b, m)) continue;
          if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && isV2(m))
          {
            if (!fcu.v2) fcu.useV2(); // 收到 V2 心跳包，模拟飞控永久切换到 V2
          }
          else if (m.msgid == MAVLINK_MSG_ID_TIMESYNC)
          {
            mavlink_timesync_t ts;
            mavlink_msg_timesync_decode(&m, &ts);
            if (ts.tc1 == 0)
            {
              const int64_t tc1 = int64_t((now + 0.002 - kBootOffset) * 1e9);
              feedWire(pilot, now + 0.004, fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_timesync_pack_status(1, 1, st, out, tc1, ts.ts1, 0, 0);
              }));
            }
          }
          else if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG)
          {
            mavlink_command_long_t cl;
            mavlink_msg_command_long_decode(&m, &cl);
            if (cl.command == MAV_CMD_DO_SET_MODE) mode_cmd_sent = true;
            if (cl.command == MAV_CMD_REQUEST_MESSAGE && int(cl.param1) == MAVLINK_MSG_ID_HOME_POSITION)
            {
              const auto ack_wire = fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_command_ack_pack_status(1, 1, st, out, cl.command, MAV_RESULT_ACCEPTED, 100, 0,
                                                    uint32_t(m.sysid), uint8_t(m.compid));
              });
              feedWire(pilot, now + 0.002, ack_wire);
              for (uint8_t ab : ack_wire)
              {
                mavlink_message_t am;
                if (ack_rx_parser.push(ab, am) && am.msgid == MAVLINK_MSG_ID_COMMAND_ACK)
                {
                  mavlink_command_ack_t decoded;
                  mavlink_msg_command_ack_decode(&am, &decoded);
                  if (decoded.command == MAV_CMD_REQUEST_MESSAGE && decoded.result == MAV_RESULT_ACCEPTED)
                    home_cmd_acked = true;
                }
              }
              sendFcuTelemetry(now + 0.002, true);
            }
          }
          else if (m.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)
          {
            mavlink_set_position_target_local_ned_t sp;
            mavlink_msg_set_position_target_local_ned_decode(&m, &sp);
            const Eigen::Vector3d ned(sp.x, sp.y, sp.z);
            const Eigen::Vector3d enu = nedToEnu(ned);
            if (sp.coordinate_frame == MAV_FRAME_LOCAL_NED && sp.type_mask == 0x09F8 && enu.allFinite())
            {
              ++setpoints_sent;
              got_sp_this_tick = true;
              fcu_pos = enu; // 飞控执行该设定点
              const auto echo_wire = fcu.frame([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_position_target_local_ned_pack_status(
                    1, 1, st, out, sp.time_boot_ms, sp.coordinate_frame, sp.type_mask,
                    sp.x, sp.y, sp.z, sp.vx, sp.vy, sp.vz, sp.afx, sp.afy, sp.afz, sp.yaw, sp.yaw_rate);
              });
              for (uint8_t eb : echo_wire)
              {
                mavlink_message_t em;
                if (ack_rx_parser.push(eb, em) && em.msgid == MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED)
                {
                  mavlink_position_target_local_ned_t dec;
                  mavlink_msg_position_target_local_ned_decode(&em, &dec);
                  if ((Eigen::Vector3d(dec.x, dec.y, dec.z) - ned).norm() < 1e-4)
                    ++setpoint_echo_acked;
                }
              }
            }
          }
        }
      }
    };

    // 阶段 A：LINK 阶段超过 60 秒无飞控响应也不超时，并持续发 V2 HEARTBEAT
    double now = 20.0;
    bool got_sp = false;
    for (int i = 0; i < 65; ++i, now += 1.0)
    {
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      for (const auto &wire : tx)
        if (wire.empty() || wire.front() != MAVLINK_STX) any_non_v2_tx = true;
    }
    check(pilot.phase() == Phase::LINK && !any_non_v2_tx,
          "LINK waits >60s without timeout and sends strictly MAVLink v2 frames");

    // 阶段 B：飞控上电默认 V1 -> 收到我方 V2 HEARTBEAT -> 切换 V2 并回 ACK + HOME + 对时
    sendFcuTelemetry(now, false); // 首包是 V1
    for (int i = 0; i < 15; ++i, now += 0.21)
    {
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      processOnboardTx(now, tx, got_sp);
      sendFcuTelemetry(now + 0.01, false);
    }
    check(fcu.v2 && pilot.fcuUsingV2() && !v1_sent_after_switch,
          "FCU switches from default v1 to v2 on receiving v2 HEARTBEAT, and onboard never sends v1");
    check(home_cmd_acked && pilot.origin().valid,
          "COMMAND_LONG(REQUEST_MESSAGE=HOME_POSITION) received FCU COMMAND_ACK(result=0)");
    check(pilot.phase() == Phase::WAIT_OFFBOARD && setpoints_sent == 0,
          "Pilot enters WAIT_OFFBOARD with zero premature setpoints");

    // 阶段 C：在 WAIT_OFFBOARD 长时间等待（> 60 s）不超时、不发切模式命令
    for (int i = 0; i < 120; ++i, now += 0.55)
    {
      sendFcuTelemetry(now, false);
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      processOnboardTx(now, tx, got_sp);
    }
    check(pilot.phase() == Phase::WAIT_OFFBOARD && setpoints_sent == 0 && !mode_cmd_sent,
          "WAIT_OFFBOARD waits >60s without timeout, setpoints, or CMD_DO_SET_MODE");

    // 阶段 D：遥控器/地面站切 Offboard -> 同一拍立即进 OFFBOARD_CRUISE 并发航点
    fcu_mode = MODE_OFFBOARD;
    sendFcuTelemetry(now, false);
    {
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      processOnboardTx(now, tx, got_sp);
    }
    check(pilot.phase() == Phase::OFFBOARD_CRUISE && got_sp,
          "Switching FCU to Offboard via RC/GCS immediately enters OFFBOARD_CRUISE and emits v2 waypoint setpoint");

    for (int i = 0; i < 40 && pilot.phase() == Phase::OFFBOARD_CRUISE; ++i)
    {
      now += 0.1;
      sendFcuTelemetry(now, false);
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      processOnboardTx(now, tx, got_sp);
    }
    check(setpoints_sent >= 5 && setpoint_echo_acked == setpoints_sent,
          "Every emitted v2 SET_POSITION_TARGET_LOCAL_NED matched FCU POSITION_TARGET_LOCAL_NED echo ACK");
    check(pilot.phase() == Phase::HOLD && pilot.holdReason() == HoldReason::MISSION_DONE,
          "Mission waypoints progress cleanly to final HOLD(MISSION_DONE)");

    // 阶段 E：遥控器切出 Offboard -> 停止发点并平稳回到 WAIT_OFFBOARD
    fcu_mode = MODE_POS_HOLD;
    now += 0.1;
    sendFcuTelemetry(now, false);
    {
      std::vector<std::vector<uint8_t>> tx;
      pilot.tick(now, tx);
      processOnboardTx(now, tx, got_sp);
    }
    check(pilot.phase() == Phase::WAIT_OFFBOARD && !got_sp && !mode_cmd_sent && !any_non_v2_tx,
          "Leaving Offboard via RC/GCS stops setpoints and returns cleanly to WAIT_OFFBOARD");

    std::printf("test_offboard_waypoint_ack (offline): %d failures\n", g_failures);
    return g_failures ? 1 : 0;
  }

  int runLive(const std::string &serial_dev, int baud, const std::string &config_path,
              const std::string &kml_path, double setpoint_seconds, double max_wait_s)
  {
    AppConfig app;
    std::string err;
    if (!loadConfigFile(config_path, app, err))
    {
      std::fprintf(stderr, "[ERROR] loadConfigFile: %s\n", err.c_str());
      return 2;
    }

    std::vector<GeoWaypoint> route;
    if (!kml_path.empty())
    {
      app.mission_input.file = kml_path;
      app.mission_input.wait_for_file = false;
      MissionInput input;
      input.start(app.mission_input);
      while (input.state() != MissionInputState::READY && input.state() != MissionInputState::FAILED)
        input.step();
      if (input.state() == MissionInputState::FAILED)
      {
        std::fprintf(stderr, "[ERROR] KML invalid: %s\n", input.error().c_str());
        return 2;
      }
      route = input.mission().route;
      bool added = false;
      if (!ensureReturnToStart(route, app.mission_input.max_waypoints, added, err))
      {
        std::fprintf(stderr, "[ERROR] route: %s\n", err.c_str());
        return 2;
      }
      app.pilot.cruise_alt_m = route.front().alt_rel_m;
    }

    SerialPort serial;
    if (!serial.open(serial_dev, baud, err))
    {
      std::fprintf(stderr, "[ERROR] serial open: %s\n", err.c_str());
      return 2;
    }

    Parser rx_parser;
    mavlink_status_t tx_status{};
    TimeAlignment alignment;
    GeoOrigin origin;
    PoseAssembler pose_asm;
    bool fcu_v2_seen = false;
    bool fc_hb_seen = false;
    bool offboard_entered = false;
    bool offboard_held = false;
    bool cmd_ack_seen = false;
    uint16_t last_ack_cmd = 0;
    uint8_t last_ack_res = 255;
    uint64_t pos_target_echoes = 0;
    uint64_t setpoints_tx = 0;
    uint64_t statustext_errors = 0;
    uint8_t main_mode = 0, sub_mode = 0;
    bool armed = false;
    bool have_pos = false;
    Eigen::Vector3d hold_pos_enu = Eigen::Vector3d::Zero();
    double hold_yaw_enu = 0.0;
    double t_offboard_start = -1.0;

    auto sendMsg = [&](auto pack) -> bool {
      mavlink_message_t msg{};
      pack(&tx_status, &msg);
      const auto wire = encodeFrame(msg);
      return !wire.empty() && serial.write(wire.data(), wire.size());
    };

    const double begin = monotonicSeconds();
    double t_hb = -1e9, t_ts = -1e9, t_home = -1e9, t_sp = -1e9, t_rep = -1e9;
    bool rates_sent = false;

    std::printf("[LIVE] Connected %s @ %d. Sending MAVLink v2 HEARTBEAT; waiting for GCS/RC to switch FCU to Offboard...\n",
                serial_dev.c_str(), baud);
    std::puts("[LIVE] (per ACFly V2.8.4 sec 2.4.10, periodic setpoints do not emit COMMAND_ACK; checking COMMAND_ACK(77) on commands + POSITION_TARGET_LOCAL_NED(85) echo + HEARTBEAT staying in Offboard)");

    while (!g_stopped)
    {
      const double now = monotonicSeconds();
      if (max_wait_s > 0.0 && !offboard_entered && now - begin >= max_wait_s)
        break;
      if (offboard_entered && now - t_offboard_start >= setpoint_seconds)
        break;
      if (!serial.isOpen())
      {
        std::fprintf(stderr, "[ERROR] serial disconnected\n");
        return 1;
      }

      if (now - t_hb >= 1.0)
      {
        if (!sendMsg([&](mavlink_status_t *st, mavlink_message_t *m) {
              mavlink_msg_heartbeat_pack_status(app.pilot.sysid, app.pilot.compid, st, m,
                                                MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 192u, 0u, MAV_STATE_ACTIVE);
            }))
        {
          std::fprintf(stderr, "[ERROR] TX heartbeat failed\n");
          return 1;
        }
        t_hb = now;
      }
      if (now - t_ts >= 0.2)
      {
        const int64_t ts1 = alignment.request(now);
        sendMsg([&](mavlink_status_t *st, mavlink_message_t *m) {
          mavlink_msg_timesync_pack_status(app.pilot.sysid, app.pilot.compid, st, m, 0, ts1, 0, 0);
        });
        t_ts = now;
      }
      if (!origin.valid && now - t_home >= 2.0)
      {
        sendMsg([&](mavlink_status_t *st, mavlink_message_t *m) {
          mavlink_msg_command_long_pack_status(
              app.pilot.sysid, app.pilot.compid, st, m,
              app.pilot.target_system, app.pilot.target_component, MAV_CMD_REQUEST_MESSAGE, 0,
              (float)MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0);
        });
        t_home = now;
      }

      std::vector<uint8_t> rx;
      serial.take(rx);
      for (uint8_t b : rx)
      {
        mavlink_message_t m;
        if (!rx_parser.push(b, m)) continue;
        if (m.sysid != app.pilot.target_system || m.compid != app.pilot.target_component) continue;
        if (isV2(m) && !fcu_v2_seen)
        {
          fcu_v2_seen = true;
          rates_sent = false;
          std::puts("[FCU] Switched to / confirmed MAVLink v2 (0xFD)");
        }
        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT)
        {
          mavlink_heartbeat_t hb;
          mavlink_msg_heartbeat_decode(&m, &hb);
          if (hb.type != MAV_TYPE_GCS)
          {
            fc_hb_seen = true;
            armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            main_mode = uint8_t((hb.custom_mode >> 16) & 0xFF);
            sub_mode = uint8_t((hb.custom_mode >> 24) & 0xFF);
            if (!rates_sent)
            {
              rates_sent = true;
              sendMsg([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_request_data_stream_pack_status(
                    app.pilot.sysid, app.pilot.compid, st, out,
                    app.pilot.target_system, app.pilot.target_component,
                    MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 50, 1);
              });
              sendMsg([&](mavlink_status_t *st, mavlink_message_t *out) {
                mavlink_msg_request_data_stream_pack_status(
                    app.pilot.sysid, app.pilot.compid, st, out,
                    app.pilot.target_system, app.pilot.target_component,
                    MAVLINK_MSG_ID_ATTITUDE, 100, 1);
              });
            }
          }
        }
        else if (m.msgid == MAVLINK_MSG_ID_TIMESYNC)
        {
          mavlink_timesync_t ts;
          mavlink_msg_timesync_decode(&m, &ts);
          if (ts.tc1 > 0)
            alignment.accept(ts.tc1, ts.ts1, now);
        }
        else if (m.msgid == MAVLINK_MSG_ID_HOME_POSITION)
        {
          mavlink_home_position_t hp;
          mavlink_msg_home_position_decode(&m, &hp);
          origin.lat_deg = hp.latitude * 1e-7;
          origin.lon_deg = hp.longitude * 1e-7;
          origin.valid = true;
          pose_asm.setOrigin(origin);
        }
        else if (m.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        {
          mavlink_global_position_int_t gp;
          mavlink_msg_global_position_int_decode(&m, &gp);
          if (origin.valid)
          {
            pose_asm.onGlobalPositionInt(gp);
            if (!offboard_entered) hold_pos_enu = pose_asm.positionEnu();
            have_pos = true;
          }
        }
        else if (m.msgid == MAVLINK_MSG_ID_ATTITUDE)
        {
          mavlink_attitude_t att;
          mavlink_msg_attitude_decode(&m, &att);
          if (!offboard_entered) hold_yaw_enu = yawNedToEnu(att.yaw);
        }
        else if (m.msgid == MAVLINK_MSG_ID_COMMAND_ACK)
        {
          mavlink_command_ack_t ack;
          mavlink_msg_command_ack_decode(&m, &ack);
          cmd_ack_seen = true;
          last_ack_cmd = ack.command;
          last_ack_res = ack.result;
          std::printf("[FCU ACK] COMMAND_ACK command=%u result=%u progress=%u\n",
                      ack.command, ack.result, ack.progress);
        }
        else if (m.msgid == MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED)
        {
          mavlink_position_target_local_ned_t pt;
          mavlink_msg_position_target_local_ned_decode(&m, &pt);
          ++pos_target_echoes;
          if (pos_target_echoes <= 3)
            std::printf("[FCU ECHO] POSITION_TARGET_LOCAL_NED(85) ned=(%.2f,%.2f,%.2f) yaw=%.2f frame=%u mask=0x%04x\n",
                        pt.x, pt.y, pt.z, pt.yaw, pt.coordinate_frame, pt.type_mask);
        }
        else if (m.msgid == MAVLINK_MSG_ID_STATUSTEXT)
        {
          mavlink_statustext_t st;
          mavlink_msg_statustext_decode(&m, &st);
          std::printf("[FCU STATUSTEXT] severity=%u text=%.50s\n", st.severity, st.text);
          if (st.severity <= 3) ++statustext_errors;
        }
      }

      if (main_mode == MODE_OFFBOARD)
      {
        if (!offboard_entered)
        {
          offboard_entered = true;
          offboard_held = true;
          t_offboard_start = now;
          std::printf("[STATE] Offboard detected! Immediately streaming v2 SET_POSITION_TARGET_LOCAL_NED for %.1fs...\n",
                      setpoint_seconds);
        }
        if (now - t_sp >= 1.0 / app.pilot.setpoint_hz)
        {
          ego_planner::QuadrotorCommand cmd;
          if (!route.empty() && origin.valid)
          {
            const auto xy = geoToEnuXY(route[0].lat_deg, route[0].lon_deg, origin);
            cmd.position = Eigen::Vector3d(xy.x(), xy.y(), route[0].alt_rel_m);
          }
          else
          {
            cmd.position = hold_pos_enu;
          }
          cmd.velocity.setZero();
          cmd.acceleration.setZero();
          cmd.yaw = hold_yaw_enu;
          cmd.yaw_dot = 0.0;

          SetpointConfig sp_cfg;
          sp_cfg.target_system = app.pilot.target_system;
          sp_cfg.target_component = app.pilot.target_component;
          sp_cfg.type_mask = uint16_t((1 << 3) | (1 << 4) | (1 << 5) |
                                      (1 << 6) | (1 << 7) | (1 << 8) | (1 << 11));
          mavlink_set_position_target_local_ned_t sp;
          const uint32_t boot_ms = alignment.valid(now) ? alignment.bootMs(now) : uint32_t((now - begin) * 1000.0);
          toSetpoint(cmd, boot_ms, sp_cfg, sp);
          if (sendMsg([&](mavlink_status_t *st, mavlink_message_t *m) {
                mavlink_msg_set_position_target_local_ned_pack_status(
                    app.pilot.sysid, app.pilot.compid, st, m,
                    sp.time_boot_ms, sp.target_system, sp.target_component, sp.coordinate_frame, sp.type_mask,
                    sp.x, sp.y, sp.z, sp.vx, sp.vy, sp.vz, sp.afx, sp.afy, sp.afz, sp.yaw, sp.yaw_rate);
              }))
            ++setpoints_tx;
          t_sp = now;
        }
      }
      else if (offboard_entered)
      {
        offboard_held = false;
      }

      if (now - t_rep >= 1.0)
      {
        t_rep = now;
        std::printf("[LIVE] t=%.1fs fcu_v2=%d armed=%d mode=%u sub=%u home=%d pos=%d ack=%d(cmd=%u,res=%u) sp_tx=%llu sp_echo=%llu crc_err=%llu\n",
                    now - begin, fcu_v2_seen, armed, unsigned(main_mode), unsigned(sub_mode),
                    origin.valid, have_pos, cmd_ack_seen, last_ack_cmd, unsigned(last_ack_res),
                    (unsigned long long)setpoints_tx, (unsigned long long)pos_target_echoes,
                    (unsigned long long)rx_parser.crcErrors());
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    serial.close();
    check(fc_hb_seen && fcu_v2_seen, "FCU alive and confirmed switched to MAVLink v2 (0xFD)");
    check(rx_parser.crcErrors() == 0, "Zero MAVLink CRC errors");
    check(cmd_ack_seen || origin.valid, "FCU acknowledged request (COMMAND_ACK received or HOME_POSITION delivered)");
    check(offboard_entered && setpoints_tx > 10, "Observed Offboard and transmitted MAVLink v2 waypoint setpoints");
    check(offboard_held && statustext_errors == 0,
          "FCU maintained Offboard mode while receiving v2 setpoints without STATUSTEXT error");
    std::printf("[INFO] FCU feedback summary: cmd_ack=%d(cmd=%u,res=%u) pos_target_echoes=%llu setpoints_tx=%llu\n",
                cmd_ack_seen, last_ack_cmd, unsigned(last_ack_res),
                (unsigned long long)pos_target_echoes, (unsigned long long)setpoints_tx);
    std::printf("test_offboard_waypoint_ack (live): %d failures\n", g_failures);
    return g_failures ? 1 : 0;
  }
} // namespace

int main(int argc, char **argv)
{
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  bool live = false;
  std::string serial, config, kml;
  int baud = 921600;
  double setpoint_s = 5.0;
  double max_wait_s = 0.0; // 0 = 无限等待遥控器切 Offboard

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
      else if (a == "--kml") kml = val();
      else if (a == "--setpoint-seconds") setpoint_s = std::stod(val());
      else if (a == "--max-wait") max_wait_s = std::stod(val());
      else if (a == "--help" || a == "-h")
      {
        std::puts("Usage:\n"
                  "  test_offboard_waypoint_ack\n"
                  "  test_offboard_waypoint_ack --live --serial <dev> --config <yaml> [--kml <path>] [--baud 921600] [--setpoint-seconds 5] [--max-wait 0]");
        return 0;
      }
      else throw std::runtime_error("unknown option: " + a);
    }
    if (live)
    {
      if (serial.empty() || config.empty())
        throw std::runtime_error("--live requires --serial and --config");
      return runLive(serial, baud, config, kml, setpoint_s, max_wait_s);
    }
    return runOffline();
  }
  catch (const std::exception &e)
  {
    std::fprintf(stderr, "[FATAL] %s\n", e.what());
    return 2;
  }
}
