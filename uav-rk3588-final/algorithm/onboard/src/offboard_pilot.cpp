#include "onboard/offboard_pilot.h"
#include "onboard/route_utils.h"
#include "onboard/algo_log.h"
#include <cmath>
#include <algorithm>
#include <string>

namespace ego_onboard
{

  const char *phaseName(Phase p)
  {
    switch (p)
    {
    case Phase::IDLE: return "IDLE";
    case Phase::LINK: return "LINK";
    case Phase::WAIT_OFFBOARD: return "WAIT_OFFBOARD";
    case Phase::OFFBOARD_CRUISE: return "OFFBOARD_CRUISE";
    case Phase::HOLD: return "HOLD";
    case Phase::FAILED: return "FAILED";
    }
    return "?";
  }

  const char *holdReasonName(HoldReason r)
  {
    switch (r)
    {
    case HoldReason::NONE: return "NONE";
    case HoldReason::GPS_LOST: return "GPS_LOST";
    case HoldReason::SENSOR_LOST: return "SENSOR_LOST";
    case HoldReason::MISSION_DONE: return "MISSION_DONE";
    }
    return "?";
  }

  void OffboardPilot::fail(const std::string &why)
  {
    err_ = why;
    ALOGF("[FAIL] 进入 FAILED 原因=%s (原阶段=%s leg=%d armed=%d)", why.c_str(), phaseName(phase_),
          leg_, armed_ ? 1 : 0);
    phase_ = Phase::FAILED;
  }

  // 统一阶段迁移：记录 从哪个阶段 -> 哪个阶段、原因、以及当时的链路/位姿/对时状态
  void OffboardPilot::enterPhase(Phase next, double now, const std::string &why)
  {
    if (next == phase_)
    {
      t_phase_ = now;
      return;
    }
    const Phase from = phase_;
    ALOGF("[PHASE] %s -> %s | 原因: %s | leg=%d/%d mode=%u/%u(%s) armed=%d fc_hb_age=%.2fs "
          "offboard=%d setpoints=%llu phase_elapsed=%.2fs",
          phaseName(from), phaseName(next), why.c_str(), leg_, (int)route_enu_.size(),
          unsigned(main_mode_), unsigned(sub_mode_), mainModeName(main_mode_), armed_ ? 1 : 0,
          (t_last_fc_hb_ > -1e8) ? (now - t_last_fc_hb_) : -1.0,
          main_mode_ == MODE_OFFBOARD ? 1 : 0,
          (unsigned long long)planner_setpoints_, std::max(0.0, now - t_phase_));
    phase_ = next;
    t_phase_ = now;
  }

  // ---------------------------------------------------------------- 启动
  void OffboardPilot::start(const std::vector<GeoWaypoint> &route)
  {
    route_ = route;
    if (route_.size() < 2 || route_.size() > 65533 ||
        !std::isfinite(cfg_.cruise_alt_m) || cfg_.cruise_alt_m <= 0.5)
    {
      fail("invalid route size / cruise height");
      return;
    }
    for (const auto &w : route_)
      if (!std::isfinite(w.lat_deg) || !std::isfinite(w.lon_deg) ||
          !std::isfinite(w.alt_rel_m) || std::abs(w.lat_deg) > 90 ||
          std::abs(w.lon_deg) > 180 || w.alt_rel_m <= 0.5)
      {
        fail("invalid route coordinate / height");
        return;
      }
    bool added = false;
    std::string why;
    if (!ensureReturnToStart(route_, 65533, added, why))
    {
      fail(why);
      return;
    }
    leg_ = 0;
    approaching_start_ = false;
    planner_setpoints_ = cruise_hold_setpoints_ = 0;
    mode_switch_sent_ = false;
    waiting_offboard_ = false;
    mode_ack_seen_ = false;
    mode_ack_result_ = 255;
    t_last_mode_ack_ = -1e9;
    t_handover_candidate_ = -1e9;
    err_.clear();
    phase_ = Phase::LINK;
    t_start_ = -1.0;
    t_phase_ = 0.0;
    ALOGF("[PILOT] 启动: 航点数=%zu 巡航高度=%.2fm 飞控=%u/%u 本机=%u/%u setpoint=%.1fHz "
          "velocity_ff=%d observe_only=%d gps_failsafe=%d(fix>=%u) sensing_failsafe=%d link_timeout=%.1fs",
          route_.size(), cfg_.cruise_alt_m, unsigned(cfg_.target_system), unsigned(cfg_.target_component),
          unsigned(cfg_.sysid), unsigned(cfg_.compid), cfg_.setpoint_hz, cfg_.velocity_feedforward ? 1 : 0,
          cfg_.observe_only ? 1 : 0, cfg_.gps_failsafe ? 1 : 0, unsigned(cfg_.gps_min_fix),
          cfg_.sensing_failsafe ? 1 : 0, cfg_.link_timeout);
    for (size_t i = 0; i < route_.size(); ++i)
      ALOGF("[PILOT]   航点 %zu: lat=%.7f lon=%.7f alt_rel=%.2fm", i, route_[i].lat_deg,
            route_[i].lon_deg, route_[i].alt_rel_m);
    ALOGF("[PILOT] 进入 LINK 阶段: 等待飞控心跳 / HOME_POSITION / 位置");

    // GPS 健康状态
    gps_fix_type_ = 0;
    gps_sats_ = 0;
    gps_valid_ = false;
    t_last_gps_ = -1e9;
    t_gps_bad_ = -1e9;
    t_gps_good_ = -1e9;
    // setpoint 的 type_mask：位置 + yaw 必发；速度前馈按配置
    {
      const uint16_t kIgnoreAcc = (uint16_t)((1 << 6) | (1 << 7) | (1 << 8));
      const uint16_t kIgnoreYawRate = (uint16_t)(1 << 11);
      const uint16_t kIgnoreVel = (uint16_t)((1 << 3) | (1 << 4) | (1 << 5));
      sp_cfg_.type_mask = (uint16_t)(kIgnoreAcc | kIgnoreYawRate |
                                     (cfg_.velocity_feedforward ? 0 : kIgnoreVel));
    }

    // 安全悬停状态
    hold_pos_.setZero();
    hold_reason_ = HoldReason::NONE;
    hold_count_ = 0;
    gps_drop_count_ = 0;
    sensing_drop_count_ = 0;
    t_hold_clear_ = -1e9;
    sensing_healthy_ = true;
    reckoner_.reset();
    // LPN 零点平移每次任务重新标定（上电漂移量可能已变化）。
    lpn_offset_.setZero();
    lpn_offset_valid_ = false;
    // 定位溯源与到达判定状态
    fcu_raw_ = FcuPositionSample();
    last_reached_index_ = -1;
    t_last_reached_ = -1e9;
  }

  // ---------------------------------------------------------------- 接收
  void OffboardPilot::onMavlinkBytes(const uint8_t *data, size_t len)
  {
    mavlink_message_t msg;
    for (size_t i = 0; i < len; ++i)
    {
      if (!parser_.push(data[i], msg))
        continue;
      if (msg.sysid != cfg_.target_system || msg.compid != cfg_.target_component) continue;
      if (isV2(msg) && !fcu_v2_) {
        fcu_v2_ = true;
        // 飞控刚从上电默认 v1 切到 v2：在等待阶段补发一次提频，避免切换瞬间丢失首条提频请求
        if (phase_ == Phase::LINK || phase_ == Phase::WAIT_OFFBOARD || cfg_.observe_only)
          rates_requested_ = false;
      }
      switch (msg.msgid)
      {
      case MAVLINK_MSG_ID_TIMESYNC: {
        mavlink_timesync_t m;
        mavlink_msg_timesync_decode(&msg, &m);
        if ((!m.target_system || m.target_system == cfg_.sysid) &&
            (!m.target_component || m.target_component == cfg_.compid)) {
          if (m.tc1 > 0) alignment_.accept(m.tc1, m.ts1, t_now_);
          else if (m.tc1 == 0) {
            // 保持 target_system/component = 0（广播应答），v2 末尾零截断后 <=16 字节
            send([&](mavlink_status_t *st, mavlink_message_t *out_msg) {
              mavlink_msg_timesync_pack_status(cfg_.sysid, cfg_.compid, st, out_msg,
                                               int64_t(t_now_ * 1e9), m.ts1, 0, 0);
            }, outbox_);
          }
        }
        break;
      }
      case MAVLINK_MSG_ID_SYSTEM_TIME: {
        mavlink_system_time_t m;
        mavlink_msg_system_time_decode(&msg, &m);
        fcu_unix_ = m.time_unix_usec * 1e-6;
        break;
      }
      case MAVLINK_MSG_ID_HEARTBEAT:
      {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&msg, &hb);
        onHeartbeat(hb, t_now_);
        break;
      }
      case MAVLINK_MSG_ID_HOME_POSITION:
      {
        mavlink_home_position_t hp;
        mavlink_msg_home_position_decode(&msg, &hp);
        onHomePosition(hp);
        break;
      }
      case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
      {
        mavlink_global_position_int_t g;
        mavlink_msg_global_position_int_decode(&msg, &g);
        // 保留原始字段与整帧字节，供日志核对（不改变原有控制语义）
        fcu_raw_.valid = true;
        fcu_raw_.msgid = msg.msgid;
        fcu_raw_.time_boot_ms = g.time_boot_ms;
        fcu_raw_.lat_e7 = g.lat;
        fcu_raw_.lon_e7 = g.lon;
        fcu_raw_.alt_mm = g.alt;
        fcu_raw_.rel_alt_mm = g.relative_alt;
        fcu_raw_.vx_cms = g.vx;
        fcu_raw_.vy_cms = g.vy;
        fcu_raw_.vz_cms = g.vz;
        const auto &frame = parser_.lastFrame();
        fcu_raw_.frame_hex = frame.empty() ? std::string() : AlgoLog::hex(frame.data(), frame.size());
        onGlobalPositionInt(g);
        break;
      }
      case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
      {
        mavlink_local_position_ned_t p;
        mavlink_msg_local_position_ned_decode(&msg, &p);
        onLocalPositionNed(p);
        break;
      }
      case MAVLINK_MSG_ID_ATTITUDE:
      {
        mavlink_attitude_t a;
        mavlink_msg_attitude_decode(&msg, &a);
        onAttitude(a);
        break;
      }
      case MAVLINK_MSG_ID_GPS_RAW_INT:
      {
        mavlink_gps_raw_int_t g;
        mavlink_msg_gps_raw_int_decode(&msg, &g);
        onGpsRawInt(g);
        break;
      }
      case MAVLINK_MSG_ID_COMMAND_ACK:
      {
        mavlink_command_ack_t ak;
        mavlink_msg_command_ack_decode(&msg, &ak);
        onCommandAck(ak);
        break;
      }
      default:
        break;
      }
    }
  }

  void OffboardPilot::onHeartbeat(const mavlink_heartbeat_t &hb, double now)
  {
    // 只认飞控（非 GCS 类型）的心跳
    if (hb.type == MAV_TYPE_GCS)
      return;
    armed_ = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    // custom_mode 第 3 字节=主模式，第 4 字节=细分模式（协议 2.5.2）
    const uint8_t old_main = main_mode_, old_sub = sub_mode_;
    main_mode_ = (uint8_t)((hb.custom_mode >> 16) & 0xFF);
    sub_mode_ = (uint8_t)((hb.custom_mode >> 24) & 0xFF);
    if (main_mode_ != old_main || sub_mode_ != old_sub)
      ALOGF("[FCU] 飞行模式变化: %u/%u(%s) -> %u/%u(%s) armed=%d",
            unsigned(old_main), unsigned(old_sub), mainModeName(old_main),
            unsigned(main_mode_), unsigned(sub_mode_), mainModeName(main_mode_), armed_ ? 1 : 0);
    t_last_fc_hb_ = now;
  }

  void OffboardPilot::onHomePosition(const mavlink_home_position_t &hp)
  {
    if (std::abs(hp.latitude * 1e-7)>90 || std::abs(hp.longitude * 1e-7)>180) return;
    // A brief duplicate/reset of HOME must not terminate the onboard process.
    if (origin_.valid && (std::abs(origin_.lat_deg-hp.latitude*1e-7)>1e-7 || std::abs(origin_.lon_deg-hp.longitude*1e-7)>1e-7))
      return;
    origin_.lat_deg = hp.latitude * 1e-7;
    origin_.lon_deg = hp.longitude * 1e-7;
    origin_.valid = true;
    pose_asm_.setOrigin(origin_);
  }

  void OffboardPilot::onGlobalPositionInt(const mavlink_global_position_int_t &g)
  {
    if (!origin_.valid)
      return;
    const double boot = g.time_boot_ms * 0.001;
    if (last_pos_boot_ >= 0 && boot < last_pos_boot_ - 0.05) { alignment_.reset(); have_pos_ = false; return; }
    if (boot <= last_pos_boot_) return;
    last_pos_boot_ = boot; t_last_pos_ = t_now_;
    if (std::abs(g.lat * 1e-7)>90 || std::abs(g.lon * 1e-7)>180) { have_pos_=false; return; }
    pose_asm_.onGlobalPositionInt(g);
    pos_enu_ = pose_asm_.positionEnu();
    have_pos_ = true;

    // 航位推算：定位有效就用它重置锚点；无效则对速度做一次积分（输出经纬高给上报用）
    if (gps_fix_type_ >= cfg_.gps_min_fix && t_now_-t_last_gps_<=cfg_.gps_rx_timeout_s)
    {
      GeoFix f;
      f.lat_deg = g.lat * 1e-7;
      f.lon_deg = g.lon * 1e-7;
      f.alt_m = g.relative_alt * 1e-3;
      reckoner_.onValidFix(f, t_now_);
    }
    else
    {
      reckoner_.onVelocity(pose_asm_.velocityEnu(), t_now_);
    }
  }

  // 用同一时刻的 GLOBAL_POSITION_INT 与 LOCAL_POSITION_NED 求内部 HOME-ENU 到飞控
  // LOCAL_NED 的平移。飞控长时间上电后气压漂移会让地面 LPN.z 非零（实测 -6.04 m），
  // 且 LPN 水平原点与 HOME 也有偏差；把这两个零点差吸收到平移里，发点才对齐。
  void OffboardPilot::onLocalPositionNed(const mavlink_local_position_ned_t &p)
  {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      return;
    if (!have_pos_ || last_pos_boot_ < 0)
      return;
    if ((phase_ == Phase::OFFBOARD_CRUISE || phase_ == Phase::HOLD) && lpn_offset_valid_)
      return;
    const double boot = p.time_boot_ms * 0.001;
    // 两条报文都来自同一飞控时钟，只接受接近同时刻的样本配对。
    const double dt = boot - last_pos_boot_;
    if (std::abs(dt) > 0.1)
      return;
    // pos_enu_ = (east, north, up)，z 为 relative_alt；LPN = (north, east, down)。
    // 把 GPI 位置外推到 LPN 时刻，避免异步报文的运动误差混入零点偏移。
    const Eigen::Vector3d pos_at_lpn = pos_enu_ + pose_asm_.velocityEnu() * dt;
    lpn_offset_ = Eigen::Vector3d(p.x - pos_at_lpn.y(), p.y - pos_at_lpn.x(),
                                  p.z + pos_at_lpn.z());
    lpn_offset_valid_ = true;
  }

  void OffboardPilot::onGpsRawInt(const mavlink_gps_raw_int_t &g)
  {
    gps_fix_type_ = g.fix_type;
    gps_sats_ = g.satellites_visible;
    t_last_gps_ = t_now_;
  }

  void OffboardPilot::onAttitude(const mavlink_attitude_t &a)
  {
    if (!std::isfinite(a.roll) || !std::isfinite(a.pitch) || !std::isfinite(a.yaw)) return;
    const double boot = a.time_boot_ms * 0.001;
    if (last_att_boot_ >= 0 && boot < last_att_boot_ - 0.05) { alignment_.reset(); have_pos_ = false; return; }
    if (boot <= last_att_boot_) return;
    last_att_boot_ = boot; t_last_att_ = t_now_;
    if (!alignment_.valid(t_now_) || std::abs(alignment_.hostTime(boot) - t_now_) > cfg_.pose_timeout_s) return;
    if (t_now_ - t_last_pos_ > cfg_.position_extrapolation_s) return;
    ego_sensor::TimedPose tp;
    if (!pose_asm_.onAttitude(a, boot, tp)) return;
    tp.t=alignment_.hostTime(boot);
    // 位姿和定位锚点必须使用同一个时钟映射，逐点查询才可继续按速度外推。
    tp.position_anchor.t += tp.t - boot;
    if (t_now_-tp.t>cfg_.pose_timeout_s || tp.t>t_now_+0.005) return;
    hold_yaw_ = std::atan2(tp.q.toRotationMatrix()(1,0),tp.q.toRotationMatrix()(0,0));
    pos_ctrl_=tp.p; latest_pose_=tp;
    if(planner_)planner_->onPose(tp);
  }

  void OffboardPilot::onCommandAck(const mavlink_command_ack_t &ack)
  {
    // Only Offboard mode switching is owned by this controller. Ignore ACKs
    // for arm/takeoff/landing commands sent by the independent ground station.
    if (ack.command != MAV_CMD_DO_SET_MODE || !mode_switch_sent_) return;
    mode_ack_seen_ = true;
    mode_ack_result_ = ack.result;
    t_last_mode_ack_ = t_now_;
  }

  bool OffboardPilot::emitSetpoint(double now, const ego_planner::QuadrotorCommand &cmd,
                                   std::vector<std::vector<uint8_t>> &out)
  {
    ego_planner::QuadrotorCommand safe = cmd;
    if (!safe.position.allFinite() || !safe.velocity.allFinite() || !safe.acceleration.allFinite() ||
        !std::isfinite(safe.yaw) || !std::isfinite(safe.yaw_dot))
    {
      ALOGF("[WARN] 收到非法非有限控制目标，改用当前位置保底发送而不退出任务");
      safe.position = pos_ctrl_.allFinite()
                          ? pos_ctrl_
                          : (hold_pos_.allFinite() ? hold_pos_ : Eigen::Vector3d::Zero());
      safe.velocity.setZero();
      safe.acceleration.setZero();
      safe.yaw = std::isfinite(hold_yaw_) ? hold_yaw_ : 0.0;
      safe.yaw_dot = 0.0;
    }
    mavlink_set_position_target_local_ned_t sp;
    SetpointConfig sp_cfg = sp_cfg_;
    if (lpn_offset_valid_)
      sp_cfg.ned_offset = lpn_offset_; // 内部 HOME-ENU -> 飞控 LOCAL_NED 零点平移
    toSetpoint(safe, alignment_.bootMs(now), sp_cfg, sp);
    sp.target_system = cfg_.target_system;
    sp.target_component = cfg_.target_component;
    send([&](mavlink_status_t *st, mavlink_message_t *msg) {
      mavlink_msg_set_position_target_local_ned_pack_status(
          cfg_.sysid, cfg_.compid, st, msg,
          sp.time_boot_ms, sp.target_system, sp.target_component, sp.coordinate_frame, sp.type_mask,
          sp.x, sp.y, sp.z, sp.vx, sp.vy, sp.vz, sp.afx, sp.afy, sp.afz, sp.yaw, sp.yaw_rate);
    }, out);
    if (!out.empty())
    {
      const std::vector<uint8_t> &frame = out.back();
      const std::string hex = AlgoLog::instance().hex(frame.data(), frame.size());
      ALOGF("[MAVLINK] SET_POSITION_TARGET_LOCAL_NED ts=%u frame=%u mask=0x%04X "
            "pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) acc=(%.3f,%.3f,%.3f) yaw=%.3f flag=%u len=%zu hex=%s",
            sp.time_boot_ms, unsigned(sp.coordinate_frame), unsigned(sp.type_mask),
            sp.x, sp.y, sp.z, sp.vx, sp.vy, sp.vz, sp.afx, sp.afy, sp.afz, sp.yaw,
            unsigned(cmd.trajectory_flag), frame.size(), hex.c_str());
    }
    t_last_setpoint_ = now;
    return true;
  }

  void OffboardPilot::sendHeartbeat(std::vector<std::vector<uint8_t>> &out, double now)
  {
    // GCS 心跳：type=6 autopilot=8 base_mode=192 status=4
    send([&](mavlink_status_t *st, mavlink_message_t *msg) {
      mavlink_msg_heartbeat_pack_status(cfg_.sysid, cfg_.compid, st, msg,
                                        MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 192u, 0u, MAV_STATE_ACTIVE);
    }, out);
    t_last_hb_ = now;
  }

  HandoverDiagnostics OffboardPilot::handoverDiagnostics(double now) const
  {
    HandoverDiagnostics d;
    d.fc_alive = t_last_fc_hb_ > -1e8 && now - t_last_fc_hb_ < cfg_.link_timeout;
    d.armed = armed_;
    d.main_mode = main_mode_;
    d.sub_mode = sub_mode_;
    d.pose_ok = poseFresh(now);
    d.timing_ok = clockReady(now) && input_ready_;
    d.sensing_ok = sensing_healthy_;
    d.gps_rx = t_last_gps_ > -1e8 && now - t_last_gps_ <= cfg_.gps_rx_timeout_s;
    d.gps_fix_type = gps_fix_type_;
    d.gps_ok = !cfg_.gps_failsafe || (d.gps_rx && gps_fix_type_ >= cfg_.gps_min_fix);
    d.route_valid = !route_enu_.empty();
    d.altitude_rel_m = pos_enu_.z();
    d.speed_mps = pose_asm_.velocityEnu().norm();
    d.phase_elapsed_s = std::max(0.0, now - t_phase_);
    d.ready_stable_s = 0.0;
    d.mode_switch_sent = false;
    d.waiting_offboard = (phase_ == Phase::WAIT_OFFBOARD);
    d.mode_ack_seen = mode_ack_seen_;
    d.mode_ack_result = mode_ack_result_;
    if (mode_ack_seen_)
      d.mode_ack_age_s = std::max(0.0, now - t_last_mode_ack_);

    if (d.route_valid)
    {
      d.horizontal_error_m =
          (pos_enu_.head<2>() - route_enu_.front().head<2>()).norm();
      d.horizontal_position_ok = d.horizontal_error_m <= cfg_.handover_position_tolerance_m;
      d.altitude_ok = std::abs(d.altitude_rel_m - cfg_.cruise_alt_m) <=
          cfg_.handover_alt_tolerance_m;
    }
    d.speed_ok = d.speed_mps <= cfg_.handover_max_speed_mps;
    // 地面站/遥控器切 Offboard：无需再检验定点/位置/高度/速度门槛，监听到 Offboard 且基本链路/位姿/对时就绪即可立即接管
    d.ready = d.fc_alive && d.pose_ok && clockReady(now) && d.route_valid &&
        d.main_mode == MODE_OFFBOARD;
    return d;
  }

  // 当前航段终点的到达判定：距离用与控制同一路的位置（外推后的 pos_ctrl_），
  // 与 tick 里的判定完全一致，避免日志和实际推进条件对不上。
  TargetStatus OffboardPilot::targetStatus(double now) const
  {
    TargetStatus s;
    s.route_valid = route_enu_.size() >= 2;
    s.leg = leg_;
    s.leg_count = (int)route_enu_.size();
    s.tolerance_m = cfg_.wp_reach_tol;
    s.last_reached_index = last_reached_index_;
    if (last_reached_index_ >= 0 && now >= t_last_reached_)
      s.last_reached_age_s = now - t_last_reached_;
    if (!s.route_valid)
      return s;

    s.target_index = approaching_start_ ? 0 : (leg_ + 1);
    if (s.target_index >= (int)route_enu_.size())
    {
      s.target_index = -1;
      s.mission_complete = true;
      return s;
    }
    s.distance_m = (pos_ctrl_ - route_enu_[s.target_index]).norm();
    s.within_tolerance = s.distance_m < cfg_.wp_reach_tol;
    return s;
  }

  // ---------------------------------------------------------------- 周期
  void OffboardPilot::tick(double now, std::vector<std::vector<uint8_t>> &out)
  {
    t_now_ = now;
    if (t_start_ < 0)
      t_start_ = now;

    // 先吐出接收路径上攒下的帧
    for (auto &f : outbox_)
      out.push_back(std::move(f));
    outbox_.clear();

    // 心跳
    if (now - t_last_hb_ >= 1.0 / cfg_.heartbeat_hz)
      sendHeartbeat(out, now);

    if (now - t_last_sync_request_ >= 0.2) {
      const int64_t ts1 = alignment_.request(now);
      send([&](mavlink_status_t *st, mavlink_message_t *msg) {
        mavlink_msg_timesync_pack_status(cfg_.sysid, cfg_.compid, st, msg, 0, ts1, 0, 0);
      }, out);
      t_last_sync_request_ = now;
    }
    if (!origin_.valid && now - t_last_home_request_ >= 2.0) {
      send([&](mavlink_status_t *st, mavlink_message_t *msg) {
        mavlink_msg_command_long_pack_status(
            cfg_.sysid, cfg_.compid, st, msg,
            cfg_.target_system, cfg_.target_component, MAV_CMD_REQUEST_MESSAGE, 0,
            (float)MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0);
      }, out);
      t_last_home_request_ = now;
    }

    const bool fc_alive = (t_last_fc_hb_ > -1e8) && (now - t_last_fc_hb_ < cfg_.link_timeout);
    auto sendRate = [&](uint8_t msgid, uint16_t hz) {
      send([&](mavlink_status_t *st, mavlink_message_t *msg) {
        mavlink_msg_request_data_stream_pack_status(
            cfg_.sysid, cfg_.compid, st, msg,
            cfg_.target_system, cfg_.target_component, msgid, hz, 1);
      }, out);
    };
    if (cfg_.observe_only) {
      if (cfg_.request_rates && !rates_requested_ && fc_alive) {
        rates_requested_ = true;
        sendRate(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, cfg_.rate_global_position_hz);
        sendRate(MAVLINK_MSG_ID_ATTITUDE, cfg_.rate_attitude_hz);
        sendRate(MAVLINK_MSG_ID_LOCAL_POSITION_NED, cfg_.rate_local_position_hz);
      }
      return; // NO mission upload, mode change, arming, or setpoint in observe mode.
    }

    const bool pose_ok = poseFresh(now);
    const bool timing_ok = clockReady(now) && input_ready_;

    // ---- GPS 健康判定 ----
    // 判据只有两个：GPS_RAW_INT 还在来（2Hz）、且 fix_type 够好。
    // 位置本身不在这里重算 —— 飞控 EKF 已经在融合 IMU，丢星后它会继续输出推算位置，
    // 我们只是消费 GLOBAL_POSITION_INT，并在定位不可信时停下来等。
    const bool gps_rx = (t_last_gps_ > -1e8) && (now - t_last_gps_ <= cfg_.gps_rx_timeout_s);
    const bool gps_ok = !cfg_.gps_failsafe || (gps_rx && gps_fix_type_ >= cfg_.gps_min_fix);
    if (gps_ok)
    {
      gps_valid_ = true;
      if (t_gps_good_ < -1e8)
        t_gps_good_ = now; // 连续有效的起始时刻
      t_gps_bad_ = -1e9;
    }
    else
    {
      gps_valid_ = false;
      if (t_gps_bad_ < -1e8)
        t_gps_bad_ = now; // 连续无效的起始时刻
      t_gps_good_ = -1e9;
    }

    // ---- 感知健康判定 ----
    // 连续丢帧 = 点云没进图，地图里全是"未知"，EGO 会规划出一条直线。
    // 这种失效在界面上看不出来，所以必须主动停下来。
    sensing_healthy_ = !cfg_.sensing_failsafe || !planner_ || planner_->sensingHealthy();

    // ---- 统一恢复判据：所有异常都清除了，并且稳定一段时间 ----
    const bool all_clear = gps_ok && sensing_healthy_ && timing_ok && pose_ok;
    if (all_clear)
    {
      if (t_hold_clear_ < -1e8)
        t_hold_clear_ = now;
    }
    else
    {
      t_hold_clear_ = -1e9;
    }

    if (phase_ == Phase::IDLE || phase_ == Phase::FAILED)
      return;

    // ---- 当前飞行模式（1 Hz 落盘）：offboard / 定点 / 定高 … ----
    if (now - t_last_mode_log_ >= 1.0)
    {
      t_last_mode_log_ = now;
      const bool taking_over = (phase_ == Phase::OFFBOARD_CRUISE || phase_ == Phase::HOLD) &&
                               main_mode_ == MODE_OFFBOARD;
      ALOGF("[MODE] 当前飞控模式=%s(%u/%u) armed=%d 本机接管=%s 阶段=%s 悬停原因=%s gps_fix=%u",
            mainModeName(main_mode_), unsigned(main_mode_), unsigned(sub_mode_), armed_ ? 1 : 0,
            taking_over ? "是" : "否", phaseName(phase_), holdReasonName(hold_reason_),
            unsigned(gps_fix_type_));
    }

    // 监听等待期间若链路断开，重置提频标志以便重连后自动重新提频
    if (!fc_alive && (phase_ == Phase::LINK || phase_ == Phase::WAIT_OFFBOARD))
      rates_requested_ = false;

    // Offboard 运行中若遥控器/地面站切出 Offboard，立即停止发点并回到常驻监听状态（不报错退出）
    const bool active = phase_ == Phase::OFFBOARD_CRUISE || phase_ == Phase::HOLD;
    if (active)
    {
      if (!fc_alive)
      {
        if (planner_)
          planner_->dropTrajectory();
        hold_pos_ = pos_ctrl_.allFinite() ? pos_ctrl_ : hold_pos_;
        hold_reason_ = HoldReason::NONE;
        approaching_start_ = false;
        enterPhase(Phase::WAIT_OFFBOARD, now, "飞控心跳丢失(链路断开)，退出 Offboard 接管");
        return;
      }
      if (main_mode_ != MODE_OFFBOARD)
      {
        if (planner_)
          planner_->dropTrajectory();
        hold_reason_ = HoldReason::NONE;
        t_hold_clear_ = -1e9;
        approaching_start_ = false;
        enterPhase(Phase::WAIT_OFFBOARD, now,
                   "飞控已切出 Offboard(mode=" + std::to_string(unsigned(main_mode_)) + ")，交还控制权");
        return;
      }
      if (!clockReady(now) || !pose_ok)
      {
        hold_pos_ = pos_ctrl_.allFinite() ? pos_ctrl_ : hold_pos_;
        hold_reason_ = HoldReason::SENSOR_LOST;
        t_hold_clear_ = -1e9;
        enterPhase(Phase::HOLD, now, !clockReady(now) ? "对时/时钟失效，进入安全悬停"
                                                      : "位姿数据过期，进入安全悬停");
      }
    }

    // ---------------------------------------------------------- S0 链路（不设超时）
    if (phase_ == Phase::LINK)
    {
      // 一看到飞控就先提频：默认 2Hz 位置 / 10Hz 姿态不够用（协议 2.5.1）
      if (fc_alive && cfg_.request_rates && !rates_requested_)
      {
        rates_requested_ = true;
        sendRate(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, cfg_.rate_global_position_hz);
        sendRate(MAVLINK_MSG_ID_ATTITUDE, cfg_.rate_attitude_hz);
        sendRate(MAVLINK_MSG_ID_EXTENDED_SYS_STATE, cfg_.rate_extension_hz);
        sendRate(MAVLINK_MSG_ID_LOCAL_POSITION_NED, cfg_.rate_local_position_hz);
      }
      if (!fc_alive || !origin_.valid || !have_pos_)
        return;

      // 参考航线（ENU，原点 = home）
      route_enu_.clear();
      for (const auto &w : route_)
      {
        const Eigen::Vector2d xy = geoToEnuXY(w.lat_deg, w.lon_deg, origin_);
        route_enu_.push_back(Eigen::Vector3d(xy.x(), xy.y(), w.alt_rel_m));
      }
      if (planner_)
      {
        planner_->setReferenceRoute(route_enu_);
        if (route_enu_.size() >= 2)
          planner_->setLeg(route_enu_[0], route_enu_[1], route_enu_.size() == 2);
      }
      enterPhase(Phase::WAIT_OFFBOARD, now, "HOME/位置/航线就绪，等待地面站或遥控器切入 Offboard");
      // 立即顺延检查是否已经处于 Offboard，避免多等一拍
    }

    // ----------------------------------------- S1 一直监听飞控切入 Offboard（不设超时）
    if (phase_ == Phase::WAIT_OFFBOARD)
    {
      if (fc_alive && cfg_.request_rates && !rates_requested_)
      {
        rates_requested_ = true;
        sendRate(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, cfg_.rate_global_position_hz);
        sendRate(MAVLINK_MSG_ID_ATTITUDE, cfg_.rate_attitude_hz);
        sendRate(MAVLINK_MSG_ID_EXTENDED_SYS_STATE, cfg_.rate_extension_hz);
        sendRate(MAVLINK_MSG_ID_LOCAL_POSITION_NED, cfg_.rate_local_position_hz);
      }
      if (!fc_alive || main_mode_ != MODE_OFFBOARD || !pose_ok || !clockReady(now))
        return;

      // 监听到遥控器/地面站已切入 Offboard：丢弃可能陈旧的预规划轨迹，立即发送航点轨迹
      if (planner_)
        planner_->dropTrajectory();
      t_last_setpoint_ = -1e9;
      if (leg_ + 1 >= (int)route_enu_.size())
      {
        hold_pos_ = pos_ctrl_;
        hold_reason_ = HoldReason::MISSION_DONE;
        t_hold_clear_ = -1e9;
        enterPhase(Phase::HOLD, now, "航点已全部完成，悬停等待人工接管降落");
      }
      else
      {
        hold_reason_ = HoldReason::NONE;
        // 接管点离 KML 起点较远时，先让 EGO 沿"当前位置 -> KML 起点"逐步建图飞过去，
        // 否则局部目标会落在数公里外的航段上，B 样条参数化会申请数 GiB 内存直接 bad_alloc。
        approaching_start_ = false;
        const double dist_start =
            route_enu_.empty() ? 0.0 : (pos_ctrl_ - route_enu_[0]).norm();
        if (planner_ && leg_ == 0 && route_enu_.size() >= 2 &&
            dist_start > cfg_.wp_reach_tol)
        {
          approaching_start_ = true;
          planner_->setLeg(pos_ctrl_, route_enu_[0], false);
          ALOGF("[CTRL] 当前位置距 KML 起点 %.2fm (>到达阈值 %.2fm)，先沿直线进近起点",
                dist_start, cfg_.wp_reach_tol);
        }
        enterPhase(Phase::OFFBOARD_CRUISE, now, "检测到飞控已切入 Offboard，本机开始接管巡航");
      }
      // 立即顺延进入下方发点逻辑，在同一拍内立刻发出首帧设定点
    }

    if (now - t_last_setpoint_ < 1.0 / cfg_.setpoint_hz)
      return;

    // --------------------------------- S2 Offboard 巡航与实时避障（我们的系统接管）
    if (phase_ == Phase::OFFBOARD_CRUISE)
    {
      // ---- 飞行任务异常，统一归到安全悬停 ----
      // 判据只分两类：定位不可信、感知不可信。
      // 规划失败不在这里 —— 规划层失败时本来就发悬停指令并持续重试，切状态反而停掉重试。
      // 悬停期间不规划、不避障；位置/姿态估计继续，并通过 UDP 上报。
      HoldReason why = HoldReason::NONE;
      if (!gps_ok && now - t_gps_bad_ >= cfg_.gps_loss_confirm_s)
        why = HoldReason::GPS_LOST;
      else if (!sensing_healthy_ || !timing_ok)
        why = HoldReason::SENSOR_LOST;

      if (why != HoldReason::NONE)
      {
        hold_pos_ = pos_ctrl_; // 以当前位姿为悬停点
        hold_reason_ = why;
        ++hold_count_;
        if (why == HoldReason::GPS_LOST)
          ++gps_drop_count_;
        else
          ++sensing_drop_count_;
        t_hold_clear_ = -1e9; // 恢复计时从进入悬停重新开始，不能沿用之前的
        enterPhase(Phase::HOLD, now,
                   std::string("巡航中触发安全悬停: ") + holdReasonName(why) +
                       (!sensing_healthy_ ? "(感知失效)" : "") + (!timing_ok ? "(时钟/输入失效)" : ""));
        ego_planner::QuadrotorCommand hold_cmd;
        hold_cmd.position = hold_pos_;
        hold_cmd.velocity.setZero();
        hold_cmd.acceleration.setZero();
        hold_cmd.yaw = hold_yaw_;
        hold_cmd.yaw_dot = 0.0;
        emitSetpoint(now, hold_cmd, out);
        return;
      }

      ego_planner::QuadrotorCommand cmd;
      bool ok = false;
      if (cfg_.use_planner && planner_)
        ok = planner_->step(now, pos_ctrl_, cmd);
      if (!ok)
      {
        // 规划器首帧计算中或暂时无解 → 以当前实时位姿原地悬停，绝不断流
        cmd.position = pos_ctrl_;
        cmd.velocity.setZero();
        cmd.acceleration.setZero();
        cmd.yaw = hold_yaw_;
        cmd.yaw_dot = 0.0;
        ALOGF("[CTRL] 规划器本拍无指令 -> 保底悬停: pos=(%.3f,%.3f,%.3f) leg=%d",
              pos_ctrl_.x(), pos_ctrl_.y(), pos_ctrl_.z(), leg_);
      }
      if (!emitSetpoint(now, cmd, out))
        return;

      // 区分 EGO 轨迹指令与巡航阶段的保底悬停，供运行日志核对输出来源。
      if (ok && cmd.trajectory_flag == ego_planner::TRAJECTORY_STATUS_READY)
        ++planner_setpoints_;
      else
        ++cruise_hold_setpoints_;

      // 航点到达由本地位置判定；推进本地航段并更新规划目标。
      if (have_pos_ && approaching_start_ && route_enu_.size() >= 2)
      {
        // 进近段完成：已到 KML 起点附近，无缝切为正式航线 0 -> 1。
        const double d0 = (pos_ctrl_ - route_enu_[0]).norm();
        if (d0 < cfg_.wp_reach_tol)
        {
          approaching_start_ = false;
          leg_ = 0;
          ALOGF("[CTRL] 已进近到 KML 起点: 距离=%.3fm (<到达阈值 %.2fm) -> 切入正式航段 %d",
                d0, cfg_.wp_reach_tol, leg_);
          if (planner_)
            planner_->setLeg(route_enu_[0], route_enu_[1], route_enu_.size() == 2);
        }
      }
      else if (leg_ + 1 < (int)route_enu_.size() && have_pos_)
      {
        if ((pos_ctrl_ - route_enu_[leg_ + 1]).norm() < cfg_.wp_reach_tol)
        {
          leg_++;
          last_reached_index_ = leg_ - 1; // 与 [CTRL] 的"到达航点 N"编号一致
          t_last_reached_ = now;
          ALOGF("[CTRL] 到达航点 %d: pos=(%.3f,%.3f,%.3f) -> 进入航段 %d%s", leg_ - 1,
                pos_ctrl_.x(), pos_ctrl_.y(), pos_ctrl_.z(), leg_,
                leg_ + 1 >= (int)route_enu_.size() ? " (最后一段)" : "");
          if (leg_ + 1 < (int)route_enu_.size())
          {
            if (planner_)
              planner_->setLeg(route_enu_[leg_], route_enu_[leg_ + 1], leg_ + 2 == (int)route_enu_.size());
          }
          else
          {
            // 最后航点已返回 KML 起点：保持巡航高度，等地面站/遥控器接管降落。
            hold_pos_ = pos_ctrl_;
            hold_reason_ = HoldReason::MISSION_DONE;
            ++hold_count_;
            t_hold_clear_ = -1e9;
            enterPhase(Phase::HOLD, now, "已返回 KML 起点，任务完成，悬停等待人工接管");
          }
        }
      }
      return;
    }

    // ----------------------------- S2b 安全悬停（异常或任务完成，仍在 Offboard 内）
    if (phase_ == Phase::HOLD)
    {
      if (!have_pos_)
      {
        // Do not terminate the service when one position sample is stale.
        ego_planner::QuadrotorCommand cmd;
        cmd.position = hold_pos_.allFinite() ? hold_pos_ : Eigen::Vector3d::Zero();
        cmd.velocity.setZero();
        cmd.acceleration.setZero();
        cmd.yaw = hold_yaw_;
        cmd.yaw_dot = 0.0;
        emitSetpoint(now, cmd, out);
        return;
      }

      // 原地悬停：冻结进入悬停那一刻的位置和航向。
      // 这里**不做任何规划** —— 数据已经不可信，继续避障等于盲飞。
      // 位置/姿态估计仍在跑（航位推算在 onGlobalPositionInt 里更新），由上层上报。
      ego_planner::QuadrotorCommand cmd;
      cmd.position = hold_pos_;
      cmd.velocity.setZero();
      cmd.acceleration.setZero();
      cmd.yaw = hold_yaw_;
      cmd.yaw_dot = 0.0;
      if (!emitSetpoint(now, cmd, out))
        return;

      // 异常全部清除并稳定 -> 丢掉过期轨迹，回到巡航。
      // 任务完成（MISSION_DONE）不在此列：那是有意停机，等人工接管。
      if (hold_reason_ != HoldReason::MISSION_DONE && all_clear &&
          now - t_hold_clear_ >= cfg_.hold_recover_confirm_s)
      {
        if (planner_)
          planner_->dropTrajectory();
        hold_reason_ = HoldReason::NONE;
        enterPhase(Phase::OFFBOARD_CRUISE, now,
                   "异常已清除并稳定 " + std::to_string(cfg_.hold_recover_confirm_s) + "s，恢复巡航");
      }
      return;
    }
  }

} // namespace ego_onboard
