#ifndef _ONBOARD_OFFBOARD_PILOT_H_
#define _ONBOARD_OFFBOARD_PILOT_H_

// 板载 Offboard 飞行主控 —— 把我们的规划系统接到飞控协议上。
//
// 采用「地面站/遥控器切 Offboard，板载常驻监听并立即接管巡航」形态：
//   S0 链路      : 发心跳 / 对时 / 提频 / 等 HOME 与位置（不设超时）
//   S1 监听等待  : 不做高度/速度/定点门槛检验、不发切模式命令；持续监听飞控切入 Offboard（不设超时）
//   S2 巡航/避障 : 监听到飞控已切入 Offboard 后，立即发送 EGO 避障轨迹设定点推进航点
//   S3 收尾/保持 : 异常时在 Offboard 内安全悬停并等待恢复；任务完成悬停；遥控器切出 Offboard 后回到监听等待
//
// 规划层通过 PlannerIO 接口接入，便于离线用假规划器验证整条时序。

#include <cstdint>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Eigen>
#include <ego_core/trajectory_tracker.h>
#include <sensor/lidar_types.h>
#include "mavlink/fcu_interface.h"
#include "mavlink/mavlink_codec.h"
#include "onboard/gps_dead_reckoning.h"
#include "onboard/time_alignment.h"

namespace ego_onboard
{
  using namespace ego_mav; // 本模块内部直接用协议层的名字

  // 航点（经纬高：高度是相对起飞点）
  struct GeoWaypoint
  {
    double lat_deg = 0, lon_deg = 0, alt_rel_m = 0;
  };

  // 规划层接口：由我们的 EGO 栈实现；测试里用假的实现即可验证时序
  struct PlannerIO
  {
    virtual ~PlannerIO() {}
    // 参考航线（局部 ENU，原点 = home）
    virtual void setReferenceRoute(const std::vector<Eigen::Vector3d> &) {}
    // 当前航段终点（局部 ENU）
    virtual void setLegGoal(const Eigen::Vector3d &) {}
    virtual void setLeg(const Eigen::Vector3d &, const Eigen::Vector3d &end, bool) { setLegGoal(end); }
    // 新位姿（来自飞控）
    virtual void onPose(const ego_sensor::TimedPose &pose) = 0;
    // 原始雷达坐标系点云；采样时间已映射到共同轴，由适配层逐点去畸变。
    virtual void onScanFrame(const ego_sensor::LidarFrame &frame) = 0;
    // 推进一拍规划，输出飞控指令；返回 false 表示暂时没有可用轨迹
    virtual bool step(double now, const Eigen::Vector3d &cur_pos,
                      ego_planner::QuadrotorCommand &cmd) = 0;
    // 丢弃当前轨迹（例如丢星悬停后恢复，旧轨迹已经过期）。
    // 默认什么都不做，假规划器不必实现。
    virtual void dropTrajectory() {}
    // 时钟不连续（PTP/NTP 步进、飞控重启）：位姿历史与在途点云帧已不可信；
    // 地图像素是世界系坐标，仍然有效，所以只清这两类状态，不重建地图。
    virtual void resetClockState() { dropTrajectory(); }
    // 感知是否健康。连续丢帧 = 点云没进图，避障已经形同虚设，必须停下来。
    // 默认 true，假规划器不必实现。
    virtual bool sensingHealthy() const { return true; }
  };

  // 进入安全悬停的原因。
  enum class HoldReason
  {
    NONE = 0,
    GPS_LOST,     // 定位失效
    SENSOR_LOST,  // 感知失效
    MISSION_DONE, // 最后一个航点完成，悬停等待人工接管
  };
  const char *holdReasonName(HoldReason r);

  enum class Phase
  {
    IDLE = 0,
    LINK,            // 一直监听飞控心跳 / HOME / 位置（不设超时）
    WAIT_OFFBOARD,   // 一直监听地面站/遥控器切入 Offboard（不设超时、不发切模式命令）
    OFFBOARD_CRUISE, // 监听到 Offboard 后立即发送航点轨迹并持续避障
    HOLD,            // 安全悬停：任务异常 / 任务完成都停在这里
    FAILED,          // 失败（err_ 里有原因）
  };
  const char *phaseName(Phase p);

  struct HandoverDiagnostics
  {
    bool fc_alive = false;
    bool armed = false;
    uint8_t main_mode = 0, sub_mode = 0;
    bool pose_ok = false, timing_ok = false, sensing_ok = false;
    bool gps_rx = false, gps_ok = false;
    uint8_t gps_fix_type = 0;
    bool route_valid = false, horizontal_position_ok = false, altitude_ok = false, speed_ok = false;
    double horizontal_error_m = std::numeric_limits<double>::quiet_NaN();
    double altitude_rel_m = std::numeric_limits<double>::quiet_NaN();
    double speed_mps = std::numeric_limits<double>::quiet_NaN();
    bool ready = false;
    double phase_elapsed_s = 0.0, ready_stable_s = 0.0;
    bool mode_switch_sent = false, waiting_offboard = false;
    bool mode_ack_seen = false;
    uint8_t mode_ack_result = 255;
    double mode_ack_age_s = -1.0;
  };

  // 飞控上报的原始定位样本（日志溯源用）。
  // 位置语义来自 GLOBAL_POSITION_INT，这里保留解码后的原始字段和整帧字节，
  // 便于和 fcu_rx.bin / comm_raw.log 对齐核对。
  struct FcuPositionSample
  {
    bool valid = false;
    uint32_t msgid = 0;
    uint32_t time_boot_ms = 0;
    int32_t lat_e7 = 0, lon_e7 = 0;   // degE7
    int32_t alt_mm = 0, rel_alt_mm = 0; // 海拔 / 相对起飞点（mm）
    int16_t vx_cms = 0, vy_cms = 0, vz_cms = 0; // NED 速度（cm/s）
    std::string frame_hex;            // 最近一帧 MAVLink 原始字节
  };

  // 目标点到达判定（当前航段终点 = route_enu_[leg+1]）。
  struct TargetStatus
  {
    bool route_valid = false;
    bool mission_complete = false;    // 所有航段已完成
    int leg = 0;
    int leg_count = 0;
    int target_index = -1;            // 当前目标航点下标
    double distance_m = std::numeric_limits<double>::quiet_NaN();
    double tolerance_m = 0.0;
    bool within_tolerance = false;    // 本采样是否已进入到达判定
    int last_reached_index = -1;      // 最近一次判定到达的航点下标
    double last_reached_age_s = -1.0; // 距上次判定到达的时间
  };

  class OffboardPilot
  {
  public:
    struct Config
    {
      // 身份
      uint8_t sysid = 245;          // 板载计算机
      uint8_t compid = 1;
      uint8_t target_system = 1;    // 飞机 ID
      uint8_t target_component = 1;
      // 时序
      double heartbeat_hz = 1.0;
      double link_timeout = 3.0;     // 多久收不到飞控心跳算失联
      double pre_offboard_stream_s = 1.5; // 切 Offboard 前连续预发 setpoint 的时长
      // 任务
      double cruise_alt_m = 50.0; // 仅用于地面站起飞后接管的高度检查
      double handover_alt_tolerance_m = 2.0;      // 接管高度允许误差
      double handover_position_tolerance_m = 5.0; // 接管水平位置允许误差
      double handover_stable_s = 1.5;             // 高度/位置和悬停速度连续满足的时间
      double handover_max_speed_mps = 0.3;        // 认为已悬停的最大三维速度
      double wp_reach_tol = 1.5;     // 航点到达判定
      // 规划
      bool use_planner = true;       // false = 只跑时序（离线验证用）

      // 提频（协议 2.5.1：req_stream_id 填 = 报文ID）
      uint16_t rate_global_position_hz = 50; // 33
      uint16_t rate_attitude_hz = 100;       // 30
      uint16_t rate_extension_hz = 10;       // 245 EXTENDED_SYS_STATE
      uint16_t rate_local_position_hz = 30;  // 32 LOCAL_POSITION_NED（用于零点平移标定）
      bool request_rates = true;

      // ---- 飞行任务异常 -> 安全悬停 ----
      bool gps_failsafe = true;
      uint8_t gps_min_fix = 3;            // fix_type >= 3 才算有效定位（0/1 无定位，2 仅 2D）
      double gps_loss_confirm_s = 0.5;    // 连续无效多久判丢星（GPS_RAW_INT 是 2Hz）
      double gps_rx_timeout_s = 2.0;      // 收不到 GPS_RAW_INT 也按丢星处理
      bool sensing_failsafe = true;       // 连续丢帧（点云进不了图）-> 悬停

      // 异常全部清除后，稳定多久才恢复巡航
      double hold_recover_confirm_s = 2.0;

      // 输出形态：位置 + yaw 必发；速度前馈可选。
      bool velocity_feedforward = false; // 是否在 setpoint 里带速度前馈
      bool observe_only = false;         // true = 只观察/记录，不切模式、不发 setpoint
      double pose_timeout_s = 0.25;      // 位姿超过多久算不新鲜
      double position_extrapolation_s = 0.25; // 单帧位置+速度外推的有效时长；新位置立即换锚点
      double setpoint_hz = 20.0;         // setpoint 发送频率
      
    };

    void setPlanner(PlannerIO *p) { planner_ = p; }
    void setConfig(const Config &c) { cfg_ = c; PoseAssemblerConfig pc; pc.max_position_extrapolation_s=c.position_extrapolation_s; pose_asm_.setConfig(pc); }
    const Config &config() const { return cfg_; }

    // 航线以「第 1 个航点 = 起飞点」约定传入（与 KML 一致）
    // 进入 LINK 阶段；t_start_ = -1 表示还没开始正式巡航计时
    void start(const std::vector<GeoWaypoint> &route);
    // 观察模式：只收报文、跟踪状态，不切 Offboard、不发 setpoint
    void startObserving() { cfg_.observe_only = true; phase_ = Phase::LINK; t_start_ = -1; }
    // 由主循环每拍注入统一时钟（tick 与报文处理都用这个时刻）
    void setReceiveTime(double now) { t_now_ = now; }
    // 外部依赖（雷达/地图/任务）是否就绪；false 时不会进入接管
    void setInputReady(bool ready) { input_ready_ = ready; }
    const TimeAlignment &timeAlignment() const { return alignment_; }
    // 当前用于控制的位姿是否新鲜：时间未超时、可外推、位置/姿态都在有效期内
    bool poseFresh(double now) const {
      Eigen::Vector3d predicted;
      // 位姿时间由 TIMESYNC 映射得到，可能与本拍 now 相差亚微秒；同一时刻视为有效。
      return have_pos_ && now + 1e-6 >= latest_pose_.t &&
        now-latest_pose_.t <= cfg_.pose_timeout_s &&
        latest_pose_.position_anchor.positionAt(now,predicted) &&
        now-t_last_pos_ <= cfg_.position_extrapolation_s && now-t_last_att_ <= cfg_.pose_timeout_s;
    }
    // 飞控校时是否已收敛（样本足够且未超时）
    bool clockReady(double now) const { return alignment_.valid(now); }
    // 外部要求停止：直接进入 FAILED 并记录原因
    void stop(const std::string &why) { fail(why); }
    // 由 TIMESYNC 估计出的飞控 UTC 时间（未对时前为 0）
    double fcuUnixTime() const { return fcu_unix_; }


    // 飞控下行字节（TCP/UDP 收上来的原始流）
    // 只做解析和状态更新，需要回应答的帧先攒在 outbox_，tick 时统一 flush
    void onMavlinkBytes(const uint8_t *data, size_t len);

    // 周期调用：推进状态机，输出待发送的完整 MAVLink 帧
    void tick(double now, std::vector<std::vector<uint8_t>> &out);

    Phase phase() const { return phase_; }
    bool armed() const { return armed_; }
    uint8_t mainMode() const { return main_mode_; }
    uint8_t subMode() const { return sub_mode_; }
    // 当前飞控主模式的可读名字（OFFBOARD / POS_HOLD(定点) / ALT_HOLD(定高) …）
    const char *flightModeName() const { return mainModeName(main_mode_); }
    HandoverDiagnostics handoverDiagnostics(double now) const;
    const GeoOrigin &origin() const { return origin_; }
    int currentLeg() const { return leg_; }
    int routeSize() const { return (int)route_.size(); }
    // 飞控原始定位（GLOBAL_POSITION_INT）最近样本，含整帧 MAVLink 字节
    const FcuPositionSample &fcuPositionRaw() const { return fcu_raw_; }
    // 当前航段终点的到达判定（含最近一次到达事件）
    TargetStatus targetStatus(double now) const;
    const char *lastError() const { return err_.c_str(); }
    // 最近一次用于控制的实时位姿（局部 ENU，已按姿态流外推）。
    // 感知层用它确定传感器所在位置（合成点云 / 建图观测点都以此为准）。
    const ego_sensor::TimedPose &latestPose() const { return latest_pose_; }
    bool hasPosition() const { return have_pos_; }
    // 最近一帧 GLOBAL_POSITION_INT 直接换算出的 ENU 位置（未按姿态流外推）
    const Eigen::Vector3d &globalPositionEnu() const { return pos_enu_; }
    // HOME-ENU 到飞控 LOCAL_NED 的平移（诊断/测试用）
    const Eigen::Vector3d &localNedOffset() const { return lpn_offset_; }
    bool localNedOffsetValid() const { return lpn_offset_valid_; }
    // GPS 健康状态（诊断用）
    bool gpsValid() const { return gps_valid_; }
    uint8_t gpsFixType() const { return gps_fix_type_; }
    // 飞行任务异常 / 安全悬停（诊断用）
    bool holding() const { return phase_ == Phase::HOLD; }
    HoldReason holdReason() const { return hold_reason_; }
    int holdCount() const { return hold_count_; }           // 累计进悬停次数
    int gpsDropCount() const { return gps_drop_count_; }    // 其中定位引起的
    int sensingDropCount() const { return sensing_drop_count_; } // 其中感知引起的
    uint64_t plannerSetpoints() const { return planner_setpoints_; }
    uint64_t cruiseHoldSetpoints() const { return cruise_hold_setpoints_; }
    const Eigen::Vector3d &holdPosition() const { return hold_pos_; }
    // 丢星后的推算经纬高（只用于上报/判点，不参与控制）；age_s = 距最后一次有效定位
    bool gpsEstimate(GeoFix &fix, double &age_s) const { return reckoner_.estimate(t_now_, fix, age_s); }
    // 静态诊断：各报文解析/CRC 统计
    uint64_t crcErrors() const { return parser_.crcErrors(); }
    const std::map<uint32_t, uint64_t> &crcErrorsByMsgid() const { return parser_.crcErrorsByMsgid(); }
    bool fcuUsingV2() const { return fcu_v2_; }

  private:
    // 各报文处理
    void onHeartbeat(const mavlink_heartbeat_t &hb, double now);
    void onHomePosition(const mavlink_home_position_t &hp);
    void onGlobalPositionInt(const mavlink_global_position_int_t &g);
    void onLocalPositionNed(const mavlink_local_position_ned_t &p);
    void onGpsRawInt(const mavlink_gps_raw_int_t &g);
    void onAttitude(const mavlink_attitude_t &a);
    void onCommandAck(const mavlink_command_ack_t &ack);

    // 发送辅助：始终严格按 MAVLink v2 (0xFD + 末尾零截断) 发送。
    // 飞控上电默认 v1，收到 v2 HEARTBEAT 后自动切至 v2 且不再支持 v1；
    // 始终发送 v2 可同时覆盖上电自动切 v2 及飞控已在 v2 状态重启的场景。
    // 生成库的 pack_status 用 tx_status_ 递增 seq，并默认输出 v2。
    template <typename Pack>
    void send(Pack pack, std::vector<std::vector<uint8_t>> &out)
    {
      mavlink_message_t msg{};
      pack(&tx_status_, &msg);
      auto frame = encodeFrame(msg);
      if (!frame.empty())
        out.push_back(std::move(frame));
    }
    bool emitSetpoint(double now, const ego_planner::QuadrotorCommand &cmd, std::vector<std::vector<uint8_t>> &out);
    void sendHeartbeat(std::vector<std::vector<uint8_t>> &out, double now);
    void fail(const std::string &why);
    // 统一阶段迁移入口：写算法日志（含原因、模式、链路/位姿/对时状态）
    void enterPhase(Phase next, double now, const std::string &why);

    Config cfg_;
    PlannerIO *planner_ = nullptr;
    Parser parser_;
    mavlink_status_t tx_status_{}; // 发送侧状态：持有 current_tx_seq（v2 输出）
    bool fcu_v2_ = false; // 自动跟随目标飞控使用的 MAVLink 协议版本（v1 / v2）
    // 接收路径上攒下的待发帧（tick 时统一 flush）
    std::vector<std::vector<uint8_t>> outbox_;
    double t_now_ = 0.0;  // 本拍统一时钟（由 setReceiveTime/tick 注入）

    Phase phase_ = Phase::IDLE;
    GeoOrigin origin_;
    TimeAlignment alignment_;
    double t_last_home_request_ = -1e9;  // 上次请求 HOME_POSITION 的时刻
    double t_last_sync_request_ = -1e9, t_last_pos_ = -1e9, t_last_att_ = -1e9; // 上次 TIMESYNC / 位置 / 姿态
    double last_pos_boot_ = -1, last_att_boot_ = -1, fcu_unix_ = 0;
    bool input_ready_ = true;

    PoseAssembler pose_asm_;

    std::vector<GeoWaypoint> route_;      // 经纬高（含起飞点）
    std::vector<Eigen::Vector3d> route_enu_; // 同一条航线的局部 ENU 表示

    SetpointConfig sp_cfg_;    // setpoint 报文格式（坐标系/类型/掩码）
    int leg_ = 0;              // 当前航段序号（route_[leg_] -> route_[leg_+1]）
    // 接管点离 KML 起点较远时为 true：当前航段是"当前位置 -> KML 起点"的进近段，
    // 到达后无缝切回正式航线 route_[0] -> route_[1]，避免把数公里外的首点当局部目标。
    bool approaching_start_ = false;

    FcuPositionSample fcu_raw_; // 最近一帧飞控原始定位（日志溯源）
    int last_reached_index_ = -1;  // 最近一次判定到达的航点下标
    double t_last_reached_ = -1e9; // 最近一次判定到达的时刻

    double t_start_ = 0.0;  // 本次任务开始时刻
    double t_phase_ = 0.0;  // 进入当前阶段的时刻
    double t_handover_candidate_ = -1e9;
    double t_last_hb_ = -1e9;
    double t_last_fc_hb_ = -1e9;
    double t_last_mode_log_ = -1e9; // [MODE] 行 1 Hz 节流
    double t_last_setpoint_ = -1e9;
    uint64_t planner_setpoints_ = 0, cruise_hold_setpoints_ = 0;
    double t_cmd_sent_ = -1e9;
    uint16_t last_cmd_ = 0;
    bool mode_switch_sent_ = false; // 是否已发过切 Offboard 的 COMMAND_LONG
    bool waiting_offboard_ = false; // 已请求切换，正在等飞控确认
    bool mode_ack_seen_ = false;
    uint8_t mode_ack_result_ = 255;
    double t_last_mode_ack_ = -1e9;
    bool rates_requested_ = false;  // 是否已发过提频请求（只发一次）
    double hold_yaw_ = 0.0;         // 悬停时保持的偏航角

    bool armed_ = false;
    uint8_t main_mode_ = 0, sub_mode_ = 0;
    Eigen::Vector3d pos_enu_ = Eigen::Vector3d::Zero();  // 位置流原值（2Hz，滞后）
    Eigen::Vector3d pos_ctrl_ = Eigen::Vector3d::Zero(); // 外推后（10Hz），供规划/判点用
    ego_sensor::TimedPose latest_pose_;                  // 同 pos_ctrl_，但带姿态
    bool have_pos_ = false;
    // 内部 HOME-ENU -> 飞控 LOCAL_NED 的固定平移（GPI 与 LPN 同刻配对求得）。
    // 发往 MAV_FRAME_LOCAL_NED 的位置必须加上它，否则气压漂移会造成固定掉高。
    Eigen::Vector3d lpn_offset_ = Eigen::Vector3d::Zero();
    bool lpn_offset_valid_ = false;

    // GPS 健康监测
    uint8_t gps_fix_type_ = 0;
    uint8_t gps_sats_ = 0;
    bool gps_valid_ = false;       // 当前是否判定为"有效定位"
    double t_last_gps_ = -1e9;     // 最近一次收到 GPS_RAW_INT
    double t_gps_bad_ = -1e9;      // 开始连续无效的时刻
    double t_gps_good_ = -1e9;     // 开始连续有效的时刻

    // 安全悬停
    Eigen::Vector3d hold_pos_ = Eigen::Vector3d::Zero(); // 悬停点
    HoldReason hold_reason_ = HoldReason::NONE;
    int hold_count_ = 0;
    int gps_drop_count_ = 0;
    int sensing_drop_count_ = 0;
    double t_hold_clear_ = -1e9; // 所有异常都清除的起始时刻
    bool sensing_healthy_ = true; // 最近一次查询到的感知健康状态
    GpsDeadReckoner reckoner_;   // 丢星后的短时航位推算（只用于上报）

    std::string err_;
  };

} // namespace ego_onboard

#endif
