#include "onboard/ego_planner_adapter.h"
#include "onboard/algo_log.h"

#include <ego_core/planner_log.h>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace ego_onboard
{

  namespace
  {
    double msSince(const std::chrono::steady_clock::time_point &t0)
    {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }
    // ego_planner_core 的日志桥：把核心库的步骤日志转发进算法日志文件
    void plannerLogBridge(const char *line) { ALOGF("%s", line); }
  } // namespace

  EgoPlannerAdapter::EgoPlannerAdapter() {}
  EgoPlannerAdapter::~EgoPlannerAdapter() {}

  void EgoPlannerAdapter::init(const EgoPlannerAdapterConfig &cfg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    cfg_ = cfg;
    inited_ = true;
    ego_planner::setPlannerLogSink(&plannerLogBridge);
    // 只存配置，**不建图**：高度带的基准是"开始导航那一帧"的实际高度，
    // 现在还不知道，等第一次 step() 拿到 cur_pos.z() 再建。
    clearState();
    ALOGF("[EGO] 规划适配器初始化: resolution=%.2fm map=%.0fx%.0fm update_range=%.1f/%.1fm inflation=%.2fm "
          "alt_band=[%.1f,%.1f]m max_vel=%.2f max_acc=%.2f horizon=%.2f ctrl_pt_dist=%.2f replan=%.2fs "
          "local_target_speed=%.2f goal_tol=%.2f astar_pool=(%d,%d,%d) strict_pose=%d",
          cfg_.resolution, cfg_.map_size_xy.x(), cfg_.map_size_xy.y(),
          cfg_.occupancy_update_range_xy, cfg_.occupancy_update_range_z, cfg_.obstacles_inflation,
          cfg_.min_flight_height, cfg_.altitude_band_half, cfg_.max_vel, cfg_.max_acc,
          cfg_.planning_horizon, cfg_.ctrl_pt_dist, cfg_.replan_period,
          cfg_.local_target_speed, cfg_.goal_tolerance,
          cfg_.astar_pool_size.x(), cfg_.astar_pool_size.y(), cfg_.astar_pool_size.z(),
          cfg_.strict_pose_coverage ? 1 : 0);
  }

  void EgoPlannerAdapter::reset()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!inited_)
      return;
    // 重新分配占据缓冲 = 清空上一趟任务留下的障碍（insert-only 地图不会自己遗忘）
    clearState();
  }

  void EgoPlannerAdapter::clearState()
  {
    grid_map_.reset();
    z_ref_ = 0.0;

    route_.clear();
    route_cum_.clear();
    route_total_ = 0.0;
    leg_start_s_ = leg_end_s_ = 0.0;
    leg_last_ = false;
    leg_log_init_ = false;

    have_traj_ = false;
    braking_ = true;
    have_cmd_ = false;
    collides_ahead_ = false;
    collision_pt_.setZero();
    collision_t_ = -1.0;
    avoidance_active_ = false;
    consecutive_plan_fails_ = 0;
    t_last_map_log_ = -1e9;
    last_plan_ = -1e9;
    last_safety_ = -1e9;

    pose_buf_ = ego_sensor::PoseBuffer();
    last_pose_.setZero();
    last_pose_yaw_ = 0.0;
    last_recenter_.setZero();
    have_pose_ = false;

    stats_ = Stats();
    newest_pose_time_ = last_scan_time_ = -1e9;
    pose_buf_.setStrictCoverage(cfg_.strict_pose_coverage);
  }

  // 把 B 样条优化后的控制点逐个写进日志（排查"绕没绕开、绕到哪"最直接）
  void EgoPlannerAdapter::logTrajectory(const char *tag) const
  {
    if (traj_.pos_pts.cols() == 0)
      return;
    ALOGF("[BSPLINE] %s: 控制点=%d 阶数=%d 时长=%.3fs start_time=%.3f traj_id=%d",
          tag, (int)traj_.pos_pts.cols(), traj_.order, traj_.duration, traj_.start_time, traj_.traj_id);
    for (int i = 0; i < traj_.pos_pts.cols(); ++i)
      ALOGF("[BSPLINE]   P%02d = (%.4f, %.4f, %.4f)", i,
            traj_.pos_pts(0, i), traj_.pos_pts(1, i), traj_.pos_pts(2, i));
  }

  void EgoPlannerAdapter::prepareMap(double reference_height) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!grid_map_) buildMap(reference_height);
  }

  // 时钟不连续：位姿的绝对时间已不可信，清空位姿缓冲并丢弃当前轨迹。
  // 栅格地图保持不动——已插入的点都是世界系坐标，与时间映射无关。
  void EgoPlannerAdapter::clearPoseHistory() {
    std::lock_guard<std::mutex> lk(mtx_);
    pose_buf_ = ego_sensor::PoseBuffer();
    pose_buf_.setStrictCoverage(cfg_.strict_pose_coverage);
    last_pose_.setZero();
    have_pose_ = false;
    newest_pose_time_ = -1e9;
    have_traj_ = false;
    braking_ = true;
    have_cmd_ = false;
    stats_.trajectory_active = false;
    collides_ahead_ = false;
    last_plan_ = -1e9;
  }
  bool EgoPlannerAdapter::frameCovered(const ego_sensor::LidarFrame &frame) const {
    std::lock_guard<std::mutex> lk(mtx_);
    if (frame.points.empty()) return false;
    ego_sensor::TimedPose p;
    return pose_buf_.poseAt(frame.t_base, p) &&
           pose_buf_.poseAt(frame.t_base + frame.points.back().t_rel, p);
  }

  void EgoPlannerAdapter::buildMap(double z_ref)
  {
    z_ref_ = z_ref;

    // 固定地板模式的下界表示膨胀后的机体中心最低高度；旧配置保留自动模式。
    const double band_lo = cfg_.use_fixed_virtual_floor ? cfg_.virtual_floor_height :
        std::max(z_ref - cfg_.max_descent_below_ref, cfg_.min_flight_height);
    const double band_hi = z_ref + cfg_.altitude_band_half;

    // 地图 z 窗口 = 高度带再外扩 margin
    // 滚动窗口只平移 x/y
    const double map_z_lo = band_lo - cfg_.map_margin_z;
    const double z_size = (band_hi + cfg_.map_margin_z) - map_z_lo;

    grid_map_.reset(new GridMap);
    grid_map_->initMap(cfg_.resolution,
                       Eigen::Vector3d(cfg_.map_size_xy.x(), cfg_.map_size_xy.y(), z_size),
                       Eigen::Vector3d(cfg_.occupancy_update_range_xy, cfg_.occupancy_update_range_xy,
                                       cfg_.occupancy_update_range_z),
                       cfg_.obstacles_inflation,
                       band_hi + cfg_.map_margin_z, // 天花板：交给 initMap 夹到地图顶
                       map_z_lo,                    // 地图底
                       cfg_.local_map_margin, "world");
    // GridMap fills ground_id..ground_id+inf_step inclusively. Place the
    // backing plane below the desired free boundary by inflation plus one
    // voxel, so a configured 2 m floor becomes free at 2 m, not at 5 m.
    const double floor_padding = (std::ceil(cfg_.obstacles_inflation / cfg_.resolution) + 1.0) * cfg_.resolution;
    grid_map_->setVirtualGroundHeight(cfg_.use_fixed_virtual_floor ? band_lo - floor_padding : band_lo);
    if (cfg_.use_fixed_virtual_floor)
      grid_map_->setMinimumCenterHeight(band_lo);

    ego_planner::EgoLocalPlannerConfig pcfg;
    pcfg.max_vel = cfg_.max_vel;
    pcfg.max_acc = cfg_.max_acc;
    pcfg.ctrl_pt_dist = cfg_.ctrl_pt_dist;
    pcfg.planning_horizon = cfg_.planning_horizon;
    pcfg.astar_pool_size = cfg_.astar_pool_size;
    pcfg.opt.lambda_smooth = 1.0;
    pcfg.opt.lambda_collision = 0.5;
    pcfg.opt.lambda_feasibility = 0.1;
    pcfg.opt.lambda_fitness = 1.0;
    pcfg.opt.dist0 = cfg_.obstacle_clearance;
    pcfg.opt.swarm_clearance = cfg_.obstacle_clearance;
    pcfg.opt.max_vel = pcfg.max_vel;
    pcfg.opt.max_acc = pcfg.max_acc;

    planner_.init(pcfg);
    planner_.setEnvironment(grid_map_);

    ALOGF("[EGO] 建图完成: z_ref=%.2fm 高度带=[%.2f,%.2f]m 地图Z范围底=%.2fm 分辨率=%.2fm 膨胀=%.2fm "
          "局部地图边距=%d 滚动窗口=%.0fx%.0fm",
          z_ref, band_lo, band_hi, map_z_lo, cfg_.resolution, cfg_.obstacles_inflation,
          cfg_.local_map_margin, cfg_.map_size_xy.x(), cfg_.map_size_xy.y());

    tracker_ = ego_planner::TrajectoryTracker();
    tracker_.setTimeForward(cfg_.time_forward);
    scan_asm_.setExtrinsic(cfg_.extrinsic);

    // 轨迹状态清零
    have_traj_ = false;
    braking_ = true;
    have_cmd_ = false;
    collides_ahead_ = false;
    last_plan_ = -1e9;
    last_safety_ = -1e9;
  }

  // 航段
  void EgoPlannerAdapter::setLeg(const Eigen::Vector3d &start, const Eigen::Vector3d &end, bool is_last)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    route_.clear();
    route_.push_back(start);
    route_.push_back(end);
    route_cum_.resize(2);
    route_cum_[0] = 0.0;
    route_cum_[1] = (end - start).norm();
    route_total_ = route_cum_[1];

    // 两点的航段：s ∈ [0, |A→B|]
    leg_start_s_ = 0.0;
    leg_end_s_ = route_total_;
    leg_last_ = is_last;

    // 新航段，旧轨迹作废；下一拍立即重规划。
    // 保留 last_cmd_.yaw 防偏航跳变，但必须清零残留速度/加速度，避免切航段或刚接管时沿旧方向倒飞。
    last_cmd_.velocity.setZero();
    last_cmd_.acceleration.setZero();
    have_traj_ = false;
    stats_.trajectory_active = false;
    braking_ = true;
    collides_ahead_ = false;
    avoidance_active_ = false;
    consecutive_plan_fails_ = 0;
    last_plan_ = -1e9;
    last_safety_ = -1e9;
    ALOGF("[EGO] 切换航段: A=(%.3f,%.3f,%.3f) B=(%.3f,%.3f,%.3f) 长度=%.3fm 最后一段=%d",
          start.x(), start.y(), start.z(), end.x(), end.y(), end.z(), route_total_, is_last ? 1 : 0);

    // 长航段采样：KML 相邻航点距离超过前视距离时，规划器会沿 A->B 以
    // planning_horizon 为步长逐点推进局部目标。这里把整段采样位置一次性打印出来，
    // 便于离线核对长航段被切成哪些前视点；这些点不是新的飞控航点。
    const double sample_step = std::max(0.5, cfg_.planning_horizon);
    const bool leg_changed = !leg_log_init_ ||
        (start - leg_log_a_).norm() > 1e-6 || (end - leg_log_b_).norm() > 1e-6 ||
        is_last != leg_log_last_;
    if (leg_changed)
    {
      leg_log_init_ = true;
      leg_log_a_ = start;
      leg_log_b_ = end;
      leg_log_last_ = is_last;
    }
    if (leg_changed && route_total_ > sample_step + 1e-6)
    {
      const int n = (int)std::floor(route_total_ / sample_step + 1e-9);
      const int stride = std::max(1, (n + 39) / 40);
      ALOGF("[LEG] 航段采样: 长度=%.2fm 步长=%.2fm 中间点=%d 日志步进=%d", route_total_, sample_step, n, stride);
      const Eigen::Vector3d dir = (end - start) / route_total_;
      for (int i = 1; i <= n; i += stride)
      {
        const double s = sample_step * i;
        if (route_total_ - s < 1e-6)
          break; // 终点 B 已由"切换航段"行给出
        const Eigen::Vector3d p = start + dir * s;
        ALOGF("[LEG]   采样点 %d: (%.3f,%.3f,%.3f) s=%.2fm 剩余=%.2fm",
              i, p.x(), p.y(), p.z(), s, route_total_ - s);
      }
    }
  }

  // ------------------------------------------------------------------ 输入
  void EgoPlannerAdapter::onPose(const ego_sensor::TimedPose &pose)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    pose_buf_.add(pose);
    newest_pose_time_ = pose.t;
    last_pose_ = pose.p;
    const Eigen::Matrix3d R = pose.q.toRotationMatrix();
    last_pose_yaw_ = std::atan2(R(1, 0), R(0, 0)); // ENU 偏航；首拍 hold 用它保持连续
    have_pose_ = true;
  }

  void EgoPlannerAdapter::onScanFrame(const ego_sensor::LidarFrame &frame)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!grid_map_ || !have_pose_)
      return;

    stats_.frames_total++;

    // 1) 逐点去畸变 -> 世界系点云。位姿覆盖不了整帧时必须丢帧：
    //    insert-only 地图会把用错位姿建出来的点永久留下。
    std::vector<Eigen::Vector3d> cloud;
    if (!scan_asm_.toWorld(frame, pose_buf_, cloud) || cloud.empty())
    {
      stats_.frames_dropped++;
      ++stats_.consecutive_dropped;
      if (stats_.consecutive_dropped >= cfg_.sensing_drop_frames)
        stats_.sensing_dead = true; // 连续丢帧：地图不再更新，避障已失效
      ALOGF("[MAP] 丢帧: t=%.3f 点数=%zu 连续丢帧=%d 感知%s",
            frame.t_base, frame.points.size(), stats_.consecutive_dropped,
            stats_.sensing_dead ? "失效(避障不可信)" : "正常");
      return;
    }
    // 一帧成功就算恢复（上层还会再做一次时间确认）
    stats_.consecutive_dropped = 0;
    stats_.sensing_dead = false;
    last_scan_time_ = frame.t_base + frame.points.back().t_rel;

    // 2) 取该帧基准时刻的位姿当作观测点（一帧 100 ms，用最新位姿会偏）
    Eigen::Vector3d view = last_pose_;
    ego_sensor::TimedPose tp;
    if (pose_buf_.poseAt(frame.t_base, tp))
      view = tp.p;

    // 3) 滚动窗口跟着机体平移
    if ((view.head<2>() - last_recenter_.head<2>()).norm() > cfg_.recenter_margin)
    {
      grid_map_->recenter(view);
      last_recenter_ = view;
      stats_.recenter++;
      ALOGF("[MAP] 滚动窗口平移: 视点=(%.2f,%.2f,%.2f) 第 %d 次", view.x(), view.y(), view.z(),
            stats_.recenter);
    }

    // 4) 插入（insert-only：只把 0 写成 1，不做逐帧清空）
    grid_map_->sensedPoints(cloud, view);
    stats_.cloud_points += (long)cloud.size();
    // 实测插入耗时：决定 update_range / inflation 能开多大
    stats_.inflate_ms_sum += grid_map_->prof_inflate_ms;
    stats_.inflate_ms_max = std::max(stats_.inflate_ms_max, grid_map_->prof_inflate_ms);
    ++stats_.inflate_samples;

    // 5) 最近障碍物距离：只在本帧原始世界系点里、机体高度带内取最小值。
    //    用原始点而不是膨胀栅格，避免膨胀量（1 m）和虚拟地板影响读数。
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto &q : cloud)
    {
      if (std::abs(q.z() - view.z()) > cfg_.obstacle_band_half)
        continue;
      const double d = (q - view).norm();
      if (d < nearest)
        nearest = d;
    }
    stats_.nearest_obstacle_m = nearest;
    stats_.nearest_obstacle_time = last_scan_time_;
    ALOGF("[MAP] 入图: t=%.3f 原始点=%zu 世界系点=%zu 累计=%ld 视点=(%.2f,%.2f,%.2f) 插入=%.2fms 第 %d 帧",
          last_scan_time_, frame.points.size(), cloud.size(), stats_.cloud_points,
          view.x(), view.y(), view.z(), grid_map_->prof_inflate_ms, stats_.inflate_samples);
  }

  // ------------------------------------------------------------- 轨迹管理
  bool EgoPlannerAdapter::sensingHealthy() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return stats_.inflate_samples > 0 && !stats_.sensing_dead &&
           newest_pose_time_ >= last_scan_time_ - 0.02 &&
           newest_pose_time_ - last_scan_time_ <= cfg_.sensing_timeout_s;
  }

  void EgoPlannerAdapter::dropTrajectory()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    last_cmd_.velocity.setZero();
    last_cmd_.acceleration.setZero();
    if (have_pose_)
    {
      last_cmd_.yaw = last_pose_yaw_;
      last_cmd_.yaw_dot = 0.0;
    }
    have_traj_ = false;
    stats_.trajectory_active = false;
    braking_ = true;
    collides_ahead_ = false;
    consecutive_plan_fails_ = 0;
    last_plan_ = -1e9;
    last_safety_ = -1e9;
  }

  // ------------------------------------------------------------- 航线几何
  double EgoPlannerAdapter::projectRoute(double s_lo, double s_hi, const Eigen::Vector3d &p, double &s_out) const
  {
    if (route_.size() < 2)
    {
      s_out = 0.0;
      return route_.empty() ? 1e18 : (p - route_[0]).norm();
    }

    double best = 1e18;
    s_out = s_lo;
    for (size_t i = 1; i < route_.size(); ++i)
    {
      const double sa = route_cum_[i - 1], sb = route_cum_[i];
      if (sb < s_lo || sa > s_hi)
        continue;
      const Eigen::Vector3d a = route_[i - 1], ab = route_[i] - route_[i - 1];
      const double len2 = ab.squaredNorm();
      double u = len2 > 1e-12 ? (p - a).dot(ab) / len2 : 0.0;
      u = std::max(0.0, std::min(1.0, u));
      const double s = std::max(s_lo, std::min(s_hi, sa + u * std::sqrt(len2)));
      const double d = (p - routeAt(s)).squaredNorm();
      if (d < best)
      {
        best = d;
        s_out = s;
      }
    }
    if (best > 1e17)
    {
      s_out = 0.5 * (s_lo + s_hi);
      return (p - routeAt(s_out)).norm();
    }
    return std::sqrt(best);
  }

  Eigen::Vector3d EgoPlannerAdapter::routeAt(double s) const
  {
    if (route_.empty())
      return Eigen::Vector3d::Zero();
    if (route_.size() < 2)
      return route_.front();
    s = std::max(0.0, std::min(route_total_, s));
    size_t i = 1;
    while (i + 1 < route_cum_.size() && route_cum_[i] < s)
      ++i;
    const double seg = route_cum_[i] - route_cum_[i - 1];
    const double u = seg > 1e-9 ? (s - route_cum_[i - 1]) / seg : 0.0;
    return route_[i - 1] + (route_[i] - route_[i - 1]) * u;
  }

  Eigen::Vector3d EgoPlannerAdapter::routeDirAt(double s) const
  {
    if (route_.size() < 2)
      return Eigen::Vector3d(1.0, 0.0, 0.0);
    s = std::max(0.0, std::min(route_total_, s));
    size_t i = 1;
    while (i + 1 < route_cum_.size() && route_cum_[i] < s)
      ++i;
    const Eigen::Vector3d d = route_[i] - route_[i - 1];
    const double n = d.norm();
    return n > 1e-9 ? d / n : Eigen::Vector3d(1.0, 0.0, 0.0);
  }

  Eigen::Vector3d EgoPlannerAdapter::localTargetAt(double s_cur, double &s_target, bool *escaped) const
  {
    // 前视上限：既不能超过"让步倍数"，也不能超过地图真正有数据的范围
    const double lt_max =
        std::min(cfg_.local_target_max_ratio * cfg_.planning_horizon, cfg_.occupancy_update_range_xy);

    double la = cfg_.planning_horizon;
    double s_t = std::min(s_cur + la, leg_end_s_);
    Eigen::Vector3d p = routeAt(s_t);

    // 落点是"已知被占"（==1）就沿航线继续前走；-1（窗口外=未知）不当障碍
    while (s_cur + la < leg_end_s_ && la < lt_max && grid_map_->getInflateOccupancy(p) == 1)
    {
      la = std::min(la + cfg_.local_target_step, lt_max);
      s_t = std::min(s_cur + la, leg_end_s_);
      p = routeAt(s_t);
    }

    bool target_escaped = false;
    // 还是被占（障碍比让步范围还宽 / 正压在航线上）：先尝试整体抬升从上方越过；
    // 抬升上限跟着高度带的基准走，再留一个膨胀量，避免目标点贴到天花板板层上。
    if (grid_map_->getInflateOccupancy(p) == 1)
    {
      const double step = std::max(0.05, cfg_.local_target_step);
      const double z_top = z_ref_ + cfg_.altitude_band_half - cfg_.obstacles_inflation;
      bool found_up = false;
      for (double z = p.z() + step; z <= z_top + 1e-6; z += step)
      {
        const Eigen::Vector3d q(p.x(), p.y(), std::min(z, z_top));
        if (grid_map_->getInflateOccupancy(q) != 1)
        {
          // 找到自由空间后再尝试多抬 0.5m（不超过 z_top），避免目标点贴着膨胀屋顶表面导致末端蹭墙
          const double z_safe = std::min(q.z() + 0.5, z_top);
          const Eigen::Vector3d q_safe(q.x(), q.y(), z_safe);
          p = (grid_map_->getInflateOccupancy(q_safe) != 1) ? q_safe : q;
          found_up = true;
          target_escaped = true;
          break;
        }
      }
      // 纵向抬到天花板仍被占（如特高建筑）：沿航线水平法向左右交替试探最近自由点，支持侧向绕行
      if (!found_up)
      {
        const Eigen::Vector3d dir = routeDirAt(s_t);
        Eigen::Vector3d lat(-dir.y(), dir.x(), 0.0);
        const double ln = lat.norm();
        if (ln > 1e-6)
        {
          lat /= ln;
          constexpr double kMaxLateralEscape = 12.0;
          for (double d = step; d <= kMaxLateralEscape + 1e-6; d += step)
          {
            bool found_lat = false;
            for (double sgn : {1.0, -1.0})
            {
              const Eigen::Vector3d q = p + lat * (sgn * d);
              if (grid_map_->getInflateOccupancy(q) != 1)
              {
                const Eigen::Vector3d q_safe = p + lat * (sgn * std::min(d + 0.5, kMaxLateralEscape));
                p = (grid_map_->getInflateOccupancy(q_safe) != 1) ? q_safe : q;
                found_lat = true;
                target_escaped = true;
                break;
              }
            }
            if (found_lat)
              break;
          }
        }
      }
    }

    if (escaped)
      *escaped = target_escaped;
    s_target = s_t;
    return p;
  }

  bool EgoPlannerAdapter::trajCollidesAhead(double now)
  {
    if (!have_traj_)
      return false;
    const double t_cur = std::max(0.0, now - traj_.start_time);
    const double t_23 = traj_.duration * 2.0 / 3.0;
    double t_end = (t_cur < t_23) ? t_23 : traj_.duration;
    const double t_step = traj_.bspline.collisionCheckInterval(cfg_.resolution);
    for (double tt = t_cur; tt <= t_end + 1e-6; tt += t_step)
    {
      const Eigen::Vector3d q = traj_.bspline.evaluateDeBoorT(std::min(tt, traj_.duration));
      if (grid_map_->getInflateOccupancy(q) != 0)
      {
        collision_pt_ = q;
        collision_t_ = tt;
        return true;
      }
    }
    return false;
  }

  // ---------------------------------------------------------------- 规划
  bool EgoPlannerAdapter::step(double now, const Eigen::Vector3d &cur_pos,
                               ego_planner::QuadrotorCommand &cmd)
  {
    std::lock_guard<std::mutex> lk(mtx_);

    auto hold = [&]() {
      ++stats_.hold_commands;
      stats_.trajectory_active = false;
      cmd.position = cur_pos;
      cmd.velocity.setZero();
      cmd.acceleration.setZero();
      cmd.yaw = have_cmd_ ? last_cmd_.yaw : last_pose_yaw_;
      cmd.yaw_dot = 0.0;
      cmd.stamp = now;
      cmd.trajectory_flag = ego_planner::TRAJECTORY_STATUS_EMPTY;
      last_cmd_ = cmd;
      have_cmd_ = true;
    };

    // 第一次被调用 = OffboardPilot 刚接管，也就是"开始导航那一帧"。
    // 用这一帧的实际高度当高度带基准来建图（不是配置里的常数）。
    if (!grid_map_)
    {
      const double z_ref = (cur_pos.z() > 0.5) ? cur_pos.z() : (route_.empty() ? 0.0 : route_.back().z());
      ALOGF("[EGO] 首次推进规划(开始导航): 当前=(%.3f,%.3f,%.3f) 取高度基准 z_ref=%.2fm",
            cur_pos.x(), cur_pos.y(), cur_pos.z(), z_ref);
      buildMap(z_ref);
    }

    ++stats_.step_calls;

    // 首帧扫描前若机体离滚动窗口中心很远（例如接管点距 KML 航线 5.6 km），
    // 先滑动一次窗口，否则 cur_pos 落在地图外（getInflateOccupancy 返回 -1）会被误判为起点被占。
    if ((cur_pos.head<2>() - last_recenter_.head<2>()).norm() > cfg_.recenter_margin)
    {
      grid_map_->recenter(cur_pos);
      last_recenter_ = cur_pos;
      ++stats_.recenter;
      ALOGF("[MAP] 滚动窗口平移(step): 中心=(%.2f,%.2f,%.2f) 第 %d 次",
            cur_pos.x(), cur_pos.y(), cur_pos.z(), stats_.recenter);
    }

    stats_.start_blocked = grid_map_->getInflateOccupancy(cur_pos) != 0;
    if (stats_.start_blocked && !have_traj_)
    {
      // Invalid initial start is an input/map condition: hold rather than
      // spending time optimizing a trajectory from inside an inflated obstacle.
      ++stats_.blocked_start_holds;
      have_traj_ = false;
      braking_ = true;
      ALOGF("[AVOID] 起点处于膨胀障碍内，保持悬停等待: 位置=(%.3f,%.3f,%.3f) 累计=%llu",
            cur_pos.x(), cur_pos.y(), cur_pos.z(),
            (unsigned long long)stats_.blocked_start_holds);
      hold();
      return true;
    }

    if (route_.size() < 2)
    {
      braking_ = true;
      hold();
      return true;
    }

    double s_cur = 0.0;
    projectRoute(leg_start_s_, leg_end_s_, cur_pos, s_cur);

    double s_tgt = s_cur;
    bool target_escaped = false;
    Eigen::Vector3d local_target = localTargetAt(s_cur, s_tgt, &target_escaped);

    // 兜底防护：局部目标离机体过远时（远距离接管 / 大幅偏航），把它沿 cur_pos->target
    // 方向截断到前视距离内，保证单次 B 样条只覆盖约 planning_horizon/ctrl_pt_dist 个控制点；
    // 否则 parameterizeToBspline 会构造 (K+4)x(K+2) 稠密矩阵，数公里时直接 std::bad_alloc。
    // 截断触发阈值与 lt_max 解耦：正常遇障时 localTargetAt() 会把目标前推到 lt_max(11.25m)，
    // 叠加横向/高度偏离后欧氏距离会略超 11.25m，不能因此把已越过障碍的目标拍回障碍边缘；
    // 仅在真正远距离接管或大幅偏航（> max(2*lt_max, 20m)）时才触发防 OOM 截断。
    const double lt_max = std::min(cfg_.local_target_max_ratio * cfg_.planning_horizon,
                                   cfg_.occupancy_update_range_xy);
    const double truncate_trigger = std::max(lt_max * 2.0, 20.0);
    const Eigen::Vector3d target_diff = local_target - cur_pos;
    const double target_dist = target_diff.norm();
    bool target_truncated = false;
    Eigen::Vector3d approach_dir = Eigen::Vector3d::Zero();
    if (target_dist > truncate_trigger && target_dist > 1e-6)
    {
      approach_dir = target_diff / target_dist;
      Eigen::Vector3d truncated = cur_pos + approach_dir * cfg_.planning_horizon;
      if (grid_map_->getInflateOccupancy(truncated) == 1)
      {
        // 截断点被占：沿同一方向在 [planning_horizon, lt_max] 内按步长前推。
        bool found = false;
        double la = cfg_.planning_horizon;
        const double dstep = std::max(0.05, cfg_.local_target_step);
        while (la + 1e-9 < lt_max)
        {
          la = std::min(la + dstep, lt_max);
          const Eigen::Vector3d q = cur_pos + approach_dir * la;
          if (grid_map_->getInflateOccupancy(q) != 1)
          {
            truncated = q;
            found = true;
            break;
          }
        }
        // 仍被占：整体向上抬升，从上方越过（额外留 0.5m 屋顶安全余量）。
        if (!found)
        {
          const double z_top = z_ref_ + cfg_.altitude_band_half - cfg_.obstacles_inflation;
          for (double z = truncated.z() + dstep; z <= z_top + 1e-6; z += dstep)
          {
            const Eigen::Vector3d q(truncated.x(), truncated.y(), std::min(z, z_top));
            if (grid_map_->getInflateOccupancy(q) != 1)
            {
              const double z_safe = std::min(q.z() + 0.5, z_top);
              const Eigen::Vector3d q_safe(q.x(), q.y(), z_safe);
              truncated = (grid_map_->getInflateOccupancy(q_safe) != 1) ? q_safe : q;
              target_escaped = true;
              break;
            }
          }
        }
      }
      local_target = truncated;
      target_truncated = true;
    }

    // 局部目标已经到达（最后一段时就是任务终点）：停在原地，由上层 OffboardPilot
    // 判点后推进航段 / 交还飞控。不再重规划，否则会不停报 "Close to goal"。
    if ((cur_pos - local_target).norm() < cfg_.goal_tolerance)
    {
      have_traj_ = false;
      braking_ = true;
      ALOGF("[EGO] 到达局部目标: 当前=(%.3f,%.3f,%.3f) 目标=(%.3f,%.3f,%.3f) 距离=%.3fm 航段=%d",
            cur_pos.x(), cur_pos.y(), cur_pos.z(), local_target.x(), local_target.y(), local_target.z(),
            (cur_pos - local_target).norm(), leg_last_ ? 1 : 0);
      hold();
      return true;
    }

    // 轨迹安全扫描（20 Hz，同原 FSM 的 safety 定时器）
    if (have_traj_ && now - last_safety_ >= 0.05)
    {
      collides_ahead_ = trajCollidesAhead(now);
      if (collides_ahead_ && !avoidance_active_)
      {
        avoidance_active_ = true;
        ALOGF("[AVOID] 检测到前方障碍，进入避障: 碰撞点=(%.3f,%.3f,%.3f) 轨迹t=%.2fs 轨迹剩余=%.2fs",
              collision_pt_.x(), collision_pt_.y(), collision_pt_.z(), collision_t_,
              std::max(0.0, traj_.start_time + traj_.duration - now));
      }
      last_safety_ = now;
    }

    bool need_plan;
    const char *plan_reason = "";
    if (!have_traj_)
    {
      need_plan = (now - last_plan_ >= 0.1); // 还没轨迹时限速重试
      plan_reason = "无可用轨迹，限速重试";
    }
    else if (collides_ahead_)
    {
      need_plan = true;
      plan_reason = "前方轨迹碰撞，绕行重规划";
    }
    else if (now - last_plan_ >= cfg_.replan_period)
    {
      need_plan = true;
      plan_reason = "周期重规划";
    }
    else
    {
      const double remaining_traj = std::max(0.0, traj_.start_time + traj_.duration - now);
      need_plan = (remaining_traj <= 0.5 &&
                   now - last_plan_ >= std::min(cfg_.replan_period, 0.1));
      plan_reason = need_plan ? "轨迹即将耗尽" : "";
    }

    if (need_plan)
    {
      // 前视点的期望通过速度独立于样条限速；最后航段继续按剩余距离减速。
      const double pass_speed = std::min(cfg_.local_target_speed, cfg_.max_vel);
      const double remaining = std::max(0.0, leg_end_s_ - s_tgt);
      const double target_speed = leg_last_
          ? std::min(pass_speed, std::sqrt(2.0 * cfg_.max_acc * remaining))
          : pass_speed;
      // 局部目标触发抬升/侧绕或处于无轨迹连败重试时，将末端期望速度置零，
      // 防止 B 样条末尾控制点因惯性甩进屋顶或后排障碍墙体。
      const bool zero_terminal_vel = target_escaped || (!have_traj_ && consecutive_plan_fails_ > 0);
      const Eigen::Vector3d local_target_vel = zero_terminal_vel
          ? Eigen::Vector3d(0.0, 0.0, 0.0)
          : Eigen::Vector3d((target_truncated ? approach_dir : routeDirAt(s_tgt)) * target_speed);

      // 起点状态：用上一次输出的速度/加速度（EGO 自己的输出 ≈ 实际状态，
      // 比用位置差分稳），第一次规划则为零。
      const Eigen::Vector3d v0 = have_cmd_ ? last_cmd_.velocity : Eigen::Vector3d::Zero();
      const Eigen::Vector3d a0 = have_cmd_ ? last_cmd_.acceleration : Eigen::Vector3d::Zero();

      ego_planner::BsplineTrajectory new_traj;
      // 首帧 = FSM GEN_NEW_TRAJ，之后 = FSM REPLAN_TRAJ
      const auto mode = have_traj_ ? ego_planner::PlanMode::REPLAN_TRAJ : ego_planner::PlanMode::NEW_TRAJ;
      ALOGF("[EGO] 触发重规划: 原因=%s 模式=%s 当前=(%.3f,%.3f,%.3f) 局部目标=(%.3f,%.3f,%.3f) "
            "s_cur=%.2f s_tgt=%.2f 目标速度=%.2fm/s v0=(%.3f,%.3f,%.3f) a0=(%.3f,%.3f,%.3f) 避障中=%d "
            "截断=%d 原始目标距离=%.1fm",
            plan_reason, mode == ego_planner::PlanMode::REPLAN_TRAJ ? "REPLAN_TRAJ" : "NEW_TRAJ",
            cur_pos.x(), cur_pos.y(), cur_pos.z(), local_target.x(), local_target.y(), local_target.z(),
            s_cur, s_tgt, target_speed, v0.x(), v0.y(), v0.z(), a0.x(), a0.y(), a0.z(),
            avoidance_active_ ? 1 : 0, target_truncated ? 1 : 0, target_dist);
      const auto t0 = std::chrono::steady_clock::now();
      const bool ok = planner_.plan(cur_pos, v0, a0, local_target, local_target_vel, now, new_traj, mode);
      const auto optimizer_stats = planner_.optimizerStats();
      stats_.ego_optimizations = optimizer_stats.rebound_calls + optimizer_stats.refine_calls;
      stats_.astar_searches = optimizer_stats.astar_calls;
      stats_.astar_successes = optimizer_stats.astar_successes;
      stats_.last_plan_ms = msSince(t0);
      stats_.plan_ms_max = std::max(stats_.plan_ms_max, stats_.last_plan_ms);

      if (ok)
      {
        ++stats_.plan_success;
        consecutive_plan_fails_ = 0;
        // 从悬停/刚接管/切航段恢复跟踪时，把跟踪器初始偏航对齐到当前保持/实际航向，
        // 避免首帧从默认 0 rad 瞬间跳变，保证以低偏航角速度平滑转向。
        if (!have_traj_ || braking_)
          tracker_.setLastYaw(have_cmd_ ? last_cmd_.yaw : last_pose_yaw_, 0.0);
        traj_ = new_traj;
        tracker_.setTrajectory(traj_);
        have_traj_ = true;
        braking_ = false;
        ALOGF("[EGO] 规划成功: 耗时=%.2fms 控制点=%d 时长=%.2fs 优化器(rebound=%llu refine=%llu) "
              "A*=%llu(成功 %llu) 累计成功=%llu",
              stats_.last_plan_ms, (int)new_traj.pos_pts.cols(), new_traj.duration,
              (unsigned long long)optimizer_stats.rebound_calls,
              (unsigned long long)optimizer_stats.refine_calls,
              (unsigned long long)optimizer_stats.astar_calls,
              (unsigned long long)optimizer_stats.astar_successes,
              (unsigned long long)stats_.plan_success);
        logTrajectory(avoidance_active_ ? "避障轨迹" : "巡航轨迹");
        if (avoidance_active_)
        {
          // 用新轨迹再查一次：通过则说明这次绕行解掉了障碍
          const bool still_blocked = trajCollidesAhead(now);
          collides_ahead_ = still_blocked;
          if (!still_blocked)
          {
            avoidance_active_ = false;
            ALOGF("[AVOID] 避障完成: 新轨迹前 2/3 段无碰撞，恢复巡航控制");
          }
          else
          {
            ALOGF("[AVOID] 新轨迹仍存在碰撞点=(%.3f,%.3f,%.3f)，继续重规划",
                  collision_pt_.x(), collision_pt_.y(), collision_pt_.z());
          }
        }
      }
      else
      {
        stats_.plan_fail++;
        ++consecutive_plan_fails_;
        ALOGF("[EGO] 规划失败 #%d: 原因=%s 前方碰撞=%d 轨迹剩余=%.2fs -> 输出悬停指令",
              stats_.plan_fail, plan_reason, collides_ahead_ ? 1 : 0,
              have_traj_ ? std::max(0.0, traj_.start_time + traj_.duration - now) : 0.0);
        // 规划不出来就原地悬停，绝不硬闯
        if (!have_traj_ || collides_ahead_ || (traj_.start_time + traj_.duration - now <= 0.2))
          braking_ = true;
      }
      last_plan_ = now;
      stats_.replan++;
    }

    if (!have_traj_)
      braking_ = true;

    if (braking_)
    {
      hold();
      return true;
    }

    if (!tracker_.getCommand(now, cmd))
    {
      braking_ = true;
      hold();
      return true;
    }

    last_cmd_ = cmd;
    have_cmd_ = true;
    ++stats_.tracking_commands;
    stats_.trajectory_active = true;
    return true;
  }

} // namespace ego_onboard
