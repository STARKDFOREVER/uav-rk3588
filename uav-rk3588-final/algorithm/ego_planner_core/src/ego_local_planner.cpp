// ============================================================================
// EGO 局部轨迹规划器实现（三阶段流水线）：
//   STEP 1: 初始路径生成（续接旧轨迹 / 5次多项式 / 随机微扰多项式）并参数化为三次均匀 B 样条
//   STEP 2: 无 ESDF 的碰撞检测 + A* 引导 + L-BFGS 避障重弹优化（Rebound）
//   STEP 3: 速度/加速度动力学可行性校验，若超限则拉长时间重参数化并 Refine 拟合优化
// ============================================================================
#include "ego_core/ego_local_planner.h"

#include <ego_core/planner_log.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace ego_planner
{

  // 初始化规划器参数、B 样条优化器与 A* 路径搜索实例
  void EgoLocalPlanner::init(const EgoLocalPlannerConfig &cfg)
  {
    cfg_ = cfg;
    continous_failures_count_ = 0;
    flag_first_call_ = true;
    flag_force_polynomial_ = false;
    local_data_.traj_id_ = 0;

    bspline_optimizer_.reset(new BsplineOptimizer);
    bspline_optimizer_->setParam(cfg_.opt);
    bspline_optimizer_->a_star_.reset(new AStar);

    EGO_PLOG("[EGO] EgoLocalPlanner 初始化: max_vel=%.2f max_acc=%.2f ctrl_pt_dist=%.2f horizon=%.2f "
             "astar_pool=(%d,%d,%d) astar_step=%.2f order=%d lambda(smooth=%.2f collision=%.2f feasibility=%.2f "
             "fitness=%.2f) dist0=%.2f max_vel_opt=%.2f max_acc_opt=%.2f",
             cfg_.max_vel, cfg_.max_acc, cfg_.ctrl_pt_dist, cfg_.planning_horizon,
             cfg_.astar_pool_size.x(), cfg_.astar_pool_size.y(), cfg_.astar_pool_size.z(), cfg_.astar_step_size,
             cfg_.bspline_order, cfg_.opt.lambda_smooth, cfg_.opt.lambda_collision, cfg_.opt.lambda_feasibility,
             cfg_.opt.lambda_fitness, cfg_.opt.dist0, cfg_.opt.max_vel, cfg_.opt.max_acc);

    if (grid_map_)
    {
      bspline_optimizer_->setEnvironment(grid_map_);
      bspline_optimizer_->a_star_->initGridMap(grid_map_, cfg_.astar_pool_size);
    }
  }

  // 绑定膨胀占据栅格地图，同时为 A* 预分配三维节点池
  void EgoLocalPlanner::setEnvironment(const GridMap::Ptr &map)
  {
    grid_map_ = map;
    if (bspline_optimizer_)
    {
      bspline_optimizer_->setEnvironment(grid_map_);
      bspline_optimizer_->a_star_->initGridMap(grid_map_, cfg_.astar_pool_size);
    }
  }

  // 局部轨迹规划总入口：根据 NEW_TRAJ / REPLAN_TRAJ 模式尝试规划，
  // 失败后自动降级至多项式初值与最多 TRIAL_TIMES 次随机微扰初值（受总耗时预算约束）。
  bool EgoLocalPlanner::plan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                             const Eigen::Vector3d &goal_pt, const Eigen::Vector3d &goal_vel, double time_now,
                             BsplineTrajectory &traj_out, PlanMode mode)
  {
    if (!bspline_optimizer_ || !grid_map_)
    {
      std::cerr << "[EgoLocalPlanner] not initialized (call init() and setEnvironment() first)." << std::endl;
      return false;
    }

    const int TRIAL_TIMES = 10;
    constexpr double PLAN_TIME_BUDGET_S = 0.08; // 单拍规划总耗时上限 80 ms，确保工作线程及时回到点云入图
    const auto plan_t0 = std::chrono::steady_clock::now();
    auto budgetExceeded = [&]() -> bool {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - plan_t0).count() >= PLAN_TIME_BUDGET_S;
    };
    bool ok = false;

    EGO_PLOG("[PLAN] 开始规划 mode=%s start=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) acc=(%.3f,%.3f,%.3f) "
             "goal=(%.3f,%.3f,%.3f) goal_vel=(%.3f,%.3f,%.3f) t=%.3f",
             mode == PlanMode::REPLAN_TRAJ ? "REPLAN_TRAJ" : "NEW_TRAJ",
             start_pt.x(), start_pt.y(), start_pt.z(), start_vel.x(), start_vel.y(), start_vel.z(),
             start_acc.x(), start_acc.y(), start_acc.z(), goal_pt.x(), goal_pt.y(), goal_pt.z(),
             goal_vel.x(), goal_vel.y(), goal_vel.z(), time_now);

    if (mode == PlanMode::REPLAN_TRAJ && local_data_.duration_ > 0.0)
    {
      /* FSM planFromCurrentTraj: start from the current point of the previous
         trajectory, and first try to reuse that trajectory as the initial path. */
      double t_cur = time_now - local_data_.start_time_;
      if (t_cur < 0)
        t_cur = 0;
      if (t_cur > local_data_.duration_)
        t_cur = local_data_.duration_;

      const double remaining = std::max(0.0, local_data_.duration_ - t_cur);
      if (remaining < 0.5)
      {
        /* Reusing a trajectory with only a few samples remaining is numerically
           unstable and produces repeated "trajectory exhausted" failures.
           Start a fresh polynomial from the caller's current state instead. */
        ok = reboundReplan(start_pt, start_vel, start_acc, goal_pt, goal_vel, true, false, time_now);
        if (!ok)
          for (int i = 0; i < TRIAL_TIMES && !budgetExceeded(); i++)
          {
            ok = reboundReplan(start_pt, start_vel, start_acc, goal_pt, goal_vel, true, true, time_now);
            if (ok)
              break;
          }
      }
      else
      {
        Eigen::Vector3d s_p = local_data_.position_traj_.evaluateDeBoorT(t_cur);
        Eigen::Vector3d s_v = local_data_.velocity_traj_.evaluateDeBoorT(t_cur);
        Eigen::Vector3d s_a = local_data_.acceleration_traj_.evaluateDeBoorT(t_cur);

        ok = reboundReplan(s_p, s_v, s_a, goal_pt, goal_vel, false, false, time_now);
        if (!ok && !budgetExceeded())
          ok = reboundReplan(s_p, s_v, s_a, goal_pt, goal_vel, true, false, time_now);
        if (!ok)
          for (int i = 0; i < TRIAL_TIMES && !budgetExceeded(); i++)
          {
            ok = reboundReplan(s_p, s_v, s_a, goal_pt, goal_vel, true, true, time_now);
            if (ok)
              break;
          }
      }
    }
    else
    {
      /* FSM GEN_NEW_TRAJ: initial path generated from a min-snap polynomial. */
      ok = reboundReplan(start_pt, start_vel, start_acc, goal_pt, goal_vel, true, false, time_now);
      if (!ok)
        for (int i = 0; i < TRIAL_TIMES && !budgetExceeded(); i++)
        {
          ok = reboundReplan(start_pt, start_vel, start_acc, goal_pt, goal_vel, true, true, time_now);
          if (ok)
            break;
        }
    }

    if (!ok)
    {
      EGO_PLOG("[PLAN] 规划失败（含 %d 次随机初值重试）", TRIAL_TIMES);
      return false;
    }

    traj_out.order = cfg_.bspline_order;
    traj_out.traj_id = local_data_.traj_id_;
    traj_out.start_time = local_data_.start_time_;
    traj_out.bspline = local_data_.position_traj_;
    traj_out.pos_pts = local_data_.position_traj_.getControlPoint();
    traj_out.knots = local_data_.position_traj_.getKnot();
    traj_out.duration = local_data_.duration_;
    EGO_PLOG("[PLAN] 规划成功 traj_id=%d 阶数=%d 控制点=%d 时长=%.3fs 起点=(%.3f,%.3f,%.3f) 终点=(%.3f,%.3f,%.3f)",
             traj_out.traj_id, traj_out.order, (int)traj_out.pos_pts.cols(), traj_out.duration,
             traj_out.pos_pts(0, 0), traj_out.pos_pts(1, 0), traj_out.pos_pts(2, 0),
             traj_out.pos_pts(0, traj_out.pos_pts.cols() - 1), traj_out.pos_pts(1, traj_out.pos_pts.cols() - 1),
             traj_out.pos_pts(2, traj_out.pos_pts.cols() - 1));
    return true;
  }

  bool EgoLocalPlanner::plan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
                             const Eigen::Vector3d &goal_pt, double time_now, BsplineTrajectory &traj_out, PlanMode mode)
  {
    return plan(start_pt, start_vel, Eigen::Vector3d::Zero(), goal_pt, Eigen::Vector3d::Zero(), time_now, traj_out, mode);
  }

  // 单次完整三阶段规划（STEP1 初始路径 -> STEP2 避障重弹优化 -> STEP3 动力学时间重分配）
  bool EgoLocalPlanner::reboundReplan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                      const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
                                      bool flag_polyInit, bool flag_randomPolyTraj, double time_now)
  {
    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      std::cout << "[EgoLocalPlanner] Close to goal." << std::endl;
      EGO_PLOG("[PLAN] 起点距局部目标 %.3fm < 0.2m，放弃本次规划",
               (start_pt - local_target_pt).norm());
      continous_failures_count_++;
      return false;
    }

    bspline_optimizer_->setLocalTargetPt(local_target_pt);

    auto t_start = std::chrono::steady_clock::now();
    std::chrono::duration<double> t_init, t_opt, t_refine;

    /*** STEP 1: 初始路径生成与 B 样条参数化 ***/
    // 按期望控制点间距与最大速度估算初始节点时间间隔 ts
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? cfg_.ctrl_pt_dist / cfg_.max_vel * 1.5 : cfg_.ctrl_pt_dist / cfg_.max_vel * 5;
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      // 分支 A：用 5 次多项式生成初值（首次规划 / 重规划失败降级 / 随机中点微扰以跳出局部极小）
      if (flag_first_call_ || flag_polyInit || flag_force_polynomial_)
      {
        flag_first_call_ = false;
        flag_force_polynomial_ = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        // A triangular accelerate/decelerate profile has TWO equal phases.
        // Omitting the factor two makes short-horizon seeds over-accelerate,
        // forcing repeated time stretching as max_vel increases.
        double time = pow(cfg_.max_vel, 2) / cfg_.max_acc > dist ? 2 * sqrt(dist / cfg_.max_acc) : (dist - pow(cfg_.max_vel, 2) / cfg_.max_acc) / cfg_.max_vel + 2 * cfg_.max_vel / cfg_.max_acc;

        if (!flag_randomPolyTraj)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > cfg_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      // 分支 B：复用上一条已规划轨迹的剩余部分，并在尾部用单段 5 次多项式顺滑延伸到新局部目标
      else
      {
        double t_cur = time_now - local_data_.start_time_;
        if (t_cur < 0)
          t_cur = 0;

        // Keep the time parameterization while reusing the old trajectory.
        // Resampling by distance at a fixed ts changes its speed and can cause
        // repeated time stretching when max_vel / max_acc is large.
        const double remaining = std::max(0.0, local_data_.duration_ - t_cur);
        const Eigen::Vector3d end_pos = local_data_.position_traj_.evaluateDeBoorT(local_data_.duration_);
        // At cruise, distance / speed extends a straight path at constant speed.
        // Multiplying by two would force a deceleration/acceleration in every
        // short extension, then stretch the entire reused trajectory.
        const double poly_time = (end_pos - local_target_pt).norm() / cfg_.max_vel;
        const double total_time = remaining + poly_time;
        if (total_time < 1e-6)
        {
          flag_force_polynomial_ = true;
          flag_regenerate = true;
          continue;
        }
        const int samples = std::max(6, static_cast<int>(std::ceil(total_time / ts)));
        ts = total_time / samples;
        PolynomialTraj extension;
        if (poly_time > 1e-6)
          extension = PolynomialTraj::one_segment_traj_gen(end_pos,
              local_data_.velocity_traj_.evaluateDeBoorT(local_data_.duration_),
              local_data_.acceleration_traj_.evaluateDeBoorT(local_data_.duration_),
              local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);
        for (int i = 0; i <= samples; ++i)
        {
          const double offset = i * ts;
          if (offset <= remaining)
            point_set.push_back(local_data_.position_traj_.evaluateDeBoorT(t_cur + offset));
          else if (poly_time > 1e-6)
            point_set.push_back(extension.evaluate(offset - remaining));
          else
            point_set.push_back(local_target_pt);
        }

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > cfg_.planning_horizon / cfg_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial_ = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    Eigen::MatrixXd ctrl_pts;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

    EGO_PLOG("[STEP1] 初始路径: 采样点=%zu 控制点=%d ts=%.4fs 多项式初值=%d 随机初值=%d 局部目标=(%.3f,%.3f,%.3f)",
             point_set.size(), (int)ctrl_pts.cols(), ts,
             flag_polyInit ? 1 : 0, flag_randomPolyTraj ? 1 : 0,
             local_target_pt.x(), local_target_pt.y(), local_target_pt.z());

    bspline_optimizer_->initControlPoints(ctrl_pts, true);

    t_init = std::chrono::steady_clock::now() - t_start;
    t_start = std::chrono::steady_clock::now();

    /*** STEP 2: L-BFGS 避障重弹优化（平滑性 + 障碍排斥 + 动力学软约束 + 末端贴合） ***/
    bool flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    t_opt = std::chrono::steady_clock::now() - t_start;

    if (!flag_step_1_success)
    {
      EGO_PLOG("[STEP2] B样条优化失败，本次规划放弃");
      continous_failures_count_++;
      return false;
    }

    t_start = std::chrono::steady_clock::now();

    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(cfg_.max_vel, cfg_.max_acc, cfg_.feasibility_tolerance);

    /*** STEP 3: 动力学可行性硬校验，若速度/加速度超限则最多执行 3 次时间重分配与 Refine 拟合 ***/
    double ratio;
    bool flag_step_2_success = true;
    bool feasible = pos.checkFeasibility(ratio, false);
    for (int attempt = 0; !feasible && attempt < 3; ++attempt)
    {
      std::cout << "[EgoLocalPlanner] Need to reallocate time." << std::endl;
      EGO_PLOG("[STEP3] 轨迹动力学不可行(超限比例=%.3f)，第 %d 次时间重分配", ratio, attempt + 1);

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      if (!flag_step_2_success)
        break;
      pos = UniformBspline(optimal_control_points, 3, ts);
      pos.setPhysicalLimits(cfg_.max_vel, cfg_.max_acc, cfg_.feasibility_tolerance);
      // Refinement changes both the control points and timing. Do not publish
      // it under the assumption that the pre-refinement limits still hold.
      feasible = pos.checkFeasibility(ratio, false);
    }

    if (!flag_step_2_success || !feasible)
    {
      std::cerr << "[EgoLocalPlanner] Refined trajectory failed collision or dynamic feasibility checks." << std::endl;
      EGO_PLOG("[STEP3] 时间重分配后仍不可行(超限比例=%.3f)，本次规划失败", ratio);
      continous_failures_count_++;
      return false;
    }

    t_refine = std::chrono::steady_clock::now() - t_start;

    // save planned results
    updateTrajInfo(pos, time_now);

    EGO_PLOG("[PLAN] B样条轨迹就绪: 控制点=%d 时长=%.3fs ts=%.4fs",
             (int)pos.getControlPoint().cols(), pos.getTimeSum(), ts);

    std::cout << "[EgoLocalPlanner] plan ok. init=" << t_init.count() * 1000
              << "ms, opt=" << t_opt.count() * 1000
              << "ms, refine=" << t_refine.count() * 1000 << "ms" << std::endl;

    continous_failures_count_ = 0;
    return true;
  }

  // 时间重分配精细优化：按超限比例 ratio 拉长轨迹时间、重新采样参考点后执行 Refine 拟合优化
  bool EgoLocalPlanner::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts,
                                       Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts;

    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  // 缓存新轨迹及其一阶(速度)/二阶(加速度)导数 B 样条，递增 traj_id
  void EgoLocalPlanner::updateTrajInfo(const UniformBspline &position_traj, double time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  // 按比例 ratio 拉长 B 样条时间轴后重新均匀采样，并带起终点导数约束重拟合为均匀 B 样条控制点
  void EgoLocalPlanner::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                       Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace ego_planner
