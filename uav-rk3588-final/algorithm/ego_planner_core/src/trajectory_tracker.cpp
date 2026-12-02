// ============================================================================
// B 样条轨迹跟踪采样器实现
// 职责：按当前单调时钟对 B 样条及其一二阶导求值，生成飞控可用的位置/速度/加速度与平滑偏航指令。
// ============================================================================
#include "ego_core/trajectory_tracker.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace ego_planner
{

  // 绑定新规划的 B 样条轨迹，并预先求出一阶(速度)与二阶(加速度)导数 B 样条
  void TrajectoryTracker::setTrajectory(const BsplineTrajectory &traj)
  {
    if (traj.empty())
      return;

    UniformBspline pos_traj(traj.pos_pts, traj.order, 0.1);
    if (traj.knots.size() > 0)
      pos_traj.setKnot(traj.knots);

    start_time_ = traj.start_time;
    traj_id_ = traj.traj_id;

    traj_.clear();
    traj_.push_back(pos_traj);
    traj_.push_back(traj_[0].getDerivative());
    traj_.push_back(traj_[1].getDerivative());

    traj_duration_ = traj_[0].getTimeSum();

    receive_traj_ = true;
    time_last_ = start_time_;
  }

  // 按当前时刻 now 采样轨迹控制指令：
  //   t_cur < duration 时求位置/速度/加速度与前视偏航角；超时后保持在轨迹末端位置悬停（速度/加速度置零）。
  bool TrajectoryTracker::getCommand(double now, QuadrotorCommand &cmd)
  {
    if (!receive_traj_ || traj_.size() < 3)
      return false;

    double t_cur = now - start_time_;
    if (t_cur < 0.0)
      t_cur = 0.0;

    Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero());
    std::pair<double, double> yaw_yawdot(0.0, 0.0);

    if (t_cur < traj_duration_)
    {
      pos = traj_[0].evaluateDeBoorT(t_cur);
      vel = traj_[1].evaluateDeBoorT(t_cur);
      acc = traj_[2].evaluateDeBoorT(t_cur);

      /*** calculate yaw ***/
      yaw_yawdot = calculateYaw(t_cur, pos, now, time_last_);
    }
    else // t_cur >= traj_duration_: hover at the end of the trajectory
    {
      pos = traj_[0].evaluateDeBoorT(traj_duration_);
      vel.setZero();
      acc.setZero();

      yaw_yawdot.first = last_yaw_;
      yaw_yawdot.second = 0.0;
    }
    time_last_ = now;

    cmd.stamp = now;
    cmd.trajectory_flag = TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = traj_id_;

    cmd.position = pos;
    cmd.velocity = vel;
    cmd.acceleration = acc;

    cmd.yaw = yaw_yawdot.first;
    cmd.yaw_dot = yaw_yawdot.second;

    last_yaw_ = cmd.yaw;

    return true;
  }

  void TrajectoryTracker::setLastYaw(double yaw, double yaw_dot)
  {
    constexpr double PI = 3.14159265358979323846;
    if (std::isfinite(yaw))
    {
      while (yaw > PI)
        yaw -= 2.0 * PI;
      while (yaw < -PI)
        yaw += 2.0 * PI;
      last_yaw_ = yaw;
    }
    last_yaw_dot_ = std::isfinite(yaw_dot) ? yaw_dot : 0.0;
  }

  // 平滑偏航角规划：以轨迹前方 time_forward_ 处的切线方向为目标航向，
  // 按最短圆弧处理 ±π 跨界跳变，做一阶低通滤波并限速 YAW_DOT_MAX_PER_SEC (π/4 rad/s)。
  std::pair<double, double> TrajectoryTracker::calculateYaw(double t_cur, const Eigen::Vector3d &pos, double now, double time_last)
  {
    constexpr double PI = 3.14159265358979323846;
    constexpr double YAW_DOT_MAX_PER_SEC = PI / 4.0;

    auto wrapPi = [&](double a) {
      while (a > PI)
        a -= 2.0 * PI;
      while (a < -PI)
        a += 2.0 * PI;
      return a;
    };

    double dt = now - time_last;
    if (dt <= 1e-6)
      dt = 1e-6;
    else if (dt > 0.2)
      dt = 0.2;

    Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
    // 用水平投影模长判断，避免垂直爬升越障时因微小 XY 数值噪声引发偏航乱转
    double yaw_temp = std::hypot(dir(0), dir(1)) > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
    double max_yaw_change = YAW_DOT_MAX_PER_SEC * dt;

    // 先对最短圆弧角误差做一阶低通滤波，再按最大角速度限幅：
    // 既无缝跨 ±π，又消除原限速分支下浮点舍入触发的半速抖动，确保稳态转向速率严格平滑不超过 π/4 rad/s。
    double yaw_err = wrapPi(yaw_temp - last_yaw_);
    double yaw_step = std::max(-max_yaw_change, std::min(max_yaw_change, 0.5 * yaw_err));
    double yaw = wrapPi(last_yaw_ + yaw_step);
    double yawdot = 0.5 * last_yaw_dot_ + 0.5 * (yaw_step / dt);

    last_yaw_ = yaw;
    last_yaw_dot_ = yawdot;

    return std::make_pair(yaw, yawdot);
  }

} // namespace ego_planner
