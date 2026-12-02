#ifndef _EGO_LOCAL_PLANNER_H_
#define _EGO_LOCAL_PLANNER_H_

#include <Eigen/Eigen>
#include <memory>
#include <vector>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <traj_utils/plan_container.hpp>

namespace ego_planner
{

  /* ---------------- 局部规划器配置 ---------------- */

  // EGO 局部规划器配置参数（汇总优化器权重、动力学上限、控制点间距与 A* 池尺寸）
  struct EgoLocalPlannerConfig
  {
    BsplineOptimizerConfig opt; // optimization weights / dynamic limits
    // NOTE: opt.max_vel / opt.max_acc (used by the optimizer's feasibility cost)
    // should be consistent with max_vel / max_acc below.

    /* 轨迹规划与动力学参数 */
    double max_vel = 2.0;                // 最大飞行速度 (m/s)
    double max_acc = 6.0;                // 最大飞行加速度 (m/s^2)
    double ctrl_pt_dist = 0.4;           // 相邻 B 样条控制点期望间距 (m)
    double feasibility_tolerance = 0.05; // 动力学可行性校验允许的超限容差比例（5%）
    double planning_horizon = 7.5;       // 局部前视距离，也用于检测异常过长的初始路径 (m)

    /* A* 搜索池配置 */
    Eigen::Vector3i astar_pool_size = Eigen::Vector3i(100, 100, 100); // A* 三维节点池大小
    double astar_step_size = 0.1;                                     // A* 默认网格步长 (m)

    int bspline_order = 3;               // B 样条阶数（固定 3 次）
  };

  /* ---------------- output trajectory ---------------- */

  // 局部规划输出的 B 样条轨迹（脱离 ROS 依赖，包含跟踪器所需的全部控制点、节点与时间信息）
  struct BsplineTrajectory
  {
    int order = 3;
    int traj_id = 0;
    double start_time = 0.0; // seconds, given by the caller's clock
    Eigen::MatrixXd pos_pts; // 3 x N control points
    Eigen::VectorXd knots;   // knot vector
    UniformBspline bspline;  // built from pos_pts / order / interval
    double duration = 0.0;   // seconds

    bool empty() const { return pos_pts.cols() == 0; }
  };

  /* ---------------- planner ---------------- */

  // 规划入口模式（对应原 EGO-Planner FSM 的两个状态）：
  //   NEW_TRAJ    : 从当前位姿直接生成最小 Snap 多项式初值并优化（首帧/失轨重规划）
  //   REPLAN_TRAJ : 从上一条轨迹的当前时刻续接作为初值，失败后依次降级到多项式初值与随机微扰初值
  enum class PlanMode
  {
    NEW_TRAJ,
    REPLAN_TRAJ
  };

  class EgoLocalPlanner
  {
  public:
    EgoLocalPlanner() {}
    ~EgoLocalPlanner() {}

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // 初始化内部 B 样条优化器与 A* 节点池（仅调用一次）
    void init(const EgoLocalPlannerConfig &cfg);

    // 绑定膨胀占据栅格地图（在 init 之后、plan 之前调用）
    void setEnvironment(const GridMap::Ptr &map);

    // 从当前状态规划一条无碰撞、满足动力学约束的局部 B 样条轨迹到目标点；成功返回 true 并填充 traj_out
    bool plan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
              const Eigen::Vector3d &goal_pt, const Eigen::Vector3d &goal_vel, double time_now,
              BsplineTrajectory &traj_out, PlanMode mode = PlanMode::NEW_TRAJ);

    // convenience overload: goal velocity = 0, acceleration = 0
    bool plan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
              const Eigen::Vector3d &goal_pt, double time_now, BsplineTrajectory &traj_out,
              PlanMode mode = PlanMode::NEW_TRAJ);

    int continousFailuresCount() const { return continous_failures_count_; }
    const LocalTrajData &localTraj() const { return local_data_; }
    BsplineOptimizer::Stats optimizerStats() const
    {
      return bspline_optimizer_ ? bspline_optimizer_->stats() : BsplineOptimizer::Stats();
    }

  private:
    EgoLocalPlannerConfig cfg_;

    GridMap::Ptr grid_map_;
    BsplineOptimizer::Ptr bspline_optimizer_;

    LocalTrajData local_data_;

    int continous_failures_count_{0};
    bool flag_first_call_{true};
    bool flag_force_polynomial_{false};

    bool reboundReplan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                       const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
                       bool flag_polyInit, bool flag_randomPolyTraj, double time_now);

    bool refineTrajAlgo(UniformBspline &traj, std::vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts,
                        Eigen::MatrixXd &optimal_control_points);

    void reparamBspline(UniformBspline &bspline, std::vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                        Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc);

    void updateTrajInfo(const UniformBspline &position_traj, double time_now);
  };

} // namespace ego_planner

#endif
