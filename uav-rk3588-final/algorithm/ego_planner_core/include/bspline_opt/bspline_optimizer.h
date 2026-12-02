#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

// ============================================================================
// EGO-Planner B 样条轨迹优化器头文件
// 职责：基于无 ESDF 的“碰撞排斥方向 + L-BFGS 数值优化”框架，
//       分两阶段优化控制点：
//         1) Rebound 阶段：平滑性(Jerk) + 障碍排斥(碰撞检测/A*引导) + 动力学可行性 + 末端拟合
//         2) Refine  阶段：时间重分配后的平滑性 + 参考轨迹拟合 + 动力学可行性
// ============================================================================

#include <Eigen/Eigen>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include <path_searching/dyn_a_star.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include "bspline_opt/lbfgs.hpp"

namespace ego_planner
{

  /* 优化器权重与物理约束参数（替代原 ROS 参数加载） */
  struct BsplineOptimizerConfig
  {
    double lambda_smooth = 1.0;      // 平滑项权重（最小化三阶差分 Jerk）
    double lambda_collision = 0.5;   // 避障距离排斥项权重
    double lambda_feasibility = 0.1; // 速度/加速度动力学可行性惩罚权重
    double lambda_fitness = 1.0;     // Refine 阶段参考轨迹拟合项权重
    double dist0 = 0.5;              // 相对膨胀障碍边界的额外安全裕度 (m)
    double swarm_clearance = 0.5;    // 机间/额外安全间隙 (m)
    double max_vel = 2.0;            // 最大速度约束 (m/s)
    double max_acc = 6.0;            // 最大加速度约束 (m/s^2)
    int order = 3;                   // B 样条阶数（默认 3 次均匀 B 样条）
  };

  // B 样条控制点容器：除三维坐标外，还为每个控制点保存障碍表面基点与单位排斥方向（{p, v} 对）
  class ControlPoints
  {
  public:
    double clearance;                                     // 期望安全距离阈值 (m)
    int size;                                             // 控制点总数 N
    Eigen::MatrixXd points;                               // 3 x N 控制点矩阵（每列为一个世界系 ENU 点）
    std::vector<std::vector<Eigen::Vector3d>> base_point; // 障碍物表面基点 p（排斥方向向量的起点）
    std::vector<std::vector<Eigen::Vector3d>> direction;  // 指向自由空间的单位排斥方向向量 v（已归一化）
    std::vector<bool> flag_temp;                          // 临时标记位（每次使用前需显式初始化）

    void resize(const int size_set)
    {
      size = size_set;

      base_point.clear();
      direction.clear();
      flag_temp.clear();

      points.resize(3, size_set);
      base_point.resize(size);
      direction.resize(size);
      flag_temp.resize(size);
    }
  };

  class BsplineOptimizer
  {

  public:
    BsplineOptimizer() {}
    ~BsplineOptimizer() {}

    struct Stats
    {
      uint64_t rebound_calls = 0;
      uint64_t refine_calls = 0;
      uint64_t astar_calls = 0;
      uint64_t astar_successes = 0;
    };
    const Stats &stats() const { return stats_; }

    /* 主对外接口：绑定栅格地图与优化参数 */
    void setEnvironment(const GridMap::Ptr &map);
    void setParam(const BsplineOptimizerConfig &cfg);

    /* helper function */

    // required inputs
    void setControlPoints(const Eigen::MatrixXd &points);
    void setBsplineInterval(const double &ts);

    // optional inputs
    void setLocalTargetPt(const Eigen::Vector3d local_target_pt) { local_target_pt_ = local_target_pt; };

    AStar::Ptr a_star_;
    std::vector<Eigen::Vector3d> ref_pts_;

    // 检测初始控制点碰撞段，调用 A* 生成绕行引导路径，并为受碰撞控制点分配 (base_point, direction) 排斥约束
    std::vector<std::pair<int, int>> initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init = true);
    // 第一阶段避障重弹优化（必须在 initControlPoints 之后调用）
    bool BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts);
    // 第二阶段精细优化（时间重分配后贴合参考轨迹并满足动力学约束）
    bool BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points);

    inline double getSwarmClearance(void) { return swarm_clearance_; }

  private:
    Stats stats_;
    GridMap::Ptr grid_map_;

    // L-BFGS 提前中止原因：正常继续 / 优化中途发现新障碍需重弹重启 / 终端点在障碍内等致命错误
    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    // main input
    double bspline_interval_; // B-spline knot span
    Eigen::Vector3d end_pt_;  // end of the trajectory

    /* optimization parameters */
    int order_;                    // bspline degree
    double lambda1_;               // jerk smoothness weight
    double lambda2_, new_lambda2_; // distance weight
    double lambda3_;               // feasibility weight
    double lambda4_;               // curve fitting

    double dist0_, swarm_clearance_; // safe distance
    double max_vel_, max_acc_;       // dynamic limits

    int variable_num_;              // optimization variables
    int iter_num_;                  // iteration of the solver
    Eigen::VectorXd best_variable_; //
    double min_cost_;               //

    Eigen::Vector3d local_target_pt_;

    ControlPoints cps_;

    /* cost function */
    /* calculate each part of cost function with control points q as input */

    // 各项代价函数与梯度计算（输入 q 为完整 3 x N 控制点矩阵）
    void calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient, bool falg_use_jerk = true); // 平滑代价（Jerk 或加速度差分）
    void calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);                          // 速度/加速度超限惩罚
    void calcTerminalCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);                             // 轨迹末端位置贴近局部目标代价
    void calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost); // 障碍排斥代价
    void calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);                              // Refine 阶段参考点拟合代价
    bool check_collision_and_rebound(void);                                                                               // 优化中途碰撞巡检与 A* 局部重弹

    static int earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls);
    static double costFunctionRebound(void *func_data, const double *x, double *grad, const int n);
    static double costFunctionRefine(void *func_data, const double *x, double *grad, const int n);

    bool rebound_optimize(double &final_cost);
    bool refine_optimize();
    void combineCostRebound(const double *x, double *grad, double &f_combine, const int n);
    void combineCostRefine(const double *x, double *grad, double &f_combine, const int n);

    /* for benckmark evaluation only */
  public:
    typedef unique_ptr<BsplineOptimizer> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner
#endif
