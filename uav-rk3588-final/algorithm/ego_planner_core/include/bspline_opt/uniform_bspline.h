#ifndef _UNIFORM_BSPLINE_H_
#define _UNIFORM_BSPLINE_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <vector>

using namespace std;

namespace ego_planner
{
  // 通用（均匀/非均匀）B 样条曲线实现：支持任意维度，用于表示无人机三维位置/速度/加速度轨迹
  // 提供 De Boor 求值、求导、边界约束参数化、动力学可行性检验与时间拉长接口
  class UniformBspline
  {
  private:
    // 控制点矩阵：3 x (n+1)，每列为一个三维控制点（位置/速度/加速度）
    Eigen::MatrixXd control_points_;

    int p_, n_, m_;     // p_: 阶数(默认3)；控制点数为 n_+1；节点最大下标 m_ = n_ + p_ + 1
    Eigen::VectorXd u_; // 节点向量（长度 m_+1），有效时间区间为 [u_(p_), u_(m_-p_)]
    double interval_;   // 均匀节点时间间隔 delta_t (s)

    Eigen::MatrixXd getDerivativeControlPoints();

    double limit_vel_, limit_acc_, limit_ratio_, feasibility_tolerance_; // physical limits and time adjustment ratio

  public:
    UniformBspline() {}
    UniformBspline(const Eigen::MatrixXd &points, const int &order, const double &interval);
    ~UniformBspline();

    Eigen::MatrixXd get_control_points(void) { return control_points_; }

    // initialize as an uniform B-spline
    void setUniformBspline(const Eigen::MatrixXd &points, const int &order, const double &interval);

    // get / set basic bspline info

    void setKnot(const Eigen::VectorXd &knot);
    Eigen::VectorXd getKnot();
    Eigen::MatrixXd getControlPoint();
    bool getTimeSpan(double &um, double &um_p);

    // 曲线求值与求导（De Boor 递推）

    Eigen::VectorXd evaluateDeBoor(const double &u);                                               // 参数域求值 u ∈ [u(p), u(m-p)]
    inline Eigen::VectorXd evaluateDeBoorT(const double &t) { return evaluateDeBoor(t + u_(p_)); } // 相对时间求值 t ∈ [0, duration]
    UniformBspline getDerivative();                                                                // 求一阶导数 B 样条（阶数降 1）

    // 根据一阶导控制点凸包上界估算安全碰撞检测采样步长，确保弯曲高速段不漏检栅格
    double collisionCheckInterval(double resolution);

    // 将离散三维路径点集（含起终点速度/加速度边界约束）通过线性最小二乘参数化为三次均匀 B 样条控制点
    // 输入：K 个路径采样点、4 个起终点一二阶导数 [v0, vt, a0, at]、节点步长 ts
    // 输出：3 x (K+2) 控制点矩阵 ctrl_pts
    static void parameterizeToBspline(const double &ts, const vector<Eigen::Vector3d> &point_set,
                                      const vector<Eigen::Vector3d> &start_end_derivative,
                                      Eigen::MatrixXd &ctrl_pts);

    /* 动力学可行性检验与时间重分配 */

    void setPhysicalLimits(const double &vel, const double &acc, const double &tolerance); // 设置最大速度/加速度及允许超限比例
    bool checkFeasibility(double &ratio, bool show = false);                               // 校验控制点凸包是否超速/超加速度，并输出超限比例 ratio
    void lengthenTime(const double &ratio);                                                // 按 ratio 拉长内部节点间距以降低速度/加速度

    /* total time of the trajectory */

    double getTimeSum();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
} // namespace ego_planner
#endif
