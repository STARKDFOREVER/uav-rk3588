// ============================================================================
// 均匀/非均匀 B 样条数学实现：De Boor 求值、求导、参数化拟合与动力学可行性校验
// ============================================================================
#include "bspline_opt/uniform_bspline.h"

namespace ego_planner
{
  UniformBspline::UniformBspline(const Eigen::MatrixXd &points, const int &order,
                                 const double &interval)
  {
    setUniformBspline(points, order, interval);
  }
  UniformBspline::~UniformBspline() {}
  // 用控制点矩阵、阶数 order 和节点间隔 interval 初始化均匀 B 样条及均匀节点向量 u_
  void UniformBspline::setUniformBspline(const Eigen::MatrixXd &points, const int &order,
                                         const double &interval)
  {
    control_points_ = points;
    p_ = order;
    interval_ = interval;
    n_ = points.cols() - 1;
    m_ = n_ + p_ + 1;
    u_ = Eigen::VectorXd::Zero(m_ + 1);
    for (int i = 0; i <= m_; ++i)
    {
      if (i <= p_)
      {
        u_(i) = double(-p_ + i) * interval_;
      }
      else if (i > p_ && i <= m_ - p_)
      {
        u_(i) = u_(i - 1) + interval_;
      }
      else if (i > m_ - p_)
      {
        u_(i) = u_(i - 1) + interval_;
      }
    }
  }
  void UniformBspline::setKnot(const Eigen::VectorXd &knot) { this->u_ = knot; }
  Eigen::VectorXd UniformBspline::getKnot() { return this->u_; }
  bool UniformBspline::getTimeSpan(double &um, double &um_p)
  {
    if (p_ > u_.rows() || m_ - p_ > u_.rows())
      return false;
    um = u_(p_);
    um_p = u_(m_ - p_);
    return true;
  }
  Eigen::MatrixXd UniformBspline::getControlPoint() { return control_points_; }
  // De Boor 递推算法：在参数 u ∈ [u(p), u(m-p)] 处精确求取 B 样条曲线点坐标
  Eigen::VectorXd UniformBspline::evaluateDeBoor(const double &u)
  {
    double ub = min(max(u_(p_), u), u_(m_ - p_));
    // determine which [ui,ui+1] lay in
    int k = p_;
    while (true)
    {
      if (u_(k + 1) >= ub)
        break;
      ++k;
    }
    /* deBoor's alg */
    vector<Eigen::VectorXd> d;
    for (int i = 0; i <= p_; ++i)
    {
      d.push_back(control_points_.col(k - p_ + i));
      // cout << d[i].transpose() << endl;
    }
    for (int r = 1; r <= p_; ++r)
    {
      for (int i = p_; i >= r; --i)
      {
        double alpha = (ub - u_[i + k - p_]) / (u_[i + 1 + k - r] - u_[i + k - p_]);
        // cout << "alpha: " << alpha << endl;
        d[i] = (1 - alpha) * d[i - 1] + alpha * d[i];
      }
    }
    return d[p_];
  }
  // Eigen::VectorXd UniformBspline::evaluateDeBoorT(const double& t) {
  //   return evaluateDeBoor(t + u_(p_));
  // }
  // 计算一阶导数 B 样条的控制点：Q_i = p * (P_{i+1} - P_i) / (u_{i+p+1} - u_{i+1})
  Eigen::MatrixXd UniformBspline::getDerivativeControlPoints()
  {
    // The derivative of a b-spline is also a b-spline, its order become p_-1
    // control point Qi = p_*(Pi+1-Pi)/(ui+p_+1-ui+1)
    Eigen::MatrixXd ctp(control_points_.rows(), control_points_.cols() - 1);
    for (int i = 0; i < ctp.cols(); ++i)
    {
      ctp.col(i) =
          p_ * (control_points_.col(i + 1) - control_points_.col(i)) / (u_(i + p_ + 1) - u_(i + 1));
    }
    return ctp;
  }
  UniformBspline UniformBspline::getDerivative()
  {
    Eigen::MatrixXd ctp = getDerivativeControlPoints();
    UniformBspline derivative(ctp, p_ - 1, interval_);
    /* cut the first and last knot */
    Eigen::VectorXd knot(u_.rows() - 2);
    knot = u_.segment(1, u_.rows() - 2);
    derivative.setKnot(knot);
    return derivative;
  }
  // 根据一阶导控制点最大模长估算碰撞采样步长（<= 0.01s 且单步移动 <= 0.5*resolution），保证弯曲高速轨迹不穿模漏检
  double UniformBspline::collisionCheckInterval(double resolution)
  {
    const double speed_bound = getDerivativeControlPoints().colwise().norm().maxCoeff();
    return std::min(0.01, 0.5 * resolution / std::max(speed_bound, 1e-6));
  }
  void UniformBspline::setPhysicalLimits(const double &vel, const double &acc, const double &tolerance)
  {
    limit_vel_ = vel;
    limit_acc_ = acc;
    limit_ratio_ = 1.1;
    feasibility_tolerance_ = tolerance;
  }
  // 动力学可行性校验：利用 B 样条凸包性，检查所有一阶导控制点合速度 <= limit_vel_*(1+tol)、
  // 所有二阶导控制点各轴加速度 <= limit_acc_*(1+tol)，并输出需要拉长时间的最大超限比例 ratio
  bool UniformBspline::checkFeasibility(double &ratio, bool show)
  {
    bool fea = true;
    Eigen::MatrixXd P = control_points_;
    int dimension = control_points_.rows();
    /* check vel feasibility and insert points */
    double max_vel = -1.0;
    double enlarged_vel_lim = limit_vel_ * (1.0 + feasibility_tolerance_) + 1e-4;
    for (int i = 0; i < P.cols() - 1; ++i)
    {
      Eigen::VectorXd vel = p_ * (P.col(i + 1) - P.col(i)) / (u_(i + p_ + 1) - u_(i + 1));
      // Bound total speed: independent axis limits allow diagonal motion to
      // exceed the configured cruise speed by up to sqrt(3).
      const double speed = vel.norm();
      if (speed > enlarged_vel_lim)
      {
        if (show)
          cout << "[Check]: Infeasible vel " << i << " :" << vel.transpose() << endl;
        fea = false;
        max_vel = max(max_vel, speed);
      }
    }
    /* acc feasibility */
    double max_acc = -1.0;
    double enlarged_acc_lim = limit_acc_ * (1.0 + feasibility_tolerance_) + 1e-4;
    for (int i = 0; i < P.cols() - 2; ++i)
    {
      Eigen::VectorXd acc = p_ * (p_ - 1) *
                            ((P.col(i + 2) - P.col(i + 1)) / (u_(i + p_ + 2) - u_(i + 2)) -
                             (P.col(i + 1) - P.col(i)) / (u_(i + p_ + 1) - u_(i + 1))) /
                            (u_(i + p_ + 1) - u_(i + 2));
      if (fabs(acc(0)) > enlarged_acc_lim || fabs(acc(1)) > enlarged_acc_lim ||
          fabs(acc(2)) > enlarged_acc_lim)
      {
        if (show)
          cout << "[Check]: Infeasible acc " << i << " :" << acc.transpose() << endl;
        fea = false;
        for (int j = 0; j < dimension; ++j)
        {
          max_acc = max(max_acc, fabs(acc(j)));
        }
      }
    }
    ratio = max(max_vel / limit_vel_, sqrt(fabs(max_acc) / limit_acc_));
    return fea;
  }
  // 按比例 ratio 均匀拉长内部节点区间以降低轨迹速度与加速度峰值
  void UniformBspline::lengthenTime(const double &ratio)
  {
    int num1 = 5;
    int num2 = getKnot().rows() - 1 - 5;
    double delta_t = (ratio - 1.0) * (u_(num2) - u_(num1));
    double t_inc = delta_t / double(num2 - num1);
    for (int i = num1 + 1; i <= num2; ++i)
      u_(i) += double(i - num1) * t_inc;
    for (int i = num2 + 1; i < u_.rows(); ++i)
      u_(i) += delta_t;
  }
  // void UniformBspline::recomputeInit() {}
  // 三次均匀 B 样条参数化：构造 (K+4)x(K+2) 矩阵（K 个位置插值 + 4 个起终点速度/加速度约束），
  // 用列主元 QR 分解求最小二乘解，得到 3 x (K+2) 控制点矩阵
  void UniformBspline::parameterizeToBspline(const double &ts, const vector<Eigen::Vector3d> &point_set,
                                             const vector<Eigen::Vector3d> &start_end_derivative,
                                             Eigen::MatrixXd &ctrl_pts)
  {
    if (ts <= 0)
    {
      cout << "[B-spline]:time step error." << endl;
      return;
    }
    if (point_set.size() <= 3)
    {
      cout << "[B-spline]:point set have only " << point_set.size() << " points." << endl;
      return;
    }
    if (start_end_derivative.size() != 4)
    {
      cout << "[B-spline]:derivatives error." << endl;
    }
    int K = point_set.size();
    // write A
    Eigen::Vector3d prow(3), vrow(3), arow(3);
    prow << 1, 4, 1;
    vrow << -1, 0, 1;
    arow << 1, -2, 1;
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(K + 4, K + 2);
    for (int i = 0; i < K; ++i)
      A.block(i, i, 1, 3) = (1 / 6.0) * prow.transpose();
    A.block(K, 0, 1, 3) = (1 / 2.0 / ts) * vrow.transpose();
    A.block(K + 1, K - 1, 1, 3) = (1 / 2.0 / ts) * vrow.transpose();
    A.block(K + 2, 0, 1, 3) = (1 / ts / ts) * arow.transpose();
    A.block(K + 3, K - 1, 1, 3) = (1 / ts / ts) * arow.transpose();
    //cout << "A" << endl << A << endl << endl;
    // write b
    Eigen::VectorXd bx(K + 4), by(K + 4), bz(K + 4);
    for (int i = 0; i < K; ++i)
    {
      bx(i) = point_set[i](0);
      by(i) = point_set[i](1);
      bz(i) = point_set[i](2);
    }
    for (int i = 0; i < 4; ++i)
    {
      bx(K + i) = start_end_derivative[i](0);
      by(K + i) = start_end_derivative[i](1);
      bz(K + i) = start_end_derivative[i](2);
    }
    // solve Ax = b
    Eigen::VectorXd px = A.colPivHouseholderQr().solve(bx);
    Eigen::VectorXd py = A.colPivHouseholderQr().solve(by);
    Eigen::VectorXd pz = A.colPivHouseholderQr().solve(bz);
    // convert to control pts
    ctrl_pts.resize(3, K + 2);
    ctrl_pts.row(0) = px.transpose();
    ctrl_pts.row(1) = py.transpose();
    ctrl_pts.row(2) = pz.transpose();
    // cout << "[B-spline]: parameterization ok." << endl;
  }
  double UniformBspline::getTimeSum()
  {
    double tm, tmp;
    if (getTimeSpan(tm, tmp))
      return tmp - tm;
    else
      return -1.0;
  }
} // namespace ego_planner
