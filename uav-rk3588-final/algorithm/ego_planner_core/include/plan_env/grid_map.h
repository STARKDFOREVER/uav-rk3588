#ifndef _GRID_MAP_H
#define _GRID_MAP_H

// ============================================================================
// 三维滚动占据栅格地图（Insert-Only + 水平滑窗）
// 职责：维护固定尺寸的局部三维膨胀占据体素网格，供 EGO 优化器与 A* 实时碰撞查询。
//       只插入不逐帧清零（防止雷达视场死角遗忘障碍），仅当体素滑出滚动窗口时清除。
// ============================================================================

#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace std;

// constant parameters

// 栅格地图几何与膨胀参数
struct MappingParameters {

  /* map properties */
  Eigen::Vector3d map_origin_, map_size_;
  Eigen::Vector3d map_min_boundary_, map_max_boundary_;  // map range in pos
  Eigen::Vector3i map_voxel_num_;                        // map range in index
  Eigen::Vector3d local_update_range_;
  double resolution_, resolution_inv_;
  double obstacles_inflation_;
  string frame_id_;

  /* local map update and clear */
  int local_map_margin_;

  /* visualization */
  double visualization_truncate_height_, virtual_ceil_height_, ground_height_;
  /* virtual floor (minimum flight height). -inf when disabled. */
  double virtual_ground_height_;
};

// intermediate mapping data

// 栅格地图运行时数据（一维平铺的膨胀占据缓存与当前局部更新范围）
struct MappingData {
  // inflated occupancy of each voxel, built from the sensed point cloud

  std::vector<char> occupancy_buffer_inflate_;

  // drone position

  Eigen::Vector3d camera_pos_;

  // range of updating grid

  Eigen::Vector3i local_bound_min_, local_bound_max_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class GridMap {
public:
  GridMap() {}
  ~GridMap() {}

  // occupancy map management
  void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

  inline void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id);
  inline void indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos);
  inline int toAddress(const Eigen::Vector3i& id);
  inline int toAddress(int& x, int& y, int& z);
  inline bool isInMap(const Eigen::Vector3d& pos);
  inline bool isInMap(const Eigen::Vector3i& idx);

  inline int getInflateOccupancy(Eigen::Vector3d pos);

  inline void boundIndex(Eigen::Vector3i& id);

  // 初始化地图几何尺寸、分辨率、障碍膨胀半径、虚拟天花板与底层高度，并分配占据缓存
  void initMap(double resolution, const Eigen::Vector3d& map_size, const Eigen::Vector3d& local_update_range,
               double obstacles_inflation, double virtual_ceil_height, double ground_height,
               int local_map_margin, const string& frame_id = "world");

  // 将一帧已去畸变的世界系点云按 update_range 裁剪并各向同性膨胀写入占据缓存（0->1 只增不删）
  void sensedPoints(const std::vector<Eigen::Vector3d>& cloud, const Eigen::Vector3d& pose);

  // Instrumentation of the last sensedPoints() call (milliseconds). Handy when
  // tuning the map on the real machine: it shows whether the per-frame cost is
  // dominated by clearing the update box or by inflating the points.
  double prof_clear_ms = 0.0;
  double prof_inflate_ms = 0.0;

  // a virtual floor at height z (in world frame): the planner will not plan below
  // it. Set to -inf to disable. Symmetric to virtual_ceil_height.
  void setVirtualGroundHeight(double z) { mp_.virtual_ground_height_ = z; }
  // Exact post-inflation center-height boundary, including newly exposed cells.
  void setMinimumCenterHeight(double z) { minimum_center_height_ = z; }

  // 滚动窗口水平平移（仅平移 X/Y，不平移 Z）：保留仍在窗口内的旧障碍，丢弃后方滑出体素并清零前方新体素
  void recenter(const Eigen::Vector3d& center);

  inline double getResolution();

  typedef std::shared_ptr<GridMap> Ptr;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  double minimum_center_height_ = -1e9;
  MappingParameters mp_;
  MappingData md_;
};

/* ============================== definition of inline function
 * ============================== */

inline int GridMap::toAddress(const Eigen::Vector3i& id) {
  return id(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + id(1) * mp_.map_voxel_num_(2) + id(2);
}

inline int GridMap::toAddress(int& x, int& y, int& z) {
  return x * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + y * mp_.map_voxel_num_(2) + z;
}

inline void GridMap::boundIndex(Eigen::Vector3i& id) {
  Eigen::Vector3i id1;
  id1(0) = max(min(id(0), mp_.map_voxel_num_(0) - 1), 0);
  id1(1) = max(min(id(1), mp_.map_voxel_num_(1) - 1), 0);
  id1(2) = max(min(id(2), mp_.map_voxel_num_(2) - 1), 0);
  id = id1;
}

// 查询世界坐标 pos 的膨胀占据状态：-1=超出地图窗口(未知)，0=自由空间，1=障碍物/低于最低安全高度
inline int GridMap::getInflateOccupancy(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return -1;
  if (pos.z() < minimum_center_height_) return 1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  return int(md_.occupancy_buffer_inflate_[toAddress(id)]);
}

inline bool GridMap::isInMap(const Eigen::Vector3d& pos) {
  if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
      pos(2) < mp_.map_min_boundary_(2) + 1e-4) {
    return false;
  }
  if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
      pos(2) > mp_.map_max_boundary_(2) - 1e-4) {
    return false;
  }
  return true;
}

inline bool GridMap::isInMap(const Eigen::Vector3i& idx) {
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0) {
    return false;
  }
  if (idx(0) > mp_.map_voxel_num_(0) - 1 || idx(1) > mp_.map_voxel_num_(1) - 1 ||
      idx(2) > mp_.map_voxel_num_(2) - 1) {
    return false;
  }
  return true;
}

inline void GridMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id) {
  for (int i = 0; i < 3; ++i) id(i) = floor((pos(i) - mp_.map_origin_(i)) * mp_.resolution_inv_);
}

inline void GridMap::indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos) {
  for (int i = 0; i < 3; ++i) pos(i) = (id(i) + 0.5) * mp_.resolution_ + mp_.map_origin_(i);
}

inline double GridMap::getResolution() { return mp_.resolution_; }

#endif
