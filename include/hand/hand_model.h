#pragma once
// 灵巧手运动学模型（由 URDF 生成的数据表 + 正运动学）。
//
// 数据表由 scripts/gen_hand_models.py 从 xr_teleoperate 的手部 URDF 生成，
// 位于 hand_model_data.h。左右手数值不对称，统一从 URDF 提取，不手写镜像。
//
// 关节定义与 URDF 一致：T_child = T_parent · T(origin_xyz, origin_rpy) · Rot(axis, q)。

#include <string>
#include <vector>

#include "common/math.h"

namespace wbc::hand {

// 支持手势重映射的三类灵巧手。
enum class HandKind { Dex3, Brainco, Inspire };
enum class HandSide { Left, Right };

// 一个关节（revolute 或 fixed）。
struct HandJointDef {
  const char* name = "";
  int parent = -1;       // 父关节索引，根关节为 -1
  Vec3 origin_xyz;       // 相对父关节坐标系的平移
  Vec3 origin_rpy;       // 相对父关节坐标系的旋转（roll, pitch, yaw）
  Vec3 axis;             // 关节转轴（fixed 关节为零向量）
  double lower = 0.0;    // 关节下限（rad）
  double upper = 0.0;    // 关节上限（rad）
  int mimic_of = -1;     // 联动关节的源关节索引；非联动为 -1
  double mimic_multiplier = 1.0;
  double mimic_offset = 0.0;
  const char* child_link = "";  // 该关节驱动的 link 名称
};

// 一只手的完整模型。
struct HandModelDef {
  const char* name = "";
  const HandJointDef* joints = nullptr;
  int joint_count = 0;
  const char* const* links = nullptr;  // link 名称表
  int link_count = 0;
};

// 获取指定类型与左右手的模型。
const HandModelDef& handModel(HandKind kind, HandSide side);

class HandKinematics {
 public:
  // q 的排列与模型关节顺序一致，长度等于 joint_count。
  explicit HandKinematics(const HandModelDef& model);

  const HandModelDef& model() const { return model_; }

  // 按名称查找 link，找不到返回 -1。
  int linkIndex(const std::string& name) const;

  // 主动关节（优化变量）索引：revolute 且非联动的关节。
  const std::vector<int>& activeJoints() const { return active_joints_; }

  // 按联动关系展开关节角：q[mimic] = multiplier * q[source] + offset。
  void expandMimic(std::vector<double>& q) const;

  // 正运动学：计算每个 link 在基坐标系下的位置。
  void forwardKinematics(const std::vector<double>& q, std::vector<Vec3>& link_positions) const;

  // 关节 j 在基坐标系下的转轴与原点（需先调用 forwardKinematics 或 jointFrames）。
  void jointFrame(int joint, const std::vector<double>& q, Vec3& axis, Vec3& origin) const;

 private:
  void jointFrames(const std::vector<double>& q, std::vector<Vec3>& axes,
                   std::vector<Vec3>& origins) const;

  const HandModelDef& model_;
  std::vector<int> active_joints_;
  std::vector<int> link_joint_;  // 每个 link 对应的关节索引
};

}  // namespace wbc::hand
