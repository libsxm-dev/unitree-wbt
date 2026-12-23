#include "manip/arm_model.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wbc::manip {

namespace {

// 3x3 旋转矩阵，行优先。
using Mat3 = std::array<double, 9>;

Mat3 multiply(const Mat3& a, const Mat3& b) {
  Mat3 r{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      r[static_cast<size_t>(i * 3 + j)] = a[static_cast<size_t>(i * 3)] * b[static_cast<size_t>(j)] +
                                         a[static_cast<size_t>(i * 3 + 1)] * b[static_cast<size_t>(3 + j)] +
                                         a[static_cast<size_t>(i * 3 + 2)] * b[static_cast<size_t>(6 + j)];
    }
  }
  return r;
}

// URDF rpy：R = Rz(yaw)·Ry(pitch)·Rx(roll)。
Mat3 fromRpy(const double rpy[3]) {
  const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
  const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
  const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
  return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
          sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
          -sp, cp * sr, cp * cr};
}

Mat3 fromAxisAngle(const double axis[3], double angle) {
  const double norm = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  if (norm < 1e-12) {
    return {1, 0, 0, 0, 1, 0, 0, 0, 1};
  }
  const double x = axis[0] / norm, y = axis[1] / norm, z = axis[2] / norm;
  const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
  return {t * x * x + c, t * x * y - s * z, t * x * z + s * y,
          t * x * y + s * z, t * y * y + c, t * y * z - s * x,
          t * x * z - s * y, t * y * z + s * x, t * z * z + c};
}

void transform(const Mat3& r, const double v[3], double out[3]) {
  out[0] = r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
  out[1] = r[3] * v[0] + r[4] * v[1] + r[5] * v[2];
  out[2] = r[6] * v[0] + r[7] * v[1] + r[8] * v[2];
}

void transformTranspose(const Mat3& r, const double v[3], double out[3]) {
  out[0] = r[0] * v[0] + r[3] * v[1] + r[6] * v[2];
  out[1] = r[1] * v[0] + r[4] * v[1] + r[7] * v[2];
  out[2] = r[2] * v[0] + r[5] * v[1] + r[8] * v[2];
}

void cross(const double a[3], const double b[3], double out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

bool allFinite(const std::array<double, kArmDof>& q) {
  return std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); });
}

}  // namespace

ArmModel::ArmModel(const ArmModelData& data, const std::array<double, 3>& gravity)
    : link_count_(data.link_count) {
  if (data.links == nullptr || data.link_count == 0 || data.link_count > kMaxLinks) {
    throw std::runtime_error("手臂模型：连杆表为空或超过上限");
  }
  for (int i = 0; i < kArmDof; ++i) {
    arm_joints_[static_cast<size_t>(i)] = data.arm_joints[i];
  }
  for (std::size_t i = 0; i < link_count_; ++i) {
    const ArmLink& src = data.links[i];
    Link& link = links_[i];
    if (i == 0) {
      if (src.parent != -1) {
        throw std::runtime_error("手臂模型：第一个连杆必须是根连杆");
      }
    } else if (src.parent < 0 || static_cast<std::size_t>(src.parent) >= i) {
      throw std::runtime_error("手臂模型：连杆必须按父在前排列");
    }
    link.parent = src.parent;
    link.type = src.type;
    std::copy(src.origin_xyz, src.origin_xyz + 3, link.xyz);
    const double axis_norm = std::sqrt(src.axis[0] * src.axis[0] + src.axis[1] * src.axis[1] +
                                       src.axis[2] * src.axis[2]);
    if (!std::isfinite(axis_norm) || axis_norm < 1e-12) {
      throw std::runtime_error("手臂模型：关节轴为零向量");
    }
    for (int k = 0; k < 3; ++k) {
      link.axis[k] = src.axis[k] / axis_norm;  // 力矩投影与移动关节的位移都按单位轴计算
    }
    link.mass = src.mass;
    std::copy(src.com, src.com + 3, link.com);
    const Mat3 rotation = fromRpy(src.origin_rpy);
    std::copy(rotation.begin(), rotation.end(), std::begin(link.rotation));
  }
  std::array<bool, kMaxLinks> used{};
  for (int i = 0; i < kArmDof; ++i) {
    const int index = arm_joints_[static_cast<size_t>(i)];
    if (index <= 0 || static_cast<std::size_t>(index) >= link_count_ ||
        links_[static_cast<size_t>(index)].type == ArmJointType::Fixed ||
        used[static_cast<size_t>(index)]) {
      throw std::runtime_error("手臂模型：手臂关节下标非法或重复");
    }
    used[static_cast<size_t>(index)] = true;
    links_[static_cast<size_t>(index)].active = true;
  }
  base_acceleration_ = {-gravity[0], -gravity[1], -gravity[2]};
}

void ArmModel::localTransforms(const double* q, std::array<Mat3, kMaxLinks>& rotations,
                               std::array<std::array<double, 3>, kMaxLinks>& offsets) const {
  rotations[0] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  offsets[0] = {0.0, 0.0, 0.0};
  for (std::size_t i = 1; i < link_count_; ++i) {
    const Link& link = links_[i];
    Mat3 rotation{};
    std::copy(std::begin(link.rotation), std::end(link.rotation), rotation.begin());
    std::array<double, 3> r = {link.xyz[0], link.xyz[1], link.xyz[2]};
    if (link.active) {
      if (link.type == ArmJointType::Revolute) {
        rotation = multiply(rotation, fromAxisAngle(link.axis, q[i]));
      } else {
        double offset[3]{};
        transform(rotation, link.axis, offset);
        for (int k = 0; k < 3; ++k) {
          r[static_cast<size_t>(k)] += offset[k] * q[i];
        }
      }
    }
    rotations[i] = rotation;
    offsets[i] = r;
  }
}

void ArmModel::gravityTorque(const std::array<double, kArmDof>& q, std::array<double, kArmDof>& tau,
                             double waist_pitch) const {
  tau.fill(0.0);
  if (!allFinite(q)) {
    return;
  }
  if (!std::isfinite(waist_pitch)) {
    waist_pitch = 0.0;
  }
  std::array<double, kMaxLinks> full{};
  for (int i = 0; i < kArmDof; ++i) {
    full[static_cast<size_t>(arm_joints_[static_cast<size_t>(i)])] = q[static_cast<size_t>(i)];
  }
  std::array<Mat3, kMaxLinks> rotations{};
  std::array<std::array<double, 3>, kMaxLinks> offsets{};
  localTransforms(full.data(), rotations, offsets);

  // 每个连杆：加速度（连杆系）、合力与对连杆原点的合力矩（连杆系，含所有子连杆）。
  std::array<std::array<double, 3>, kMaxLinks> acc{};
  std::array<std::array<double, 3>, kMaxLinks> force{};
  std::array<std::array<double, 3>, kMaxLinks> moment{};
  std::array<double, kMaxLinks> torque{};
  // 躯干前俯 θ 时，躯干系相对根连杆系绕 +y 转了 θ：根部加速度（根连杆系）转到躯干系要乘 R_y(-θ)。
  // 手臂关节的力矩只取决于各自子树的重力，手臂连杆的根是躯干，所以在这里转一次就够了。
  const double cos_w = std::cos(waist_pitch);
  const double sin_w = std::sin(waist_pitch);
  acc[0] = {cos_w * base_acceleration_[0] - sin_w * base_acceleration_[2], base_acceleration_[1],
            sin_w * base_acceleration_[0] + cos_w * base_acceleration_[2]};

  // 正向：父 → 子，传递加速度，得到每个连杆自身的惯性力。
  for (std::size_t i = 1; i < link_count_; ++i) {
    const Link& link = links_[i];
    double a[3]{};
    transformTranspose(rotations[i], acc[static_cast<std::size_t>(link.parent)].data(), a);
    acc[i] = {a[0], a[1], a[2]};
    const double f[3] = {link.mass * a[0], link.mass * a[1], link.mass * a[2]};
    double m[3]{};
    cross(link.com, f, m);
    force[i] = {f[0], f[1], f[2]};
    moment[i] = {m[0], m[1], m[2]};
  }

  // 反向：子 → 父。关节力矩是连杆自身与所有子连杆的合力（力矩）在关节轴上的投影，
  // 算完之后再把整个连杆的合力（力矩）变换回父连杆系累加。
  for (std::size_t i = link_count_ - 1; i >= 1; --i) {
    const Link& link = links_[i];
    const std::size_t parent = static_cast<std::size_t>(link.parent);
    const std::array<double, 3>& value = link.type == ArmJointType::Prismatic ? force[i] : moment[i];
    torque[i] = link.axis[0] * value[0] + link.axis[1] * value[1] + link.axis[2] * value[2];

    double rf[3]{}, rm[3]{}, shifted[3]{};
    transform(rotations[i], force[i].data(), rf);
    transform(rotations[i], moment[i].data(), rm);
    cross(offsets[i].data(), rf, shifted);
    for (int k = 0; k < 3; ++k) {
      force[parent][static_cast<size_t>(k)] += rf[k];
      moment[parent][static_cast<size_t>(k)] += rm[k] + shifted[k];
    }
  }

  for (int i = 0; i < kArmDof; ++i) {
    const double value = torque[static_cast<size_t>(arm_joints_[static_cast<size_t>(i)])];
    if (std::isfinite(value)) {
      tau[static_cast<size_t>(i)] = value;
    }
  }
}

void ArmModel::wristPose(const std::array<double, kArmDof>& q, std::array<double, 6>& left,
                         std::array<double, 6>& right) const {
  left.fill(0.0);
  right.fill(0.0);
  if (!allFinite(q)) {
    return;
  }
  std::array<double, kMaxLinks> full{};
  for (int i = 0; i < kArmDof; ++i) {
    full[static_cast<size_t>(arm_joints_[static_cast<size_t>(i)])] = q[static_cast<size_t>(i)];
  }
  std::array<Mat3, kMaxLinks> rotations{};
  std::array<std::array<double, 3>, kMaxLinks> offsets{};
  localTransforms(full.data(), rotations, offsets);

  // 根连杆系下的位姿。
  std::array<Mat3, kMaxLinks> world_rotations{};
  std::array<std::array<double, 3>, kMaxLinks> world_positions{};
  world_rotations[0] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (std::size_t i = 1; i < link_count_; ++i) {
    const std::size_t parent = static_cast<std::size_t>(links_[i].parent);
    world_rotations[i] = multiply(world_rotations[parent], rotations[i]);
    double shifted[3]{};
    transform(world_rotations[parent], offsets[i].data(), shifted);
    world_positions[i] = {world_positions[parent][0] + shifted[0],
                          world_positions[parent][1] + shifted[1],
                          world_positions[parent][2] + shifted[2]};
  }

  // 末端坐标系：腕 yaw 连杆沿其 +x 方向 0.05 m。
  constexpr double kEeOffset = 0.05;
  const auto fill = [&](int link_index, std::array<double, 6>& out) {
    const std::size_t index = static_cast<std::size_t>(link_index);
    const Mat3& r = world_rotations[index];
    out[0] = world_positions[index][0] + r[0] * kEeOffset;
    out[1] = world_positions[index][1] + r[3] * kEeOffset;
    out[2] = world_positions[index][2] + r[6] * kEeOffset;
    out[3] = std::atan2(r[7], r[8]);
    out[4] = std::asin(std::clamp(-r[6], -1.0, 1.0));
    out[5] = std::atan2(r[3], r[0]);
  };
  fill(arm_joints_[6], left);
  fill(arm_joints_[13], right);
}

}  // namespace wbc::manip
