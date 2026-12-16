#pragma once
// 基础数学库：三维向量、四元数、旋转矩阵与常用的旋转运算。
// 约定：四元数统一使用 (w, x, y, z) 顺序；角度单位为弧度。
// 本文件为纯头文件实现，供全身重定向、手势重映射等模块共用。

#include <array>
#include <cmath>

namespace wbc {

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// 三维向量
// ---------------------------------------------------------------------------
struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3& v, double s) { return {v.x * s, v.y * s, v.z * s}; }
inline Vec3 operator*(double s, const Vec3& v) { return v * s; }
inline Vec3 operator-(const Vec3& v) { return {-v.x, -v.y, -v.z}; }
inline Vec3& operator+=(Vec3& a, const Vec3& b) {
  a.x += b.x;
  a.y += b.y;
  a.z += b.z;
  return a;
}

inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline double norm(const Vec3& v) { return std::sqrt(dot(v, v)); }

inline bool isFinite(const Vec3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// 归一化；长度过小或非有限值时返回零向量。
inline Vec3 normalized(const Vec3& v) {
  const double n = norm(v);
  if (!std::isfinite(n) || n < 1e-12) {
    return {};
  }
  return v * (1.0 / n);
}

inline Vec3 lerp(const Vec3& a, const Vec3& b, double t) { return a * (1.0 - t) + b * t; }

// ---------------------------------------------------------------------------
// 四元数 (w, x, y, z)
// ---------------------------------------------------------------------------
struct Quat {
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline double dot(const Quat& a, const Quat& b) {
  return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

inline bool isFinite(const Quat& q) {
  return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

// 归一化；非法输入时返回单位四元数。
inline Quat normalized(const Quat& q) {
  const double n = std::sqrt(dot(q, q));
  if (!std::isfinite(n) || n < 1e-12) {
    return {};
  }
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

inline Quat conjugate(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat inverse(const Quat& q) { return conjugate(normalized(q)); }

inline Quat operator*(const Quat& a, const Quat& b) {
  return {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

// 用四元数旋转向量。
inline Vec3 rotate(const Quat& q_in, const Vec3& v) {
  const Quat q = normalized(q_in);
  const Vec3 u{q.x, q.y, q.z};
  const Vec3 t = cross(u, v) * 2.0;
  return v + t * q.w + cross(u, t);
}

// 绕单位轴旋转 angle 弧度。
inline Quat quatFromAxisAngle(const Vec3& axis_in, double angle) {
  const Vec3 axis = normalized(axis_in);
  const double half = 0.5 * angle;
  const double s = std::sin(half);
  return normalized({std::cos(half), axis.x * s, axis.y * s, axis.z * s});
}

// 旋转向量（轴角，axis * angle）转四元数。
inline Quat quatFromRotVec(const Vec3& rv) {
  const double angle = norm(rv);
  if (!std::isfinite(angle) || angle < 1e-12) {
    return {};
  }
  const double half = 0.5 * angle;
  const double s = std::sin(half) / angle;
  return normalized({std::cos(half), rv.x * s, rv.y * s, rv.z * s});
}

// 四元数转旋转向量；结果保证 w >= 0（最短弧）。
inline Vec3 rotVecFromQuat(Quat q) {
  q = normalized(q);
  if (q.w < 0.0) {
    q = {-q.w, -q.x, -q.y, -q.z};
  }
  const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  if (s < 1e-12) {
    return {2.0 * q.x, 2.0 * q.y, 2.0 * q.z};
  }
  const double angle = 2.0 * std::atan2(s, q.w);
  return Vec3{q.x, q.y, q.z} * (angle / s);
}

// 绕 Z 轴的偏航四元数（Z-up 坐标系）。
inline Quat yawQuatZ(double yaw) { return {std::cos(0.5 * yaw), 0.0, 0.0, std::sin(0.5 * yaw)}; }

// 绕 Y 轴的偏航四元数（Y-up 坐标系）。
inline Quat yawQuatY(double yaw) { return {std::cos(0.5 * yaw), 0.0, std::sin(0.5 * yaw), 0.0}; }

// 四元数在 Z-up 坐标系下的偏航角。
inline double yawFromQuatZ(const Quat& q_in) {
  const Quat q = normalized(q_in);
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// 四元数在 Y-up 坐标系下的偏航角。
inline double yawFromQuatY(const Quat& q_in) {
  const Quat q = normalized(q_in);
  return std::atan2(2.0 * (q.w * q.y + q.x * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
}

// 归一化线性插值（自动取最短路径）。
inline Quat nlerp(Quat a, Quat b, double t) {
  if (dot(a, b) < 0.0) {
    b = {-b.w, -b.x, -b.y, -b.z};
  }
  return normalized({(1.0 - t) * a.w + t * b.w, (1.0 - t) * a.x + t * b.x,
                     (1.0 - t) * a.y + t * b.y, (1.0 - t) * a.z + t * b.z});
}

// 四元数 (x, y, z, w) 顺序转内部 (w, x, y, z) 顺序。
inline Quat quatFromXyzw(double x, double y, double z, double w) {
  return normalized({w, x, y, z});
}

// 内部顺序转 (x, y, z, w) 顺序。
inline std::array<double, 4> quatToXyzw(const Quat& q) { return {q.x, q.y, q.z, q.w}; }

// 绕固定轴 X-Y-Z 的欧拉角（roll, pitch, yaw）转四元数。
inline Quat quatFromRpy(double roll, double pitch, double yaw) {
  return quatFromAxisAngle({0, 0, 1}, yaw) * quatFromAxisAngle({0, 1, 0}, pitch) *
         quatFromAxisAngle({1, 0, 0}, roll);
}

// ---------------------------------------------------------------------------
// 旋转矩阵
// ---------------------------------------------------------------------------
struct Mat3 {
  double m[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
};

inline Mat3 matFromQuat(const Quat& q_in) {
  const Quat q = normalized(q_in);
  const double ww = q.w * q.w, xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
  const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
  const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
  Mat3 r;
  r.m[0][0] = ww + xx - yy - zz;
  r.m[0][1] = 2.0 * (xy - wz);
  r.m[0][2] = 2.0 * (xz + wy);
  r.m[1][0] = 2.0 * (xy + wz);
  r.m[1][1] = ww - xx + yy - zz;
  r.m[1][2] = 2.0 * (yz - wx);
  r.m[2][0] = 2.0 * (xz - wy);
  r.m[2][1] = 2.0 * (yz + wx);
  r.m[2][2] = ww - xx - yy + zz;
  return r;
}

inline Vec3 matApply(const Mat3& r, const Vec3& v) {
  return {r.m[0][0] * v.x + r.m[0][1] * v.y + r.m[0][2] * v.z,
          r.m[1][0] * v.x + r.m[1][1] * v.y + r.m[1][2] * v.z,
          r.m[2][0] * v.x + r.m[2][1] * v.y + r.m[2][2] * v.z};
}

inline Mat3 matMul(const Mat3& a, const Mat3& b) {
  Mat3 out;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    }
  }
  return out;
}

inline Mat3 matTranspose(const Mat3& a) {
  Mat3 out;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out.m[i][j] = a.m[j][i];
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// 杂项
// ---------------------------------------------------------------------------
inline double clampValue(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// 把角度折叠到 [-pi, pi)。
inline double wrapToPi(double angle) {
  double wrapped = std::fmod(angle + kPi, 2.0 * kPi);
  if (wrapped < 0.0) {
    wrapped += 2.0 * kPi;
  }
  return wrapped - kPi;
}

// 在 reference 附近展开角度，避免 +-pi 跳变。
inline double unwrapNear(double angle_wrapped, double reference_unwrapped) {
  return reference_unwrapped + wrapToPi(angle_wrapped - reference_unwrapped);
}

// 判断数组中是否全部为有限数值。
inline bool allFinite(const double* data, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    if (!std::isfinite(data[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace wbc
