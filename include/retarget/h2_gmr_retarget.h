#pragma once
// GMR（General Motion Retargeting）风格的人体 → H2 运动重定向（含头部两个关节）。
//
// 输入：Pico 全身动捕的 24 个关节位姿。
// 输出：31 个 H2 关节角（顺序与 H2.urdf 一致），其中头部两个关节
//   kHeadPitchJoint = 15（head_pitch_joint）、kHeadYawJoint = 16（head_yaw_joint）。
//
// 流程与 G1 版 GmrRetargeter::retargetFullBody 相同：
//   1. Pico 坐标（Y-up）变换到机器人坐标（Z-up）；
//   2. 以骨盆为基准按人体身高缩放各关键点；
//   3. 叠加各任务的旋转/位置偏置，并按最低脚底落地；
//   4. 两张任务表依次做逆运动学（先姿态与脚，再位置），warm start。
// 逆运动学用本文件自带的运行期尺寸求解器（与 IkSolver 同一套算法，不实例化 G1 的定长版本）。
//
// 任务表（h2_gmr_config）由 gmr_config.h 的两张 G1 表改写而来：刚体名换成 H2 的连杆名，
// 人体关节、权重、偏置都不变，另加一项头部任务。
//
// 脚部刚体的选择：H2.urdf 没有 *_toe_link，腿链末端是 *_ankle_pitch_link（踝 pitch 关节
// 驱动的连杆，即 H2 的脚掌连杆），因此脚部任务用它代替 G1 的 *_toe_link，位置偏置仍为
// {0.05, 0, 0}。注意这与 G1 的差别：G1 的 toe_link 原点就在脚底，而 H2 的
// ankle_pitch_link 原点在踝关节处（零位时比脚底高约 5.4 cm），所以脚部目标点落在踝关节
// 高度而不是脚底。头部两个关节的结果不受这个差别影响（它们只取决于头与躯干的相对姿态）。
//
// 头部任务（两张表都有）：
//   机器人刚体 = head_yaw_link（head_yaw_joint 驱动的连杆，腿、臂、躯干之后的末端），
//   人体关节 = vr::kHead，只跟踪姿态（位置权重 0），姿态权重 1.0，
//   旋转偏置 = gmr_config::kBodyRotOffset（与躯干任务相同），位置偏置为零。
//
// 头部权重取 1.0 而不是与躯干相同的 10.0 的原因：
//   头部只有 pitch、yaw 两个关节，绕机器人前进轴（x）的滚转是头部关节产生不了的，只能由
//   躯干（腰 roll）代偿。躯干任务的权重是 10，躯干姿态的代价是头部的 100 倍：头部滚转时
//   求解器只会让躯干分担约 1/101 的滚转（合成数据实测：头部滚转 20° 时腰 roll 只动 0.20°），
//   其余留在头部残差里，头部关节角不受影响。
//   如果把头部权重提到与躯干一样高，求解器会为了跟随头部滚转而让躯干跟着倾斜
//   （合成数据实测：头部滚转 20° 时腰 roll 分担 10°，即一半），整个上身和手臂都跟着头歪，
//   这不是想要的结果。
//   而 pitch 与 yaw 是头部关节可以精确达到的，权重 1.0 已经足以让它们收敛到目标值
//   （合成数据实测残差在 0.001° 以内）。
//
// 头部关节转轴的含义（来自 H2.urdf，按右手定则；机器人坐标系 x 向前、y 向左、z 向上）：
//   head_pitch 绕 +y，正值 = 低头；head_yaw 绕 +z，正值 = 向左转头。
//   当人体头部相对躯干带有滚转分量时，pitch / yaw 取的是"能到达的最接近姿态"
//   （与最小二乘最优解一致），不再等于直接分解的 pitch / yaw，这是两个关节的自由度决定的。
//
// 冷启动预热：构造或 reset() 之后的第一帧从站立零位求解，与目标差距大，首帧远未收敛，
// 因此第一帧会把常规求解序列（retarget 是表 1 → 表 2，retargetUpperBody 只有一张上肢表，
// 且手臂关节以解析得到的自然姿态为初值）重复多轮直到结果不再变化，使首帧即到达稳态。
//
// 线程安全：retarget 虽然是 const 成员，但内部有 warm start 状态（可变成员），不是线程安全的，
// 同一个对象只能在一个线程里按帧调用。
//
// 未在真实动捕数据上验证：头部的旋转偏置（沿用躯干的 kBodyRotOffset）、pitch / yaw 的
// 正负号、以及人体数据朝向与机器人朝向的对应关系，都必须在硬件上确认。

#include <array>
#include <memory>
#include <string>

#include "retarget/gmr_config.h"
#include "retarget/h2_model.h"
#include "vr/vr_state.h"

namespace wbc::retarget {

// H2 重定向用的配置表（人体缩放表与两张任务表）。
namespace h2_gmr_config {

using gmr_config::MatchEntry;
using gmr_config::ScaleEntry;

// 人体关节缩放表：G1 的 14 项 + 头部。头部任务只跟踪姿态，位置不参与求解，
// 这一项的作用是让头部姿态也走"坐标变换 + 有效性检查"的同一条路径。
inline constexpr std::array<ScaleEntry, 15> kHumanScaleTable = {{
    {vr::kPelvis, 0.9},
    {vr::kSpine3, 0.9},
    {vr::kHead, 0.9},
    {vr::kLeftHip, 0.9},
    {vr::kRightHip, 0.9},
    {vr::kLeftKnee, 0.9},
    {vr::kRightKnee, 0.9},
    {vr::kLeftFoot, 0.9},
    {vr::kRightFoot, 0.9},
    {vr::kLeftShoulder, 0.8},
    {vr::kRightShoulder, 0.8},
    {vr::kLeftElbow, 0.8},
    {vr::kRightElbow, 0.8},
    {vr::kLeftWrist, 0.8},
    {vr::kRightWrist, 0.8},
}};

// ik_match_table1：先跟踪姿态与脚的位置。
inline constexpr std::array<MatchEntry, 15> kIkMatchTable1 = {{
    {"pelvis", vr::kPelvis, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_hip_yaw_link", vr::kLeftHip, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_knee_link", vr::kLeftKnee, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_ankle_pitch_link", vr::kLeftFoot, 100.0, 10.0, {0.05, 0.0, 0.0},
     gmr_config::kBodyRotOffset},
    {"right_hip_yaw_link", vr::kRightHip, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"right_knee_link", vr::kRightKnee, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"right_ankle_pitch_link", vr::kRightFoot, 100.0, 10.0, {0.05, 0.0, 0.0},
     gmr_config::kBodyRotOffset},
    {"torso_link", vr::kSpine3, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"head_yaw_link", vr::kHead, 0.0, 1.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_shoulder_yaw_link", vr::kLeftShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kLeftShoulderRotOffset},
    {"left_elbow_link", vr::kLeftElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kLeftArmRotOffset},
    {"left_wrist_yaw_link", vr::kLeftWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kLeftArmRotOffset},
    {"right_shoulder_yaw_link", vr::kRightShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightShoulderRotOffset},
    {"right_elbow_link", vr::kRightElbow, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightArmRotOffset},
    {"right_wrist_yaw_link", vr::kRightWrist, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightArmRotOffset},
}};

// ik_match_table2：在表 1 的结果上补跟踪骨盆、髋、膝的位置。
// 两张表按顺序一一对应（同一刚体、同一关节、同一偏置），只有权重不同。
inline constexpr std::array<MatchEntry, 15> kIkMatchTable2 = {{
    {"pelvis", vr::kPelvis, 10.0, 5.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_hip_yaw_link", vr::kLeftHip, 10.0, 5.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_knee_link", vr::kLeftKnee, 10.0, 5.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_ankle_pitch_link", vr::kLeftFoot, 100.0, 10.0, {0.05, 0.0, 0.0},
     gmr_config::kBodyRotOffset},
    {"right_hip_yaw_link", vr::kRightHip, 10.0, 5.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"right_knee_link", vr::kRightKnee, 10.0, 5.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"right_ankle_pitch_link", vr::kRightFoot, 100.0, 10.0, {0.05, 0.0, 0.0},
     gmr_config::kBodyRotOffset},
    {"torso_link", vr::kSpine3, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"head_yaw_link", vr::kHead, 0.0, 1.0, {0.0, 0.0, 0.0}, gmr_config::kBodyRotOffset},
    {"left_shoulder_yaw_link", vr::kLeftShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kLeftShoulderRotOffset},
    {"left_elbow_link", vr::kLeftElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kLeftArmRotOffset},
    {"left_wrist_yaw_link", vr::kLeftWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, gmr_config::kLeftArmRotOffset},
    {"right_shoulder_yaw_link", vr::kRightShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightShoulderRotOffset},
    {"right_elbow_link", vr::kRightElbow, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightArmRotOffset},
    {"right_wrist_yaw_link", vr::kRightWrist, 0.0, 10.0, {0.0, 0.0, 0.0},
     gmr_config::kRightArmRotOffset},
}};

// 上肢任务表（手臂 + 头部），用于 retargetUpperBody：躯干与下肢固定在站立零位，只优化手臂与头部。
// 权重：腕位置 50、腕姿态 10、肘位置 5、头部姿态 1.0；肘的姿态权重为 0（肘连杆的姿态由肘、腕位置
// 和腕姿态确定）。目标本身由 retargetUpperBody 给出（见该函数的注释）：手臂目标来自 H2 模型的几何，
// 头部目标由头显朝向每帧直接算出（偏航相对躯干、俯仰相对水平面）；不使用这里的旋转偏置，也不取自缩放表。
inline constexpr std::array<MatchEntry, 5> kUpperBodyMatchTable = {{
    {"left_wrist_yaw_link", vr::kLeftWrist, 50.0, 10.0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}},
    {"left_elbow_link", vr::kLeftElbow, 5.0, 0.0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}},
    {"right_wrist_yaw_link", vr::kRightWrist, 50.0, 10.0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}},
    {"right_elbow_link", vr::kRightElbow, 5.0, 0.0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}},
    {"head_yaw_link", vr::kHead, 0.0, 1.0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}},
}};

}  // namespace h2_gmr_config

class H2GmrRetargeter {
 public:
  static constexpr int kJointCount = 31;
  static constexpr int kHeadPitchJoint = 15;
  static constexpr int kHeadYawJoint = 16;

  // actual_human_height：操作者身高（米），用于修正缩放比例。
  explicit H2GmrRetargeter(double actual_human_height = 1.75);
  ~H2GmrRetargeter();

  H2GmrRetargeter(const H2GmrRetargeter&) = delete;
  H2GmrRetargeter& operator=(const H2GmrRetargeter&) = delete;

  // 丢弃热启动状态，下一帧从站立零位重新求解（下一帧同时启用冷启动预热）。
  void reset();

  // 全身重定向，只输出 31 个关节角（不含根位置与根姿态）。
  // 成功返回 true 并写入 q；输入无效或求解失败时返回 false，q 保持不变。
  bool retarget(const vr::BodyState& body, std::array<double, kJointCount>& q) const;

  // 取出头部两个关节角 {head_pitch, head_yaw}，并按 H2.urdf 的限位截断。
  std::array<double, 2> headJoints(const std::array<double, kJointCount>& q) const;

  // 上肢重定向：躯干与下肢固定在站立零位，只优化手臂 14 个关节与头部 2 个关节。
  // 手臂位置目标只用到关节位置；腕部与头部用动捕关节的姿态，但都不依赖动捕关节坐标系的朝向约定
  // （见 armTargets 与下面的头部说明）：
  //
  // 手臂（按方向与弯曲比例）：机器人"肩 → 腕"指向人体"肩 → 腕"的方向；肘关节角按人体肩到腕的距离占
  // 手臂全长的比例确定，比例 1（人体手臂伸直）时机器人手臂伸到最长。肩 pitch / roll 解析求出，
  // 肩 yaw 取零（见 armTargets）。肘、腕位置目标与腕连杆的姿态目标交给 GMR 求解器，
  // 手臂关节以自然姿态为初值，解出的关节角带关节限位。
  //
  // 头部姿态：每帧由头显朝向直接算出——偏航是头显前向相对躯干朝向（肩、髋连线确定）的夹角，向左为正；
  // 俯仰是头显前向相对水平面的仰角，取反（低头为正）。头显位姿无效时沿用上一帧的目标，reset() 后回到
  // 零位。位置不参与。
  //
  // 成功返回 true 并写入 arm_joints（左臂 7 + 右臂 7，顺序与 lowstate 电机 15..28 一致）
  // 与 head {head_pitch, head_yaw}（电机 29、30）；输入无效或求解失败时返回 false，两者保持不变。
  bool retargetUpperBody(const vr::BodyState& body, const vr::HeadState& hmd,
                         std::array<double, 14>& arm_joints, std::array<double, 2>& head) const;

 private:
  struct Solver;  // 运行期尺寸的阻尼最小二乘 IK 求解器，定义在 .cpp 中

  // 机器人一条手臂在站立零位下的几何（由 H2 模型的正运动学得到，世界系）。
  // 记肩 pitch 关节原点为 S、roll 关节原点为 O（O = S + roll_origin）。
  // 肩 pitch、roll 为零时：O → 肘连杆原点 = upper_from_roll；肘关节角为 θ、腕关节为零时
  // 肘 → 腕 = fore_perp·cosθ + (elbow_axis × fore_perp)·sinθ + fore_parallel·elbow_axis，
  // 且 upper_from_roll · (肘 → 腕) = a·cosθ + b·sinθ + c。
  struct ArmChain {
    Vec3 shoulder;           // 肩 pitch 关节原点 S
    Vec3 pitch_axis;         // 肩 pitch 关节轴
    Vec3 roll_origin;        // O − S
    Vec3 roll_axis;          // 肩 roll 关节轴
    double pitch_lower = 0.0;
    double pitch_upper = 0.0;
    double roll_lower = 0.0;
    double roll_upper = 0.0;
    Vec3 upper_from_roll;    // O → 肘连杆原点
    Vec3 elbow_axis;         // 肘关节轴
    Quat elbow_frame;        // 肘连杆系的姿态
    Vec3 elbow_axis_local;   // 肘关节轴在肘连杆系下的分量
    Vec3 fore_perp;          // 肘 → 腕（θ = 0）中垂直于肘轴的分量
    double fore_parallel = 0.0;  // 肘 → 腕（θ = 0）沿肘轴的分量
    double upper_length = 0.0;    // |upper_from_roll|
    double fore_length = 0.0;     // |肘 → 腕|
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    double elbow_straight = 0.0;  // 手臂伸到最长时的肘关节角
    double elbow_lower = 0.0;     // 肘关节下限
    double reach_max = 0.0;       // 肘关节在 straight 时的 O → 腕距离
    double reach_min = 0.0;       // 肘关节在下限时的 O → 腕距离
    // 腕部三个关节（roll、pitch、yaw）：各关节原点在其父连杆系下的位置、关节轴（连杆系）与限位。
    Vec3 wrist_origin[3];
    Vec3 wrist_axis[3];
    double wrist_lower[3] = {0.0, 0.0, 0.0};
    double wrist_upper[3] = {0.0, 0.0, 0.0};
    // "骨骼对齐系 → 前臂连杆系"的常值旋转（由 URDF 得到）：骨骼对齐系的 x 沿前臂指向手、y 为肘关节轴，
    // 它的三个轴在前臂连杆系（腕 roll 为零时的 roll 连杆系）下的分量就是它的列。
    Quat forearm_link_from_bone;
  };
  static ArmChain makeArmChain(const std::string& side);

  // 一条手臂的目标与对应的自然姿态（肩 yaw 为零）。
  struct ArmPose {
    Vec3 elbow;                // 肘位置目标
    Vec3 wrist;                // 腕位置目标
    Quat wrist_orientation;    // 腕连杆姿态目标
    double pitch = 0.0;        // 肩 pitch
    double roll = 0.0;         // 肩 roll
    double elbow_angle = 0.0;  // 肘关节角
    double wrist_roll = 0.0;   // 腕 roll（旋前 / 旋后）
    double wrist_pitch = 0.0;  // 腕 pitch（屈伸）
    double wrist_yaw = 0.0;    // 腕 yaw（侧偏）
  };

  // 上一帧输出的自然姿态：用于在多个解之间保持连续，并限制每帧的变化量。
  struct ArmState {
    bool valid = false;
    double pitch = 0.0;
    double roll = 0.0;
    double elbow = 0.0;
    double wrist[3] = {0.0, 0.0, 0.0};
    bool hinge_valid = false;  // 是否已经得到过有效的人体肘轴
    Vec3 hinge_in_elbow;       // 人体肘轴在动捕肘关节系下的分量（手臂伸直时沿用）
  };

  // 由人体上臂、前臂方向（单位向量，机器人系）与肘、腕关节姿态求机器人的手臂目标与自然姿态：
  // 机器人"肩 pitch 关节原点 → 腕"的方向取人体"肩 → 腕"的方向，肘关节角按人体肩到腕的距离占
  // 手臂全长的比例确定（比例 1 = 人体手臂伸直 → 机器人手臂伸到最长），肩 pitch / roll 解析求出
  // （超限时取最接近的限位），肩 yaw 取零。
  // 腕部三个关节跟随人体腕关节相对前臂的转动。动捕肘关节系与机器人前臂连杆系的对应关系按 URDF 推算：
  // 机器人一侧取前臂连杆系（URDF）里"沿前臂的方向"和"肘关节轴"两个方向；动捕一侧取同样的两个方向
  // 在动捕肘关节系下的分量（前臂方向由肘、腕位置得到，肘轴由上臂与前臂的弯曲平面得到，手臂伸直时
  // 沿用上一次的值，方向相反时不更新）。这两个方向在两侧的坐标之间确定一个常值旋转 C，腕关节相对
  // 肘关节的转动 R_elbow⁻¹·R_wrist 换到前臂连杆系就是 C·(R_elbow⁻¹·R_wrist)·C⁻¹，再分解成腕
  // roll / pitch / yaw（旋前 / 旋后、屈伸、侧偏），超限时截断到限位。这样不依赖动捕关节坐标系的
  // 朝向约定，也不需要以某一帧为基准。前提是动捕肘关节系随前臂转动、肘腕关节共用同一套坐标系约定。
  // 手臂还没有弯过（肘轴未知）时腕关节保持不动；肘轴一旦得到就保存下来，暂停恢复后继续沿用。
  // 目标与自然姿态一一对应，求解器以自然姿态为初值。
  // state 保存上一帧的自然姿态（valid 为 false 表示没有）：有多个解时取离上一帧最近的那个，
  // 并限制各关节角每帧的变化量，避免目标在不可达区域里跳变时手臂猛甩。
  static ArmPose armTargets(const ArmChain& chain, const Vec3& upper_dir, const Vec3& fore_dir,
                            const Quat& elbow_orientation, const Quat& wrist_orientation, ArmState& state);

  // 头部目标：上一次由头显朝向算出的机器人头部姿态（偏航相对躯干、俯仰相对水平面，见 .cpp）。
  // 头显位姿无效时沿用它；reset() 之后回到零位，直到头显位姿重新有效。
  mutable Quat last_head_target_{};
  mutable bool last_head_target_valid_ = false;
  mutable std::array<ArmState, 2> arm_state_{};

  double scale_ratio_ = 1.0;
  std::unique_ptr<Solver> solver_;
  // 热启动状态与预热标记：retarget 是 const 成员，但重定向本身是有状态的（warm start）。
  mutable std::array<double, H2Model::kQposSize> qpos_{};
  // 冷启动预热标记：构造或 reset() 后置位，第一帧求解成功后清除。
  // 求解失败（输入无效等）时保持置位，下一帧有效输入仍然预热。
  mutable bool warmup_pending_ = true;
  // 上肢重定向单独的热启动状态与预热标记（与全身重定向互不影响）。
  mutable std::array<double, H2Model::kQposSize> upper_qpos_{};
  mutable bool upper_warmup_pending_ = true;
  ArmChain left_arm_{};
  ArmChain right_arm_{};
};

}  // namespace wbc::retarget
