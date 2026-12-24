# 全身动捕重定向：G1 运动学模型、IK 求解器、GMR 重定向、SMPL 姿态、偏航锚定、重采样；
# H2 运动学模型与 H2 的 GMR 重定向（含头部关节）。
add_library(wbc_retarget STATIC
  g1_model.cpp
  ik_solver.cpp
  gmr_retarget.cpp
  smpl_retarget.cpp
  pose82d.cpp
  yaw_anchor.cpp
  body_resampler.cpp
  h2_model.cpp
  h2_gmr_retarget.cpp)
target_link_libraries(wbc_retarget PUBLIC wbc_options wbc_thirdparty wbc_common)
