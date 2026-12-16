# 全身动捕重定向：G1 运动学模型、IK 求解器、GMR 重定向、SMPL 姿态、偏航锚定、重采样。
add_library(wbc_retarget STATIC
  g1_model.cpp
  ik_solver.cpp
  gmr_retarget.cpp
  smpl_retarget.cpp
  yaw_anchor.cpp
  body_resampler.cpp)
target_link_libraries(wbc_retarget PUBLIC wbc_options wbc_thirdparty wbc_common)
