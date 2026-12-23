# manip 模块：lowcmd 手臂控制线程，以及手臂模型（重力补偿力矩与腕部正运动学，
# 连杆表由 scripts/gen_arm_model.py 从 URDF 生成）。
add_library(wbc_manip STATIC
  arm_controller.cpp
  arm_model.cpp)
target_link_libraries(wbc_manip PUBLIC wbc_options wbc_thirdparty wbc_common wbc_robot)
