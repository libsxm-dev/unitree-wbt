# eef 模块：末端执行器控制（指令发布）与状态订阅（数据采集）。
#
# inspire_idl：因时手自定义消息的序列化代码（第三方生成，不参与告警检查）。
# 单独成一个目标，其它模块需要因时手消息时直接链接它，不要重复编译 libs/ 下的源文件。
set(WBC_INSPIRE_IDL_DIR ${CMAKE_SOURCE_DIR}/libs/inspire_idl)
add_library(wbc_inspire_idl STATIC
  ${WBC_INSPIRE_IDL_DIR}/inspire_hand_ctrl.cpp
  ${WBC_INSPIRE_IDL_DIR}/inspire_hand_state.cpp)
target_include_directories(wbc_inspire_idl PRIVATE ${WBC_INSPIRE_IDL_DIR})
target_link_libraries(wbc_inspire_idl PUBLIC wbc_thirdparty)
target_compile_options(wbc_inspire_idl PRIVATE -w)

add_library(wbc_eef STATIC
  hand_controller.cpp
  dex1_controller.cpp
  dex3_controller.cpp
  brainco_controller.cpp
  inspire_controller.cpp
  inspire_h1_controller.cpp
  hand_state_monitor.cpp)
target_link_libraries(wbc_eef PUBLIC wbc_options wbc_thirdparty wbc_common wbc_robot
  wbc_inspire_idl)
