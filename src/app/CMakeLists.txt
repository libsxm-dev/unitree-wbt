# 主程序：wbc_pico_teleop_cpp（VR 输入 → 重定向 → 505 运控指令 → 末端 → 数据采集）。
add_executable(wbc_pico_teleop_cpp
  teleop_app.cpp
  mobile_teleop_app.cpp
  vr_stream_bridge.cpp
  api_command_queue.cpp
  replay.cpp
  main.cpp)
# 仅用于没有机器人的离线测试：编译时跳过 H2D 的视频服务开关
# （它要访问真实机器人；跳过时 H2D 头部双目流仍然会尝试接收）。
option(WBC_OFFLINE_TEST "离线测试：跳过 H2D 视频服务开关" OFF)
if(WBC_OFFLINE_TEST)
  target_compile_definitions(wbc_pico_teleop_cpp PRIVATE WBC_OFFLINE_TEST)
endif()

target_link_libraries(wbc_pico_teleop_cpp PRIVATE
  wbc_common
  wbc_vr
  wbc_retarget
  wbc_hand
  wbc_robot
  wbc_eef
  wbc_record
  wbc_api
  wbc_manip
  wbc_mobile
  wbc_video)

set_target_properties(wbc_pico_teleop_cpp PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
