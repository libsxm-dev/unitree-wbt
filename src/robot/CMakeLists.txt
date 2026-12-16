# robot 模块：Unitree SDK2 接口（状态订阅、遥操作指令发布、运控、TTS）。
add_library(wbc_robot STATIC
  dds.cpp
  robot_state.cpp
  teleop_publisher.cpp
  loco_command.cpp
  tts_worker.cpp)
target_link_libraries(wbc_robot PUBLIC wbc_options wbc_thirdparty wbc_common)
