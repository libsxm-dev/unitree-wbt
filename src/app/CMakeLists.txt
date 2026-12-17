# 主程序：wbc_pico_teleop_cpp（VR 输入 → 重定向 → 505 运控指令 → 末端 → 数据采集）。
add_executable(wbc_pico_teleop_cpp
  teleop_app.cpp
  main.cpp)
target_link_libraries(wbc_pico_teleop_cpp PRIVATE
  wbc_common
  wbc_vr
  wbc_retarget
  wbc_hand
  wbc_robot
  wbc_eef
  wbc_record
  wbc_api)

set_target_properties(wbc_pico_teleop_cpp PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
