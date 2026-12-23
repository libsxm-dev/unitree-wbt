# inspire_driver: Inspire E2 dexterous hand serial-to-DDS bridge.
add_executable(headless_driver_double_cpp
  src/headless_driver_double.cpp
  include/inspire_hand_ctrl.cpp
  include/inspire_hand_state.cpp
  include/inspire_hand_touch.cpp)
target_include_directories(headless_driver_double_cpp PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(headless_driver_double_cpp PRIVATE
  wbc_unitree_sdk2 Threads::Threads)
