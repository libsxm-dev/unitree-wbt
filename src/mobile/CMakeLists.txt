# mobile 模块：G1D / H2D 的底盘、升降立柱与腰部俯仰控制。
add_library(wbc_mobile STATIC
  mobile_controller.cpp
  stick_mapper.cpp)
target_link_libraries(wbc_mobile PUBLIC wbc_options wbc_thirdparty wbc_common wbc_robot)
