# 公共模块：数学库、日志、配置。
add_library(wbc_common STATIC
  logging.cpp
  config.cpp
  robot_config.cpp)
target_link_libraries(wbc_common PUBLIC wbc_options wbc_thirdparty)
