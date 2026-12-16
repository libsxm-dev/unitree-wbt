# VR 模块：XRoboToolkit PC 端服务（TCP 接收头显数据 + UDP 广播通告本机 IP）。
add_library(wbc_vr STATIC
  xr_server.cpp)
target_link_libraries(wbc_vr PUBLIC wbc_options wbc_thirdparty)
