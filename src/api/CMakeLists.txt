# api 模块：HTTP 接口服务（独立监听线程 + 请求线程池，不占用 50 Hz 主循环）。
add_library(wbc_api STATIC
  api_server.cpp)
target_link_libraries(wbc_api PUBLIC wbc_options wbc_thirdparty wbc_common)
