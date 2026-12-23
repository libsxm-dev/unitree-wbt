# record 模块：图像拉流、编解码、MCAP 写入与数据采集。
#
# mcap_impl.cpp 是全工程唯一的 MCAP_IMPLEMENTATION 单元。
add_library(wbc_record STATIC
  image_stream.cpp
  camera_info.cpp
  image_codec.cpp
  mcap_writer.cpp
  mcap_impl.cpp
  recorder.cpp
  unitree_recorder.cpp)
# 末端状态订阅（HandStateMonitor）由 eef 模块提供。
target_link_libraries(wbc_record PUBLIC wbc_options wbc_thirdparty wbc_common wbc_robot wbc_eef)
