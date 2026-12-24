# video 模块：H2D 头部双目 RTP/H264 视频流接收与视频服务开关。
add_library(wbc_video STATIC
  h2d_stereo_receiver.cpp
  h2d_stereo_source.cpp
  video_service_switcher.cpp
  vr_stream.cpp)
target_link_libraries(wbc_video PUBLIC wbc_options wbc_thirdparty wbc_common wbc_robot)

# FFmpeg（libavcodec / libavutil / libswscale）：解码 H.264 并转成 RGB。
# 机器上没有 FFmpeg 开发包（或没有 pkg-config）时仍然要能编译：此时用
# -DWBC_VIDEO_NO_FFMPEG 编译，H2dStereoReceiver::start() 会直接返回 false 并记日志。
# 可以用 -DWBC_VIDEO_ENABLE_FFMPEG=OFF 显式关闭。
option(WBC_VIDEO_ENABLE_FFMPEG "用 FFmpeg 解码 H2D 双目视频" ON)
set(WBC_VIDEO_HAVE_FFMPEG FALSE)
if(WBC_VIDEO_ENABLE_FFMPEG AND NOT CMAKE_DISABLE_FIND_PACKAGE_PkgConfig)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(FFMPEG IMPORTED_TARGET libavcodec libavutil libswscale)
    if(TARGET PkgConfig::FFMPEG)
      set(WBC_VIDEO_HAVE_FFMPEG TRUE)
    endif()
  endif()
endif()
if(WBC_VIDEO_HAVE_FFMPEG)
  # 头文件不暴露 FFmpeg 类型，因此按 PRIVATE 链接（静态库会把它传给最终的可执行文件）。
  target_link_libraries(wbc_video PRIVATE PkgConfig::FFMPEG)
  message(STATUS "video: 使用 FFmpeg ${FFMPEG_libavcodec_VERSION}（libavcodec/libavutil/libswscale）")
else()
  target_compile_definitions(wbc_video PRIVATE WBC_VIDEO_NO_FFMPEG)
  message(STATUS "video: 未找到 FFmpeg 开发包，H2D 双目接收不可用（WBC_VIDEO_NO_FFMPEG）")
endif()
