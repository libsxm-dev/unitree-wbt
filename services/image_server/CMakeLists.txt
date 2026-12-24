cmake_minimum_required(VERSION 3.16)
project(nx_image_server LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" NXIS_PROCESSOR)
if(NXIS_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(NXIS_ARCH "x86_64")
elseif(NXIS_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(NXIS_ARCH "aarch64")
else()
  message(FATAL_ERROR "Unsupported processor '${CMAKE_SYSTEM_PROCESSOR}': only x86_64 and aarch64 are supported")
endif()

if(NOT DEFINED WBC_LIBS_DIR)
  set(WBC_LIBS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs")
endif()

set(NXIS_LIB_DIR "${WBC_LIBS_DIR}/realsense2/lib/${NXIS_ARCH}")
set(NXIS_TURBOJPEG_LIB "${WBC_LIBS_DIR}/turbojpeg/lib/${NXIS_ARCH}/libturbojpeg.so.0")
if(NOT EXISTS "${NXIS_TURBOJPEG_LIB}")
  message(FATAL_ERROR "Bundled library not found: ${NXIS_TURBOJPEG_LIB}")
endif()
if(NOT EXISTS "${WBC_LIBS_DIR}/turbojpeg/include/turbojpeg.h")
  message(FATAL_ERROR "Bundled header not found: ${WBC_LIBS_DIR}/turbojpeg/include/turbojpeg.h")
endif()

add_library(nxis_turbojpeg SHARED IMPORTED)
set_target_properties(nxis_turbojpeg PROPERTIES
  IMPORTED_LOCATION "${NXIS_TURBOJPEG_LIB}"
  IMPORTED_SONAME "libturbojpeg.so.0"
)

# RealSense: enable if bundled librealsense2 is present; otherwise build without it.
set(NXIS_REALSENSE_LIB "")
file(GLOB NXIS_REALSENSE_CANDIDATES "${NXIS_LIB_DIR}/librealsense2.so*")
foreach(candidate IN LISTS NXIS_REALSENSE_CANDIDATES)
  if(NOT NXIS_REALSENSE_LIB AND NOT candidate MATCHES "\\.(debug|a)$")
    set(NXIS_REALSENSE_LIB "${candidate}")
  endif()
endforeach()
set(NXIS_HAVE_REALSENSE FALSE)
if(NXIS_REALSENSE_LIB AND EXISTS "${WBC_LIBS_DIR}/realsense2/include/librealsense2/rs.hpp")
  set(NXIS_HAVE_REALSENSE TRUE)
  add_library(nxis_realsense SHARED IMPORTED)
  set_target_properties(nxis_realsense PROPERTIES IMPORTED_LOCATION "${NXIS_REALSENSE_LIB}")
  message(STATUS "image_server: RealSense support enabled (${NXIS_REALSENSE_LIB})")
else()
  message(STATUS "image_server: RealSense support disabled")
endif()

set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

# Optional Zstd depth compression.
option(NXIS_ENABLE_ZSTD "Enable optional Zstd depth compression in image_server" ON)
set(NXIS_HAVE_ZSTD FALSE)
if(NXIS_ENABLE_ZSTD)
  find_path(ZSTD_INCLUDE_DIR NAMES zstd.h)
  find_library(ZSTD_LIBRARY NAMES zstd)
  if(ZSTD_INCLUDE_DIR AND ZSTD_LIBRARY)
    set(NXIS_HAVE_ZSTD TRUE)
    message(STATUS "image_server: Zstd compression enabled (${ZSTD_LIBRARY})")
  else()
    message(STATUS "image_server: Zstd not found; depth streams will use raw Z16")
  endif()
else()
  message(STATUS "image_server: Zstd disabled via NXIS_ENABLE_ZSTD=OFF; depth streams will use raw Z16")
endif()

# Optional FFmpeg H.264 encoder for PICO streaming.
option(NXIS_ENABLE_FFMPEG "Enable optional FFmpeg H.264 PICO streaming in image_server" ON)
set(NXIS_HAVE_FFMPEG FALSE)
if(NXIS_ENABLE_FFMPEG)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(FFMPEG QUIET libavcodec libavutil libswscale)
  endif()
  if(FFMPEG_FOUND)
    set(NXIS_HAVE_FFMPEG TRUE)
    message(STATUS "image_server: FFmpeg found; PICO H.264 streaming enabled")
  else()
    message(STATUS "image_server: FFmpeg not found; PICO H.264 streaming disabled")
  endif()
else()
  message(STATUS "image_server: FFmpeg disabled via NXIS_ENABLE_FFMPEG=OFF; PICO H.264 streaming disabled")
endif()

set(NXIS_WARNINGS -Wall -Wextra)

add_library(nxis_video STATIC
  src/yuv_frame.cpp
  src/mjpeg_codec.cpp
)
target_include_directories(nxis_video PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${WBC_LIBS_DIR}/turbojpeg/include"
)
target_link_libraries(nxis_video PUBLIC nxis_turbojpeg Threads::Threads)
target_compile_options(nxis_video PRIVATE ${NXIS_WARNINGS})

add_executable(image_server
  src/main.cpp
  src/common.cpp
  src/config.cpp
  src/camera_slots.cpp
  src/device_identity.cpp
  src/v4l2_capture.cpp
  src/camera_pipeline.cpp
  src/realsense_pipeline.cpp
  src/udp_sender.cpp
  src/stream_server.cpp
  src/pico_server.cpp
  src/video_hub_control.cpp
)
target_include_directories(image_server PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${WBC_LIBS_DIR}/turbojpeg/include"
)
target_include_directories(image_server SYSTEM PRIVATE
  "${WBC_LIBS_DIR}/realsense2/include"
)
target_compile_options(image_server PRIVATE ${NXIS_WARNINGS})
target_compile_definitions(image_server PRIVATE
  NXIS_DEFAULT_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/camera.config"
)
target_link_libraries(image_server PRIVATE nxis_video nxis_turbojpeg wbc_unitree_sdk2 Threads::Threads)

set(NXIS_RPATH
  "${WBC_LIBS_DIR}/unitree_sdk2/thirdparty/lib/${NXIS_ARCH}"
  "${WBC_LIBS_DIR}/turbojpeg/lib/${NXIS_ARCH}"
)
if(NXIS_HAVE_REALSENSE)
  list(APPEND NXIS_RPATH "${NXIS_LIB_DIR}")
  target_compile_definitions(image_server PRIVATE NXIS_HAVE_REALSENSE=1)
  target_link_libraries(image_server PRIVATE nxis_realsense)
endif()
set_target_properties(image_server PROPERTIES
  BUILD_RPATH "${NXIS_RPATH}"
  INSTALL_RPATH "${NXIS_RPATH}"
)

if(NXIS_HAVE_ZSTD)
  target_compile_definitions(image_server PRIVATE NXIS_HAVE_ZSTD=1)
  target_include_directories(image_server SYSTEM PRIVATE "${ZSTD_INCLUDE_DIR}")
  target_link_libraries(image_server PRIVATE "${ZSTD_LIBRARY}")
endif()

if(NXIS_HAVE_FFMPEG)
  target_compile_definitions(image_server PRIVATE NXIS_HAVE_FFMPEG=1)
  target_include_directories(image_server PRIVATE ${FFMPEG_INCLUDE_DIRS})
  target_link_directories(image_server PRIVATE ${FFMPEG_LIBRARY_DIRS})
  target_link_libraries(image_server PRIVATE ${FFMPEG_LIBRARIES})
endif()

# Offline regression test for the camera slot verification: fake sysfs/dev tree, no camera and
# no root needed. Built only in the build tree; build.sh packages image_server/image_client/
# get_realsense only.
option(NXIS_BUILD_TESTS "Build the offline camera slot regression test" ON)
if(NXIS_BUILD_TESTS)
  enable_testing()
  add_executable(image_server_slots_test
    tests/offline_camera_slots_test.cpp
    src/camera_slots.cpp
    src/device_identity.cpp
  )
  target_include_directories(image_server_slots_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  target_compile_options(image_server_slots_test PRIVATE ${NXIS_WARNINGS})
  target_link_libraries(image_server_slots_test PRIVATE Threads::Threads)
  add_test(NAME camera_slots COMMAND image_server_slots_test)
endif()
