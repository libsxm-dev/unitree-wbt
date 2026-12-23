cmake_minimum_required(VERSION 3.10)
project(nx_image_server LANGUAGES CXX)

# Build:
#   cmake -S . -B build-x86_64
#   cmake --build build-x86_64 --parallel
# Targets: image_server (streamer), image_client (test receiver), get_realsense (serial probe).
#
# Uses bundled third-party libraries from libs/<arch>/:
#   libjpeg-turbo (libturbojpeg.so.0)
#   librealsense2 (librealsense2.so.2.58; optional, system libudev/libusb-1.0 still required).
# Use a fresh build directory per machine/architecture.

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Select bundled library directory for target architecture.
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" NXIS_PROCESSOR)
if(NXIS_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(NXIS_ARCH "x86_64")
elseif(NXIS_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(NXIS_ARCH "aarch64")
else()
  message(FATAL_ERROR "Unsupported processor '${CMAKE_SYSTEM_PROCESSOR}': only x86_64 and aarch64 are supported")
endif()

set(NXIS_LIB_DIR "${WBC_LIBS_DIR}/realsense2/lib/${NXIS_ARCH}")
set(NXIS_TURBOJPEG_LIB "${WBC_LIBS_DIR}/turbojpeg/lib/${NXIS_ARCH}/libturbojpeg.so.0")
if(NOT EXISTS "${NXIS_TURBOJPEG_LIB}")
  message(FATAL_ERROR "Bundled library not found: ${NXIS_TURBOJPEG_LIB}")
endif()
if(NOT EXISTS "${WBC_LIBS_DIR}/turbojpeg/include/turbojpeg.h")
  message(FATAL_ERROR "Bundled header not found: ${CMAKE_SOURCE_DIR}/include/turbojpeg.h")
endif()
message(STATUS "nx_image_server: target ${NXIS_ARCH}, build type ${CMAKE_BUILD_TYPE}, using ${NXIS_TURBOJPEG_LIB}")

add_library(nxis_turbojpeg SHARED IMPORTED)
set_target_properties(nxis_turbojpeg PROPERTIES
  IMPORTED_LOCATION "${NXIS_TURBOJPEG_LIB}"
  IMPORTED_SONAME "libturbojpeg.so.0"
)

# RealSense: enable if bundled librealsense2 is present; otherwise build without it.
set(NXIS_REALSENSE_LIB "")
file(GLOB NXIS_REALSENSE_CANDIDATES "${NXIS_LIB_DIR}/librealsense2.so*")
foreach(candidate IN LISTS NXIS_REALSENSE_CANDIDATES)
  # Pick shared library only (skip debug/static artifacts).
  if(NOT NXIS_REALSENSE_LIB AND NOT candidate MATCHES "\\.(debug|a)$")
    set(NXIS_REALSENSE_LIB "${candidate}")
  endif()
endforeach()
set(NXIS_HAVE_REALSENSE FALSE)
if(NXIS_REALSENSE_LIB AND EXISTS "${WBC_LIBS_DIR}/realsense2/include/librealsense2/rs.hpp")
  set(NXIS_HAVE_REALSENSE TRUE)
  add_library(nxis_realsense SHARED IMPORTED)
  # Omit IMPORTED_SONAME so the linker records the library's own SONAME.
  set_target_properties(nxis_realsense PROPERTIES IMPORTED_LOCATION "${NXIS_REALSENSE_LIB}")
  message(STATUS "nx_image_server: RealSense support enabled, using ${NXIS_REALSENSE_LIB}")
else()
  message(STATUS "nx_image_server: RealSense support disabled (no ${NXIS_LIB_DIR}/librealsense2.so* or include/librealsense2/rs.hpp)")
endif()

set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)
find_path(ZSTD_INCLUDE_DIR NAMES zstd.h)
find_library(ZSTD_LIBRARY NAMES zstd)
if(NOT ZSTD_INCLUDE_DIR OR NOT ZSTD_LIBRARY)
  message(FATAL_ERROR "Zstandard development files are required (install libzstd-dev)")
endif()

# Install RPATH ($ORIGIN-relative) is configured in the root CMakeLists.txt.
set(NXIS_WARNINGS -Wall -Wextra)

# Streaming server.
add_library(nxis_video STATIC
  src/yuv_frame.cpp
  src/mjpeg_codec.cpp
)
target_include_directories(nxis_video PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${WBC_LIBS_DIR}/turbojpeg/include"
)
target_link_libraries(nxis_video PUBLIC nxis_turbojpeg Threads::Threads)
target_compile_options(nxis_video PRIVATE -w)

add_executable(image_server
  src/main.cpp
  src/common.cpp
  src/config.cpp
  src/v4l2_capture.cpp
  src/camera_pipeline.cpp
  src/realsense_pipeline.cpp
  src/udp_sender.cpp
  src/stream_server.cpp
  src/pico_server.cpp
  src/preview_publisher.cpp
  src/camera_state.cpp
  src/camera_control.cpp
  src/camera_api.cpp
  src/udev_rules.cpp
  src/video_hub_control.cpp
  src/frame_health.cpp
)
target_include_directories(image_server PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${WBC_LIBS_DIR}/turbojpeg/include"
  "${WBC_LIBS_DIR}/realsense2/include"
  "${WBC_LIBS_DIR}/nlohmann/include"
  "${WBC_LIBS_DIR}/httplib/include"
)
target_compile_options(image_server PRIVATE ${NXIS_WARNINGS})
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)
pkg_check_modules(FFMPEG REQUIRED libavcodec libavutil libswscale)
target_include_directories(image_server PRIVATE ${ZMQ_INCLUDE_DIRS} ${FFMPEG_INCLUDE_DIRS})
target_link_directories(image_server PRIVATE ${ZMQ_LIBRARY_DIRS} ${FFMPEG_LIBRARY_DIRS})
target_link_libraries(image_server PRIVATE nxis_video nxis_turbojpeg wbc_unitree_sdk2 Threads::Threads ${ZMQ_LIBRARIES} ${FFMPEG_LIBRARIES})
if(NXIS_HAVE_REALSENSE)
  target_compile_definitions(image_server PRIVATE NXIS_HAVE_REALSENSE=1)
  target_link_libraries(image_server PRIVATE nxis_realsense)
endif()

# Test receiver.
add_executable(image_client
  src/image_client.cpp
  src/common.cpp
  src/config.cpp
)
target_include_directories(image_client PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include" "${WBC_LIBS_DIR}/turbojpeg/include")
target_compile_options(image_client PRIVATE ${NXIS_WARNINGS})
target_link_libraries(image_client PRIVATE nxis_video nxis_turbojpeg Threads::Threads)

foreach(target IN ITEMS image_server image_client)
  target_include_directories(${target} SYSTEM PRIVATE "${ZSTD_INCLUDE_DIR}")
  target_link_libraries(${target} PRIVATE "${ZSTD_LIBRARY}")
endforeach()

# Helper invoked by WBC-Toolbox to read D405 serial numbers.
add_executable(get_realsense src/get_realsense.cpp)
target_include_directories(get_realsense PRIVATE "${WBC_LIBS_DIR}/realsense2/include")
if(NXIS_HAVE_REALSENSE)
  target_compile_definitions(get_realsense PRIVATE NXIS_HAVE_REALSENSE=1)
  target_link_libraries(get_realsense PRIVATE nxis_realsense)
endif()

# Stage bundled runtime libraries next to each target for build-tree and packaged execution.
foreach(target IN ITEMS image_server image_client get_realsense)
  add_custom_command(TARGET ${target} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:${target}>/libs"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${NXIS_TURBOJPEG_LIB}"
            "$<TARGET_FILE_DIR:${target}>/libs/libturbojpeg.so.0"
    COMMENT "Copy bundled runtime libraries next to ${target}")
  if(NXIS_HAVE_REALSENSE)
    add_custom_command(TARGET ${target} POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different "${NXIS_REALSENSE_LIB}"
              "$<TARGET_FILE_DIR:${target}>/libs/librealsense2.so.2.58"
      COMMENT "Copy bundled librealsense2 next to ${target}")
  endif()
endforeach()
