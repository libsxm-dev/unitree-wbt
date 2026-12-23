cmake_minimum_required(VERSION 3.16)
project(wbc_pico_teleop_cpp VERSION 2.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(WBC_ARCH aarch64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  set(WBC_ARCH x86_64)
else()
  message(FATAL_ERROR "Only support x86_64 and aarch64 platform!")
endif()
message(STATUS "target platform: ${WBC_ARCH}")

set(WBC_LIBS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs)
set(WBC_SDK_DIR ${WBC_LIBS_DIR}/unitree_sdk2)
set(WBC_SDK_LIB_DIR ${WBC_SDK_DIR}/lib/${WBC_ARCH})
set(WBC_DDS_LIB_DIR ${WBC_SDK_DIR}/thirdparty/lib/${WBC_ARCH})
set(WBC_JPEG_LIB_DIR ${WBC_LIBS_DIR}/turbojpeg/lib/${WBC_ARCH})

find_package(Threads REQUIRED)

set(WBC_ZLIB_DIR ${WBC_LIBS_DIR}/zlib)
add_library(wbc_zlib STATIC
  ${WBC_ZLIB_DIR}/adler32.c
  ${WBC_ZLIB_DIR}/compress.c
  ${WBC_ZLIB_DIR}/crc32.c
  ${WBC_ZLIB_DIR}/deflate.c
  ${WBC_ZLIB_DIR}/infback.c
  ${WBC_ZLIB_DIR}/inffast.c
  ${WBC_ZLIB_DIR}/inflate.c
  ${WBC_ZLIB_DIR}/inftrees.c
  ${WBC_ZLIB_DIR}/trees.c
  ${WBC_ZLIB_DIR}/uncompr.c
  ${WBC_ZLIB_DIR}/zutil.c)
target_include_directories(wbc_zlib PUBLIC ${WBC_ZLIB_DIR})
target_compile_options(wbc_zlib PRIVATE -w)
set_target_properties(wbc_zlib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# CycloneDDS（C API）
add_library(wbc_ddsc SHARED IMPORTED GLOBAL)
set_target_properties(wbc_ddsc PROPERTIES IMPORTED_LOCATION ${WBC_DDS_LIB_DIR}/libddsc.so)
target_include_directories(wbc_ddsc INTERFACE ${WBC_SDK_DIR}/thirdparty/include)
target_link_libraries(wbc_ddsc INTERFACE Threads::Threads)

# CycloneDDS（C++ API）
add_library(wbc_ddscxx SHARED IMPORTED GLOBAL)
set_target_properties(wbc_ddscxx PROPERTIES IMPORTED_LOCATION ${WBC_DDS_LIB_DIR}/libddscxx.so)
target_include_directories(wbc_ddscxx INTERFACE
  ${WBC_SDK_DIR}/thirdparty/include
  ${WBC_SDK_DIR}/thirdparty/include/ddscxx)
target_link_libraries(wbc_ddscxx INTERFACE wbc_ddsc Threads::Threads)

# Unitree SDK2
add_library(wbc_unitree_sdk2 STATIC IMPORTED GLOBAL)
set_target_properties(wbc_unitree_sdk2 PROPERTIES IMPORTED_LOCATION ${WBC_SDK_LIB_DIR}/libunitree_sdk2.a)
target_include_directories(wbc_unitree_sdk2 INTERFACE ${WBC_SDK_DIR}/include)
target_link_libraries(wbc_unitree_sdk2 INTERFACE wbc_ddscxx wbc_ddsc Threads::Threads)

# TurboJPEG
add_library(wbc_turbojpeg SHARED IMPORTED GLOBAL)
set_target_properties(wbc_turbojpeg PROPERTIES IMPORTED_LOCATION ${WBC_JPEG_LIB_DIR}/libturbojpeg.so.0)
target_include_directories(wbc_turbojpeg INTERFACE ${WBC_LIBS_DIR}/turbojpeg/include)

add_library(wbc_thirdparty INTERFACE)
target_include_directories(wbc_thirdparty INTERFACE
  ${WBC_LIBS_DIR}/spdlog/include
  ${WBC_LIBS_DIR}/nlohmann/include
  ${WBC_LIBS_DIR}/httplib/include
  ${WBC_LIBS_DIR}/mcap
  ${WBC_LIBS_DIR}/inspire_idl)

target_compile_definitions(wbc_thirdparty INTERFACE
  MCAP_COMPRESSION_NO_LZ4
  MCAP_COMPRESSION_NO_ZSTD)
target_link_libraries(wbc_thirdparty INTERFACE
  wbc_unitree_sdk2 wbc_turbojpeg wbc_zlib Threads::Threads)

add_library(wbc_options INTERFACE)
target_include_directories(wbc_options INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(wbc_options INTERFACE -Wall -Wextra -Wpedantic)

target_compile_definitions(wbc_options INTERFACE WBC_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")

# Separate build-tree and install-tree RPATHs:
# - Default developer builds run directly from the build directory without LD_LIBRARY_PATH.
# - Install trees and build.sh (which sets -DCMAKE_BUILD_WITH_INSTALL_RPATH=TRUE) use $ORIGIN.
if(NOT DEFINED CMAKE_BUILD_WITH_INSTALL_RPATH)
  set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
endif()
if(NOT DEFINED CMAKE_BUILD_RPATH)
  set(CMAKE_BUILD_RPATH "${WBC_DDS_LIB_DIR};${WBC_JPEG_LIB_DIR};${WBC_LIBS_DIR}/realsense2/lib/${WBC_ARCH}")
endif()
if(NOT DEFINED CMAKE_INSTALL_RPATH)
  set(CMAKE_INSTALL_RPATH "$ORIGIN/libs;$ORIGIN/lib;$ORIGIN/../libs;$ORIGIN/../lib")
endif()
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")

# 构建的模块清单。单独验证某个模块时可以覆盖，例如 -DWBC_MODULES="common;robot"。
set(WBC_MODULES common vr retarget hand robot eef record api manip mobile video app
    CACHE STRING "构建的模块（分号分隔）")
foreach(module ${WBC_MODULES})
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/${module}/CMakeLists.txt)
    add_subdirectory(src/${module})
  endif()
endforeach()

# Integrated service executables (wbc_web, image_server, hand drivers, gamepad launcher).
option(WBC_BUILD_SERVICES "Build service executables" ON)
if(WBC_BUILD_SERVICES)
  add_subdirectory(services/image_server)
  add_subdirectory(services/wbc_web)
  add_subdirectory(services/inspire_driver)
  add_subdirectory(services/remote_start)
  add_subdirectory(services/brainco_hand)
  option(WBC_BUILD_INSPIRE_H1 "Build the optional Inspire H1 serial driver" OFF)
  if(WBC_BUILD_INSPIRE_H1)
    add_subdirectory(services/inspire_h1_sdk)
  endif()
endif()
