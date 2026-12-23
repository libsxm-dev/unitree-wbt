# brainco_hand: BrainCo Revo2 serial-to-DDS bridge (with CH343 support).
# Prebuilt libbc_stark_sdk.so is bundled per architecture and loaded via RPATH or env.sh.
cmake_minimum_required(VERSION 3.16)
project(wbc_brainco_hand)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (NOT CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|aarch64|AMD64|arm64")
  message(FATAL_ERROR "brainco_hand: unsupported architecture ${CMAKE_SYSTEM_PROCESSOR}")
endif()

if (CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(WBC_BRAINCO_ARCH aarch64)
else()
  set(WBC_BRAINCO_ARCH x86_64)
endif()

find_package(Threads REQUIRED)

add_executable(brainco_hand_server src/main.cpp)
target_include_directories(brainco_hand_server PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${WBC_LIBS_DIR}/spdlog/include)
target_link_libraries(brainco_hand_server PRIVATE
  wbc_unitree_sdk2
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/${WBC_BRAINCO_ARCH}/libbc_stark_sdk.so
  Threads::Threads)
if(CMAKE_BUILD_WITH_INSTALL_RPATH)
  set(_brainco_build_rpath "$ORIGIN/libs;$ORIGIN/lib;$ORIGIN/lib/${WBC_BRAINCO_ARCH};$ORIGIN/../libs;$ORIGIN/../lib")
else()
  set(_brainco_build_rpath "$ORIGIN/libs;$ORIGIN/lib;${WBC_DDS_LIB_DIR};${CMAKE_CURRENT_SOURCE_DIR}/lib/${WBC_BRAINCO_ARCH}")
endif()
set_target_properties(brainco_hand_server PROPERTIES
  BUILD_RPATH "${_brainco_build_rpath}"
  INSTALL_RPATH "$ORIGIN/libs;$ORIGIN/lib;$ORIGIN/lib/${WBC_BRAINCO_ARCH};$ORIGIN/../libs;$ORIGIN/../lib")
add_custom_command(TARGET brainco_hand_server POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:brainco_hand_server>/libs"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${CMAKE_CURRENT_SOURCE_DIR}/lib/${WBC_BRAINCO_ARCH}/libbc_stark_sdk.so"
          "$<TARGET_FILE_DIR:brainco_hand_server>/libs/libbc_stark_sdk.so"
  COMMENT "Copy bundled libbc_stark_sdk.so next to brainco_hand_server")
