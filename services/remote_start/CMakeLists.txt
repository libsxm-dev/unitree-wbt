# remote_start：无线手柄/遥操与回放启动器。
add_executable(remote src/remote.cpp)
target_include_directories(remote PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(remote PRIVATE
  wbc_unitree_sdk2 Threads::Threads)
