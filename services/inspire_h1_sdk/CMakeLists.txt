# inspire_h1_sdk: optional Inspire H1 serial driver (disabled by default).
find_package(Boost COMPONENTS program_options)
find_package(yaml-cpp)
if(Boost_FOUND AND yaml-cpp_FOUND)
  add_executable(inspire_h1_hand_server src/main.cpp)
  target_include_directories(inspire_h1_hand_server PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${WBC_LIBS_DIR}/spdlog/include)
  target_link_libraries(inspire_h1_hand_server PRIVATE
    wbc_unitree_sdk2 Boost::program_options yaml-cpp pthread)
else()
  message(STATUS "inspire_h1_sdk: Boost.ProgramOptions/yaml-cpp not found; optional H1 driver skipped")
endif()
