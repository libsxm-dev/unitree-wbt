# wbc_web: Web console, camera preview relay, and image_server management proxy.
#
# Dependencies: OpenCV (preview transcoding/placeholders), OpenSSL (HTTPS and
# self-signed certificates), libzmq (ZMQ preview subscription), and bundled
# header-only httplib / nlohmann-json from libs/.
# CPPHTTPLIB_OPENSSL_SUPPORT is scoped to this target only.
find_package(OpenCV REQUIRED)
find_package(OpenSSL 1.1.1 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

set(WBC_WEB_HTTPLIB_INCLUDE_DIR "${WBC_LIBS_DIR}/httplib/include")
if(OPENSSL_VERSION VERSION_LESS "3.0.0")
  # Build-time compatibility patch for OpenSSL 1.1.1 (e.g. Ubuntu 20.04 / Jetson NX):
  # map OpenSSL 3.0's SSL_get1_peer_certificate to OpenSSL 1.1.1's SSL_get_peer_certificate
  # (both return a ref-counted X509*) while keeping the bundled httplib.h untouched.
  set(WBC_WEB_COMPAT_DIR "${CMAKE_CURRENT_BINARY_DIR}/compat_include")
  file(MAKE_DIRECTORY "${WBC_WEB_COMPAT_DIR}")
  file(READ "${WBC_LIBS_DIR}/httplib/include/httplib.h" _httplib_content)
  set(_httplib_old "#elif OPENSSL_VERSION_NUMBER < 0x30000000L\n#error Sorry, OpenSSL versions prior to 3.0.0 are not supported")
  set(_httplib_new "#elif OPENSSL_VERSION_NUMBER < 0x1010100fL\n#error Sorry, OpenSSL versions prior to 1.1.1 are not supported\n#elif OPENSSL_VERSION_NUMBER < 0x30000000L\n#define SSL_get1_peer_certificate SSL_get_peer_certificate")
  string(REPLACE "${_httplib_old}" "${_httplib_new}" _httplib_patched "${_httplib_content}")
  if(_httplib_patched STREQUAL _httplib_content)
    message(FATAL_ERROR "wbc_web: failed to apply OpenSSL 1.1.1 compatibility patch to httplib.h")
  endif()
  file(WRITE "${WBC_WEB_COMPAT_DIR}/httplib.h" "${_httplib_patched}")
  set(WBC_WEB_HTTPLIB_INCLUDE_DIR "${WBC_WEB_COMPAT_DIR}")
  message(STATUS "wbc_web: generated OpenSSL ${OPENSSL_VERSION} compat httplib.h in ${WBC_WEB_COMPAT_DIR}")
endif()

add_executable(wbc_web src/main.cpp)
target_compile_definitions(wbc_web PRIVATE CPPHTTPLIB_OPENSSL_SUPPORT)
target_include_directories(wbc_web PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${WBC_WEB_HTTPLIB_INCLUDE_DIR}
  ${WBC_LIBS_DIR}/nlohmann/include
  ${OpenCV_INCLUDE_DIRS}
  ${ZMQ_INCLUDE_DIRS})
target_compile_options(wbc_web PRIVATE ${ZMQ_CFLAGS_OTHER})
target_link_directories(wbc_web PRIVATE ${ZMQ_LIBRARY_DIRS})
target_link_options(wbc_web PRIVATE ${ZMQ_LDFLAGS_OTHER})
target_link_libraries(wbc_web PRIVATE
  ${OpenCV_LIBS} ${ZMQ_LIBRARIES} OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
