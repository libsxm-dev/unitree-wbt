// List connected RealSense devices as "<serial>\t<model>" per line, e.g.:
//   <serial> Intel RealSense D405
//   <serial> Intel RealSense D435i
// Parsed by image_server (camera_control.cpp) and useful for manual inspection.
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#ifdef NXIS_HAVE_REALSENSE
#include <librealsense2/rs.hpp>
#endif

int main() {
#ifdef NXIS_HAVE_REALSENSE
  try {
    rs2::context context;
    const rs2::device_list devices = context.query_devices();
    if (devices.size() == 0) {
      std::cout << "No RealSense cameras found." << std::endl;
      return 0;
    }
    std::cout << "Found " << devices.size() << " RealSense camera" << (devices.size() == 1 ? "" : "s")
              << ":" << std::endl;
    for (const auto& device : devices) {
      // One device per line: tab-separated serial and model name (falls back to "unknown").
      std::string serial = "unknown";
      std::string model = "unknown";
      try {
        if (device.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)) serial = device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        if (device.supports(RS2_CAMERA_INFO_NAME)) model = device.get_info(RS2_CAMERA_INFO_NAME);
      } catch (const std::exception&) {
      }
      std::cout << serial << "\t" << model << std::endl;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "RealSense error: " << e.what() << std::endl;
    return 1;
  }
#else
  std::cout << "No RealSense support in this build." << std::endl;
  return 0;
#endif
}
