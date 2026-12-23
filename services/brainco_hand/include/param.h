#pragma once
// Minimal CLI parser replacing Boost.ProgramOptions and yaml-cpp,
// keeping the original -h/-v/-n/--network_interface flags and defaults.
#include <cstdlib>
#include <iostream>
#include <string>

namespace param {

struct Options {
  bool help = false;
  bool version = false;
  std::string network_interface;

  // Compatibility shim for vm["network_interface"].as<std::string>().
  struct Value {
    std::string value;
    const std::string& as() const { return value; }
  };
  Value operator[](const std::string& key) const {
    return {key == "network_interface" ? network_interface : std::string()};
  }
};

inline Options helper(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") options.help = true;
    else if (arg == "-v" || arg == "--version") options.version = true;
    else if ((arg == "-n" || arg == "--network_interface" || arg == "--network") && i + 1 < argc)
      options.network_interface = argv[++i];
    else {
      std::cerr << "brainco_hand_server: unknown argument: " << arg << std::endl;
      std::exit(2);
    }
  }
  if (options.help) {
    std::cout << "Unitree Brainco Hand Service\n"
                 " -h [ --help ]                  produce help message\n"
                 " -v [ --version ]               show version\n"
                 " -n [ --network_interface ] arg  dds network interface\n";
    std::exit(0);
  }
  if (options.version) {
    std::cout << "Version: 1.1.0+ch343" << std::endl;
    std::exit(0);
  }
  if (options.network_interface.empty()) {
    if (const char* env = std::getenv("WBC_NETWORK_INTERFACE"); env != nullptr && env[0] != '\0') {
      options.network_interface = env;
    }
  }
  return options;
}

}  // namespace param
