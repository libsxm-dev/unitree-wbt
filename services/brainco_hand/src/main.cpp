#include "stark-sdk.h"
#include "param.h"

#include "dds/Publisher.h"
#include "dds/Subscription.h"
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/common/thread/recurrent_thread.hpp>

#include <iostream>
#include <csignal>
#include <chrono>
#include <thread>
#include <algorithm>
#include <atomic>
#include <filesystem>
#include <set>
#include <algorithm>
#include <cstdlib>
#include <spdlog/fmt/ranges.h>

std::atomic<bool> running(true);
void signal_handler(int) { running = false; }

// Brainco Hand ID
constexpr uint8_t L_id = 0x7e;
constexpr uint8_t R_id = 0x7f;
constexpr uint32_t baudrate = 460800;

// ------------------ Utility ------------------
std::vector<std::string> getAvailableSerialPorts() {
    std::vector<std::string> ports;
    std::set<std::string> seenRealPaths;  // Deduplicate ttyHAND symlinks against their target nodes
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/dev", ec)) {
        std::string path = entry.path().string();

        // Include CH343 (enumerated as ttyCH343USB* on newer hardware) alongside legacy prefixes.
        if (path.rfind("/dev/ttyCH343USB", 0) != 0 && path.rfind("/dev/ttyUSB", 0) != 0 &&
            path.rfind("/dev/ttyHAND", 0) != 0 && path.rfind("/dev/ttyUN", 0) != 0) {
            continue;
        }
        std::error_code canonEc;
        const std::string real = std::filesystem::weakly_canonical(path, canonEc).string();
        const std::string key = canonEc ? path : real;
        if (!seenRealPaths.insert(key).second) {
            spdlog::debug("skip duplicate serial node {} -> {}", path, key);
            continue;
        }
        ports.push_back(path);
    }
    if (ec) spdlog::warn("cannot enumerate /dev: {}", ec.message());
    std::sort(ports.begin(), ports.end());
    spdlog::info("Available Serial Ports ({}): {}", ports.size(), fmt::join(ports, ", "));
    return ports;
}


// Hand connection struct
struct HandConnection {
    DeviceHandler* handle{nullptr};
    CDeviceInfo* info{nullptr};
    std::string port;
};

// Try connecting a hand on a given port
HandConnection try_connect_hand(const std::string& port, uint8_t slave_id) {
    HandConnection ret;
    ret.port = port;

    DeviceHandler* handle = modbus_open(port.c_str(), baudrate);
    if (!handle) {
        spdlog::warn("Failed to open {} at {} baud", port, baudrate);
        return ret;
    }

    CDeviceInfo* info = stark_get_device_info(handle, slave_id);
    if (!info) {
        spdlog::warn("Failed to get device info from {} port", port);
        modbus_close(handle);
        return ret;
    }

    spdlog::info("Hand hardware_type: {}", static_cast<int>(info->hardware_type));
    spdlog::info("Hand sku_type: {}", static_cast<int>(info->sku_type));
    spdlog::info("Hand firmware_version: {}", info->firmware_version);
    spdlog::info("Hand serial_number: {}", info->serial_number);

    stark_set_finger_unit_mode(handle, slave_id, FINGER_UNIT_MODE_NORMALIZED);

    ret.handle = handle;
    ret.info = info;
    return ret;
}

// Find a hand from available ports given allowed SKUs
HandConnection find_hand(std::vector<std::string>& ports, uint8_t slave_id, const std::vector<SkuType>& allowed_skus, const std::string& hand_name) {
    for (const auto& port : ports) {
        spdlog::info("Trying port for {} hand from {} port", hand_name, port);
        auto conn = try_connect_hand(port, slave_id);
        if (!conn.handle) continue;

        if (std::find(allowed_skus.begin(), allowed_skus.end(), conn.info->sku_type) != allowed_skus.end()) {
            spdlog::info("{} hand bound to {} port", hand_name, port);
            ports.erase(std::remove(ports.begin(), ports.end(), port), ports.end());
            return conn;
        } else {
            const int sku = static_cast<int>(conn.info->sku_type);
            modbus_close(conn.handle);
            free_device_info(conn.info);
            spdlog::warn("Port {} is not {} hand (sku {}). Closed.", port, hand_name, sku);
        }
    }
    return {};
}

// ------------------ Hand Update Loop ------------------
void update_finger(DeviceHandler* handle, uint8_t slave_id,
                   unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>* lowcmd,
                   unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* lowstate,
                   const std::string& ns) {
    uint16_t positions[6], speeds[6];

    for (int i = 0; i < 6; ++i) {
        positions[i] = static_cast<uint16_t>(std::clamp(lowcmd->msg_.cmds()[i].q(), 0.f, 1.f) * 1000.f);
        speeds[i]    = static_cast<uint16_t>(std::clamp(lowcmd->msg_.cmds()[i].dq(), 0.f, 1.f) * 1000.f);
    }

    // Write commands
    stark_set_finger_positions_and_speeds(handle, slave_id, positions, speeds, 6);

    // Read status
    auto status = stark_get_motor_status(handle, slave_id);
    if (!status) return;

    for (int i = 0; i < 6; ++i) {
        lowstate->msg_.states()[i].q()        = status->positions[i] / 1000.f;
        lowstate->msg_.states()[i].dq()       = status->speeds[i] / 1000.f;
        lowstate->msg_.states()[i].tau_est()  = status->currents[i] / 1000.f;

        // if (status->currents[i] > 800) {
        //     spdlog::warn("{} finger {} over current: {} mA", ns, i, status->currents[i]);
        // }
    }
    lowstate->unlockAndPublish();
    free_motor_status_data(status);
}

// Worker thread for each hand
void hand_worker(DeviceHandler* handle, uint8_t slave_id, const std::string& ns) {
    spdlog::info("🚀 Starting worker for {} (slave {})", ns, (int)slave_id);

    // DDS setup
    auto lowcmd   = std::make_shared<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>>("rt/brainco/" + ns + "/cmd");
    lowcmd->msg_.cmds().resize(6);
    for (auto& finger : lowcmd->msg_.cmds()) finger.dq() = 1.;

    auto lowstate = std::make_unique<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>>("rt/brainco/" + ns + "/state");
    lowstate->msg_.states().resize(6);

    while (running) {
        auto start_time = std::chrono::high_resolution_clock::now();
        update_finger(handle, slave_id, lowcmd.get(), lowstate.get(), ns);
        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_time).count();
        int sleep_us = 10000 - static_cast<int>(elapsed_us); // 100Hz
        if (sleep_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
    }

    spdlog::info("Worker for {} exiting (closing handle)", ns);
    if (handle) modbus_close(handle);
}

int main(int argc, char** argv) {
    signal(SIGINT, signal_handler);

    auto vm = param::helper(argc, argv);
    const std::string network_interface = vm["network_interface"].as();
    unitree::robot::ChannelFactory::Instance()->Init(0, network_interface);

    init_logging(LogLevel::LOG_LEVEL_INFO);

    // Wait in-process for hotplug instead of exiting under systemd Restart=always;
    // rate-limit error logs to 30 s (log immediately on first attempt).
    std::vector<std::string> available_ports;
    HandConnection left_conn;
    HandConnection right_conn;
    bool logged_no_ports = false;
    bool logged_no_hand = false;
    int wait_ticks = 0;
    while (running) {
        available_ports = getAvailableSerialPorts();
        if (available_ports.empty()) {
            if (!logged_no_ports || wait_ticks % 30 == 0) {
                spdlog::error("No serial ports found (checked /dev/ttyCH343USB*, ttyUSB*, ttyHAND*, ttyUN*). "
                              "Check USB cable, power and dialout/udev permissions. Waiting for hotplug...");
                logged_no_ports = true;
            }
        } else {
            left_conn = find_hand(available_ports, L_id,
                                  {SkuType::SKU_TYPE_SMALL_LEFT, SkuType::SKU_TYPE_MEDIUM_LEFT}, "left");
            right_conn = find_hand(available_ports, R_id,
                                   {SkuType::SKU_TYPE_SMALL_RIGHT, SkuType::SKU_TYPE_MEDIUM_RIGHT}, "right");
            if (left_conn.handle || right_conn.handle) break;
            if (!logged_no_hand || wait_ticks % 30 == 0) {
                spdlog::error("No valid BrainCo Revo2 hand found on {} candidate port(s). "
                              "Left slave 0x7e / right slave 0x7f are probed and SKU must be medium/small "
                              "left/right. Check hand power, USB connection and CH343 driver. Waiting for hotplug...",
                              available_ports.size());
                logged_no_hand = true;
            }
        }
        if (!running) break;
        for (int i = 0; i < 20 && running; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        ++wait_ticks;
    }
    if (!running) {
        spdlog::info("exit before any hand was connected.");
        return 0;
    }

    std::thread left_thread, right_thread;
    if (left_conn.handle)  left_thread  = std::thread(hand_worker, left_conn.handle, L_id, "left");
    if (right_conn.handle) right_thread = std::thread(hand_worker, right_conn.handle, R_id, "right");

    const bool both = left_conn.handle != nullptr && right_conn.handle != nullptr;
    if (!both) {
        const char* missing = left_conn.handle ? "right" : "left";
        spdlog::error("Only one BrainCo hand found; {} hand missing. Check the USB cable/serial device for {}.",
                      missing, missing);
    }

    if (left_thread.joinable())  left_thread.join();
    if (right_thread.joinable()) right_thread.join();

    if (left_conn.info)  free_device_info(left_conn.info);
    if (right_conn.info) free_device_info(right_conn.info);

    spdlog::info("exit.");
    return 0;
}