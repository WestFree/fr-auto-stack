#pragma once

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <thread>

#include "fairino_msgs/srv/remote_cmd_interface.hpp"
#include "rclcpp/rclcpp.hpp"

namespace fairino_hardware
{

// Owned by the active ros2_control hardware instance. No separate SDK connection.
class BottleToolDoBridge
{
public:
  using WriteToolDo = std::function<int(int, int)>;
  using ReadToolDo = std::function<int(std::uint8_t &)>;
  using Service = fairino_msgs::srv::RemoteCmdInterface;

  BottleToolDoBridge(const std::string & name, WriteToolDo write, ReadToolDo read)
  : node_(rclcpp::Node::make_shared("fr5_bottle_tool_do")), write_(write), read_(read)
  {
    service_ = node_->create_service<Service>(
      name,
      [this](const Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
        response->cmd_res = std::to_string(pulse(request->cmd_str));
      });
    executor_.add_node(node_);
    worker_ = std::thread([this]() {
      while (!stopping_ && rclcpp::ok(node_->get_node_base_interface()->get_context())) {
        try {
          executor_.spin_once(std::chrono::milliseconds(10));
        } catch (const std::exception & error) {
          if (!stopping_ && rclcpp::ok(node_->get_node_base_interface()->get_context())) {
            RCLCPP_ERROR(node_->get_logger(), "Tool DO service stopped: %s", error.what());
          }
          break;
        }
      }
    });
  }

  ~BottleToolDoBridge()
  {
    stopping_ = true;
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  BottleToolDoBridge(const BottleToolDoBridge &) = delete;
  BottleToolDoBridge & operator=(const BottleToolDoBridge &) = delete;

private:
  template<typename Operation>
  int read_or_write(Operation operation)
  {
    try {
      return operation();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(), "Tool DO operation failed: %s", error.what());
      return -1;
    }
  }

  bool clear_outputs(int active_channel)
  {
    using namespace std::chrono_literals;
    int first = -1;
    int second = -1;
    int read_code = -1;
    std::uint8_t outputs = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
      first = read_or_write([&]() {return write_(active_channel, 0);});
      second = read_or_write([&]() {return write_(1 - active_channel, 0);});
      outputs = 0;
      read_code = read_or_write([&]() {return read_(outputs);});
      if (first == 0 && second == 0 && read_code == 0 && (outputs & 0x03u) == 0) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    output_uncertain_ = true;
    RCLCPP_ERROR(
      node_->get_logger(),
      "Tool DO clear could not be verified: write=%d/%d read=%d outputs=0x%02x",
      first, second, read_code, static_cast<unsigned>(outputs));
    return false;
  }

  int pulse(std::string_view command)
  {
    using namespace std::chrono_literals;
    constexpr std::string_view prefix = "PulseToolDO(";
    if (command.substr(0, prefix.size()) != prefix || command.size() < prefix.size() + 4 ||
      command.back() != ')')
    {
      return -1;
    }
    command.remove_prefix(prefix.size());
    command.remove_suffix(1);
    if ((command[0] != '0' && command[0] != '1') || command[1] != ',') {
      return -1;
    }
    const int channel = command[0] - '0';
    int milliseconds = 0;
    const auto end = command.data() + command.size();
    const auto parsed = std::from_chars(command.data() + 2, end, milliseconds);
    if (parsed.ec != std::errc() || parsed.ptr != end || milliseconds < 1 || milliseconds > 2000) {
      return -1;
    }
    if (output_uncertain_ || !clear_outputs(channel)) {
      return -3;
    }
    if (stopping_) {
      return -2;
    }
    const auto context = node_->get_node_base_interface()->get_context();
    const int write_code = read_or_write([&]() {return write_(channel, 1);});
    if (write_code == 0) {
      using Clock = std::chrono::steady_clock;
      const auto deadline = Clock::now() + std::chrono::milliseconds(milliseconds);
      while (!stopping_ && rclcpp::ok(context)) {
        const auto now = Clock::now();
        if (now >= deadline) {
          break;
        }
        std::this_thread::sleep_until(std::min(deadline, now + 5ms));
      }
    }
    const bool cleared = clear_outputs(channel);
    const bool ok = write_code == 0 && !stopping_ && rclcpp::ok(context);
    if (!cleared) {
      return -3;
    }
    if (!ok) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "PulseToolDO(%d,%d) failed: write_code=%d stopping=%d",
        channel, milliseconds, write_code, stopping_ ? 1 : 0);
      return -2;
    }
    return 0;
  }

  rclcpp::Node::SharedPtr node_;
  WriteToolDo write_;
  ReadToolDo read_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Service<Service>::SharedPtr service_;
  std::atomic_bool stopping_{false};
  bool output_uncertain_{false};
  std::thread worker_;
};

}  // namespace fairino_hardware
