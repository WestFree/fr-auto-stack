#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "fairino_tool_do_bridge.hpp"

using namespace std::chrono_literals;
using Bridge = fairino_hardware::BottleToolDoBridge;

namespace
{

void require(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

struct Outputs
{
  std::mutex lock;
  std::array<int, 2> values{0, 0};
  std::vector<std::pair<int, int>> commands;
  bool fail_energize{false};
  bool fail_clear{false};
  std::chrono::steady_clock::time_point energized{};
  std::chrono::steady_clock::time_point cleared{};

  int write(int channel, int value)
  {
    const std::lock_guard guard(lock);
    commands.emplace_back(channel, value);
    if (value == 1) {
      require(values[1 - channel] == 0, "both directions energized");
      energized = std::chrono::steady_clock::now();
      values[channel] = 1;
      return fail_energize ? -7 : 0;
    }
    if (values[channel] == 1) {
      if (fail_clear) {
        return -8;
      }
      cleared = std::chrono::steady_clock::now();
    }
    values[channel] = 0;
    return 0;
  }

  int read(std::uint8_t & value)
  {
    const std::lock_guard guard(lock);
    value = static_cast<std::uint8_t>(8 | values[0] | (values[1] << 1));
    return 0;
  }
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = rclcpp::Node::make_shared("pulse_bridge_test");
  Outputs io;
  {
    Bridge bridge("/test/pulse_bridge", [&](int ch, int value) {return io.write(ch, value);},
      [&](std::uint8_t & value) {return io.read(value);});
    auto client = node->create_client<Bridge::Service>("/test/pulse_bridge");
    require(client->wait_for_service(2s), "bridge unavailable");
    auto request = [&](const std::string & command) {
      auto msg = std::make_shared<Bridge::Service::Request>();
      msg->cmd_str = command;
      auto pending = client->async_send_request(msg);
      require(rclcpp::spin_until_future_complete(node, pending, 2s) ==
        rclcpp::FutureReturnCode::SUCCESS, "bridge response timeout");
      return pending.get()->cmd_res;
    };
    require(request("SetToolDO(0,1)") == "-1", "raw output command accepted");
    require(request("PulseToolDO(0,0)") == "-1", "invalid duration accepted");
    require(request("PulseToolDO(1,2001)") == "-1", "duration above limit accepted");
    {
      const std::lock_guard guard(io.lock);
      require(io.commands.empty(), "invalid request wrote an output");
    }
    require(request("PulseToolDO(0,17)") == "0", "normal pulse failed");
    {
      const std::lock_guard guard(io.lock);
      require(io.commands == std::vector<std::pair<int, int>>{{0, 0}, {1, 0}, {0, 1}, {0, 0}, {1, 0}},
        "pulse did not clear both outputs before and after");
      require(io.cleared - io.energized >= 17ms, "pulse ended before duration");
      require(io.values == std::array<int, 2>{0, 0}, "outputs did not clear");
      io.fail_energize = true;
      io.commands.clear();
    }
    require(request("PulseToolDO(1,19)") == "-2", "write failure was not signaled");
    {
      const std::lock_guard guard(io.lock);
      require(io.values == std::array<int, 2>{0, 0}, "failed energize left an output high");
      io.fail_energize = false;
      io.fail_clear = true;
      io.commands.clear();
    }
    require(request("PulseToolDO(0,1)") == "-3", "uncertain clear was not signaled");
    require(request("PulseToolDO(1,1)") == "-3", "bridge accepted a pulse after uncertain clear");
    {
      const std::lock_guard guard(io.lock);
      require(io.commands.size() == 9, "missing cleanup retry or an unexpected second pulse");
      require(io.values[1] == 0, "opposite output energized after a fault");
    }
  }
  rclcpp::shutdown();
}
