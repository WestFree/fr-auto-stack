#include <algorithm>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "robot.h"

namespace {

constexpr int kMaxPulseMs = 2000;
constexpr int kMaxRepeats = 20;
constexpr int kMinDwellMs = 100;
constexpr int kMaxDwellMs = 5000;
constexpr auto kDefaultIpText = "127.0.0.1";

volatile std::sig_atomic_t g_interrupted = 0;

void handleSignal(int) {
  g_interrupted = 1;
}

struct Options {
  std::string command;
  std::string direction;
  int duration_ms = 0;
  int count = 1;
  int dwell_ms = 500;
  std::string ip = kDefaultIpText;
};

void printUsage(std::ostream& out) {
  out << "Usage:\n"
      << "  fr5-gripper status [--ip IP]\n"
      << "  fr5-gripper clear [--ip IP]\n"
      << "  fr5-gripper pulse open|close DURATION_MS "
         "[--count N] [--dwell-ms MS] [--ip IP]\n"
      << "\n"
      << "Bounds: DURATION_MS=1.." << kMaxPulseMs
      << ", N=1.." << kMaxRepeats
      << ", dwell=" << kMinDwellMs << ".." << kMaxDwellMs << " ms.\n"
      << "DO mapping: open uses DO0=1 DO1=0; close uses DO0=0 DO1=1.\n"
      << "Both outputs are cleared before every pulse and immediately after it.\n";
}

bool parseInt(const std::string& text, int& value) {
  int parsed = 0;
  const auto result =
      std::from_chars(text.data(), text.data() + text.size(), parsed);
  if (result.ec != std::errc() || result.ptr != text.data() + text.size()) {
    return false;
  }
  value = parsed;
  return true;
}

bool parseOptions(int argc, char** argv, Options& options) {
  if (argc < 2) {
    return false;
  }
  options.command = argv[1];
  if (options.command == "--help" || options.command == "-h") {
    return false;
  }
  if (options.command != "status" && options.command != "clear" &&
      options.command != "pulse") {
    return false;
  }

  std::vector<std::string> positional;
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      return false;
    }
    if (arg == "--ip" || arg == "--count" || arg == "--dwell-ms") {
      if (i + 1 >= argc) {
        return false;
      }
      const std::string value = argv[++i];
      if (arg == "--ip") {
        options.ip = value;
      } else {
        int parsed = 0;
        if (!parseInt(value, parsed)) {
          return false;
        }
        if (arg == "--count") {
          options.count = parsed;
        } else {
          options.dwell_ms = parsed;
        }
      }
    } else if (!arg.empty() && arg[0] == '-') {
      return false;
    } else {
      positional.push_back(arg);
    }
  }

  if (options.command == "pulse") {
    if (positional.size() != 2) {
      return false;
    }
    options.direction = positional[0];
    if (options.direction != "open" && options.direction != "close") {
      return false;
    }
    if (!parseInt(positional[1], options.duration_ms)) {
      return false;
    }
    if (options.duration_ms < 1 || options.duration_ms > kMaxPulseMs ||
        options.count < 1 || options.count > kMaxRepeats ||
        options.dwell_ms < kMinDwellMs ||
        options.dwell_ms > kMaxDwellMs) {
      return false;
    }
  } else if (!positional.empty()) {
    return false;
  }
  return !options.ip.empty();
}

std::string unsafeReason(const ROBOT_STATE_PKG& state) {
  if (state.main_code != 0 || state.sub_code != 0) {
    return "controller_fault";
  }
  if (state.EmergencyStop != 0) {
    return "emergency_stop";
  }
  if (state.collisionState != 0) {
    return "collision";
  }
  if (state.rbtEnableState != 1) {
    return "robot_not_enabled";
  }
  if (state.robot_state != 1) {
    return "robot_moving";
  }
  if (state.program_state != 1) {
    return "program_running";
  }
  if (state.motion_done != 1) {
    return "motion_not_done";
  }
  return "";
}

void printState(const char* label, const ROBOT_STATE_PKG& state) {
  std::cout << label
            << " tool_do_realtime=0x" << std::hex
            << static_cast<int>(state.tl_dgt_output_l) << std::dec
            << " tool_do_input=0x" << std::hex
            << static_cast<int>(state.tl_dgt_input_l) << std::dec
            << " robot_mode=" << static_cast<int>(state.robot_mode)
            << " robot_state=" << static_cast<int>(state.robot_state)
            << " program_state=" << static_cast<int>(state.program_state)
            << " enabled=" << state.rbtEnableState
            << " fault=" << state.main_code << "/" << state.sub_code
            << " estop=" << static_cast<int>(state.EmergencyStop)
            << " collision=" << static_cast<int>(state.collisionState)
            << " motion_done=" << state.motion_done << '\n';
}

bool clearOutputs(
    FRRobot& robot,
    int active_channel,
    std::chrono::steady_clock::time_point* active_clear_returned = nullptr) {
  const int other_channel = 1 - active_channel;
  bool ok = true;
  for (int attempt = 0; attempt < 3; ++attempt) {
    const int first = robot.SetToolDO(active_channel, 0, 0, 0);
    if (attempt == 0 && active_clear_returned != nullptr) {
      *active_clear_returned = std::chrono::steady_clock::now();
    }
    const int second = robot.SetToolDO(other_channel, 0, 0, 0);
    if (first != 0 || second != 0) {
      std::cerr << "SetToolDO clear error: active=" << first
                << " other=" << second << '\n';
      ok = false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    uint8_t current = 0;
    const int read_code = robot.GetToolDO(&current);
    if (read_code == 0 && (current & 0x03u) == 0) {
      return true;
    }
    ok = false;
  }
  return ok;
}

void sleepInterruptibly(int milliseconds) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(milliseconds);
  while (g_interrupted == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    const auto remaining = deadline - std::chrono::steady_clock::now();
    const auto slice =
        std::min(remaining, std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::milliseconds(5)));
    if (slice > std::chrono::nanoseconds::zero()) {
      std::this_thread::sleep_for(slice);
    }
  }
}

int printStatus(FRRobot& robot) {
  ROBOT_STATE_PKG state{};
  const int state_code = robot.GetRobotRealTimeState(&state);
  uint8_t direct_do = 0;
  const int direct_code = robot.GetToolDO(&direct_do);
  printState("status", state);
  std::cout << "status_direct_do code=" << direct_code
            << " value=0x" << std::hex << static_cast<int>(direct_do)
            << std::dec << " do0=" << (direct_do & 0x01u)
            << " do1=" << ((direct_do >> 1) & 0x01u) << '\n';
  if (state_code != 0 || direct_code != 0) {
    std::cerr << "status read failed: state=" << state_code
              << " direct=" << direct_code << '\n';
    return 3;
  }
  return 0;
}

int clearCommand(FRRobot& robot) {
  const bool cleared = clearOutputs(robot, 0);
  uint8_t direct_do = 0;
  const int direct_code = robot.GetToolDO(&direct_do);
  std::cout << "clear result=" << (cleared ? "ok" : "failed")
            << " read_code=" << direct_code
            << " direct_do=0x" << std::hex << static_cast<int>(direct_do)
            << std::dec << " do0=" << (direct_do & 0x01u)
            << " do1=" << ((direct_do >> 1) & 0x01u) << '\n';
  return cleared && direct_code == 0 && (direct_do & 0x03u) == 0 ? 0 : 7;
}

int pulseCommand(FRRobot& robot, const Options& options) {
  ROBOT_STATE_PKG initial_state{};
  const int initial_state_code = robot.GetRobotRealTimeState(&initial_state);
  printState("before", initial_state);
  if (initial_state_code != 0) {
    std::cerr << "state read failed\n";
    return 3;
  }

  uint8_t initial_do = 0;
  const int initial_do_code = robot.GetToolDO(&initial_do);
  std::cout << "before_direct_do code=" << initial_do_code
            << " value=0x" << std::hex << static_cast<int>(initial_do)
            << std::dec << '\n';
  if (initial_do_code != 0) {
    std::cerr << "direct DO read failed\n";
    return 4;
  }

  const int active_channel = options.direction == "open" ? 0 : 1;
  if (!clearOutputs(robot, active_channel)) {
    std::cerr << "failed to clear DO before pulse\n";
    return 5;
  }
  if ((initial_do & 0x03u) == 0x03u) {
    std::cerr << "refusing pulse: DO0 and DO1 were both high at entry\n";
    return 6;
  }

  const std::string reason = unsafeReason(initial_state);
  if (!reason.empty()) {
    std::cerr << "refusing pulse: " << reason << '\n';
    return 7;
  }

  for (int index = 0; index < options.count; ++index) {
    if (g_interrupted != 0) {
      clearOutputs(robot, active_channel);
      return 130;
    }

    ROBOT_STATE_PKG loop_state{};
    const int loop_state_code = robot.GetRobotRealTimeState(&loop_state);
    const std::string loop_reason = unsafeReason(loop_state);
    if (loop_state_code != 0 || !loop_reason.empty()) {
      std::cerr << "refusing next pulse: "
                << (loop_state_code != 0 ? "state_read_failed" : loop_reason)
                << '\n';
      clearOutputs(robot, active_channel);
      return 7;
    }

    const auto start = std::chrono::steady_clock::now();
    const int set_code = robot.SetToolDO(active_channel, 1, 0, 0);
    if (set_code != 0) {
      std::cerr << "SetToolDO(" << active_channel << ",1) failed: "
                << set_code << '\n';
      clearOutputs(robot, active_channel);
      return 8;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    uint8_t active_do = 0;
    const int active_code = robot.GetToolDO(&active_do);
    const uint8_t expected_bits = static_cast<uint8_t>(1u << active_channel);
    if (active_code != 0 || (active_do & 0x03u) != expected_bits) {
      std::cerr << "active DO verification failed: code=" << active_code
                << " value=0x" << std::hex
                << static_cast<int>(active_do) << std::dec << '\n';
      clearOutputs(robot, active_channel);
      return 9;
    }

    const auto deadline =
        start + std::chrono::milliseconds(options.duration_ms);
    while (g_interrupted == 0 &&
           std::chrono::steady_clock::now() < deadline) {
      const auto remaining = deadline - std::chrono::steady_clock::now();
      const auto slice = std::min(
          remaining,
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::milliseconds(5)));
      if (slice > std::chrono::nanoseconds::zero()) {
        std::this_thread::sleep_for(slice);
      }
    }

    std::chrono::steady_clock::time_point active_clear_returned{};
    const bool cleared =
        clearOutputs(robot, active_channel, &active_clear_returned);
    const auto high_upper_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            active_clear_returned - start);
    const auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);
    uint8_t after_do = 0;
    const int after_code = robot.GetToolDO(&after_do);
    std::cout << "pulse[" << (index + 1) << "/" << options.count
              << "] direction=" << options.direction
              << " requested_ms=" << options.duration_ms
              << " high_to_clear_upper_ms=" << high_upper_ms.count()
              << " total_with_verify_ms=" << total_ms.count()
              << " during_do=0x" << std::hex
              << static_cast<int>(active_do)
              << " after_do=0x" << static_cast<int>(after_do)
              << std::dec << " cleared=" << (cleared ? 1 : 0)
              << " interrupted=" << (g_interrupted != 0 ? 1 : 0) << '\n';

    if (!cleared || after_code != 0 || (after_do & 0x03u) != 0) {
      std::cerr << "SAFE STOP VERIFY FAILED: check tool DO physically\n";
      return 10;
    }
    if (g_interrupted != 0) {
      return 130;
    }

    if (index + 1 < options.count) {
      sleepInterruptibly(options.dwell_ms);
      if (g_interrupted != 0) {
        clearOutputs(robot, active_channel);
        return 130;
      }
      const int clear_code = robot.SetToolDO(active_channel, 0, 0, 0);
      if (clear_code != 0) {
        std::cerr << "inter-pulse clear failed: " << clear_code << '\n';
        return 10;
      }
    }
  }

  ROBOT_STATE_PKG after_state{};
  const int after_state_code = robot.GetRobotRealTimeState(&after_state);
  printState("after", after_state);
  const std::string post_reason = unsafeReason(after_state);
  if (after_state_code != 0 || !post_reason.empty()) {
    std::cerr << "post-pulse state not safe: "
              << (after_state_code != 0 ? "state_read_failed" : post_reason)
              << '\n';
    return 11;
  }
  return 0;
}

int run(const Options& options) {
  FRRobot robot;
  const int rpc = robot.RPC(options.ip.c_str());
  if (rpc != 0) {
    std::cerr << "RPC failed: " << rpc << '\n';
    return 2;
  }

  int result = 2;
  if (options.command == "status") {
    result = printStatus(robot);
  } else if (options.command == "clear") {
    result = clearCommand(robot);
  } else {
    result = pulseCommand(robot, options);
  }

  const int close_code = robot.CloseRPC();
  std::cout << "close_rpc=" << close_code << '\n';
  if (result == 0 && close_code != 0) {
    result = 12;
  }
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  if (argc >= 2 &&
      (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
    printUsage(std::cout);
    return 0;
  }

  Options options;
  if (!parseOptions(argc, argv, options)) {
    printUsage(std::cerr);
    std::cerr.flush();
    return 64;
  }

  const int result = run(options);
  std::cout.flush();
  std::cerr.flush();
  // The vendor 2.3.8 SDK can crash in FRRobot's destructor after Tool DO
  // writes. CloseRPC() has already completed, so bypass C++ destructors.
  std::_Exit(result);
}
