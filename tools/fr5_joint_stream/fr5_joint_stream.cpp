#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "robot.h"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handleSignal(int) {
  g_stop = 1;
}

struct Options {
  std::string ip = "127.0.0.1";
  double rate_hz = 10.0;
};

void printUsage(std::ostream &out) {
  out << "Usage: fr5-joint-stream [--ip IP] [--rate-hz HZ]\n"
      << "  Read-only joint angle stream. HZ must be in 1..50.\n";
}

bool parseOptions(int argc, char **argv, Options &options, bool &help) {
  help = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      help = true;
      return true;
    }
    if (index + 1 >= argc) {
      return false;
    }
    if (argument == "--ip") {
      options.ip = argv[++index];
    } else if (argument == "--rate-hz") {
      char *end = nullptr;
      options.rate_hz = std::strtod(argv[++index], &end);
      if (end == nullptr || *end != '\0' ||
          !std::isfinite(options.rate_hz) ||
          options.rate_hz < 1.0 || options.rate_hz > 50.0) {
        return false;
      }
    } else {
      return false;
    }
  }
  return !options.ip.empty();
}

void sleepFor(std::chrono::steady_clock::duration duration) {
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (g_stop == 0 && std::chrono::steady_clock::now() < deadline) {
    const auto remaining =
        deadline - std::chrono::steady_clock::now();
    const auto max_slice =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::milliseconds(20));
    const auto slice =
        std::min(remaining, max_slice);
    if (slice > std::chrono::steady_clock::duration::zero()) {
      std::this_thread::sleep_for(slice);
    }
  }
}

}  // namespace

int main(int argc, char **argv) {
  Options options;
  bool help = false;
  if (!parseOptions(argc, argv, options, help)) {
    printUsage(std::cerr);
    return 64;
  }
  if (help) {
    printUsage(std::cout);
    return 0;
  }
  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  FRRobot robot;
  const int rpc_code = robot.RPC(options.ip.c_str());
  if (rpc_code != 0) {
    std::cout << "{\"ok\":false,\"stage\":\"rpc\",\"code\":"
              << rpc_code << "}\n" << std::flush;
    return 2;
  }
  const auto period = std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / options.rate_hz));
  auto next = std::chrono::steady_clock::now();
  std::cout << std::setprecision(10);

  while (g_stop == 0) {
    JointPos joints{};
    const int joint_code = robot.GetActualJointPosDegree(0, &joints);
    bool finite = joint_code == 0;
    for (int index = 0; index < 6; ++index) {
      finite = finite && std::isfinite(joints.jPos[index]);
    }
    if (!finite) {
      std::cout << "{\"ok\":false,\"stage\":\"joints\",\"code\":"
                << joint_code << "}\n" << std::flush;
    } else {
      std::cout << "{\"ok\":true,\"joints_deg\":[";
      for (int index = 0; index < 6; ++index) {
        if (index != 0) {
          std::cout << ",";
        }
        std::cout << joints.jPos[index];
      }
      std::cout << "]}\n" << std::flush;
    }
    next += period;
    const auto now = std::chrono::steady_clock::now();
    if (next > now) {
      sleepFor(next - now);
    } else {
      next = now;
    }
  }

  const int close_code = robot.CloseRPC();
  if (close_code != 0) {
    std::cerr << "CloseRPC returned " << close_code << '\n';
  }
  return 0;
}
