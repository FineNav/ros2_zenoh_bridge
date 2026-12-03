// Entry point: parse args, load the whitelist config, start the ROS node and
// spin. Usage:
//   ros2_zenoh_bridge_node -c config/bridge.yaml
#include <rclcpp/rclcpp.hpp>

#include <cstring>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "bridge_node.hpp"
#include "route.hpp"

namespace {

struct Args {
  std::string config_path;
  bool show_help{false};
};

void printUsage(const char *program) {
  std::cout << "Usage: " << program << " -c <config.yaml> [--ros-args ...]\n"
            << "\n"
            << "  -c, --config <path>   YAML whitelist config (see config/bridge.yaml.example)\n"
            << "  -h, --help            Show this help\n";
}

// Returns false on a parse error (message already printed). Stops at
// "--ros-args" so the remainder is left to rclcpp::init().
bool parseArgs(int argc, char **argv, Args &out) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") {
      break;
    }
    if (arg == "-h" || arg == "--help") {
      out.show_help = true;
      continue;
    }
    if (arg == "-c" || arg == "--config") {
      if (i + 1 >= argc) {
        std::cerr << "error: " << arg << " requires a path\n";
        return false;
      }
      out.config_path = argv[++i];
      continue;
    }
    const std::string prefix = "--config=";
    if (arg.rfind(prefix, 0) == 0) {
      out.config_path = arg.substr(prefix.size());
      continue;
    }
    std::cerr << "error: unrecognised argument '" << arg << "'\n";
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  Args args;
  if (!parseArgs(argc, argv, args)) {
    printUsage(argv[0]);
    return 2;
  }
  if (args.show_help) {
    printUsage(argv[0]);
    return 0;
  }
  if (args.config_path.empty()) {
    std::cerr << "error: a config file is required (-c/--config)\n";
    printUsage(argv[0]);
    return 2;
  }

  r2r::route::BridgeConfig config;
  try {
    config = r2r::route::loadConfig(args.config_path);
  } catch (const std::exception &e) {
    std::cerr << "error: invalid config: " << e.what() << "\n";
    return 1;
  }

  // Hand rclcpp only argv[0] plus any trailing "--ros-args ..." portion. The
  // bridge's own -c/--config/-h arguments are not ROS arguments; passing them
  // through would make rclcpp::init() throw UnknownROSArgsError.
  std::vector<const char *> ros_argv;
  ros_argv.reserve(static_cast<std::size_t>(argc));
  ros_argv.push_back(argv[0]);
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--ros-args") == 0) {
      for (int j = i; j < argc; ++j) ros_argv.push_back(argv[j]);
      break;
    }
  }
  rclcpp::init(static_cast<int>(ros_argv.size()), ros_argv.data());

  int exit_code = 0;
  try {
    auto node = std::make_shared<r2r::BridgeNode>(config, rclcpp::NodeOptions());

    // Multiple threads so Zenoh puts/publishes from ROS callbacks do not block
    // other subscriptions.
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
  } catch (const std::exception &e) {
    std::cerr << "error: bridge failed: " << e.what() << "\n";
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
