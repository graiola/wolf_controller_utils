#include <atomic>
#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <wolf_controller_utils/ros2_param_getter.h>

namespace
{
using namespace std::chrono_literals;
namespace params = wolf_controller_utils;
constexpr const char * kRobot = "parameter_getter_robot";

void require(bool condition, const std::string &message)
{
  if (!condition)
    throw std::runtime_error(message);
}

// A real ROS parameter server with its own executor. The getter must discover
// and call the native service; no external fixture or mocked response is used.
class RemoteController
{
public:
  RemoteController()
    : node_(std::make_shared<rclcpp::Node>("wolf_controller", "/" + std::string(kRobot)))
  {
    node_->declare_parameter<double>("gain", 42.0);
    node_->declare_parameter<std::string>("label", "remote");
    node_->declare_parameter<int64_t>("count", 7);
    node_->declare_parameter<bool>("enabled", true);
    executor_.add_node(node_);
    thread_ = std::thread([this]() {
      while (running_.load(std::memory_order_acquire))
        executor_.spin_once(10ms);
    });
  }

  ~RemoteController()
  {
    running_.store(false, std::memory_order_release);
    executor_.cancel();
    if (thread_.joinable())
      thread_.join();
  }

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> running_{true};
  std::thread thread_;
};

void requireRemoteControllerValues()
{
  const double gain = params::get_double_parameter_from_remote_controller_node(kRobot, "gain", -1.0, 3s);
  const auto label = params::get_string_parameter_from_remote_controller_node(kRobot, "label", "missing", 3s);
  std::cout << "REMOTE gain=" << gain << " label=" << label << '\n';
  require(gain == 42.0 && label == "remote", "Lookup did not use the requested remote controller owner");
}

void testLocalDefaults()
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", "/" + std::string(kRobot));
  node->declare_parameter<double>("gain", 150.0);
  node->declare_parameter<std::string>("label", "vision60");
  node->declare_parameter<double>("nonfinite", std::numeric_limits<double>::quiet_NaN());
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  node->declare_parameter("unset", rclcpp::ParameterValue(), descriptor);
  params::ScopedLocalControllerParamNode scope(node);

  // Deliberately do not spin the local node. These are configuration reads made
  // during construction, before its executor can answer a service request.
  const auto start = std::chrono::steady_clock::now();
  const std::string normalizedRobot = "/" + std::string(kRobot) + "/";
  require(params::get_double_parameter_from_remote_controller_node(normalizedRobot, "gain", -1.0) == 150.0,
          "Present local double was not read");
  require(params::get_string_parameter_from_remote_controller_node(normalizedRobot, "label", "missing") == "vision60",
          "Present local string was not read");

  for (const auto *name : {"missing", "unset", "nonfinite"})
    require(params::get_double_parameter_from_remote_controller_node(kRobot, name, 12.5) == 12.5,
            std::string("Local double default was not retained: ") + name);
  for (const auto *name : {"missing", "unset"})
    require(params::get_string_parameter_from_remote_controller_node(kRobot, name, "fallback") == "fallback",
            std::string("Local string default was not retained: ") + name);

  // Preserve the public low-level API: false means no typed value was read,
  // rather than conflating local ownership with presence of a usable value.
  double unchanged = 19.0;
  require(!params::get_parameter_from_local_controller_node(kRobot, "missing", unchanged) && unchanged == 19.0,
          "Missing local parameter changed the bool getter contract");
  const auto elapsed = std::chrono::steady_clock::now() - start;
  std::cout << "LOCAL_DEFAULTS elapsed_seconds=" << std::chrono::duration<double>(elapsed).count() << '\n';
  require(elapsed < 500ms, "Known-local defaults blocked on a parameter service instead of returning immediately");
}

void testLocalTypeDefaults()
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", "/" + std::string(kRobot));
  node->declare_parameter<std::string>("wrong_double", "text");
  node->declare_parameter<int64_t>("wrong_string", 7);
  params::ScopedLocalControllerParamNode scope(node);
  const auto start = std::chrono::steady_clock::now();
  require(params::get_double_parameter_from_remote_controller_node(kRobot, "wrong_double", 12.5) == 12.5,
          "Wrong-type local double did not return the default");
  require(params::get_string_parameter_from_remote_controller_node(kRobot, "wrong_string", "fallback") == "fallback",
          "Wrong-type local string did not return the default");
  double unchanged = 19.0;
  require(!params::get_parameter_from_local_controller_node(kRobot, "wrong_double", unchanged) && unchanged == 19.0,
          "Wrong-type local parameter changed the bool getter contract");
  require(std::chrono::steady_clock::now() - start < 500ms, "Wrong-type local parameters triggered self-RPC");
}

void testMismatchedOwner(const std::string &localNamespace)
{
  RemoteController remote;
  auto local = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", localNamespace);
  local->declare_parameter<double>("gain", 17.0);
  local->declare_parameter<std::string>("label", "local");
  params::ScopedLocalControllerParamNode scope(local);
  requireRemoteControllerValues();
  double unchanged = 19.0;
  require(!params::get_parameter_from_local_controller_node(kRobot, "gain", unchanged) && unchanged == 19.0,
          "Lookalike namespace was incorrectly accepted as the local owner");
}

void testRemoteFallback()
{
  RemoteController remote;
  requireRemoteControllerValues();
  require(params::get_double_parameter_from_remote_controller_node(kRobot, "missing", 12.5, 3s) == 12.5,
          "Missing remote double did not return the default");
  require(params::get_string_parameter_from_remote_controller_node(kRobot, "missing", "fallback", 3s) == "fallback",
          "Missing remote string did not return the default");

  const std::string owner = params::controller_namespace(kRobot);
  require(params::get_int_parameter_from_remote_node(owner + "/count", -1, 3s) == 7,
          "Native remote integer getter regressed");
  require(params::get_bool_parameter_from_remote_node(owner + "/enabled", false, 3s),
          "Native remote boolean getter regressed");
  require(params::get_double_parameter_from_remote_controller_node(kRobot, "label", 12.5, 3s) == 12.5,
          "Wrong-type remote parameter did not return the default");

  // An expired weak owner must not suppress a healthy remote lookup. Disable
  // its services to avoid introducing a second server with the same ROS name.
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  auto expired = std::make_shared<rclcpp::Node>("wolf_controller", "/" + std::string(kRobot), options);
  params::ScopedLocalControllerParamNode scope(expired);
  expired.reset();
  requireRemoteControllerValues();
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    require(argc == 2, "Expected one case: local, local_types, owner_prefix, owner_global, or remote");
    const std::string testCase = argv[1];
    if (testCase == "local")
      testLocalDefaults();
    else if (testCase == "local_types")
      testLocalTypeDefaults();
    else if (testCase == "owner_prefix")
      testMismatchedOwner("/" + std::string(kRobot) + "_extra");
    else if (testCase == "owner_global")
      testMismatchedOwner("/");
    else if (testCase == "remote")
      testRemoteFallback();
    else
      throw std::runtime_error("Unknown test case: " + testCase);
    std::cout << "PASS " << testCase << '\n';
  }
  catch (const std::exception &error)
  {
    std::cerr << "FAIL: " << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
