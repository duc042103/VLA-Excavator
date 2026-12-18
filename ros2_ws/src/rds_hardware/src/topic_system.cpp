// Apache-2.0. Adapted from PWRI OPERA zx200_control upper_arm_{velocity,effort}_hardware.
// Merge command modes, isolate simulator topics, validate names and drop COM3 and Unity.
#include "bindings.hpp"
#include <chrono>
#include <memory>
#include <regex>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rds_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Msg = sensor_msgs::msg::JointState;
using Clock = std::chrono::steady_clock;

class TopicSystem final : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override
  {
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS ||
        info_.joints.empty()) return CallbackReturn::ERROR;
    auto param = info_.hardware_parameters.find("robot_ns");
    if (param == info_.hardware_parameters.end() ||
        !std::regex_match(param->second, std::regex("[A-Za-z][A-Za-z0-9_]*")))
      return CallbackReturn::ERROR;
    for (const auto &joint : info_.joints) {
      if (joint.command_interfaces.size() != 1 || joint.state_interfaces.size() != 2)
        return CallbackReturn::ERROR;
      const auto &mode = joint.command_interfaces.front().name;
      if (mode != hardware_interface::HW_IF_VELOCITY && mode != hardware_interface::HW_IF_EFFORT)
        return CallbackReturn::ERROR;
      if (!mode_.empty() && mode_ != mode) return CallbackReturn::ERROR;
      mode_ = mode;
      std::set<std::string> states;
      for (const auto &state : joint.state_interfaces) states.insert(state.name);
      if (!states.count("position") || !states.count("velocity") || joint.name.empty() ||
          std::find(out_.name.begin(), out_.name.end(), joint.name) != out_.name.end())
        return CallbackReturn::ERROR;
      out_.name.push_back(joint.name);
    }
    position_states_.resize(info_.joints.size(), 0);
    velocity_states_.resize(info_.joints.size(), 0);
    commands_.resize(info_.joints.size(), 0);
    node_ = std::make_shared<rclcpp::Node>("sim_joint_io", "/" + param->second,
        rclcpp::NodeOptions().use_global_arguments(false));
    pub_ = node_->create_publisher<Msg>("sim/joint_command", 1);
    sub_ = node_->create_subscription<Msg>(
        "sim/joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](const Msg::SharedPtr msg) {
          valid_ = bind_state(out_.name, msg->name, msg->position, msg->velocity,
                              position_states_, velocity_states_);
          last_ = Clock::now();
        });
    executor_.add_node(node_);
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (size_t i = 0; i < info_.joints.size(); i++) {
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_states_[i]));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));
    }
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (size_t i = 0; i < info_.joints.size(); i++)
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          info_.joints[i].name, mode_, &commands_[i]));
    return command_interfaces;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    valid_ = false;
    std::fill(commands_.begin(), commands_.end(), 0.0);
    active_ = true;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    publish(false);
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    executor_.spin_some();
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    const bool fresh = valid_ && Clock::now() - last_ < std::chrono::milliseconds(200);
    const bool finite = std::all_of(commands_.begin(), commands_.end(),
                                    [](double x) { return std::isfinite(x); });
    publish(active_ && fresh && finite);
    return return_type::OK;
  }

private:
  void publish(bool use_commands)
  {
    if (!use_commands) std::fill(commands_.begin(), commands_.end(), 0.0);
    out_.header.stamp = node_->now();
    if (mode_ == hardware_interface::HW_IF_VELOCITY) out_.velocity = commands_;
    else out_.effort = commands_;
    pub_->publish(out_);
  }

  Values position_states_, velocity_states_, commands_;
  std::string mode_;
  Msg out_;
  bool active_{false}, valid_{false};
  Clock::time_point last_{};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Msg>::SharedPtr pub_;
  rclcpp::Subscription<Msg>::SharedPtr sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};
}  // namespace rds_hardware

PLUGINLIB_EXPORT_CLASS(rds_hardware::TopicSystem, hardware_interface::SystemInterface)
