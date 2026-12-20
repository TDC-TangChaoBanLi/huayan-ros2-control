#include <fstream>
#include <iostream>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/component_parser.hpp>
#include <pluginlib/class_loader.hpp>

// Load the installed production plugin but never configure or activate it.
int main(int argc, char ** argv)
{
  if (argc < 3 || argc % 2 == 0) {return 2;}
  rclcpp::init(0, nullptr);
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  for (int i = 1; i < argc; i += 2) {
    std::ifstream input(argv[i]);
    std::string xml((std::istreambuf_iterator<char>(input)), {});
    hardware_interface::HardwareComponentParams p;
    p.hardware_info = hardware_interface::parse_control_resources_from_urdf(xml).at(0);
    // Standalone parsing skips ResourceManager's rate inheritance.
    const auto manager_rate = std::stoul(argv[i + 1]);
    if (!p.hardware_info.rw_rate || p.hardware_info.rw_rate > manager_rate) {
      p.hardware_info.rw_rate = manager_rate;
    }
    p.clock = std::make_shared<rclcpp::Clock>();
    if (p.hardware_info.hardware_plugin_name != "huayan_ros2_control/HuayanHardware") {return 3;}
    auto hw = loader.createSharedInstance(p.hardware_info.hardware_plugin_name);
    if (hw->init(p) != hardware_interface::CallbackReturn::SUCCESS) {return 4;}
    auto n = p.hardware_info.joints.size();
    auto states = hw->on_export_state_interfaces().size();
    auto cmds = hw->on_export_command_interfaces().size();
    size_t expected_states = 0;
    for (const auto & joint : p.hardware_info.joints) {
      expected_states += joint.state_interfaces.size();
    }
    if (states != expected_states ||
      cmds != (p.hardware_info.hardware_parameters.at("mode") == "position" ? n : 0)) {return 5;}
    std::cout << "PASS init " << argv[i] << " Hz=" << p.hardware_info.rw_rate << " states=" << states << " commands=" << cmds <<
      std::endl;
  }
  rclcpp::shutdown();
}
