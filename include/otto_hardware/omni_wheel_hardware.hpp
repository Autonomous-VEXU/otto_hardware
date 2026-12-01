#ifndef OTTO_HARDWARE__OMNI_WHEEL_HARDWARE_HPP
#define OTTO_HARDWARE__OMNI_WHEEL_HARDWARE_HPP

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <array>
#include <string>
#include <vector>

namespace otto_hardware {

class OmniWheelHardware : public hardware_interface::SystemInterface
{
public:
    OmniWheelHardware() = default;

    // Must match ros2_control's signature exactly (const &), or this is never called and the
    // serial_port / baud_rate from the URDF are ignored. `override` makes a mismatch a build error.
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    
    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/);
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/);
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/);

private:

    std::array<double, 4> pos_{};
    std::array<double, 4> vel_{};
    std::array<double, 4> cmd_{};
    std::array<std::string, 4> joint_names_{{
        "front_left_wheel_joint",
        "back_left_wheel_joint",
        "back_right_wheel_joint",
        "front_right_wheel_joint"
    }};

    std::array<double, 3> intake_pos_{};
    std::array<double, 3> intake_vel_{};
    std::array<double, 3> intake_cmd_{};
    std::array<std::string, 3> intake_joint_names_{{
        "intake_1",
        "intake_2",
        "intake_3"
    }};

    // parameters from URDF
    int baud_rate_;
    std::string serial_port_;
};

} // namespace otto_hardware

#endif // OTTO_HARDWARE__OMNI_WHEEL_HARDWARE_HPP
