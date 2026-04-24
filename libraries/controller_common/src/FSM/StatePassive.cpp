//
// Created by tlab-uav on 25-2-27.
//

#include "controller_common/FSM/StatePassive.h"

StatePassive::StatePassive(CtrlInterfaces& ctrl_interfaces) : FSMState(
    FSMStateName::PASSIVE, "passive", ctrl_interfaces)
{
}

void StatePassive::enter()
{
    constexpr double hold_kp = 20.0;
    constexpr double hold_kd = 2.5;
    const bool has_joint_state = ctrl_interfaces_.joint_position_state_interface_.size() ==
                                 ctrl_interfaces_.joint_position_command_interface_.size();

    for (size_t i = 0; i < ctrl_interfaces_.joint_torque_command_interface_.size(); ++i)
    {
        std::ignore = ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(0.0);
    }
    for (size_t i = 0; i < ctrl_interfaces_.joint_position_command_interface_.size(); ++i)
    {
        const double hold_position = has_joint_state
                                         ? ctrl_interfaces_.joint_position_state_interface_[i].get().get_optional().value()
                                         : 0.0;
        std::ignore = ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(hold_position);
    }
    for (size_t i = 0; i < ctrl_interfaces_.joint_velocity_command_interface_.size(); ++i)
    {
        std::ignore = ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(0.0);
    }
    for (size_t i = 0; i < ctrl_interfaces_.joint_kp_command_interface_.size(); ++i)
    {
        std::ignore = ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(hold_kp);
    }
    for (size_t i = 0; i < ctrl_interfaces_.joint_kd_command_interface_.size(); ++i)
    {
        std::ignore = ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(hold_kd);
    }
    ctrl_interfaces_.control_inputs_.command = 0;
}

void StatePassive::run(const rclcpp::Time&/*time*/, const rclcpp::Duration&/*period*/)
{
}

void StatePassive::exit()
{
}

FSMStateName StatePassive::checkChange()
{
    if (ctrl_interfaces_.control_inputs_.command == 2)
    {
        return FSMStateName::FIXEDDOWN;
    }
    return FSMStateName::PASSIVE;
}
