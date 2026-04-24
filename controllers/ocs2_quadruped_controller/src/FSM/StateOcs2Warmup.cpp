//
// Created by OpenAI Codex.
//

#include "ocs2_quadruped_controller/FSM/StateOcs2Warmup.h"

namespace ocs2::legged_robot
{
    StateOcs2Warmup::StateOcs2Warmup(CtrlInterfaces& ctrl_interfaces,
                                     const std::shared_ptr<CtrlComponent>& ctrl_component)
        : FSMState(FSMStateName::FIXEDDOWN, "OCS2 Warmup", ctrl_interfaces),
          ctrl_component_(ctrl_component),
          node_(ctrl_component->node_)
    {
        node_->declare_parameter("warmup_kp", warmup_kp_);
        node_->declare_parameter("warmup_kd", warmup_kd_);
        node_->declare_parameter("warmup_duration", warmup_duration_);
        warmup_kp_ = node_->get_parameter("warmup_kp").as_double();
        warmup_kd_ = node_->get_parameter("warmup_kd").as_double();
        warmup_duration_ = node_->get_parameter("warmup_duration").as_double();
    }

    void StateOcs2Warmup::enter()
    {
        elapsed_time_ = 0.0;
        for (size_t i = 0; i < hold_positions_.size(); ++i)
        {
            hold_positions_[i] = ctrl_interfaces_.joint_position_state_interface_[i].get().get_optional().value();
        }

        applyHoldCommands();
        ctrl_interfaces_.control_inputs_.command = 0;

        // Acquire the first MPC policy while holding the current posture.
        ctrl_component_->init();
    }

    void StateOcs2Warmup::run(const rclcpp::Time& /*time*/,
                              const rclcpp::Duration& period)
    {
        elapsed_time_ += period.seconds();
        applyHoldCommands();
    }

    void StateOcs2Warmup::exit()
    {
        elapsed_time_ = 0.0;
    }

    FSMStateName StateOcs2Warmup::checkChange()
    {
        if (ctrl_interfaces_.control_inputs_.command == 1)
        {
            return FSMStateName::PASSIVE;
        }

        if (ctrl_component_->mpc_running_ && elapsed_time_ >= warmup_duration_)
        {
            return FSMStateName::OCS2;
        }

        return FSMStateName::FIXEDDOWN;
    }

    void StateOcs2Warmup::applyHoldCommands() const
    {
        for (size_t i = 0; i < hold_positions_.size(); ++i)
        {
            std::ignore = ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(hold_positions_[i]);
            std::ignore = ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(0.0);
            std::ignore = ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(0.0);
            std::ignore = ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(warmup_kp_);
            std::ignore = ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(warmup_kd_);
        }
    }
}
