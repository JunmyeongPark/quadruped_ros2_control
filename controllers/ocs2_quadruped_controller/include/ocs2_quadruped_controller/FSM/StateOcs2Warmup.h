//
// Created by OpenAI Codex.
//

#ifndef OCS2_QUADRUPED_CONTROLLER_STATEOCS2WARMUP_H
#define OCS2_QUADRUPED_CONTROLLER_STATEOCS2WARMUP_H

#include <array>
#include <memory>

#include <ocs2_quadruped_controller/control/CtrlComponent.h>

#include "controller_common/FSM/FSMState.h"

namespace ocs2::legged_robot
{
    class StateOcs2Warmup final : public FSMState
    {
    public:
        StateOcs2Warmup(CtrlInterfaces& ctrl_interfaces,
                        const std::shared_ptr<CtrlComponent>& ctrl_component);

        void enter() override;
        void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
        void exit() override;
        FSMStateName checkChange() override;

    private:
        void applyHoldCommands() const;

        std::shared_ptr<CtrlComponent> ctrl_component_;
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
        std::array<double, 12> hold_positions_{};
        double elapsed_time_ = 0.0;
        double warmup_kp_ = 20.0;
        double warmup_kd_ = 2.5;
        double warmup_duration_ = 0.35;
    };
}

#endif // OCS2_QUADRUPED_CONTROLLER_STATEOCS2WARMUP_H
