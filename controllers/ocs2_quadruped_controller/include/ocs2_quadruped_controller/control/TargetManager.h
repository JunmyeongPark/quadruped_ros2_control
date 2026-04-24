//
// Created by tlab-uav on 24-9-30.
//

#ifndef TARGETMANAGER_H
#define TARGETMANAGER_H


#include <memory>
#include <optional>
#include <controller_common/CtrlInterfaces.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>
#include <geometry_msgs/msg/twist.hpp>
#include <realtime_tools/realtime_buffer.hpp>

namespace ocs2::legged_robot
{
    class TargetManager
    {
    public:
        TargetManager(CtrlInterfaces& ctrl_component,
                      rclcpp_lifecycle::LifecycleNode::SharedPtr  node,
                      const std::shared_ptr<ReferenceManagerInterface>& referenceManagerPtr,
                      const std::string& task_file,
                      const std::string& reference_file);

        ~TargetManager() = default;

        void update(SystemObservation& observation);

    private:
        scalar_t resolveTargetBaseHeight(const vector_t& currentPose, const vector_t& targetPose);
        bool shouldCommitToLowerStep(const vector_t& currentPose, const vector_t& targetPose,
                                     scalar_t currentTerrainHeight) const;
        
        // added
        TargetTrajectories targetPoseToTargetTrajectories(const vector_t& targetPose,
                            const SystemObservation& observation,
                            const scalar_t& targetReachingTime)
        {
            const scalar_array_t timeTrajectory{observation.time, targetReachingTime};

            vector_array_t stateTrajectory(2, observation.state);
            stateTrajectory[0] = observation.state;
            stateTrajectory[1] = observation.state;
            stateTrajectory[1].segment<6>(6) = targetPose;

            const int jointDim = static_cast<int>(default_joint_state_.size());
            const int jointStart = static_cast<int>(stateTrajectory[1].size()) - jointDim;
            if (jointDim > 0 && jointStart >= 0)
            {
                stateTrajectory[0].segment(jointStart, jointDim) = default_joint_state_;
                stateTrajectory[1].segment(jointStart, jointDim) = default_joint_state_;
            }

            const vector_array_t inputTrajectory(2, vector_t::Zero(observation.input.size()));

            return {timeTrajectory, stateTrajectory, inputTrajectory};
        }
        // ended

        // TargetTrajectories targetPoseToTargetTrajectories(const vector_t& targetPose,
        //                                                   const SystemObservation& observation,
        //                                                   const scalar_t& targetReachingTime)
        // {
        //     // desired time trajectory
        //     const scalar_array_t timeTrajectory{observation.time, targetReachingTime};

        //     // desired state trajectory
        //     vector_array_t stateTrajectory(2, observation.state);
        //     stateTrajectory[0] = observation.state;
        //     stateTrajectory[1] = observation.state;
        //     stateTrajectory[1].segment<6>(6) = targetPose;

        //     // desired input trajectory (just right dimensions, they are not used)
        //     const vector_array_t inputTrajectory(2, vector_t::Zero(observation.input.size()));

        //     return {timeTrajectory, stateTrajectory, inputTrajectory};
        // }

        CtrlInterfaces& ctrl_component_;
        std::shared_ptr<ReferenceManagerInterface> referenceManagerPtr_;

        rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
        realtime_tools::RealtimeBuffer<geometry_msgs::msg::Twist> buffer_;
        int twist_count = 0;

        vector_t default_joint_state_{};
        scalar_t command_height_{};
        scalar_t time_to_target_{};
        scalar_t target_displacement_velocity_{};
        scalar_t target_rotation_velocity_{};
        scalar_t down_step_height_threshold_{0.03};
        scalar_t down_step_commit_distance_{0.08};
        int down_step_preview_samples_{9};
    };
}

#endif //TARGETMANAGER_H
