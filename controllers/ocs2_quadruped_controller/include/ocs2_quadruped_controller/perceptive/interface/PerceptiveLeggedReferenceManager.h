//
// Created by biao on 3/21/25.
//

#pragma once

#include <memory>
#include <mutex>

#include "ocs2_quadruped_controller/perceptive/interface/ConvexRegionSelector.h"

#include <ocs2_quadruped_controller/interface/SwitchedModelReferenceManager.h>

namespace ocs2::legged_robot
{
    class PerceptiveLeggedReferenceManager : public SwitchedModelReferenceManager
    {
    public:
        using position_path_t = std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>>;
        using foot_position_paths_t = feet_array_t<position_path_t>;

        struct FootPlacementDebugInfo
        {
            scalar_t time = 0.0;
            contact_flag_t contactFlags{};
            contact_flag_t footPlacementFlags{};
            std::array<size_t, 4> polygonVertexCounts{};
            feet_array_t<scalar_t> projectionHeights{};
            feet_array_t<scalar_t> initStandFinalTimes{};
        };

        struct TrajectoryDebugInfo
        {
            scalar_t time = 0.0;
            scalar_array_t sampleTimes;
            position_path_t rawBasePath;
            position_path_t terrainAwareBasePath;
            foot_position_paths_t rawFootTargetPaths{};
            foot_position_paths_t terrainAwareFootTargetPaths{};
            foot_position_paths_t nominalFootholdPaths{};
            foot_position_paths_t projectionPaths{};
            feet_array_t<scalar_array_t> footholdTimes{};
        };

        PerceptiveLeggedReferenceManager(CentroidalModelInfo info, std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                         std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                         std::shared_ptr<ConvexRegionSelector> convexRegionSelectorPtr,
                                         const EndEffectorKinematics<scalar_t>& endEffectorKinematics,
                                         scalar_t comHeight);

        const std::shared_ptr<ConvexRegionSelector>& getConvexRegionSelectorPtr() { return convexRegionSelectorPtr_; }

        contact_flag_t getFootPlacementFlags(scalar_t time) const;

        void setEnableReferenceModification(bool enable) { enableReferenceModification_ = enable; }

        bool getLatestReferencePaths(
            std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>>& rawBasePath,
            std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>>& terrainAwareBasePath) const;

        bool getLatestFootPlacementDebugInfo(FootPlacementDebugInfo& debugInfo) const;
        bool getLatestTrajectoryDebugInfo(TrajectoryDebugInfo& debugInfo) const;
        
        // added
        void setFootPlacementEnableAfterTime(scalar_t time)
        {
            footPlacementEnableAfterTime_ = time;
        }

        scalar_t getFootPlacementEnableAfterTime() const
        {
            return footPlacementEnableAfterTime_;
        }
        // end

    protected:
        void modifyReferences(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                              TargetTrajectories& targetTrajectories,
                              ModeSchedule& modeSchedule) override;

        virtual void updateSwingTrajectoryPlanner(scalar_t initTime, const vector_t& initState,
                                                  ModeSchedule& modeSchedule);

        void modifyProjections(scalar_t initTime, const vector_t& initState, size_t leg, size_t initIndex,
                               const std::vector<bool>& contactFlagStocks,
                               std::vector<convex_plane_decomposition::PlanarTerrainProjection>& projections);

        std::pair<scalar_array_t, scalar_array_t> getHeights(const std::vector<bool>& contactFlagStocks,
                                                             const std::vector<
                                                                 convex_plane_decomposition::PlanarTerrainProjection>&
                                                             projections);

        const CentroidalModelInfo info_;
        feet_array_t<vector3_t> lastLiftoffPos_;
        contact_flag_t previousContactFlags_{};
        feet_array_t<bool> hasLatchedContactPosition_{};
        feet_array_t<bool> activeSwingHeightLatched_{};
        feet_array_t<scalar_t> latchedSwingLiftOffHeights_{};
        feet_array_t<scalar_t> latchedSwingTouchDownHeights_{};

        std::shared_ptr<ConvexRegionSelector> convexRegionSelectorPtr_;
        std::unique_ptr<EndEffectorKinematics<scalar_t>> endEffectorKinematicsPtr_;

        scalar_t comHeight_;
        bool enableReferenceModification_ = true;

        mutable std::mutex latestReferenceTrajectoriesMutex_;
        std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>> latestRawBasePath_;
        std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>> latestTerrainAwareBasePath_;
        FootPlacementDebugInfo latestFootPlacementDebugInfo_;
        TrajectoryDebugInfo latestTrajectoryDebugInfo_;
        bool hasLatestReferenceTrajectories_ = false;

    // added
    private:
        scalar_t footPlacementEnableAfterTime_ = 0.0;
    // ended
    
    };
} // namespace legged
