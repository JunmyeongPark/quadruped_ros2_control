//
// Created by biao on 3/15/25.
//

#include "ocs2_quadruped_controller/control/CtrlComponent.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <angles/angles.h>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <optional>
#include <ctime>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>
#include <ocs2_quadruped_controller/estimator/FromOdomTopic.h>
#include <ocs2_quadruped_controller/estimator/GroundTruth.h>
#include <ocs2_quadruped_controller/estimator/LinearKalmanFilter.h>

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_legged_robot_ros/visualization/LeggedRobotVisualizer.h>
#include <ocs2_quadruped_controller/control/GaitManager.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedInterface.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedReferenceManager.h>
#include <ocs2_quadruped_controller/perceptive/synchronize/PlanarTerrainReceiver.h>
#include <ocs2_sqp/SqpMpc.h>
#include <ocs2_ros_interfaces/visualization/VisualizationColors.h>

namespace ocs2::legged_robot
{
    namespace
    {
        using position_path_t = PerceptiveLeggedReferenceManager::position_path_t;

        visualization_msgs::msg::Marker makeLineStripMarker(const std_msgs::msg::Header& header,
                                                            const std::string& ns,
                                                            int id,
                                                            const position_path_t& path,
                                                            Color color,
                                                            float alpha,
                                                            double width)
        {
            visualization_msgs::msg::Marker marker;
            marker.header = header;
            marker.ns = ns;
            marker.id = id;
            marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = width;
            const auto rgb = getRGB(color);
            marker.color.r = static_cast<float>(rgb[0]);
            marker.color.g = static_cast<float>(rgb[1]);
            marker.color.b = static_cast<float>(rgb[2]);
            marker.color.a = alpha;
            marker.points.reserve(path.size());

            for (const auto& point : path)
            {
                geometry_msgs::msg::Point pointMsg;
                pointMsg.x = point.x();
                pointMsg.y = point.y();
                pointMsg.z = point.z();
                marker.points.push_back(pointMsg);
            }

            return marker;
        }

        visualization_msgs::msg::Marker makeSphereListMarker(const std_msgs::msg::Header& header,
                                                             const std::string& ns,
                                                             int id,
                                                             const position_path_t& points,
                                                             Color color,
                                                             float alpha,
                                                             double diameter)
        {
            visualization_msgs::msg::Marker marker;
            marker.header = header;
            marker.ns = ns;
            marker.id = id;
            marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = diameter;
            marker.scale.y = diameter;
            marker.scale.z = diameter;
            const auto rgb = getRGB(color);
            marker.color.r = static_cast<float>(rgb[0]);
            marker.color.g = static_cast<float>(rgb[1]);
            marker.color.b = static_cast<float>(rgb[2]);
            marker.color.a = alpha;
            marker.points.reserve(points.size());

            for (const auto& point : points)
            {
                geometry_msgs::msg::Point pointMsg;
                pointMsg.x = point.x();
                pointMsg.y = point.y();
                pointMsg.z = point.z();
                marker.points.push_back(pointMsg);
            }

            return marker;
        }
    }

    CtrlComponent::CtrlComponent(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node,
                                 CtrlInterfaces& ctrl_interfaces) : node_(node), ctrl_interfaces_(ctrl_interfaces)
    {
        node_->declare_parameter("robot_pkg", robot_pkg_);
        node_->declare_parameter("feet", feet_names_);
        node_->declare_parameter("enable_perceptive", enable_perceptive_);
        node_->declare_parameter("enable_perceptive_reference_modification", enable_perceptive_reference_modification_);
        node_->declare_parameter("enable_perceptive_foot_placement_constraint", enable_perceptive_foot_placement_constraint_);
        node_->declare_parameter("enable_perceptive_foot_collision_constraint", enable_perceptive_foot_collision_constraint_);
        node_->declare_parameter("enable_perceptive_body_collision_constraint", enable_perceptive_body_collision_constraint_);
        node_->declare_parameter("perceptive_foot_placement_boundary_margin",
                                 perceptive_foot_placement_boundary_margin_);

        robot_pkg_ = node_->get_parameter("robot_pkg").as_string();
        joint_names_ = node_->get_parameter("joints").as_string_array();
        feet_names_ = node_->get_parameter("feet").as_string_array();
        enable_perceptive_ = node_->get_parameter("enable_perceptive").as_bool();
        enable_perceptive_reference_modification_ =
            node_->get_parameter("enable_perceptive_reference_modification").as_bool();
        enable_perceptive_foot_placement_constraint_ =
            node_->get_parameter("enable_perceptive_foot_placement_constraint").as_bool();
        enable_perceptive_foot_collision_constraint_ =
            node_->get_parameter("enable_perceptive_foot_collision_constraint").as_bool();
        enable_perceptive_body_collision_constraint_ =
            node_->get_parameter("enable_perceptive_body_collision_constraint").as_bool();
        perceptive_foot_placement_boundary_margin_ =
            node_->get_parameter("perceptive_foot_placement_boundary_margin").as_double();


        const std::string package_share_directory = ament_index_cpp::get_package_share_directory(robot_pkg_);
        urdf_file_ = package_share_directory + "/urdf/robot.urdf";
        task_file_ = package_share_directory + "/config/ocs2/task.info";
        reference_file_ = package_share_directory + "/config/ocs2/reference.info";
        gait_file_ = package_share_directory + "/config/ocs2/gait.info";

        loadData::loadCppDataType(task_file_, "legged_robot_interface.verbose", verbose_);
        loadData::loadCppDataType(reference_file_, "comHeight", perceptive_com_height_);

        setupLeggedInterface();
        setupMpc();
        setupMrt();
        initializeDebugCsvLogs();
        initializeMpcWbcCsvLogs();

        CentroidalModelPinocchioMapping pinocchio_mapping(legged_interface_->getCentroidalModelInfo());
        ee_kinematics_ = std::make_unique<PinocchioEndEffectorKinematics>(
            legged_interface_->getPinocchioInterface(), pinocchio_mapping,
            legged_interface_->modelSettings().contactNames3DoF);

        rbd_conversions_ = std::make_unique<CentroidalModelRbdConversions>(legged_interface_->getPinocchioInterface(),
                                                                           legged_interface_->getCentroidalModelInfo());

        // Init visualizer
        visualizer_ = std::make_unique<LeggedRobotVisualizer>(
            legged_interface_->getPinocchioInterface(),
            legged_interface_->getCentroidalModelInfo(),
            *ee_kinematics_,
            node_);

        // Init observation
        observation_.state.setZero(static_cast<long>(legged_interface_->getCentroidalModelInfo().stateDim));
        observation_.input.setZero(
            static_cast<long>(legged_interface_->getCentroidalModelInfo().inputDim));
        observation_.mode = STANCE;
    }

    nav_msgs::msg::Path CtrlComponent::pathFromBasePositions(
        const std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>>& basePositions,
        const rclcpp::Time& stamp) const
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = "odom";
        path.header.stamp = stamp;
        path.poses.reserve(basePositions.size());

        for (const auto& position : basePositions)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = position.x();
            pose.pose.position.y = position.y();
            pose.pose.position.z = position.z();
            pose.pose.orientation.w = 1.0;
            path.poses.push_back(std::move(pose));
        }

        return path;
    }

    // Estimator types: "ground_truth", "linear_kalman", "from_odom_topic"
    void CtrlComponent::setupStateEstimate(const std::string& estimator_type)
    {
        estimator_type_ = estimator_type;
        if (estimator_type == "ground_truth")
        {
            estimator_ = std::make_unique<GroundTruth>(legged_interface_->getCentroidalModelInfo(),
                                                       ctrl_interfaces_,
                                                       node_);
            RCLCPP_INFO(node_->get_logger(), "Using Ground Truth Estimator");
        }
        else if (estimator_type == "linear_kalman")
        {
            estimator_ = std::make_unique<KalmanFilterEstimate>(
                legged_interface_->getPinocchioInterface(),
                legged_interface_->getCentroidalModelInfo(),
                *ee_kinematics_, ctrl_interfaces_,
                node_);
            dynamic_cast<KalmanFilterEstimate&>(*estimator_).loadSettings(task_file_, verbose_);
            if (enable_perceptive_)
            {
                dynamic_cast<KalmanFilterEstimate&>(*estimator_).setTerrainHeightProvider(
                    [this](const scalar_t x, const scalar_t y)
                    {
                        return samplePerceptiveTerrainHeight(x, y);
                    },
                    perceptive_com_height_);
            }
            RCLCPP_INFO(node_->get_logger(), "Using Kalman Filter Estimator");
        }
        else
        {
            estimator_ = std::make_unique<FromOdomTopic>(
                legged_interface_->getCentroidalModelInfo(), ctrl_interfaces_, node_);
            RCLCPP_INFO(node_->get_logger(), "Using Odom Topic Based Estimator");
        }
        observation_.time = 0;
    }

    void CtrlComponent::initializeDebugCsvLogs()
    {
        namespace fs = std::filesystem;

        const char* homeEnv = std::getenv("HOME");
        const fs::path homePath = homeEnv == nullptr ? fs::path("/tmp") : fs::path(homeEnv);
        const fs::path logDir = homePath / "ros2_ws" / "logs" / "ocs2_debug";

        std::error_code ec;
        fs::create_directories(logDir, ec);
        if (ec)
        {
            RCLCPP_WARN(node_->get_logger(), "Failed to create debug log directory '%s': %s",
                        logDir.string().c_str(), ec.message().c_str());
            return;
        }

        const auto wallTime = std::time(nullptr);
        std::tm localTime{};
        localtime_r(&wallTime, &localTime);

        std::ostringstream fileNameBuilder;
        fileNameBuilder << "trajectory_debug_" << std::put_time(&localTime, "%Y%m%d_%H%M%S") << ".csv";

        debugCsvRunPath_ = (logDir / fileNameBuilder.str()).string();
        debugCsvLatestPath_ = (logDir / "latest.csv").string();

        debugCsvRunFile_.open(debugCsvRunPath_, std::ios::out | std::ios::trunc);
        debugCsvLatestFile_.open(debugCsvLatestPath_, std::ios::out | std::ios::trunc);

        if (!debugCsvRunFile_.is_open() || !debugCsvLatestFile_.is_open())
        {
            RCLCPP_WARN(node_->get_logger(), "Failed to open debug CSV logs: run='%s' latest='%s'",
                        debugCsvRunPath_.c_str(), debugCsvLatestPath_.c_str());
            return;
        }

        auto writeHeader = [](std::ofstream& stream)
        {
            stream
                << "wall_time,sim_time,planned_mode,command,meas_base_x,meas_base_y,meas_base_z,"
                << "target_base_raw_x,target_base_raw_y,target_base_raw_z,"
                << "target_base_terrain_x,target_base_terrain_y,target_base_terrain_z,"
                << "opt_base_x,opt_base_y,opt_base_z";

            constexpr std::array<const char*, 4> footLabels = {"FL", "FR", "RL", "RR"};
            for (const auto* footLabel : footLabels)
            {
                stream
                    << "," << footLabel << "_meas_x," << footLabel << "_meas_y," << footLabel << "_meas_z"
                    << "," << footLabel << "_target_raw_x," << footLabel << "_target_raw_y," << footLabel << "_target_raw_z"
                    << "," << footLabel << "_target_terrain_x," << footLabel << "_target_terrain_y," << footLabel << "_target_terrain_z"
                    << "," << footLabel << "_opt_x," << footLabel << "_opt_y," << footLabel << "_opt_z"
                    << "," << footLabel << "_nominal0_x," << footLabel << "_nominal0_y," << footLabel << "_nominal0_z"
                    << "," << footLabel << "_proj0_x," << footLabel << "_proj0_y," << footLabel << "_proj0_z";
            }
            stream << "\n";
            stream.flush();
        };

        writeHeader(debugCsvRunFile_);
        writeHeader(debugCsvLatestFile_);

        RCLCPP_INFO(node_->get_logger(), "Trajectory debug CSV logging enabled: run='%s' latest='%s'",
                    debugCsvRunPath_.c_str(), debugCsvLatestPath_.c_str());
    }

    void CtrlComponent::updateState(const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        // Update State Estimation
        measured_rbd_state_ = estimator_->update(time, period);
        if (enable_perceptive_ && estimator_type_ == "linear_kalman")
        {
            alignPerceptiveBaseHeightToTerrain();
        }
        observation_.time += period.seconds();
        const scalar_t yaw_last = observation_.state(9);
        observation_.state = rbd_conversions_->computeCentroidalStateFromRbdModel(measured_rbd_state_);
        observation_.state(9) = yaw_last + angles::shortest_angular_distance(
            yaw_last, observation_.state(9));
        observation_.mode = estimator_->getMode();

        visualizer_->update(observation_);
        if (enable_perceptive_)
        {
            footPlacementVisualizationPtr_->update(observation_);
            sphereVisualizationPtr_->update(observation_);
            
            // Publish perceptive reference paths if there are subscribers
            publishPerceptiveReferencePaths();
            publishPerceptiveTrajectoryDebugMarkers();
            
            // Debug logging for perceptive foot placement
            logPerceptiveFootPlacementDebug();
            logPerceptiveTrajectoryDebug();
        }

        // Compute target trajectory
        target_manager_->update(observation_);
        // Update the current state of the system
        mpc_mrt_interface_->setCurrentObservation(observation_);
    }

    std::optional<scalar_t> CtrlComponent::samplePerceptiveTerrainHeight(const scalar_t x, const scalar_t y) const
    {
        if (!enable_perceptive_ || legged_interface_ == nullptr)
        {
            return std::nullopt;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return std::nullopt;
        }

        const auto& convexRegionSelectorPtr = perceptiveReferenceManager->getConvexRegionSelectorPtr();
        if (!convexRegionSelectorPtr)
        {
            return std::nullopt;
        }

        return convexRegionSelectorPtr->sampleTerrainHeight(x, y);
    }

    void CtrlComponent::alignPerceptiveBaseHeightToTerrain()
    {
        if (measured_rbd_state_.size() < 6)
        {
            return;
        }

        const scalar_t x = measured_rbd_state_(3);
        const scalar_t y = measured_rbd_state_(4);
        const auto terrainHeight = samplePerceptiveTerrainHeight(x, y);
        if (!terrainHeight.has_value())
        {
            return;
        }

        measured_rbd_state_(5) = *terrainHeight + perceptive_com_height_;
    }

    void CtrlComponent::init()
    {
        if (mpc_running_ == false)
        {
            const TargetTrajectories target_trajectories({observation_.time},
                                                         {observation_.state},
                                                         {observation_.input});

            // Set the first observation and command and wait for optimization to finish
            mpc_mrt_interface_->setCurrentObservation(observation_);
            mpc_mrt_interface_->getReferenceManager().setTargetTrajectories(target_trajectories);
            RCLCPP_INFO(node_->get_logger(), "Waiting for the initial policy ...");
            while (!mpc_mrt_interface_->initialPolicyReceived())
            {
                mpc_mrt_interface_->advanceMpc();
                rclcpp::WallRate(legged_interface_->mpcSettings().mrtDesiredFrequency_).sleep();
            }
            RCLCPP_INFO(node_->get_logger(), "Initial policy has been received.");

            mpc_running_ = true;
        }
    }

    void CtrlComponent::setupLeggedInterface()
    {
        if (enable_perceptive_)
        {
            legged_interface_ = std::make_unique<PerceptiveLeggedInterface>(task_file_, urdf_file_, reference_file_);
            dynamic_cast<PerceptiveLeggedInterface&>(*legged_interface_).setPerceptiveDebugOptions(
                enable_perceptive_reference_modification_,
                enable_perceptive_foot_placement_constraint_,
                enable_perceptive_foot_collision_constraint_,
                enable_perceptive_body_collision_constraint_,
                perceptive_foot_placement_boundary_margin_);
        }
        else
        {
            legged_interface_ = std::make_unique<LeggedInterface>(task_file_, urdf_file_, reference_file_);
        }

        legged_interface_->setupJointNames(joint_names_, feet_names_);
        legged_interface_->setupOptimalControlProblem(task_file_, urdf_file_, reference_file_, verbose_);

        if (enable_perceptive_)
        {
            footPlacementVisualizationPtr_ = std::make_unique<FootPlacementVisualization>(
                *dynamic_cast<PerceptiveLeggedReferenceManager&>(*legged_interface_->getReferenceManagerPtr()).
                getConvexRegionSelectorPtr(),
                legged_interface_->getCentroidalModelInfo().numThreeDofContacts, node_);

            sphereVisualizationPtr_ = std::make_unique<SphereVisualization>(
                legged_interface_->getPinocchioInterface(), legged_interface_->getCentroidalModelInfo(),
                *dynamic_cast<PerceptiveLeggedInterface&>(*legged_interface_).getPinocchioSphereInterfacePtr(), node_);

            rawReferencePathPublisherPtr_ =
                node_->create_publisher<nav_msgs::msg::Path>("/perceptive_reference/raw_base_path", 1);
            terrainAwareReferencePathPublisherPtr_ =
                node_->create_publisher<nav_msgs::msg::Path>("/perceptive_reference/terrain_aware_base_path", 1);
            trajectoryDebugMarkerPublisherPtr_ =
                node_->create_publisher<visualization_msgs::msg::MarkerArray>(
                    "/perceptive_reference/trajectory_debug", 1);
        }
    }

    /**
     * Set up the SQP MPC, Gait Manager and Reference Manager
     */
    void CtrlComponent::setupMpc()
    {
        mpc_ = std::make_shared<SqpMpc>(legged_interface_->mpcSettings(),
                                        legged_interface_->sqpSettings(),
                                        legged_interface_->getOptimalControlProblem(),
                                        legged_interface_->getInitializer());

        // Initialize the reference manager
        const auto gait_manager_ptr = std::make_shared<GaitManager>(
            ctrl_interfaces_,
            legged_interface_->getSwitchedModelReferenceManagerPtr()->
                               getGaitSchedule());
        gait_manager_ptr->init(gait_file_);
        mpc_->getSolverPtr()->addSynchronizedModule(gait_manager_ptr);
        mpc_->getSolverPtr()->setReferenceManager(legged_interface_->getReferenceManagerPtr());

        target_manager_ = std::make_unique<TargetManager>(ctrl_interfaces_,
                                                          node_,
                                                          legged_interface_->getReferenceManagerPtr(),
                                                          task_file_,
                                                          reference_file_);

        if (enable_perceptive_)
        {
            const auto planarTerrainReceiver =
                std::make_shared<PlanarTerrainReceiver>(
                    node_, dynamic_cast<PerceptiveLeggedInterface&>(*legged_interface_).getPlanarTerrainPtr(),
                    dynamic_cast<PerceptiveLeggedInterface&>(*legged_interface_).getSignedDistanceFieldPtr(),
                    dynamic_cast<PerceptiveLeggedInterface&>(*legged_interface_).getTerrainDataMutexPtr(),
                    "/convex_plane_decomposition_ros/planar_terrain", "elevation");
            mpc_->getSolverPtr()->addSynchronizedModule(planarTerrainReceiver);
        }
    }

    void CtrlComponent::setupMrt()
    {
        mpc_mrt_interface_ = std::make_unique<MPC_MRT_Interface>(*mpc_);
        mpc_mrt_interface_->initRollout(&legged_interface_->getRollout());
        mpc_timer_.reset();

        controller_running_ = true;
        mpc_thread_ = std::thread([&]
        {
            while (controller_running_)
            {
                try
                {
                    executeAndSleep(
                        [&]
                        {
                            if (mpc_running_)
                            {
                                mpc_timer_.startTimer();
                                mpc_mrt_interface_->advanceMpc();
                                mpc_timer_.endTimer();
                            }
                        },
                        legged_interface_->mpcSettings().mpcDesiredFrequency_);
                }
                catch (const std::exception& e)
                {
                    controller_running_ = false;
                    RCLCPP_WARN(node_->get_logger(), "[Ocs2 MPC thread] Error : %s", e.what());
                }
            }
        });
        setThreadPriority(legged_interface_->sqpSettings().threadPriority, mpc_thread_);
        RCLCPP_INFO(node_->get_logger(), "MRT initialized. MPC thread started.");
    }

    void CtrlComponent::publishPerceptiveReferencePaths()
    {
        if (!rawReferencePathPublisherPtr_ || !terrainAwareReferencePathPublisherPtr_)
        {
            return;
        }

        if ((rawReferencePathPublisherPtr_->get_subscription_count() == 0 &&
             rawReferencePathPublisherPtr_->get_intra_process_subscription_count() == 0) &&
            (terrainAwareReferencePathPublisherPtr_->get_subscription_count() == 0 &&
             terrainAwareReferencePathPublisherPtr_->get_intra_process_subscription_count() == 0))
        {
            return;
        }

        if (observation_.time - lastReferencePathPublishTime_ < minReferencePathPublishTimeDifference_)
        {
            return;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return;
        }

        std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>> rawBasePath;
        std::vector<vector3_t, Eigen::aligned_allocator<vector3_t>> terrainAwareBasePath;
        if (!perceptiveReferenceManager->getLatestReferencePaths(rawBasePath, terrainAwareBasePath))
        {
            return;
        }

        const auto stamp = node_->now();
        rawReferencePathPublisherPtr_->publish(pathFromBasePositions(rawBasePath, stamp));
        terrainAwareReferencePathPublisherPtr_->publish(pathFromBasePositions(terrainAwareBasePath, stamp));
        lastReferencePathPublishTime_ = observation_.time;
    }

    void CtrlComponent::logPerceptiveFootPlacementDebug()
    {
        if (!enable_perceptive_foot_placement_constraint_)
        {
            return;
        }

        if (observation_.time - lastFootPlacementDebugLogTime_ < minFootPlacementDebugLogTimeDifference_)
        {
            return;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return;
        }

        PerceptiveLeggedReferenceManager::FootPlacementDebugInfo debugInfo;
        if (!perceptiveReferenceManager->getLatestFootPlacementDebugInfo(debugInfo))
        {
            return;
        }

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3);
        oss << "[FootPlacementDebug] t=" << debugInfo.time;
        oss << " contact=[";
        for (size_t i = 0; i < debugInfo.contactFlags.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << static_cast<int>(debugInfo.contactFlags[i]);
        }
        oss << "] active=[";
        for (size_t i = 0; i < debugInfo.footPlacementFlags.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << static_cast<int>(debugInfo.footPlacementFlags[i]);
        }
        oss << "] poly=[";
        for (size_t i = 0; i < debugInfo.polygonVertexCounts.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << debugInfo.polygonVertexCounts[i];
        }
        oss << "] proj_z=[";
        for (size_t i = 0; i < debugInfo.projectionHeights.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << debugInfo.projectionHeights[i];
        }
        oss << "] init_stand_final=[";
        for (size_t i = 0; i < debugInfo.initStandFinalTimes.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << debugInfo.initStandFinalTimes[i];
        }
        oss << "]";

        RCLCPP_INFO(node_->get_logger(), "%s", oss.str().c_str());
        lastFootPlacementDebugLogTime_ = observation_.time;
    }

    void CtrlComponent::publishPerceptiveTrajectoryDebugMarkers()
    {
        if (!trajectoryDebugMarkerPublisherPtr_)
        {
            return;
        }

        if (trajectoryDebugMarkerPublisherPtr_->get_subscription_count() == 0 &&
            trajectoryDebugMarkerPublisherPtr_->get_intra_process_subscription_count() == 0)
        {
            return;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return;
        }

        PerceptiveLeggedReferenceManager::TrajectoryDebugInfo debugInfo;
        if (!perceptiveReferenceManager->getLatestTrajectoryDebugInfo(debugInfo))
        {
            return;
        }

        visualization_msgs::msg::MarkerArray markerArray;
        std_msgs::msg::Header header;
        header.frame_id = "odom";
        header.stamp = node_->now();

        const std::array<Color, 4> footColors = {Color::blue, Color::orange, Color::yellow, Color::purple};

        markerArray.markers.push_back(makeLineStripMarker(
            header, "raw_base_target", 0, debugInfo.rawBasePath, Color::black, 0.9f, 0.02));
        markerArray.markers.push_back(makeLineStripMarker(
            header, "terrain_aware_base_target", 1, debugInfo.terrainAwareBasePath, Color::green, 0.9f, 0.02));

        for (size_t leg = 0; leg < footColors.size(); ++leg)
        {
            const int markerBaseId = static_cast<int>(10 * (leg + 1));
            markerArray.markers.push_back(makeLineStripMarker(
                header, "raw_foot_target", markerBaseId, debugInfo.rawFootTargetPaths[leg], footColors[leg], 0.35f,
                0.012));
            markerArray.markers.push_back(makeLineStripMarker(
                header, "terrain_aware_foot_target", markerBaseId + 1,
                debugInfo.terrainAwareFootTargetPaths[leg], footColors[leg], 0.95f, 0.012));
            markerArray.markers.push_back(makeLineStripMarker(
                header, "projection_target", markerBaseId + 2, debugInfo.projectionPaths[leg], footColors[leg], 0.8f,
                0.01));
            markerArray.markers.push_back(makeSphereListMarker(
                header, "nominal_footholds", markerBaseId + 3, debugInfo.nominalFootholdPaths[leg], footColors[leg],
                0.9f, 0.03));
            markerArray.markers.push_back(makeSphereListMarker(
                header, "projection_points", markerBaseId + 4, debugInfo.projectionPaths[leg], Color::red, 0.85f,
                0.02));
        }

        trajectoryDebugMarkerPublisherPtr_->publish(markerArray);
    }

    void CtrlComponent::logPerceptiveTrajectoryDebug()
    {
        if (observation_.time - lastTrajectoryDebugLogTime_ < minTrajectoryDebugLogTimeDifference_)
        {
            return;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return;
        }

        PerceptiveLeggedReferenceManager::TrajectoryDebugInfo debugInfo;
        if (!perceptiveReferenceManager->getLatestTrajectoryDebugInfo(debugInfo))
        {
            return;
        }

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3);
        oss << "[TargetTrajectoryDebug] t=" << debugInfo.time;
        if (!debugInfo.rawBasePath.empty() && !debugInfo.terrainAwareBasePath.empty())
        {
            const auto& rawBaseEnd = debugInfo.rawBasePath.back();
            const auto& terrainBaseEnd = debugInfo.terrainAwareBasePath.back();
            oss << " base_end_raw=(" << rawBaseEnd.x() << "," << rawBaseEnd.y() << "," << rawBaseEnd.z() << ")";
            oss << " base_end_terrain=(" << terrainBaseEnd.x() << "," << terrainBaseEnd.y() << "," << terrainBaseEnd.z()
                << ")";
        }

        for (size_t leg = 0; leg < feet_names_.size() && leg < debugInfo.rawFootTargetPaths.size(); ++leg)
        {
            if (debugInfo.rawFootTargetPaths[leg].empty() || debugInfo.terrainAwareFootTargetPaths[leg].empty())
            {
                continue;
            }

            const auto& rawEnd = debugInfo.rawFootTargetPaths[leg].back();
            const auto& terrainEnd = debugInfo.terrainAwareFootTargetPaths[leg].back();
            oss << " " << feet_names_[leg] << "_raw=(" << rawEnd.x() << "," << rawEnd.y() << "," << rawEnd.z() << ")";
            oss << " " << feet_names_[leg] << "_terrain=(" << terrainEnd.x() << "," << terrainEnd.y() << ","
                << terrainEnd.z() << ")";

            if (!debugInfo.nominalFootholdPaths[leg].empty())
            {
                const auto& nominal = debugInfo.nominalFootholdPaths[leg].front();
                oss << " " << feet_names_[leg] << "_nominal0=(" << nominal.x() << "," << nominal.y() << ","
                    << nominal.z() << ")";
            }
            if (!debugInfo.projectionPaths[leg].empty())
            {
                const auto& projection = debugInfo.projectionPaths[leg].front();
                oss << " " << feet_names_[leg] << "_proj0=(" << projection.x() << "," << projection.y() << ","
                    << projection.z() << ")";
            }
        }

        RCLCPP_INFO(node_->get_logger(), "%s", oss.str().c_str());
        lastTrajectoryDebugLogTime_ = observation_.time;
    }

    void CtrlComponent::appendOcs2DebugCsv(const vector_t& optimizedState, const vector_t& /*optimizedInput*/,
                                           const size_t plannedMode)
    {
        if (!debugCsvRunFile_.is_open() || !debugCsvLatestFile_.is_open())
        {
            return;
        }

        if (observation_.time - lastDebugCsvLogTime_ < minDebugCsvLogTimeDifference_)
        {
            return;
        }

        auto* perceptiveReferenceManager = dynamic_cast<PerceptiveLeggedReferenceManager*>(
            legged_interface_->getReferenceManagerPtr().get());
        if (perceptiveReferenceManager == nullptr)
        {
            return;
        }

        PerceptiveLeggedReferenceManager::TrajectoryDebugInfo debugInfo;
        if (!perceptiveReferenceManager->getLatestTrajectoryDebugInfo(debugInfo))
        {
            return;
        }

        const auto measuredBasePose = centroidal_model::getBasePose(observation_.state,
                                                                    legged_interface_->getCentroidalModelInfo());
        const auto optimizedBasePose = centroidal_model::getBasePose(optimizedState,
                                                                     legged_interface_->getCentroidalModelInfo());
        ee_kinematics_->setPinocchioInterface(legged_interface_->getPinocchioInterface());
        const auto measuredFootPositions = ee_kinematics_->getPosition(observation_.state);
        ee_kinematics_->setPinocchioInterface(legged_interface_->getPinocchioInterface());
        const auto optimizedFootPositions = ee_kinematics_->getPosition(optimizedState);

        const auto wallTime = std::time(nullptr);

        auto writeRow = [&](std::ofstream& stream)
        {
            stream << wallTime
                   << "," << std::fixed << std::setprecision(6) << observation_.time
                   << "," << plannedMode
                   << "," << ctrl_interfaces_.control_inputs_.command
                   << "," << measuredBasePose(0) << "," << measuredBasePose(1) << "," << measuredBasePose(2);

            if (!debugInfo.rawBasePath.empty())
            {
                const auto& rawBaseEnd = debugInfo.rawBasePath.back();
                stream << "," << rawBaseEnd.x() << "," << rawBaseEnd.y() << "," << rawBaseEnd.z();
            }
            else
            {
                stream << ",,,";
            }

            if (!debugInfo.terrainAwareBasePath.empty())
            {
                const auto& terrainBaseEnd = debugInfo.terrainAwareBasePath.back();
                stream << "," << terrainBaseEnd.x() << "," << terrainBaseEnd.y() << "," << terrainBaseEnd.z();
            }
            else
            {
                stream << ",,,";
            }

            stream << "," << optimizedBasePose(0) << "," << optimizedBasePose(1) << "," << optimizedBasePose(2);

            for (size_t leg = 0; leg < feet_names_.size(); ++leg)
            {
                const auto& measuredFoot = measuredFootPositions[leg];
                const auto& optimizedFoot = optimizedFootPositions[leg];

                stream << "," << measuredFoot.x() << "," << measuredFoot.y() << "," << measuredFoot.z();

                if (!debugInfo.rawFootTargetPaths[leg].empty())
                {
                    const auto& rawFootEnd = debugInfo.rawFootTargetPaths[leg].back();
                    stream << "," << rawFootEnd.x() << "," << rawFootEnd.y() << "," << rawFootEnd.z();
                }
                else
                {
                    stream << ",,,";
                }

                if (!debugInfo.terrainAwareFootTargetPaths[leg].empty())
                {
                    const auto& terrainFootEnd = debugInfo.terrainAwareFootTargetPaths[leg].back();
                    stream << "," << terrainFootEnd.x() << "," << terrainFootEnd.y() << "," << terrainFootEnd.z();
                }
                else
                {
                    stream << ",,,";
                }

                stream << "," << optimizedFoot.x() << "," << optimizedFoot.y() << "," << optimizedFoot.z();

                if (!debugInfo.nominalFootholdPaths[leg].empty())
                {
                    const auto& nominal = debugInfo.nominalFootholdPaths[leg].front();
                    stream << "," << nominal.x() << "," << nominal.y() << "," << nominal.z();
                }
                else
                {
                    stream << ",,,";
                }

                if (!debugInfo.projectionPaths[leg].empty())
                {
                    const auto& projection = debugInfo.projectionPaths[leg].front();
                    stream << "," << projection.x() << "," << projection.y() << "," << projection.z();
                }
                else
                {
                    stream << ",,,";
                }
            }

            stream << "\n";
            stream.flush();
        };

        writeRow(debugCsvRunFile_);
        writeRow(debugCsvLatestFile_);
        lastDebugCsvLogTime_ = observation_.time;
    }

    void CtrlComponent::initializeMpcWbcCsvLogs()
    {
        namespace fs = std::filesystem;

        const char* homeEnv = std::getenv("HOME");
        const fs::path homePath = homeEnv == nullptr ? fs::path("/tmp") : fs::path(homeEnv);
        const fs::path logDir = homePath / "ros2_ws" / "logs" / "ocs2_debug";

        std::error_code ec;
        fs::create_directories(logDir, ec);
        if (ec)
        {
            RCLCPP_WARN(node_->get_logger(), "Failed to create mpc_wbc log directory: %s", ec.message().c_str());
            return;
        }

        const auto wallTime = std::time(nullptr);
        std::tm localTime{};
        localtime_r(&wallTime, &localTime);

        std::ostringstream fileNameBuilder;
        fileNameBuilder << "mpc_wbc_debug_" << std::put_time(&localTime, "%Y%m%d_%H%M%S") << ".csv";

        mpcWbcCsvRunPath_ = (logDir / fileNameBuilder.str()).string();
        mpcWbcCsvLatestPath_ = (logDir / "mpc_wbc_latest.csv").string();

        mpcWbcCsvRunFile_.open(mpcWbcCsvRunPath_, std::ios::out | std::ios::trunc);
        mpcWbcCsvLatestFile_.open(mpcWbcCsvLatestPath_, std::ios::out | std::ios::trunc);

        if (!mpcWbcCsvRunFile_.is_open() || !mpcWbcCsvLatestFile_.is_open())
        {
            RCLCPP_WARN(node_->get_logger(), "Failed to open mpc_wbc CSV logs: run='%s'",
                        mpcWbcCsvRunPath_.c_str());
            return;
        }

        const size_t stateDim = legged_interface_->getCentroidalModelInfo().stateDim;
        const size_t inputDim = legged_interface_->getCentroidalModelInfo().inputDim;

        auto writeHeader = [&](std::ofstream& stream)
        {
            stream << "sim_time,planned_mode";
            for (size_t i = 0; i < stateDim; ++i)
                stream << ",opt_state_" << i;
            for (size_t i = 0; i < inputDim; ++i)
                stream << ",opt_input_" << i;
            constexpr std::array<const char*, 12> jointLabels = {
                "FL_hip", "FL_thigh", "FL_calf",
                "FR_hip", "FR_thigh", "FR_calf",
                "RL_hip", "RL_thigh", "RL_calf",
                "RR_hip", "RR_thigh", "RR_calf"
            };
            for (const auto* lbl : jointLabels)
                stream << ",wbc_torque_" << lbl;
            for (const auto* lbl : jointLabels)
                stream << ",pos_des_" << lbl;
            for (const auto* lbl : jointLabels)
                stream << ",vel_des_" << lbl;
            for (const auto* lbl : jointLabels)
                stream << ",meas_pos_" << lbl;
            for (const auto* lbl : jointLabels)
                stream << ",meas_vel_" << lbl;
            stream << ",kp,kd\n";
            stream.flush();
        };

        writeHeader(mpcWbcCsvRunFile_);
        writeHeader(mpcWbcCsvLatestFile_);

        RCLCPP_INFO(node_->get_logger(), "MPC/WBC debug CSV logging enabled: run='%s'",
                    mpcWbcCsvRunPath_.c_str());
    }

    void CtrlComponent::appendMpcWbcDebugCsv(const vector_t& optimizedState, const vector_t& optimizedInput,
                                              const vector_t& torque, const vector_t& pos_des,
                                              const vector_t& vel_des, const double kp, const double kd,
                                              const size_t plannedMode)
    {
        if (!mpcWbcCsvRunFile_.is_open() || !mpcWbcCsvLatestFile_.is_open())
        {
            return;
        }

        auto writeRow = [&](std::ofstream& stream)
        {
            stream << std::fixed << std::setprecision(6) << observation_.time
                   << "," << plannedMode;

            for (int i = 0; i < optimizedState.size(); ++i)
                stream << "," << optimizedState(i);
            for (int i = 0; i < optimizedInput.size(); ++i)
                stream << "," << optimizedInput(i);
            for (int i = 0; i < 12; ++i)
                stream << "," << (i < torque.size() ? torque(i) : 0.0);
            for (int i = 0; i < 12; ++i)
                stream << "," << (i < pos_des.size() ? pos_des(i) : 0.0);
            for (int i = 0; i < 12; ++i)
                stream << "," << (i < vel_des.size() ? vel_des(i) : 0.0);
            for (int i = 0; i < 12; ++i)
            {
                const double v = i < static_cast<int>(ctrl_interfaces_.joint_position_state_interface_.size())
                    ? ctrl_interfaces_.joint_position_state_interface_[i].get().get_optional().value_or(0.0)
                    : 0.0;
                stream << "," << v;
            }
            for (int i = 0; i < 12; ++i)
            {
                const double v = i < static_cast<int>(ctrl_interfaces_.joint_velocity_state_interface_.size())
                    ? ctrl_interfaces_.joint_velocity_state_interface_[i].get().get_optional().value_or(0.0)
                    : 0.0;
                stream << "," << v;
            }
            stream << "," << kp << "," << kd << "\n";
            stream.flush();
        };

        writeRow(mpcWbcCsvRunFile_);
        writeRow(mpcWbcCsvLatestFile_);
    }
}
