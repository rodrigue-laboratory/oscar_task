#pragma once

#include <mimik/task_builder/stage_wrapper.h>
#include <mimik_task_msgs/CartesianPDGains.h>

#include <geometry_msgs/WrenchStamped.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SpatialPoseConfig.h>

#include <moveit/task_constructor/stage.h>

namespace mimik {
namespace task_builder {
namespace fzi_cartesian_controllers {

constexpr char CARTESIAN_PD_GAINS[] = "controller_cartesian_pd_gains";
constexpr char CARTESIAN_PD_GAINS_FRAME_ID[] = "controller_cartesian_pd_gains_frame_id";
constexpr char CARTESIAN_CONTROLLER_CONFIG[] = "controller_config";
constexpr char SPATIAL_POSE_CONFIG_CONFIG[] = "controller_spatial_pose_config";
constexpr char TARGET_WRENCH_CONFIG[] = "controller_target_wrench";

using SpatialPoseConfigCallback =
    std::function<bool(const planning_scene::PlanningScenePtr, cartesian_controller_base::SpatialPoseConfig& config)>;

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config);

void stopForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

void sendWrench(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                const geometry_msgs::WrenchStamped& target_wrench);

void startForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                          const std::string& controller_id, const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config);

void stopForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                         const std::string& controller_id);

void sendWrench(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const geometry_msgs::WrenchStamped& target_wrench);

moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config);
moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const std::string& tcp_link, const std::string& object_subframe = "");

moveit::task_constructor::Stage::pointer stopForceController(const std::string& stage_name,
                                                             const std::string& controller_id);
moveit::task_constructor::Stage::pointer sendWrench(const std::string& stage_name, const std::string& controller_id,
                                                    const geometry_msgs::WrenchStamped& target_wrench);

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config);

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const std::string& tcp_link, const std::string& object_subframe = "");

}  // namespace fzi_cartesian_controllers
}  // namespace task_builder
}  // namespace mimik
