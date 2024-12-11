#pragma once

#include <mimik/task_builder/stage_wrapper.h>
#include <mimik_task_msgs/CartesianPDGains.h>

#include <geometry_msgs/WrenchStamped.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SetKinematicChainOffsetsRequest.h>

#include <moveit/task_constructor/stage.h>

namespace mimik {
namespace task_builder {
namespace fzi_cartesian_controllers {

constexpr char CARTESIAN_PD_GAINS[] = "controller_cartesian_pd_gains";
constexpr char CARTESIAN_CONTROLLER_CONFIG[] = "controller_config";
constexpr char SET_KINEMATIC_CHAIN_OFFSETS_REQUEST[] = "controller_kinematic_chain_offset_request";
constexpr char TARGET_WRENCH_CONFIG[] = "controller_target_wrench";

using SetKinematicChainOffsetsCallback =
    std::function<bool(const planning_scene::PlanningSceneConstPtr,
                       cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets)>;

struct StateFeedbackTopics
{
  std::string pose;
  std::string twist;
  std::string sensor_wrench;
};

StateFeedbackTopics fillStateFeedbackTopics(const std::string& controller_name);

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets);

void stopForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

void sendWrench(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                const geometry_msgs::WrenchStamped& target_wrench);

void startForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                          const std::string& controller_id, const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets);

void stopForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                         const std::string& controller_id);

void sendWrench(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const geometry_msgs::WrenchStamped& target_wrench);

moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets);
moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const std::string& offset_base_name, const std::string& base_link, const std::string& eef_link,
                     const std::string& eef_offset_name,
                     const Eigen::Isometry3d& offset_base = Eigen::Isometry3d::Identity(),
                     const Eigen::Isometry3d& eef_offset = Eigen::Isometry3d::Identity()

);

moveit::task_constructor::Stage::pointer stopForceController(const std::string& stage_name,
                                                             const std::string& controller_id);
moveit::task_constructor::Stage::pointer sendWrench(const std::string& stage_name, const std::string& controller_id,
                                                    const geometry_msgs::WrenchStamped& target_wrench);

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets);

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const std::string& offset_base_name, const std::string& base_link,
                                   const std::string& eef_link, const std::string& eef_offset_name,
                                   const Eigen::Isometry3d& offset_base = Eigen::Isometry3d::Identity(),
                                   const Eigen::Isometry3d& eef_offset = Eigen::Isometry3d::Identity()

);

}  // namespace fzi_cartesian_controllers
}  // namespace task_builder
}  // namespace mimik
