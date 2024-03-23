#ifndef MTC_FZI_CARTESIAN_CONTROLLERS_H_
#define MTC_FZI_CARTESIAN_CONTROLLERS_H_

#include <geometry_msgs/WrenchStamped.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SpatialPoseConfig.h>

#include <mimik_task_space/mtc/utils.h>
#include <mimik_task_space/CartesianPDGains.h>

#include <moveit/task_constructor/stage.h>

namespace mtc {

namespace property_name {
namespace fzi_cartesian_controllers {

constexpr char CARTESIAN_PD_GAINS[] = "controller_cartesian_pd_gains";
constexpr char CARTESIAN_CONTROLLER_CONFIG[] = "controller_config";
constexpr char SPATIAL_POSE_CONFIG_CONFIG[] = "controller_spatial_pose_config";
constexpr char TARGET_WRENCH_CONFIG[] = "controller_target_wrench";

}  // namespace fzi_cartesian_controllers

}  // namespace property_name

namespace FillProperty {

void fziExecuteCartesianForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench);

}

namespace CreateStage {

moveit::task_constructor::Stage::pointer
fziExecuteCartesianForceController(const std::string& stage_name, const std::string& controller_id,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench);

moveit::task_constructor::Stage::pointer fziStopCartesianForceController(const std::string& stage_name,
                                                                         const std::string& controller_id);
}  // namespace CreateStage

namespace Setup {

void fziExecuteCartesianForceController(moveit::task_constructor::ContainerBase& container,
                                        const std::string& stage_name, const std::string& controller_id,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench);

}  // namespace Setup

namespace CreateStageCallback {

StageCallback
fziExecuteCartesianForceController(const std::string& controller_id,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench);

}

}  // namespace mtc
#endif  // MTC_FZI_CARTESIAN_CONTROLLERS_H_
