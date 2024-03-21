#ifndef FZI_CARTESIAN_CONTROLLERS_H_
#define FZI_CARTESIAN_CONTROLLERS_H_

#include <geometry_msgs/WrenchStamped.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SpatialPoseConfig.h>

#include <mimik_task_space/mtc/utils.h>
#include <mimik_task_space/CartesianPDGains.h>

#include <moveit/task_constructor/stage.h>

namespace mtc {

namespace FillProperty {

void fziExecuteCartesianForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_name,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench);

}

namespace CreateStage {

moveit::task_constructor::Stage::pointer
fziExecuteCartesianForceController(const std::string& stage_name, const std::string& controller_name,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench);

}

namespace Setup {

void fziExecuteCartesianForceController(moveit::task_constructor::ContainerBase& container,
                                        const std::string& stage_name, const std::string& controller_name,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench);

}  // namespace Setup

namespace CreateStageCallback {

StageCallback
fziExecuteCartesianForceController(const std::string& controller_name,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench);

}

}  // namespace mtc
#endif  // FZI_CARTESIAN_CONTROLLERS_H_
