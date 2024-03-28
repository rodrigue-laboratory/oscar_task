#include <mimik_task_space/mtc/fzi_cartesian_controllers.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace {

void convertCartesianPDGains(const mimik_task_space::CartesianPDGains& pd_gains_msg,
                             std::array<cartesian_controller_base::PDGainsConfig, 6>& pd_gains)
{
  pd_gains[0].p = pd_gains_msg.trans_x.p;
  pd_gains[0].d = pd_gains_msg.trans_x.d;
  pd_gains[1].p = pd_gains_msg.trans_y.p;
  pd_gains[1].d = pd_gains_msg.trans_y.d;
  pd_gains[2].p = pd_gains_msg.trans_z.p;
  pd_gains[2].d = pd_gains_msg.trans_z.d;

  pd_gains[3].p = pd_gains_msg.rot_x.p;
  pd_gains[3].d = pd_gains_msg.rot_x.d;
  pd_gains[4].p = pd_gains_msg.rot_y.p;
  pd_gains[4].d = pd_gains_msg.rot_y.d;
  pd_gains[5].p = pd_gains_msg.rot_z.p;
  pd_gains[5].d = pd_gains_msg.rot_z.d;
}
}  // namespace

namespace FillProperty {

void fziCartesianForceControllerStart(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                                      const mimik_task_space::CartesianPDGains& cartesian_pd,
                                      const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                      const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::CARTESIAN_CONTROLLER_CONFIG, controller_config);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::SPATIAL_POSE_CONFIG_CONFIG, spatial_pose_config);
}

void fziCartesianForceControllerStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
}

void fziCartesianForceControllerSendWrench(moveit::task_constructor::PropertyMap& pmap,
                                           const std::string& controller_id,
                                           const geometry_msgs::WrenchStamped& target_wrench)
{
  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::TARGET_WRENCH_CONFIG, target_wrench);
}

}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer
fziCartesianForceControllerStart(const std::string& stage_name, const std::string& controller_id,
                                 const mimik_task_space::CartesianPDGains& cartesian_pd,
                                 const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                 const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::fziCartesianForceControllerStart(stage->properties(), controller_id, cartesian_pd, controller_config,
                                                 spatial_pose_config);
  return stage;
}

moveit::task_constructor::Stage::pointer fziCartesianForceControllerStop(const std::string& stage_name,
                                                                         const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::fziCartesianForceControllerStop(stage->properties(), controller_id);

  return stage;
}

moveit::task_constructor::Stage::pointer
fziCartesianForceControllerSendWrench(const std::string& stage_name, const std::string& controller_id,
                                      const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::fziCartesianForceControllerSendWrench(stage->properties(), controller_id, target_wrench);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

void fziCartesianForceControllerStart(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                                      const std::string& controller_id,
                                      const mimik_task_space::CartesianPDGains& cartesian_pd,
                                      const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                      const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  auto stage = CreateStage::fziCartesianForceControllerStart(stage_name, controller_id, cartesian_pd, controller_config,
                                                             spatial_pose_config);
  container.add(std::move(stage));
}
void fziCartesianForceControllerStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                                     const std::string& controller_id)
{
  auto stage = CreateStage::fziCartesianForceControllerStop(stage_name, controller_id);
  container.add(std::move(stage));
}

void fziCartesianForceControllerSendWrench(moveit::task_constructor::ContainerBase& container,
                                           const std::string& stage_name, const std::string& controller_id,
                                           const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = CreateStage::fziCartesianForceControllerSendWrench(stage_name, controller_id, target_wrench);
  container.add(std::move(stage));
}

}  // namespace Setup

namespace CreateStageCallback {

StageCallback
fziCartesianForceControllerStart(const std::string& controller_id,
                                 const mimik_task_space::CartesianPDGains& cartesian_pd,
                                 const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                 const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  return [controller_id, cartesian_pd, controller_config, spatial_pose_config](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian Controller)");

    FillProperty::fziCartesianForceControllerStart(p, controller_id, cartesian_pd, controller_config,
                                                   spatial_pose_config);
  };
}
}  // namespace CreateStageCallback

}  // namespace mtc
