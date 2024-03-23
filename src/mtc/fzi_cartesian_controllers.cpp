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

void fziExecuteCartesianForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench)
{
  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::CARTESIAN_CONTROLLER_CONFIG, controller_config);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::SPATIAL_POSE_CONFIG_CONFIG, spatial_pose_config);
  pmap.set(mtc::property_name::fzi_cartesian_controllers::TARGET_WRENCH_CONFIG, target_wrench);
}

void fziStopCartesianForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
}

}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer
fziExecuteCartesianForceController(const std::string& stage_name, const std::string& controller_id,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::fziExecuteCartesianForceController(stage->properties(), controller_id, cartesian_pd, controller_config,
                                                   spatial_pose_config, target_wrench);
  return stage;
}

moveit::task_constructor::Stage::pointer fziStopCartesianForceController(const std::string& stage_name,
                                                                         const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::fziStopCartesianForceController(stage->properties(), controller_id);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

void fziExecuteCartesianForceController(moveit::task_constructor::ContainerBase& container,
                                        const std::string& stage_name, const std::string& controller_id,
                                        const mimik_task_space::CartesianPDGains& cartesian_pd,
                                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                        const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                        const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = CreateStage::fziExecuteCartesianForceController(stage_name, controller_id, cartesian_pd,
                                                               controller_config, spatial_pose_config, target_wrench);
  container.add(std::move(stage));
}

}  // namespace Setup

namespace CreateStageCallback {

StageCallback
fziExecuteCartesianForceController(const std::string& controller_id,
                                   const mimik_task_space::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config,
                                   const geometry_msgs::WrenchStamped& target_wrench)
{
  return [controller_id, cartesian_pd, controller_config, spatial_pose_config,
          target_wrench](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian Controller)");

    FillProperty::fziExecuteCartesianForceController(p, controller_id, cartesian_pd, controller_config,
                                                     spatial_pose_config, target_wrench);
  };
}
}  // namespace CreateStageCallback

}  // namespace mtc
