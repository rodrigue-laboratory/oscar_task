#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

// #include <eigen_conversions/eigen_msg.h>

#include <tf2_eigen/tf2_eigen.h>

namespace mimik {
namespace task_builder {
namespace fzi_cartesian_controllers {

namespace {

void convertCartesianPDGains(const ::mimik_task_msgs::CartesianPDGains& pd_gains_msg,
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

StateFeedbackTopics fillStateFeedbackTopics(const std::string& controller_name)
{
  StateFeedbackTopics fillStateFeedbackTopics(const std::string& controller_name);
  StateFeedbackTopics topics;
  topics.pose = "/" + std::string(controller_name) + "/current_pose";
  topics.twist = "/" + controller_name + "/current_twist";
  topics.sensor_wrench = "/" + controller_name + "/current_sensor_wrench";

  return topics;
}

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const std::string& offset_base_name, const std::string& base_link,
                          const std::string& eef_link, const std::string& eef_offset_name,
                          const Eigen::Isometry3d& offset_base, const Eigen::Isometry3d& eef_offset)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);

  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);
  pmap.set(CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(CARTESIAN_CONTROLLER_CONFIG, controller_config);

  geometry_msgs::Pose offset_base_msg = tf2::toMsg(offset_base);
  geometry_msgs::Pose eef_offset_msg = tf2::toMsg(eef_offset);
  pmap.set(KINEMATIC_CHAIN_OFFSET_BASE, offset_base_msg);
  pmap.set(KINEMATIC_CHAIN_EEF_OFFSET, eef_offset_msg);
  pmap.set(KINEMATIC_CHAIN_OFFSET_BASE_NAME, offset_base_name);
  pmap.set(KINEMATIC_CHAIN_BASE_LINK, base_link);
  pmap.set(KINEMATIC_CHAIN_EEF_LINK, eef_link);
  pmap.set(KINEMATIC_CHAIN_EEF_OFFSET_NAME, eef_offset_name);
}

void stopForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
}

void sendWrench(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                const geometry_msgs::WrenchStamped& target_wrench)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(TARGET_WRENCH_CONFIG, target_wrench);
}

moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const std::string& offset_base_name, const std::string& base_link, const std::string& eef_link,
                     const std::string& eef_offset_name, const Eigen::Isometry3d& offset_base,
                     const Eigen::Isometry3d& eef_offset)

{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  startForceController(stage->properties(), controller_id, cartesian_pd, controller_config, offset_base_name, base_link,
                       eef_link, eef_offset_name, offset_base, eef_offset);
  return stage;
}

moveit::task_constructor::Stage::pointer stopForceController(const std::string& stage_name,
                                                             const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  stopForceController(stage->properties(), controller_id);

  return stage;
}

moveit::task_constructor::Stage::pointer sendWrench(const std::string& stage_name, const std::string& controller_id,
                                                    const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  sendWrench(stage->properties(), controller_id, target_wrench);

  return stage;
}

void startForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                          const std::string& controller_id, const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const std::string& offset_base_name, const std::string& base_link,
                          const std::string& eef_link, const std::string& eef_offset_name,
                          const Eigen::Isometry3d& offset_base, const Eigen::Isometry3d& eef_offset)

{
  auto stage = startForceController(stage_name, controller_id, cartesian_pd, controller_config, offset_base_name,
                                    base_link, eef_link, eef_offset_name, offset_base, eef_offset);

  container.add(std::move(stage));
}
void stopForceController(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                         const std::string& controller_id)
{
  auto stage = stopForceController(stage_name, controller_id);
  container.add(std::move(stage));
}

void sendWrench(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const geometry_msgs::WrenchStamped& target_wrench)
{
  auto stage = sendWrench(stage_name, controller_id, target_wrench);
  container.add(std::move(stage));
}

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const std::string& offset_base_name, const std::string& base_link,
                                   const std::string& eef_link, const std::string& eef_offset_name,
                                   const Eigen::Isometry3d& offset_base, const Eigen::Isometry3d& eef_offset)
{
  return [controller_id, cartesian_pd, controller_config, offset_base_name, base_link, eef_link, eef_offset_name,
          offset_base, eef_offset](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian forceController Start)");

    startForceController(p, controller_id, cartesian_pd, controller_config, offset_base_name, base_link, eef_link,
                         eef_offset_name, offset_base, eef_offset);
  };
}
}  // namespace fzi_cartesian_controllers
}  // namespace task_builder
}  // namespace mimik
