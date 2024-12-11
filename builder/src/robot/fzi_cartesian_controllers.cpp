#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

#include <eigen_conversions/eigen_msg.h>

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
                          const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets)
{
  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(CARTESIAN_CONTROLLER_CONFIG, controller_config);
  pmap.set(SET_KINEMATIC_CHAIN_OFFSETS_REQUEST, chain_offsets);
}

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const std::string& offset_base_name, const std::string& base_link,
                          const std::string& eef_link, const std::string& eef_offset_name,
                          const Eigen::Isometry3d& offset_base, const Eigen::Isometry3d& eef_offset)

{
  // Set identity
  if (offset_base_name.empty() && eef_offset_name.empty())
  {
    cartesian_controller_base::SetKinematicChainOffsetsRequest chain_offsets;

    startForceController(pmap, controller_id, cartesian_pd, controller_config, chain_offsets);
    return;
  }

  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(CARTESIAN_CONTROLLER_CONFIG, controller_config);

  // Resolve kinematic chain offsets as a callback (post planning)
  SetKinematicChainOffsetsCallback callback =
      [offset_base_name, base_link, eef_link, eef_offset_name, offset_base,
       eef_offset](const planning_scene::PlanningSceneConstPtr scene,
                   cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets) {
        // Fill pre chain segment
        if (!offset_base_name.empty())
        {
          if (!scene->knowsFrameTransform(base_link))
          {
            ROS_ERROR("base_link not known in the PlanningScene");
            return false;
          }
          if (!scene->knowsFrameTransform(offset_base_name))
          {
            ROS_ERROR("new_base_link not known in the PlanningScene");
            return false;
          }

          ROS_WARN_STREAM("base_link = " << base_link);
          ROS_WARN_STREAM("new_base_link = " << offset_base_name);

          auto& global_to_base = scene->getFrameTransform(base_link);
          auto& global_to_new_base = scene->getFrameTransform(offset_base_name) * offset_base;
          auto new_base_to_base = global_to_new_base.inverse() * global_to_base;
          // auto new_base_to_base = global_to_root.inverse() * global_to_new_base;
          // new_base_to_root = new_base_to_root.inverse();

          // Update request
          chain_offsets.pre_robot_chain_offset.header.frame_id = "new base";
          tf::poseEigenToMsg(new_base_to_base, chain_offsets.pre_robot_chain_offset.pose);
        }

        // Fill post chain segment
        if (!eef_offset_name.empty())
        {
          if (!scene->knowsFrameTransform(eef_link) || !scene->knowsFrameTransform(eef_offset_name))
          {
            ROS_ERROR("eef_link or eef_offset not known in the PlanningScene");
            return false;
          }

          auto& global_to_eef = scene->getFrameTransform(eef_link);
          auto& global_to_eef_offset = scene->getFrameTransform(eef_offset_name) * eef_offset;

          auto eef_to_eef_offset = global_to_eef.inverse() * global_to_eef_offset;

          // Update request
          chain_offsets.post_robot_chain_offset.header.frame_id = eef_offset_name;
          tf::poseEigenToMsg(eef_to_eef_offset, chain_offsets.post_robot_chain_offset.pose);
        }

        return true;
      };

  pmap.set(property_name::CONTROLLER_CALLBACK, callback);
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
                     const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  startForceController(stage->properties(), controller_id, cartesian_pd, controller_config, chain_offsets);
  return stage;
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
                          const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets)
{
  auto stage = startForceController(stage_name, controller_id, cartesian_pd, controller_config, chain_offsets);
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
                                   const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets)
{
  return [controller_id, cartesian_pd, controller_config, chain_offsets](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian Force Controller Start)");

    startForceController(p, controller_id, cartesian_pd, controller_config, chain_offsets);
  };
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
