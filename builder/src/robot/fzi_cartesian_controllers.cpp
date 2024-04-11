#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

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

void toSpatialPose(const Eigen::Isometry3d& frame, cartesian_controller_base::SpatialPoseConfig& pose)
{
  Eigen::Quaterniond q(frame.linear());

  pose.px = frame.translation().x();
  pose.py = frame.translation().y();
  pose.pz = frame.translation().z();

  pose.qx = q.x();
  pose.qy = q.y();
  pose.qz = q.z();
  pose.qw = q.w();
}

}  // namespace

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(CARTESIAN_PD_GAINS_FRAME_ID, cartesian_pd.header.frame_id);
  pmap.set(CARTESIAN_CONTROLLER_CONFIG, controller_config);
  pmap.set(SPATIAL_POSE_CONFIG_CONFIG, spatial_pose_config);
}

void startForceController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                          const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                          const cartesian_controller_base::CartesianControllerConfig& controller_config,
                          const std::string& tcp_link, const std::string& object_subframe)
{
  // Set identity
  if (object_subframe.empty())
  {
    cartesian_controller_base::SpatialPoseConfig spatial_pose_config;
    spatial_pose_config.px = 0;
    spatial_pose_config.py = 0;
    spatial_pose_config.pz = 0;
    spatial_pose_config.qx = 0;
    spatial_pose_config.qy = 0;
    spatial_pose_config.qz = 0;
    spatial_pose_config.qw = 1.0;

    startForceController(pmap, controller_id, cartesian_pd, controller_config, spatial_pose_config);
    return;
  }

  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  convertCartesianPDGains(cartesian_pd, pd_gains);

  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_PD_GAINS, pd_gains);
  pmap.set(CARTESIAN_PD_GAINS_FRAME_ID, cartesian_pd.header.frame_id);
  pmap.set(CARTESIAN_CONTROLLER_CONFIG, controller_config);

  // Resolve Spatial Pose Config as a callback (post planning)
  SpatialPoseConfigCallback callback =
      [tcp_link, object_subframe](const planning_scene::PlanningScenePtr scene,
                                  cartesian_controller_base::SpatialPoseConfig& spatial_pose_config) {
        if (!scene->knowsFrameTransform(tcp_link) || !scene->knowsFrameTransform(object_subframe))
        {
          ROS_ERROR("tcp_link or object_subframe not known in the PlanningScene");
          return false;
        }

        auto& tcp_frame = scene->getFrameTransform(scene->getCurrentState(), tcp_link);
        auto& object_frame = scene->getFrameTransform(scene->getCurrentState(), object_subframe);

        Eigen::Isometry3d tf = tcp_frame.inverse() * object_frame;

        toSpatialPose(tf, spatial_pose_config);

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
                     const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  startForceController(stage->properties(), controller_id, cartesian_pd, controller_config, spatial_pose_config);
  return stage;
}

moveit::task_constructor::Stage::pointer
startForceController(const std::string& stage_name, const std::string& controller_id,
                     const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                     const cartesian_controller_base::CartesianControllerConfig& controller_config,
                     const std::string& tcp_link, const std::string& object_subframe)

{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  startForceController(stage->properties(), controller_id, cartesian_pd, controller_config, tcp_link, object_subframe);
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
                          const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  auto stage = startForceController(stage_name, controller_id, cartesian_pd, controller_config, spatial_pose_config);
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
                                   const cartesian_controller_base::SpatialPoseConfig& spatial_pose_config)
{
  return [controller_id, cartesian_pd, controller_config, spatial_pose_config](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian Force Controller Start)");

    startForceController(p, controller_id, cartesian_pd, controller_config, spatial_pose_config);
  };
}

StageCallback startForceController(const std::string& controller_id,
                                   const ::mimik_task_msgs::CartesianPDGains& cartesian_pd,
                                   const cartesian_controller_base::CartesianControllerConfig& controller_config,
                                   const std::string& tcp_link, const std::string& object_subframe)
{
  return [controller_id, cartesian_pd, controller_config, tcp_link,
          object_subframe](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (FZI Cartesian forceController Start)");

    startForceController(p, controller_id, cartesian_pd, controller_config, tcp_link, object_subframe);
  };
}
}  // namespace fzi_cartesian_controllers
}  // namespace task_builder
}  // namespace mimik
