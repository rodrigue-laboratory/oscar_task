#include <mimik_task_space/controllers/robot/plan_execute_joint_interpolation.h>
#include <mimik_task_space/mtc/post_move_to_joint.h>

#include <mimik_task_space/mtc/property_helper.h>
#include <mimik_task_space/mtc/property_names.h>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/GetPlanningScene.h>

#include <ros/ros.h>

namespace controllers {

MoveToJointEndTrajectory::MoveToJointEndTrajectory(std::shared_ptr<controllers::ExecuteTaskManager> task_manager,
                                                   const std::string& post_execute_controller_id)

  : task_manager_(task_manager), post_execute_controller_id_(post_execute_controller_id), ControllerBase()
{
  ros::NodeHandle nh;
  client_ = nh.serviceClient<moveit_msgs::GetPlanningScene>("get_planning_scene");
}

ExecuteTaskCallback MoveToJointEndTrajectory::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  double max_distance;
  std::string group_name;
  std::string move_to_controller_id;

  bool success = true;

  success &= mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::post_move_to_joint::GROUP_NAME, group_name);
  success &=
      mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::post_move_to_joint::MAX_DISTANCE, max_distance);

  if (!success)
    return nullptr;

  auto& joint_trajectory = solution.sub_trajectory_msg.trajectory.joint_trajectory;

  if (joint_trajectory.points.empty())
  {
    ROS_ERROR("MoveToJointEndTrajectory controller solution must contain a non empty trajectory");
    return nullptr;
  }

  if (joint_trajectory.joint_names.size() != joint_trajectory.points.back().positions.size())
  {
    ROS_ERROR_STREAM(joint_trajectory);
    ROS_ERROR("Trajectory names size does not match positions size");
    return nullptr;
  }

  // Fill joint constraint which represents the last waypoint
  std::map<std::string, double> joint_constraint;
  for (std::size_t i = 0; i < joint_trajectory.points.back().positions.size(); ++i)
  {
    joint_constraint.insert({ joint_trajectory.joint_names[i], joint_trajectory.points.back().positions[i] });
  }

  /**
   * Create Callback
   */
  return [&client = client_,                                          //
          &task_manager = task_manager_,                              //
          &post_execute_controller_id = post_execute_controller_id_,  //
          group_name,                                                 //
          scene_msg = solution.scene_msg,                             //
          joint_constraint](ControllerManager& controller_manager) mutable {
    /// Replace robot state with actual state
    moveit_msgs::GetPlanningScene::Request req;
    moveit_msgs::GetPlanningScene::Response res;

    req.components.components = moveit_msgs::PlanningSceneComponents::ROBOT_STATE;
    // moveit_msgs::PlanningSceneComponents::SCENE_SETTINGS | moveit_msgs::PlanningSceneComponents::ROBOT_STATE |
    // moveit_msgs::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS |
    // moveit_msgs::PlanningSceneComponents::WORLD_OBJECT_NAMES |
    // moveit_msgs::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY | moveit_msgs::PlanningSceneComponents::OCTOMAP |
    // moveit_msgs::PlanningSceneComponents::TRANSFORMS |
    // moveit_msgs::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX |
    // moveit_msgs::PlanningSceneComponents::LINK_PADDING_AND_SCALING |
    // moveit_msgs::PlanningSceneComponents::OBJECT_COLORS;

    if (client.call(req, res))
    {
      scene_msg.robot_state = res.scene.robot_state;
    }
    else
    {
      ROS_ERROR("failed to acquire current PlanningScene");
      return false;
    }

    /**
     * Initialize Task
     */
    moveit::task_constructor::Task t;
    {
      t.stages()->setName("Move to joint");

      t.loadRobotModel();
      t.setProperty("group", group_name);
      t.setProperty("eef", "gripper");
    }

    /**
     * Initialize Solvers
     */
    auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();

    /**
     * Fixed State
     */
    {
      auto stage = std::make_unique<moveit::task_constructor::stages::FixedState>("fixed state");

      planning_scene::PlanningScenePtr scene = std::make_shared<planning_scene::PlanningScene>(t.getRobotModel());
      scene->setPlanningSceneMsg(scene_msg);

      stage->setState(scene);

      t.add(std::move(stage));
    }

    /**
     * Move to Joint constraint
     */
    {
      auto stage =
          std::make_unique<moveit::task_constructor::stages::MoveTo>("move to joint constraint", joint_interpolation);

      // Set controller id to the post controller id
      stage->properties().set(mtc::property_name::CONTROLLER_ID_NAME, post_execute_controller_id);

      stage->setGoal(joint_constraint);
      stage->setGroup(group_name);

      t.add(std::move(stage));
    }

    // Populate Stage ID
    // -----------------
    t.compute_stage_id();

    /**
     * Plan
     */
    try
    {
      if (!t.plan(5))
      {
        ROS_WARN("Plan failed");

        ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
        ros::waitForShutdown();
        return false;
      }
    }
    catch (moveit::task_constructor::InitStageException e)
    {
      ROS_ERROR_STREAM(e);

      ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
      ros::waitForShutdown();
      return false;
    }

    /**
     * Execute
     */
    auto callbacks = task_manager->generateCallbacks(t);

    if (!task_manager->execute(callbacks))
    {
      ROS_ERROR("task manager execution failed inside MoveToJointEndTrajectory controller");
      return false;
    }

    return true;
  };
}

}  // namespace controllers
