#include <mimik/task_execution/robot/move_to_solution.h>
#include <mimik/task_builder/robot/move_to_solution.h>

#include <mimik/task_builder/tool/mimik_pipette_p200.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/predicate_filter.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/GetPlanningScene.h>

#include <ros/ros.h>

namespace mimik {
namespace task_execution {
namespace move_to_solution {

MoveToEndTrajectory::MoveToEndTrajectory(TaskManagerPtr task_manager, const std::string& post_execute_controller_id)

  : task_manager_(task_manager), post_execute_controller_id_(post_execute_controller_id), ControllerBase()
{
  ros::NodeHandle nh;
  client_ = nh.serviceClient<moveit_msgs::GetPlanningScene>("get_planning_scene");
}

bool MoveToEndTrajectory::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                            planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  double max_distance;
  std::string group_name;
  std::string move_to_controller_id;
  mimik_task_msgs::MtcTask pre_stage_msg;

  bool success = true;
  success &=
      task_builder::getPropertyValueReverse(properties, task_builder::move_to_solution::MAX_DISTANCE, max_distance);
  success &= task_builder::getPropertyValueReverse(properties, task_builder::move_to_solution::GROUP_NAME, group_name);

  success &=
      task_builder::getPropertyValueReverse(properties, task_builder::move_to_solution::PRE_STAGE_MSG, pre_stage_msg);

  if (!success)
    return false;

  Parameters params;
  params.planning_scene = planning_scene::PlanningScene::clone(planning_scene);

  auto& joint_trajectory = sub_trajectory.trajectory.joint_trajectory;

  if (joint_trajectory.points.empty())
  {
    ROS_ERROR("MoveToJointEndTrajectory controller solution must contain a non empty trajectory");
    return false;
  }

  if (joint_trajectory.joint_names.size() != joint_trajectory.points.back().positions.size())
  {
    ROS_ERROR_STREAM(joint_trajectory);
    ROS_ERROR("Trajectory names size does not match positions size");
    return false;
  }

  // Fill joint constraint which represents the last waypoint
  std::map<std::string, double> joint_constraint;
  for (std::size_t i = 0; i < joint_trajectory.points.back().positions.size(); ++i)
  {
    joint_constraint.insert({ joint_trajectory.joint_names[i], joint_trajectory.points.back().positions[i] });
  }

  /**
   * Initialize Task
   */
  params.task = std::make_shared<moveit::task_constructor::Task>();
  auto& task = params.task;

  {
    task->stages()->setName("Move to joint");

    task->setRobotModel(params.planning_scene->getRobotModel());
    task->setProperty("group", group_name);
    task->setProperty("eef", "gripper");
  }

  robot_model::RobotModelConstPtr robot_model = task->getRobotModel();

  /**
   * Initialize Solvers
   *
   * TODO expose as a property
   */
  auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();
  joint_interpolation->setMaxVelocityScalingFactor(0.1);
  joint_interpolation->setMaxAccelerationScalingFactor(0.25);

  /**
   * Fixed State
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::FixedState>("fixed state");
    stage->setState(params.planning_scene);

    task->add(std::move(stage));
  }

  /**
   * Pre stage hook
   */
  if (!pre_stage_msg.containers.empty())
  {
    // deserialize

    for (const auto& container_msg : pre_stage_msg.containers)
    {
      if (container_msg.id == container_msg.SERIAL)
      {
        for (const auto& stage_msg : container_msg.stages)
        {
          if (stage_msg.id == stage_msg.MOVE_RELATIVE)
          {
            auto stage =
                std::make_unique<moveit::task_constructor::stages::MoveRelative>(stage_msg.name, joint_interpolation);
            stage->properties().fromMsgs(stage_msg.properties);
            task->add(std::move(stage));
          }

          else if (stage_msg.id == stage_msg.PIPETTE_CMD)
          {
            auto stage = mimik::task_builder::pipette_p200::sendCommand(stage_msg.name, stage_msg.properties);
            task->add(std::move(stage));
          }
          else
          {
            ROS_ERROR("The stage id has not been implemented...");

            return false;
          }
        }
      }
      else
      {
        ROS_ERROR("Only the Serial container has been implemented...");
        return false;
      }
    }
  }

  /**
   * Move to Joint constraint
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveTo>("move to joint constraint", joint_interpolation);

    // Set controller id to the post controller id
    stage->properties().set(task_builder::property_name::CONTROLLER_ID, post_execute_controller_id_);

    stage->setGoal(joint_constraint);
    stage->setGroup(group_name);

    auto applicability_filter =
        std::make_unique<moveit::task_constructor::stages::PredicateFilter>("assert max distance", std::move(stage));
    applicability_filter->setPredicate([max_distance, robot_model](const moveit::task_constructor::SolutionBase& s,
                                                                   std::string& comment) {
      moveit_task_constructor_msgs::Solution solution;

      s.toMsg(solution);

      if (!solution.sub_trajectory.empty() &&
          !solution.sub_trajectory.begin()->trajectory.joint_trajectory.points.empty())
      {
        robot_state::RobotState rs_start(robot_model);

        bool rc = true;

        rc &= moveit::core::robotStateMsgToRobotState(solution.start_scene.robot_state, rs_start);

        if (!rc)
        {
          comment = "cannot create robot start state from scene robot msg";
          ROS_ERROR_STREAM(comment);
          return false;
        }

        robot_state::RobotState rs_end(rs_start);

        rc &= moveit::core::jointTrajPointToRobotState(
            solution.sub_trajectory.begin()->trajectory.joint_trajectory,
            solution.sub_trajectory.begin()->trajectory.joint_trajectory.points.size() - 1, rs_end);

        if (!rc)
        {
          comment = "cannot create robot end state from joint trajectory msg";
          ROS_ERROR_STREAM(comment);
          return false;
        }

        rs_start.printStateInfo();
        rs_end.printStateInfo();

        double distance = rs_start.distance(rs_end);
        ROS_INFO_STREAM("distance = " << distance);

        if (distance > max_distance)
        {
          ROS_ERROR_STREAM("sum of joint distance between start and end trajectory does not respect max distance, "
                           << distance << " > " << max_distance);
          comment = "sum of joint distance between start and end trajectory does not respect max distance";
          return false;
        }
        ROS_INFO_STREAM("sum of joint distance between start and end trajectory: " << distance << " < " << max_distance);
      }
      return true;
    });

    task->add(std::move(applicability_filter));
  }

  // // Plan
  // try
  // {
  //   if (!task->plan(5))
  //   {
  //     ROS_WARN("Plan failed");

  //     ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  //     ros::waitForShutdown();
  //     return false;
  //   }
  // }
  // catch (moveit::task_constructor::InitStageException e)
  // {
  //   ROS_ERROR_STREAM(e);

  //   ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  //   ros::waitForShutdown();
  //   return false;
  // }
  // ros::waitForShutdown();

  any_params = std::move(params);

  return true;
};

bool MoveToEndTrajectory::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  auto& params = std::any_cast<const Parameters&>(any_params);
  return run(params.task, params.planning_scene);
}

bool MoveToEndTrajectory::run(moveit::task_constructor::TaskPtr task, planning_scene::PlanningScenePtr planning_scene)
{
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

  if (client_.call(req, res))
  {
    // add attached collision objects
    // TODO get from service GetPlanningScene with component: ROBOT_STATE_ATTACHED_OBJECTS
    planning_scene->getAttachedCollisionObjectMsgs(res.scene.robot_state.attached_collision_objects);
    planning_scene->setCurrentState(res.scene.robot_state);
  }
  else
  {
    ROS_ERROR("Failed to acquire current PlanningScene");
    return false;
  }

  // Plan
  try
  {
    if (!task->plan(5))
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

  moveit_task_constructor_msgs::Solution solution_msg;
  task->solutions().front()->toMsg(solution_msg);

  // Execute
  std::size_t pool_id = 1;

  task_manager_->setInitialPlanningScene(planning_scene, pool_id);
  task_manager_->addSolution(solution_msg, pool_id);

  planning_scene::PlanningSceneConstPtr dummy_scene;
  if (!task_manager_->executeSolution(pool_id, dummy_scene))
  {
    ROS_ERROR("task manager execution failed inside MoveToJointEndTrajectory controller");
    return false;
  }
  return true;
}

}  // namespace move_to_solution
}  // namespace task_execution
}  // namespace mimik
