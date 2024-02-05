#include <mimik_task_space/mtc/controllers.h>
#include <mimik_task_space/mtc/property_helper.h>

// Controller Manager Msgs
#include <controller_manager_msgs/SwitchController.h>
#include <controller_manager_msgs/ListControllers.h>

// Moveit
#include <moveit/planning_scene/planning_scene.h>

// Moveit Benchmark Suite
#include <moveit_benchmark_suite/utils.h>

namespace mtc {

bool fill_controller_parameters(moveit::task_constructor::Task& task,
                                std::vector<ControllerVariant>& controller_variants)
{
  if (task.solutions().empty())
  {
    ROS_WARN_STREAM("Empty solutions for task: " << task.name());
    return false;
  }

  // create action clients
  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> robot_pos_ac;
  robot_pos_ac =
      std::make_shared<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>>(
          MTC_ACTION_SERVER_NAME);

  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> gripper_ac;
  gripper_ac = std::make_shared<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>>(
      GRIPPER_ACTION_SERVER_NAME);

  // introspection needed to populate message
  moveit_task_constructor_msgs::Solution solution_msg;
  task.solutions().front()->toMsg(solution_msg, &task.introspection());

  std::cout << "Sub Solutions" << std::endl;
  std::cout << "-------------" << std::endl;

  std::cout << "task_id = " << solution_msg.task_id << std::endl;

  for (const auto& sub_solution : solution_msg.sub_solution)
  {
    std::cout << "id = " << sub_solution.info.id << std::endl;
    std::cout << "stage_id = " << sub_solution.info.stage_id << std::endl;
  }
  std::cout << "-------------" << std::endl;

  planning_scene::PlanningScene start_scene(task.getRobotModel());
  start_scene.setPlanningSceneMsg(solution_msg.start_scene);

  for (const auto& sub_traj : solution_msg.sub_trajectory)
  {
    const std::string controller_name_property = "controller_name";
    uint32_t id = sub_traj.info.id;
    uint32_t stage_id = sub_traj.info.stage_id;

    std::cout << "==========" << std::endl;
    std::cout << "id: " << id << std::endl;
    std::cout << "stage_id: " << stage_id << std::endl;

    const moveit::task_constructor::Stage* stage = task.stages(stage_id - 1);

    if (!stage)
      continue;

    std::string stage_name = stage->name();
    std::cout << "stage_name: " << stage_name << std::endl;

    std::string controller_name;
    if (!mtc::getPropertyValue<std::string>(*stage, controller_name_property, controller_name))
    {
      continue;
    }

    std::cout << "controller_name: " << controller_name << std::endl;

    // Create full scene for this subtrajectory
    start_scene.setPlanningSceneDiffMsg(sub_traj.scene_diff);

    moveit_msgs::PlanningScene scene_msg;
    start_scene.getPlanningSceneMsg(scene_msg);

    start_scene.clearDiffs();  // remove diff, sub_trajectory is wrt. the start state

    // Fill Controllers Parameters
    if (controller_name.compare(POS_JOINT_TRAJ_CONTROLLER_NAME) == 0)
    {
      RobotPositionControllerParams params;
      params.ac = robot_pos_ac;
      params.stage_name = stage_name;
      params.controller_name = controller_name;
      params.goal.solution.task_id = solution_msg.task_id;
      params.goal.solution.start_scene = scene_msg;
      params.goal.solution.sub_trajectory.push_back(sub_traj);

      controller_variants.push_back(params);
    }
    else if (controller_name.compare(GRIPPER_CONTROLLER_NAME) == 0)
    {
      GripperControllerParams params;
      params.ac = gripper_ac;
      params.controller_name = controller_name;
      params.stage_name = stage_name;

      if (!mtc::getPropertyValue<control_msgs::Robotiq2fGripperCommand>(*stage, "controller_goal", params.goal.command))
        return false;

      controller_variants.push_back(params);
    }
    else
    {
      ROS_ERROR_STREAM("Controller " << controller_name << " is not handeled");
      return false;
    }
  }
  return true;
}

bool execute_task(ros::NodeHandle& nh, const std::vector<ControllerVariant>& controller_variants)
{
  std::string prev_controller_name = "";

  // Clients
  ros::ServiceClient ctrl_switch_service =
      nh.serviceClient<controller_manager_msgs::SwitchController>("/controller_manager/switch_controller");
  ros::ServiceClient ctrl_list_service =
      nh.serviceClient<controller_manager_msgs::ListControllers>("/controller_manager/list_controllers");

  // get current active controllers
  controller_manager_msgs::ListControllers ctrl_list_msg;
  if (!ctrl_list_service.call(ctrl_list_msg))
  {
    ROS_FATAL("Cannot list controllers");
    return false;
  }

  std::set<std::string> ctrl_running_set;
  controller_manager_msgs::SwitchController ctrl_switch_msg;

  for (const auto& ctrl : ctrl_list_msg.response.controller)
  {
    if (ctrl.state.compare("running") == 0)
      ctrl_running_set.insert(ctrl.name);
  }

  // Variant Visitor
  auto print_info = overload{
    // Robot Position Control
    [&](RobotPositionControllerParams& params) {
      //
      std::cout << "stage_name: " << params.stage_name << std::endl;
      std::cout << "controller_name: " << params.controller_name << std::endl;
    },
    // Gripper
    [](GripperControllerParams& params) {
      //
      std::cout << "stage_name: " << params.stage_name << std::endl;
      std::cout << "controller_name: " << params.controller_name << std::endl;
    },
    [](auto) {},
  };

  // Variant Visitor
  auto execute_ctrl = overload{
    // Robot Position Control
    [&](RobotPositionControllerParams& params) {
      std::cout << "waypoints: "
                << params.goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size() << std::endl;

      // start controller if inactive
      if (ctrl_running_set.find(params.controller_name) == ctrl_running_set.end())
      {
        std::cout << "switching controllers..." << std::endl;
        ctrl_switch_msg.request.start_controllers = { params.controller_name };

        if (!prev_controller_name.empty())
          ctrl_switch_msg.request.stop_controllers = { prev_controller_name };
        ctrl_switch_msg.request.strictness = ctrl_switch_msg.request.STRICT;

        if (!ctrl_switch_service.call(ctrl_switch_msg))
        {
          ROS_FATAL("Cannot switch controllers");
          return false;
        }

        for (const auto& run : ctrl_switch_msg.request.stop_controllers)
        {
          ctrl_running_set.erase(run);
        }
        for (const auto& run : ctrl_switch_msg.request.start_controllers)
        {
          ctrl_running_set.insert(run);
        }

        prev_controller_name = params.controller_name;
      }

      std::cout << "waiting for action lib server" << std::endl;
      params.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      params.ac->sendGoal(params.goal);
      params.ac->waitForResult();

      if (params.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(params.ac->getState().toString());
        return false;
      }
      return true;
    },
    // Gripper
    // -------
    [](GripperControllerParams& params) {
      std::cout << "goal:\n" << params.goal << std::endl;
      std::cout << "gap_size = " << params.goal.command.gap_size << std::endl;
      std::cout << "gap_size_offset = " << params.goal.command.gap_size_offset << std::endl;
      std::cout << "speed = " << params.goal.command.speed << std::endl;
      std::cout << "effort_scaling = " << params.goal.command.effort_scaling << std::endl;

      std::cout << "waiting for action lib server" << std::endl;
      params.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      params.ac->sendGoal(params.goal);
      params.ac->waitForResult();

      if (params.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(params.ac->getState().toString());
        return false;
      }

      // Validate position
      auto result = params.ac->getResult();
      std::cout << "result" << std::endl;
      std::cout << "------" << std::endl;
      std::cout << "gap_size     = " << result->gap_size << std::endl;
      std::cout << "effort       = " << result->effort << std::endl;
      std::cout << "reached_goal = " << static_cast<bool>(result->reached_goal) << std::endl;
      std::cout << "stalled      = " << static_cast<bool>(result->stalled) << std::endl;

      // We should detect a grasped object
      if (params.goal.command.gap_size_offset)
      {
        if (!result->stalled)
        {
          ROS_ERROR("Gripper should have detected a grasped object");
          return false;
        }
      }

      // Validate end position
      if (!result->reached_goal)
      {
        double gap_error = params.goal.command.gap_size - result->gap_size;
        ROS_ERROR_STREAM("Target gap size is " << params.goal.command.gap_size << ". Current is " << result->gap_size
                                               << ". Error is " << gap_error << ".");
        return false;
      }

      return true;
    },
    [](auto) {
      ROS_ERROR("Type not know to visitor");
      return false;
    },
  };

  std::size_t ctr = 0;
  for (auto v : controller_variants)
  {
    ++ctr;
    std::cout << "==================" << std::endl;
    std::cout << "Execute controller " << ctr << " (PRESS ENTER)" << std::endl;

    std::visit(print_info, v);
    moveit_benchmark_suite::waitForKeyPress();

    auto success = std::visit(execute_ctrl, v);
    if (!success)
      return false;
  }
  return true;
}

}  // namespace mtc
