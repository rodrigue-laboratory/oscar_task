#include <mimik/task_execution/task_manager.h>

#include <mimik/task_builder/property_names.h>
#include <mimik/task_builder/property_helper.h>

#include <moveit/planning_scene/planning_scene.h>

#include <std_msgs/Duration.h>

#include <thread>

namespace mimik {
namespace task_execution {

// merge subtrajectories and fix timestamp
moveit_task_constructor_msgs::SubTrajectory
mergeSubTrajectories(const std::vector<moveit_task_constructor_msgs::SubTrajectory>& sub_trajectories)
{
  moveit_task_constructor_msgs::SubTrajectory sub_trajectory;
  if (sub_trajectories.empty())
  {
    ROS_WARN("trying to merge empty sub trajectories");
    return sub_trajectory;
  }

  sub_trajectory = sub_trajectories[0];
  auto previous_end_time = sub_trajectories[0].trajectory.joint_trajectory.points.back().time_from_start;

  for (std::size_t i = 1; i < sub_trajectories.size(); ++i)
  {
    auto current_time = previous_end_time;
    auto& add_subtrajectory = sub_trajectories[i];

    if (add_subtrajectory.trajectory.joint_trajectory.points.size() <= 1)
      continue;

    for (std::size_t j = 1; j < add_subtrajectory.trajectory.joint_trajectory.points.size(); ++j)
    {
      auto point = add_subtrajectory.trajectory.joint_trajectory.points[j];

      current_time = previous_end_time + point.time_from_start;
      point.time_from_start = current_time;

      sub_trajectory.trajectory.joint_trajectory.points.emplace_back(point);
    }

    previous_end_time = current_time;
  }
  return sub_trajectory;
}

TaskManager::TaskManager()
{
  ros::NodeHandle nh;

  controller_manager_ = std::make_shared<ControllerManager>(nh);

  if (controller_manager_->init())
    initialized_ = true;
};

void TaskManager::addController(const std::string& id, ControllerBasePtr controller)
{
  auto pair = controller_map_.insert_or_assign(id, controller);

  if (!pair.second)
    ROS_WARN("Previous callback was overwritten");
}

void TaskManager::addSolution(const moveit_task_constructor_msgs::Solution& solution)
{
  for (const auto& sub_trajectory : solution.sub_trajectory)
    addSubTrajectory(sub_trajectory);
}

void TaskManager::addSubTrajectory(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory)
{
  {
    std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queue_);
    sub_trajectory_queue_.push(&sub_trajectory);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_scene_msg_queue_);
    scene_msg_queue_.push(&sub_trajectory.scene_diff);
  }
}

void TaskManager::setInitialPlanningScene(planning_scene::PlanningScenePtr planning_scene)
{
  initial_scene_ = planning_scene;
}

void TaskManager::setInitialPlanningScene(const moveit_msgs::PlanningScene& planning_scene,
                                          const moveit::core::RobotModelConstPtr& robot_model)
{
  initial_scene_ = std::make_shared<planning_scene::PlanningScene>(robot_model);
  initial_scene_->setPlanningSceneMsg(planning_scene);
}

bool TaskManager::isSceneQueueEmpty()
{
  std::lock_guard<std::mutex> lock(mutex_scene_queue_);
  return scene_queue_.empty();
}

bool TaskManager::isSceneMsgQueueEmpty()
{
  std::lock_guard<std::mutex> lock(mutex_scene_msg_queue_);
  return scene_msg_queue_.empty();
}

bool TaskManager::isSubTrajectoryQueueEmpty()
{
  std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queue_);
  return sub_trajectory_queue_.empty();
}

bool TaskManager::isExecuteParamsQueueEmpty()
{
  std::lock_guard<std::mutex> lock(mutex_execute_params_queue_);
  return execute_params_queue_.empty();
}

bool TaskManager::executeSolution()
{
  if (!initial_scene_)
  {
    ROS_ERROR("Not initial PlanningScene supplied, must call setInitialPlanningScene");
    return false;
  }

  /**
   *  Compute subsequent PlanningScenes
   */
  run_scene_worker_ = true;
  std::thread scene_worker{ [&]() {
    planning_scene::PlanningSceneConstPtr prev_scene_ptr = initial_scene_;

    while (run_scene_worker_)
    {
      while (!isSceneMsgQueueEmpty() && run_scene_worker_)
      {
        const moveit_msgs::PlanningScene* scene_msg_ptr;
        {
          std::lock_guard<std::mutex> lock(mutex_scene_msg_queue_);
          scene_msg_ptr = scene_msg_queue_.front();
          scene_msg_queue_.pop();
        }

        if (!scene_msg_ptr)
        {
          ROS_ERROR("Internal error: Got invalid pointer from scene msg queue");
          return false;
        }

        // Create subsequent PlanningScene object
        auto next_scene_ptr = planning_scene::PlanningScene::clone(prev_scene_ptr);
        next_scene_ptr->setPlanningSceneDiffMsg(*scene_msg_ptr);

        // Update previous scene with the next one
        prev_scene_ptr = next_scene_ptr;

        // Store next PlanningScene object
        {
          std::lock_guard<std::mutex> lock(mutex_scene_queue_);
          scene_queue_.push(next_scene_ptr);
        }
      }
      if (!run_scene_worker_)
        break;

      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  }

  };

  /**
   *  Merge successive sub trajectories wrt. controller ids
   */
  std::vector<moveit_task_constructor_msgs::SubTrajectory> merge_subtrajectories;
  planning_scene::PlanningSceneConstPtr merge_scene;
  ControllerBasePtr merge_controller;

  run_trajectory_merger_worker_ = true;
  std::string merge_controller_id = "joint_position_controller";
  std::string previous_controller_id = "";
  bool queue_is_empty = false;
  bool send_current_trajectory;

  std::thread trajectory_merger_worker{ [&]() {
    while (run_trajectory_merger_worker_)
    {
      while (!isSubTrajectoryQueueEmpty() && !isSceneQueueEmpty() && run_trajectory_merger_worker_)
      {
        // Retrieve SubTrajectory and PlanningScene from queue
        planning_scene::PlanningSceneConstPtr scene_ptr;
        const moveit_task_constructor_msgs::SubTrajectory* sub_trajectory_ptr;
        {
          std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queue_);
          sub_trajectory_ptr = sub_trajectory_queue_.front();
          sub_trajectory_queue_.pop();

          queue_is_empty = sub_trajectory_queue_.empty();
        }
        {
          std::lock_guard<std::mutex> lock(mutex_scene_queue_);
          scene_ptr = scene_queue_.front();
          scene_queue_.pop();
        }

        // Get the controller ID
        auto& properties = sub_trajectory_ptr->info.properties;

        std::string controller_id;
        task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_ID, controller_id);

        if (controller_id.empty())
          continue;

        auto it = controller_map_.find(controller_id);
        if (it == controller_map_.end())
        {
          ROS_ERROR_STREAM("Cannot find " << controller_id << ". Did you forget to add the subtask?");
          return false;
        }

        std::cout << "controller id = " << controller_id << std::endl;

        // store trajectory to be merged later
        if (controller_id.compare(merge_controller_id) == 0)
        {
          std::cout << "Merging ..." << std::endl;
          send_current_trajectory = false;
          merge_subtrajectories.push_back(*sub_trajectory_ptr);

          if (merge_subtrajectories.size() == 1)
          {
            // update previous state
            previous_controller_id = controller_id;

            // store merging start scene + controller
            merge_controller = it->second;
            merge_scene = scene_ptr;

            continue;
          }
          else
          {
            if (previous_controller_id.compare(controller_id) == 0 && !queue_is_empty)
              continue;
          }
        }
        else
        {
          send_current_trajectory = true;
        }

        // update previous state
        previous_controller_id = controller_id;

        // send merged trajectories
        if (!merge_subtrajectories.empty())
        {
          std::cout << "Merge = " << merge_subtrajectories.size() << std::endl;
          std::cout << "Sending merged trajectories" << std::endl;

          // add to execute queue
          auto execute_params = std::make_shared<ExecuteParams>();
          execute_params->controller = merge_controller;
          execute_params->planning_scene = merge_scene;
          execute_params->sub_trajectory =
              std::make_shared<moveit_task_constructor_msgs::SubTrajectory>(mergeSubTrajectories(merge_subtrajectories))
                  .get();
          merge_subtrajectories.clear();

          {
            std::lock_guard<std::mutex> lock(mutex_execute_params_queue_);
            execute_params_queue_.push(execute_params);
          }
        }

        if (send_current_trajectory)
        {
          std::cout << "Sending current trajectory" << std::endl;
          auto execute_params = std::make_shared<ExecuteParams>();
          execute_params->controller = it->second;
          execute_params->planning_scene = scene_ptr;
          execute_params->sub_trajectory = sub_trajectory_ptr;

          {
            std::lock_guard<std::mutex> lock(mutex_execute_params_queue_);
            execute_params_queue_.push(execute_params);
          }
        }
      }

      if (!run_trajectory_merger_worker_)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  } };

  /**
   *  Controller worker
   */
  while (run_controller_worker_)
  {
    while (!isExecuteParamsQueueEmpty())
    {
      // Retrieve ExecuteParam
      std::shared_ptr<ExecuteParams> execute_params;
      {
        std::lock_guard<std::mutex> lock(mutex_execute_params_queue_);
        execute_params = execute_params_queue_.front();
        execute_params_queue_.pop();
      }

      auto& controller = execute_params->controller;
      auto& scene = execute_params->planning_scene;
      auto& sub_trajectory = execute_params->sub_trajectory;

      // bool success = controller->run(*sub_trajectory, scene, *controller_manager_);

      // if (!success)
      // {
      //   run_controller_worker_ = false;
      //   break;
      // }
    }

    if (isSubTrajectoryQueueEmpty() && isExecuteParamsQueueEmpty())
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  run_scene_worker_ = false;
  run_trajectory_merger_worker_ = false;
  scene_worker.join();
  trajectory_merger_worker.join();

  return true;
}

}  // namespace task_execution
}  // namespace mimik
