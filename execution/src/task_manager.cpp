#include <mimik/task_execution/task_manager.h>

#include <mimik/task_builder/property_names.h>
#include <mimik/task_builder/property_helper.h>

#include <moveit/planning_scene/planning_scene.h>

#include <std_msgs/Duration.h>

#include <thread>

namespace mimik {
namespace task_execution {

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

bool TaskManager::executeSolution()
{
  if (!initial_scene_)
  {
    ROS_ERROR("Not initial PlanningScene supplied, must call setInitialPlanningScene");
    return false;
  }

  /**
   *  Compute subsequent PlanningScenes in advance
   */
  run_scene_worker_ = true;
  std::thread scene_worker{ [&]() {
    planning_scene::PlanningSceneConstPtr prev_scene_ptr = initial_scene_;

    while (run_scene_worker_)
    {
      while (!isSceneMsgQueueEmpty())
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
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  }

  };

  /**
   *  Execute loop
   */
  while (true)
  {
    while (!isSubTrajectoryQueueEmpty() && !isSceneQueueEmpty())
    {
      // TODO check if scene_worker is running

      // Retrieve SubTrajectory and PlanningScene from queue
      planning_scene::PlanningSceneConstPtr scene_ptr;
      const moveit_task_constructor_msgs::SubTrajectory* sub_trajectory_ptr;
      {
        std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queue_);
        sub_trajectory_ptr = sub_trajectory_queue_.front();
        sub_trajectory_queue_.pop();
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

      auto controller_base = it->second;
      // controller_base->run(*sub_trajectory_ptr, scene_ptr, *controller_manager_);
    }

    if (isSubTrajectoryQueueEmpty())
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  run_scene_worker_ = false;
  scene_worker.join();

  return true;
}

}  // namespace task_execution
}  // namespace mimik
