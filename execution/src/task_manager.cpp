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

TaskManager::TaskManager(std::size_t pool_size) : MAX_POOL_SIZE(pool_size)
{
  ros::NodeHandle nh;

  controller_manager_ = std::make_shared<ControllerManager>(nh);

  if (controller_manager_->init())
    initialized_ = true;

  initial_scenes_.resize(MAX_POOL_SIZE);
  scene_queues_.resize(MAX_POOL_SIZE);
  scene_msg_queues_.resize(MAX_POOL_SIZE);
  sub_trajectory_queues_.resize(MAX_POOL_SIZE);
  execute_params_queues_.resize(MAX_POOL_SIZE);

  for (std::size_t i = 0; i < MAX_POOL_SIZE; ++i)
  {
    run_controller_workers_.emplace_back(true);
    run_scene_workers_.emplace_back(true);
    run_trajectory_merger_workers_.emplace_back(true);

    scene_queues_.emplace_back();
    scene_msg_queues_.emplace_back();
    sub_trajectory_queues_.emplace_back();
    execute_params_queues_.emplace_back();

    mutex_scene_queues_.emplace_back();
    mutex_scene_msg_queues_.emplace_back();
    mutex_sub_trajectory_queues_.emplace_back();
    mutex_execute_params_queues_.emplace_back();
  }
};

void TaskManager::addController(const std::string& id, ControllerBasePtr controller)
{
  auto pair = controller_map_.insert_or_assign(id, controller);

  if (!pair.second)
    ROS_WARN("Previous callback was overwritten");
}

void TaskManager::addSolution(const moveit_task_constructor_msgs::Solution& solution, PoolID id)

{
  for (const auto& sub_trajectory : solution.sub_trajectory)
    addSubTrajectory(sub_trajectory, id);
}

void TaskManager::addSubTrajectory(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory, PoolID id)
{
  {
    std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queues_[id]);
    sub_trajectory_queues_[id].push(&sub_trajectory);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_scene_msg_queues_[id]);
    scene_msg_queues_[id].push(&sub_trajectory.scene_diff);
  }
}

void TaskManager::setInitialPlanningScene(planning_scene::PlanningSceneConstPtr planning_scene, PoolID id)
{
  initial_scenes_[id] = planning_scene;
}

void TaskManager::setInitialPlanningScene(const moveit_msgs::PlanningScene& planning_scene,
                                          const moveit::core::RobotModelConstPtr& robot_model, PoolID id)
{
  auto stage_ptr = std::make_shared<planning_scene::PlanningScene>(robot_model);
  stage_ptr->setPlanningSceneMsg(planning_scene);

  initial_scenes_[id] = std::const_pointer_cast<const planning_scene::PlanningScene>(stage_ptr);
}

bool TaskManager::isSceneQueueEmpty(PoolID id)
{
  std::lock_guard<std::mutex> lock(mutex_scene_queues_[id]);
  return scene_queues_[id].empty();
}

bool TaskManager::isSceneMsgQueueEmpty(PoolID id)
{
  std::lock_guard<std::mutex> lock(mutex_scene_msg_queues_[id]);
  return scene_msg_queues_[id].empty();
}

bool TaskManager::isSubTrajectoryQueueEmpty(PoolID id)
{
  std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queues_[id]);
  return sub_trajectory_queues_[id].empty();
}

bool TaskManager::isExecuteParamsQueueEmpty(PoolID id)
{
  std::lock_guard<std::mutex> lock(mutex_execute_params_queues_[id]);
  return execute_params_queues_[id].empty();
}

void TaskManager::stopExecution(PoolID id)
{
  run_scene_workers_[id] = false;
  run_trajectory_merger_workers_[id] = false;
  run_controller_workers_[id] = false;
}

bool TaskManager::executeSolution(PoolID id, planning_scene::PlanningSceneConstPtr& end_scene,
                                  const std::string& merge_controller_id, bool pause)
{
  if (!initial_scenes_[id])
  {
    ROS_ERROR("Not initial PlanningScene supplied, must call setInitialPlanningScene");
    return false;
  }

  run_scene_workers_[id] = true;
  run_trajectory_merger_workers_[id] = true;
  run_controller_workers_[id] = true;

  /**
   *  Compute subsequent PlanningScenes
   */
  std::thread scene_worker{ [&]() {
    planning_scene::PlanningSceneConstPtr prev_scene_ptr = initial_scenes_[id];

    while (run_scene_workers_[id])
    {
      while (!isSceneMsgQueueEmpty(id) && run_scene_workers_[id])
      {
        const moveit_msgs::PlanningScene* scene_msg_ptr;
        {
          std::lock_guard<std::mutex> lock(mutex_scene_msg_queues_[id]);
          scene_msg_ptr = scene_msg_queues_[id].front();
          scene_msg_queues_[id].pop();
        }

        if (!scene_msg_ptr)
        {
          ROS_ERROR("Internal error: Got invalid pointer from scene msg queue");
          return false;
        }

        // Create subsequent PlanningScene object
        auto next_scene_ptr = planning_scene::PlanningScene::clone(prev_scene_ptr);

        // std::cout << "next scene collision objects size = " << next_scene_ptr->getWorld()->size() << std::endl;
        // std::cout << "collision objects size = " << scene_msg_ptr->world.collision_objects.size() << std::endl;

        auto start = std::chrono::high_resolution_clock::now();

        next_scene_ptr->setPlanningSceneDiffMsg(*scene_msg_ptr);
        auto stop = std::chrono::high_resolution_clock::now();
        // std::cout << "setPlanningSceneDiffMsg = "
        //          << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

        // Update previous scene with the next one
        prev_scene_ptr = next_scene_ptr;

        // Store next PlanningScene object
        {
          std::lock_guard<std::mutex> lock(mutex_scene_queues_[id]);
          scene_queues_[id].push(next_scene_ptr);
        }
      }
      if (!run_scene_workers_[id])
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

  // std::string merge_controller_id = "joint_position_controller";
  std::string previous_controller_id = "";
  bool queue_is_empty = false;
  std::atomic_bool merger_worker_is_idle = false;  // true = has consumed every sub_trajectory and scene queues and
                                                   // pushed the last execute_params to the queue

  std::thread trajectory_merger_worker{ [&]() {
    while (run_trajectory_merger_workers_[id])
    {
      while (!isSubTrajectoryQueueEmpty(id) && !isSceneQueueEmpty(id) && run_trajectory_merger_workers_[id])
      {
        merger_worker_is_idle = false;

        // Retrieve SubTrajectory and PlanningScene from queue
        planning_scene::PlanningSceneConstPtr scene_ptr;
        const moveit_task_constructor_msgs::SubTrajectory* sub_trajectory_ptr;
        {
          std::lock_guard<std::mutex> lock(mutex_sub_trajectory_queues_[id]);
          sub_trajectory_ptr = sub_trajectory_queues_[id].front();
          sub_trajectory_queues_[id].pop();

          queue_is_empty = sub_trajectory_queues_[id].empty();
        }
        {
          std::lock_guard<std::mutex> lock(mutex_scene_queues_[id]);
          scene_ptr = scene_queues_[id].front();
          scene_queues_[id].pop();
        }

        // Get the controller ID
        auto& properties = sub_trajectory_ptr->info.properties;

        std::string controller_id;
        task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_ID, controller_id);

        bool send_current_trajectory = false;
        if (controller_id.empty() && merge_subtrajectories.empty())
          continue;

        auto it = controller_map_.find(controller_id);
        if (it == controller_map_.end() && !controller_id.empty())
        {
          ROS_ERROR_STREAM("Cannot find " << controller_id << ". Did you forget to add the subtask?");
          return false;
        }

        // std::cout << "controller id = " << controller_id << std::endl;

        // store trajectory to be merged later
        if (controller_id.compare(merge_controller_id) == 0 && !queue_is_empty)
        {
          // std::cout << "Merging ..." << std::endl;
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
            if (previous_controller_id.compare(controller_id) == 0)
              continue;
          }
        }
        else
        {
          if (!controller_id.empty())
            send_current_trajectory = true;
        }

        // update previous state
        previous_controller_id = controller_id;

        // send merged trajectories
        if (!merge_subtrajectories.empty())
        {
          // std::cout << "Merge = " << merge_subtrajectories.size() << std::endl;
          // std::cout << "Sending merged trajectories" << std::endl;

          // add to execute queue
          auto execute_params = std::make_shared<ExecuteParams>();
          execute_params->controller = merge_controller;
          execute_params->controller_id = merge_controller_id;
          execute_params->planning_scene = merge_scene;
          auto sub_trajectory = mergeSubTrajectories(merge_subtrajectories);
          merge_subtrajectories.clear();

          // fill std::any parameters
          bool success = execute_params->controller->loadMtcParameters(sub_trajectory, execute_params->planning_scene,
                                                                       execute_params->controller_any_params);
          if (!success)
          {
            ROS_ERROR_STREAM("Cannot load MTC parameters from " << execute_params->controller_id);
            stopExecution(id);
            break;
          }

          {
            std::lock_guard<std::mutex> lock(mutex_execute_params_queues_[id]);
            execute_params_queues_[id].push(execute_params);
          }
        }

        if (send_current_trajectory)
        {
          // std::cout << "Sending current trajectory" << std::endl;
          auto execute_params = std::make_shared<ExecuteParams>();
          execute_params->controller = it->second;
          execute_params->controller_id = it->first;
          execute_params->planning_scene = scene_ptr;

          // fill std::any parameters
          bool success = execute_params->controller->loadMtcParameters(
              *sub_trajectory_ptr, execute_params->planning_scene, execute_params->controller_any_params);
          if (!success)
          {
            ROS_ERROR_STREAM("Cannot load MTC parameters from " << execute_params->controller_id);

            stopExecution(id);
            break;
          }

          {
            std::lock_guard<std::mutex> lock(mutex_execute_params_queues_[id]);
            execute_params_queues_[id].push(execute_params);
          }
        }
      }

      // idle mode, used for the stop criteria in the controller worker thread
      merger_worker_is_idle = true;

      if (!run_trajectory_merger_workers_[id])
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
  while (run_controller_workers_[id])
  {
    while (!isExecuteParamsQueueEmpty(id))
    {
      // Retrieve ExecuteParam
      std::shared_ptr<ExecuteParams> execute_params;
      {
        std::lock_guard<std::mutex> lock(mutex_execute_params_queues_[id]);
        execute_params = execute_params_queues_[id].front();
        execute_params_queues_[id].pop();
      }

      auto& scene = execute_params->planning_scene;
      auto& controller = execute_params->controller;
      auto& any_params = execute_params->controller_any_params;

      end_scene = scene;

      ROS_INFO_STREAM("Running controller: " << execute_params->controller_id << " (pool id #" << id << ")");
      ROS_INFO_STREAM("with param type: " << any_params.type().name());

      if (pause)
      {
        std::cout << "Pausing system, press ENTER to continue..." << std::endl;
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
      }

      bool success = controller->runMtcSolution(any_params, *controller_manager_);

      if (!success)
      {
        ROS_ERROR_STREAM("Error when running controller: " << execute_params->controller_id);
        ROS_ERROR_STREAM("Stopping execution pool id #" << id);

        run_controller_workers_[id] = false;
        break;
      }
    }

    // stop criteria
    if (isSubTrajectoryQueueEmpty(id) && isExecuteParamsQueueEmpty(id) && merger_worker_is_idle)
    {
      ROS_INFO_STREAM("Stop criteria triggered on pool id #" << id);
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  stopExecution(id);
  scene_worker.join();
  trajectory_merger_worker.join();

  return true;
}

}  // namespace task_execution
}  // namespace mimik
