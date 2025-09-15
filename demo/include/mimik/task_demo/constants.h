#pragma once

#include <vector>
#include <string>

namespace mimik {
namespace task_demo {

namespace ROBOT_LINK {

constexpr char BASE_LINK[] = "ur_base_link";
constexpr char PIPETTE_TCP_LINK[] = "pipette_tcp";
constexpr char GRIPPER_TCP_LINK[] = "robotiq_2f140_tcp";
constexpr char CAMERA_COLOR_OPTICAL_LINK[] = "camera_color_optical_frame";

// Touch link sets (for collision padding / allowCollisions)
inline const std::vector<std::string> PIPETTE_TOUCH_LINKS = {
  "pipette_base",
};

// Touch link sets (for collision padding / allowCollisions)
inline const std::vector<std::string> GRIPPER_TOUCH_LINKS = {
  "robotiq_2f140_left_fingertip_pad",
  "robotiq_2f140_right_fingertip_pad",
};

}  // namespace ROBOT_LINK

namespace MOVEIT_PLANNING {

constexpr char GRIPPER_GROUP[] = "eef_gripper";
constexpr char GRIPPER_EEF[] = "gripper";

constexpr char PIPETTE_GROUP[] = "eef_pipette";
constexpr char PIPETTE_EEF[] = "pipette";

}  // namespace MOVEIT_PLANNING

namespace ROS_SERVER {

// Action
constexpr char MTC_ACTION_SERVER[] = "execute_task_solution";
constexpr char GRIPPER_ACTION_SERVER[] = "/robotiq/gripper";
constexpr char PIPETTE_ACTION_SERVER[] = "/robotic_tools/pipette";

// Service
constexpr char FTS_SERVICE_SERVER[] = "/robotiq_ft_sensor/robotiq_ft_sensor_acc";
constexpr char ROBOT_SET_IO_SERVICE_SERVER[] = "/ur_hardware_interface/set_io";
constexpr char ROBOT_SET_PAYLOAD_SERVICE_SERVER[] = "/ur_hardware_interface/set_payload";
constexpr char ROBOT_SET_SPEED_SLIDER_SERVICE_SERVER[] = "/ur_hardware_interface/set_speed_slider";

}  // namespace ROS_SERVER

namespace ROS_CONTROLLER {

constexpr char JOINT_POSITION_CONTROLLER[] = "pos_joint_traj_controller";
constexpr char CARTESIAN_FORCE_CONTROLLER_GRIPPER[] = "gripper_my_cartesian_force_controller";
constexpr char CARTESIAN_FORCE_CONTROLLER_PIPETTE[] = "pipette_my_cartesian_force_controller";

}  // namespace ROS_CONTROLLER

namespace CONTROLLER_ID {

constexpr char FTS_SEND_COMMAND[] = "fts_send_command";
constexpr char GRIPPER_SEND_COMMAND[] = "gripper_send_command";
constexpr char PIPETTE_SEND_COMMAND[] = "pipette_send_command";

constexpr char CARTESIAN_FEEDBACK_START[] = "cartesian_feedback_start";
constexpr char CARTESIAN_FEEDBACK_SEND_GOAL[] = "cartesian_feedback_send_goal";
constexpr char CARTESIAN_FEEDBACK_STOP[] = "cartesian_feedback_stop";

constexpr char CARTESIAN_FORCE_CONTROLLER_GRIPPER_START[] = "cartesian_force_controller_gripper_start";
constexpr char CARTESIAN_FORCE_CONTROLLER_GRIPPER_SEND_WRENCH[] = "cartesian_force_controller_gripper_send_wrench";
constexpr char CARTESIAN_FORCE_CONTROLLER_GRIPPER_STOP[] = "cartesian_force_controller gripper stop";

constexpr char CARTESIAN_FORCE_CONTROLLER_PIPETTE_START[] = "cartesian_force_controller_pipette_start";
constexpr char CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH[] = "cartesian force controller pipette_send_wrench";
constexpr char CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP[] = "cartesian force controller_pipette_stop";

constexpr char MOVE_TO_SOLUTION_END_TRAJECTORY[] = "move_to_solution_end_trajectory";

constexpr char JOINT_POSITION_CONTROLLER[] = "joint_position_controller";
constexpr char ROBOT_SET_IO[] = "ur_set_io";
constexpr char ROBOT_SET_PAYLOAD[] = "robot_set_payload";
constexpr char ROBOT_SET_SPEED_SLIDER[] = "robot_set_speed_slider";

constexpr char TIMEOUT[] = "timeout";
constexpr char PAUSE[] = "pause";

}  // namespace CONTROLLER_ID

namespace FZI_CARTESIAN_CONTROLLERS {

const std::string FORCE_GRIPPER_POSE_STATE_TOPIC = std::string("/") +                                                 //
                                                   std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER) +  //
                                                   std::string("/current_pose");                                      //
const std::string FORCE_GRIPPER_TWIST_STATE_TOPIC =
    std::string("/") +                                                 //
    std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER) +  //
    std::string("/current_twist");                                     //
const std::string FORCE_GRIPPER_WRENCH_STATE_TOPIC =
    std::string("/") +                                                 //
    std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER) +  //
    std::string("/current_sensor_wrench");                             //

const std::string FORCE_PIPETTE_POSE_STATE_TOPIC =
    std::string("/") + std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE) + std::string("/current_pose");
const std::string FORCE_PIPETTE_TWIST_STATE_TOPIC =
    std::string("/") + std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE) + std::string("/current_twist");
const std::string FORCE_PIPETTE_WRENCH_STATE_TOPIC = std::string("/") +
                                                     std::string(ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE) +
                                                     std::string("/current_sensor_wrench");

}  // namespace FZI_CARTESIAN_CONTROLLERS

}  // namespace task_demo
}  // namespace mimik
