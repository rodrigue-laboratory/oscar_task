#include <oscar/task_builder/controllers/fzi_force_backend.h>

namespace oscar {
namespace task_builder {
namespace controllers {

FziForceBackend::FziForceBackend(const FZICartesianForceControllerID& controller_id, const std::string& controller_name,
                                 const std::string& base_link, const std::string& eef_link,
                                 const std::string& offset_base_name, const std::string& eef_offset_name)
  : controller_id_(controller_id)
  , controller_name_(controller_name)
  , base_link_(base_link)
  , eef_link_(eef_link)
  , offset_base_name_(offset_base_name)
  , eef_offset_name_(eef_offset_name)
{
}

void FziForceBackend::start(StageWrapper* wrapper, const ForceCommand& command)
{
  using namespace fzi_cartesian_controllers;

  // ------------------------------------------------------------
  // 1️⃣ Convert ForceCommand → PD gains
  // ------------------------------------------------------------

  oscar_task_msgs::CartesianPDGains cartesian_pd;

  cartesian_pd.trans_x.p = command.gains.trans_x.p;
  cartesian_pd.trans_y.p = command.gains.trans_y.p;
  cartesian_pd.trans_z.p = command.gains.trans_z.p;

  cartesian_pd.rot_x.p = command.gains.rot_x.p;
  cartesian_pd.rot_y.p = command.gains.rot_y.p;
  cartesian_pd.rot_z.p = command.gains.rot_z.p;

  oscar_task_msgs::FziCartesianControllerConfig controller_config;
  controller_config.error_scale = command.error_scale;

  // ------------------------------------------------------------
  // 2️⃣ Start force controller (StageCallback)
  // ------------------------------------------------------------

  wrapper->insertCallback(startForceController(controller_id_.start, cartesian_pd, controller_config, offset_base_name_,
                                               base_link_, eef_link_, eef_offset_name_));

  // ------------------------------------------------------------
  // 3️⃣ Send wrench (Stage)
  // ------------------------------------------------------------

  geometry_msgs::WrenchStamped wrench;
  wrench.header.frame_id = command.reference_frame;

  wrench.wrench.force.x = command.target_force.x();
  wrench.wrench.force.y = command.target_force.y();
  wrench.wrench.force.z = command.target_force.z();

  wrench.wrench.torque.x = command.target_torque.x();
  wrench.wrench.torque.y = command.target_torque.y();
  wrench.wrench.torque.z = command.target_torque.z();

  // wrapper->insertStage(sendWrench("send_wrench", controller_id_.send_wrench, wrench));
}

void FziForceBackend::stop(StageWrapper* wrapper)
{
  using namespace fzi_cartesian_controllers;

  // wrapper->insertStage(stopForceController("stop_force_controller", controller_id_.stop));
}

}  // namespace controllers
}  // namespace task_builder
}  // namespace oscar
