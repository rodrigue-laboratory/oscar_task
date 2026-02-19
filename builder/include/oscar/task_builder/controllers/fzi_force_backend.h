#pragma once

#include <string>

#include <oscar/task_builder/controllers/cartesian_force_backend.h>
#include <oscar/task_builder/system/controller_id.h>
#include <oscar/task_builder/robot/fzi_cartesian_controllers.h>

namespace oscar {
namespace task_builder {
namespace controllers {

/**
 * @brief Concrete backend using FZI Cartesian force controller.
 *
 * Converts generic ForceCommand → FZI controller stages.
 */
class FziForceBackend : public CartesianForceBackend
{
public:
  FziForceBackend(const FZICartesianForceControllerID& controller_id, const std::string& controller_name,
                  const std::string& base_link, const std::string& eef_link, const std::string& offset_base_name,
                  const std::string& eef_offset_name);

  void start(StageWrapper* wrapper, const ForceCommand& command) override;

  void stop(StageWrapper* wrapper) override;

private:
  FZICartesianForceControllerID controller_id_;

  std::string controller_name_;
  std::string base_link_;
  std::string eef_link_;

  std::string offset_base_name_;
  std::string eef_offset_name_;
};

}  // namespace controllers
}  // namespace task_builder
}  // namespace oscar
