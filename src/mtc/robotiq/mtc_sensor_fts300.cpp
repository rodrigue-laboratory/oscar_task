#include <mimik_task_space/mtc/robotiq/mtc_sensor_fts300.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace FillProperty {

void robotiqFTS300Sensor(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const robotiq_ft_sensor::sensor_accessor& msg)

{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(property_name::CONTROLLER_GOAL_NAME, msg);
}

void robotiqFTS300SensorTare(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)

{
  robotiq_ft_sensor::sensor_accessor msg;
  msg.request.command_id = msg.request.COMMAND_SET_ZERO;

  robotiqFTS300Sensor(pmap, controller_id, msg);
}

}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer robotiqFTS300Sensor(const std::string& stage_name,
                                                             const std::string& controller_id,
                                                             const robotiq_ft_sensor::sensor_accessor& msg)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::robotiqFTS300Sensor(stage->properties(), controller_id, msg);
  return stage;
}

moveit::task_constructor::Stage::pointer robotiqFTS300SensorTare(const std::string& stage_name,
                                                                 const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::robotiqFTS300SensorTare(stage->properties(), controller_id);
  return stage;
}

}  // namespace CreateStage

namespace Setup {

void robotiqFTS300Sensor(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                         const std::string& controller_id, const robotiq_ft_sensor::sensor_accessor& msg)
{
  auto stage = CreateStage::robotiqFTS300Sensor(stage_name, controller_id, msg);
  container.add(std::move(stage));
}

void robotiqFTS300SensorTare(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                             const std::string& controller_id)
{
  auto stage = CreateStage::robotiqFTS300SensorTare(stage_name, controller_id);
  container.add(std::move(stage));
}

}  // namespace Setup

namespace CreateStageCallback {

StageCallback robotiqFTS300Sensor(const std::string& controller_id, const robotiq_ft_sensor::sensor_accessor& msg)
{
  return [controller_id, msg](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    FillProperty::robotiqFTS300Sensor(stage.properties(), controller_id, msg);
  };
}

StageCallback robotiqFTS300SensorTare(const std::string& controller_id)
{
  return [controller_id](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    FillProperty::robotiqFTS300SensorTare(stage.properties(), controller_id);
  };
}
}  // namespace CreateStageCallback
}  // namespace mtc
