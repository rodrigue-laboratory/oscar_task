#ifndef MTC_SENSOR_FTS300_H_
#define MTC_SENSOR_FTS300_H_

#include <moveit/task_constructor/task.h>
#include <mimik_task_space/mtc/utils.h>

#include <robotiq_ft_sensor/sensor_accessor.h>

namespace mtc {

namespace FillProperty {

void robotiqFTS300Sensor(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const robotiq_ft_sensor::sensor_accessor& msg);
void robotiqFTS300SensorTare(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer robotiqFTS300Sensor(const std::string& stage_name,
                                                             const std::string& controller_id,
                                                             const robotiq_ft_sensor::sensor_accessor& msg);
moveit::task_constructor::Stage::pointer robotiqFTS300SensorTare(const std::string& stage_name,
                                                                 const std::string& controller_id);

}  // namespace CreateStage

namespace Setup {

void robotiqFTS300Sensor(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                         const std::string& controller_id, const robotiq_ft_sensor::sensor_accessor& msg);
void robotiqFTS300SensorTare(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                             const std::string& controller_id);

}  // namespace Setup

namespace CreateStageCallback {

StageCallback robotiqFTS300Sensor(const std::string& controller_id, const robotiq_ft_sensor::sensor_accessor& msg);
StageCallback robotiqFTS300SensorTare(const std::string& controller_id);

}  // namespace CreateStageCallback

}  // namespace mtc

#endif  // MTC_SENSOR_FTS300_H_
