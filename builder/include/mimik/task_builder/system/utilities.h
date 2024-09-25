#ifndef UTILITIES_H_
#define UTILITIES_H_

namespace mimik {
namespace task_builder {

enum class ApproachContactType
{

  NO_CONTACT,    // position controller
  WITH_CONTACT,  // force controller
  ALTERNATE      // w/ or w/o contact depending on some criteria
};

struct ApproachContactForce
{
  double target_force;
  double target_force_feedback;
  double error_scale;     // how much the controller will be aggressive to reach the target
  double retreat_offset;  // distance to retreat from bottom before aspirate/dispense
};

struct ApproachRetreatDistance
{
  double pre_approach;
  double approach;
  double pre_retreat;
  double retreat;
};

struct LiquidContactCriteria
{
  double min_distance_above_bottom;  // >= no contact, < with contact
};

}  // namespace task_builder
}  // namespace mimik
#endif  // UTILITIES_H_
