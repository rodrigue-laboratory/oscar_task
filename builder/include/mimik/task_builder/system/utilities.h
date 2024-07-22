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
  double aggressiveness_scale;  // how much the controller will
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
  double min_distance_below_liquid;  // target distance wrt. the liquid surface
};

}  // namespace task_builder
}  // namespace mimik
#endif  // UTILITIES_H_
