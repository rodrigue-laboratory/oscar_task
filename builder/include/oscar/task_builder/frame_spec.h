#include <string>
#include <Eigen/Geometry>

namespace oscar {
namespace task_builder {

struct FrameSpec
{
  std::string frame;
  Eigen::Isometry3d offset = Eigen::Isometry3d::Identity();
};

}  // namespace task_builder
}  // namespace oscar
