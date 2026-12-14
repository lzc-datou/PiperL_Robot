// Independent distance probe for the PiPER-L forearm and D405 connector.
// No planning scene or Servo collision matrix is modified.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <moveit/collision_detection_fcl/collision_env_fcl.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>

namespace py = pybind11;
namespace cd = collision_detection;
namespace mc = moveit::core;

class ConnectorDistance
{
  static mc::RobotModelPtr parse(const std::string& xml, const std::string& semantic)
  {
    auto urdf = urdf::parseURDF(xml);
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initString(*urdf, semantic))
      throw std::invalid_argument("Invalid PiPER-L model");
    return std::make_shared<mc::RobotModel>(urdf, srdf);
  }

  mc::RobotModelPtr model;
  mc::RobotState state;
  cd::CollisionEnvFCL env;
  cd::AllowedCollisionMatrix pair_filter;
  cd::DistanceRequest request;

public:
  ConnectorDistance(const std::string& xml, const std::string& semantic)
    : model(parse(xml, semantic)), state(model), env(model), pair_filter(model->getLinkModelNames(), true)
  {
    const auto* group = model->getJointModelGroup("arm");
    if (!group || group->getVariableCount() != 6 || !model->hasLinkModel("terminal_connector_link"))
      throw std::invalid_argument("Expected a six-axis arm with D405 connector");
    for (int i = 0; i < 6; ++i)
    {
      const auto& name = group->getVariableNames()[i];
      if (name != "joint" + std::to_string(i+1) || model->getJointModel(name)->getType() != mc::JointModel::REVOLUTE)
        throw std::invalid_argument("Unexpected PiPER-L joint order");
    }
    state.setToDefaultValues();
    pair_filter.setEntry("link3", "terminal_connector_link", false);
    request.group_name = "arm";
    request.enableGroup(model);
    request.acm = &pair_filter;
    request.enable_nearest_points = true;
  }

  auto evaluate(const std::array<double, 6>& q)
  {
    for (double v : q)
      if (!std::isfinite(v))
        throw std::invalid_argument("Invalid joint position");
    state.setJointGroupPositions("arm", q.data());
    state.update();
    cd::DistanceResult result;
    env.distanceSelf(request, result, state);
    const auto& m = result.minimum_distance;
    if (!(m.distance < 10.0))
      throw std::invalid_argument("Missing connector collision geometry");
    std::array<double, 6> gradient{};
    if (m.distance > 1e-9)
    {
      const int tool = m.link_names[0] == "terminal_connector_link" ? 0 : 1;
      const Eigen::Vector3d p = m.nearest_points[tool];
      const Eigen::Vector3d normal = (p - m.nearest_points[1-tool]).normalized();
      // J1..3 move both points rigidly. Differentiate the nearest tool point
      // about the remaining three joint axes in the model frame.
      for (int i = 3; i < 6; ++i)
      {
        const auto* joint = static_cast<const mc::RevoluteJointModel*>(model->getJointModel("joint"+std::to_string(i+1)));
        const auto& frame = state.getGlobalLinkTransform(joint->getChildLinkModel());
        gradient[i] = normal.dot((frame.linear()*joint->getAxis()).cross(p-frame.translation()));
      }
    }
    return std::make_pair(m.distance, gradient);
  }
};

PYBIND11_MODULE(_piper_clearance, module)
{
  py::class_<ConnectorDistance>(module, "ConnectorDistance")
    .def(py::init<const std::string&, const std::string&>())
    .def("evaluate", &ConnectorDistance::evaluate, py::call_guard<py::gil_scoped_release>());
}
