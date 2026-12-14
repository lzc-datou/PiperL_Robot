// Simulation only. Consume the newest complete pair once per RViz update.
// No controller, approval, TF or joint command topics are written here.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <Eigen/Cholesky>
#include <moveit/rdf_loader/rdf_loader.hpp>
#include <moveit/rviz_plugin_render_tools/robot_state_visualization.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_default_plugins/displays/marker/marker_common.hpp>
#include <rviz_default_plugins/robot/robot_link.hpp>
#include <piper_servo_tracking/msg/sim_tracking_frame.hpp>
#include <piper_servo_tracking/msg/sim_tracking_result.hpp>

namespace piper_servo_tracking {
namespace {
using Frame = msg::SimTrackingFrame;
using Result = msg::SimTrackingResult;
using Robot = moveit_rviz_plugin::RobotStateVisualization;
using Marker = visualization_msgs::msg::Marker;
using Vec = Eigen::Vector3d;

geometry_msgs::msg::Point point(const Vec &p) {
  geometry_msgs::msg::Point out;
  out.x = p.x();
  out.y = p.y();
  out.z = p.z();
  return out;
}

// Local 5-D IK for drawing only. The measured joints choose a nearby branch
// and free roll. Neither the reference position nor the normal depends on them.
bool solveGhost(moveit::core::RobotState &state, const moveit::core::JointModelGroup *arm,
                const moveit::core::LinkModel *tip, const Vec &goal, const Vec &normal,
                Result &out) {
  Eigen::MatrixXd jac;
  for (int i = 0; i <= 10; ++i) {
    const auto &tcp = state.getGlobalLinkTransform(tip);
    const Vec delta = goal - tcp.translation();
    const Vec z = tcp.linear().col(2);
    const Vec swing = z.cross(normal);
    const double angle = std::atan2(swing.norm(), z.dot(normal));
    if (i == 0) {
      out.position_error_mm = 1000. * delta.norm();
      out.normal_error_deg = angle * 180. / std::acos(-1.);
    }
    if (delta.norm() < 1e-6 && angle < 1e-5) {
      if (!state.satisfiesBounds(arm)) return false;
      state.copyJointGroupPositions(arm, out.target.data());
      return true;
    }
    if (i == 10 || angle > 3.14 || !state.getJacobian(arm, tip, Vec::Zero(), jac)) return false;
    const auto tangent = tcp.linear().leftCols<2>().transpose().eval();
    Eigen::MatrixXd task(5, 6);
    task.topRows(3) = jac.topRows(3);
    task.bottomRows(2) = tangent * jac.bottomRows(3);
    Eigen::VectorXd error(5);
    error.head(3) = delta;
    error.tail(2) = tangent * swing * (angle / std::max(1e-12, swing.norm()));
    Eigen::MatrixXd gram = task * task.transpose();
    gram.diagonal().array() += 1e-8;
    Eigen::VectorXd step = task.transpose() * gram.ldlt().solve(error);
    if (!step.allFinite()) return false;
    Eigen::VectorXd q;
    state.copyJointGroupPositions(arm, q);
    q += step / std::max(1., step.lpNorm<Eigen::Infinity>() / .2);
    state.setJointGroupPositions(arm, q);
    state.enforceBounds(arm);
  }
  return false;
}
}  // namespace

class SimTrackingDisplay : public rviz_common::Display {
  using Inbox = std::shared_ptr<Frame::ConstSharedPtr>;
  Inbox inbox_ = std::make_shared<Frame::ConstSharedPtr>();
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<Frame>::SharedPtr subscription_;
  rclcpp::Publisher<Result>::SharedPtr results_;
  rviz_default_plugins::displays::MarkerCommon markers_{this};
  moveit::core::RobotStatePtr state_;
  const moveit::core::JointModelGroup *arm_ = nullptr;
  const moveit::core::LinkModel *tip_ = nullptr;
  std::unique_ptr<Robot> actual_, ghost_;
  Frame::ConstSharedPtr shown_;

  void onInitialize() override {
    node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
    rdf_loader::RDFLoader loader(node_);
    if (!loader.getURDF() || !loader.getSRDF()) throw std::runtime_error("Missing simulator robot description");
    auto model = std::make_shared<moveit::core::RobotModel>(loader.getURDF(), loader.getSRDF());
    arm_ = model->getJointModelGroup("arm");
    tip_ = model->getLinkModel("tcp_link");
    if (!tip_ || !arm_ || arm_->getVariableNames() != std::vector<std::string>{
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"})
      throw std::runtime_error("Incompatible simulation TCP or arm group");
    state_ = std::make_shared<moveit::core::RobotState>(model);
    state_->setToDefaultValues();
    actual_ = std::make_unique<Robot>(scene_node_, context_, "Feedback", this);
    ghost_ = std::make_unique<Robot>(scene_node_, context_, "Target", this);
    for (auto *robot : {actual_.get(), ghost_.get()}) {
      robot->load(*loader.getURDF(), true, false);
      robot->setVisualVisible(true);
      robot->setVisible(false);
    }
    ghost_->setAlpha(.45);
    for (auto &link : actual_->getRobot().getLinks()) link.second->setSelectable(false);
    for (auto &link : ghost_->getRobot().getLinks()) {
      link.second->setSelectable(false);
      link.second->setColor(1.f, .85f, .05f);
    }
    markers_.initialize(context_, scene_node_);
    results_ = node_->create_publisher<Result>("/piper_servo/sim/displayed_tracking", 1);
  }

  void onEnable() override {
    subscription_ = node_->create_subscription<Frame>("/piper_servo/sim/tracking_reference", 1,
      [inbox = inbox_](Frame::ConstSharedPtr msg) { std::atomic_store(inbox.get(), msg); });
  }

  void onDisable() override {
    subscription_.reset();
    reset();
  }

  void reset() override {
    rviz_common::Display::reset();
    std::atomic_store(inbox_.get(), Frame::ConstSharedPtr{});
    shown_.reset();
    if (actual_) actual_->setVisible(false);
    if (ghost_) ghost_->setVisible(false);
    markers_.clearMarkers();
  }

  void drawGuides(const Frame &frame, const Vec &center, const Eigen::Matrix3d &axes,
                  const Vec &goal, const Eigen::Isometry3d &tcp) {
    const Vec green(.18, .92, .57), gold(1., .77, .08), blue(.1, .65, 1.);
    auto make = [&](const char *name, int type, const Vec &color, double width) {
      auto m = std::make_shared<Marker>();
      m->header = frame.header;
      m->ns = name;
      m->type = type;
      m->pose.orientation.w = 1.;
      m->scale.x = width;
      m->color.r = color.x();
      m->color.g = color.y();
      m->color.b = color.z();
      m->color.a = 1.;
      return m;
    };
    auto board = make("board", Marker::LINE_STRIP, green, .002);
    const Vec u = .5 * frame.size_m[0] * axes.col(0), v = .5 * frame.size_m[1] * axes.col(1);
    board->points = {point(center-u-v), point(center+u-v), point(center+u+v),
                     point(center-u+v), point(center-u-v)};
    auto line = make("standoff", Marker::LINE_LIST, green, .0015);
    line->points = {point(center), point(goal)};
    auto ring = make("workpoint", Marker::LINE_STRIP, gold, .0025);
    for (int i = 0; i <= 32; ++i) {
      const double a = i * std::acos(-1.) / 16.;
      ring->points.push_back(point(goal + .013 * (std::cos(a)*axes.col(0) + std::sin(a)*axes.col(1))));
    }
    auto dot = make("tcp", Marker::SPHERE, blue, .009);
    dot->pose.position = point(tcp.translation());
    dot->scale.y = dot->scale.z = dot->scale.x;
    auto axis = make("tool_axis", Marker::ARROW, blue, .003);
    axis->scale.y = .008;
    axis->scale.z = .009;
    axis->points = {point(tcp.translation()), point(tcp.translation() + .05*tcp.linear().col(2))};
    for (auto &marker : {board, line, ring, dot, axis}) markers_.processMessage(marker);
  }

  void update(float, float) override {
    const auto frame = std::atomic_load(inbox_.get());
    if (!frame || !state_) return;
    const double age = (node_->now() - rclcpp::Time(frame->header.stamp)).seconds();
    if (age > .18 || age < -.01 || frame->header.frame_id != "base_link" || fixed_frame_ != "base_link" ||
        !std::all_of(frame->feedback.begin(), frame->feedback.end(), [](double q){return std::isfinite(q);})) {
      if (shown_) reset();
      return;
    }
    if (frame == shown_) return;
    Result out;
    out.header = frame->header;
    out.feedback = frame->feedback;
    state_->setJointGroupPositions(arm_, frame->feedback.data());
    state_->update();
    actual_->update(state_);
    actual_->setVisible(true);
    const bool marker = frame->reference == Frame::MARKER;
    const auto &pose = marker ? frame->marker : frame->board;
    const auto &p = pose.position;
    const auto &r = pose.orientation;
    const Vec center(p.x, p.y, p.z);
    const Eigen::Quaterniond rotation(r.w, r.x, r.y, r.z);
    const bool board = frame->reference == Frame::BOARD &&
      std::isfinite(frame->distance_m) && frame->distance_m > 0. &&
      std::all_of(frame->size_m.begin(), frame->size_m.end(), [](double m){return std::isfinite(m) && m > 0.;});
    out.has_target = frame->has_target && (marker || board) && center.allFinite() &&
      std::abs(rotation.norm()-1.) < 1e-5;
    if (frame->reference == Frame::POINT && frame->has_target &&
        std::all_of(frame->preview.begin(), frame->preview.end(), [](double q){return std::isfinite(q);})) {
      const Eigen::Isometry3d actual = state_->getGlobalLinkTransform(tip_);
      state_->setJointGroupPositions(arm_, frame->preview.data());
      if (state_->satisfiesBounds(arm_)) {
        out.has_target = out.solved = true;
        out.target = frame->preview;
        const auto &goal = state_->getGlobalLinkTransform(tip_);
        out.position_error_mm = 1000. * (actual.translation() - goal.translation()).norm();
        out.normal_error_deg = std::acos(std::clamp(actual.linear().col(2).dot(goal.linear().col(2)),
                                                    -1., 1.)) * 180. / std::acos(-1.);
      }
    } else if (out.has_target) {
      const Eigen::Matrix3d axes = rotation.normalized().toRotationMatrix();
      Vec goal = center;
      if (board) {
        goal -= frame->distance_m * axes.col(2);
        drawGuides(*frame, center, axes, goal, state_->getGlobalLinkTransform(tip_));
      }
      out.solved = solveGhost(*state_, arm_, tip_, goal, axes.col(2), out);
    }
    if (shown_ && shown_->reference == Frame::BOARD && shown_->has_target && !(board && out.has_target)) {
      markers_.clearMarkers();
    }
    if (out.solved) {
      state_->update();
      ghost_->update(state_);
    }
    ghost_->setVisible(out.solved);
    shown_ = frame;
    results_->publish(out);
    context_->queueRender();
  }
};
}  // namespace piper_servo_tracking
PLUGINLIB_EXPORT_CLASS(piper_servo_tracking::SimTrackingDisplay, rviz_common::Display)
