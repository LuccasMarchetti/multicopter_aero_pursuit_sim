// Outputs of the scenario runner: the run id, /scenario/status, the planned paths (markers)
// and the TF frames of the scripted drones.
#include "aero_pursuit/nodes/scenario_runner_node.hpp"
#include "scenario_runner_internal.hpp"

#include <algorithm>
#include <cmath>

namespace aero_pursuit
{
namespace
{
using scenario::AgentState;

geometry_msgs::msg::Point toPoint(const Eigen::Vector3d & v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

}  // namespace

// -- outputs --------------------------------------------------------------------------

std::string ScenarioRunnerNode::runId() const
{
  if (!scenario_) {
    return "";
  }
  return scenario_->name + (variant_.empty() ? "" : "_" + variant_) + "_r" + std::to_string(run_index_);
}

void ScenarioRunnerNode::publishStatus()
{
  last_status_ = now().seconds();
  Status s;
  s.header.stamp = now();
  s.header.frame_id = world_frame_;
  s.state = state_;
  s.state_name = stateName(state_);
  s.message = message_;
  s.variant = variant_;
  if (scenario_) {
    s.scenario = scenario_->name;
    s.run_id = runId();
    s.run_index = static_cast<uint32_t>(run_index_);
    s.repeat = static_cast<uint32_t>(scenario_->repeat);
    s.elapsed = state_ == Status::RUNNING || state_ == Status::PAUSED ?
      (state_ == Status::PAUSED ? paused_at_ - run_start_ : elapsed_) : 0.0;
    s.duration = scenario_->duration;
    s.engaged = engaged_;
    s.pursuer_target = scenario_->pursuer.target;
    s.detection = scenario_->pursuer.detection;
    s.acquisition = scenario_->pursuer.acquisition;
    s.reacquire = scenario_->pursuer.reacquire;
    auto add = [&](const std::string & name, const std::string & model, const std::string & role,
      double radius) -> msg::ScenarioDrone & {
        msg::ScenarioDrone d;
        d.name = name;
        d.model = model;
        d.role = role;
        d.radius = static_cast<float>(radius);
        d.reference.x = d.reference.y = d.reference.z = NAN;
        if (const AgentState * st = state(name)) {
          d.position = toPoint(st->position);
          d.velocity.x = st->velocity.x();
          d.velocity.y = st->velocity.y();
          d.velocity.z = st->velocity.z();
        }
        s.drones.push_back(d);
        return s.drones.back();
      };
    add(scenario_->pursuer.frame, "x500_depth", "pursuer", 0.5);
    for (const auto & [name, agent] : agents_) {
      const auto & spec = agent.executor->spec();
      auto & d = add(name, spec.model, "target", catalog_.at(spec.model).radius);
      d.leg = agent.executor->legLabel();
      d.legs_started = static_cast<uint32_t>(agent.executor->legsStarted());
      d.leg_iteration = static_cast<uint32_t>(agent.executor->legIteration());
      d.in_transit = agent.executor->inTransit();
      d.finished = agent.executor->finished();
      if (agent.reference) {
        d.reference = toPoint(*agent.reference);
      }
    }
  }
  pub_status_->publish(s);
}

void ScenarioRunnerNode::publishPaths()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  if (scenario_) {
    const double horizon = scenario::previewHorizon(*scenario_);
    int id = 0;
    for (const auto & [name, agent] : agents_) {
      const auto & spec = agent.executor->spec();
      const Eigen::Vector3d origin = agent.executor->startPoint().value_or(
        spec.spawn.value_or(Eigen::Vector3d(0.0, 0.0, 5.0)));
      const auto preview = scenario::previewPlan(spec, executor_config_, origin, horizon, 0.2);
      for (const auto & path : preview.paths) {
        if (path.size() < 2) {
          continue;
        }
        visualization_msgs::msg::Marker m;
        m.header.frame_id = world_frame_;
        m.ns = "scenario/" + name;
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.scale.x = 0.12;
        m.color.a = 0.8f;
        m.color.r = 1.0f;
        m.color.g = 0.3f;
        m.color.b = 0.3f;
        m.pose.orientation.w = 1.0;
        for (const auto & p : path) {
          m.points.push_back(toPoint(p));
        }
        arr.markers.push_back(m);
      }
    }
  }
  pub_paths_->publish(arr);
}

void ScenarioRunnerNode::publishTransforms()
{
  if (!publish_model_tf_) {
    return;
  }
  std::vector<geometry_msgs::msg::TransformStamped> out;
  auto add = [&](const std::string & name) {
      const auto pose = gz_->pose(name);
      if (!pose) {
        return;
      }
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = rclcpp::Time(static_cast<int64_t>(pose_stamp_ * 1e9), RCL_ROS_TIME);
      tf.header.frame_id = world_frame_;
      tf.child_frame_id = name;
      tf.transform.translation.x = pose->position.x();
      tf.transform.translation.y = pose->position.y();
      tf.transform.translation.z = pose->position.z();
      tf.transform.rotation.w = pose->orientation.w();
      tf.transform.rotation.x = pose->orientation.x();
      tf.transform.rotation.y = pose->orientation.y();
      tf.transform.rotation.z = pose->orientation.z();
      out.push_back(tf);
    };
  // Only what has no PosePublisher TF: spawned models.
  for (const auto & name : spawned_) {
    add(name);
  }
  for (const auto & name : base_respawned_) {
    if (!spawned_.count(name)) {
      add(name);
    }
  }
  if (!out.empty()) {
    tf_broadcaster_->sendTransform(out);
  }
}

}  // namespace aero_pursuit
