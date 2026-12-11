// Staging of the scenario runner: takeoff/positioning of the drones at their spawn poses,
// heading alignment (facing the target) and the readiness checks (with a timeout) before RUNNING.
// The state machine that calls stepStaging() is in scenario_runner_node.cpp.
#include "aero_pursuit/nodes/scenario_runner_node.hpp"
#include "scenario_runner_internal.hpp"

#include <algorithm>
#include <cmath>

namespace aero_pursuit
{
namespace
{
using scenario::AgentState;
using scenario::Reference;

constexpr double kMinStaging = 1.5;     ///< Minimum staging time (post-teleport poses)

}  // namespace

void ScenarioRunnerNode::stepStaging(double now_s)
{
  const auto & st = scenario_->staging;
  bool ready = now_s - staging_start_ >= kMinStaging;
  std::vector<std::string> waiting;  // what staging still waits for (shown in the GCS)
  char buf[160];
  for (auto & [name, agent] : agents_) {
    const AgentState * self = state(name);
    if (!agent.present || !self) {
      ready = false;
      waiting.push_back(name + " to appear in the simulator");
      continue;
    }
    const auto target = agent.executor->startPoint();
    Reference ref;
    ref.has_position = true;
    ref.position = target.value_or(self->position);
    if (!target) {
      // Relative/reactive plan: only guarantees height for take-off.
      ref.position.z() = std::max(ref.position.z(), 2.0);
    }
    // A target lying on the ground while its start is in the air crashed in the previous run (a
    // flipped multicopter does not take off again): put it back at its start, upright.
    constexpr double kGrounded = 0.6, kRecoverAfter = 8.0;  // [m], [s] of staging
    if (target && self->position.z() < kGrounded && ref.position.z() > 2.0 * kGrounded &&
      now_s - staging_start_ > kRecoverAfter && !recovered_.count(name))
    {
      recovered_.insert(name);
      RCLCPP_WARN(get_logger(), "%s is on the ground (crashed?): moved back to its start", name.c_str());
      gz_->setPose(name, poseAt(ref.position, self->yaw));
      gz_->enable(name, true);
    }
    commandDrone(name, agent, ref);
    const double d = (ref.position - self->position).norm();
    if (d >= st.tolerance || self->velocity.norm() >= st.max_speed) {
      ready = false;
      std::snprintf(buf, sizeof(buf), "%s at its start (%.1f m away)", name.c_str(), d);
      waiting.push_back(buf);
    }
  }
  auto stage_px4 = [&](Px4Vehicle & v, const std::optional<Eigen::Vector3d> & start, double tol) {
      const AgentState * self = state(v.name);
      if (!start) {
        return;
      }
      // A pursuer lying on the ground (crashed, maybe upside down) cannot take off: put it back
      // upright where it is, once per staging; the offboard node then re-arms and takes off.
      constexpr double kGroundedPx4 = 0.6, kRecoverPx4After = 5.0;  // [m], [s] of staging
      if (self && self->position.z() < kGroundedPx4 && start->z() > 2.0 * kGroundedPx4 &&
        now_s - staging_start_ > kRecoverPx4After && !recovered_.count(v.name))
      {
        recovered_.insert(v.name);
        RCLCPP_WARN(get_logger(), "%s is on the ground (crashed?): put back upright", v.name.c_str());
        Eigen::Vector3d p = self->position;
        p.z() = 0.3;
        gz_->setPose(v.name, poseAt(p, self->yaw));
      }
      if (!self || !px4Ready(v)) {
        ready = false;
        waiting.push_back("the pursuer (PX4) to take off");
        return;
      }
      Reference ref;
      ref.has_position = true;
      ref.position = *start;
      ref.has_yaw = true;
      ref.yaw = scenario_->pursuer.start_yaw;
      const auto & ps = scenario_->pursuer;
      if (&v == &pursuer_ && ps.face_target) {
        // Camera facing the target: heading from the pursuer start to the target start; the
        // staging only ends aligned (automatic acquisition starts with the target in the frame).
        if (const auto yaw = yawToTarget(*start, true)) {
          ref.yaw = facingYaw(*yaw, self->yaw, now_s);
          const double err = std::abs(scenario::wrapAngle(self->yaw - *yaw));
          if (err >= ps.yaw_tolerance) {
            ready = false;
            std::snprintf(buf, sizeof(buf), "the pursuer heading (%.1f deg off, tolerance %.1f)",
              err * 180.0 / M_PI, ps.yaw_tolerance * 180.0 / M_PI);
            waiting.push_back(buf);
          }
        }
      }
      commandPx4(v, *self, ref, pursuer_max_speed_);
      const double d = (*start - self->position).norm();
      if (d >= tol || self->velocity.norm() >= st.max_speed) {
        ready = false;
        std::snprintf(buf, sizeof(buf), "the pursuer at its start (%.1f m away)", d);
        waiting.push_back(buf);
      }
    };
  stage_px4(pursuer_, pursuer_.start, st.pursuer_tolerance);
  // Gimbal (when there is one, both topics fresh): the measured pitch at the command.
  constexpr double kGimbalFresh = 1.0, kGimbalTolerance = 3.0 * M_PI / 180.0;  // [s], [rad]
  const auto t_ros = now();
  if (gimbal_cmd_ && gimbal_meas_ && (t_ros - gimbal_cmd_->second).seconds() < kGimbalFresh &&
    (t_ros - gimbal_meas_->second).seconds() < kGimbalFresh)
  {
    const double err = std::abs(gimbal_meas_->first - gimbal_cmd_->first);
    if (err >= kGimbalTolerance) {
      ready = false;
      std::snprintf(buf, sizeof(buf), "the gimbal at its command (pitch %.1f deg, command %.1f deg)",
        gimbal_meas_->first * 180.0 / M_PI, gimbal_cmd_->first * 180.0 / M_PI);
      waiting.push_back(buf);
    }
  }
  if (!scenario_->parameters.empty()) {
    verifyParameters(now_s);
    if (!params_verified_) {
      ready = false;
      waiting.push_back("the run's parameters (" + params_mismatch_ + ")");
    }
  }
  if (!waiting.empty()) {
    std::string text = "staging: waiting for ";
    for (std::size_t i = 0; i < waiting.size(); ++i) {
      text += (i ? ", " : "") + waiting[i];
    }
    std::snprintf(buf, sizeof(buf), " (%.0f/%.0f s)", now_s - staging_start_, st.timeout);
    message_ = text + buf;
  }

  if (ready && staged_since_ < 0.0) {
    staged_since_ = now_s;
  } else if (!ready) {
    staged_since_ = -1.0;
  }
  if (staged_since_ >= 0.0 && now_s - staged_since_ >= st.settle) {
    beginRun(now_s);
  } else if (now_s - staging_start_ > st.timeout && params_verified_) {
    // Positions may be off after the timeout, but never the parameters: without them the run
    // would not be the variant it is named after (it keeps staging until they match).
    RCLCPP_WARN(get_logger(), "Staging incomplete after %.0f s: starting anyway", st.timeout);
    beginRun(now_s);
    message_ = "staging incomplete (timeout)";
  }
}

double ScenarioRunnerNode::facingYaw(double desired, double actual, double now_s)
{
  const double dt = yaw_correction_t_ < 0.0 ? 0.0 : std::clamp(now_s - yaw_correction_t_, 0.0, 0.2);
  yaw_correction_t_ = now_s;
  const double err = scenario::wrapAngle(desired - actual);
  // Only integrates near the heading target (PX4 is already turning when the error is large).
  if (std::abs(err) < 0.35) {
    yaw_correction_ = std::clamp(yaw_correction_ + 0.6 * err * dt, -0.5, 0.5);
  }
  return scenario::wrapAngle(desired + yaw_correction_);
}

std::optional<double> ScenarioRunnerNode::yawToTarget(const Eigen::Vector3d & from, bool use_start) const
{
  const auto & target = scenario_->pursuer.target;
  std::optional<Eigen::Vector3d> p;
  if (use_start) {
    if (const auto it = agents_.find(target); it != agents_.end()) {
      p = it->second.executor->startPoint();
    }
  }
  if (!p) {
    if (const AgentState * s = state(target)) {
      p = s->position;
    }
  }
  if (!p) {
    return std::nullopt;
  }
  const Eigen::Vector3d d = *p - from;
  if (d.head<2>().norm() < 0.5) {
    return std::nullopt;  // target vertically above the pursuer: undefined heading
  }
  return std::atan2(d.y(), d.x());
}

}  // namespace aero_pursuit
