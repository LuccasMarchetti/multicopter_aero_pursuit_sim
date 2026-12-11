// Actuation of the scenario runner: velocity commands to the scripted drones and the PX4
// vehicles, the drone set (SetDrones service), lifting, spawning and teleporting the models,
// and switching the pursuit controller and the perception on and off.
#include "aero_pursuit/nodes/scenario_runner_node.hpp"
#include "scenario_runner_internal.hpp"

#include "aero_pursuit/common/frames.hpp"

#include <algorithm>
#include <cmath>

namespace aero_pursuit
{
namespace
{
using scenario::AgentState;
using scenario::Reference;

}  // namespace

// -- actuation -------------------------------------------------------------------------

double ScenarioRunnerNode::targetSpeedScale()
{
  // Requested speed: the scenario field when it fixes one (unless the live parameter was moved
  // during the run), else the live parameter; 0 = the plan's own speeds.
  const double live = get_parameter("target_speed").as_double();
  const double fixed = scenario_ ? scenario_->target_speed : 0.0;
  double wanted = fixed > 0.0 && !(live_speed_override_ && live > 0.0) ? fixed : live;
  if (wanted <= 0.0) {
    target_scale_ = 1.0;
    return 1.0;
  }
  // The plan speed of the pursued drone at the last step (unscaled): the clock runs wanted/nominal
  // times faster so it flies at `wanted` m/s. Stopped (hover, a knot hold): keep the last scale.
  if (target_nominal_speed_ > 0.2) {
    target_scale_ = std::clamp(wanted / target_nominal_speed_, 0.05, 20.0);
  }
  return target_scale_;
}

void ScenarioRunnerNode::commandDrone(
  const std::string & name, Agent & agent, const Reference & ref, double speed_scale)
{
  const AgentState * self = state(name);
  if (!self) {
    return;
  }
  agent.reference = ref.has_position ? std::optional<Eigen::Vector3d>(ref.position) : std::nullopt;
  scenario::TrackerGains gains = agent.gains;
  gains.max_speed *= std::max(1.0, speed_scale);  // the scenario's cap scales with the plan
  gains.max_yaw_rate *= std::max(1.0, speed_scale);
  const auto cmd = scenario::trackReference(ref, *self, gains);
  // The multicopter velocity controller (gz-sim LeeVelocityController, and the Isaac copy) turns
  // the command into the world frame with the full body rotation R, not only the heading: sending
  // heading-frame velocities, a target pitched by θ to accelerate was commanded to sink at
  // v·sin θ (metres lost in every acceleration). R⁻¹·v makes it fly the world velocity asked.
  gz_->publishTwist(name, self->attitude.conjugate() * cmd.velocity, cmd.yaw_rate);
}

void ScenarioRunnerNode::commandPx4(
  Px4Vehicle & v, const AgentState & self, const Reference & ref, double max_speed)
{
  scenario::TrackerGains g = default_gains_;
  g.max_speed = max_speed;
  const auto cmd = scenario::trackReference(ref, self, g);
  TrajectorySetpoint sp;
  sp.position = {NAN, NAN, NAN};
  const Eigen::Vector3d v_ned = frames::enuToNed(cmd.velocity);
  sp.velocity = {static_cast<float>(v_ned.x()), static_cast<float>(v_ned.y()), static_cast<float>(v_ned.z())};
  sp.acceleration = {NAN, NAN, NAN};
  sp.jerk = {NAN, NAN, NAN};
  // Rumo ENU -> NED: psi_ned = pi/2 - psi_enu.
  sp.yaw = ref.has_yaw ? static_cast<float>(scenario::wrapAngle(M_PI_2 - ref.yaw)) : NAN;
  sp.yawspeed = NAN;
  sp.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  v.pub->publish(sp);
}

bool ScenarioRunnerNode::px4Ready(const Px4Vehicle & v) const
{
  return v.offboard_state == "HOLD" || v.offboard_state == "EXTERNAL";
}

void ScenarioRunnerNode::holdAll()
{
  for (auto & [name, agent] : agents_) {
    if (agent.present) {
      gz_->publishTwist(name, Eigen::Vector3d::Zero(), 0.0);
    }
  }
}

void ScenarioRunnerNode::onSetDrones(const SetDrones::Request & req, SetDrones::Response & res)
{
  const auto poses = gz_->poses();
  const double t = now().seconds();
  std::vector<std::string> kept_by_scenario;
  for (const auto & d : base_drones_) {
    const bool wanted = std::find(req.present.begin(), req.present.end(), d.name) != req.present.end();
    const bool present = poses.count(d.name) > 0;
    if (wanted) {
      res.present.push_back(d.name);
      if (!present) {
        gz_->spawn(d.name, d.model, sim::withNamespace(catalog_.at(d.model).sdf, d.name), poseAt(d.spawn, 0.0));
        base_enable_until_[d.name] = t + 5.0;
        base_liftoff_until_[d.name] = t + 20.0;
        base_respawned_.insert(d.name);
        RCLCPP_INFO(get_logger(), "Base drone %s spawned", d.name.c_str());
      }
    } else if (present) {
      if (agents_.count(d.name)) {
        kept_by_scenario.push_back(d.name);  // the loaded scenario flies it
        res.present.push_back(d.name);
        continue;
      }
      gz_->remove(d.name);
      preexisting_.erase(d.name);
      base_respawned_.erase(d.name);
      RCLCPP_INFO(get_logger(), "Drone-base %s removido", d.name.c_str());
    }
  }
  res.success = true;
  res.message = kept_by_scenario.empty() ? "ok" : "kept (used by the scenario):";
  for (const auto & n : kept_by_scenario) {
    res.message += " " + n;
  }
}

void ScenarioRunnerNode::liftBaseDrones(double now_s)
{
  if (!base_liftoff_started_) {  // first tick: every base drone (spawned by the world launcher)
    base_liftoff_started_ = true;
    for (const auto & d : base_drones_) {
      base_liftoff_until_[d.name] = now_s + 30.0;
      base_enable_until_.emplace(d.name, now_s + 10.0);
    }
  }
  for (auto it = base_liftoff_until_.begin(); it != base_liftoff_until_.end();) {
    const auto & name = it->first;
    const auto base = std::find_if(base_drones_.begin(), base_drones_.end(),
        [&name](const BaseDrone & d) {return d.name == name;});
    const AgentState * self = state(name);
    if (now_s > it->second || agents_.count(name) || base == base_drones_.end()) {
      it = base_liftoff_until_.erase(it);  // timed out, or a scenario flies it now
      continue;
    }
    if (!self) {
      ++it;  // not spawned yet
      continue;
    }
    if (self->position.z() < base->spawn.z() - 0.1) {
      gz_->publishTwist(name, Eigen::Vector3d(0.0, 0.0, 0.8), 0.0);  // climb to the spawn height
      ++it;
    } else {
      gz_->publishTwist(name, Eigen::Vector3d::Zero(), 0.0);  // hover there
      it = base_liftoff_until_.erase(it);
    }
  }
}

void ScenarioRunnerNode::enableTargets()
{
  for (const auto & [name, agent] : agents_) {
    if (agent.present) {
      gz_->enable(name, true);
    }
  }
}

void ScenarioRunnerNode::drainSpawnResults()
{
  std::vector<std::pair<std::string, bool>> results;
  {
    std::lock_guard<std::mutex> lock(spawn_mutex_);
    results.swap(spawn_results_);
  }
  for (const auto & [name, ok] : results) {
    if (!ok) {
      RCLCPP_WARN(get_logger(), "Failed to spawn %s (retrying)", name.c_str());
      spawn_pending_.erase(name);
    } else if (agents_.count(name)) {
      spawned_.insert(name);
    } else {
      // Reply arrived after the unload/scenario switch: do not leave an orphan.
      spawn_pending_.erase(name);
      gz_->remove(name);
    }
  }
}

void ScenarioRunnerNode::spawnMissing()
{
  if (pose_stamp_ <= 0.0) {
    return;  // No poses yet: cannot know what already exists in the world
  }
  constexpr double kSpawnRetry = 15.0;
  const double t = now().seconds();
  int k = 0;
  for (auto & [name, agent] : agents_) {
    ++k;
    const auto pending = spawn_pending_.find(name);
    if (agent.present || (pending != spawn_pending_.end() && t - pending->second < kSpawnRetry)) {
      continue;
    }
    const auto & spec = agent.executor->spec();
    const auto & entry = catalog_.at(spec.model);
    const Eigen::Vector3d at = spec.spawn.value_or(
      agent.executor->startPoint().value_or(Eigen::Vector3d(-5.0, 2.5 * k, 1.0)));
    spawn_pending_[name] = t;
    gz_->spawn(name, spec.model, sim::withNamespace(entry.sdf, name), poseAt(at, 0.0),
      [this, name](bool ok) {
        std::lock_guard<std::mutex> lock(spawn_mutex_);
        spawn_results_.emplace_back(name, ok);
      });
  }
}

void ScenarioRunnerNode::teleportToSpawn()
{
  for (auto & [name, agent] : agents_) {
    if (const auto & spawn = agent.executor->spec().spawn; spawn && agent.present) {
      gz_->setPose(name, poseAt(*spawn, 0.0));
      gz_->publishTwist(name, Eigen::Vector3d::Zero(), 0.0);
    }
  }
}

void ScenarioRunnerNode::setPursuit(bool enabled)
{
  if (!pursuit_enable_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "pursuit_controller_node/enable unavailable");
    return;
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = enabled;
  pursuit_enable_->prune_pending_requests();
  pursuit_enable_->async_send_request(req);
}

void ScenarioRunnerNode::configurePerception(bool running)
{
  const auto & ps = scenario_->pursuer;
  msg::TargetTfCmd tf_cmd;
  tf_cmd.target_frame = ps.target;
  tf_cmd.enable_tf_tracking = running && ps.detection == "omniscient";
  pub_tf_cmd_->publish(tf_cmd);
  // Tracker cleared on every run; with automatic acquisition target_acquisition
  // reinitializes it on seeing RUNNING on /scenario/status.
  pub_selection_->publish(sensor_msgs::msg::RegionOfInterest());
}

}  // namespace aero_pursuit
