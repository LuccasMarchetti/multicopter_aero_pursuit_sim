// Scenario runner node: construction (parameters, topics, services, world backend), the
// scenario commands (load/start/stop/unload), the periodic loop and the run phases (begin,
// running, end). Staging, drones, scenario parameters and outputs are in scenario_runner_*.cpp.
#include "aero_pursuit/nodes/scenario_runner_node.hpp"
#include "scenario_runner_internal.hpp"

#include "aero_pursuit/scenario/scenario_io.hpp"
#include "aero_pursuit/sim/ros_world.hpp"
#ifdef AERO_HAVE_GZ
#include "aero_pursuit/sim/gz_world.hpp"
#endif

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace aero_pursuit
{
namespace
{
namespace fs = std::filesystem;
using scenario::AgentState;
using scenario::Reference;

constexpr double kStatusPeriod = 0.2;   ///< /scenario/status a 5 Hz
constexpr double kEnablePeriod = 1.0;   ///< Resend of the velocity controllers' enable
constexpr double kAutostartWait = 120.0;

std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("could not open " + path);
  }
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

}  // namespace

ScenarioRunnerNode::ScenarioRunnerNode(const rclcpp::NodeOptions & options)
: Node("scenario_runner", options)
{
  const auto world = declare_parameter<std::string>("world_name", "lawn");
  const auto world_backend = declare_parameter<std::string>("world_backend", "gz");
  world_frame_ = declare_parameter<std::string>("world_frame", world);
  // false when the simulator publishes /tf of every model itself (Isaac Sim, isaac_world.launch.xml).
  publish_model_tf_ = declare_parameter<bool>("publish_model_tf", true);
  scenario_dir_ = declare_parameter<std::string>("scenario_dir", "");
  auto models_dir = declare_parameter<std::string>("models_dir", "");
  const auto catalog = declare_parameter<std::vector<std::string>>(
    "model_catalog", {"x3:x3:0.35", "x4:x4:0.45", "tiltrotor:tiltrotor:0.6", "x5:x5:0.4"});
  const double rate = declare_parameter<double>("rate_hz", 20.0);
  autostart_file_ = declare_parameter<std::string>("autostart_file", "");
  variant_ = declare_parameter<std::string>("variant", "");
  executor_config_.transit_speed = declare_parameter<double>("transit_speed", 3.0);
  executor_config_.transit_threshold = declare_parameter<double>("transit_threshold", 1.5);
  default_gains_.position_gain = declare_parameter<double>("position_gain", 1.2);
  default_gains_.yaw_gain = declare_parameter<double>("yaw_gain", 1.5);
  default_gains_.max_yaw_rate = declare_parameter<double>("max_yaw_rate", 1.2);
  pursuer_max_speed_ = declare_parameter<double>("pursuer_max_speed", 4.0);
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = "Speed of the pursued drone along its plan [m/s]; 0 = the plan's (or the scenario "
      "target_speed). Same paths; the other targets keep pace on the same clock. Live.";
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = 0.0;
    range.to_value = 15.0;
    range.step = 0.0;
    d.floating_point_range.push_back(range);
    declare_parameter<double>("target_speed", 0.0, d);
    // Only a change while a run is going counts as overriding a scenario that fixes the speed:
    // values set before (the GCS re-applies the remembered slider when the node appears, maybe
    // after the scenario loaded) would silently replace the speed of every run.
    speed_param_cb_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        for (const auto & p : params) {
          if (p.get_name() == "target_speed") {
            live_speed_override_ = state_ == Status::RUNNING || state_ == Status::PAUSED;
          }
        }
      });
  }
  start_accel_ = std::max(0.0, declare_parameter<double>("target_start_accel", 3.0));  // [m/s²], 0 = step
  velocity_filter_ = std::clamp(declare_parameter<double>("velocity_filter", 0.4), 0.05, 1.0);
  publish_tf_ = declare_parameter<bool>("publish_tf", true);

  if (models_dir.empty()) {
    models_dir = ament_index_cpp::get_package_share_directory("aero_pursuit") + "/gz_models";
  }
  for (const auto & entry : catalog) {
    // "<chave>:<pasta>:<raio>"
    std::stringstream ss(entry);
    std::string key, dir, radius;
    std::getline(ss, key, ':');
    std::getline(ss, dir, ':');
    std::getline(ss, radius, ':');
    try {
      // The ROS world (Isaac Sim) builds its own geometry from the key: the SDF is optional.
      std::string sdf;
      try {
        sdf = readFile(models_dir + "/" + dir + "/model.sdf");
      } catch (const std::exception &) {
        if (world_backend != "ros") {
          throw;
        }
      }
      catalog_[key] = {sdf, radius.empty() ? 0.4 : std::stod(radius)};
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Catalog: model '%s' ignored (%s)", key.c_str(), e.what());
    }
  }

  if (world_backend == "ros") {
    gz_ = std::make_unique<sim::RosWorld>(*this, world);
  } else {
#ifdef AERO_HAVE_GZ
    gz_ = std::make_unique<sim::GzWorld>(world);
#else
    throw std::runtime_error("world_backend '" + world_backend + "' unavailable (built without Gazebo): use ros");
#endif
  }
  if (!gz_->subscribePoses()) {
    throw std::runtime_error("could not subscribe to the world poses " + world);
  }
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  pub_status_ = create_publisher<Status>("/scenario/status", latched);
  pub_paths_ = create_publisher<visualization_msgs::msg::MarkerArray>("/scenario/paths", latched);
  pub_source_ = create_publisher<std_msgs::msg::String>("/scenario/source", latched);
  pub_tf_cmd_ = create_publisher<msg::TargetTfCmd>("/target_tf_cmd", 10);
  pub_selection_ = create_publisher<sensor_msgs::msg::RegionOfInterest>("/target_selection", 10);
  sub_detection_ = create_subscription<msg::TargetDetection>(
    "/target_detection", rclcpp::SensorDataQoS(), [this](const msg::TargetDetection & d) {
      target_confirmed_ = target_confirmed_ || d.status == msg::TargetDetection::CONFIRMED;
    });
  sub_gimbal_cmd_ = create_subscription<sensor_msgs::msg::JointState>(
    "/gimbal/joint_command", 10, [this](const sensor_msgs::msg::JointState & m) {
      if (!m.position.empty()) {
        gimbal_cmd_ = {m.position[0], now()};
      }
    });
  sub_gimbal_state_ = create_subscription<sensor_msgs::msg::JointState>(
    "/gimbal/joint_states", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState & m) {
      for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
        if (m.name[i] == "gimbal_pitch_joint") {
          gimbal_meas_ = {m.position[i], now()};
        }
      }
    });
  pursuit_enable_ = create_client<std_srvs::srv::SetBool>("/pursuit_controller_node/enable");

  pursuer_.pub = create_publisher<TrajectorySetpoint>("/offboard/trajectory_setpoint", 10);
  pursuer_.sub_state = create_subscription<std_msgs::msg::String>(
    "/offboard_control/state", latched,
    [this](const std_msgs::msg::String & m) {pursuer_.offboard_state = m.data;});

  for (const auto & entry : declare_parameter<std::vector<std::string>>("base_drones",
    {"X3:x3:5:2:1", "X4:x4:5:-2:1", "Tiltrotor:tiltrotor:5:-4:1", "X5:x5:5:4:1"}))
  {
    // "<name>:<catalog key>:<x>:<y>:<z>" (same as launch_gz_and_drones.sh)
    std::stringstream ss(entry);
    std::vector<std::string> f;
    for (std::string item; std::getline(ss, item, ':');) {
      f.push_back(item);
    }
    if (f.size() != 5 || !catalog_.count(f[1])) {
      RCLCPP_WARN(get_logger(), "base_drones: invalid entry '%s'", entry.c_str());
      continue;
    }
    base_drones_.push_back({f[0], f[1], Eigen::Vector3d(std::stod(f[2]), std::stod(f[3]), std::stod(f[4]))});
  }
  srv_drones_ = create_service<SetDrones>(
    "~/set_drones", [this](const std::shared_ptr<SetDrones::Request> req, std::shared_ptr<SetDrones::Response> res) {
      onSetDrones(*req, *res);
    });

  srv_command_ = create_service<Command>(
    "~/command", [this](const std::shared_ptr<Command::Request> req, std::shared_ptr<Command::Response> res) {
      onCommand(*req, *res);
    });

  period_ = 1.0 / std::max(rate, 1.0);
  timer_ = create_timer(std::chrono::duration<double>(period_), [this] {tick();});
  publishStatus();

  if (!autostart_file_.empty()) {
    const double t0 = now().seconds();
    autostart_timer_ = create_wall_timer(std::chrono::seconds(1), [this, t0]() {
        try {
          if (!scenario_) {
            load(readFile(resolvePath(autostart_file_)), variant_);
          }
          if (px4Ready(pursuer_) || now().seconds() - t0 > kAutostartWait) {
            start();
            autostart_timer_->cancel();
          }
        } catch (const std::exception & e) {
          transition(Status::ERROR, e.what());
          autostart_timer_->cancel();
        }
      });
  }
}

// -- comandos ------------------------------------------------------------------------

void ScenarioRunnerNode::onCommand(const Command::Request & req, Command::Response & res)
{
  try {
    const auto text = !req.yaml.empty() ? req.yaml :
      (!req.path.empty() ? readFile(resolvePath(req.path)) : std::string());
    if (req.command == "load") {
      if (text.empty()) {throw std::runtime_error("load needs 'yaml' or 'path'");}
      load(text, req.variant);
    } else if (req.command == "start") {
      if (!text.empty()) {load(text, req.variant);}
      start();
    } else if (req.command == "stop") {
      stop("interrompido");
    } else if (req.command == "pause") {
      if (state_ != Status::RUNNING) {throw std::runtime_error("nothing running");}
      paused_at_ = now().seconds();
      setPursuit(false);
      holdAll();
      transition(Status::PAUSED, "pausado");
    } else if (req.command == "resume") {
      if (state_ != Status::PAUSED) {throw std::runtime_error("not paused");}
      run_start_ += now().seconds() - paused_at_;
      if (engaged_) {setPursuit(true);}
      transition(Status::RUNNING, "retomado");
    } else if (req.command == "unload") {
      unload();
    } else {
      throw std::runtime_error("unknown command: " + req.command);
    }
    res.success = true;
    res.message = std::string(stateName(state_)) + (message_.empty() ? "" : ": " + message_);
  } catch (const std::exception & e) {
    res.success = false;
    res.message = e.what();
  }
}

std::string ScenarioRunnerNode::resolvePath(const std::string & path) const
{
  if (fs::path(path).is_absolute() || scenario_dir_.empty()) {
    return path;
  }
  return (fs::path(scenario_dir_) / path).string();
}

void ScenarioRunnerNode::load(const std::string & yaml_text, const std::string & variant)
{
  scenario::Scenario s = scenario::parseScenario(yaml_text);  // Throws before touching the state
  for (const auto & d : s.drones) {
    if (!catalog_.count(d.model)) {
      throw std::runtime_error("drone " + d.name + ": model '" + d.model + "' not in the catalog");
    }
  }
  if (state_ == Status::RUNNING || state_ == Status::STAGING || state_ == Status::PAUSED) {
    stop("replaced by " + s.name);
  }
  // Removes what this node spawned and the new scenario does not use.
  drainSpawnResults();
  std::set<std::string> wanted;
  for (const auto & d : s.drones) {
    wanted.insert(d.name);
  }
  for (auto it = spawned_.begin(); it != spawned_.end();) {
    if (!wanted.count(*it)) {
      gz_->remove(*it);
      it = spawned_.erase(it);
    } else {
      ++it;
    }
  }

  executor_config_.pursuer_frame = s.pursuer.frame;
  agents_.clear();
  for (const auto & d : s.drones) {
    Agent a;
    a.gains = default_gains_;
    a.gains.max_speed = d.max_speed;
    a.executor = std::make_unique<scenario::AgentExecutor>(d, executor_config_);
    agents_.emplace(d.name, std::move(a));
  }
  pursuer_plan_.reset();
  if (!s.pursuer.plan.empty()) {
    scenario::DroneSpec p;
    p.name = s.pursuer.frame;
    p.plan = s.pursuer.plan;
    pursuer_plan_ = std::make_unique<scenario::AgentExecutor>(p, executor_config_);
  }
  pursuer_.name = s.pursuer.frame;
  pursuer_.start = s.pursuer.start;
  live_speed_override_ = false;  // a live target_speed set before this scenario does not count

  variant_ = variant;
  scenario_ = std::move(s);
  std_msgs::msg::String source;
  source.data = yaml_text;
  pub_source_->publish(source);
  run_index_ = 0;
  spawnMissing();
  publishPaths();
  transition(Status::LOADED, "loaded: " + scenario_->name +
    " (" + std::to_string(agents_.size()) + " drones)");
}

void ScenarioRunnerNode::start()
{
  if (!scenario_) {
    throw std::runtime_error("no scenario loaded");
  }
  if (state_ == Status::RUNNING || state_ == Status::STAGING) {
    throw std::runtime_error("already running");
  }
  run_index_ = 1;
  const double t = now().seconds();
  staging_start_ = t;
  recovered_.clear();
  staged_since_ = -1.0;
  setPursuit(false);
  configurePerception(false);
  teleportToSpawn();
  applyParameters();
  transition(Status::STAGING, "run 1/" + std::to_string(scenario_->repeat) + ": staging");
}

void ScenarioRunnerNode::stop(const std::string & reason)
{
  if (!scenario_) {
    return;
  }
  setPursuit(false);
  configurePerception(false);
  holdAll();
  transition(Status::LOADED, reason);
}

void ScenarioRunnerNode::unload()
{
  stop("unloaded");
  drainSpawnResults();
  // Everything the scenario spawned: confirmed, in transit or present in the world without
  // belonging to the base world (e.g. spawned before a world reset).
  std::set<std::string> doomed = spawned_;
  for (const auto & [name, t] : spawn_pending_) {
    doomed.insert(name);
  }
  for (const auto & [name, agent] : agents_) {
    if (!preexisting_.count(name)) {
      doomed.insert(name);
    }
  }
  for (const auto & name : doomed) {
    gz_->remove(name);
  }
  RCLCPP_INFO(get_logger(), "Unloaded: %zu models removed", doomed.size());
  spawned_.clear();
  spawn_pending_.clear();
  agents_.clear();
  pursuer_plan_.reset();
  scenario_.reset();
  publishPaths();
  transition(Status::IDLE, "no scenario");
}

// -- loop ----------------------------------------------------------------------------

void ScenarioRunnerNode::updateStates()
{
  double stamp = 0.0;
  const auto poses = gz_->poses(&stamp);
  if (stamp + 0.5 < pose_stamp_) {
    world_.agents.clear();  // Mundo reiniciado
    state_stamp_.clear();
  }
  pose_stamp_ = stamp;
  for (const auto & [name, pose] : poses) {
    AgentState & s = world_.agents[name];
    double & last = state_stamp_[name];
    if (last > 0.0 && stamp > last) {
      const Eigen::Vector3d v = (pose.position - s.position) / (stamp - last);
      s.velocity = velocity_filter_ * v + (1.0 - velocity_filter_) * s.velocity;
    }
    if (stamp > last) {
      last = stamp;
    }
    s.position = pose.position;
    s.yaw = sim::yawOf(pose.orientation);
    s.attitude = pose.orientation.normalized();
  }
  for (auto & [name, agent] : agents_) {
    agent.present = poses.count(name) > 0;
    if (agent.present) {
      // Present without having been spawned by this node: base-world model (X3, X4,
      // Tiltrotor...) reused, kept on unload.
      if (!spawned_.count(name) && !spawn_pending_.count(name)) {
        preexisting_.insert(name);
      }
      spawn_pending_.erase(name);
    }
  }
}

const AgentState * ScenarioRunnerNode::state(const std::string & name) const
{
  return world_.find(name);
}

void ScenarioRunnerNode::tick()
{
  const double t = now().seconds();
  if (last_tick_ >= 0.0 && t < last_tick_ - 0.5) {
    // Simulation time went back (world reset): the current run loses its meaning.
    if (state_ == Status::RUNNING || state_ == Status::STAGING || state_ == Status::PAUSED) {
      stop("mundo reiniciado");
    }
    // spawned_ is kept: if the models vanished, spawnMissing spawns them again;
    // if they stayed, unload still removes them.
  }
  last_tick_ = t;
  drainSpawnResults();
  updateStates();
  const bool resend = t - last_enable_ >= kEnablePeriod;
  if (resend) {
    last_enable_ = t;
    for (auto it = base_enable_until_.begin(); it != base_enable_until_.end();) {
      gz_->enable(it->first, true);  // first messages may precede gz-transport discovery
      it = t > it->second ? base_enable_until_.erase(it) : std::next(it);
    }
  }
  if (scenario_ && resend) {
    enableTargets();
    if (state_ == Status::LOADED || state_ == Status::STAGING) {
      spawnMissing();
    }
  }
  liftBaseDrones(t);
  switch (state_) {
    case Status::STAGING: stepStaging(t); break;
    case Status::RUNNING: stepRunning(t); break;
    default:
      // Stopped: the zero command goes once on the transition (holdAll); repeating it here
      // would fight the joystick/training after the scenario ends.
      break;
  }
  if (publish_tf_) {
    publishTransforms();
  }
  if (t - last_status_ >= kStatusPeriod || t < last_status_) {
    publishStatus();
  }
}

void ScenarioRunnerNode::beginRun(double now_s)
{
  pursuer_hold_.reset();
  run_start_ = now_s;
  elapsed_ = 0.0;
  target_clock_ = 0.0;
  target_nominal_speed_ = 0.0;
  target_scale_ = 1.0;
  engaged_ = false;
  target_confirmed_ = false;
  for (auto & [name, agent] : agents_) {
    agent.executor->reset();
  }
  if (pursuer_plan_) {
    pursuer_plan_->reset();
  }
  configurePerception(true);
  transition(Status::RUNNING, "run " + std::to_string(run_index_) + "/" +
    std::to_string(scenario_->repeat) + " (" + runId() + ")");
}

void ScenarioRunnerNode::stepRunning(double now_s)
{
  // Measured step (simulation time): the timer does not fire at exactly rate_hz (~21 vs 20 Hz
  // seen with Isaac), and a fixed period made the target plans run that much faster.
  const double prev = elapsed_;
  elapsed_ = now_s - run_start_;
  const double dt = std::clamp(elapsed_ - prev, 0.0, 4.0 * period_);
  // Target plans on their own clock: speeding up changes how fast, not where (no jumps when the
  // scale changes in flight).
  double scale = targetSpeedScale();
  // Soft start: from rest the target speed rises at most at target_start_accel. A reference that
  // starts at full speed makes the target pitch to its limit and sink metres (slow vertical loop).
  if (start_accel_ > 0.0) {
    const double v_full = scale * target_nominal_speed_;
    if (v_full > 0.2) {  // a hover/hold (or the first tick, speed not known yet) keeps its clock
      scale *= std::min(1.0, elapsed_ * start_accel_ / v_full);
    }
  }
  target_clock_ += dt * scale;
  bool all_done = true;
  for (auto & [name, agent] : agents_) {
    const AgentState * self = state(name);
    if (!agent.present || !self) {
      continue;
    }
    auto cmd = agent.executor->update(target_clock_, dt * scale, *self, world_);
    if (name == scenario_->pursuer.target) {
      target_nominal_speed_ = cmd.reference.velocity.norm();  // plan speed (per unit of plan time)
    }
    cmd.reference.velocity *= scale;  // d/dt = scale · d/dτ
    all_done = all_done && agent.executor->finished();
    commandDrone(name, agent, cmd.reference, scale);
  }

  const auto & ps = scenario_->pursuer;
  if (!engaged_) {
    if (pursuer_plan_) {
      if (const AgentState * self = state(pursuer_.name); self && px4Ready(pursuer_)) {
        const auto cmd = pursuer_plan_->update(elapsed_, dt, *self, world_);
        commandPx4(pursuer_, *self, cmd.reference, pursuer_max_speed_);
      }
    } else if (ps.face_target) {
      // No patrol: holds position and follows the target in yaw until engaging (ROI in the frame).
      if (const AgentState * self = state(pursuer_.name); self && px4Ready(pursuer_)) {
        if (!pursuer_hold_) {
          pursuer_hold_ = self->position;
        }
        Reference ref;
        ref.has_position = true;
        ref.position = *pursuer_hold_;
        if (const auto yaw = yawToTarget(self->position, false)) {
          ref.has_yaw = true;
          ref.yaw = facingYaw(*yaw, self->yaw, now_s);
        }
        commandPx4(pursuer_, *self, ref, pursuer_max_speed_);
      }
    }
    if (elapsed_ >= ps.engage_after && (!ps.engage_on_detection || target_confirmed_ ||
      ps.detection == "omniscient"))
    {
      engaged_ = true;
      setPursuit(true);
      message_ = "pursuit enabled";
    }
  }

  // End: time, plans completed or capture.
  if (scenario_->duration > 0.0 && elapsed_ >= scenario_->duration) {
    endRun(now_s, "time up");
  } else if (scenario_->duration <= 0.0 && all_done && !agents_.empty()) {
    endRun(now_s, "plans finished");
  } else if (scenario_->capture_radius > 0.0) {
    const AgentState * p = state(pursuer_.name);
    const AgentState * tg = state(ps.target);
    if (p && tg && (p->position - tg->position).norm() < scenario_->capture_radius) {
      endRun(now_s, "capture");
    }
  }
}

void ScenarioRunnerNode::endRun(double now_s, const std::string & reason)
{
  setPursuit(false);
  configurePerception(false);
  RCLCPP_INFO(get_logger(), "Run %s ended: %s (%.1f s)", runId().c_str(), reason.c_str(), elapsed_);
  if (run_index_ < scenario_->repeat) {
    // Publishes the end of this run before switching the run_id (the recorder closes the bag).
    transition(Status::STAGING, reason);
    ++run_index_;
    staging_start_ = now_s;
    recovered_.clear();
    staged_since_ = -1.0;
    teleportToSpawn();
    applyParameters();
    message_ = reason + "; run " + std::to_string(run_index_) + "/" +
      std::to_string(scenario_->repeat) + ": staging";
    publishStatus();
  } else {
    holdAll();
    transition(Status::FINISHED, reason);
  }
}

void ScenarioRunnerNode::transition(uint8_t state, const std::string & message)
{
  if (state != state_) {
    RCLCPP_INFO(get_logger(), "Scenario: %s -> %s %s", stateName(state_), stateName(state), message.c_str());
  }
  state_ = state;
  message_ = message;
  publishStatus();
}

}  // namespace aero_pursuit

RCLCPP_COMPONENTS_REGISTER_NODE(aero_pursuit::ScenarioRunnerNode)
