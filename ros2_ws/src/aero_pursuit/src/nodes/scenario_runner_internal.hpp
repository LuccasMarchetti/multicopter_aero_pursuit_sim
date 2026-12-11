// Helpers shared by the scenario runner's source files (scenario_runner_*.cpp): the state
// name used in logs and /scenario/status, and the model pose used to teleport/spawn drones.
#pragma once

#include "aero_pursuit/nodes/scenario_runner_node.hpp"

#include <cstdint>

namespace aero_pursuit
{

inline const char * stateName(uint8_t s)
{
  switch (s) {
    case msg::ScenarioStatus::IDLE: return "IDLE";
    case msg::ScenarioStatus::LOADED: return "LOADED";
    case msg::ScenarioStatus::STAGING: return "STAGING";
    case msg::ScenarioStatus::RUNNING: return "RUNNING";
    case msg::ScenarioStatus::PAUSED: return "PAUSED";
    case msg::ScenarioStatus::FINISHED: return "FINISHED";
    case msg::ScenarioStatus::ERROR: return "ERROR";
  }
  return "?";
}

inline sim::ModelPose poseAt(const Eigen::Vector3d & p, double yaw)
{
  sim::ModelPose pose;
  pose.position = p;
  pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return pose;
}

}  // namespace aero_pursuit
