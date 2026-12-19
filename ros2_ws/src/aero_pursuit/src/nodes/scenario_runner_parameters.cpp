// Scenario parameters of the scenario runner: the values the scenario sets on other nodes
// (pursuit controller, estimator, ...) are applied through their parameter services and then
// verified while staging; a node that still differs from the scenario gets them set again.
#include "aero_pursuit/nodes/scenario_runner_node.hpp"
#include "scenario_runner_internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <variant>

namespace aero_pursuit
{
namespace
{
/// Scenario value -> parameter of the type declared by the node (5 in a double becomes 5.0).
std::optional<rclcpp::Parameter> toParameter(
  const std::string & name, rclcpp::ParameterType declared, const scenario::ParamValue & value)
{
  using T = rclcpp::ParameterType;
  const auto * d = std::get_if<double>(&value);
  const auto * i = std::get_if<std::int64_t>(&value);
  switch (declared) {
    case T::PARAMETER_DOUBLE:
      if (d) {return rclcpp::Parameter(name, *d);}
      if (i) {return rclcpp::Parameter(name, static_cast<double>(*i));}
      return std::nullopt;
    case T::PARAMETER_INTEGER:
      if (i) {return rclcpp::Parameter(name, *i);}
      if (d && std::floor(*d) == *d) {return rclcpp::Parameter(name, static_cast<std::int64_t>(*d));}
      return std::nullopt;
    case T::PARAMETER_DOUBLE_ARRAY:
      if (const auto * v = std::get_if<std::vector<double>>(&value)) {return rclcpp::Parameter(name, *v);}
      return std::nullopt;
    case T::PARAMETER_INTEGER_ARRAY:
      if (const auto * v = std::get_if<std::vector<double>>(&value)) {
        return rclcpp::Parameter(name, std::vector<std::int64_t>(v->begin(), v->end()));
      }
      return std::nullopt;
    case T::PARAMETER_STRING_ARRAY:
      if (const auto * v = std::get_if<std::vector<std::string>>(&value)) {return rclcpp::Parameter(name, *v);}
      return std::nullopt;
    default:
      break;
  }
  // Bool, string or not declared: the natural type of the value.
  return std::visit([&](const auto & v) {return std::optional<rclcpp::Parameter>(rclcpp::Parameter(name, v));}, value);
}

}  // namespace

void ScenarioRunnerNode::verifyParameters(double now_s)
{
  constexpr double kPeriod = 1.0;   // one round per second while staging
  constexpr double kTimeout = 3.0;  // a round still unanswered after this is abandoned
  // A reply that never comes (lost service response) used to leave the round pending for good:
  // staging then waited for the parameters until every run of the study timed out.
  if (params_checks_pending_ > 0 && now_s - params_check_t_ < kTimeout) {
    return;
  }
  if (params_checks_pending_ == 0 && now_s - params_check_t_ < kPeriod) {
    return;
  }
  if (params_checks_pending_ > 0) {
    RCLCPP_WARN(get_logger(), "parameter check: %d node(s) did not answer in %.0f s; asking again",
      params_checks_pending_, kTimeout);
  }
  params_checks_pending_ = 0;
  const unsigned round = ++params_round_id_;
  params_check_t_ = now_s;
  params_round_ok_ = true;
  params_round_text_.clear();
  auto finish_node = [this, round]() {
      if (round != params_round_id_) {
        return;  // an abandoned round
      }
      if (--params_checks_pending_ == 0) {
        params_verified_ = params_round_ok_;
        params_mismatch_ = params_round_text_;
      }
    };
  for (const auto & [node_name, values] : scenario_->parameters) {
    auto & client = param_clients_[node_name];
    if (!client) {
      client = std::make_shared<rclcpp::AsyncParametersClient>(this, node_name);
    }
    if (!client->service_is_ready()) {
      // This round failed, also for the nodes that answer (finish_node copies params_round_ok_).
      params_round_ok_ = false;
      params_round_text_ = node_name + " not available yet";
      params_verified_ = false;
      params_mismatch_ = params_round_text_;
      continue;  // the next round asks again
    }
    std::vector<std::string> names;
    for (const auto & kv : values) {
      names.push_back(kv.first);
    }
    ++params_checks_pending_;
    client->get_parameters(names,
      [this, node_name, values, client, finish_node, round](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        if (round != params_round_id_) {
          return;  // late answer of an abandoned round
        }
        std::vector<rclcpp::Parameter> fix;
        std::string first;  // this node's first mismatch (params_round_text_ may hold another node's)
        try {
          for (const auto & current : f.get()) {
            if (current.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
              continue;  // not declared by the node: nothing to compare (warned when applied)
            }
            const auto wanted = toParameter(current.get_name(), current.get_type(),
              values.at(current.get_name()));
            if (wanted && !(wanted->get_parameter_value() == current.get_parameter_value())) {
              if (first.empty()) {
                first = node_name + " " + current.get_name() + " = " +
                  current.value_to_string() + " (scenario: " + wanted->value_to_string() + ")";
              }
              if (params_round_ok_) {
                params_round_text_ = first;
              }
              params_round_ok_ = false;
              fix.push_back(*wanted);
            }
          }
        } catch (const std::exception & e) {
          params_round_ok_ = false;
          params_round_text_ = node_name + ": " + e.what();
        }
        if (!fix.empty()) {
          RCLCPP_WARN(get_logger(), "%s: %zu parameter(s) differ from the scenario (%s); set again",
            node_name.c_str(), fix.size(), first.c_str());
          client->set_parameters(fix);
        }
        finish_node();
      });
  }
}

void ScenarioRunnerNode::applyParameters(const std::vector<std::string> & only)
{
  if (only.empty()) {
    param_retry_count_ = 0;
    param_retry_timer_.reset();
    // A new run: nothing verified yet (staging waits for a matching round).
    params_verified_ = scenario_->parameters.empty();
    params_mismatch_ = "not checked yet";
    params_check_t_ = -1e9;
  }
  std::vector<std::string> pending;
  for (const auto & [node_name, values] : scenario_->parameters) {
    if (!only.empty() && std::find(only.begin(), only.end(), node_name) == only.end()) {
      continue;
    }
    auto & client = param_clients_[node_name];
    if (!client) {
      client = std::make_shared<rclcpp::AsyncParametersClient>(this, node_name);
    }
    if (!client->service_is_ready()) {
      pending.push_back(node_name);
      continue;
    }
    std::vector<std::string> names;
    for (const auto & kv : values) {
      names.push_back(kv.first);
    }
    // Queries the declared types and sends each value converted to them.
    client->get_parameters(names,
      [this, node_name, values, client](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        std::vector<rclcpp::Parameter> out;
        for (const auto & declared : f.get()) {
          const auto converted = toParameter(declared.get_name(), declared.get_type(),
            values.at(declared.get_name()));
          if (converted) {
            out.push_back(*converted);
          } else {
            RCLCPP_WARN(get_logger(), "%s: value of '%s' does not match the declared type",
              node_name.c_str(), declared.get_name().c_str());
          }
        }
        client->set_parameters(out,
          [this, node_name](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> r) {
            for (const auto & res : r.get()) {
              if (!res.successful) {
                RCLCPP_WARN(get_logger(), "%s refused a parameter: %s", node_name.c_str(), res.reason.c_str());
              }
            }
          });
      });
  }
  if (pending.empty()) {
    param_retry_timer_.reset();
    return;
  }
  constexpr int kMaxRetries = 30;  // 15 s
  if (++param_retry_count_ > kMaxRetries) {
    param_retry_timer_.reset();
    for (const auto & n : pending) {
      RCLCPP_WARN(get_logger(), "Parameters of %s not applied: node unavailable", n.c_str());
      message_ = n + " unavailable (parameters not applied)";
    }
    return;
  }
  param_retry_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this, pending]() {
      param_retry_timer_->cancel();
      if (scenario_) {
        applyParameters(pending);
      }
    });
}

}  // namespace aero_pursuit
