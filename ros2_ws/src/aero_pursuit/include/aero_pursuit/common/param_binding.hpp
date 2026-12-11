#pragma once

#include <rclcpp/rclcpp.hpp>

#include <functional>
#include <initializer_list>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace aero_pursuit
{

/// Runtime-changeable parameters of a node, listed once.
///
/// Without it, every node repeats the parameter name twice: once in declare_parameter() in the
/// constructor and once more in an if/else chain of its on-set-parameters callback. With it, the
/// constructor says in one line what a parameter is and what happens when it changes:
///
///   // in the class:            ParamBinding params_{*this};
///   // in the constructor:
///   params_.bind<double>("reset_timeout", reset_timeout_, 1.0);           // member follows it
///   kf_model_ = params_.declare<std::string>("kf_model", "cv",
///     [this](const std::string & v) {kf_model_ = v;},                      // on change
///     desc, [](const std::string & v) {                                    // validator
///       return v == "cv" || v == "singer" ? "" : "invalid kf_model: '" + v + "' (cv|singer)";
///     });
///   // in the on-set-parameters callback:
///   auto result = params_.apply(params);   // validates the whole batch, then applies it
///   if (!result.successful) {return result;}
///   ... node-specific things that depend on the batch (ParamBinding::contains) ...
///
/// What it does NOT do:
///  - register the callback: the node still calls add_on_set_parameters_callback() itself, after
///    its declarations, exactly as before (a callback registered earlier would run on every
///    later declare_parameter);
///  - parameters read only at construction (topics, frames, model paths): they stay plain
///    declare_parameter() and changing them at run time keeps having no effect;
///  - names it does not know are accepted untouched (same as the old if/else chains).
///
/// A rejected batch: every validator runs before any value is applied, so a rejected batch
/// changes nothing (neither the ROS parameter store nor the node members).
class ParamBinding
{
public:
  using Descriptor = rcl_interfaces::msg::ParameterDescriptor;
  using Result = rcl_interfaces::msg::SetParametersResult;

  explicit ParamBinding(rclcpp::Node & node)
  : node_(node) {}

  /// Declares `name` and returns its initial value (default or launch/yaml override), like
  /// declare_parameter<T>(). Afterwards, every accepted change calls `on_change(new value)`.
  /// `validator` (optional) returns "" to accept or the reason text to reject a new value.
  /// The constructor decides what to do with the returned initial value: on_change is NOT
  /// called for it.
  template<typename T>
  T declare(
    const std::string & name, const T & default_value, std::function<void(const T &)> on_change,
    const Descriptor & descriptor = Descriptor(),
    std::function<std::string(const T &)> validator = nullptr)
  {
    Entry e;
    e.apply = [on_change](const rclcpp::Parameter & p) {on_change(p.get_value<T>());};
    if (validator) {
      e.check = [validator](const rclcpp::Parameter & p) {return validator(p.get_value<T>());};
    }
    entries_[name] = std::move(e);
    return node_.declare_parameter<T>(name, default_value, descriptor);
  }

  /// Shorthand for the common case: `member` takes the initial value now and every new value
  /// later (converted with static_cast, e.g. a double parameter into a float member).
  template<typename T, typename M>
  void bind(
    const std::string & name, M & member, const T & default_value,
    const Descriptor & descriptor = Descriptor())
  {
    M * m = &member;
    member = static_cast<M>(declare<T>(
        name, default_value, [m](const T & v) {*m = static_cast<M>(v);}, descriptor));
  }

  /// For the on-set-parameters callback: runs the validators of every known parameter in the
  /// batch (first rejection wins, with its reason), then the on_change of each one, in the
  /// order of the batch.
  Result apply(const std::vector<rclcpp::Parameter> & params) const
  {
    Result result;
    result.successful = true;
    for (const auto & p : params) {
      const auto it = entries_.find(p.get_name());
      if (it != entries_.end() && it->second.check) {
        std::string reason = it->second.check(p);
        if (!reason.empty()) {
          result.successful = false;
          result.reason = std::move(reason);
          return result;
        }
      }
    }
    for (const auto & p : params) {
      const auto it = entries_.find(p.get_name());
      if (it != entries_.end()) {
        it->second.apply(p);
      }
    }
    return result;
  }

  /// True if the batch has any of `names` (e.g. "did a filter parameter change?").
  static bool contains(
    const std::vector<rclcpp::Parameter> & params, std::initializer_list<const char *> names)
  {
    for (const auto & p : params) {
      for (const char * n : names) {
        if (p.get_name() == n) {
          return true;
        }
      }
    }
    return false;
  }

private:
  struct Entry
  {
    std::function<void(const rclcpp::Parameter &)> apply;
    std::function<std::string(const rclcpp::Parameter &)> check;  ///< empty: always accepted
  };

  rclcpp::Node & node_;
  std::map<std::string, Entry> entries_;
};

}  // namespace aero_pursuit
