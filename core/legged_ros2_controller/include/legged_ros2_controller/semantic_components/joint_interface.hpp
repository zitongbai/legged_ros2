/**
 * @file joint_interface.hpp
 * @author xiaobaige (zitongbai@outlook.com)
 * @brief
 * @version 0.1
 * @date 2025-07-18
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <limits>
#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/macros.hpp"

#include "controller_interface/helpers.hpp"
#include "controller_interface/controller_interface.hpp"

#include "legged_ros2_control/legged_system_interface.hpp"

namespace legged
{

class JointInterface
{

public:
  explicit JointInterface(const std::vector<std::string> & joint_names)
  {
    // order of all values aligns with joint_names
    joint_num_ = joint_names.size();

    state_interface_names_.reserve(joint_num_ * 3); // 3 interfaces per joint: position, velocity, effort
    command_interface_names_.reserve(joint_num_ * 5); // 5 interfaces per joint: position, velocity, effort, kp, kd
    for (const auto & joint_name : joint_names) {
      state_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
      state_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
      state_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
    }
    for (const auto & joint_name : joint_names) {
      command_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
      command_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
      command_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
      command_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_KP);
      command_interface_names_.push_back(joint_name + "/" + hardware_interface::HW_IF_KD);
    }
  }

  ~JointInterface() = default;

  /// Assign loaned state interfaces from the hardware.
  /**
   * Assign loaned state interfaces on the controller start.
   *
   * \param[in] state_interfaces vector of interfaces provided by the controller.
   */
  bool assign_loaned_state_interfaces(
    std::vector<hardware_interface::LoanedStateInterface> & state_interfaces)
  {
    return controller_interface::get_ordered_interfaces<hardware_interface::LoanedStateInterface>(
      state_interfaces, state_interface_names_, "", state_interfaces_);
  }

  /// Assign loaned command interfaces from the hardware.
  /**
   * Assign loaned command interfaces on the controller start.
   * \param[in] command_interfaces vector of interfaces provided by the controller.
   */
  bool assign_loaned_command_interfaces(
    std::vector<hardware_interface::LoanedCommandInterface> & command_interfaces)
  {
    return controller_interface::get_ordered_interfaces<hardware_interface::LoanedCommandInterface>(
      command_interfaces, command_interface_names_, "", command_interfaces_);
  }

  /// Release loaned interfaces from the hardware.
  void release_interfaces() {state_interfaces_.clear(); command_interfaces_.clear();}

  /// Definition of state interface names for the component.
  /**
   * The function should be used in "state_interface_configuration()" of a controller to provide
   * standardized interface names semantic component.
   *
   * \default Default implementation defined state interfaces as "name/NR" where NR is number
   * from 0 to size of values;
   * \return list of strings with state interface names for the semantic component.
   */
  std::vector<std::string> get_state_interface_names()
  {
    return state_interface_names_;
  }

  /// Definition of command interface names for the component.
  /**
   * The function should be used in "command_interface_configuration()" of a controller to provide
   * standardized interface names semantic component.
   *
   * \default Default implementation defined command interfaces as "name/NR" where NR is number
   * from 0 to size of values;
   * \return list of strings with command interface names for the semantic component.
   */
  std::vector<std::string> get_command_interface_names()
  {
    return command_interface_names_;
  }


  bool read_positions(double * dst, size_t n) const {return read(dst, n, 0);}
  bool read_velocities(double * dst, size_t n) const {return read(dst, n, 1);}
  bool read_positions_f(float * dst, size_t n) const {return read(dst, n, 0);}
  bool read_velocities_f(float * dst, size_t n) const {return read(dst, n, 1);}

  template<typename T>
  bool write_command(
    const T * pos, const T * vel, const T * ff, const T * kp, const T * kd,
    size_t n)
  {
    if (!pos || !vel || !ff || !kp || !kd || n != joint_num_ ||
      command_interfaces_.size() != 5 * n)
    {
      return false;
    }
    for (size_t i = 0; i < n; ++i) {
      if (!std::isfinite(pos[i]) || !std::isfinite(vel[i]) || !std::isfinite(ff[i]) ||
        !std::isfinite(kp[i]) || !std::isfinite(kd[i]) || kp[i] < 0 || kd[i] < 0) {return false;}
    }
    for (size_t i = 0; i < n; ++i) {set(i, pos[i], vel[i], ff[i], kp[i], kd[i]);}
    return true;
  }

  bool write_damping_command(double kd)
  {
    if (command_interfaces_.size() != 5 * joint_num_ || !std::isfinite(kd) || kd < 0) {
      return false;
    }
    for (size_t i = 0; i < joint_num_; ++i) {set(i, 0, 0, 0, 0, kd);}
    return true;
  }

private:
  template<typename T>
  bool read(T * dst, size_t n, size_t offset) const
  {
    if (!dst || n != joint_num_ || state_interfaces_.size() != 3 * n) {return false;}
    for (size_t i = 0; i < n; ++i) {
      dst[i] = static_cast<T>(state_interfaces_[3 * i + offset].get().get_value());
      if (!std::isfinite(dst[i])) {return false;}
    }
    return true;
  }

  void set(size_t i, double q, double v, double ff, double kp, double kd)
  {
    command_interfaces_[5 * i].get().set_value(q);
    command_interfaces_[5 * i + 1].get().set_value(v);
    command_interfaces_[5 * i + 2].get().set_value(ff);
    command_interfaces_[5 * i + 3].get().set_value(kp);
    command_interfaces_[5 * i + 4].get().set_value(kd);
  }

  size_t joint_num_;

  std::vector<std::string> state_interface_names_;
  std::vector<std::string> command_interface_names_;

  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
  command_interfaces_;
};

}
