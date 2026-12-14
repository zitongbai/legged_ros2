/**
 * @file motor_crc_hg.hpp
 * @author xiaobaige (zitongbai@outlook.com)
 * @brief This file is copied from unitree_ros2 repository
 * @version 0.1
 * @date 2026-02-06
 *
 * @copyright Copyright (c) 2026
 *
 */

/*****************************************************************
 Copyright (c) 2020, Unitree Robotics.Co.Ltd. All rights reserved.
******************************************************************/

#ifndef _MOTOR_CRC_HG_H_
#define _MOTOR_CRC_HG_H_

#include <stdint.h>

#include <array>
#include <map>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "unitree_hg/msg/low_cmd.hpp"
#include "unitree_hg/msg/motor_cmd.hpp"

constexpr int kG1NumMotor = 29;

namespace legged::g1
{
typedef struct
{
  uint8_t mode;   // desired working mode
  float q;       // desired angle (unit: radian)
  float dq;      // desired velocity (unit: radian/second)
  float tau;     // desired output torque (unit: N.m)
  float Kp;      // desired position stiffness (unit: N.m/rad )
  float Kd;      // desired velocity stiffness (unit: N.m/(rad/s) )
  uint32_t reserve = 0;
} MotorCmd;   // motor control

typedef struct
{
  uint8_t modePr;
  uint8_t modeMachine;
  std::array<MotorCmd, 35> motorCmd;
  std::array<uint32_t, 4> reserve;
  uint32_t crc;
} LowCmd;

uint32_t crc32_core(uint32_t * ptr, uint32_t len);
void get_crc(unitree_hg::msg::LowCmd & msg);

}
#endif
