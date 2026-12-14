// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <math.h>
#include <stdint.h>

namespace unitree
{
namespace common
{

// ***************************** Unitree Joystick Data Type ***************************** //
typedef union {
  struct
  {
    uint8_t R1 : 1;
    uint8_t L1 : 1;
    uint8_t Start : 1;
    uint8_t Select : 1;
    uint8_t R2 : 1;
    uint8_t L2 : 1;
    uint8_t f1 : 1;
    uint8_t f2 : 1;
    uint8_t A : 1;
    uint8_t B : 1;
    uint8_t X : 1;
    uint8_t Y : 1;
    uint8_t up : 1;
    uint8_t right : 1;
    uint8_t down : 1;
    uint8_t left : 1;
  } components;

  uint16_t value;
} BtnUnion;

typedef struct
{
  uint8_t head[2];
  BtnUnion btn;
  float lx;
  float rx;
  float ry;
  float L2;
  float ly;
} BtnDataStruct;

typedef union {
  BtnDataStruct RF_RX;
  uint8_t buff[40];
} REMOTE_DATA_RX;

}
}
