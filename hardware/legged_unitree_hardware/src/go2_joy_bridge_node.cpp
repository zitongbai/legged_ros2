#include "legged_unitree_hardware/joy_bridge.hpp"
#include "unitree_go/msg/wireless_controller.hpp"
int main(int argc, char ** argv)
{
  using Msg = unitree_go::msg::WirelessController;
  return legged::run_bridge<Msg>(
    argc, argv, "go2_joy_bridge", "/wirelesscontroller", [](const Msg & m) {
      unitree::common::BtnDataStruct data{};
      data.btn.value = m.keys;
      data.lx = m.lx;
      data.ly = m.ly;
      data.rx = m.rx;
      data.ry = m.ry;
      return data;
    });
}
