#include "legged_unitree_hardware/joy_bridge.hpp"
#include "unitree_hg/msg/low_state.hpp"
int main(int argc, char ** argv)
{
  using Msg = unitree_hg::msg::LowState;
  return legged::run_bridge<Msg>(
    argc, argv, "g1_joy_bridge", "/lowstate", [](const Msg & m) {
      unitree::common::BtnDataStruct data{};
      static_assert(sizeof(data) <= sizeof(m.wireless_remote));
      std::memcpy(&data, m.wireless_remote.data(), sizeof(data));
      return data;
    });
}
