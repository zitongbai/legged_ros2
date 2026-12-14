#include "legged_unitree_hardware/go2_traits.hpp"
#include "legged_unitree_hardware/unitree_topic_system.hpp"
#include "pluginlib/class_list_macros.hpp"
namespace legged
{
class Go2SystemInterface final : public UnitreeTopicSystem<go2::Traits> {};
}
PLUGINLIB_EXPORT_CLASS(legged::Go2SystemInterface, hardware_interface::SystemInterface)
