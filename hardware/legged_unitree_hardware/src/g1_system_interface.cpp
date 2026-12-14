#include "legged_unitree_hardware/g1_traits.hpp"
#include "legged_unitree_hardware/unitree_topic_system.hpp"
#include "pluginlib/class_list_macros.hpp"
namespace legged
{
class G1SystemInterface final : public UnitreeTopicSystem<g1::Traits> {};
}
PLUGINLIB_EXPORT_CLASS(legged::G1SystemInterface, hardware_interface::SystemInterface)
