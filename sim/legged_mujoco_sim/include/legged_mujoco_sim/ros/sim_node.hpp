#pragma once
#include "rclcpp/rclcpp.hpp"

namespace legged::sim
{
int interval(double dt, double rate);
void run(const rclcpp::Node::SharedPtr & node, bool headless);
}
