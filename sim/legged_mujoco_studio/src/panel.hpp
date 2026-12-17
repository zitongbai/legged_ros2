#pragma once
#include <vector>
#include <mujoco/mujoco.h>
#include "legged_mujoco_sim/studio/protocol.hpp"

namespace wire = legged::sim::wire;

class Panel
{
public:
  bool selecting() const {return tool_ != Tool::Camera;}
  void cancel() {tool_ = Tool::Camera; dragging_ = false;}
  void draw(const wire::Reply & reply, wire::Request & request);
  void pick(const mjModel * model, const mjData * data, const mjrCamera & view, float aspect,
            const wire::Reply & reply, wire::Request & request, std::vector<mjvGeom> & markers);

private:
  enum class Tool {Camera, Place, Goal};
  Tool tool_{Tool::Camera};
  bool dragging_{};
  wire::Pose pose_;
  double height_{};
  uint8_t inhibited_{};
};
