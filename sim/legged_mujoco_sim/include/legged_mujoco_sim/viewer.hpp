#pragma once
#include <mutex>
#include "legged_mujoco_sim/physics_engine.hpp"

struct GLFWwindow;
namespace legged::sim
{
class Viewer
{
public:
  explicit Viewer(const PhysicsEngine & engine);
  ~Viewer();
  void synchronize(PhysicsEngine & engine, mjvPerturb & force);
  bool render();

private:
  void click(int button, int action, int mods);
  void move(double x, double y);
  GLFWwindow * window_{nullptr};
  const mjModel * model_;
  Data snapshot_, render_data_;
  mjvCamera camera_{};
  mjvOption options_{};
  mjvScene scene_{};
  mjrContext context_{};
  mjvPerturb drag_{}, pending_{};
  std::mutex mutex_;
  double x_{0}, y_{0}, last_click_{-1};
  bool reset_{false}, toggle_hold_{false}, toggle_band_{false};
  bool held_{true}, band_{false}, request_{false};
};
}  // namespace legged::sim
