#include "legged_mujoco_sim/viewer.hpp"
#include <algorithm>
#include <stdexcept>
#include <GLFW/glfw3.h>

namespace legged::sim
{
namespace
{
Viewer & self(GLFWwindow * w)
{
  return *static_cast<Viewer *>(glfwGetWindowUserPointer(w));
}
}

Viewer::Viewer(const PhysicsEngine & engine)
: model_(engine.model()), snapshot_(mj_makeData(model_), mj_deleteData),
  render_data_(mj_makeData(model_), mj_deleteData)
{
  if (!glfwInit()) {throw std::runtime_error("GLFW initialization failed. Use --headless.");}
  window_ = glfwCreateWindow(1100, 720, "Legged MuJoCo", nullptr, nullptr);
  if (!window_) {
    glfwTerminate();
    throw std::runtime_error("Cannot create OpenGL window. Use --headless.");
  }
  glfwMakeContextCurrent(window_);
  glfwSwapInterval(1);
  mjv_defaultFreeCamera(model_, &camera_);
  camera_.distance = 2.6;
  mjv_defaultOption(&options_);
  mjv_defaultPerturb(&drag_);
  mjv_defaultScene(&scene_);
  mjv_makeScene(model_, &scene_, 4096);
  mjr_defaultContext(&context_);
  mjr_makeContext(model_, &context_, mjFONTSCALE_150);
  mjv_copyData(snapshot_.get(), model_, engine.data());
  glfwSetWindowUserPointer(window_, this);
  glfwSetKeyCallback(
    window_, [](GLFWwindow * w, int key, int, int action, int) {
      if (action != GLFW_PRESS) {return;}
      auto & v = self(w);
      std::lock_guard<std::mutex> guard(v.mutex_);
      if (key == GLFW_KEY_ESCAPE) {glfwSetWindowShouldClose(w, true);}
      if (key == GLFW_KEY_BACKSPACE) {v.reset_ = true;}
      if (key == GLFW_KEY_B) {v.toggle_band_ = true;}
      if (key == GLFW_KEY_SPACE) {v.toggle_hold_ = true;}
    });
  glfwSetScrollCallback(
    window_, [](GLFWwindow * w, double, double dy) {
      auto & v = self(w);
      mjv_moveCamera(v.model_, mjMOUSE_ZOOM, 0, -0.05 * dy, &v.camera_);
    });
  glfwSetMouseButtonCallback(
    window_, [](GLFWwindow * w, int button, int action, int mods) {
      self(w).click(button, action, mods);
    });
  glfwSetCursorPosCallback(
    window_, [](GLFWwindow * w, double x, double y) {
      self(w).move(x, y);
    });
}

Viewer::~Viewer()
{
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  glfwDestroyWindow(window_);
  glfwTerminate();
}

void Viewer::click(int button, int action, int mods)
{
  glfwGetCursorPos(window_, &x_, &y_);
  if (action == GLFW_RELEASE) {
    drag_.active = 0;
    return;
  }
  int w, h;
  glfwGetWindowSize(window_, &w, &h);
  if (w <= 0 || h <= 0) {return;}
  if (button == GLFW_MOUSE_BUTTON_LEFT) {
    double now = glfwGetTime();
    if (now - last_click_ < 0.3) {
      mjtNum point[3], delta[3];
      int geom, flex, skin;
      auto * d = render_data_.get();
      int body = mjv_select(
        model_, d, &options_, double(w) / h, x_ / w, 1 - y_ / h,
        &scene_, point, &geom, &flex, &skin);
      drag_.select = std::max(body, 0);
      if (body > 0) {
        mju_sub3(delta, point, d->xpos + 3 * body);
        mju_mulMatTVec3(drag_.localpos, d->xmat + 9 * body, delta);
      }
    }
    last_click_ = now;
  }
  if ((mods & GLFW_MOD_CONTROL) && drag_.select > 0) {
    drag_.active = button == GLFW_MOUSE_BUTTON_RIGHT ? mjPERT_ROTATE : mjPERT_TRANSLATE;
    mjv_initPerturb(model_, render_data_.get(), &scene_, &drag_);
  }
}

void Viewer::move(double x, double y)
{
  int h;
  glfwGetWindowSize(window_, nullptr, &h);
  if (h <= 0) {return;}
  const double dx = (x - x_) / h, dy = (y - y_) / h;
  x_ = x;
  y_ = y;
  const bool shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;
  const bool left = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  const bool right = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
  if (!left && !right) {return;}
  const auto rotate = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  const auto translate = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  if (drag_.active) {
    mjv_movePerturb(model_, render_data_.get(), left ? translate : rotate, dx, dy, &scene_, &drag_);
  } else {
    mjv_moveCamera(model_, left ? rotate : translate, dx, dy, &camera_);
  }
}

void Viewer::synchronize(PhysicsEngine & engine, mjvPerturb & force)
{
  std::unique_lock<std::mutex> guard(mutex_, std::try_to_lock);
  if (!guard) {return;}
  if (reset_) {engine.reset();}
  if (toggle_band_ && engine.has_band()) {engine.band = !engine.band;}
  if (toggle_hold_) {engine.held = !engine.held;}
  reset_ = toggle_hold_ = toggle_band_ = false;
  held_ = engine.held;
  band_ = engine.band;
  force = pending_;
  if (request_) {
    mjv_copyData(snapshot_.get(), model_, engine.data());
    request_ = false;
  }
}

bool Viewer::render()
{
  bool held, band;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    mjv_copyData(render_data_.get(), model_, snapshot_.get());
    request_ = true;
    pending_ = drag_;
    held = held_;
    band = band_;
  }
  mjrRect rect{};
  glfwGetFramebufferSize(window_, &rect.width, &rect.height);
  mjv_updateScene(model_, render_data_.get(), &options_, &drag_, &camera_, mjCAT_ALL, &scene_);
  mjr_render(rect, &scene_, &context_);
  mjr_overlay(
    mjFONT_NORMAL, mjGRID_TOPLEFT, rect,
    held ? "HELD   Space: run" : "RUNNING   Space: hold",
    band ? "B: band ON   Backspace: reset" : "B: band OFF   Backspace: reset", &context_);
  glfwSwapBuffers(window_);
  glfwPollEvents();
  return !glfwWindowShouldClose(window_);
}
}  // namespace legged::sim
