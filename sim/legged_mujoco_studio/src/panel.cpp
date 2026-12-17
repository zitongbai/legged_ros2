#include "panel.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <imgui.h>
#include "studio/ux/interaction.h"

namespace
{
std::string label(std::string name)
{
  for (const std::string suffix : {"_controller", "_static"}) {
    if (name.ends_with(suffix)) {name.resize(name.size() - suffix.size());}
  }
  std::replace(name.begin(), name.end(), '_', ' ');
  if (!name.empty()) {name[0] = std::toupper(static_cast<unsigned char>(name[0]));}
  return name;
}

void arrow(std::vector<mjvGeom> & markers, const wire::Pose & p, double z, bool place)
{
  const mjtNum from[] = {p.x, p.y, z + .08};
  const mjtNum to[] = {p.x + .6 * std::cos(p.yaw), p.y + .6 * std::sin(p.yaw), z + .08};
  const float rgba[] = {place ? .1f : 1.f, place ? .9f : .55f, place ? 1.f : .08f, 1.f};
  auto & geom = markers.emplace_back();
  mjv_initGeom(&geom, mjGEOM_ARROW, nullptr, nullptr, nullptr, rgba);
  mjv_connector(&geom, mjGEOM_ARROW, .04, from, to);
}

// Project onto the horizontal plane through the initial pick. Crossing a
// stair riser while dragging must not change the requested heading.
void heading(const mjrCamera & view, float u, float v, float aspect,
             double height, wire::Pose & pose)
{
  const double h = view.frustum_top - view.frustum_bottom;
  const double w = view.frustum_width ? view.frustum_width : .5 * aspect * h;
  const double dx = view.frustum_center + (2 * u - 1) * w;
  const double dy = view.frustum_top - v * h;
  mjtNum origin[3], ray[3], up[3], right[3];
  std::copy_n(view.pos, 3, origin);
  std::copy_n(view.forward, 3, ray);
  std::copy_n(view.up, 3, up);
  mju_cross(right, ray, up);
  if (!view.orthographic) {mju_scl3(ray, ray, view.frustum_near);}
  mju_addToScl3(view.orthographic ? origin : ray, up, dy);
  mju_addToScl3(view.orthographic ? origin : ray, right, dx);
  if (std::abs(ray[2]) < 1e-9) {return;}
  const double t = (height - origin[2]) / ray[2];
  const double x = origin[0] + t * ray[0] - pose.x;
  const double y = origin[1] + t * ray[1] - pose.y;
  if (t > 0 && std::hypot(x, y) > .02) {pose.yaw = std::atan2(y, x);}
}
}  // namespace

void Panel::draw(const wire::Reply & reply, wire::Request & request)
{
  auto & io = ImGui::GetIO();
  const auto & status = reply.status;
  const std::string mode = status.mode;
  const bool ready = mode == "hold" || mode == "pose" || mode == "velocity";
  const float unit = ImGui::GetFontSize();
  ImGui::SetNextWindowPos({unit, ImGui::GetFrameHeight() + unit}, ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSizeConstraints({18 * unit, 0}, {18 * unit, io.DisplaySize.y * .87f});
  if (ImGui::Begin("Robot", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::BeginDisabled(reply.pending);
    if (ImGui::Button(tool_ == Tool::Place ? "Cancel place" : "Place Robot")) {
      if (tool_ == Tool::Place) {cancel();} else {
        tool_ = Tool::Place;
        request.prepare = true;
      }
    }
    if (reply.teleop) {
      ImGui::SameLine();
      ImGui::BeginDisabled(!ready);
      if (ImGui::Button(tool_ == Tool::Goal ? "Cancel pick" : "Set Goal")) {
        if (tool_ == Tool::Goal) {cancel();} else {tool_ = Tool::Goal;}
      }
      ImGui::EndDisabled();
    }
    if (reply.pending) {ImGui::TextWrapped("Releasing controllers...");}
    if (*reply.notice) {ImGui::TextWrapped("%s", reply.notice);}
    if (selecting()) {
      ImGui::TextWrapped("Left drag on terrain to set heading. Right click to cancel.");
      if (dragging_) {
        ImGui::Text("%.2f, %.2f  /  %.0f deg", pose_.x, pose_.y, pose_.yaw * 180 / mjPI);
      }
    }
    ImGui::EndDisabled();
    if (reply.teleop) {
      ImGui::Separator();
      ImGui::TextUnformatted(status.count ? "Controllers" : "Waiting for teleop...");
      ImGui::BeginDisabled(reply.pending || selecting());
      for (int i = 0; i < status.count; ++i) {
        const auto & item = status.controllers[i];
        std::string state = item.state;
        bool active = state == "active";
        ImGui::PushID(i);
        ImGui::BeginDisabled(state != "inactive" && state != "off");
        if (ImGui::Button(label(item.name).c_str(), {8 * unit, 0})) {request.binding = item.binding;}
        ImGui::EndDisabled();
        if (state != "off") {ImGui::SameLine();}
        if (active) {
          ImGui::TextColored({.33f, .93f, .68f, 1}, "active");
        } else if (state != "off") {ImGui::TextDisabled("%s", item.state);}
        ImGui::PopID();
      }
      if (status.gears > 0) {
        ImGui::Separator();
        int linear = status.linear, angular = status.angular;
        ImGui::Text("Linear   %.2f m/s", status.speed);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderInt("##linear", &linear, 1, status.gears)) {request.linear = linear;}
        ImGui::Text("Angular  %.2f rad/s", status.turn);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderInt("##angular", &angular, 1, status.gears)) {request.angular = angular;}
        ImGui::TextDisabled("W A S D  move    Q E  turn");
      }
      ImGui::EndDisabled();
      if (ImGui::Button("Stop", {-1, 0})) {
        cancel();
        request.stop = true;
      }
      if (!mode.empty()) {ImGui::Text("Goal   %s", status.mode);}
      if (ready) {
        const auto & p = status.pose;
        ImGui::Text("%.2f, %.2f  /  %.0f deg", p.x, p.y, p.yaw * 180 / mjPI);
      }
      if (*status.message) {ImGui::TextWrapped("%s", status.message);}
    }
  }
  ImGui::End();
  if (request.reset || (tool_ == Tool::Goal && !ready)) {cancel();}
  constexpr ImGuiKey keys[] = {ImGuiKey_W, ImGuiKey_S, ImGuiKey_A,
                               ImGuiKey_D, ImGuiKey_Q, ImGuiKey_E};
  uint8_t down = 0;
  for (size_t i = 0; i < std::size(keys); ++i) {
    if (ImGui::IsKeyDown(keys[i])) {down |= 1 << i;}
  }
  inhibited_ &= down;
  if (io.WantCaptureKeyboard || io.AppFocusLost || io.KeyCtrl || reply.pending ||
      selecting() || request.stop || request.binding || request.reset || reply.held) {
    inhibited_ = down;
  }
  request.directions = down & ~inhibited_;
}

void Panel::pick(const mjModel * model, const mjData * data, const mjrCamera & view, float aspect,
                 const wire::Reply & reply, wire::Request & request, std::vector<mjvGeom> & markers)
{
  const auto & io = ImGui::GetIO();
  if (std::string(reply.status.mode) == "pose") {
    const auto & p = reply.status.pose;
    const mjtNum start[] = {p.x, p.y, 20}, down[] = {0, 0, -1};
    constexpr mjtByte terrain[mjNGROUP] = {1};
    int geom;
    double dist = mj_ray(model, data, start, down, terrain, 1, -1, &geom, nullptr);
    if (dist >= 0) {arrow(markers, p, 20 - dist, false);}
  }
  if (!selecting() || reply.pending) {return;}
  if (io.AppFocusLost || ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {cancel(); return;}
  const float u = io.MousePos.x / io.DisplaySize.x, v = io.MousePos.y / io.DisplaySize.y;
  const bool valid = !io.WantCaptureMouse && u >= 0 && u <= 1 && v >= 0 && v <= 1;
  if (valid && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
    mjvOption options;
    mjv_defaultOption(&options);
    std::fill_n(options.geomgroup, mjNGROUP, 0);
    options.geomgroup[0] = 1;
    auto hit = mujoco::studio::Pick(model, data, view, u, v, aspect, &options);
    if (hit.geom < 0 || hit.dist < 0) {return;}
    pose_ = {hit.point[0], hit.point[1], 0};
    height_ = hit.point[2];
    dragging_ = true;
  }
  if (!dragging_) {return;}
  if (valid) {heading(view, u, v, aspect, height_, pose_);}
  arrow(markers, pose_, height_, tool_ == Tool::Place);
  if (ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
    if (valid) {
      request.place = tool_ == Tool::Place;
      request.goal = tool_ == Tool::Goal;
      request.pose = pose_;
    }
    cancel();
  }
}
