// Studio window for the simulation process. Only the parent advances physics.
// Rendering follows MuJoCo 4.1.0 studio/app.cc (Apache-2.0).
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>
#include <imgui.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/imgui_bridge.h"
#include "render/filament/support/renderer.h"
#include "studio/hal/window.h"
#include "studio/io/resources.h"
#include "studio/render/model_scene.h"
#include "studio/ux/camera_control.h"
#include "studio/ux/interaction.h"
#include "studio/ux/theme.h"
#include "legged_mujoco_sim/studio/protocol.hpp"
#include "window.hpp"

namespace
{
namespace studio = mujoco::studio;
using mujoco::Renderer;

namespace wire = legged::sim::wire;
using wire::Request;

bool synchronize(int fd, const Request & request, std::vector<double> & state,
                 std::span<const double> & hits)
{
  const auto base = state.size() - 3 * wire::kMaxHits;
  const auto bytes = static_cast<ssize_t>(state.size() * sizeof(double));
  if (send(fd, request.data(), sizeof(request), MSG_NOSIGNAL) < 0) {
    if (errno == EPIPE || errno == ECONNRESET) {return false;}
    throw std::runtime_error("Studio request failed");
  }
  const auto received = recv(fd, state.data(), bytes, MSG_TRUNC);
  if (received == 0 || (received < 0 && errno == ECONNRESET)) {return false;}
  if (received < static_cast<ssize_t>(base * sizeof(double)) || received > bytes ||
      (received - base * sizeof(double)) % (3 * sizeof(double)) != 0) {
    throw std::runtime_error("Invalid Studio state packet");
  }
  hits = {state.data() + base, received / sizeof(double) - base};
  return true;
}

// These are render-only decorations. Use the same ray intersections as the policy scan.
void height_markers(std::span<const double> hits, std::vector<mjvGeom> & markers)
{
  markers.resize(hits.size() / 3);
  constexpr mjtNum size[] = {0.027, 0.027, 0.027};
  for (size_t i = 0; i < markers.size(); ++i) {
    const double * point = hits.data() + 3 * i;
    const float t = std::clamp(static_cast<float>(point[2]) / 0.65f, 0.f, 1.f);
    // Cyan through green to orange, with a fixed scale so the colors stay stable.
    const float rgba[] = {std::min(1.f, 2.f * t), 1.f - 0.8f * t * t,
                          std::max(0.f, 1.f - 2.f * t), 1.f};
    mjv_initGeom(&markers[i], mjGEOM_SPHERE, size, point, nullptr, rgba);
    markers[i].pos[2] += 0.012f;
  }
}

Renderer::View ui_view(Renderer & renderer, int width, int height)
{
  Renderer::View view;
  view.scene = renderer.GetSceneHandle("ui");
  view.shadows = view.reflections = view.post_processing = view.haze = view.skybox = false;
  auto & camera = view.camera;
  camera.orthographic = true;
  camera.pos[2] = 1;
  camera.forward[2] = -1;
  camera.up[1] = 1;
  camera.frustum_center = camera.frustum_width = width / 2.f;
  camera.frustum_far = 1;
  camera.frustum_bottom = height;
  return view;
}

Request controls(bool held, bool band, double time, bool has_scan, bool & show_scan)
{
  auto & io = ImGui::GetIO();
  bool toggle = false, reset = false, toggle_band = false;
  if (!io.WantCaptureKeyboard) {
    toggle = ImGui::IsKeyPressed(ImGuiKey_Space, false);
    reset = ImGui::IsKeyPressed(ImGuiKey_Backspace, false);
    toggle_band = ImGui::IsKeyPressed(ImGuiKey_B, false);
    if (has_scan && ImGui::IsKeyPressed(ImGuiKey_H, false)) {show_scan = !show_scan;}
    if (io.KeyCtrl) {
      const int delta = int(ImGui::IsKeyPressed(ImGuiKey_Equal)) -
        int(ImGui::IsKeyPressed(ImGuiKey_Minus));
      io.FontGlobalScale = std::clamp(io.FontGlobalScale + 0.1f * delta, 0.5f, 3.f);
    }
  }
  studio::SetupTheme(studio::GuiTheme::kDark);
  if (ImGui::BeginMainMenuBar()) {
    toggle |= ImGui::SmallButton(held ? " Run " : "Pause");
    reset |= ImGui::SmallButton("Reset");
    ImGui::Separator();
    ImGui::Text(
      "%s    %.2f s    Band %s [B]    %.0f FPS",
      held ? "HELD" : "RUNNING", time, band ? "ON" : "OFF", io.Framerate);
    if (has_scan) {
      ImGui::Separator();
      ImGui::Checkbox("Height scan [H]", &show_scan);
    }
    ImGui::EndMainMenuBar();
  }
  Request request{toggle ? double(!held) : -1., double(reset), double(toggle_band)};
  request[wire::kHeightFlag] = show_scan;
  return request;
}

void display(int fd, mjModel * model, bool has_scan, bool show_scan)
{
  std::unique_ptr<mjData, decltype(& mj_deleteData)> data(mj_makeData(model), mj_deleteData);
  if (!data) {throw std::runtime_error("Cannot allocate Studio mjData");}
  std::vector<double> state(2 + mj_stateSize(model, mjSTATE_INTEGRATION) + 3 * wire::kMaxHits);
  std::span<const double> hits;
  std::vector<mjvGeom> markers;
  Request request{-1.};
  request[wire::kHeightFlag] = show_scan;
  const auto prefs = window_prefs();
  studio::Window window("MuJoCo Studio | ros2_control", prefs.width, prefs.height,
    {.gfx_mode = studio::GraphicsMode::FilamentOpenGl});
  ImGui::GetIO().FontGlobalScale = prefs.font_scale;
  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.native_window = window.GetNativeWindowHandle();
  config.graphics_api = mjGRAPHICS_API_OPENGL;
  config.software_rendering = false;
  Renderer renderer(config);
  mujoco::ImguiBridge ui(renderer.GetContext(), renderer.GetScene("ui"));
  studio::ModelScene scene(renderer.GetContext(), renderer.GetScene("robot"), model);
  mjvCamera camera;
  mjv_defaultFreeCamera(model, &camera);
  mjvOption options;
  mjv_defaultOption(&options);
  mjvPerturb perturb;
  mjv_defaultPerturb(&perturb);
  std::array<Renderer::View, 2> views;
  auto & view = views[0];
  view.scene = renderer.GetSceneHandle("robot");
  view.headlight = Renderer::View::Headlight();
  std::copy_n(model->vis.headlight.diffuse, 3, view.headlight->color);
  view.reflections = false;

  bool first_frame = true;
  while (window.NewFrame() == studio::Window::Status::kRunning) {
    if (ImGui::IsKeyPressed(ImGuiKey_Escape)) {
      window.EndFrame();
      break;
    }
    if (!synchronize(fd, request, state, hits)) {
      window.EndFrame();
      return;
    }
    mj_setState(model, data.get(), state.data() + 2, mjSTATE_INTEGRATION);
    mj_forward(model, data.get());
    request = controls(state[0], state[1], data->time, has_scan, show_scan);
    if (ImGui::IsKeyPressed(ImGuiKey_R)) {mjv_defaultFreeCamera(model, &camera);}
    studio::MoveCameraWithMouse(model, &camera, false, studio::ReadImGuiCameraInput());
    const int w = window.GetDrawableWidth(), h = window.GetDrawableHeight();
    if (w > 0 && h > 0) {
      height_markers(show_scan ? hits : std::span<const double>{}, markers);
      scene.Sync(model, data.get(), {0, 0, w, h}, &options, &perturb, &camera, markers);
      ui.Update();
      view.headlight->intensity = scene.GetHeadlightIntensity();
      view.camera = studio::ViewCamera(model, data.get(), &camera, window.GetDrawableAspectRatio());
      views[1] = ui_view(renderer, w, h);
      renderer.ResizeRenderTarget(Renderer::kWindowRenderTarget, w, h);
      renderer.Render(views);
    }
    window.EndFrame();
    window.Present();
    if (first_frame) {
      std::fprintf(
        stderr, "Studio ready: %d motors, %dx%d, scale %.2f\n",
        int(model->nu), w, h, prefs.font_scale);
      first_frame = false;
    }
  }
  send(fd, "Q", 1, MSG_NOSIGNAL);
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 5 || mj_version() != mjVERSION_HEADER ||
      std::string(argv[3]) != mj_versionString())
    {
      throw std::runtime_error("Launch Studio from the matching legged_mujoco_sim");
    }
    std::signal(SIGINT, SIG_IGN);
    studio::RegisterProviders();
    const int fd = std::stoi(argv[1]);
    const int model_fd = std::stoi(argv[2]);
    const auto path = "/proc/self/fd/" + std::to_string(model_fd);
    std::unique_ptr<mjModel, decltype(& mj_deleteModel)> model(
      mj_loadModel(path.c_str(), nullptr), mj_deleteModel);
    close(model_fd);
    if (!model) {throw std::runtime_error("Cannot read simulator model");}
    const std::string overlay = argv[4];
    display(fd, model.get(), overlay != "none", overlay == "on");
    close(fd);
    return 0;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "Studio: %s\n", error.what());
    return 1;
  }
}
