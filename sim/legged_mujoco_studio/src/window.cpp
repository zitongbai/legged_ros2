#include "window.hpp"

#include <SDL.h>
#include <X11/extensions/Xrandr.h>
#include <backends/imgui_impl_sdl2.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

WindowPrefs window_prefs()
{
  if (SDL_Init(SDL_INIT_VIDEO) != 0) {throw std::runtime_error(SDL_GetError());}
  // Studio 4.1.0 always multiplies the window arguments by display 0's DPI.
  const float dpi = std::max(1.f, ImGui_ImplSDL2_GetContentScaleForDisplay(0));
  SDL_Rect screen{};
  SDL_GetDisplayBounds(0, &screen);
  SDL_Quit();

  // SDL2 reports the output mode. With fractional scaling, the X11 desktop
  // coordinates used for sizing windows can be much larger on each monitor.
  if (Display * display = XOpenDisplay(nullptr)) {
    int count = 0;
    auto * monitors =
      XRRGetMonitors(display, DefaultRootWindow(display), True, &count);
    for (int i = 0; i < count; ++i) {
      const auto & r = monitors[i];
      if (r.primary) {
        screen = {r.x, r.y, r.width, r.height};
        break;
      }
    }
    if (monitors) {XRRFreeMonitors(monitors);}
    XCloseDisplay(display);
  }
  if (!screen.w || !screen.h) {
    throw std::runtime_error("Cannot read display size");
  }
  const float scale = std::clamp(std::round(screen.h / 350.f) / 4.f, 1.f, 3.f);
  return {int(screen.w * .86 / dpi), int(screen.h * .84 / dpi), scale};
}
