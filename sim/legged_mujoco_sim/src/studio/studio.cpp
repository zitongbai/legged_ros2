#include "legged_mujoco_sim/studio/studio.hpp"
#include "legged_mujoco_sim/studio/protocol.hpp"
#include <spawn.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

namespace legged::sim
{
namespace
{
struct Descriptor
{
  int fd;
  ~Descriptor() {if (fd >= 0) {close(fd);}}
};

void check(int error, const char * what)
{
  if (error) {throw std::system_error(error, std::generic_category(), what);}
}

struct Actions
{
  posix_spawn_file_actions_t value;
  Actions() {check(posix_spawn_file_actions_init(&value), "Studio spawn");}
  ~Actions() {posix_spawn_file_actions_destroy(&value);}
};
}  // namespace

Studio::Studio(const mjModel * model, bool has_scan, bool show_scan)
: state_(2 + mj_stateSize(model, mjSTATE_INTEGRATION) + 3 * wire::kMaxHits),
  show_scan_(has_scan && show_scan)
{
  std::string executable = std::string(STUDIO_PREFIX) + mj_versionString() +
    "/bin/legged_mujoco_studio";
  if (access(executable.c_str(), X_OK) != 0) {
    throw std::runtime_error(
            "Run scripts/setup/mujoco_studio.sh to build the C++ GUI, or use --headless.");
  }
  // Share the compiled robot + arena exactly once. No temporary files or second XML parser.
  Descriptor model_file{memfd_create("scene.mjb", MFD_CLOEXEC)};
  if (model_file.fd < 0) {check(errno, "Studio memfd");}
  auto model_arg = std::to_string(model_file.fd);
  auto path = "/proc/self/fd/" + model_arg;
  mj_saveModel(model, path.c_str(), nullptr, 0);
  int sockets[2];
  if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets) < 0) {
    check(errno, "Studio socketpair");
  }
  Descriptor parent{sockets[0]}, child{sockets[1]};
  Actions actions;
  // dup2 in the spawn file actions makes just these two descriptors survive exec.
  for (int fd : {model_file.fd, child.fd}) {
    check(posix_spawn_file_actions_adddup2(&actions.value, fd, fd), "Studio descriptor");
  }
  auto socket_arg = std::to_string(child.fd);
  std::string version = mj_versionString();
  std::string overlay = !has_scan ? "none" : (show_scan ? "on" : "off");
  char * args[] = {executable.data(), socket_arg.data(), model_arg.data(), version.data(),
    overlay.data(), nullptr};
  check(
    posix_spawn(&pid_, executable.c_str(), &actions.value, nullptr, args, environ), "Start Studio");
  fd_ = parent.fd;
  parent.fd = -1;
}

Studio::~Studio()
{
  close(fd_);
  if (pid_ <= 0) {return;}
  // Let Studio release the GL context, but bound shutdown even if the window is unresponsive.
  for (int i = 0; i < 150; ++i) {
    const auto result = waitpid(pid_, nullptr, WNOHANG);
    if (result == pid_ || (result < 0 && errno == ECHILD)) {return;}
    if (i == 100) {kill(pid_, SIGTERM);}
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  kill(pid_, SIGKILL);
  while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
}

bool Studio::synchronize(PhysicsEngine & physics, mjvPerturb & drag)
{
  // One request per frame. Studio waits for its reply, the simulator never waits for Studio.
  wire::Request input{};
  const auto received = recv(fd_, input.data(), sizeof(input), MSG_DONTWAIT | MSG_TRUNC);
  const auto now = std::chrono::steady_clock::now();
  if (received < 0 && (errno == EAGAIN || errno == EINTR)) {
    if (physics.held || now > deadline_) {drag.active = 0;}
    return true;
  }
  if (received == 1 && reinterpret_cast<char *>(input.data())[0] == 'Q') {return false;}
  if (received == 0) {throw std::runtime_error("Studio exited unexpectedly");}
  if (received < 0) {check(errno, "Studio receive");}
  if (received != sizeof(input) ||
    !std::all_of(input.begin(), input.end(), [](double v) {return std::isfinite(v);}) ||
    input[3] < 0 || input[3] >= physics.model()->nbody || input[4] < 0 || input[4] > 3)
  {
    throw std::runtime_error("Invalid Studio input");
  }

  if (input[1]) {
    physics.reset();
  } else {
    if (input[0] >= 0) {physics.held = input[0] != 0;}
    if (input[2] && physics.has_band()) {physics.band = !physics.band;}
  }
  mjv_defaultPerturb(&drag);
  if (!physics.held && input[3] > 0 && input[4]) {
    drag.select = static_cast<int>(input[3]);
    drag.active = static_cast<int>(input[4]);
    drag.localmass = input[5];
    mju_copy3(drag.refpos, &input[6]);
    mju_copy4(drag.refquat, &input[9]);
    mju_copy3(drag.refselpos, &input[13]);
    mju_copy3(drag.localpos, &input[16]);
    deadline_ = now + std::chrono::milliseconds(100);
  }
  state_[0] = physics.held;
  state_[1] = physics.band;
  mj_getState(physics.model(), physics.data(), state_.data() + 2, mjSTATE_INTEGRATION);
  show_scan_ = input[wire::kHeightFlag] != 0;
  if (!show_scan_ || physics.generation() != generation_) {
    hits_.clear();
    generation_ = physics.generation();
  }
  size_t used = state_.size() - 3 * wire::kMaxHits;
  const auto count = std::min(hits_.size(), wire::kMaxHits);
  for (size_t i = 0; i < count; ++i) {
    const auto & hit = hits_[i * hits_.size() / count];
    std::copy(hit.begin(), hit.end(), state_.data() + used);
    used += 3;
  }
  const auto size = used * sizeof(double);
  const auto sent = send(fd_, state_.data(), size, MSG_DONTWAIT | MSG_NOSIGNAL);
  if (sent < 0) {check(errno, "Studio send");}
  return true;
}
}  // namespace legged::sim
