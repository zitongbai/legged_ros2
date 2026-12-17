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
#include <cstdio>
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
: state_(mj_stateSize(model, mjSTATE_INTEGRATION) + 3 * wire::kMaxHits),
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

void Studio::apply(PhysicsEngine & physics, const wire::Request & request)
{
  if (request.reset) {
    physics.reset();
  } else if (request.place) {
    const auto & p = request.pose;
    if (!physics.place(p.x, p.y, p.yaw)) {
      std::snprintf(reply.notice, sizeof(reply.notice), "No terrain or foot contact spheres");
    }
  }
}

bool Studio::synchronize(PhysicsEngine & physics)
{
  new_frame = false;
  wire::Request frame;
  const auto received = recv(fd_, &frame, sizeof(frame), MSG_DONTWAIT | MSG_TRUNC);
  if (received < 0 && (errno == EAGAIN || errno == EINTR)) {return true;}
  if (received == 1 && *reinterpret_cast<char *>(&frame) == 'Q') {return false;}
  if (received == 0) {throw std::runtime_error("Studio exited unexpectedly");}
  if (received < 0) {check(errno, "Studio receive");}
  if (received != sizeof(frame) || !std::isfinite(frame.pose.x) ||
    !std::isfinite(frame.pose.y) || !std::isfinite(frame.pose.yaw))
  {
    throw std::runtime_error("Invalid Studio input. Rebuild the Studio frontend");
  }
  new_frame = true;
  input = frame;
  const auto now = std::chrono::steady_clock::now();
  if (release_id) {
    physics.held = true;
    input = {};
    if (reply.status.released == release_id) {
      apply(physics, pending_);
      release_id = 0;
    } else if (now > deadline_) {
      std::snprintf(reply.notice, sizeof(reply.notice), "Controller release timed out. Retry.");
      release_id = 0;
    }
  } else if (frame.reset || frame.place || frame.prepare) {
    physics.held = true;
    reply.notice[0] = 0;
    if (reply.teleop) {
      // Never wait for a ROS service on the physics loop. A fresh acknowledgement
      // belongs only to this request, even if a previous release timed out.
      pending_ = frame;
      release_id = now.time_since_epoch().count();
      deadline_ = now + std::chrono::seconds(4);
    } else {
      apply(physics, frame);
    }
  } else {
    if (frame.hold >= 0) {physics.held = frame.hold != 0;}
    if (frame.band && physics.has_band()) {physics.band = !physics.band;}
  }
  reply.pending = release_id != 0;
  reply.held = physics.held;
  reply.band = physics.band;
  mj_getState(physics.model(), physics.data(), state_.data(), mjSTATE_INTEGRATION);
  show_scan_ = frame.show_scan;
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
  iovec parts[] = {{&reply, sizeof(reply)}, {state_.data(), used * sizeof(double)}};
  msghdr msg{};
  msg.msg_iov = parts;
  msg.msg_iovlen = 2;
  if (sendmsg(fd_, &msg, MSG_DONTWAIT | MSG_NOSIGNAL) < 0) {check(errno, "Studio send");}
  return true;
}
}  // namespace legged::sim
