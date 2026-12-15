#include "legged_rl_controller/core/policy_spec.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string_view>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace legged::core
{
namespace
{
using YAML::Node;
void require(bool ok, const std::string & message)
{
  if (!ok) {throw std::invalid_argument(message);}
}
void keys(const Node & n, std::initializer_list<std::string_view> allowed)
{
  require(n.IsMap(), "Expected mapping");
  std::set<std::string> seen;
  for (const auto & field : n) {
    const auto key = field.first.as<std::string>();
    require(seen.insert(key).second, "Duplicate field: " + key);
    require(
      std::find(allowed.begin(), allowed.end(), key) != allowed.end(),
      "Unsupported field: " + key);
  }
}
template<typename T>
T optional(const Node & field, T fallback)
{
  // YAML::Node::as(fallback) also hides malformed values in present fields.
  return field.IsDefined() ? field.as<T>() : fallback;
}
std::string name(const Node & n)
{
  auto s = n.as<std::string>();
  require(!s.empty() && s != "...", "Empty name or unresolved placeholder");
  return s;
}
double positive(double v)
{
  require(std::isfinite(v) && v > 0, "Expected finite positive parameter");
  return v;
}
std::vector<float> values(const Node & n, size_t count, bool broadcast = false)
{
  auto v = broadcast && n.IsScalar() ? std::vector<float>(
    count,
    n.as<float>()) : n.as<std::vector<float>>();
  require(v.size() == count, "Wrong array length at line " + std::to_string(n.Mark().line + 1));
  for (auto x:v) {
    require(std::isfinite(x), "Non-finite parameter");
  }
  return v;
}
Range bounds(const Node & n)
{
  auto v = values(n, 2);
  require(v[0] <= v[1], "Reversed range");
  return {v[0], v[1]};
}
void read_terms(const Node & input, PolicySpec & s, InputSpec & group)
{
  const size_t n = s.joints.size(), k = s.lookahead.size();
  const std::map<std::string, std::pair<Term, size_t>> registry = {
    {"base_ang_vel", {Term::Angular, 3}}, {"base_lin_vel", {Term::Linear, 3}},
    {"projected_gravity", {Term::Gravity, 3}}, {"root_local_rot_tan_norm", {Term::Orientation, 6}},
    {"velocity_command", {Term::Velocity, 3}}, {"joint_pos", {Term::Position, n}},
    {"joint_pos_rel", {Term::RelativePosition, n}}, {"joint_vel", {Term::Speed, n}},
    {"last_action", {Term::Action, n}}, {"motion_command", {Term::Motion, 2 * n * k}},
    {"goal_xy_heading", {Term::Goal, 4}},
    {"motion_anchor_pos_b", {Term::AnchorPosition, 3 * k}},
    {"motion_anchor_ori_b", {Term::AnchorOrientation, 6 * k}}
  };
  auto layout = optional<std::string>(input["history_layout"], "term_major");
  require(layout == "term_major" || layout == "frame_major", "Unknown history layout");
  group.frame_major = layout == "frame_major";
  const auto terms = input["terms"];
  require(terms.IsSequence() && terms.size(), "Missing observation terms");
  size_t total = 0;
  for (const auto & node:terms) {
    keys(node, {"name", "history", "params", "clip", "scale"});
    const auto key = name(node["name"]);
    auto it = registry.find(key);
    require(it != registry.end(), "Unknown term " + key);
    TermSpec term{};
    term.type = it->second.first;
    term.width = it->second.second;
    require(term.width > 0, "Missing trajectory for " + key);
    const int history = optional(node["history"], 1);
    require(history > 0, "Invalid history for " + key);
    term.history = history;
    if (group.frame_major && !group.terms.empty()) {
      require(group.terms[0].history == term.history, "frame_major requires equal histories");
    }
    term.scale = node["scale"] ? values(node["scale"], term.width, true) : std::vector<float>(
      term.width, 1);
    if (node["clip"]) {term.clip = bounds(node["clip"]);}
    if (term.type == Term::Velocity) {
      const auto params = node["params"];
      keys(params, {"range", "timeout_s"});
      const auto ranges = params["range"];
      keys(ranges, {"lin_vel_x", "lin_vel_y", "ang_vel_z"});
      const double previous_timeout = s.velocity_timeout;
      const auto previous_ranges = s.ranges;
      s.velocity_timeout = positive(optional(params["timeout_s"], 0.5));
      s.ranges =
      {bounds(ranges["lin_vel_x"]), bounds(ranges["lin_vel_y"]), bounds(ranges["ang_vel_z"])};
      require(
        !s.need_velocity || (s.ranges == previous_ranges && s.velocity_timeout == previous_timeout),
        "Conflicting velocity command parameters");
      s.need_velocity = true;
    }
    if (term.type == Term::Goal) {
      const auto params = node["params"];
      keys(params, {"max_distance"});
      const float distance = positive(params["max_distance"].as<float>());
      require(!s.need_goal || distance == s.goal_distance, "Conflicting goal distances");
      s.need_goal = s.need_anchor = true;
      s.goal_distance = distance;
    }
    require(
      term.type == Term::Velocity || term.type == Term::Goal || !node["params"],
      "Unexpected parameters for " + key);
    if (term.type == Term::Linear) {s.need_odom = true;}
    if (term.type == Term::AnchorPosition || term.type == Term::AnchorOrientation) {
      if (s.root == s.anchor) {s.need_odom = true;} else {s.need_anchor = true;}
    }
    total += term.width * term.history;
    group.terms.push_back(std::move(term));
  }
  group.shape = {1, static_cast<int64_t>(total)};
  if (input["shape"]) {require(input["shape"].as<Shape>() == group.shape, "Vector shape mismatch");}
}
}  // namespace

size_t elements(const Shape & shape)
{
  size_t size = 1;
  for (auto dim:shape) {
    require(
      dim > 0 && size <= std::numeric_limits<size_t>::max() / dim,
      "Invalid tensor dimensions");
    size *= dim;
  }
  return size;
}

PolicySpec load_spec(const std::filesystem::path & file, const Resolve & resolve)
{
  const Node cfg = YAML::LoadFile(file.string());
  keys(cfg, {"schema_version", "model", "robot", "inputs", "action", "trajectory"});
  require(cfg["schema_version"].as<int>() == 1, "Unsupported policy schema");
  auto path = [&](const Node & field) {
      auto raw = name(field);
      if (raw.rfind("package://", 0) == 0) {
        require(static_cast<bool>(resolve), "package:// requires a resolver");
        return resolve(raw);
      }
      return file.parent_path() / raw;
    };
  PolicySpec s;
  const auto robot = cfg["robot"], model = cfg["model"], action = cfg["action"];
  keys(
    robot, {"joint_names", "root_body", "anchor_body", "default_joint_pos", "stiffness", "damping",
      "odom_timeout_s", "anchor_timeout_s"});
  keys(model, {"path", "dt", "intra_op_threads", "recurrent"});
  keys(action, {"type", "scale", "offset", "clip", "output_name"});
  s.joints = robot["joint_names"].as<std::vector<std::string>>();
  const size_t n = s.joints.size();
  std::set<std::string> joints(s.joints.begin(), s.joints.end());
  require(
    n && joints.size() == n && !joints.count("") && !joints.count(
      "..."), "Invalid joint names");
  s.root = name(robot["root_body"]);
  s.anchor = robot["anchor_body"] ? name(robot["anchor_body"]) : s.root;
  s.defaults = values(robot["default_joint_pos"], n);
  s.kp = values(robot["stiffness"], n);
  s.kd = values(robot["damping"], n);
  for (size_t i = 0; i < n; ++i) {
    require(s.kp[i] >= 0 && s.kd[i] >= 0, "Negative gains");
  }
  s.odom_timeout = positive(optional(robot["odom_timeout_s"], 0.2));
  s.anchor_timeout = positive(optional(robot["anchor_timeout_s"], 0.2));
  s.model = path(model["path"]);
  s.dt = positive(model["dt"].as<double>());
  s.threads = optional(model["intra_op_threads"], 1);
  require(s.threads > 0, "Invalid thread count");
  require(name(action["type"]) == "joint_position", "Unsupported action");
  s.output = action["output_name"] ? name(action["output_name"]) : "actions";
  s.scale = values(action["scale"], n, true);
  const auto offset = action["offset"];
  s.offset = offset.IsScalar() && name(offset) == "default_joint_pos" ? s.defaults : values(
    offset,
    n);
  if (action["clip"]) {s.action_clip = bounds(action["clip"]);}
  if (const auto traj = cfg["trajectory"]) {
    keys(traj, {"file_path", "lookahead_s", "source"});
    require(name(traj["source"]) == "file", "Only file trajectories are supported");
    s.motion = path(traj["file_path"]);
    s.lookahead = traj["lookahead_s"].as<std::vector<double>>();
    require(!s.lookahead.empty(), "Empty lookahead");
    for (double v:s.lookahead) {
      require(std::isfinite(v) && v >= 0, "Invalid lookahead");
    }
  }
  std::set<std::string> in_names, out_names{s.output};
  if (const auto recurrent = model["recurrent"]) {
    keys(recurrent, {"type", "states"});
    auto type = name(recurrent["type"]);
    const auto states = recurrent["states"];
    require(
      (type == "gru" || type == "lstm") && states.IsSequence() &&
      states.size() == (type == "gru" ? 1u : 2u), "Invalid recurrent state count");
    for (const auto & state:states) {
      keys(state, {"in", "out", "shape"});
      MemorySpec m{name(state["in"]), name(state["out"]), state["shape"].as<Shape>()};
      require(
        m.shape.size() == 3 && m.shape[1] == 1 && elements(
          m.shape) > 0, "Invalid memory shape");
      require(
        in_names.insert(m.in).second && out_names.insert(
          m.out).second, "Duplicate memory name");
      s.memory.push_back(m);
    }
  }
  const auto inputs = cfg["inputs"];
  require(inputs.IsSequence() && inputs.size(), "Missing inputs");
  std::string scan, gate;
  for (const auto & node:inputs) {
    InputSpec g{};
    g.name = name(node["name"]);
    require(in_names.insert(g.name).second, "Duplicate input " + g.name);
    const auto kind = name(node["kind"]);
    if (kind == "vector") {
      keys(node, {"name", "kind", "shape", "history_layout", "terms"});
      g.kind = InputSpec::Kind::Vector;
      read_terms(node, s, g);
    } else if (kind == "height_scan") {
      require(scan.empty(), "Multiple scans not supported in schema v1");
      scan = g.name;
      keys(
        node, {"name", "kind", "shape", "frame_id", "resolution", "height_offset", "clip",
          "ordering", "timeout_s", "center_offset_xy", "size_xy"});
      g.kind = InputSpec::Kind::Height;
      g.shape = node["shape"].as<Shape>();
      require(
        g.shape.size() == 4 && g.shape[0] == 1 && g.shape[1] == 1 && elements(
          g.shape) > 0, "Invalid scan shape");
      s.scan.ny = g.shape[2];
      s.scan.nx = g.shape[3];
      s.scan.frame = name(node["frame_id"]);
      const double resolution = positive(node["resolution"].as<double>());
      s.scan.resolution = positive(static_cast<float>(resolution));
      const auto center = values(node["center_offset_xy"], 2);
      s.scan.center = {center[0], center[1]};
      // Without an explicit metric extent, shape implies (count - 1) * resolution.
      if (node["size_xy"]) {
        auto size = node["size_xy"].as<std::array<double, 2>>();
        for (size_t axis = 0; axis < 2; ++axis) {
          const auto intervals = (axis == 0 ? s.scan.nx : s.scan.ny) - 1;
          require(
            size[axis] >= 0 && std::abs(size[axis] / resolution - intervals) < 1e-6,
            "Scan size must match shape and contain an integer number of intervals");
        }
      }
      s.scan.timeout = positive(node["timeout_s"].as<double>());
      s.scan.offset = node["height_offset"].as<float>();
      require(
        name(node["ordering"]) == "xy" && std::isfinite(s.scan.offset),
        "Invalid height scan");
      if (node["clip"]) {s.scan.clip = bounds(node["clip"]);}
    } else if (kind == "perception_gate") {
      keys(node, {"name", "kind", "shape", "source"});
      g.kind = InputSpec::Kind::Gate;
      require(gate.empty(), "Duplicate gate");
      s.has_gate = true;
      gate = name(node["source"]);
      g.shape = node["shape"].as<Shape>();
      require(g.shape == Shape{1, 1}, "Invalid gate shape");
    } else {throw std::invalid_argument("Unsupported input " + kind);}
    s.inputs.push_back(std::move(g));
  }
  require(gate.empty() || gate == scan, "Unknown gate source");
  if (!s.motion.empty()) {
    bool used = false;
    for (const auto & group : s.inputs) {
      for (const auto & term : group.terms) {
        used |= term.type == Term::Motion || term.type == Term::AnchorPosition ||
          term.type == Term::AnchorOrientation;
      }
    }
    require(used, "Trajectory has no observation terms");
  }
  return s;
}
}
