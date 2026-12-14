#include "legged_rl_controller/core/policy_runner.hpp"
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace legged::core
{
namespace
{
struct Ports
{
  std::vector<Ort::AllocatedStringPtr> names;
  std::vector<const char *> order;
  std::unordered_map<std::string, size_t> index;
  void inspect(Ort::Session & session, bool input)
  {
    Ort::AllocatorWithDefaultOptions allocator;
    size_t count = input ? session.GetInputCount() : session.GetOutputCount();
    for (size_t i = 0; i < count; ++i) {
      names.emplace_back(
        input ? session.GetInputNameAllocated(
          i,
          allocator) : session.GetOutputNameAllocated(
          i, allocator));
      index.emplace(names.back().get(), i);
    }
  }
  void bind(
    Ort::Session & session, bool input, const std::string & name, const Shape & shape,
    bool recurrent = false)
  {
    if (!index.count(name)) {throw std::invalid_argument("Missing model port " + name);}
    auto i = index.at(name);
    auto type = input ? session.GetInputTypeInfo(i) : session.GetOutputTypeInfo(i);
    auto tensor = type.GetTensorTypeAndShapeInfo();
    auto actual = tensor.GetShape();
    const size_t batch = recurrent ? 1 : 0;
    if (actual.size() > batch && actual[batch] == -1) {actual[batch] = 1;}
    if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || actual != shape) {
      throw std::invalid_argument("ONNX dtype or shape mismatch: " + name);
    }
    order.push_back(names[i].get());
  }
};
}
struct OnnxPolicyRunner::Impl
{
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "legged"};
  Ort::Session session{nullptr};
  Ort::RunOptions options;
  Ort::MemoryInfo cpu = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ports in, out;
  Tensors data, memory[2];
  std::vector<float> result;
  std::vector<Ort::Value> inputs[2], outputs[2];
  size_t active = 0;

  Ort::Value tensor(std::vector<float> & v, const Shape & shape)
  {
    return Ort::Value::CreateTensor<float>(cpu, v.data(), v.size(), shape.data(), shape.size());
  }
  explicit Impl(const PolicySpec & spec)
  : result(spec.joints.size())
  {
    Ort::SessionOptions so;
    so.SetIntraOpNumThreads(spec.threads);
    so.SetInterOpNumThreads(1);
    so.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);
    session = Ort::Session(env, spec.model.c_str(), so);
    in.inspect(session, true);
    out.inspect(session, false);
    if (session.GetInputCount() != spec.inputs.size() + spec.memory.size()) {
      throw std::invalid_argument("ONNX input count mismatch");
    }
    const Shape action_shape{1, static_cast<int64_t>(result.size())};
    out.bind(session, false, spec.output, action_shape);
    for (const auto & g:spec.inputs) {
      in.bind(session, true, g.name, g.shape);
      data.emplace_back(elements(g.shape));
    }
    for (const auto & m:spec.memory) {
      in.bind(session, true, m.in, m.shape, true);
      out.bind(session, false, m.out, m.shape, true);
      for (auto & bank:memory) {bank.emplace_back(elements(m.shape));}
    }
    // Bind both directions once. Swapping the active index also swaps the views.
    for (size_t b = 0; b < 2; ++b) {
      for (size_t i = 0; i < data.size(); ++i) {
        inputs[b].push_back(tensor(data[i], spec.inputs[i].shape));
      }
      outputs[b].push_back(tensor(result, action_shape));
      for (size_t i = 0; i < spec.memory.size(); ++i) {
        inputs[b].push_back(tensor(memory[b][i], spec.memory[i].shape));
        outputs[b].push_back(tensor(memory[1 - b][i], spec.memory[i].shape));
      }
    }
  }
};
OnnxPolicyRunner::OnnxPolicyRunner(const PolicySpec & spec)
: impl_(std::make_unique<Impl>(spec)) {}
OnnxPolicyRunner::~OnnxPolicyRunner() = default;
void OnnxPolicyRunner::reset()
{
  impl_->active = 0;
  for (auto & bank:impl_->memory) {
    for (auto & v:bank) {
      std::fill(v.begin(), v.end(), 0.f);
    }
  }
}
bool OnnxPolicyRunner::infer(const Tensors & input, Eigen::VectorXf & action)
{
  auto & p = *impl_;
  auto b = p.active;
  if (input.size() != p.data.size() || static_cast<size_t>(action.size()) != p.result.size()) {
    return false;
  }
  for (size_t i = 0; i < input.size(); ++i) {
    if (input[i].size() != p.data[i].size()) {return false;}
    std::copy(input[i].begin(), input[i].end(), p.data[i].begin());
  }
  p.session.Run(
    p.options, p.in.order.data(), p.inputs[b].data(), p.inputs[b].size(),
    p.out.order.data(), p.outputs[b].data(), p.outputs[b].size());
  for (const auto & v:p.memory[1 - b]) {
    for (float x:v) {
      if (!std::isfinite(x)) {
        return false;
      }
    }
  }
  std::copy(p.result.begin(), p.result.end(), action.data());
  if (!action.allFinite()) {return false;}
  p.active = 1 - b;
  return true;
}
}
