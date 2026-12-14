#include "legged_rl_controller/core/observation_history.hpp"
#include <algorithm>
#include <stdexcept>
namespace legged::core
{
ObservationHistory::ObservationHistory(size_t width, size_t length)
: width_(width), length_(length), values_(width * length)
{
  if (!width || !length) {throw std::invalid_argument("Empty history");}
}
void ObservationHistory::reset(const float * current)
{
  head_ = 0;
  for (size_t i = 0; i < length_; ++i) {
    push(current);
  }
}
void ObservationHistory::push(const float * current)
{
  std::copy_n(current, width_, values_.data() + head_ * width_);
  head_ = (head_ + 1) % length_;
}
void ObservationHistory::copy_frame(size_t age, float * dst) const
{
  if (age >= length_) {throw std::out_of_range("History age");}
  std::copy_n(values_.data() + ((head_ + length_ - 1 - age) % length_) * width_, width_, dst);
}
void ObservationHistory::copy_oldest_to_newest(float * dst) const
{
  auto first = values_.begin() + head_ * width_;
  auto next = std::copy(first, values_.end(), dst);
  std::copy(values_.begin(), first, next);
}
}
