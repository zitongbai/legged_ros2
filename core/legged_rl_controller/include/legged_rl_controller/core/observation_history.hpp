#pragma once
#include <vector>
#include <cstddef>
namespace legged::core
{
class ObservationHistory
{
public:
  ObservationHistory(size_t width, size_t length);
  void reset(const float * current);
  void push(const float * current);
  void copy_frame(size_t age, float * dst) const;
  void copy_oldest_to_newest(float * dst) const;

private:
  size_t width_, length_, head_ = 0;
  std::vector<float> values_;
};
}
