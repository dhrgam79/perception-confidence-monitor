// Copyright 2026 Dhrgam AL Kafaf
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CONFIDENCE_MONITOR__WINDOW_HPP_
#define CONFIDENCE_MONITOR__WINDOW_HPP_

#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace confidence_monitor
{

/// Fixed-capacity rolling window over the most recent values.
///
/// push() appends; once the window is full, each push replaces the oldest
/// value. Storage is a ring buffer allocated once, so pushes never allocate
/// after the window has filled. Index 0 is the oldest value.
template<typename T>
class RollingWindow
{
public:
  explicit RollingWindow(std::size_t capacity)
  : capacity_(capacity)
  {
    if (capacity_ == 0) {
      throw std::invalid_argument("RollingWindow capacity must be at least 1");
    }
    buffer_.reserve(capacity_);
  }

  void push(T value)
  {
    if (buffer_.size() < capacity_) {
      buffer_.push_back(std::move(value));
      return;
    }
    buffer_[head_] = std::move(value);
    head_ = (head_ + 1) % capacity_;
  }

  /// Value i positions after the oldest one. Throws std::out_of_range.
  const T & at(std::size_t i) const
  {
    if (i >= buffer_.size()) {
      throw std::out_of_range("RollingWindow index out of range");
    }
    return buffer_[(head_ + i) % buffer_.size()];
  }

  const T & oldest() const {return at(0);}
  const T & newest() const {return at(size() - 1);}

  std::size_t size() const noexcept {return buffer_.size();}
  std::size_t capacity() const noexcept {return capacity_;}
  bool empty() const noexcept {return buffer_.empty();}
  bool full() const noexcept {return buffer_.size() == capacity_;}

  void clear() noexcept
  {
    buffer_.clear();
    head_ = 0;
  }

private:
  std::size_t capacity_;
  std::vector<T> buffer_;
  std::size_t head_{0};  ///< Index of the oldest value once the window is full.
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__WINDOW_HPP_
