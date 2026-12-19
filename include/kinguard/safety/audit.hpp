#pragma once
// Fixed-size ring buffer of gate decisions. Overwrites the oldest entry when full.
#include "kinguard/safety/gate.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace kinguard {

struct AuditRecord {
  std::uint64_t seq = 0;
  double t_now = 0.0;
  std::uint32_t triggered = 0;
  Verdict verdict = Verdict::Allow;
};

template <std::size_t N>
class AuditRing {
  static_assert(N > 0, "AuditRing needs capacity > 0");

 public:
  void push(const AuditRecord& r) noexcept {
    buf_[head_] = r;
    head_ = (head_ + 1) % N;
    if (count_ < N) ++count_;
    ++total_;
  }
  std::size_t size() const noexcept { return count_; }
  std::uint64_t total() const noexcept { return total_; }
  // i = 0 is the oldest retained record.
  const AuditRecord& at(std::size_t i) const noexcept {
    const std::size_t start = (head_ + N - count_) % N;
    return buf_[(start + i) % N];
  }

 private:
  std::array<AuditRecord, N> buf_{};
  std::size_t head_ = 0;
  std::size_t count_ = 0;
  std::uint64_t total_ = 0;
};

}  // namespace kinguard
