// Counts global heap allocations. Replacement operators live only in this executable.
#include "kinguard/safety/audit.hpp"
#include "kinguard/safety/gate.hpp"
#include "check.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <new>

namespace {
std::atomic<bool> g_armed{false};
std::atomic<std::size_t> g_allocs{0};

void* counted(std::size_t n) {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc{};
  return p;
}
void* counted_nothrow(std::size_t n) noexcept {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n ? n : 1);
}
void* counted_aligned(std::size_t n, std::align_val_t al) {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  void* p = nullptr;
  if (posix_memalign(&p, static_cast<std::size_t>(al), n ? n : 1) != 0) throw std::bad_alloc{};
  return p;
}
}  // namespace

void* operator new(std::size_t n) { return counted(n); }
void* operator new[](std::size_t n) { return counted(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return counted_nothrow(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return counted_nothrow(n); }
void* operator new(std::size_t n, std::align_val_t al) { return counted_aligned(n, al); }
void* operator new[](std::size_t n, std::align_val_t al) { return counted_aligned(n, al); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

using namespace kinguard;

namespace {
void* volatile g_sink = nullptr;
}

int main() {
  std::puts("test_noalloc");
  // Positive control: the counter must see an allocation, otherwise the zero below means nothing.
  g_armed = true;
  g_sink = ::operator new(16);
  ::operator delete(g_sink);
  g_armed = false;
  KG_CHECK(g_allocs.load() == 1);
  std::puts("  positive control: explicit ::operator new counted (1): ok");

  const PoeModel model = nominal_arm_poe();
  const SafetyGate gate(Limits{}, model);
  AuditRing<256> ring;

  State s;
  s.q.setZero();
  s.q.head<6>() << 0.0, 0.4, -0.6, 0.0, 0.2, 0.0;

  // Inputs prepared before arming: valid, over-velocity, teleport, NaN.
  Chunk valid;
  valid.horizon = kMaxHorizon;
  for (auto& q : valid.q) q = s.q;
  Chunk overvel = valid;
  for (std::size_t k = 0; k < overvel.horizon; ++k) overvel.q[k][0] = s.q[0] + 0.06 * static_cast<double>(k + 1);
  Chunk teleport = valid;
  teleport.q[0][2] += 0.6;
  Chunk nan = valid;
  nan.q[5][1] = NAN;
  const Chunk* inputs[4] = {&valid, &overvel, &teleport, &nan};

  constexpr int kIters = 10000;
  std::uint64_t sink = 0;
  g_allocs = 0;
  g_armed = true;
  for (int i = 0; i < kIters; ++i) {
    const Context ctx{i * 0.001, i * 0.001 - 0.01};
    const GateVerdict v = gate.evaluate(s, *inputs[i & 3], ctx);
    ring.push(AuditRecord{static_cast<std::uint64_t>(i), ctx.now, v.triggered, v.verdict});
    sink += v.triggered + static_cast<std::uint64_t>(v.verdict);
  }
  g_armed = false;
  const std::size_t allocs = g_allocs.load();
  std::printf("  gate.evaluate + audit.push x %d: heap allocations = %zu (sink=%llu)\n", kIters, allocs,
              static_cast<unsigned long long>(sink));
  KG_CHECK(allocs == 0);
  KG_CHECK(ring.total() == kIters);
  std::puts("test_noalloc: all passed");
  return 0;
}
