// Counts the heap allocations and frees of each thread that no NotCounted leaves out, such as the control thread, in
// heap_allocations and heap_frees. The wrappers below take the place of the glibc allocator, which operator new and
// Eigen call. Include it in one file of a test program.

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

extern "C" void* __libc_malloc(std::size_t);
extern "C" void* __libc_calloc(std::size_t, std::size_t);
extern "C" void* __libc_realloc(void*, std::size_t);
extern "C" void* __libc_memalign(std::size_t, std::size_t);
extern "C" void __libc_free(void*);

namespace {

std::atomic<std::uint64_t> heap_allocations{0};
// A free of a null pointer does not reach the allocator, so it counts no free.
std::atomic<std::uint64_t> heap_frees{0};
// False on a thread whose allocations a test leaves out, such as the caller of set_target_joints.
thread_local bool counted_thread = true;

void count_allocation() {
  if (counted_thread) heap_allocations.fetch_add(1, std::memory_order_relaxed);
}

// Leaves out the allocations and frees of this thread while it lives.
class NotCounted {
 public:
  NotCounted() { counted_thread = false; }
  ~NotCounted() { counted_thread = true; }
  NotCounted(const NotCounted&) = delete;
  NotCounted& operator=(const NotCounted&) = delete;
};

}  // namespace

extern "C" void* malloc(std::size_t size) noexcept {
  count_allocation();
  return __libc_malloc(size);
}
extern "C" void* calloc(std::size_t count, std::size_t size) noexcept {
  count_allocation();
  return __libc_calloc(count, size);
}
extern "C" void* realloc(void* p, std::size_t size) noexcept {
  count_allocation();
  return __libc_realloc(p, size);
}
extern "C" void* aligned_alloc(std::size_t alignment, std::size_t size) noexcept {
  count_allocation();
  return __libc_memalign(alignment, size);
}
extern "C" void free(void* p) noexcept {
  if (p != nullptr && counted_thread) heap_frees.fetch_add(1, std::memory_order_relaxed);
  __libc_free(p);
}
