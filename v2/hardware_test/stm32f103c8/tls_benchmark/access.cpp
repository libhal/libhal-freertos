// Generated and written by GPT Sol (OpenAI).
// AI authorship notice added: 2026-12-06.
// The repository maintainer did not write this material and has not
// thoroughly reviewed its analysis.

// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "access.hpp"

import hal;

namespace benchmark {
namespace {
word volatile global_value = 7;
thread_local word volatile tls_value = 7;
word volatile initialization_seed;

word volatile& static_value()
{
  static word volatile value = 7;
  return value;
}

word volatile& local_tls()
{
  thread_local word volatile value = 7;
  return value;
}

[[gnu::noinline]] word runtime_seed()
{
  return initialization_seed;
}

word volatile& guarded_tls()
{
  thread_local word volatile value = runtime_seed();
  return value;
}

word increment(word volatile& p_value)
{
  auto const old = p_value;
  p_value = old + 1U;
  return old;
}

template<typename Operation>
word repeat(word p_count, Operation p_operation)
{
  word sum = 0;
  for (word index = 0; index < p_count; ++index) {
    sum += p_operation();
  }
  return sum;
}
}  // namespace

void prepare(word p_identity)
{
  // Leave guarded_tls() and current_waiter() untouched for the cold samples.
  initialization_seed = p_identity + 100U;
  tls_value = p_identity;
  local_tls() = p_identity;
}

void reset(word p_identity)
{
  global_value = 7;
  static_value() = 7;
  tls_value = p_identity;
  local_tls() = p_identity;
  guarded_tls() = p_identity + 100U;
}

bool isolated(word p_identity)
{
  return (tls_value == p_identity) and (local_tls() == p_identity) and
         (guarded_tls() == (p_identity + 100U));
}

word volatile* tls_address()
{
  return &tls_value;
}

[[gnu::noinline]] word read_register(word volatile*, word p_value)
{
  return p_value;
}
[[gnu::noinline]] word read_global(word volatile*, word)
{
  return global_value;
}
[[gnu::noinline]] word read_static(word volatile*, word)
{
  return static_value();
}
[[gnu::noinline]] word read_pointer(word volatile* p_value, word)
{
  return *p_value;
}
[[gnu::noinline]] word read_tls(word volatile*, word)
{
  return tls_value;
}
[[gnu::noinline]] word read_local_tls(word volatile*, word)
{
  return local_tls();
}
[[gnu::noinline]] word read_guarded_tls(word volatile*, word)
{
  return guarded_tls();
}
[[gnu::noinline]] word read_waiter(word volatile*, word)
{
  return reinterpret_cast<std::uintptr_t>(&hal::current_waiter());
}
[[gnu::noinline]] word increment_global(word volatile*, word)
{
  return increment(global_value);
}
[[gnu::noinline]] word increment_pointer(word volatile* p_value, word)
{
  return increment(*p_value);
}
[[gnu::noinline]] word increment_tls(word volatile*, word)
{
  return increment(tls_value);
}
[[gnu::noinline]] word increment_guarded_tls(word volatile*, word)
{
  return increment(guarded_tls());
}

[[gnu::noinline]] word batch_register(word p_count,
                                      word volatile*,
                                      word p_value)
{
  return repeat(p_count, [p_value]() mutable {
    // A compiler-only barrier keeps a register loop instead of one multiply.
    __asm volatile("" : "+r"(p_value));
    return p_value;
  });
}
[[gnu::noinline]] word batch_global(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return global_value; });
}
[[gnu::noinline]] word batch_static(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return static_value(); });
}
[[gnu::noinline]] word batch_pointer(word p_count, word volatile* p_value, word)
{
  return repeat(p_count, [p_value] { return *p_value; });
}
[[gnu::noinline]] word batch_tls(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return tls_value; });
}
[[gnu::noinline]] word batch_local_tls(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return local_tls(); });
}
[[gnu::noinline]] word batch_guarded_tls(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return guarded_tls(); });
}
[[gnu::noinline]] word batch_increment_global(word p_count,
                                              word volatile*,
                                              word)
{
  return repeat(p_count, [] { return increment(global_value); });
}
[[gnu::noinline]] word batch_increment_pointer(word p_count,
                                               word volatile* p_value,
                                               word)
{
  return repeat(p_count, [p_value] { return increment(*p_value); });
}
[[gnu::noinline]] word batch_increment_tls(word p_count, word volatile*, word)
{
  return repeat(p_count, [] { return increment(tls_value); });
}
[[gnu::noinline]] word batch_increment_guarded_tls(word p_count,
                                                   word volatile*,
                                                   word)
{
  return repeat(p_count, [] { return increment(guarded_tls()); });
}
}  // namespace benchmark
