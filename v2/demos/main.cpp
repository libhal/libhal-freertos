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

import std;
import freertos_demos;

namespace {
[[noreturn]] void terminate_handler() noexcept
{
  // This also works before a console, clock, or scheduler is available.
  asm volatile("cpsid i" ::: "memory");
  while (true) {
    asm volatile("wfi");
  }
}
}  // namespace

int main()
{
  std::set_terminate(terminate_handler);
  initialize_platform();
  application();
  std::terminate();
}
