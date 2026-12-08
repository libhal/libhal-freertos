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

#pragma once

#include <cstdint>

namespace benchmark {
using word = std::uint32_t;
using access = word (*)(word volatile*, word);
using batch = word (*)(word, word volatile*, word);

void prepare(word p_identity);
void reset(word p_identity);
bool isolated(word p_identity);
word volatile* tls_address();

word read_register(word volatile*, word);
word read_global(word volatile*, word);
word read_static(word volatile*, word);
word read_pointer(word volatile*, word);
word read_tls(word volatile*, word);
word read_local_tls(word volatile*, word);
word read_guarded_tls(word volatile*, word);
word read_waiter(word volatile*, word);
word increment_global(word volatile*, word);
word increment_pointer(word volatile*, word);
word increment_tls(word volatile*, word);
word increment_guarded_tls(word volatile*, word);

word batch_register(word, word volatile*, word);
word batch_global(word, word volatile*, word);
word batch_static(word, word volatile*, word);
word batch_pointer(word, word volatile*, word);
word batch_tls(word, word volatile*, word);
word batch_local_tls(word, word volatile*, word);
word batch_guarded_tls(word, word volatile*, word);
word batch_increment_global(word, word volatile*, word);
word batch_increment_pointer(word, word volatile*, word);
word batch_increment_tls(word, word volatile*, word);
word batch_increment_guarded_tls(word, word volatile*, word);
}  // namespace benchmark
