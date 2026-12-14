// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Building the tests on Windows with Visual Studio older than 17.12 (MSVC 19.42): WPILib's
// prebuilt googletest.lib was compiled against the 17.12 STL, whose std::search calls these
// vectorized helpers; the older STL has no definition of them, so the link fails. They are
// defined here with the same meaning (the first place [first2, first2 + count2) occurs in
// [first1, last1), else last1). Newer toolsets have them and skip this file's body.

#if defined(_MSC_VER) && _MSC_VER < 1942

#include <cstddef>
#include <cstring>

namespace {
const void* Search(const void* first1, const void* last1, const void* first2, std::size_t count2,
                   std::size_t size) {
  const auto* begin = static_cast<const unsigned char*>(first1);
  const auto* end = static_cast<const unsigned char*>(last1);
  const std::size_t bytes = count2 * size;
  if (bytes == 0) {
    return first1;
  }
  for (const unsigned char* p = begin; static_cast<std::size_t>(end - p) >= bytes; p += size) {
    if (std::memcmp(p, first2, bytes) == 0) {
      return p;
    }
  }
  return last1;
}
}  // namespace

extern "C" {
const void* __stdcall __std_search_1(const void* first1, const void* last1, const void* first2,
                                     std::size_t count2) noexcept {
  return Search(first1, last1, first2, count2, 1);
}
const void* __stdcall __std_search_2(const void* first1, const void* last1, const void* first2,
                                     std::size_t count2) noexcept {
  return Search(first1, last1, first2, count2, 2);
}
}

#endif
