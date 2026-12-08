// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "manager_fixture/json_trace.hpp"
#include "manager_fixture/manager_core.hpp"

namespace manager_fixture::test {

// Keeps every line it took; refuses the lines of one record kind when asked to.
class MemorySink final : public LineSink {
 public:
  bool write_line(std::string_view line) override {
    if (!fail_kind.empty() && line.find("\"kind\":\"" + fail_kind + "\"") != std::string::npos) {
      ++refused;
      return false;
    }
    lines.emplace_back(line);
    return true;
  }
  std::vector<std::string> of_kind(std::string_view kind) const {
    std::vector<std::string> out;
    const std::string key = "\"kind\":\"" + std::string(kind) + "\"";
    for (const auto& l : lines) {
      if (l.find(key) != std::string::npos) out.push_back(l);
    }
    return out;
  }
  std::string fail_kind;
  std::size_t refused{0};
  std::vector<std::string> lines;
};

template <class M>
const M* find(const std::vector<Outgoing>& out) {
  for (const auto& o : out) {
    if (const auto* m = std::get_if<M>(&o.message)) return m;
  }
  return nullptr;
}

template <class M>
std::size_t count(const std::vector<Outgoing>& out) {
  std::size_t n = 0;
  for (const auto& o : out) n += std::holds_alternative<M>(o.message) ? 1U : 0U;
  return n;
}

inline bool has(const std::string& line, std::string_view part) {
  return line.find(part) != std::string::npos;
}

}  // namespace manager_fixture::test
