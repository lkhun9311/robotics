// SPDX-License-Identifier: Apache-2.0
#include "manager_fixture/json_trace.hpp"

#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace manager_fixture {

FdSink::~FdSink() {
  if (fd_ >= 0) ::close(fd_);
}

bool FdSink::write_line(std::string_view line) {
  if (fd_ < 0) return false;
  // write(2) puts the bytes in the kernel, which keeps them if the process is killed afterwards.
  // A short write continues from where it stopped, so only a kill inside this loop cuts a line.
  std::size_t done = 0;
  while (done < line.size()) {
    const ssize_t n = ::write(fd_, line.data() + done, line.size() - done);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    done += static_cast<std::size_t>(n);
  }
  return true;
}

void append_json_string(std::string& out, std::string_view v) {
  out += '"';
  for (const char c : v) {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          std::array<char, 8> esc{};
          std::snprintf(esc.data(), esc.size(), "\\u%04x", static_cast<unsigned>(c));
          out += esc.data();
        } else {
          out += c;
        }
    }
  }
  out += '"';
}

JsonRecord::JsonRecord(std::string_view kind, runtime_core::MonoTime t) : kind_(kind) {
  text_ = "{\"kind\":";
  append_json_string(text_, kind);
  text_ += ",\"t_ns\":" + std::to_string(t.ns) + ",\"clock\":\"monotonic\"";
}

void JsonRecord::key(std::string_view name) {
  text_ += ',';
  append_json_string(text_, name);
  text_ += ':';
}

void JsonRecord::number(double v) {
  if (!std::isfinite(v)) {
    text_ += "null";
    return;
  }
  std::array<char, 40> buf{};
  std::snprintf(buf.data(), buf.size(), "%.17g", v);
  text_ += buf.data();
  // A float in JSON: "1" would read back as an integer.
  if (std::strpbrk(buf.data(), ".e") == nullptr) text_ += ".0";
}

JsonRecord& JsonRecord::i64(std::string_view name, std::int64_t v) {
  key(name);
  text_ += std::to_string(v);
  return *this;
}

JsonRecord& JsonRecord::u64(std::string_view name, std::uint64_t v) {
  key(name);
  text_ += std::to_string(v);
  return *this;
}

JsonRecord& JsonRecord::f64(std::string_view name, double v) {
  key(name);
  number(v);
  return *this;
}

JsonRecord& JsonRecord::boolean(std::string_view name, bool v) {
  key(name);
  text_ += v ? "true" : "false";
  return *this;
}

JsonRecord& JsonRecord::str(std::string_view name, std::string_view v) {
  key(name);
  append_json_string(text_, v);
  return *this;
}

JsonRecord& JsonRecord::f64_array(std::string_view name, std::span<const double> v) {
  key(name);
  text_ += '[';
  for (std::size_t k = 0; k < v.size(); ++k) {
    if (k > 0) text_ += ',';
    number(v[k]);
  }
  text_ += ']';
  return *this;
}

JsonRecord& JsonRecord::i64_array(std::string_view name, std::span<const std::int64_t> v) {
  key(name);
  text_ += '[';
  for (std::size_t k = 0; k < v.size(); ++k) {
    if (k > 0) text_ += ',';
    text_ += std::to_string(v[k]);
  }
  text_ += ']';
  return *this;
}

JsonRecord& JsonRecord::f64_rows(std::string_view name,
                                 std::span<const std::array<double, 6>> rows) {
  key(name);
  text_ += '[';
  for (std::size_t r = 0; r < rows.size(); ++r) {
    if (r > 0) text_ += ',';
    text_ += '[';
    for (std::size_t k = 0; k < rows[r].size(); ++k) {
      if (k > 0) text_ += ',';
      number(rows[r][k]);
    }
    text_ += ']';
  }
  text_ += ']';
  return *this;
}

std::string JsonRecord::line() const { return text_ + "}\n"; }

bool JsonTrace::write(const JsonRecord& record) {
  if (before_write_) before_write_(record.kind());
  return sink_.write_line(record.line());
}

}  // namespace manager_fixture
