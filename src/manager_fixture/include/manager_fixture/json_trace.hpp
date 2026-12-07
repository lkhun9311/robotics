// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "runtime_core/time.hpp"

// The manager fixture's trace: one JSON object per line, written by a typed writer.
// runtime_core::TraceSink carries only int64 and string fields, so the fixture has its own (v5
// D17).
namespace manager_fixture {

// Where finished lines go.
// write_line returns true only once the whole line has been handed to the kernel, so a SIGKILL
// after it returns cannot lose the line.
class LineSink {
 public:
  virtual ~LineSink() = default;
  virtual bool write_line(std::string_view line) = 0;
};

// A file descriptor sink: write(2) until the whole line is written, no user-space buffer.
// The descriptor is owned and closed by the sink.
class FdSink final : public LineSink {
 public:
  explicit FdSink(int fd) : fd_(fd) {}
  FdSink(const FdSink&) = delete;
  FdSink& operator=(const FdSink&) = delete;
  ~FdSink() override;
  bool write_line(std::string_view line) override;

 private:
  int fd_{-1};
};

// One record, built field by field.
// Every record starts with kind, t_ns and clock ("monotonic"), the fields oracle.trace.load_trace
// requires.
// A double is printed with %.17g, so it reads back to the same bits, and gets ".0" when it would
// otherwise read back as an integer.
// A non-finite double is null, as JSON has no NaN or infinity.
class JsonRecord {
 public:
  JsonRecord(std::string_view kind, runtime_core::MonoTime t);

  JsonRecord& i64(std::string_view name, std::int64_t v);
  JsonRecord& u64(std::string_view name, std::uint64_t v);
  JsonRecord& f64(std::string_view name, double v);
  JsonRecord& boolean(std::string_view name, bool v);
  JsonRecord& str(std::string_view name, std::string_view v);
  JsonRecord& f64_array(std::string_view name, std::span<const double> v);
  JsonRecord& i64_array(std::string_view name, std::span<const std::int64_t> v);
  JsonRecord& f64_rows(std::string_view name, std::span<const std::array<double, 6>> rows);

  const std::string& kind() const { return kind_; }
  // The finished line, closing brace and newline included.
  std::string line() const;

 private:
  void key(std::string_view name);
  void number(double v);

  std::string kind_;
  std::string text_;
};

// Appends a JSON string literal for `v` to `out`, escaping quotes, backslashes and control bytes.
void append_json_string(std::string& out, std::string_view v);

class JsonTrace {
 public:
  explicit JsonTrace(LineSink& sink) : sink_(sink) {}

  // Writes one record; false when the sink did not take the whole line.
  bool write(const JsonRecord& record);

  // Test and kill-point seam: called with the record's kind right before each write.
  void set_before_write(std::function<void(std::string_view kind)> hook) {
    before_write_ = std::move(hook);
  }

 private:
  LineSink& sink_;
  std::function<void(std::string_view)> before_write_;
};

}  // namespace manager_fixture
