#pragma once

#include <chrono>
#include <iostream>
#include <mutex>
#include <string>

#include <oscar/task/utils.h>

namespace oscar {
namespace task {
namespace logx {

inline bool use_color = true;
inline bool ascii_mode = false;  // set true to avoid wide Unicode (⏱ -> [*])
inline std::mutex _mtx;

constexpr const char* R = "\033[0m";
constexpr const char* B = "\033[1m";
constexpr const char* DIM = "\033[2m";
constexpr const char* G = "\033[32m";
constexpr const char* Y = "\033[33m";
constexpr const char* Bl = "\033[34m";
constexpr const char* Rd = "\033[31m";

inline const char* C(const char* c)
{
  return use_color ? c : "";
}

inline const char* clock_icon()
{
  return ascii_mode ? "[*]" : "⏱";
}

// ===== Title =====
inline void banner(const std::string& title, char fill = '=')
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << C(B) << std::string(5, fill) << ' ' << title << ' ' << std::string(5, fill) << C(R) << std::endl;
}

inline void section(const std::string& title)
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << C(Bl) << "→ " << C(B) << title << C(R) << std::endl;
}

inline void step(const std::string& text)
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << "   • " << text << std::endl;
}

inline void info(const std::string& msg)
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << C(R) << msg << C(R) << std::endl;
}

inline void ok(const std::string& msg = "OK")
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << "   " << C(G) << "✓ " << msg << C(R) << std::endl;
}

inline void warn(const std::string& msg)
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << "   " << C(Y) << "⚠ " << msg << C(R) << std::endl;
}

inline void fail(const std::string& msg)
{
  std::lock_guard<std::mutex> lk(_mtx);
  std::cout << "   " << C(Rd) << "✗ " << msg << C(R) << std::endl;
}

inline void waitForKeyPress(const std::string& msg)
{
  std::cout << C(DIM) << msg << std::endl;
  oscar::task::waitForKeyPress();
}

class ScopeTimer
{
  std::string label_;
  std::chrono::steady_clock::time_point t0_, last_;
  bool running_ = false;

public:
  explicit ScopeTimer(std::string label)
    : label_(std::move(label)), t0_(std::chrono::steady_clock::now()), last_(t0_), running_(true)
  {
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  start: " << label_ << C(R) << std::endl;
  }

  void lap(const std::string& tag)
  {
    if (!running_)
      return;
    using namespace std::chrono;
    const auto now = steady_clock::now();
    const auto dt = duration_cast<milliseconds>(now - last_).count();
    const auto tot = duration_cast<milliseconds>(now - t0_).count();
    last_ = now;
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  lap:   " << label_ << " / " << tag << " (+" << dt << " ms, total " << tot
              << " ms)" << C(R) << std::endl;
  }

  // Optional: stop early; destructor won't print again.
  long stop()
  {
    if (!running_)
      return 0;
    using namespace std::chrono;
    const auto ms = duration_cast<milliseconds>(steady_clock::now() - t0_).count();
    running_ = false;
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  done:  " << label_ << " (" << ms << " ms)" << C(R) << std::endl;
    return ms;
  }

  ~ScopeTimer()
  {
    if (running_)
      (void)stop();  // print "done" on scope exit
  }
};

class Timer
{
  std::string label_;
  std::chrono::steady_clock::time_point t0_, last_;
  bool running_ = false;

public:
  Timer() = default;

  void start(std::string label)
  {
    label_ = std::move(label);
    t0_ = last_ = std::chrono::steady_clock::now();
    running_ = true;
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  start: " << label_ << C(R) << std::endl;
  }

  void lap(const std::string& tag)
  {
    if (!running_)
      return;
    using namespace std::chrono;
    const auto now = steady_clock::now();
    const auto dt = duration_cast<milliseconds>(now - last_).count();
    const auto tot = duration_cast<milliseconds>(now - t0_).count();
    last_ = now;
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  lap:   " << label_ << " / " << tag << " (+" << dt << " ms, total " << tot
              << " ms)" << C(R) << std::endl;
  }

  long stop()
  {
    if (!running_)
      return 0;
    using namespace std::chrono;
    const auto ms = duration_cast<milliseconds>(steady_clock::now() - t0_).count();
    running_ = false;
    std::lock_guard<std::mutex> lk(_mtx);
    std::cout << C(DIM) << clock_icon() << "  done:  " << label_ << " (" << ms << " ms)" << C(R) << std::endl;
    return ms;
  }

  ~Timer() = default;  // NO-OP
};

}  // namespace logx
}  // namespace task
}  // namespace oscar
