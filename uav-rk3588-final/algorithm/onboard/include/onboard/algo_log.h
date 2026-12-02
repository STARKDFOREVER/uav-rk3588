#ifndef ONBOARD_ALGO_LOG_H
#define ONBOARD_ALGO_LOG_H

// 算法日志：一个按启动时刻命名的文本文件，用来离线排查规划 / 避障 / 协议问题。
//   - 只有显式 open() 之后才写盘；未打开时所有写入都是空操作（单测不会产生文件）。
//   - 规划工作线程与控制主线程都会写，内部用互斥锁保证行不交错。
//   - 行首格式与 comm_raw.log 保持一致：MM-DD HH:MM:SS:mmm
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <mutex>
#include <string>
#include <sys/stat.h>

namespace ego_onboard {

class AlgoLog {
 public:
  static AlgoLog &instance() {
    static AlgoLog log;
    return log;
  }

  // 在 dir 下创建 <prefix>_YYYYmmdd_HHMMSS.log；目录不存在会自动创建。
  bool open(const std::string &dir, const std::string &prefix = "algo") {
    std::lock_guard<std::mutex> lk(m_);
    if (file_.is_open())
      return true;
    if (!dir.empty() && ::mkdir(dir.c_str(), 0755) != 0 && errno != EEXIST)
      return false;
    char stamp[32];
    timeStamp(stamp, sizeof(stamp), true);
    path_ = (dir.empty() ? std::string() : dir + "/") + prefix + "_" + stamp + ".log";
    file_.open(path_.c_str(), std::ios::out | std::ios::trunc);
    if (!file_.is_open())
      return false;
    enabled_.store(true, std::memory_order_relaxed);
    return true;
  }

  bool enabled() const { return enabled_.load(std::memory_order_relaxed); }
  const std::string &path() const { return path_; }

  // printf 风格；调用方负责换行（没有换行会自动补）。
  void write(const char *fmt, ...) {
    if (!enabled())
      return;
    char msg[4096];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    char stamp[40];
    timeStamp(stamp, sizeof(stamp), false);
    std::lock_guard<std::mutex> lk(m_);
    if (!file_.is_open())
      return;
    file_ << stamp << ' ' << msg;
    const size_t n = std::strlen(msg);
    if (n == 0 || msg[n - 1] != '\n')
      file_ << '\n';
    if (++lines_ % 16 == 0)
      file_.flush();
  }

  void flush() {
    std::lock_guard<std::mutex> lk(m_);
    if (file_.is_open())
      file_.flush();
  }

  static std::string hex(const uint8_t *data, size_t len) {
    static const char kHex[] = "0123456789ABCDEF";
    std::string s;
    s.reserve(len * 3);
    for (size_t i = 0; i < len; ++i) {
      if (i)
        s.push_back(' ');
      s.push_back(kHex[data[i] >> 4]);
      s.push_back(kHex[data[i] & 0x0F]);
    }
    return s;
  }

 private:
  AlgoLog() {}
  ~AlgoLog() { flush(); }
  AlgoLog(const AlgoLog &) = delete;
  AlgoLog &operator=(const AlgoLog &) = delete;

  // with_date=true  -> 20261127_153203（文件名）
  // with_date=false -> 11-27 15:32:03:123（行首）
  static void timeStamp(char *buf, size_t n, bool with_date) {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const int ms = (int)(duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000);
    const std::time_t sec = system_clock::to_time_t(now);
    struct tm tmv;
    localtime_r(&sec, &tmv);
    if (with_date)
      std::snprintf(buf, n, "%04d%02d%02d_%02d%02d%02d", tmv.tm_year + 1900, tmv.tm_mon + 1,
                    tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    else
      std::snprintf(buf, n, "%02d-%02d %02d:%02d:%02d:%03d", tmv.tm_mon + 1, tmv.tm_mday,
                    tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ms < 0 ? 0 : ms);
  }

  std::mutex m_;
  std::ofstream file_;
  std::string path_;
  std::atomic<bool> enabled_{false};
  uint64_t lines_ = 0;
};

} // namespace ego_onboard

// 常用简写：ALOGF("[PLAN] ...");
#define ALOGF(...) ::ego_onboard::AlgoLog::instance().write(__VA_ARGS__)

#endif
