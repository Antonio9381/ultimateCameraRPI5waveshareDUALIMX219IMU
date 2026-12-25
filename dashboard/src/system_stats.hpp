#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

// CPU, memory and temperature of the whole computer, read from /proc and /sys.
struct SystemStats
{
  double cpu_percent = 0.0;              // 100 = every core busy
  double memory_used_mb = 0.0;
  double memory_total_mb = 0.0;
  std::optional<double> temperature_c;   // empty when the computer has no sensor
  std::map<int, double> session_cpu;     // session id -> percent of the whole computer
};

class SystemSampler
{
public:
  // CPU figures cover the time since the previous call. sessions lists the process
  // sessions to measure: run.py starts every command in a session of its own, so a
  // session's total includes everything that command started.
  SystemStats sample(const std::vector<int> & sessions);

private:
  unsigned long long last_total_ = 0;
  unsigned long long last_idle_ = 0;
  std::map<int, unsigned long long> last_process_ticks_;
};
