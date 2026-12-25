#include "system_stats.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>

SystemStats SystemSampler::sample(const std::vector<int> & sessions)
{
  SystemStats stats;

  unsigned long long total = 0, idle = 0;
  {
    std::ifstream file("/proc/stat");
    std::string label;
    file >> label;
    // user nice system idle iowait irq softirq steal (guest time is already in user)
    for (int i = 0; i < 8; ++i) {
      unsigned long long ticks = 0;
      file >> ticks;
      total += ticks;
      if (i == 3 || i == 4) {
        idle += ticks;
      }
    }
  }
  const double elapsed = total > last_total_ ? static_cast<double>(total - last_total_) : 0.0;
  const bool have_previous = last_total_ != 0 && elapsed > 0.0;
  if (have_previous && idle >= last_idle_) {
    stats.cpu_percent = std::clamp(100.0 * (1.0 - (idle - last_idle_) / elapsed), 0.0, 100.0);
  }
  last_total_ = total;
  last_idle_ = idle;

  {
    std::ifstream file("/proc/meminfo");
    std::string key, unit;
    double value = 0.0, available = 0.0;
    while (file >> key >> value && std::getline(file, unit)) {
      if (key == "MemTotal:") {
        stats.memory_total_mb = value / 1024.0;
      } else if (key == "MemAvailable:") {
        available = value / 1024.0;
      }
    }
    stats.memory_used_mb = stats.memory_total_mb - available;
  }

  {
    std::ifstream file("/sys/class/thermal/thermal_zone0/temp");
    double millidegrees = 0.0;
    if (file >> millidegrees) {
      stats.temperature_c = millidegrees / 1000.0;
    }
  }

  std::map<int, unsigned long long> process_ticks;
  if (!sessions.empty()) {
    std::error_code error;
    for (std::filesystem::directory_iterator it("/proc", error), end; !error && it != end;
      it.increment(error))
    {
      const std::string name = it->path().filename();
      if (!std::all_of(name.begin(), name.end(), [](unsigned char c) {return std::isdigit(c);})) {
        continue;
      }
      std::ifstream file(it->path() / "stat");
      std::string line;
      std::getline(file, line);
      // The program name is in brackets and may contain spaces, so start after the last ')'.
      const auto bracket = line.rfind(')');
      if (bracket == std::string::npos) {
        continue;
      }
      std::istringstream fields(line.substr(bracket + 1));
      std::string state, skip;
      int parent = 0, group = 0, session = 0;
      unsigned long long user = 0, system = 0;
      fields >> state >> parent >> group >> session;
      for (int i = 0; i < 7; ++i) {
        fields >> skip;  // tty_nr, tpgid, flags and four page fault counts
      }
      fields >> user >> system;
      if (!fields || std::find(sessions.begin(), sessions.end(), session) == sessions.end()) {
        continue;
      }
      const int pid = std::stoi(name);
      process_ticks[pid] = user + system;
      const auto last = last_process_ticks_.find(pid);
      double & cpu = stats.session_cpu[session];
      if (have_previous && last != last_process_ticks_.end() && user + system >= last->second) {
        cpu += 100.0 * (user + system - last->second) / elapsed;
      }
    }
  }
  last_process_ticks_ = std::move(process_ticks);
  return stats;
}
