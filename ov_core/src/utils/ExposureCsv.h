#ifndef OV_CORE_EXPOSURE_CSV_H
#define OV_CORE_EXPOSURE_CSV_H

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

namespace ov_core {
/// Timestamp and duration are integer nanoseconds. Do not pass floating point seconds.
inline std::map<int64_t, double> load_exposure_csv(const std::string &path) {
  std::ifstream file(path);
  if (!file)
    throw std::runtime_error("Cannot open exposure CSV: " + path);
  auto trim = [](std::string s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    return first == std::string::npos ? std::string() : s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
  };
  auto integer = [](const std::string &s) {
    if (s.empty() || !std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; }))
      throw std::runtime_error("Expected nonnegative integer nanoseconds, got: " + s);
    return std::stoll(s);
  };
  std::map<int64_t, double> values;
  std::string line;
  size_t number = 0;
  while (std::getline(file, line)) {
    ++number;
    if (number == 1 && line.compare(0, 3, "\xEF\xBB\xBF") == 0)
      line.erase(0, 3);
    line = trim(line);
    if (line.empty() || line[0] == '#')
      continue;
    const auto comma = line.find(',');
    if (comma == std::string::npos || line.find(',', comma + 1) != std::string::npos)
      throw std::runtime_error("Expected timestamp_ns,exposure_ns at CSV line " + std::to_string(number));
    const std::string t = trim(line.substr(0, comma));
    const std::string e = trim(line.substr(comma + 1));
    if (t == "timestamp_ns" && e == "exposure_ns")
      continue;
    const int64_t stamp = integer(t), duration = integer(e);
    if (duration <= 0 || duration > 1000000000LL)
      throw std::runtime_error("Exposure outside (0,1] seconds at CSV line " + std::to_string(number));
    if (!values.emplace(stamp, duration * 1e-9).second)
      throw std::runtime_error("Duplicate image timestamp at CSV line " + std::to_string(number));
  }
  if (values.empty())
    throw std::runtime_error("Exposure CSV has no observations: " + path);
  return values;
}
} // namespace ov_core
#endif
