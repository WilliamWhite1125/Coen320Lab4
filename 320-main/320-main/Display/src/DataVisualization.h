#pragma once

#include <chrono>
#include <cstdint>
#include <iostream>
#include <vector>

#include "Msg_structs.h"

namespace data_visualization {
constexpr int kWarningTtlSeconds = 5;
constexpr double kMinCoord = 0.0;
constexpr double kMaxCoord = 100000.0;
constexpr int kRows = 25;
constexpr int kCols = 25;
}  // namespace data_visualization

struct ActiveWarning {
  int planeA;
  int planeB;
  std::chrono::steady_clock::time_point expires;
};

class DataVisualization {
 public:
  DataVisualization();

  void renderTopDownView(const std::vector<msg_plane_info>& planes,
                         uint64_t t,
                         std::ostream& out = std::cout) const;

 private:
  const int ttl_seconds_;
  const double min_coord_;
  const double max_coord_;
  std::vector<ActiveWarning> active_warnings_;
};