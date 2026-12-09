#include "DataVisualization.h"

#include <algorithm>
#include <cmath>
#include <string>

DataVisualization::DataVisualization()
    : ttl_seconds_(data_visualization::kWarningTtlSeconds),
      min_coord_(data_visualization::kMinCoord),
      max_coord_(data_visualization::kMaxCoord) {}


void DataVisualization::renderTopDownView(
    const std::vector<msg_plane_info>& planes,
    uint64_t t,
    std::ostream& out) const {
  const int rows = data_visualization::kRows;
  const int cols = data_visualization::kCols;
  const double span = max_coord_ - min_coord_;

  std::vector<std::string> grid(rows, std::string(cols, '.'));

  for (const auto& plane : planes) {
    if (!std::isfinite(plane.PositionX) ||
        !std::isfinite(plane.PositionY) || plane.PositionX < min_coord_ ||
        plane.PositionX > max_coord_ || plane.PositionY < min_coord_ ||
        plane.PositionY > max_coord_) {
      continue;
    }

    const int col =
        static_cast<int>(((plane.PositionX - min_coord_) / span) * (cols - 1));
    // Row 0 is printed at the top, so invert Y to draw the usual orientation.
    const int row =
        (rows - 1) -
        static_cast<int>(((plane.PositionY - min_coord_) / span) * (rows - 1));

    if (row < 0 || row >= rows || col < 0 || col >= cols) {
      continue;  // outside the drawn airspace window
    }

    const int symbol = ((plane.id % 36) + 36) % 36;
    const char marker = (symbol < 10)
                            ? static_cast<char>('0' + symbol)
                            : static_cast<char>('A' + (symbol - 10));

    if (grid[row][col] != '.' && grid[row][col] != marker) {
      grid[row][col] = '*';  // multiple aircraft share this cell
    } else {
      grid[row][col] = marker;
    }
  }
  std::cout << "\n===========================================\n";
  out << "\n=== ATC Display - Top-Down Airspace (X-Y) | t = " << t << " s | "
      << planes.size() << " aircraft ===\n";
  std::cout << "\n===========================================\n";

  out << "Y: " << static_cast<int>(min_coord_) << " -> "
      << static_cast<int>(max_coord_) << " (bottom -> top)"
      << " | X: " << static_cast<int>(min_coord_) << " -> "
      << static_cast<int>(max_coord_) << " (left -> right)\n\n";

  out << "+" << std::string(cols, '-') << "+\n";
  for (int r = 0; r < rows; ++r) {
    out << "|" << grid[r] << "|\n";
  }
  out << "+" << std::string(cols, '-') << "+\n";

  out << "Legend: [0-9A-Z] aircraft ID | [*] overlap in cell | [.] empty\n";
}