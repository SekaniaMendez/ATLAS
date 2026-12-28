#include "../apps/capture/DenseMap.hpp"
#include <stdexcept>
#include <vector>

int main() {
  using namespace atlas::dense;
  DenseMap map;
  map.seed({-50, 0, 0});
  std::vector<Millimetres> output;
  auto emit = [&](Millimetres p, uint8_t reflectivity, int priority) {
    if (reflectivity != 70 || priority) throw std::runtime_error("Wrong measured representative");
    output.push_back(p);
  };
  for (unsigned i = 1; i <= 4; ++i) {
    map.observe({-26, 0, 0}, 0, i, 1, emit); // original subcell
    map.observe({0, 0, 0}, 0, i, 1, emit);   // unsupported cell
    map.observe({-2, 0, 0}, 0, 1, 1, emit);  // repeated scan
  }
  map.observe({-3, 0, 0}, 0, 2, 1, emit);
  map.observe({-4, 0, 0}, 0, 3, 3, emit); // new segment
  map.observe({-6, 0, 0}, 0, 4, 3, emit);
  map.observe({-24, 0, 0}, 0, 15, 3, emit); // evidence expired
  map.observe({-12, 1, 0}, 70, 16, 3, emit);
  if (!output.empty()) throw std::runtime_error("Unconfirmed point");
  for (unsigned i = 17; i <= 22; ++i) map.observe({-2, 0, 0}, 0, i, 3, emit);
  if (output != std::vector<Millimetres>{{-12, 1, 0}})
    throw std::runtime_error("Medoid missing, duplicated or shifted");

  DenseMap adaptive;
  adaptive.seed({-50, 0, 0}, 2);
  adaptive.seed({-49, 0, 0}, 2); // same root, duplicate evidence is not extra coverage
  adaptive.seed({0, 0, 0}, 1);
  output.clear();
  auto refined = [&](Millimetres p, uint8_t intensity, int priority) {
    if (intensity != 70 || priority != (p[0] < 0 ? 2 : 1))
      throw std::runtime_error("Missing point attributes");
    output.push_back(p);
  };
  for (unsigned i = 1; i <= 5; ++i) {
    adaptive.observe({-38, 0, 0}, 0, i, 1, refined); // same fine slot as -50
    adaptive.observe({-37, 0, 0}, 70, 1, 1, refined); // one scan repeated
    adaptive.observe({-25, 0, 0}, 70, i, 1, refined); // both levels confirm together
  }
  if (output != std::vector<Millimetres>{{-25, 0, 0}})
    throw std::runtime_error("Incorrect splitting or repeated observation");
  // Seeded parent, new fine child. Evidence across segments must not count.
  adaptive.observe({-34, 0, 0}, 0, 2, 1, refined);
  adaptive.observe({-37, 0, 0}, 0, 3, 3, refined);
  adaptive.observe({-30, 2, 1}, 70, 4, 3, refined);
  if (output.size() != 1) throw std::runtime_error("Evidence crossed a segment");
  adaptive.observe({-26, 0, 0}, 0, 5, 3, refined);
  // Three separate fine leaves, but all in the same 25 mm parent.
  adaptive.observe({26, 1, 1}, 0, 1, 1, refined);
  adaptive.observe({38, 1, 1}, 70, 2, 1, refined);
  adaptive.observe({39, 14, 1}, 0, 3, 1, refined);
  if (output != std::vector<Millimetres>{{-25, 0, 0}, {-30, 2, 1}, {38, 1, 1}})
    throw std::runtime_error("Missing finer medoid or 25 mm fallback");
  for (unsigned i = 4; i <= 7; ++i) {
    adaptive.observe({38, 2, 1}, 70, i, 1, refined); // coarse sample already covers it
    adaptive.observe({26, 1, 1}, 70, i, 1, refined);
  }
  const auto& stats = adaptive.stats();
  if (output.size() != 4 || stats.geometry_added != 1 || stats.region_added != 1 ||
      stats.geometry_cells != 1 || stats.region_cells != 1 || !stats.example ||
      stats.example->selected != 1)
    throw std::runtime_error("Incorrect adaptive totals or duplicated coarse return");

  for (int invalid : {-1, 4}) {
    try {
      adaptive.seed({50, 0, 0}, invalid);
    } catch (const std::runtime_error&) {
      continue;
    }
    throw std::runtime_error("Accepted invalid priority");
  }
  adaptive.seed({50, 0, 0}, 3);
  adaptive.seed({51, 0, 0}, 3);
  output.clear();
  auto semantic = [&](Millimetres p, uint8_t intensity, int priority) {
    if (intensity != 70 || priority != 3) throw std::runtime_error("Lost YOLO priority");
    output.push_back(p);
  };
  for (unsigned i : {1u, 1u, 2u}) {
    adaptive.observe({63, 0, 0}, 70, i, 1, semantic);
    adaptive.observe({75, 0, 0}, 70, i, 1, semantic);
  }
  if (!output.empty()) throw std::runtime_error("YOLO bypassed scan confirmation");
  for (unsigned i = 3; i <= 6; ++i) {
    adaptive.observe({63, 0, 0}, 70, i, 1, semantic);
    adaptive.observe({75, 0, 0}, 70, i, 1, semantic);
  }
  // The 75 mm return is already counted at the 25 mm level.
  if (output != std::vector<Millimetres>{{63, 0, 0}, {75, 0, 0}} ||
      stats.yolo_cells != 1 || stats.yolo_added != 1 ||
      stats.geometry_cells != 1 || stats.geometry_added != 1 ||
      stats.region_cells != 1 || stats.region_added != 1)
    throw std::runtime_error("YOLO totals include a duplicate or coarse return");
}
