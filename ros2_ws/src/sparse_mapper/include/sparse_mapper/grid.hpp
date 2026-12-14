#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace sparse_mapper {

struct Config {
  double resolution = 0.04;
  int width = 2500;
  int height = 2500;
  double prior = 0.5;
  double hit = 0.8;
  double miss = 0.2;
  double min_prob = 0.12;
  double max_prob = 0.99;
  double obstacle_threshold = 0.55;
  double preserve_meters = 10.0;
  double range_meters = 8.0;
  double max_z = 0.1;
  bool average_per_cell = false;  // false reproduces the ROS 1 implementation.
  bool enable_relocation = true;
};

inline double log_odds(double p) { return std::log(p / (1.0 - p)); }
inline double probability(double l) { return 1.0 / (1.0 + std::exp(-l)); }

class Grid {
 public:
  explicit Grid(Config config) : config_(config) {
    if (config_.width <= 0 || config_.height <= 0 || config_.resolution <= 0 ||
        config_.prior <= 0 || config_.prior >= 1 || config_.hit <= 0 ||
        config_.hit >= 1 || config_.miss <= 0 || config_.miss >= 1 ||
        config_.min_prob <= 0 || config_.max_prob >= 1 ||
        config_.min_prob >= config_.max_prob || config_.preserve_meters < 0 ||
        config_.range_meters <= 0) {
      throw std::invalid_argument("invalid sparse mapper parameters");
    }
    cells_.assign(static_cast<size_t>(config_.width) * config_.height, -1);
    odds_.assign(cells_.size(), log_odds(config_.prior));
  }

  void set_robot(double x, double y) {
    if (!has_robot_) {
      origin_x_ = x - config_.width * config_.resolution / 2.0;
      origin_y_ = y - config_.height * config_.resolution / 2.0;
      has_robot_ = true;
    }
    robot_x_ = x;
    robot_y_ = y;
  }

  bool has_robot() const { return has_robot_; }
  int width() const { return config_.width; }
  int height() const { return config_.height; }
  double resolution() const { return config_.resolution; }
  double origin_x() const { return origin_x_; }
  double origin_y() const { return origin_y_; }
  const std::vector<int8_t>& cells() const { return cells_; }

  // Return false when the frame requires relocation; the caller can retry the next frame.
  bool update(const std::vector<float>& xyz, const std::vector<uint8_t>& mask) {
    if (!has_robot_ || xyz.size() != mask.size() * 3) return false;
    std::unordered_map<size_t, std::pair<double, int>> pending;
    bool outside = false;
    for (size_t i = 0; i < mask.size(); ++i) {
      const double x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z >= config_.max_z ||
          std::hypot(x - robot_x_, y - robot_y_) > config_.range_meters) continue;
      const int mx = static_cast<int>(std::floor((x - origin_x_) / config_.resolution));
      const int my = static_cast<int>(std::floor((y - origin_y_) / config_.resolution));
      if (mx < 0 || my < 0 || mx >= config_.width || my >= config_.height) {
        outside = true;
        break;
      }
      auto& entry = pending[static_cast<size_t>(my) * config_.width + mx];
      entry.first += log_odds(mask[i] > 127 ? config_.hit : config_.miss);
      ++entry.second;
    }
    if (outside) {
      relocate();
      return false;
    }
    for (const auto& [index, entry] : pending) {
      const double measurement = config_.average_per_cell ? entry.first / entry.second : entry.first;
      const double prior = config_.average_per_cell ? log_odds(config_.prior) : entry.second * log_odds(config_.prior);
      const double p = std::clamp(probability(odds_[index] + measurement - prior),
                                  config_.min_prob, config_.max_prob);
      odds_[index] = log_odds(p);
      cells_[index] = p >= config_.obstacle_threshold ? 100 : 0;
    }
    return true;
  }

  void relocate() {
    if (!has_robot_ || !config_.enable_relocation) return;
    const auto old_cells = cells_;
    const auto old_odds = odds_;
    const double old_x = origin_x_, old_y = origin_y_;
    origin_x_ = robot_x_ - config_.width * config_.resolution / 2.0;
    origin_y_ = robot_y_ - config_.height * config_.resolution / 2.0;
    std::fill(cells_.begin(), cells_.end(), -1);
    std::fill(odds_.begin(), odds_.end(), log_odds(config_.prior));
    const double radius = config_.preserve_meters / 2.0;
    for (int y = 0; y < config_.height; ++y) {
      for (int x = 0; x < config_.width; ++x) {
        const double wx = origin_x_ + (x + 0.5) * config_.resolution;
        const double wy = origin_y_ + (y + 0.5) * config_.resolution;
        if (std::abs(wx - robot_x_) > radius || std::abs(wy - robot_y_) > radius) continue;
        const int ox = static_cast<int>(std::floor((wx - old_x) / config_.resolution));
        const int oy = static_cast<int>(std::floor((wy - old_y) / config_.resolution));
        if (ox < 0 || oy < 0 || ox >= config_.width || oy >= config_.height) continue;
        const size_t old_index = static_cast<size_t>(oy) * config_.width + ox;
        const size_t new_index = static_cast<size_t>(y) * config_.width + x;
        cells_[new_index] = old_cells[old_index];
        odds_[new_index] = old_odds[old_index];
      }
    }
  }

 private:
  Config config_;
  bool has_robot_ = false;
  double robot_x_ = 0, robot_y_ = 0, origin_x_ = 0, origin_y_ = 0;
  std::vector<int8_t> cells_;
  std::vector<double> odds_;
};
}  // namespace sparse_mapper
