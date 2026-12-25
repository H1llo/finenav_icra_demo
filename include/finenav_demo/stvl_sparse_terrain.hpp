#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

#include <Temperal_voxel_map/Temperal_voxel_map.hpp>

namespace finenav::demo {

struct StvlSparseTerrainConfig {
  double ground_clearance{0.12};
  double robot_height{1.0};
  double max_step_height{0.11};
  double slope_max{0.40};       // ~23 deg (accounts for 0.05m voxel Z-quantization)
  double roughness_max{0.80};
  int coarse_scale{5};          // 5 x 0.05m = 0.25m coarse cells
  double coarse_slope_max{0.36};
  double max_ground_dev{0.20};
  int neighbor_radius{4};       // 0.45m x 0.45m window suppresses 0.05m Z-staircase artifacts
  int min_pca_neighbors{6};
  int isolated_obstacle_min_voxels{2};
};

// 6-stage coarse-to-fine sparse terrain analysis on STVL 3D occupied voxels.
// Populates `dynamic_lethal` (size width*height, values 0 or 254).
inline void analyzeStvlSparseTerrain(
    const Temperal_voxel_map::TemperalVoxelMap& map,
    double robot_z,
    double ground_z_offset,
    int width,
    int height,
    double origin_x,
    double origin_y,
    double resolution,
    const StvlSparseTerrainConfig& cfg,
    std::vector<std::uint8_t>& dynamic_lethal) {
  const std::size_t cells = static_cast<std::size_t>(width) * height;
  dynamic_lethal.assign(cells, 0);
  if (width <= 0 || height <= 0 || resolution <= 0.0) return;

  const double z_anchor = robot_z - ground_z_offset;
  const double z_lo_clip = z_anchor - 1.5;
  const double z_hi_clip = z_anchor + cfg.robot_height + 0.5;
  const int cs = std::max(1, cfg.coarse_scale);
  const int cw = (width + cs - 1) / cs;
  const int ch = (height + cs - 1) / cs;
  const std::size_t c_cells = static_cast<std::size_t>(cw) * ch;

  // Bin occupied voxels into fine columns and coarse cells in one sparse pass.
  std::vector<std::vector<float>> col_zs(cells);
  std::vector<std::vector<float>> coarse_zs(c_cells);
  map.forEachOccupied([&](const finenav::common::Position3D& p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
    if (p.z < z_lo_clip || p.z > z_hi_clip) return;
    const int ix = static_cast<int>(std::floor((p.x - origin_x) / resolution + 0.5));
    const int iy = static_cast<int>(std::floor((p.y - origin_y) / resolution + 0.5));
    if (ix < 0 || iy < 0 || ix >= width || iy >= height) return;
    const float zf = static_cast<float>(p.z);
    col_zs[static_cast<std::size_t>(iy) * width + ix].push_back(zf);
    const int cx = ix / cs;
    const int cy = iy / cs;
    coarse_zs[static_cast<std::size_t>(cy) * cw + cx].push_back(zf);
  });

  // --- Stage 1: Coarse continuous reference ground z_ref(x, y) ---
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> c_cand(c_cells, kNaN);
  for (std::size_t ci = 0; ci < c_cells; ++ci) {
    auto& zs = coarse_zs[ci];
    if (zs.empty()) continue;
    const std::size_t q = std::min(zs.size() - 1, static_cast<std::size_t>(zs.size() * 0.15));
    std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(q), zs.end());
    c_cand[ci] = zs[q];
  }

  const int rcx = std::clamp((width / 2) / cs, 0, cw - 1);
  const int rcy = std::clamp((height / 2) / cs, 0, ch - 1);
  const int seed_rad = std::max(2, static_cast<int>(std::ceil(1.0 / (cs * resolution))));
  std::vector<float> near_zs;
  for (int dy = -seed_rad; dy <= seed_rad; ++dy) {
    const int cy = rcy + dy;
    if (cy < 0 || cy >= ch) continue;
    for (int dx = -seed_rad; dx <= seed_rad; ++dx) {
      const int cx = rcx + dx;
      if (cx < 0 || cx >= cw) continue;
      const float z = c_cand[static_cast<std::size_t>(cy) * cw + cx];
      if (std::isfinite(z) && std::abs(static_cast<double>(z) - z_anchor) <= 0.35) {
        near_zs.push_back(z);
      }
    }
  }
  double seed_z = z_anchor;
  if (!near_zs.empty()) {
    const std::size_t mid = near_zs.size() / 2;
    std::nth_element(near_zs.begin(), near_zs.begin() + static_cast<std::ptrdiff_t>(mid), near_zs.end());
    seed_z = near_zs[mid];
  }

  std::vector<float> c_z(c_cells, kNaN);
  std::vector<std::uint8_t> c_vis(c_cells, 0);
  std::queue<int> bfs;
  for (int dy = -seed_rad; dy <= seed_rad; ++dy) {
    const int cy = rcy + dy;
    if (cy < 0 || cy >= ch) continue;
    for (int dx = -seed_rad; dx <= seed_rad; ++dx) {
      const int cx = rcx + dx;
      if (cx < 0 || cx >= cw) continue;
      const int ci = cy * cw + cx;
      if (std::isfinite(c_cand[ci]) && std::abs(static_cast<double>(c_cand[ci]) - seed_z) <= 0.14) {
        c_z[ci] = c_cand[ci];
        c_vis[ci] = 1;
        bfs.push(ci);
      }
    }
  }
  if (bfs.empty()) {
    const int ci = rcy * cw + rcx;
    c_z[ci] = static_cast<float>(seed_z);
    c_vis[ci] = 1;
    bfs.push(ci);
  }

  const double coarse_res = cs * resolution;
  const double step_card = std::max(0.08, cfg.coarse_slope_max * coarse_res);
  const double step_diag = step_card * 1.41421356;
  static constexpr std::array<int, 8> kDx{-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr std::array<int, 8> kDy{-1, -1, -1, 0, 0, 1, 1, 1};
  while (!bfs.empty()) {
    const int cur = bfs.front();
    bfs.pop();
    const int cx = cur % cw;
    const int cy = cur / cw;
    const double z0 = c_z[cur];
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + kDx[k];
      const int ny = cy + kDy[k];
      if (nx < 0 || ny < 0 || nx >= cw || ny >= ch) continue;
      const int ni = ny * cw + nx;
      if (c_vis[ni] || !std::isfinite(c_cand[ni])) continue;
      const double lim = (kDx[k] != 0 && kDy[k] != 0) ? step_diag : step_card;
      if (std::abs(static_cast<double>(c_cand[ni]) - z0) <= lim) {
        c_z[ni] = c_cand[ni];
        c_vis[ni] = 1;
        bfs.push(ni);
      }
    }
  }

  // Multi-source BFS hole fill for unvisited coarse cells + harmonic smoothing.
  std::vector<std::uint8_t> c_filled = c_vis;
  std::queue<int> fill_q;
  for (int ci = 0; ci < static_cast<int>(c_cells); ++ci) {
    if (c_vis[ci]) fill_q.push(ci);
  }
  while (!fill_q.empty()) {
    const int cur = fill_q.front();
    fill_q.pop();
    const int cx = cur % cw;
    const int cy = cur / cw;
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + kDx[k];
      const int ny = cy + kDy[k];
      if (nx < 0 || ny < 0 || nx >= cw || ny >= ch) continue;
      const int ni = ny * cw + nx;
      if (c_filled[ni]) continue;
      c_z[ni] = c_z[cur];
      c_filled[ni] = 1;
      fill_q.push(ni);
    }
  }
  std::vector<float> c_tmp = c_z;
  for (int iter = 0; iter < 6; ++iter) {
    for (int cy = 0; cy < ch; ++cy) {
      for (int cx = 0; cx < cw; ++cx) {
        const int ci = cy * cw + cx;
        if (c_vis[ci]) continue;
        double sum = 0.0;
        int cnt = 0;
        if (cx > 0) { sum += c_z[ci - 1]; ++cnt; }
        if (cx + 1 < cw) { sum += c_z[ci + 1]; ++cnt; }
        if (cy > 0) { sum += c_z[ci - cw]; ++cnt; }
        if (cy + 1 < ch) { sum += c_z[ci + cw]; ++cnt; }
        if (cnt > 0) c_tmp[ci] = static_cast<float>(sum / cnt);
      }
    }
    c_z.swap(c_tmp);
  }

  // Bilinear upsample coarse z_ref to fine 0.05m grid.
  std::vector<float> z_ref(cells, static_cast<float>(seed_z));
  for (int y = 0; y < height; ++y) {
    const double fy = (static_cast<double>(y) + 0.5) / cs - 0.5;
    const int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, ch - 1);
    const int y1 = std::min(ch - 1, y0 + 1);
    const double wy = std::clamp(fy - y0, 0.0, 1.0);
    for (int x = 0; x < width; ++x) {
      const double fx = (static_cast<double>(x) + 0.5) / cs - 0.5;
      const int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, cw - 1);
      const int x1 = std::min(cw - 1, x0 + 1);
      const double wx = std::clamp(fx - x0, 0.0, 1.0);
      const double z00 = c_z[static_cast<std::size_t>(y0) * cw + x0];
      const double z10 = c_z[static_cast<std::size_t>(y0) * cw + x1];
      const double z01 = c_z[static_cast<std::size_t>(y1) * cw + x0];
      const double z11 = c_z[static_cast<std::size_t>(y1) * cw + x1];
      const double z0 = z00 * (1.0 - wx) + z10 * wx;
      const double z1 = z01 * (1.0 - wx) + z11 * wx;
      z_ref[static_cast<std::size_t>(y) * width + x] = static_cast<float>(z0 * (1.0 - wy) + z1 * wy);
    }
  }

  // --- Stage 2: Fine 0.05m 3D clearance & ground selection ---
  std::vector<float> ground_z(cells, kNaN);
  std::vector<std::uint16_t> obs_voxels(cells, 0);
  for (std::size_t i = 0; i < cells; ++i) {
    const auto& zs = col_zs[i];
    if (zs.empty()) continue;
    const double zr = z_ref[i];
    const double obs_lo = zr + cfg.ground_clearance;
    const double obs_hi = zr + cfg.robot_height;
    float best_g = -std::numeric_limits<float>::infinity();
    std::uint16_t obs_cnt = 0;
    for (float z : zs) {
      if (z >= obs_lo && z <= obs_hi) {
        if (obs_cnt < 65535) ++obs_cnt;
      }
      if (std::abs(static_cast<double>(z) - zr) <= cfg.max_ground_dev && z > best_g) {
        best_g = z;
      }
    }
    if (obs_cnt > 0) {
      dynamic_lethal[i] = 254;
      obs_voxels[i] = obs_cnt;
    }
    if (std::isfinite(best_g)) {
      ground_z[i] = best_g;
    }
  }

  // --- Stage 3: Unilateral 4-neighbor step detection ---
  const auto check_step = [&](std::size_t a, std::size_t b) {
    const float za = ground_z[a];
    const float zb = ground_z[b];
    if (!std::isfinite(za) || !std::isfinite(zb)) return;
    if (std::abs(static_cast<double>(za) - static_cast<double>(zb)) <= cfg.max_step_height) return;
    const double da = std::abs(static_cast<double>(za) - static_cast<double>(z_ref[a]));
    const double db = std::abs(static_cast<double>(zb) - static_cast<double>(z_ref[b]));
    if (da > db + 0.02) {
      dynamic_lethal[a] = 254;
    } else if (db > da + 0.02) {
      dynamic_lethal[b] = 254;
    } else {
      dynamic_lethal[a] = 254;
      dynamic_lethal[b] = 254;
    }
  };
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * width + x;
      if (x + 1 < width) check_step(i, i + 1);
      if (y + 1 < height) check_step(i, i + static_cast<std::size_t>(width));
    }
  }

  // --- Stage 4: Support-gated neighborhood PCA (slope & roughness) ---
  const int R = std::max(1, cfg.neighbor_radius);
  const int min_nb = std::max(3, cfg.min_pca_neighbors);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * width + x;
      if (dynamic_lethal[i] == 254 || !std::isfinite(ground_z[i])) continue;
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      int cnt = 0;
      const int y0 = std::max(0, y - R), y1 = std::min(height - 1, y + R);
      const int x0 = std::max(0, x - R), x1 = std::min(width - 1, x + R);
      for (int ny = y0; ny <= y1; ++ny) {
        const std::size_t row = static_cast<std::size_t>(ny) * width;
        for (int nx = x0; nx <= x1; ++nx) {
          const float gz = ground_z[row + nx];
          if (!std::isfinite(gz)) continue;
          mean.x() += (nx - x) * resolution;
          mean.y() += (ny - y) * resolution;
          mean.z() += gz;
          ++cnt;
        }
      }
      if (cnt < min_nb) continue;
      mean /= static_cast<double>(cnt);
      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (int ny = y0; ny <= y1; ++ny) {
        const std::size_t row = static_cast<std::size_t>(ny) * width;
        for (int nx = x0; nx <= x1; ++nx) {
          const float gz = ground_z[row + nx];
          if (!std::isfinite(gz)) continue;
          const Eigen::Vector3d d((nx - x) * resolution - mean.x(),
                                  (ny - y) * resolution - mean.y(),
                                  static_cast<double>(gz) - mean.z());
          cov.noalias() += d * d.transpose();
        }
      }
      cov /= static_cast<double>(cnt);
      // De-bias uniform Z-quantization variance (res^2 / 12) from discrete voxel centers.
      cov(2, 2) = std::max(0.0, cov(2, 2) - (resolution * resolution) / 12.0);
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver;
      solver.computeDirect(cov.cast<float>());
      if (solver.info() != Eigen::Success) continue;
      const auto ev = solver.eigenvalues().cwiseMax(0.0f).eval();
      if (ev[1] > 1e-10f) {
        const double nz = std::clamp(std::abs(static_cast<double>(solver.eigenvectors()(2, 0))), 0.0, 1.0);
        const double slope = std::acos(nz);
        const double roughness = 1.0 - static_cast<double>(ev[1] - ev[0]) / static_cast<double>(ev[1] + ev[0]);
        if (slope > cfg.slope_max || roughness > cfg.roughness_max) {
          dynamic_lethal[i] = 254;
        }
      }
    }
  }

  // --- Stage 5: Isolated 1-cell speck filter ---
  const auto snap = dynamic_lethal;
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * width + x;
      if (snap[i] != 254) continue;
      if (static_cast<int>(obs_voxels[i]) >= cfg.isolated_obstacle_min_voxels) continue;
      bool has_nb = false;
      for (int dy = -1; dy <= 1 && !has_nb; ++dy) {
        const int ny = y + dy;
        if (ny < 0 || ny >= height) continue;
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) continue;
          const int nx = x + dx;
          if (nx >= 0 && nx < width && snap[static_cast<std::size_t>(ny) * width + nx] == 254) {
            has_nb = true;
            break;
          }
        }
      }
      if (!has_nb) dynamic_lethal[i] = 0;
    }
  }
}

}  // namespace finenav::demo
