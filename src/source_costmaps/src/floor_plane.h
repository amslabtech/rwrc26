#pragma once
#include <source_costmaps/cloud.h>
#include <algorithm>
#include <Eigen/Eigenvalues>
#include <random>
#include <cmath>

namespace source_costmaps {
// Coordinates relative to the camera origin, with axes parallel to base_link.
// Matches the ray selection and scale bounds of placenav.queue_zone.
struct FloorPlane {
  Eigen::Vector3d normal;
  double offset = 0;
  double scale = 0;
};

inline bool fitFloor(const Points& points, const Eigen::Vector3d& origin,
                     double camera_height, FloorPlane& floor) {
  std::vector<Eigen::Vector3d> candidates;
  const double min_up = std::cos(15 * M_PI / 180);
  const double min_down = std::sin(10 * M_PI / 180);
  const double max_slope = std::tan(40 * M_PI / 180);
  for (const auto& point : points) {
    Eigen::Vector3d ray = Eigen::Vector3d(point[0], point[1], point[2]) - origin;
    if (ray.z() < -min_down * ray.norm() && std::abs(ray.y()) < max_slope * ray.x())
      candidates.push_back(ray);
  }
  if (candidates.size() < 200) return false;
  // Score a bounded, repeatable sample on dense camera frames.
  std::mt19937 rng(0);
  if (candidates.size() > 4096) {
    std::shuffle(candidates.begin(), candidates.end(), rng);
    candidates.resize(4096);
  }
  std::uniform_int_distribution<size_t> pick(0, candidates.size()-1);
  size_t best = 0;
  auto inlier = [&](const Eigen::Vector3d& ray) {
    return std::abs(floor.normal.dot(ray) + floor.offset) < 0.05 * floor.offset;
  };
  for (int trial = 0; trial < 80; ++trial) {
    const auto& a = candidates[pick(rng)];
    const auto& b = candidates[pick(rng)];
    const auto& c = candidates[pick(rng)];
    Eigen::Vector3d n = (b-a).cross(c-a);
    if (n.norm() < 1e-9) continue;
    n.normalize();
    if (n.z() < 0) n = -n;
    const double offset = -n.dot(a);
    if (n.z() < min_up || offset <= 1e-6) continue;
    size_t count = 0;
    for (const auto& ray : candidates)
      if (std::abs(n.dot(ray) + offset) < 0.05 * offset) ++count;
    if (count > best) {
      best = count;
      floor.normal = n;
      floor.offset = offset;
    }
  }
  if (best < 200) return false;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (const auto& ray : candidates)
    if (inlier(ray)) center += ray;
  center /= best;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& ray : candidates)
    if (inlier(ray)) covariance += (ray-center) * (ray-center).transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success || solver.eigenvalues()[1] <= 1e-9) return false;
  floor.normal = solver.eigenvectors().col(0);
  if (floor.normal.z() < 0) floor.normal *= -1;
  floor.offset = -floor.normal.dot(center);
  if (floor.normal.z() < min_up || floor.offset <= 1e-6) return false;
  floor.scale = camera_height / floor.offset;
  return floor.scale >= 0.2 && floor.scale <= 3 &&
         std::count_if(candidates.begin(), candidates.end(), inlier) >= 200;
}
}
