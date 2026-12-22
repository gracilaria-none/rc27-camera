#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#include <opencv2/imgproc.hpp>

namespace rgbd_free {
namespace {

float quantile(std::vector<float> &values, float fraction) {
  auto pivot = values.begin() + static_cast<size_t>((values.size() - 1) * fraction);
  std::nth_element(values.begin(), pivot, values.end());
  return *pivot;
}

// Project without allocating a full H x W x 3 point cloud.
struct Rays {
  std::vector<float> x, y;
  Rays(cv::Size size, const Camera &k) : x(size.width), y(size.height) {
    for (int i = 0; i < size.width; ++i) x[i] = (i - k[2]) / k[0];
    for (int i = 0; i < size.height; ++i) y[i] = (i - k[3]) / k[1];
  }
  Point at(int u, int v, float z) const { return {x[u] * z, y[v] * z, z}; }
};

struct Basis {
  Point u, v;
  explicit Basis(const Point &n) {
    const Point ref = std::abs(n[2]) < 0.9f ? Point{0, 0, 1} : Point{1, 0, 0};
    u = cv::normalize(n.cross(ref));
    v = n.cross(u);
  }
};

// The minimum eigenvector of the centred covariance is the least-squares normal.
Plane refine(const Points &points) {
  cv::Vec3d sum{};
  for (const auto &p : points) sum += cv::Vec3d(p);
  const cv::Vec3d center = sum / static_cast<double>(points.size());
  cv::Matx33d cov = cv::Matx33d::zeros();
  for (const auto &p : points) {
    const cv::Vec3d delta = cv::Vec3d(p) - center;
    cov += delta * delta.t();
  }
  cv::Matx33d vectors;
  cv::Vec3d values;
  cv::eigen(cov, values, vectors);
  Point normal(vectors(2, 0), vectors(2, 1), vectors(2, 2));
  float d = normal.dot(Point(center));
  if (d > 0) { normal = -normal; d = -d; }
  return {normal, d, 0, static_cast<float>(std::sqrt(std::max(0., values[2]) / points.size()))};
}

Plane fit_plane(const Points &points, float threshold, int iterations, std::mt19937 &rng) {
  // Score hypotheses on a bounded set, then refine and retest all sampled points.
  std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
  const size_t stride = (points.size() + 1199) / 1200;
  const int sample_count = static_cast<int>((points.size() + stride - 1) / stride);
  int best = 0;
  Plane model;
  for (int i = 0; i < iterations; ++i) {
    const Point &a = points[pick(rng)], &b = points[pick(rng)], &c = points[pick(rng)];
    Point n = (b - a).cross(c - a);
    float len = std::sqrt(n.dot(n));
    if (len < 1e-8f) continue;
    n /= len;
    const float d = n.dot(a);
    int count = 0;
    for (size_t j = 0; j < points.size(); j += stride) {
      count += std::abs(n.dot(points[j]) - d) <= threshold;
    }
    if (count > best) {
      best = count;
      model = {n, d};
      if (count == sample_count) break;
    }
  }
  if (!best) return {};
  Points inliers;
  inliers.reserve(points.size());
  for (const auto &p : points) {
    if (std::abs(model.normal.dot(p) - model.d) <= threshold) inliers.push_back(p);
  }
  if (inliers.size() < 3) return {};
  model = refine(inliers);
  int count = 0;
  for (const auto &p : points) count += std::abs(model.normal.dot(p) - model.d) <= threshold;
  model.ratio = float(count) / points.size();
  return model;
}

void check_sphere(const Points &points, float threshold, Fit &fit) {
  cv::Matx44d lhs = cv::Matx44d::zeros();
  cv::Vec4d rhs{};
  for (const auto &p : points) {
    const cv::Vec3d q = cv::Vec3d(p) - cv::Vec3d(fit.median);
    const cv::Vec4d a{2*q[0], 2*q[1], 2*q[2], 1};
    lhs += a * a.t();
    rhs += a * q.dot(q);
  }
  cv::Vec4d sol;
  if (!cv::solve(lhs, rhs, sol, cv::DECOMP_CHOLESKY)) return;
  const Point c{float(sol[0]), float(sol[1]), float(sol[2])};
  const double r2 = sol[3] + c.dot(c);
  if (!(r2 > 0)) return;
  fit.sphere_radius = std::sqrt(r2);
  std::vector<float> residuals;
  int count = 0;
  double sse = 0;
  for (const auto &p : points) {
    const Point delta = p - (c + fit.median);
    float residual = std::sqrt(delta.dot(delta)) - fit.sphere_radius;
    if (std::abs(residual) <= threshold) { ++count; sse += residual * residual; }
    float nearest = INFINITY;
    for (auto &f : fit.facets) nearest = std::min(nearest, std::abs(p.dot(f.normal) - f.d));
    residuals.push_back(nearest);
  }
  fit.sphere_ratio = float(count) / points.size();
  if (count) fit.sphere_rms = std::sqrt(sse / count);
  if (!fit.facets.empty()) fit.facet_p90 = quantile(residuals, 0.90f);
}

}  // namespace

void classify(const cv::Mat3b &hsv, const Options &cfg, cv::Mat1b &colors) {
  cv::parallel_for_(cv::Range(0, hsv.rows), [&](const cv::Range &range) {
    for (int row = range.start; row < range.end; ++row) {
      const auto *src = hsv.ptr<cv::Vec3b>(row);
      auto *dest = colors.ptr<unsigned char>(row);
      for (int col = 0; col < hsv.cols; ++col) {
        const auto &pixel = src[col];
        dest[col] = pixel[1] >= cfg.saturation && pixel[2] >= cfg.value &&
                    pixel[1] * pixel[2] >= cfg.chroma * 255 ? cfg.colors[pixel[0]] : 0;
      }
    }
  }, 16);
}

Segmentation segment(const cv::Mat1f &depth, const Camera &camera, int step,
                     const Options &cfg, cv::Mat1i &labels) {
  Segmentation result;
  const auto valid = [&](float z) { return z > cfg.z_min && z < cfg.z_max; };
  const int min_area = (cfg.min_area - 1) / (step * step) + 1;
  cv::Mat1b mask(depth.size());
  cv::parallel_for_(cv::Range(0, depth.rows), [&](const cv::Range &range) {
    for (int y = range.start; y < range.end; ++y) {
      const auto *row = depth.ptr<float>(y);
      const auto *above = depth.ptr<float>(y ? y - 1 : y);
      auto *out = mask.ptr<unsigned char>(y);
      for (int x = 0; x < depth.cols; ++x) {
        out[x] = 0;
        const float z = row[x];
        if (!valid(z)) continue;
        // Remove one side of a depth step. Four-connectivity prevents a diagonal bridge.
        const auto jump = [&](float a) { return std::abs(z - a) > cfg.jump && valid(a); };
        if (cfg.jump > 0 && ((x && jump(row[x-1])) || jump(above[x]))) continue;

        // A support surface can touch the box without a depth step. Detect a steep
        // local slope at two scales, without estimating a global ground plane.
        bool steep = false;
        for (int r : {4 / step, 8 / step}) {
          if (y < r || y + r >= depth.rows) continue;
          const float a = depth(y-r, x), b = depth(y+r, x);
          const float dz = std::abs(a - b);
          if (valid(a) && valid(b) && dz < 0.14f && dz > 1.1f * (2*r) * z / camera[1]) {
            steep = true;
            break;
          }
        }
        out[x] = !steep;
      }
    }
  }, 8);
  if (cv::countNonZero(mask) < min_area) {
    cv::Mat1b valid_depth;
    cv::inRange(depth, std::nextafter(cfg.z_min, INFINITY),
                std::nextafter(cfg.z_max, -INFINITY), valid_depth);
    if (cv::countNonZero(valid_depth) < min_area) result.status = "not_enough_depth";
    else ++result.background;
    labels.setTo(0);
    return result;
  }

  // Break one-pixel bridges formed by flying pixels near occlusions.
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat());
  cv::Mat stats, centers;
  const int n = cv::connectedComponentsWithStats(mask, labels, stats, centers, 4);
  if (n == 1) ++result.background;
  const float max_height = 2 * cfg.base + cfg.cap + cfg.tolerance;
  std::vector<float> depths;
  std::vector<bool> sparse;
  for (int i = 1; i < n; ++i) {
    const int *s = stats.ptr<int>(i);
    const int x = s[0], y = s[1], w = s[2], h = s[3], area = s[4];
    if (area < min_area || w < 3 || h < 3) {
      ++result.too_small;
      continue;
    }
    const double cx = centers.at<double>(i, 0), cy = centers.at<double>(i, 1);
    // Find a real depth sample even for hollow or partially occluded regions.
    const int row = cvRound(cy);
    int col = cvRound(cx);
    if (labels(row, col) != i) {
      col = x;
      while (col < x + w && labels(row, col) != i) ++col;
      if (col == x + w) continue;
    }
    const float z = depth(row, col);
    const float width = z * w / camera[0], height = z * h / camera[1];
    // Stepped silhouettes occupy less of their bounding box than single faces.
    const float min_fill = height > 1.35f * cfg.base ? 0.50f : 0.70f;
    if ((w == depth.cols && h == depth.rows) || width > max_height ||
        height > max_height * 1.4f || area < 0.45f * w * h) {
      ++result.background;
      continue;
    }
    if (std::min(width, height) < cfg.min_side * 0.65f) {
      ++result.too_small;
      continue;
    }
    depths.push_back(z);
    bool low_fill = area < min_fill * w * h;
    if (low_fill && height <= 1.35f * cfg.base) {
      // Camera roll and perspective enlarge the axis-aligned box of a solid
      // face. Recheck single cubes against their oriented footprint, retaining
      // the same density threshold. Pixel centres span one less than the width.
      std::vector<cv::Point> pixels;
      cv::findNonZero(labels(cv::Rect(x, y, w, h)) == i, pixels);
      const auto size = cv::minAreaRect(pixels).size;
      const float footprint = (size.width + 1.f) * (size.height + 1.f);
      low_fill = area < min_fill * footprint;
    }
    sparse.push_back(low_fill);
    result.regions.push_back({double(i), double(x), double(y), double(w), double(h),
                              double(area), cx, cy});
  }
  // A recessed cap can be separated by the slope filter at the shoulder.
  // Reunite only vertically adjacent, depth-compatible parts of a tower.
  for (size_t j = 0; j < result.regions.size(); ++j) {
    auto &body = result.regions[j];
    const double height = depths[j] * body[4] / camera[1];
    if (sparse[j] || !body[5] || std::abs(height - 2 * cfg.base) > 2 * cfg.tolerance || body[4] < 1.2 * body[3])
      continue;
    for (size_t k = 0; k < result.regions.size(); ++k) {
      auto &cap = result.regions[k];
      const double gap = (body[2] - cap[2] - cap[4]) * depths[j] / camera[1];
      if (!cap[5] || cap[2] >= body[2] || std::abs(gap) > cfg.tolerance ||
          std::abs(depths[k] - depths[j]) > cfg.base / 2 ||
          std::abs(depths[k] * cap[4] / camera[1] - cfg.cap) > cfg.tolerance ||
          cap[6] < body[1] || cap[6] > body[1] + body[3]) continue;
      const cv::Rect upper(cap[1], cap[2], cap[3], cap[4]);
      const cv::Rect combined = upper | cv::Rect(body[1], body[2], body[3], body[4]);
      auto roi = labels(upper);
      roi.setTo(int(body[0]), roi == int(cap[0]));
      const double area = body[5] + cap[5];
      for (int axis : {6, 7})
        body[axis] = (body[axis] * body[5] + cap[axis] * cap[5]) / area;
      body[1] = combined.x;
      body[2] = combined.y;
      body[3] = combined.width;
      body[4] = combined.height;
      body[5] = area;
      cap[5] = 0;
      break;
    }
  }
  // A small cap can be too sparse on its own but valid as part of a tower.
  for (size_t j = 0; j < result.regions.size(); ++j) {
    if (sparse[j] && result.regions[j][5]) {
      ++result.background;
      result.regions[j][5] = 0;
    }
  }
  auto &regions = result.regions;
  regions.erase(std::remove_if(regions.begin(), regions.end(),
                               [](const auto &r) { return r[5] == 0; }), regions.end());
  return result;
}

Fit measure(const cv::Mat1f &depth, const cv::Mat1b &mask, const Camera &camera,
            const Options &cfg, const Point &up) {
  const bool single = up.dot(up) == 0;
  const Rays rays(depth.size(), camera);
  Fit fit;
  const int stride = std::max(1, (cv::countNonZero(mask) + 1599) / 1600);
  int next_sample = 0;
  Points points;
  points.reserve(1600);
  std::vector<float> laplacian;
  Point low{INFINITY, INFINITY, INFINITY}, high = -low;
  Point hmin = low, hmax = high;
  for (int y = 0; y < depth.rows; ++y) {
    for (int x = 0; x < depth.cols; ++x) {
      if (!mask(y, x)) continue;
      float z = depth(y, x);
      if (!(z > cfg.z_min && z < cfg.z_max)) continue;
      const Point p = rays.at(x, y, z);
      for (int j = 0; j < 3; ++j) {
        low[j] = std::min(low[j], p[j]); high[j] = std::max(high[j], p[j]);
      }
      if (!single) {
        const Point flat = p - p.dot(up) * up;
        for (int j = 0; j < 3; ++j) {
          hmin[j] = std::min(hmin[j], flat[j]);
          hmax[j] = std::max(hmax[j], flat[j]);
        }
      }
      if (fit.count++ != next_sample) continue;
      next_sample += stride;
      points.push_back(p);
      if (cfg.adaptive && x > 0 && x + 1 < mask.cols && mask(y, x-1) && mask(y, x+1)) {
        const float a = depth(y, x-1), b = depth(y, x+1);
        if (std::abs(z-a) < 0.03f && std::abs(z-b) < 0.03f)
          laplacian.push_back(std::abs(a + b - 2*z));
      }
    }
  }
  if (points.size() < 3) return fit;
  fit.low = low;
  fit.high = high;
  if (!single) {
    const Point span = hmax - hmin;
    fit.horizontal_extent = std::max({span[0], span[1], span[2]});
  }
  fit.extent = high - low;
  std::vector<float> component(points.size());
  for (int j = 0; j < 3; ++j) {
    for (size_t i = 0; i < points.size(); ++i) component[i] = points[i][j];
    fit.median[j] = quantile(component, 0.5f);
  }
  if (laplacian.size() >= 20) fit.noise = quantile(laplacian, 0.5f) / (0.6745f * std::sqrt(6.f));
  const float threshold = fit.noise > 0 ? std::clamp(2.5f * fit.noise, 0.0025f, 0.012f)
                                        : cfg.plane_threshold;
  Points remaining = points;
  std::mt19937 rng(cfg.seed);
  for (int i = 0; i < 3 && remaining.size() >= 20; ++i) {
    auto plane = fit_plane(remaining, threshold, cfg.iterations, rng);
    plane.ratio *= float(remaining.size()) / points.size();
    if (plane.ratio < cfg.facet_ratio || plane.ratio <= 0) break;
    fit.facets.push_back(plane);
    remaining.erase(std::remove_if(remaining.begin(), remaining.end(), [&](const Point &p) {
      return std::abs(p.dot(plane.normal) - plane.d) <= threshold;
    }), remaining.end());
    if (remaining.size() < cfg.facet_ratio * points.size()) break;
  }
  if (!single) return fit;
  fit.global_rms = refine(points).rms;
  if (fit.global_rms > 0.003f && (fit.facets.empty() || fit.facets.front().ratio < 0.85f)) {
    const float limit = fit.noise > 0 ? std::clamp(3.f * fit.noise, 0.005f, 0.016f)
                                      : cfg.sphere_threshold;
    check_sphere(points, limit, fit);
  }
  if (fit.facets.empty()) return fit;
  const Basis basis(fit.facets.front().normal);
  std::vector<cv::Point2f> projected;
  projected.reserve(points.size());
  for (const auto &p : points) projected.emplace_back(p.dot(basis.u), p.dot(basis.v));
  const auto box = cv::minAreaRect(projected);
  const auto rect = box.size;
  const float angle = box.angle * CV_PI / 180;
  const Point first = std::cos(angle) * basis.u + std::sin(angle) * basis.v;
  const Point normal = fit.facets.front().normal;
  fit.up = normal;
  for (const auto &axis : {first, normal.cross(first)}) {
    if (std::abs(axis[1]) > std::abs(fit.up[1])) fit.up = axis;
  }
  if (fit.up[1] > 0) fit.up = -fit.up;
  fit.size = std::max(rect.width, rect.height);
  fit.aspect = fit.size / std::max(1e-6f, std::min(rect.width, rect.height));
  return fit;
}

}  // namespace rgbd_free
