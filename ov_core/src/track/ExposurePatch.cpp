#include "ExposurePatch.h"
#include <stdexcept>

#include "cam/CamBase.h"
#include "cam/CamEqui.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>

using namespace ov_core;

namespace {
constexpr int kReferenceSize = 41;
constexpr int kPatchRadius = 5;
constexpr int kSamples = 7;
constexpr int kPatchPixels = (2 * kPatchRadius + 1) * (2 * kPatchRadius + 1);

bool bilinear(const cv::Mat1f &img, double x, double y, double &value) {
  if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= img.cols - 1 || y >= img.rows - 1)
    return false;
  const int ix = static_cast<int>(x), iy = static_cast<int>(y);
  const double dx = x - ix, dy = y - iy;
  value = (1 - dy) * ((1 - dx) * img(iy, ix) + dx * img(iy, ix + 1)) +
          dy * ((1 - dx) * img(iy + 1, ix) + dx * img(iy + 1, ix + 1));
  return true;
}

Eigen::Vector3d ray(CamBase &camera, const Eigen::Vector2d &p) {
  const Eigen::Vector2d norm = camera.undistort_d(p);
  return Eigen::Vector3d(norm.x(), norm.y(), 1.0);
}

bool project(CamBase &camera, const Eigen::Vector3d &r, Eigen::Vector2d &p) {
  if (r.z() <= 1e-6 || !r.allFinite())
    return false;
  p = camera.distort_d(r.head<2>() / r.z());
  return p.allFinite();
}

struct Motion {
  Eigen::Matrix3d ref_to_mid;
  std::array<Eigen::Matrix3d, kSamples> ref_to_sample;
};

// Cache calibration once per fit. CamBase's scalar interfaces create OpenCV
// matrices and copy dynamic Eigen calibration vectors for each pixel.
struct PatchCamera {
  CamBase &base;
  bool equidistant;
  cv::Matx33d K;
  cv::Vec4d D;
  explicit PatchCamera(CamBase &camera)
      : base(camera), equidistant(dynamic_cast<CamEqui *>(&camera) != nullptr), K(camera.get_K()), D(camera.get_D()) {}
};

void patch_rays(const PatchCamera &camera, const std::array<Eigen::Vector2d, kPatchPixels + 1> &pixels,
                std::array<Eigen::Vector3d, kPatchPixels + 1> &rays) {
  if (camera.equidistant) {
    std::array<cv::Point2f, kPatchPixels + 1> input, normalized;
    for (size_t i = 0; i < pixels.size(); ++i)
      input[i] = cv::Point2f(static_cast<float>(pixels[i].x()), static_cast<float>(pixels[i].y()));
    cv::Mat src(kPatchPixels + 1, 1, CV_32FC2, input.data());
    cv::Mat dst(kPatchPixels + 1, 1, CV_32FC2, normalized.data());
    cv::fisheye::undistortPoints(src, dst, camera.K, camera.D);
    for (size_t i = 0; i < pixels.size(); ++i)
      rays[i] = Eigen::Vector3d(normalized[i].x, normalized[i].y, 1.0);
  } else {
    for (size_t i = 0; i < pixels.size(); ++i)
      rays[i] = ray(camera.base, pixels[i]);
  }
}

bool project(const PatchCamera &camera, const Eigen::Vector3d &r, Eigen::Vector2d &p) {
  if (!camera.equidistant)
    return project(camera.base, r, p);
  if (r.z() <= 1e-6 || !r.allFinite())
    return false;
  // Preserve the float normalized coordinates used by CamBase::distort_d.
  const float x = static_cast<float>(r.x() / r.z()), y = static_cast<float>(r.y() / r.z());
  const double radius = std::sqrt(x * x + y * y);
  const double theta = std::atan(radius), theta2 = theta * theta;
  const double theta_d = theta * (1.0 + theta2 * (camera.D[0] + theta2 *
                          (camera.D[1] + theta2 * (camera.D[2] + theta2 * camera.D[3]))));
  const double scale = radius > 1e-8 ? theta_d / radius : 1.0;
  p.x() = static_cast<float>(camera.K(0, 0) * (x * scale) + camera.K(0, 2));
  p.y() = static_cast<float>(camera.K(1, 1) * (y * scale) + camera.K(1, 2));
  return p.allFinite();
}

bool model(const cv::Mat1f &image, const PatchCamera &camera, const ExposurePatch::Reference &ref, const Motion &motion,
           cv::Point2f point, Eigen::VectorXd &residual, double &cost,
           cv::Mat1f *predicted_patch = nullptr, cv::Mat1f *observed_patch = nullptr) {
  constexpr int n = kPatchPixels;
  Eigen::VectorXd predicted(n), observed(n);
  std::array<Eigen::Vector2d, n + 1> pixels;
  std::array<Eigen::Vector3d, n + 1> rays;
  int pixel_index = 0;
  for (int y = -kPatchRadius; y <= kPatchRadius; ++y)
    for (int x = -kPatchRadius; x <= kPatchRadius; ++x)
      pixels[pixel_index++] = Eigen::Vector2d(point.x + x, point.y + y);
  pixels[n] = Eigen::Vector2d(point.x, point.y);
  patch_rays(camera, pixels, rays);
  Eigen::Vector2d center_ref;
  if (!project(camera, motion.ref_to_mid.transpose() * rays[n], center_ref))
    return false;
  int index = 0;
  for (int y = -kPatchRadius; y <= kPatchRadius; ++y) {
    for (int x = -kPatchRadius; x <= kPatchRadius; ++x, ++index) {
      const Eigen::Vector2d &target = pixels[index];
      double target_intensity;
      if (!bilinear(image, target.x(), target.y(), target_intensity))
        return false;
      observed(index) = target_intensity;
      double accum = 0;
      for (const auto &ref_to_t : motion.ref_to_sample) {
        Eigen::Vector2d src;
        if (!project(camera, ref_to_t.transpose() * rays[index], src))
          return false;
        double intensity;
        // The KLT midpoint supplies the inter-frame translation. The rotation
        // supplies the within-exposure deformation of the reference texture.
        if (!bilinear(ref.pixels, (kReferenceSize - 1) * 0.5 + src.x() - center_ref.x(),
                      (kReferenceSize - 1) * 0.5 + src.y() - center_ref.y(), intensity))
          return false;
        accum += intensity;
      }
      predicted(index) = accum / kSamples;
    }
  }
  // Marginalize a per-patch affine brightness change; fit is still evaluated
  // on the raw (non histogram-equalized) image.
  const double mean_p = predicted.mean(), mean_o = observed.mean();
  const Eigen::VectorXd centered_p = predicted.array() - mean_p;
  const double var_p = centered_p.squaredNorm();
  if (var_p < 100.0 * n)
    return false;
  const double gain = centered_p.dot((observed.array() - mean_o).matrix()) / var_p;
  if (gain < 0.4 || gain > 2.5)
    return false;
  residual = observed - (gain * centered_p.array() + mean_o).matrix();
  if (predicted_patch && observed_patch) {
    predicted_patch->create(2 * kPatchRadius + 1, 2 * kPatchRadius + 1);
    observed_patch->create(2 * kPatchRadius + 1, 2 * kPatchRadius + 1);
    for (int i = 0; i < n; ++i) {
      (*predicted_patch)(i / (2 * kPatchRadius + 1), i % (2 * kPatchRadius + 1)) =
          static_cast<float>(gain * centered_p(i) + mean_o);
      (*observed_patch)(i / (2 * kPatchRadius + 1), i % (2 * kPatchRadius + 1)) =
          static_cast<float>(observed(i));
    }
  }
  cost = residual.squaredNorm();
  return std::isfinite(cost);
}
} // namespace

bool ExposurePatch::rotation_between(const CameraData &data, double from, double to, Eigen::Matrix3d &rotation) {
  const auto &samples = data.exposure_imu;
  if (samples.size() < 2 || from + data.cam_to_imu_offset < samples.front().timestamp ||
      to + data.cam_to_imu_offset > samples.back().timestamp || to < from)
    return false;
  rotation.setIdentity();
  double time = from + data.cam_to_imu_offset;
  const double end = to + data.cam_to_imu_offset;
  auto it = std::upper_bound(samples.begin(), samples.end(), time,
                             [](double value, const ImuData &sample) { return value < sample.timestamp; });
  while (time < end - 1e-10 && it != samples.end()) {
    const ImuData &a = *(it - 1), &b = *it;
    const double step_end = std::min(end, b.timestamp);
    if (b.timestamp - a.timestamp > 0.03 || step_end <= time)
      return false;
    const double alpha = (0.5 * (time + step_end) - a.timestamp) / (b.timestamp - a.timestamp);
    const Eigen::Vector3d omega = data.R_ItoC * ((1 - alpha) * a.wm + alpha * b.wm - data.gyro_bias);
    const double angle = omega.norm() * (step_end - time);
    if (!std::isfinite(angle))
      return false;
    if (angle > 1e-12)
      rotation = Eigen::AngleAxisd(-angle, omega.normalized()).toRotationMatrix() * rotation;
    time = step_end;
    if (time >= b.timestamp - 1e-10)
      ++it;
  }
  return time >= end - 1e-9;
}

double ExposurePatch::streak_pixels(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time,
                                    double duration) {
  Eigen::Matrix3d start_to_mid, start_to_end;
  const double start = time - duration * 0.5;
  if (duration <= 0 || !rotation_between(data, start, time, start_to_mid) ||
      !rotation_between(data, start, time + duration * 0.5, start_to_end))
    return -1.0;
  Eigen::Vector2d p0, p1;
  const Eigen::Vector3d midpoint_ray = ray(camera, Eigen::Vector2d(point.x, point.y));
  if (!project(camera, start_to_mid.transpose() * midpoint_ray, p0) ||
      !project(camera, start_to_end * start_to_mid.transpose() * midpoint_ray, p1))
    return -1.0;
  return (p1 - p0).norm();
}

cv::Point2f ExposurePatch::rotate_pixel(const CameraData &data, CamBase &camera, const cv::Point2f &point, double from, double to) {
  Eigen::Matrix3d R; // rays at the earlier time -> rays at the later time
  if (!rotation_between(data, std::min(from, to), std::max(from, to), R))
    throw std::runtime_error("rotate_pixel: no IMU coverage");
  if (to < from)
    R.transposeInPlace();
  Eigen::Vector2d p(point.x, point.y);
  project(camera, R * ray(camera, p), p);
  return cv::Point2f(p.x(), p.y());
}

std::vector<cv::Point2f> ExposurePatch::blur_path(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time,
                                                  double duration) {
  std::vector<cv::Point2f> path;
  const cv::Point2f mid = rotate_pixel(data, camera, point, time, time); // same float round trip as the samples
  for (int k = -4; k <= 4; ++k)
    path.push_back(rotate_pixel(data, camera, point, time, time + duration * k / 8.0) - mid);
  return path;
}

cv::Mat1f ExposurePatch::blur_kernel(const std::vector<cv::Point2f> &path) {
  float reach = 0;
  for (const auto &d : path)
    reach = std::max(reach, std::max(std::abs(d.x), std::abs(d.y)));
  const int h = static_cast<int>(std::ceil(reach)) + 1, n = 200;
  cv::Mat1f kernel = cv::Mat1f::zeros(2 * h + 1, 2 * h + 1);
  for (int i = 0; i < n; ++i) {
    const float s = (i + 0.5f) * (path.size() - 1.0f) / n; // interval centres keep the kernel centred on the midpoint
    const int k = static_cast<int>(s);
    const cv::Point2f d = path[k] + (s - k) * (path[k + 1] - path[k]);
    const float x = h - d.x, y = h - d.y;
    const int ix = static_cast<int>(x), iy = static_cast<int>(y);
    const float fx = x - ix, fy = y - iy;
    kernel(iy, ix) += (1 - fx) * (1 - fy) / n;
    kernel(iy, ix + 1) += fx * (1 - fy) / n;
    kernel(iy + 1, ix) += (1 - fx) * fy / n;
    kernel(iy + 1, ix + 1) += fx * fy / n;
  }
  return kernel;
}

bool ExposurePatch::make_reference(const cv::Mat1f &image, cv::Point2f point, double time, Reference &reference) {
  const int half = (kReferenceSize - 1) / 2;
  if (point.x < half + 1 || point.y < half + 1 || point.x >= image.cols - half - 1 ||
      point.y >= image.rows - half - 1)
    return false;
  Reference candidate;
  cv::getRectSubPix(image, cv::Size(kReferenceSize, kReferenceSize), point, candidate.pixels);
  cv::Scalar mean, sd;
  cv::meanStdDev(candidate.pixels, mean, sd);
  if (sd[0] < 12.0)
    return false;
  candidate.point = point;
  candidate.time = time;
  reference = std::move(candidate);
  return true;
}

bool ExposurePatch::refine(const cv::Mat1f &image, CamBase &camera, const CameraData &data, const Reference &reference,
                           cv::Point2f &point, Eigen::Matrix2d &covariance, Diagnostics *debug) {
  if (debug) *debug = Diagnostics();
  auto fail = [debug](const char *reason) { if (debug) debug->reason = reason; return false; };
  if (data.exposure_seconds <= 0 || data.timestamp <= reference.time || data.timestamp - reference.time > 0.35)
    return fail("reference_age_or_exposure");
  Motion motion;
  if (!rotation_between(data, reference.time, data.timestamp, motion.ref_to_mid))
    return fail("imu_reference_to_mid");
  for (int k = 0; k < kSamples; ++k) {
    const double t = data.timestamp + data.exposure_seconds * (double(k) / (kSamples - 1) - 0.5);
    if (!rotation_between(data, reference.time, t, motion.ref_to_sample[k]))
      return fail("imu_reference_to_sample");
  }
  cv::Point2f estimate = point;
  const PatchCamera patch_camera(camera);
  Eigen::Matrix2d hessian;
  Eigen::VectorXd residual;
  double cost = 0.0;
  if (debug) {
    Eigen::VectorXd initial_residual;
    double initial_cost = -1.0;
    if (model(image, patch_camera, reference, motion, estimate, initial_residual, initial_cost,
              &debug->predicted_before, &debug->observed_before)) debug->cost_before = initial_cost;
  }
  for (int iter = 0; iter < 6; ++iter) {
    if (debug) debug->iterations = iter + 1;
    if (!model(image, patch_camera, reference, motion, estimate, residual, cost))
      return fail("model");
    Eigen::MatrixXd J(residual.size(), 2);
    for (int axis = 0; axis < 2; ++axis) {
      cv::Point2f plus = estimate, minus = estimate;
      (axis == 0 ? plus.x : plus.y) += 0.15f;
      (axis == 0 ? minus.x : minus.y) -= 0.15f;
      Eigen::VectorXd rp, rm;
      double cp, cm;
      if (!model(image, patch_camera, reference, motion, plus, rp, cp) ||
          !model(image, patch_camera, reference, motion, minus, rm, cm))
        return fail("finite_difference_model");
      J.col(axis) = (rp - rm) / 0.3;
    }
    hessian = J.transpose() * J;
    if (hessian.determinant() < 1e-5)
      return fail("singular_hessian");
    const Eigen::Vector2d delta = -(hessian + 1e-3 * Eigen::Matrix2d::Identity()).ldlt().solve(J.transpose() * residual);
    if (!delta.allFinite() || delta.norm() > 2.0)
      return fail("large_or_nonfinite_step");
    const cv::Point2f candidate(estimate.x + delta.x(), estimate.y + delta.y());
    Eigen::VectorXd test;
    double next_cost;
    if (!model(image, patch_camera, reference, motion, candidate, test, next_cost) || next_cost > cost * 1.01)
      break;
    estimate = candidate;
    if (delta.norm() < 0.02)
      break;
  }
  if (debug) debug->evaluated_point = estimate;
  // Re-evaluate the curvature at the accepted position, not an earlier iterate.
  if (!model(image, patch_camera, reference, motion, estimate, residual, cost,
             debug ? &debug->predicted_after : nullptr, debug ? &debug->observed_after : nullptr) ||
      cost / residual.size() > 400.0)
    return fail("final_model_or_photometric_error");
  Eigen::MatrixXd J(residual.size(), 2);
  for (int axis = 0; axis < 2; ++axis) {
    cv::Point2f plus = estimate, minus = estimate;
    (axis == 0 ? plus.x : plus.y) += 0.15f;
    (axis == 0 ? minus.x : minus.y) -= 0.15f;
    Eigen::VectorXd rp, rm;
    double cp, cm;
    if (!model(image, patch_camera, reference, motion, plus, rp, cp) ||
        !model(image, patch_camera, reference, motion, minus, rm, cm))
      return fail("final_finite_difference_model");
    J.col(axis) = (rp - rm) / 0.3;
  }
  hessian = J.transpose() * J;
  if (hessian.determinant() < 1e-5)
    return fail("final_singular_hessian");
  const double photometric_variance = std::max(9.0, cost / (residual.size() - 4));
  if (debug) {
    debug->raw_covariance = photometric_variance * hessian.inverse();
    debug->cost_after = cost;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(photometric_variance * hessian.inverse());
  if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() || eig.eigenvalues().maxCoeff() > 25.0)
    return fail("invalid_or_large_covariance");
  if (debug) debug->reason = "success";
  // Keep a conservative pixel floor until empirical covariance calibration.
  covariance = eig.eigenvectors() * eig.eigenvalues().cwiseMax(1.0).asDiagonal() * eig.eigenvectors().transpose();
  point = estimate;
  return true;
}
