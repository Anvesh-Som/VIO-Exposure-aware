// Standalone smoke test: synthesize a rotation-blurred image from a known sharp
// image and recover a feature's exposure-midpoint coordinate.
#include "cam/CamBase.h"
#include "track/ExposurePatch.h"
#include "track/ExposureDebug.h"

#include <cmath>
#include <iostream>

namespace {
class TestCamera final : public ov_core::CamBase {
public:
  TestCamera() : CamBase(128, 128) {}
  Eigen::Vector2f undistort_f(const Eigen::Vector2f &p) override {
    return (p - Eigen::Vector2f(64, 64)) / 120.0f;
  }
  Eigen::Vector2f distort_f(const Eigen::Vector2f &p) override { return 120.0f * p + Eigen::Vector2f(64, 64); }
  void compute_distort_jacobian(const Eigen::Vector2d &, Eigen::MatrixXd &dz_dzn, Eigen::MatrixXd &dz_dzeta) override {
    dz_dzn = 120.0 * Eigen::Matrix2d::Identity();
    dz_dzeta = Eigen::MatrixXd::Zero(2, 8);
  }
};

float bilinear(const cv::Mat1f &image, float x, float y) {
  const int ix = static_cast<int>(x), iy = static_cast<int>(y);
  if (ix < 0 || iy < 0 || ix >= image.cols - 1 || iy >= image.rows - 1)
    return 0.0f;
  const float dx = x - ix, dy = y - iy;
  return (1 - dy) * ((1 - dx) * image(iy, ix) + dx * image(iy, ix + 1)) +
         dy * ((1 - dx) * image(iy + 1, ix) + dx * image(iy + 1, ix + 1));
}
} // namespace

int main() {
  TestCamera camera;
  Eigen::Matrix<double,8,1> calibration; calibration << 120,120,64,64,0,0,0,0; camera.set_value(calibration);
  cv::Mat1f sharp(128, 128), blurred(128, 128);
  for (int y = 0; y < sharp.rows; ++y)
    for (int x = 0; x < sharp.cols; ++x)
      sharp(y, x) = 127 + 32 * std::sin(0.26 * x + 0.09 * y) + 23 * std::cos(0.12 * x - 0.21 * y) +
                    12 * std::sin(0.68 * y + 0.31 * x);

  ov_core::CameraData data;
  data.timestamp = 0.07;
  data.exposure_seconds = 0.02;
  for (int i = 0; i <= 20; ++i) {
    ov_core::ImuData imu;
    imu.timestamp = i * 0.005;
    imu.wm = Eigen::Vector3d(0, 1.5, 0);
    imu.am.setZero();
    data.exposure_imu.push_back(imu);
  }
  for (int y = 0; y < blurred.rows; ++y) {
    for (int x = 0; x < blurred.cols; ++x) {
      float value = 0.0f;
      for (int k = 0; k < 7; ++k) {
        const double t = data.timestamp + data.exposure_seconds * (double(k) / 6.0 - 0.5);
        Eigen::Matrix3d ref_to_t;
        if (!ov_core::ExposurePatch::rotation_between(data, 0.02, t, ref_to_t))
          return 1;
        const Eigen::Vector3d src = ref_to_t.transpose() * Eigen::Vector3d((x - 64.0) / 120.0, (y - 64.0) / 120.0, 1);
        value += bilinear(sharp, 64 + 120 * src.x() / src.z(), 64 + 120 * src.y() / src.z());
      }
      blurred(y, x) = value / 7.0f;
    }
  }

  const cv::Point2f reference_point(75, 70);
  ov_core::ExposurePatch::Reference reference;
  if (!ov_core::ExposurePatch::make_reference(sharp, reference_point, 0.02, reference))
    return 2;
  Eigen::Matrix3d ref_to_mid;
  if (!ov_core::ExposurePatch::rotation_between(data, 0.02, data.timestamp, ref_to_mid))
    return 3;
  const Eigen::Vector3d midpoint_ray = ref_to_mid * Eigen::Vector3d((reference_point.x - 64) / 120.0,
                                                                     (reference_point.y - 64) / 120.0, 1);
  const cv::Point2f truth(64 + 120 * midpoint_ray.x() / midpoint_ray.z(),
                          64 + 120 * midpoint_ray.y() / midpoint_ray.z());
  cv::Point2f estimate(truth.x + 0.35f, truth.y - 0.25f);
  const cv::Point2f input = estimate;
  Eigen::Matrix2d covariance;
  const bool valid = ov_core::ExposurePatch::refine(blurred, camera, data, reference, estimate, covariance);
  const double error = cv::norm(estimate - truth);
  cv::Point2f debug_estimate = input;
  Eigen::Matrix2d debug_covariance;
  ov_core::ExposurePatch::Diagnostics diagnostic;
  bool debug_valid = ov_core::ExposurePatch::refine(blurred,camera,data,reference,debug_estimate,debug_covariance,&diagnostic);
  if (valid != debug_valid || estimate != debug_estimate || covariance != debug_covariance) return 10;
  std::cout << "Diagnostic on/off results are exactly equal.\n";
  std::cout << "Input error=" << cv::norm(input-truth) << " px; raw covariance eigenvalues="
            << diagnostic.raw_covariance.selfadjointView<Eigen::Lower>().eigenvalues().transpose() << '\n';
  int checked = 0;
  for (int ix=-2;ix<=2;++ix) for(int iy=-2;iy<=2;++iy) {
    cv::Point2f a(truth.x+0.3f*ix,truth.y+0.3f*iy), b=a;
    Eigen::Matrix2d ca=4.0*Eigen::Matrix2d::Identity(), cb=ca;
    ov_core::ExposurePatch::Diagnostics d;
    bool va=ov_core::ExposurePatch::refine(blurred,camera,data,reference,a,ca);
    bool vb=ov_core::ExposurePatch::refine(blurred,camera,data,reference,b,cb,&d);
    if(va!=vb || a!=b || ca!=cb) return 11;
    ++checked;
  }
  auto stale=reference; stale.time=-1.0;
  cv::Point2f failed_point=input;
  Eigen::Matrix2d failed_cov=4.0*Eigen::Matrix2d::Identity();
  ov_core::ExposurePatch::Diagnostics failed;
  if(ov_core::ExposurePatch::refine(blurred,camera,data,stale,failed_point,failed_cov,&failed)) return 12;
  if(failed_point!=input || failed_cov!=4.0*Eigen::Matrix2d::Identity() ||
     std::string(failed.reason)!="reference_age_or_exposure") return 13;
  std::cout<<"Checked "<<checked<<" input offsets plus stale-reference fallback.\n";
  auto &writer = ov_core::ExposureDebug::instance();
  if(writer.enabled()) {
    std::set<std::string> categories;
    const double streak = ov_core::ExposurePatch::streak_pixels(data,camera,input,data.timestamp,data.exposure_seconds);
    writer.observation(data,0,42,blurred,camera,input,estimate,streak,covariance,&reference,true,valid,diagnostic,true,categories);
  }

  std::cout << "fit=" << valid << " midpoint error=" << error << " px, covariance=" << covariance << '\n';
  return valid && error < 0.45 && covariance.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > 0 ? 0 : 4;
}
