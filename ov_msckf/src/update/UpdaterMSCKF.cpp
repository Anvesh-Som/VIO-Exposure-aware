/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "UpdaterMSCKF.h"
#include <cstdio>
#include <cstdlib>

#include "UpdaterHelper.h"
#include "track/ExposureDebug.h"

#include "feat/Feature.h"
#include "feat/FeatureInitializer.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/LandmarkRepresentation.h"
#include "utils/colors.h"
#include "utils/print.h"
#include "utils/quat_ops.h"

#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/math/distributions/chi_squared.hpp>

using namespace ov_core;
using namespace ov_type;
using namespace ov_msckf;

UpdaterMSCKF::UpdaterMSCKF(UpdaterOptions &options, ov_core::FeatureInitializerOptions &feat_init_options) : _options(options) {

  // Save our raw pixel noise squared
  _options.sigma_pix_sq = std::pow(_options.sigma_pix, 2);

  // Save our feature initializer
  initializer_feat = std::shared_ptr<ov_core::FeatureInitializer>(new ov_core::FeatureInitializer(feat_init_options));

  // Initialize the chi squared test table with confidence level 0.95
  // https://github.com/KumarRobotics/msckf_vio/blob/050c50defa5a7fd9a04c1eed5687b405f02919b5/src/msckf_vio.cpp#L215-L221
  for (int i = 1; i < 500; i++) {
    boost::math::chi_squared chi_squared_dist(i);
    chi_squared_table[i] = boost::math::quantile(chi_squared_dist, 0.95);
  }
}

void UpdaterMSCKF::update(std::shared_ptr<State> state, std::vector<std::shared_ptr<Feature>> &feature_vec) {

  // Return if no features
  if (feature_vec.empty())
    return;

  // Start timing
  boost::posix_time::ptime rT0, rT1, rT2, rT3, rT4, rT5;
  rT0 = boost::posix_time::microsec_clock::local_time();

  // 0. Get all timestamps our clones are at (and thus valid measurement times)
  std::vector<double> clonetimes;
  for (const auto &clone_imu : state->_clones_IMU) {
    clonetimes.emplace_back(clone_imu.first);
  }

  // 1. Clean all feature measurements and make sure they all have valid clone times
  auto it0 = feature_vec.begin();
  while (it0 != feature_vec.end()) {

    // Clean the feature
    (*it0)->clean_old_measurements(clonetimes);

    // Count how many measurements
    int ct_meas = 0;
    for (const auto &pair : (*it0)->timestamps) {
      ct_meas += (*it0)->timestamps[pair.first].size();
    }

    // Remove if we don't have enough
    if (ct_meas < 2) {
      (*it0)->to_delete = true;
      it0 = feature_vec.erase(it0);
    } else {
      it0++;
    }
  }
  rT1 = boost::posix_time::microsec_clock::local_time();

  // 2. Create vector of cloned *CAMERA* poses at each of our clone timesteps
  std::unordered_map<size_t, std::unordered_map<double, FeatureInitializer::ClonePose>> clones_cam;
  for (const auto &clone_calib : state->_calib_IMUtoCAM) {

    // For this camera, create the vector of camera poses
    std::unordered_map<double, FeatureInitializer::ClonePose> clones_cami;
    for (const auto &clone_imu : state->_clones_IMU) {

      // Get current camera pose
      Eigen::Matrix<double, 3, 3> R_GtoCi = clone_calib.second->Rot() * clone_imu.second->Rot();
      Eigen::Matrix<double, 3, 1> p_CioinG = clone_imu.second->pos() - R_GtoCi.transpose() * clone_calib.second->pos();

      // Append to our map
      clones_cami.insert({clone_imu.first, FeatureInitializer::ClonePose(R_GtoCi, p_CioinG)});
    }

    // Append to our map
    clones_cam.insert({clone_calib.first, clones_cami});
  }

  // 3. Try to triangulate all MSCKF or new SLAM features that have measurements
  auto it1 = feature_vec.begin();
  while (it1 != feature_vec.end()) {

    // Triangulate the feature and remove if it fails
    bool success_tri = true;
    if (initializer_feat->config().triangulate_1d) {
      success_tri = initializer_feat->single_triangulation_1d(*it1, clones_cam);
    } else {
      success_tri = initializer_feat->single_triangulation(*it1, clones_cam);
    }

    // Gauss-newton refine the feature
    bool success_refine = true;
    if (initializer_feat->config().refine_features) {
      success_refine = initializer_feat->single_gaussnewton(*it1, clones_cam);
    }

    // Remove the feature if not a success
    if (!success_tri || !success_refine) {
      (*it1)->to_delete = true;
      it1 = feature_vec.erase(it1);
      continue;
    }
    it1++;
  }
  rT2 = boost::posix_time::microsec_clock::local_time();

  // Calculate the max possible measurement size
  size_t max_meas_size = 0;
  for (size_t i = 0; i < feature_vec.size(); i++) {
    for (const auto &pair : feature_vec.at(i)->timestamps) {
      max_meas_size += 2 * feature_vec.at(i)->timestamps[pair.first].size();
    }
  }

  // Calculate max possible state size (i.e. the size of our covariance)
  // NOTE: that when we have the single inverse depth representations, those are only 1dof in size
  size_t max_hx_size = state->max_covariance_size();
  for (auto &landmark : state->_features_SLAM) {
    max_hx_size -= landmark.second->size();
  }

  // Large Jacobian and residual of *all* features for this update
  Eigen::VectorXd res_big = Eigen::VectorXd::Zero(max_meas_size);
  Eigen::MatrixXd Hx_big = Eigen::MatrixXd::Zero(max_meas_size, max_hx_size);
  std::unordered_map<std::shared_ptr<Type>, size_t> Hx_mapping;
  std::vector<std::shared_ptr<Type>> Hx_order_big;
  size_t ct_jacob = 0;
  size_t ct_meas = 0;

  // OV_GATE_DUMP=<file>: everything the chi2 gate sees, as doubles (read by research/loo_gate.py). Per update: -1, time, number of clones,
  // {time, id, q_GtoI, p_IinG} per clone, N, P (N x N). Per track: -2, feature id, rows, cols, chi2, threshold, state id of each column, H, r (whitened); -3, feature id, p_FinG.
  static FILE *dump = std::getenv("OV_GATE_DUMP") ? std::fopen(std::getenv("OV_GATE_DUMP"), "wb") : nullptr;
  auto put = [&](const Eigen::MatrixXd &m) { std::fwrite(m.data(), sizeof(double), m.size(), dump); };
  auto num = [&](double v) { std::fwrite(&v, sizeof(double), 1, dump); };
  if (dump) {
    num(-1), num(state->_timestamp), num(state->_clones_IMU.size());
    for (const auto &c : state->_clones_IMU)
      num(c.first), num(c.second->id()), put(c.second->value());
    const Eigen::MatrixXd P = StateHelper::get_full_covariance(state);
    num(P.rows()), put(P);
  }

  // OV_BLAME="nu,evidence,q": no chi2 gate. Student-t noise (nu) per track. evidence = 1: pose prior scale found by evidence maximisation (unstable).
  // evidence = 2: the IMU white noise scale follows the innovations, starting at q and never below it; evidence = 0: it is q (default 1).
  static const Eigen::Vector3d blame = [] {
    Eigen::Vector3d v(0, 0, 1);
    if (const char *text = std::getenv("OV_BLAME"))
      std::sscanf(text, "%lf,%lf,%lf", &v(0), &v(1), &v(2));
    return v;
  }();
  std::vector<std::pair<int, int>> track_rows; // first row, rows

  // 4. Compute linear system for each feature, nullspace project, and reject
  auto it2 = feature_vec.begin();
  while (it2 != feature_vec.end()) {

    // Convert our feature into our current format
    UpdaterHelper::UpdaterHelperFeature feat;
    feat.featid = (*it2)->featid;
    feat.uvs = (*it2)->uvs;
    feat.uvs_norm = (*it2)->uvs_norm;
    feat.timestamps = (*it2)->timestamps;

    // If we are using single inverse depth, then it is equivalent to using the msckf inverse depth
    feat.feat_representation = state->_options.feat_rep_msckf;
    if (state->_options.feat_rep_msckf == LandmarkRepresentation::Representation::ANCHORED_INVERSE_DEPTH_SINGLE) {
      feat.feat_representation = LandmarkRepresentation::Representation::ANCHORED_MSCKF_INVERSE_DEPTH;
    }

    // Save the position and its fej value
    if (LandmarkRepresentation::is_relative_representation(feat.feat_representation)) {
      feat.anchor_cam_id = (*it2)->anchor_cam_id;
      feat.anchor_clone_timestamp = (*it2)->anchor_clone_timestamp;
      feat.p_FinA = (*it2)->p_FinA;
      feat.p_FinA_fej = (*it2)->p_FinA;
    } else {
      feat.p_FinG = (*it2)->p_FinG;
      feat.p_FinG_fej = (*it2)->p_FinG;
    }

    // Our return values (feature jacobian, state jacobian, residual, and order of state jacobian)
    Eigen::MatrixXd H_f;
    Eigen::MatrixXd H_x;
    Eigen::VectorXd res;
    std::vector<std::shared_ptr<Type>> Hx_order;

    // Get the Jacobian for this feature
    UpdaterHelper::get_feature_jacobian_full(state, feat, H_f, H_x, res, Hx_order);

    // OV_EXPOSURE_SPLIT=gate: per-observation R only in the chi2 gate, configured R in the update. weight: the other way round.
    static const std::string split = std::getenv("OV_EXPOSURE_SPLIT") ? std::getenv("OV_EXPOSURE_SPLIT") : "";
    if (!split.empty() && split != "gate" && split != "weight")
      throw std::invalid_argument("OV_EXPOSURE_SPLIT must be gate or weight");
    Eigen::MatrixXd H_f0 = H_f / _options.sigma_pix, H_x0 = H_x / _options.sigma_pix;
    Eigen::VectorXd res0 = res / _options.sigma_pix;

    // Each pair of rows describes one raw pixel observation. Whiten BEFORE
    // eliminating the landmark: the existing nullspace/compression routines
    // assume isotropic noise and do not carry a general covariance matrix.
    auto &debug_writer = ExposureDebug::instance();
    std::vector<ExposureDebug::UpdateObservation> debug_observations;
    int row = 0;
    for (const auto &pair : feat.timestamps) {
      const auto cov_it = (*it2)->uv_covariances.find(pair.first);
      for (size_t k = 0; k < pair.second.size(); ++k, row += 2) {
        Eigen::Matrix2d cov = _options.sigma_pix_sq * Eigen::Matrix2d::Identity();
        if (cov_it != (*it2)->uv_covariances.end() && k < cov_it->second.size() &&
            cov_it->second[k].allFinite() && cov_it->second[k].diagonal().minCoeff() > 0.0) {
          cov = cov_it->second[k];
        }
        const Eigen::LLT<Eigen::Matrix2d> llt(cov);
        if (llt.info() != Eigen::Success) {
          cov = _options.sigma_pix_sq * Eigen::Matrix2d::Identity();
        }
        const Eigen::Matrix2d L = cov.llt().matrixL();
        const Eigen::Matrix2d W = L.triangularView<Eigen::Lower>().solve(Eigen::Matrix2d::Identity());
        if (debug_writer.enabled()) {
          ExposureDebug::UpdateObservation d;
          d.time = pair.second[k]; d.camera = pair.first;
          d.covariance = cov; d.raw_residual = res.segment<2>(row);
          d.white_residual = W * d.raw_residual;
          debug_observations.push_back(d);
        }
        res.segment<2>(row) = (W * res.segment<2>(row)).eval();
        H_f.middleRows(row, 2) = (W * H_f.middleRows(row, 2)).eval();
        H_x.middleRows(row, 2) = (W * H_x.middleRows(row, 2)).eval();
      }
    }
    assert(row == res.rows());

    // Nullspace project
    UpdaterHelper::nullspace_project_inplace(H_f, H_x, res);
    if (!split.empty())
      UpdaterHelper::nullspace_project_inplace(H_f0, H_x0, res0);
    if (split == "weight") { // gate on the configured R; swapped back below
      H_x.swap(H_x0);
      res.swap(res0);
    }

    /// Chi2 distance check
    Eigen::MatrixXd P_marg = StateHelper::get_marginal_covariance(state, Hx_order);
    Eigen::MatrixXd S = H_x * P_marg * H_x.transpose();
    S.diagonal().array() += 1.0;
    double chi2 = res.dot(S.llt().solve(res));

    // Get our threshold (we precompute up to 500 but handle the case that it is more)
    double chi2_check;
    if (res.rows() < 500) {
      chi2_check = chi_squared_table[res.rows()];
    } else {
      boost::math::chi_squared chi_squared_dist(res.rows());
      chi2_check = boost::math::quantile(chi_squared_dist, 0.95);
      PRINT_WARNING(YELLOW "chi2_check over the residual limit - %d\n" RESET, (int)res.rows());
    }

    if (debug_writer.enabled())
      debug_writer.update(feat.featid, debug_observations, _options.sigma_pix_sq,
                          chi2, _options.chi2_multipler * chi2_check);

    if (dump) {
      num(-2), num(feat.featid), num(H_x.rows()), num(H_x.cols()), num(chi2), num(_options.chi2_multipler * chi2_check);
      for (const auto &var : Hx_order)
        for (int i = 0; i < var->size(); ++i)
          num(var->id() + i);
      put(H_x), put(res);
      num(-3), num(feat.featid), put(feat.p_FinG);
    }

    // Check if we should delete or not
    if (blame(0) == 0 && chi2 > _options.chi2_multipler * chi2_check) {
      (*it2)->to_delete = true;
      it2 = feature_vec.erase(it2);
      // PRINT_DEBUG("featid = %d\n", feat.featid);
      // PRINT_DEBUG("chi2 = %f > %f\n", chi2, _options.chi2_multipler*chi2_check);
      // std::stringstream ss;
      // ss << "res = " << std::endl << res.transpose() << std::endl;
      // PRINT_DEBUG(ss.str().c_str());
      continue;
    }

    if (!split.empty()) {
      H_x.swap(H_x0);
      res.swap(res0);
    }

    // We are good!!! Append to our large H vector
    size_t ct_hx = 0;
    for (const auto &var : Hx_order) {

      // Ensure that this variable is in our Jacobian
      if (Hx_mapping.find(var) == Hx_mapping.end()) {
        Hx_mapping.insert({var, ct_jacob});
        Hx_order_big.push_back(var);
        ct_jacob += var->size();
      }

      // Append to our large Jacobian
      Hx_big.block(ct_meas, Hx_mapping[var], H_x.rows(), var->size()) = H_x.block(0, ct_hx, H_x.rows(), var->size());
      ct_hx += var->size();
    }

    // Append our residual and move forward
    res_big.block(ct_meas, 0, res.rows(), 1) = res;
    track_rows.push_back({ct_meas, (int)res.rows()});
    ct_meas += res.rows();
    it2++;
  }
  rT3 = boost::posix_time::microsec_clock::local_time();

  // We have appended all features to our Hx_big, res_big
  // Delete it so we do not reuse information
  for (size_t f = 0; f < feature_vec.size(); f++) {
    feature_vec[f]->to_delete = true;
  }

  // Return if we don't have anything and resize our matrices
  if (ct_meas < 1) {
    return;
  }
  assert(ct_meas <= max_meas_size);
  assert(ct_jacob <= max_hx_size);
  res_big.conservativeResize(ct_meas, 1);
  Hx_big.conservativeResize(ct_meas, ct_jacob);

  // Attribute the innovation: EM over the track weights w (measurement side) and the prior scale lambda (pose side).
  // y = prior-whitened correction, x = L y with L L^T = P, y ~ N(0, lambda I). R already carries the exposure-dependent noise.
  if (blame(0) > 0) {
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(StateHelper::get_marginal_covariance(state, Hx_order_big));
    const Eigen::MatrixXd G = Hx_big * eig.eigenvectors() * eig.eigenvalues().cwiseMax(0).cwiseSqrt().asDiagonal();
    const int n = G.cols();
    Eigen::VectorXd w = Eigen::VectorXd::Ones(ct_meas);
    double lambda = 1, y2 = 0, dof = 0;
    for (int it = 0; it < 10; ++it) {
      const Eigen::MatrixXd A = G.transpose() * w.asDiagonal() * G + Eigen::MatrixXd::Identity(n, n) / lambda;
      const Eigen::MatrixXd C = A.llt().solve(Eigen::MatrixXd::Identity(n, n));
      const Eigen::VectorXd y = C * (G.transpose() * w.cwiseProduct(res_big));
      const Eigen::VectorXd e = res_big - G * y;
      for (const auto &t : track_rows) {
        const auto Gj = G.middleRows(t.first, t.second);
        const double expected = e.segment(t.first, t.second).squaredNorm() + (Gj * C).cwiseProduct(Gj).sum();
        w.segment(t.first, t.second).setConstant((blame(0) + t.second) / (blame(0) + expected));
      }
      y2 = y.squaredNorm(), dof = n - C.trace();
      if (blame(1) == 1)
        lambda = std::max(1.0, y.squaredNorm() / (n - C.trace() / lambda));
    }
    Hx_big = w.cwiseSqrt().asDiagonal() * Hx_big;
    res_big = w.cwiseSqrt().asDiagonal() * res_big;
    StateHelper::scale_covariance(state, lambda);
    state->_imu_noise_scale = blame(1) == 2 ? std::max(blame(2), std::max(blame(2), state->_imu_noise_scale) * (blame(0) + y2) / (blame(0) + dof)) : blame(2);
    PRINT_INFO("[BLAME]: %.6f tracks %zu lambda %.2f mean weight %.2f q %.2f y2 %.2f dof %.2f\n", state->_timestamp, track_rows.size(), lambda, w.mean(),
               state->_imu_noise_scale, y2, dof);
  }

  // 5. Perform measurement compression
  UpdaterHelper::measurement_compress_inplace(Hx_big, res_big);
  if (Hx_big.rows() < 1) {
    return;
  }
  rT4 = boost::posix_time::microsec_clock::local_time();

  // Whitening makes the noise identity even after orthogonal compression.
  Eigen::MatrixXd R_big = Eigen::MatrixXd::Identity(res_big.rows(), res_big.rows());

  // 6. With all good features update the state
  StateHelper::EKFUpdate(state, Hx_order_big, Hx_big, res_big, R_big);
  rT5 = boost::posix_time::microsec_clock::local_time();

  // Debug print timing information
  PRINT_ALL("[MSCKF-UP]: %.4f seconds to clean\n", (rT1 - rT0).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds to triangulate\n", (rT2 - rT1).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds create system (%d features)\n", (rT3 - rT2).total_microseconds() * 1e-6, (int)feature_vec.size());
  PRINT_ALL("[MSCKF-UP]: %.4f seconds compress system\n", (rT4 - rT3).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds update state (%d size)\n", (rT5 - rT4).total_microseconds() * 1e-6, (int)res_big.rows());
  PRINT_ALL("[MSCKF-UP]: %.4f seconds total\n", (rT5 - rT1).total_microseconds() * 1e-6);
}
