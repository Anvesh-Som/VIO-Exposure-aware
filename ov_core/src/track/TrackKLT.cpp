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

#include "TrackKLT.h"
#include "ExposurePatch.h"
#include "ExposureControl.h"
#include "ExposureDebug.h"

#include "Grider_FAST.h"
#include "Grider_GRID.h"
#include "cam/CamBase.h"
#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "utils/opencv_lambda_body.h"
#include "utils/print.h"

using namespace ov_core;

void TrackKLT::feed_new_camera(const CameraData &message) {

  // Error check that we have all the data
  if (message.sensor_ids.empty() || message.sensor_ids.size() != message.images.size() || message.images.size() != message.masks.size()) {
    PRINT_ERROR(RED "[ERROR]: MESSAGE DATA SIZES DO NOT MATCH OR EMPTY!!!\n" RESET);
    PRINT_ERROR(RED "[ERROR]:   - message.sensor_ids.size() = %zu\n" RESET, message.sensor_ids.size());
    PRINT_ERROR(RED "[ERROR]:   - message.images.size() = %zu\n" RESET, message.images.size());
    PRINT_ERROR(RED "[ERROR]:   - message.masks.size() = %zu\n" RESET, message.masks.size());
    std::exit(EXIT_FAILURE);
  }

  // Preprocessing steps that we do not parallelize
  // NOTE: DO NOT PARALLELIZE THESE!
  // NOTE: These seem to be much slower if you parallelize them...
  rT1 = boost::posix_time::microsec_clock::local_time();
  size_t num_images = message.images.size();
  for (size_t msg_id = 0; msg_id < num_images; msg_id++) {

    // Lock this data feed for this camera
    size_t cam_id = message.sensor_ids.at(msg_id);
    std::lock_guard<std::mutex> lck(mtx_feeds.at(cam_id));

    // Histogram equalize
    cv::Mat img;
    if (histogram_method == HistogramMethod::HISTOGRAM) {
      cv::equalizeHist(message.images.at(msg_id), img);
    } else if (histogram_method == HistogramMethod::CLAHE) {
      double eq_clip_limit = 10.0;
      cv::Size eq_win_size = cv::Size(8, 8);
      cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(eq_clip_limit, eq_win_size);
      clahe->apply(message.images.at(msg_id), img);
    } else {
      img = message.images.at(msg_id);
    }

    // Extract image pyramid
    std::vector<cv::Mat> imgpyr;
    cv::buildOpticalFlowPyramid(img, imgpyr, win_size, pyr_levels);

    // Save!
    img_curr[cam_id] = img;
    img_pyramid_curr[cam_id] = imgpyr;
  }

  // Either call our stereo or monocular version
  // If we are doing binocular tracking, then we should parallize our tracking
  if (num_images == 1) {
    feed_monocular(message, 0);
  } else if (num_images == 2 && use_stereo) {
    feed_stereo(message, 0, 1);
  } else if (!use_stereo) {
    parallel_for_(cv::Range(0, (int)num_images), LambdaBody([&](const cv::Range &range) {
                    for (int i = range.start; i < range.end; i++) {
                      feed_monocular(message, i);
                    }
                  }));
  } else {
    PRINT_ERROR(RED "[ERROR]: invalid number of images passed %zu, we only support mono or stereo tracking", num_images);
    std::exit(EXIT_FAILURE);
  }
}

void TrackKLT::feed_monocular(const CameraData &message, size_t msg_id) {
  const auto control_mode = ExposureControl::mode();
  const bool patch_processing = control_mode == ExposureControl::Mode::Full || control_mode == ExposureControl::Mode::Coord;

  // Lock this data feed for this camera
  size_t cam_id = message.sensor_ids.at(msg_id);
  std::lock_guard<std::mutex> lck(mtx_feeds.at(cam_id));

  // Get our image objects for this image
  cv::Mat img = img_curr.at(cam_id);
  std::vector<cv::Mat> imgpyr = img_pyramid_curr.at(cam_id);
  cv::Mat mask = message.masks.at(msg_id);
  cv::Mat1f raw_image;
  if (message.exposure_seconds > 0.0)
    message.images.at(msg_id).convertTo(raw_image, CV_32F);
  // OV_FAST_ACTIVE: FAST threshold once exposure processing is active, i.e. after initialization in the offline runner
  static const char *fast_active = std::getenv("OV_FAST_ACTIVE");
  if (fast_active && !raw_image.empty())
    threshold = std::atoi(fast_active);
  auto &references = sharp_references[cam_id];
  rT2 = boost::posix_time::microsec_clock::local_time();

  // If we didn't have any successful tracks last time, just extract this time
  // This also handles, the tracking initalization on the first call to this extractor
  if (pts_last[cam_id].empty()) {
    // Detect new features
    std::vector<cv::KeyPoint> good_left;
    std::vector<size_t> good_ids_left;
    perform_detection_monocular(imgpyr, mask, good_left, good_ids_left);
    // Save the current image and pyramid
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id] = img;
    img_pyramid_last[cam_id] = imgpyr;
    img_mask_last[cam_id] = mask;
    pts_last[cam_id] = good_left;
    ids_last[cam_id] = good_ids_left;
    if (!raw_image.empty()) {
      for (size_t i = 0; patch_processing && i < good_left.size(); ++i) {
        const double blur = ExposurePatch::streak_pixels(message, *camera_calib.at(cam_id), good_left[i].pt,
                                                          message.timestamp, message.exposure_seconds);
        if (blur >= 0.0 && blur < 0.75) {
          ExposurePatch::Reference candidate;
          if (ExposurePatch::make_reference(raw_image, good_left[i].pt, message.timestamp, candidate))
            references[good_ids_left[i]] = std::move(candidate);
        }
      }
      raw_last[cam_id] = raw_image;
      last_timestamp[cam_id] = message.timestamp;
      last_exposure_seconds[cam_id] = message.exposure_seconds;
    } else {
      raw_last.erase(cam_id);
      last_timestamp.erase(cam_id);
    }
    return;
  }

  // First we should make that the last images have enough features so we can do KLT
  // This will "top-off" our number of tracks so always have a constant number
  int pts_before_detect = (int)pts_last[cam_id].size();
  auto pts_left_old = pts_last[cam_id];
  auto ids_left_old = ids_last[cam_id];
  perform_detection_monocular(img_pyramid_last[cam_id], img_mask_last[cam_id], pts_left_old, ids_left_old);
  // Detection may have added points in the previous image. Give them a sharp
  // template before tracking them into this frame.
  if (patch_processing && !raw_image.empty() && !raw_last[cam_id].empty() && last_timestamp.count(cam_id)) {
    for (size_t i = 0; i < pts_left_old.size(); ++i) {
      if (references.count(ids_left_old[i]))
        continue;
      const double blur = ExposurePatch::streak_pixels(message, *camera_calib.at(cam_id), pts_left_old[i].pt,
                                                        last_timestamp[cam_id], last_exposure_seconds[cam_id]);
      if (blur >= 0.0 && blur < 0.75) {
        ExposurePatch::Reference candidate;
        if (ExposurePatch::make_reference(raw_last[cam_id], pts_left_old[i].pt, last_timestamp[cam_id], candidate))
          references[ids_left_old[i]] = std::move(candidate);
      }
    }
  }
  rT3 = boost::posix_time::microsec_clock::local_time();

  // Our return success masks, and predicted new features
  std::vector<uchar> mask_ll;
  std::vector<cv::KeyPoint> pts_left_new = pts_left_old;

  // Gyro-predicted start points, and blur kernels for points with at least 3 px of streak in either image
  std::map<size_t, std::pair<cv::Mat1f, cv::Mat1f>> kernels;
  if ((control_mode == ExposureControl::Mode::Gyro || control_mode == ExposureControl::Mode::Cross ||
       control_mode == ExposureControl::Mode::GyroIso) && !raw_image.empty() &&
      last_timestamp.count(cam_id)) {
    CamBase &camera = *camera_calib.at(cam_id);
    const double t0 = last_timestamp[cam_id], e0 = last_exposure_seconds[cam_id], t1 = message.timestamp, e1 = message.exposure_seconds;
    for (size_t i = 0; i < pts_left_old.size(); ++i) {
      pts_left_new[i].pt = ExposurePatch::rotate_pixel(message, camera, pts_left_old[i].pt, t0, t1);
      if (control_mode != ExposureControl::Mode::Cross)
        continue;
      const auto path0 = ExposurePatch::blur_path(message, camera, pts_left_old[i].pt, t0, e0);
      const auto path1 = ExposurePatch::blur_path(message, camera, pts_left_new[i].pt, t1, e1);
      if (std::max(cv::norm(path0.back() - path0.front()), cv::norm(path1.back() - path1.front())) >= 3.0)
        kernels[i] = {ExposurePatch::blur_kernel(path0), ExposurePatch::blur_kernel(path1)};
    }
  }

  // Lets track temporally
  const bool hses = control_mode == ExposureControl::Mode::Hses || control_mode == ExposureControl::Mode::HsesIso;
  if (hses && !raw_image.empty() && last_timestamp.count(cam_id))
    match_hses(message, cam_id, img_last[cam_id], img, pts_left_old, pts_left_new, mask_ll);
  else
    perform_matching(img_pyramid_last[cam_id], imgpyr, pts_left_old, pts_left_new, cam_id, cam_id, mask_ll, kernels);
  if (control_mode == ExposureControl::Mode::Relink && !raw_image.empty() && last_timestamp.count(cam_id))
    relink(message, cam_id, img_last[cam_id], img, pts_left_old, pts_left_new, mask_ll);
  assert(pts_left_new.size() == ids_left_old.size());
  rT4 = boost::posix_time::microsec_clock::local_time();

  // If any of our mask is empty, that means we didn't have enough to do ransac, so just return
  if (mask_ll.empty()) {
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id] = img;
    img_pyramid_last[cam_id] = imgpyr;
    img_mask_last[cam_id] = mask;
    pts_last[cam_id].clear();
    ids_last[cam_id].clear();
    references.clear();
    PRINT_ERROR(RED "[KLT-EXTRACTOR]: Failed to get enough points to do RANSAC, resetting.....\n" RESET);
    return;
  }

  // Get our "good tracks"
  std::vector<cv::KeyPoint> good_left;
  std::vector<size_t> good_ids_left;

  // Loop through all left points
  for (size_t i = 0; i < pts_left_new.size(); i++) {
    // Ensure we do not have any bad KLT tracks (i.e., points are negative)
    if (pts_left_new.at(i).pt.x < 0 || pts_left_new.at(i).pt.y < 0 || (int)pts_left_new.at(i).pt.x >= img.cols ||
        (int)pts_left_new.at(i).pt.y >= img.rows)
      continue;
    // Check if it is in the mask
    // NOTE: mask has max value of 255 (white) if it should be
    if ((int)message.masks.at(msg_id).at<uint8_t>((int)pts_left_new.at(i).pt.y, (int)pts_left_new.at(i).pt.x) > 127)
      continue;
    // If it is a good track, and also tracked from left to right
    if (mask_ll[i]) {
      good_left.push_back(pts_left_new[i]);
      good_ids_left.push_back(ids_left_old[i]);
    }
  }

  // Update our feature database, with theses new observations
  auto &debug_writer = ExposureDebug::instance();
  const bool debug_enabled = debug_writer.enabled() && !raw_image.empty();
  const bool debug_frame = debug_enabled && debug_writer.frame(cam_id, message.timestamp);
  std::set<std::string> debug_categories;
  ExposurePatch::Diagnostics debug;
  size_t exposure_candidates = 0, exposure_refined = 0, control_weighted = 0;
  for (size_t i = 0; i < good_left.size(); i++) {
    const cv::Point2f debug_before = good_left[i].pt;
    if (debug_enabled) debug = ExposurePatch::Diagnostics();
    double debug_blur = -1.0;
    bool debug_attempted = false, debug_success = false;
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero(); // default OpenVINS noise
    if (!raw_image.empty()) {
      const double blur = ExposurePatch::streak_pixels(message, *camera_calib.at(cam_id), good_left[i].pt,
                                                        message.timestamp, message.exposure_seconds);
      debug_blur = blur;
      covariance = ExposureControl::fallback_covariance(control_mode, blur);
      if (covariance(0, 0) > 0.0) ++control_weighted;
      if (patch_processing && blur >= 0.75 && references.count(good_ids_left[i]) && !references.at(good_ids_left[i]).pixels.empty()) {
        ++exposure_candidates;
        // On fit failure, retain KLT's location with conservatively inflated
        // noise. A poor patch match must never become a confident observation.
        debug_attempted = true;
        debug_success = ExposurePatch::refine(raw_image, *camera_calib.at(cam_id), message, references.at(good_ids_left[i]),
                                  good_left[i].pt, covariance, debug_enabled ? &debug : nullptr);
        if (debug_success) ++exposure_refined;
        if (control_mode == ExposureControl::Mode::Coord) covariance = ExposureControl::fallback_covariance(control_mode, blur);
      }
      if (patch_processing && blur >= 0.0 && blur < 0.75) {
        ExposurePatch::Reference candidate;
        if (ExposurePatch::make_reference(raw_image, good_left[i].pt, message.timestamp, candidate))
          references[good_ids_left[i]] = std::move(candidate);
      }
    }
    if (debug_enabled) {
      const auto ref_it = references.find(good_ids_left[i]);
      const ExposurePatch::Reference *ref = ref_it == references.end() ? nullptr : &ref_it->second;
      debug_writer.observation(message, cam_id, good_ids_left[i], raw_image, *camera_calib.at(cam_id),
                               debug_before, good_left[i].pt, debug_blur, covariance, ref,
                               debug_attempted, debug_success, debug, debug_frame, debug_categories,
                               patch_processing ? nullptr : ExposureControl::name(control_mode));
    }
    cv::Point2f npt_l = camera_calib.at(cam_id)->undistort_cv(good_left.at(i).pt);
    database->update_feature(good_ids_left.at(i), message.timestamp, cam_id, good_left.at(i).pt.x, good_left.at(i).pt.y, npt_l.x,
                             npt_l.y, covariance);
  }
  if (message.exposure_seconds > 0.0)
    PRINT_DEBUG("[EXPOSURE]: cam%zu at %.6f: %zu candidates, %zu refined, %zu KLT observations\n", cam_id,
                message.timestamp, exposure_candidates, exposure_refined, good_left.size());

  if (!patch_processing && message.exposure_seconds > 0.0)
    PRINT_DEBUG("[CONTROL FRAME]: mode=%s t=%.9f observations=%zu weighted=%zu refined=0\n",
                ExposureControl::name(control_mode), message.timestamp, good_left.size(), control_weighted);

  // Ref/ID lifetime must follow the track lifetime, including failed RANSAC.
  std::unordered_map<size_t, ExposurePatch::Reference> surviving;
  for (const size_t id : good_ids_left) {
    auto it = references.find(id);
    if (it != references.end() && !it->second.pixels.empty())
      surviving.emplace(id, std::move(it->second));
  }
  references = std::move(surviving);
  if (!raw_image.empty()) {
    raw_last[cam_id] = raw_image;
    last_timestamp[cam_id] = message.timestamp;
    last_exposure_seconds[cam_id] = message.exposure_seconds;
  } else {
    raw_last.erase(cam_id);
    last_timestamp.erase(cam_id);
  }

  // Move forward in time
  {
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id] = img;
    img_pyramid_last[cam_id] = imgpyr;
    img_mask_last[cam_id] = mask;
    pts_last[cam_id] = good_left;
    ids_last[cam_id] = good_ids_left;
  }
  rT5 = boost::posix_time::microsec_clock::local_time();

  // Timing information
  PRINT_ALL("[TIME-KLT]: %.4f seconds for pyramid\n", (rT2 - rT1).total_microseconds() * 1e-6);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for detection (%zu detected)\n", (rT3 - rT2).total_microseconds() * 1e-6,
            (int)pts_last[cam_id].size() - pts_before_detect);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for temporal klt\n", (rT4 - rT3).total_microseconds() * 1e-6);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for feature DB update (%d features)\n", (rT5 - rT4).total_microseconds() * 1e-6,
            (int)good_left.size());
  PRINT_ALL("[TIME-KLT]: %.4f seconds for total\n", (rT5 - rT1).total_microseconds() * 1e-6);
}

void TrackKLT::feed_stereo(const CameraData &message, size_t msg_id_left, size_t msg_id_right) {

  const auto control_mode = ExposureControl::mode();
  if ((control_mode != ExposureControl::Mode::Baseline && control_mode != ExposureControl::Mode::Isotropic) || std::getenv("OV_FAST_ACTIVE"))
    if (message.exposure_seconds > 0.0)
      throw std::invalid_argument("stereo supports only OV_EXPOSURE_CONTROL=baseline or isotropic, without OV_FAST_ACTIVE");
  stereo_essential = message.E_LtoR;

  // Lock this data feed for this camera
  size_t cam_id_left = message.sensor_ids.at(msg_id_left);
  size_t cam_id_right = message.sensor_ids.at(msg_id_right);
  std::lock_guard<std::mutex> lck1(mtx_feeds.at(cam_id_left));
  std::lock_guard<std::mutex> lck2(mtx_feeds.at(cam_id_right));

  // Get our image objects for this image
  cv::Mat img_left = img_curr.at(cam_id_left);
  cv::Mat img_right = img_curr.at(cam_id_right);
  std::vector<cv::Mat> imgpyr_left = img_pyramid_curr.at(cam_id_left);
  std::vector<cv::Mat> imgpyr_right = img_pyramid_curr.at(cam_id_right);
  cv::Mat mask_left = message.masks.at(msg_id_left);
  cv::Mat mask_right = message.masks.at(msg_id_right);
  rT2 = boost::posix_time::microsec_clock::local_time();

  // If we didn't have any successful tracks last time, just extract this time
  // This also handles, the tracking initalization on the first call to this extractor
  if (pts_last[cam_id_left].empty() && pts_last[cam_id_right].empty()) {
    // Track into the new image
    std::vector<cv::KeyPoint> good_left, good_right;
    std::vector<size_t> good_ids_left, good_ids_right;
    perform_detection_stereo(imgpyr_left, imgpyr_right, mask_left, mask_right, cam_id_left, cam_id_right, good_left, good_right,
                             good_ids_left, good_ids_right);
    // Save the current image and pyramid
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id_left] = img_left;
    img_last[cam_id_right] = img_right;
    img_pyramid_last[cam_id_left] = imgpyr_left;
    img_pyramid_last[cam_id_right] = imgpyr_right;
    img_mask_last[cam_id_left] = mask_left;
    img_mask_last[cam_id_right] = mask_right;
    pts_last[cam_id_left] = good_left;
    pts_last[cam_id_right] = good_right;
    ids_last[cam_id_left] = good_ids_left;
    ids_last[cam_id_right] = good_ids_right;
    return;
  }

  // First we should make that the last images have enough features so we can do KLT
  // This will "top-off" our number of tracks so always have a constant number
  int pts_before_detect = (int)pts_last[cam_id_left].size();
  auto pts_left_old = pts_last[cam_id_left];
  auto pts_right_old = pts_last[cam_id_right];
  auto ids_left_old = ids_last[cam_id_left];
  auto ids_right_old = ids_last[cam_id_right];
  perform_detection_stereo(img_pyramid_last[cam_id_left], img_pyramid_last[cam_id_right], img_mask_last[cam_id_left],
                           img_mask_last[cam_id_right], cam_id_left, cam_id_right, pts_left_old, pts_right_old, ids_left_old,
                           ids_right_old);
  rT3 = boost::posix_time::microsec_clock::local_time();

  // Our return success masks, and predicted new features
  std::vector<uchar> mask_ll, mask_rr;
  std::vector<cv::KeyPoint> pts_left_new = pts_left_old;
  std::vector<cv::KeyPoint> pts_right_new = pts_right_old;

  // Lets track temporally
  parallel_for_(cv::Range(0, 2), LambdaBody([&](const cv::Range &range) {
                  for (int i = range.start; i < range.end; i++) {
                    bool is_left = (i == 0);
                    perform_matching(img_pyramid_last[is_left ? cam_id_left : cam_id_right], is_left ? imgpyr_left : imgpyr_right,
                                     is_left ? pts_left_old : pts_right_old, is_left ? pts_left_new : pts_right_new,
                                     is_left ? cam_id_left : cam_id_right, is_left ? cam_id_left : cam_id_right,
                                     is_left ? mask_ll : mask_rr);
                  }
                }));
  rT4 = boost::posix_time::microsec_clock::local_time();

  //===================================================================================
  //===================================================================================

  // left to right matching
  // TODO: we should probably still do this to reject outliers
  // TODO: maybe we should collect all tracks that are in both frames and make they pass this?
  // std::vector<uchar> mask_lr;
  // perform_matching(imgpyr_left, imgpyr_right, pts_left_new, pts_right_new, cam_id_left, cam_id_right, mask_lr);
  rT5 = boost::posix_time::microsec_clock::local_time();

  //===================================================================================
  //===================================================================================

  // If any of our masks are empty, that means we didn't have enough to do ransac, so just return
  if (mask_ll.empty() && mask_rr.empty()) {
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id_left] = img_left;
    img_last[cam_id_right] = img_right;
    img_pyramid_last[cam_id_left] = imgpyr_left;
    img_pyramid_last[cam_id_right] = imgpyr_right;
    img_mask_last[cam_id_left] = mask_left;
    img_mask_last[cam_id_right] = mask_right;
    pts_last[cam_id_left].clear();
    pts_last[cam_id_right].clear();
    ids_last[cam_id_left].clear();
    ids_last[cam_id_right].clear();
    PRINT_ERROR(RED "[KLT-EXTRACTOR]: Failed to get enough points to do RANSAC, resetting.....\n" RESET);
    return;
  }

  // Get our "good tracks"
  std::vector<cv::KeyPoint> good_left, good_right;
  std::vector<size_t> good_ids_left, good_ids_right;

  // Loop through all left points
  for (size_t i = 0; i < pts_left_new.size(); i++) {
    // Ensure we do not have any bad KLT tracks (i.e., points are negative)
    if (pts_left_new.at(i).pt.x < 0 || pts_left_new.at(i).pt.y < 0 || (int)pts_left_new.at(i).pt.x > img_left.cols ||
        (int)pts_left_new.at(i).pt.y > img_left.rows)
      continue;
    // See if we have the same feature in the right
    bool found_right = false;
    size_t index_right = 0;
    for (size_t n = 0; n < ids_right_old.size(); n++) {
      if (ids_left_old.at(i) == ids_right_old.at(n)) {
        found_right = true;
        index_right = n;
        break;
      }
    }
    // If it is a good track, and also tracked from left to right
    // Else track it as a mono feature in just the left image
    if (mask_ll[i] && found_right && mask_rr[index_right]) {
      // Ensure we do not have any bad KLT tracks (i.e., points are negative)
      if (pts_right_new.at(index_right).pt.x < 0 || pts_right_new.at(index_right).pt.y < 0 ||
          (int)pts_right_new.at(index_right).pt.x >= img_right.cols || (int)pts_right_new.at(index_right).pt.y >= img_right.rows)
        continue;
      good_left.push_back(pts_left_new.at(i));
      good_right.push_back(pts_right_new.at(index_right));
      good_ids_left.push_back(ids_left_old.at(i));
      good_ids_right.push_back(ids_right_old.at(index_right));
      // PRINT_DEBUG("adding to stereo - %u , %u\n", ids_left_old.at(i), ids_right_old.at(index_right));
    } else if (mask_ll[i]) {
      good_left.push_back(pts_left_new.at(i));
      good_ids_left.push_back(ids_left_old.at(i));
      // PRINT_DEBUG("adding to left - %u \n",ids_left_old.at(i));
    }
  }

  // Loop through all right points
  for (size_t i = 0; i < pts_right_new.size(); i++) {
    // Ensure we do not have any bad KLT tracks (i.e., points are negative)
    if (pts_right_new.at(i).pt.x < 0 || pts_right_new.at(i).pt.y < 0 || (int)pts_right_new.at(i).pt.x >= img_right.cols ||
        (int)pts_right_new.at(i).pt.y >= img_right.rows)
      continue;
    // See if we have the same feature in the right
    bool added_already = (std::find(good_ids_right.begin(), good_ids_right.end(), ids_right_old.at(i)) != good_ids_right.end());
    // If it has not already been added as a good feature, add it as a mono track
    if (mask_rr[i] && !added_already) {
      good_right.push_back(pts_right_new.at(i));
      good_ids_right.push_back(ids_right_old.at(i));
      // PRINT_DEBUG("adding to right - %u \n", ids_right_old.at(i));
    }
  }

  // Update our feature database, with theses new observations. Both cameras share the exposure time (checked on TUM-VIE).
  auto &debug_writer = ExposureDebug::instance();
  std::set<std::string> debug_categories;
  for (int side = 0; side < 2; side++) {
    const size_t cam_id = side == 0 ? cam_id_left : cam_id_right;
    const auto &good = side == 0 ? good_left : good_right;
    const auto &good_ids = side == 0 ? good_ids_left : good_ids_right;
    CameraData data = message;
    if (side == 1)
      data.R_ItoC = message.R_ItoC_right;
    for (size_t i = 0; i < good.size(); i++) {
      Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero(); // default OpenVINS noise
      if (message.exposure_seconds > 0.0) {
        const double blur =
            ExposurePatch::streak_pixels(data, *camera_calib.at(cam_id), good[i].pt, message.timestamp, message.exposure_seconds);
        covariance = ExposureControl::fallback_covariance(control_mode, blur);
        if (debug_writer.enabled())
          debug_writer.observation(data, cam_id, good_ids[i], cv::Mat1f(), *camera_calib.at(cam_id), good[i].pt, good[i].pt, blur, covariance,
                                   nullptr, false, false, ExposurePatch::Diagnostics(), false, debug_categories,
                                   ExposureControl::name(control_mode));
      }
      cv::Point2f npt = camera_calib.at(cam_id)->undistort_cv(good[i].pt);
      database->update_feature(good_ids[i], message.timestamp, cam_id, good[i].pt.x, good[i].pt.y, npt.x, npt.y, covariance);
    }
  }

  // Move forward in time
  {
    std::lock_guard<std::mutex> lckv(mtx_last_vars);
    img_last[cam_id_left] = img_left;
    img_last[cam_id_right] = img_right;
    img_pyramid_last[cam_id_left] = imgpyr_left;
    img_pyramid_last[cam_id_right] = imgpyr_right;
    img_mask_last[cam_id_left] = mask_left;
    img_mask_last[cam_id_right] = mask_right;
    pts_last[cam_id_left] = good_left;
    pts_last[cam_id_right] = good_right;
    ids_last[cam_id_left] = good_ids_left;
    ids_last[cam_id_right] = good_ids_right;
  }
  rT6 = boost::posix_time::microsec_clock::local_time();

  //  // Timing information
  PRINT_ALL("[TIME-KLT]: %.4f seconds for pyramid\n", (rT2 - rT1).total_microseconds() * 1e-6);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for detection (%d detected)\n", (rT3 - rT2).total_microseconds() * 1e-6,
            (int)pts_last[cam_id_left].size() - pts_before_detect);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for temporal klt\n", (rT4 - rT3).total_microseconds() * 1e-6);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for stereo klt\n", (rT5 - rT4).total_microseconds() * 1e-6);
  PRINT_ALL("[TIME-KLT]: %.4f seconds for feature DB update (%d features)\n", (rT6 - rT5).total_microseconds() * 1e-6,
            (int)good_left.size());
  PRINT_ALL("[TIME-KLT]: %.4f seconds for total\n", (rT6 - rT1).total_microseconds() * 1e-6);
}

void TrackKLT::perform_detection_monocular(const std::vector<cv::Mat> &img0pyr, const cv::Mat &mask0, std::vector<cv::KeyPoint> &pts0,
                                           std::vector<size_t> &ids0) {

  // Create a 2D occupancy grid for this current image
  // Note that we scale this down, so that each grid point is equal to a set of pixels
  // This means that we will reject points that less than grid_px_size points away then existing features
  cv::Size size_close((int)((float)img0pyr.at(0).cols / (float)min_px_dist),
                      (int)((float)img0pyr.at(0).rows / (float)min_px_dist)); // width x height
  cv::Mat grid_2d_close = cv::Mat::zeros(size_close, CV_8UC1);
  float size_x = (float)img0pyr.at(0).cols / (float)grid_x;
  float size_y = (float)img0pyr.at(0).rows / (float)grid_y;
  cv::Size size_grid(grid_x, grid_y); // width x height
  cv::Mat grid_2d_grid = cv::Mat::zeros(size_grid, CV_8UC1);
  cv::Mat mask0_updated = mask0.clone();
  auto it0 = pts0.begin();
  auto it1 = ids0.begin();
  while (it0 != pts0.end()) {
    // Get current left keypoint, check that it is in bounds
    cv::KeyPoint kpt = *it0;
    int x = (int)kpt.pt.x;
    int y = (int)kpt.pt.y;
    int edge = 10;
    if (x < edge || x >= img0pyr.at(0).cols - edge || y < edge || y >= img0pyr.at(0).rows - edge) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Calculate mask coordinates for close points
    int x_close = (int)(kpt.pt.x / (float)min_px_dist);
    int y_close = (int)(kpt.pt.y / (float)min_px_dist);
    if (x_close < 0 || x_close >= size_close.width || y_close < 0 || y_close >= size_close.height) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Calculate what grid cell this feature is in
    int x_grid = std::floor(kpt.pt.x / size_x);
    int y_grid = std::floor(kpt.pt.y / size_y);
    if (x_grid < 0 || x_grid >= size_grid.width || y_grid < 0 || y_grid >= size_grid.height) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Check if this keypoint is near another point
    if (grid_2d_close.at<uint8_t>(y_close, x_close) > 127) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Now check if it is in a mask area or not
    // NOTE: mask has max value of 255 (white) if it should be
    if (mask0.at<uint8_t>(y, x) > 127) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Else we are good, move forward to the next point
    grid_2d_close.at<uint8_t>(y_close, x_close) = 255;
    if (grid_2d_grid.at<uint8_t>(y_grid, x_grid) < 255) {
      grid_2d_grid.at<uint8_t>(y_grid, x_grid) += 1;
    }
    // Append this to the local mask of the image
    if (x - min_px_dist >= 0 && x + min_px_dist < img0pyr.at(0).cols && y - min_px_dist >= 0 && y + min_px_dist < img0pyr.at(0).rows) {
      cv::Point pt1(x - min_px_dist, y - min_px_dist);
      cv::Point pt2(x + min_px_dist, y + min_px_dist);
      cv::rectangle(mask0_updated, pt1, pt2, cv::Scalar(255), -1);
    }
    it0++;
    it1++;
  }

  // First compute how many more features we need to extract from this image
  // If we don't need any features, just return
  double min_feat_percent = 0.50;
  int num_featsneeded = num_features - (int)pts0.size();
  if (num_featsneeded < std::min(20, (int)(min_feat_percent * num_features)))
    return;

  // This is old extraction code that would extract from the whole image
  // This can be slow as this will recompute extractions for grid areas that we have max features already
  // std::vector<cv::KeyPoint> pts0_ext;
  // Grider_FAST::perform_griding(img0pyr.at(0), mask0_updated, pts0_ext, num_features, grid_x, grid_y, threshold, true);

  // We also check a downsampled mask such that we don't extract in areas where it is all masked!
  cv::Mat mask0_grid;
  cv::resize(mask0, mask0_grid, size_grid, 0.0, 0.0, cv::INTER_NEAREST);

  // Create grids we need to extract from and then extract our features (use fast with griding)
  int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
  int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
  std::vector<std::pair<int, int>> valid_locs;
  for (int x = 0; x < grid_2d_grid.cols; x++) {
    for (int y = 0; y < grid_2d_grid.rows; y++) {
      if ((int)grid_2d_grid.at<uint8_t>(y, x) < num_features_grid_req && (int)mask0_grid.at<uint8_t>(y, x) != 255) {
        valid_locs.emplace_back(x, y);
      }
    }
  }
  std::vector<cv::KeyPoint> pts0_ext;
  Grider_GRID::perform_griding(img0pyr.at(0), mask0_updated, valid_locs, pts0_ext, num_features, grid_x, grid_y, threshold, true);

  // Now, reject features that are close a current feature
  std::vector<cv::KeyPoint> kpts0_new;
  std::vector<cv::Point2f> pts0_new;
  for (auto &kpt : pts0_ext) {
    // Check that it is in bounds
    int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
    int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
    if (x_grid < 0 || x_grid >= size_close.width || y_grid < 0 || y_grid >= size_close.height)
      continue;
    // See if there is a point at this location
    if (grid_2d_close.at<uint8_t>(y_grid, x_grid) > 127)
      continue;
    // Else lets add it!
    kpts0_new.push_back(kpt);
    pts0_new.push_back(kpt.pt);
    grid_2d_close.at<uint8_t>(y_grid, x_grid) = 255;
  }

  // Loop through and record only ones that are valid
  // NOTE: if we multi-thread this atomic can cause some randomness due to multiple thread detecting features
  // NOTE: this is due to the fact that we select update features based on feat id
  // NOTE: thus the order will matter since we try to select oldest (smallest id) to update with
  // NOTE: not sure how to remove... maybe a better way?
  for (size_t i = 0; i < pts0_new.size(); i++) {
    // update the uv coordinates
    kpts0_new.at(i).pt = pts0_new.at(i);
    // append the new uv coordinate
    pts0.push_back(kpts0_new.at(i));
    // move id foward and append this new point
    size_t temp = ++currid;
    ids0.push_back(temp);
  }
}

void TrackKLT::perform_detection_stereo(const std::vector<cv::Mat> &img0pyr, const std::vector<cv::Mat> &img1pyr, const cv::Mat &mask0,
                                        const cv::Mat &mask1, size_t cam_id_left, size_t cam_id_right, std::vector<cv::KeyPoint> &pts0,
                                        std::vector<cv::KeyPoint> &pts1, std::vector<size_t> &ids0, std::vector<size_t> &ids1) {

  // Create a 2D occupancy grid for this current image
  // Note that we scale this down, so that each grid point is equal to a set of pixels
  // This means that we will reject points that less then grid_px_size points away then existing features
  cv::Size size_close0((int)((float)img0pyr.at(0).cols / (float)min_px_dist),
                       (int)((float)img0pyr.at(0).rows / (float)min_px_dist)); // width x height
  cv::Mat grid_2d_close0 = cv::Mat::zeros(size_close0, CV_8UC1);
  float size_x0 = (float)img0pyr.at(0).cols / (float)grid_x;
  float size_y0 = (float)img0pyr.at(0).rows / (float)grid_y;
  cv::Size size_grid0(grid_x, grid_y); // width x height
  cv::Mat grid_2d_grid0 = cv::Mat::zeros(size_grid0, CV_8UC1);
  cv::Mat mask0_updated = mask0.clone();
  auto it0 = pts0.begin();
  auto it1 = ids0.begin();
  while (it0 != pts0.end()) {
    // Get current left keypoint, check that it is in bounds
    cv::KeyPoint kpt = *it0;
    int x = (int)kpt.pt.x;
    int y = (int)kpt.pt.y;
    int edge = 10;
    if (x < edge || x >= img0pyr.at(0).cols - edge || y < edge || y >= img0pyr.at(0).rows - edge) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Calculate mask coordinates for close points
    int x_close = (int)(kpt.pt.x / (float)min_px_dist);
    int y_close = (int)(kpt.pt.y / (float)min_px_dist);
    if (x_close < 0 || x_close >= size_close0.width || y_close < 0 || y_close >= size_close0.height) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Calculate what grid cell this feature is in
    int x_grid = std::floor(kpt.pt.x / size_x0);
    int y_grid = std::floor(kpt.pt.y / size_y0);
    if (x_grid < 0 || x_grid >= size_grid0.width || y_grid < 0 || y_grid >= size_grid0.height) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Check if this keypoint is near another point
    if (grid_2d_close0.at<uint8_t>(y_close, x_close) > 127) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Now check if it is in a mask area or not
    // NOTE: mask has max value of 255 (white) if it should be
    if (mask0.at<uint8_t>(y, x) > 127) {
      it0 = pts0.erase(it0);
      it1 = ids0.erase(it1);
      continue;
    }
    // Else we are good, move forward to the next point
    grid_2d_close0.at<uint8_t>(y_close, x_close) = 255;
    if (grid_2d_grid0.at<uint8_t>(y_grid, x_grid) < 255) {
      grid_2d_grid0.at<uint8_t>(y_grid, x_grid) += 1;
    }
    // Append this to the local mask of the image
    if (x - min_px_dist >= 0 && x + min_px_dist < img0pyr.at(0).cols && y - min_px_dist >= 0 && y + min_px_dist < img0pyr.at(0).rows) {
      cv::Point pt1(x - min_px_dist, y - min_px_dist);
      cv::Point pt2(x + min_px_dist, y + min_px_dist);
      cv::rectangle(mask0_updated, pt1, pt2, cv::Scalar(255), -1);
    }
    it0++;
    it1++;
  }

  // First compute how many more features we need to extract from this image
  double min_feat_percent = 0.50;
  int num_featsneeded_0 = num_features - (int)pts0.size();

  // LEFT: if we need features we should extract them in the current frame
  // LEFT: we will also try to track them from this frame over to the right frame
  // LEFT: in the case that we have two features that are the same, then we should merge them
  if (num_featsneeded_0 > std::min(20, (int)(min_feat_percent * num_features))) {

    // This is old extraction code that would extract from the whole image
    // This can be slow as this will recompute extractions for grid areas that we have max features already
    // std::vector<cv::KeyPoint> pts0_ext;
    // Grider_FAST::perform_griding(img0pyr.at(0), mask0_updated, pts0_ext, num_features, grid_x, grid_y, threshold, true);

    // We also check a downsampled mask such that we don't extract in areas where it is all masked!
    cv::Mat mask0_grid;
    cv::resize(mask0, mask0_grid, size_grid0, 0.0, 0.0, cv::INTER_NEAREST);

    // Create grids we need to extract from and then extract our features (use fast with griding)
    int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
    int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
    std::vector<std::pair<int, int>> valid_locs;
    for (int x = 0; x < grid_2d_grid0.cols; x++) {
      for (int y = 0; y < grid_2d_grid0.rows; y++) {
        if ((int)grid_2d_grid0.at<uint8_t>(y, x) < num_features_grid_req && (int)mask0_grid.at<uint8_t>(y, x) != 255) {
          valid_locs.emplace_back(x, y);
        }
      }
    }
    std::vector<cv::KeyPoint> pts0_ext;
    Grider_GRID::perform_griding(img0pyr.at(0), mask0_updated, valid_locs, pts0_ext, num_features, grid_x, grid_y, threshold, true);

    // Now, reject features that are close a current feature
    std::vector<cv::KeyPoint> kpts0_new;
    std::vector<cv::Point2f> pts0_new;
    for (auto &kpt : pts0_ext) {
      // Check that it is in bounds
      int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
      int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
      if (x_grid < 0 || x_grid >= size_close0.width || y_grid < 0 || y_grid >= size_close0.height)
        continue;
      // See if there is a point at this location
      if (grid_2d_close0.at<uint8_t>(y_grid, x_grid) > 127)
        continue;
      // Else lets add it!
      grid_2d_close0.at<uint8_t>(y_grid, x_grid) = 255;
      kpts0_new.push_back(kpt);
      pts0_new.push_back(kpt.pt);
    }

    // TODO: Project points from the left frame into the right frame
    // TODO: This will not work for large baseline systems.....
    // TODO: If we had some depth estimates we could do a better projection
    // TODO: Or project and search along the epipolar line??
    std::vector<cv::KeyPoint> kpts1_new;
    std::vector<cv::Point2f> pts1_new;
    kpts1_new = kpts0_new;
    pts1_new = pts0_new;

    // If we have points, do KLT tracking to get the valid projections into the right image
    if (!pts0_new.empty()) {

      // Do our KLT tracking from the left to the right frame of reference
      // NOTE: we have a pretty big window size here since our projection might be bad
      // NOTE: but this might cause failure in cases of repeated textures (eg. checkerboard)
      std::vector<uchar> mask;
      // perform_matching(img0pyr, img1pyr, kpts0_new, kpts1_new, cam_id_left, cam_id_right, mask);
      std::vector<float> error;
      cv::TermCriteria term_crit = cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
      cv::calcOpticalFlowPyrLK(img0pyr, img1pyr, pts0_new, pts1_new, mask, error, win_size, pyr_levels, term_crit,
                               cv::OPTFLOW_USE_INITIAL_FLOW);

      // Pairs that contradict the calibration stay as left-only points
      if (cv::norm(stereo_essential) > 0) {
        for (size_t i = 0; i < pts0_new.size(); i++) {
          const cv::Point2f a = camera_calib.at(cam_id_left)->undistort_cv(pts0_new[i]), b = camera_calib.at(cam_id_right)->undistort_cv(pts1_new[i]);
          const cv::Vec3d line = stereo_essential * cv::Vec3d(a.x, a.y, 1);
          const double focal = camera_calib.at(cam_id_right)->get_K()(0, 0);
          if (focal * std::abs(line.dot(cv::Vec3d(b.x, b.y, 1))) > 2.0 * std::hypot(line[0], line[1]))
            mask[i] = 0;
        }
      }

      // Loop through and record only ones that are valid
      for (size_t i = 0; i < pts0_new.size(); i++) {

        // Check to see if the feature is out of bounds (oob) in either image
        bool oob_left = ((int)pts0_new.at(i).x < 0 || (int)pts0_new.at(i).x >= img0pyr.at(0).cols || (int)pts0_new.at(i).y < 0 ||
                         (int)pts0_new.at(i).y >= img0pyr.at(0).rows);
        bool oob_right = ((int)pts1_new.at(i).x < 0 || (int)pts1_new.at(i).x >= img1pyr.at(0).cols || (int)pts1_new.at(i).y < 0 ||
                          (int)pts1_new.at(i).y >= img1pyr.at(0).rows);

        // Check to see if it there is already a feature in the right image at this location
        //  1) If this is not already in the right image, then we should treat it as a stereo
        //  2) Otherwise we will treat this as just a monocular track of the feature
        // TODO: we should check to see if we can combine this new feature and the one in the right
        // TODO: seems if reject features which overlay with right features already we have very poor tracking perf
        if (!oob_left && !oob_right && mask[i] == 1) {
          // update the uv coordinates
          kpts0_new.at(i).pt = pts0_new.at(i);
          kpts1_new.at(i).pt = pts1_new.at(i);
          // append the new uv coordinate
          pts0.push_back(kpts0_new.at(i));
          pts1.push_back(kpts1_new.at(i));
          // move id forward and append this new point
          size_t temp = ++currid;
          ids0.push_back(temp);
          ids1.push_back(temp);
        } else if (!oob_left) {
          // update the uv coordinates
          kpts0_new.at(i).pt = pts0_new.at(i);
          // append the new uv coordinate
          pts0.push_back(kpts0_new.at(i));
          // move id forward and append this new point
          size_t temp = ++currid;
          ids0.push_back(temp);
        }
      }
    }
  }

  // RIGHT: Now summarise the number of tracks in the right image
  // RIGHT: We will try to extract some monocular features if we have the room
  // RIGHT: This will also remove features if there are multiple in the same location
  cv::Size size_close1((int)((float)img1pyr.at(0).cols / (float)min_px_dist), (int)((float)img1pyr.at(0).rows / (float)min_px_dist));
  cv::Mat grid_2d_close1 = cv::Mat::zeros(size_close1, CV_8UC1);
  float size_x1 = (float)img1pyr.at(0).cols / (float)grid_x;
  float size_y1 = (float)img1pyr.at(0).rows / (float)grid_y;
  cv::Size size_grid1(grid_x, grid_y); // width x height
  cv::Mat grid_2d_grid1 = cv::Mat::zeros(size_grid1, CV_8UC1);
  cv::Mat mask1_updated = mask0.clone();
  it0 = pts1.begin();
  it1 = ids1.begin();
  while (it0 != pts1.end()) {
    // Get current left keypoint, check that it is in bounds
    cv::KeyPoint kpt = *it0;
    int x = (int)kpt.pt.x;
    int y = (int)kpt.pt.y;
    int edge = 10;
    if (x < edge || x >= img1pyr.at(0).cols - edge || y < edge || y >= img1pyr.at(0).rows - edge) {
      it0 = pts1.erase(it0);
      it1 = ids1.erase(it1);
      continue;
    }
    // Calculate mask coordinates for close points
    int x_close = (int)(kpt.pt.x / (float)min_px_dist);
    int y_close = (int)(kpt.pt.y / (float)min_px_dist);
    if (x_close < 0 || x_close >= size_close1.width || y_close < 0 || y_close >= size_close1.height) {
      it0 = pts1.erase(it0);
      it1 = ids1.erase(it1);
      continue;
    }
    // Calculate what grid cell this feature is in
    int x_grid = std::floor(kpt.pt.x / size_x1);
    int y_grid = std::floor(kpt.pt.y / size_y1);
    if (x_grid < 0 || x_grid >= size_grid1.width || y_grid < 0 || y_grid >= size_grid1.height) {
      it0 = pts1.erase(it0);
      it1 = ids1.erase(it1);
      continue;
    }
    // Check if this keypoint is near another point
    // NOTE: if it is *not* a stereo point, then we will not delete the feature
    // NOTE: this means we might have a mono and stereo feature near each other, but that is ok
    bool is_stereo = (std::find(ids0.begin(), ids0.end(), *it1) != ids0.end());
    if (grid_2d_close1.at<uint8_t>(y_close, x_close) > 127 && !is_stereo) {
      it0 = pts1.erase(it0);
      it1 = ids1.erase(it1);
      continue;
    }
    // Now check if it is in a mask area or not
    // NOTE: mask has max value of 255 (white) if it should be
    if (mask1.at<uint8_t>(y, x) > 127) {
      it0 = pts1.erase(it0);
      it1 = ids1.erase(it1);
      continue;
    }
    // Else we are good, move forward to the next point
    grid_2d_close1.at<uint8_t>(y_close, x_close) = 255;
    if (grid_2d_grid1.at<uint8_t>(y_grid, x_grid) < 255) {
      grid_2d_grid1.at<uint8_t>(y_grid, x_grid) += 1;
    }
    // Append this to the local mask of the image
    if (x - min_px_dist >= 0 && x + min_px_dist < img1pyr.at(0).cols && y - min_px_dist >= 0 && y + min_px_dist < img1pyr.at(0).rows) {
      cv::Point pt1(x - min_px_dist, y - min_px_dist);
      cv::Point pt2(x + min_px_dist, y + min_px_dist);
      cv::rectangle(mask1_updated, pt1, pt2, cv::Scalar(255), -1);
    }
    it0++;
    it1++;
  }

  // RIGHT: if we need features we should extract them in the current frame
  // RIGHT: note that we don't track them to the left as we already did left->right tracking above
  int num_featsneeded_1 = num_features - (int)pts1.size();
  if (num_featsneeded_1 > std::min(20, (int)(min_feat_percent * num_features))) {

    // This is old extraction code that would extract from the whole image
    // This can be slow as this will recompute extractions for grid areas that we have max features already
    // std::vector<cv::KeyPoint> pts1_ext;
    // Grider_FAST::perform_griding(img1pyr.at(0), mask1_updated, pts1_ext, num_features, grid_x, grid_y, threshold, true);

    // We also check a downsampled mask such that we don't extract in areas where it is all masked!
    cv::Mat mask1_grid;
    cv::resize(mask1, mask1_grid, size_grid1, 0.0, 0.0, cv::INTER_NEAREST);

    // Create grids we need to extract from and then extract our features (use fast with griding)
    int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
    int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
    std::vector<std::pair<int, int>> valid_locs;
    for (int x = 0; x < grid_2d_grid1.cols; x++) {
      for (int y = 0; y < grid_2d_grid1.rows; y++) {
        if ((int)grid_2d_grid1.at<uint8_t>(y, x) < num_features_grid_req && (int)mask1_grid.at<uint8_t>(y, x) != 255) {
          valid_locs.emplace_back(x, y);
        }
      }
    }
    std::vector<cv::KeyPoint> pts1_ext;
    Grider_GRID::perform_griding(img1pyr.at(0), mask1_updated, valid_locs, pts1_ext, num_features, grid_x, grid_y, threshold, true);

    // Now, reject features that are close a current feature
    for (auto &kpt : pts1_ext) {
      // Check that it is in bounds
      int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
      int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
      if (x_grid < 0 || x_grid >= size_close1.width || y_grid < 0 || y_grid >= size_close1.height)
        continue;
      // See if there is a point at this location
      if (grid_2d_close1.at<uint8_t>(y_grid, x_grid) > 127)
        continue;
      // Else lets add it!
      pts1.push_back(kpt);
      size_t temp = ++currid;
      ids1.push_back(temp);
      grid_2d_close1.at<uint8_t>(y_grid, x_grid) = 255;
    }
  }
}

void TrackKLT::match_hses(const CameraData &message, size_t cam_id, const cv::Mat &img0, const cv::Mat &img1,
                          const std::vector<cv::KeyPoint> &kpts0, std::vector<cv::KeyPoint> &kpts1, std::vector<uchar> &mask) {
  mask.assign(kpts0.size(), 0);
  if (kpts0.size() < 10) // as in perform_matching
    return;
  CamBase &camera = *camera_calib.at(cam_id);
  const double t0 = last_timestamp[cam_id], e0 = last_exposure_seconds[cam_id], t1 = message.timestamp, e1 = message.exposure_seconds;
  const double focal = camera.get_K()(0, 0);

  // Integral of |gyro|, 1 ms steps at most
  auto angle = [&](double from, double to) {
    double sum = 0;
    const int n = std::ceil((to - from) / 1e-3);
    for (int k = 0; k < n; k++) {
      Eigen::Matrix3d R;
      if (!ExposurePatch::rotation_between(message, from + (to - from) * k / n, from + (to - from) * (k + 1) / n, R))
        throw std::runtime_error("match_hses: no IMU coverage");
      sum += Eigen::AngleAxisd(R).angle();
    }
    return sum;
  };
  auto clip = [](double v, double lo, double hi) { return std::min(hi, std::max(lo, v)); };
  const double blur = focal * angle(t1 - 0.5 * e1, t1 + 0.5 * e1), turn = angle(t0, t1);
  const double r_exp = clip(e1 / 0.010, 0, 3), r_change = clip(std::abs(std::log(e1 / e0)), 0, 3), r_motion = clip(blur / 2.0, 0, 3);
  const double q = std::exp(-(0.25 * r_exp + 0.20 * r_change + 0.30 * r_motion));
  const int window = blur <= 2 ? 21 : blur <= 4 ? 25 : 31, levels = turn <= 0.03 ? 3 : 4;
  const double max_fb = clip(0.5 + 0.3 * r_motion, 0.5, 1.2), max_residual = clip(30 * q, 8, 30);

  std::vector<cv::Point2f> pts0, pts1;
  for (const auto &kpt : kpts0) {
    pts0.push_back(kpt.pt);
    pts1.push_back(turn > 0.01 && blur > 1 ? ExposurePatch::rotate_pixel(message, camera, kpt.pt, t0, t1) : kpt.pt);
  }
  std::vector<uchar> ok, ok_back;
  std::vector<float> residual, unused;
  const cv::TermCriteria term(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
  cv::calcOpticalFlowPyrLK(img0, img1, pts0, pts1, ok, residual, cv::Size(window, window), levels, term, cv::OPTFLOW_USE_INITIAL_FLOW);
  std::vector<cv::Point2f> back = pts0;
  cv::calcOpticalFlowPyrLK(img1, img0, pts1, back, ok_back, unused, cv::Size(window, window), levels, term, cv::OPTFLOW_USE_INITIAL_FLOW);

  size_t consistent = 0, low_residual = 0;
  std::vector<size_t> kept;
  std::vector<cv::Point2f> n0, n1;
  for (size_t i = 0; i < pts0.size(); i++) {
    kpts1[i].pt = pts1[i];
    if (!ok[i] || !ok_back[i] || cv::norm(back[i] - pts0[i]) > max_fb)
      continue;
    consistent++;
    if (residual[i] > max_residual)
      continue;
    low_residual++;
    cv::Mat a, b, score;
    cv::getRectSubPix(img0, cv::Size(11, 11), pts0[i], a, CV_32F);
    cv::getRectSubPix(img1, cv::Size(11, 11), pts1[i], b, CV_32F);
    cv::matchTemplate(a, b, score, cv::TM_CCOEFF_NORMED);
    if (cv::countNonZero(a > 245) > 0.15 * 121 || cv::countNonZero(b > 245) > 0.15 * 121 || score.at<float>(0, 0) < 0.65)
      continue;
    kept.push_back(i);
    n0.push_back(camera.undistort_cv(pts0[i]));
    n1.push_back(camera.undistort_cv(pts1[i]));
  }
  PRINT_INFO("[HSES]: %.6f blur %.2f q %.2f window %d points %zu forward-backward %zu residual %zu kept %zu\n", t1, blur, q, window, pts0.size(), consistent,
             low_residual, kept.size());
  if (kept.size() < 10)
    return;
  std::vector<uchar> inlier;
  cv::findFundamentalMat(n0, n1, cv::FM_RANSAC, 2.0 / focal, 0.999, inlier);
  for (size_t k = 0; k < inlier.size(); k++)
    mask[kept[k]] = inlier[k];
}

void TrackKLT::relink(const CameraData &message, size_t cam_id, const cv::Mat &img0, const cv::Mat &img1,
                      const std::vector<cv::KeyPoint> &kpts0, std::vector<cv::KeyPoint> &kpts1, std::vector<uchar> &mask) {
  CamBase &camera = *camera_calib.at(cam_id);
  const double t0 = last_timestamp[cam_id], e0 = last_exposure_seconds[cam_id], t1 = message.timestamp, e1 = message.exposure_seconds;

  // Inliers give the local offset (translation) and the epipolar geometry
  std::vector<cv::Point2f> rotated(kpts0.size()), n0, n1;
  std::vector<size_t> inliers;
  for (size_t i = 0; i < mask.size(); i++) {
    rotated[i] = ExposurePatch::rotate_pixel(message, camera, kpts0[i].pt, t0, t1);
    if (mask[i]) {
      inliers.push_back(i);
      n0.push_back(camera.undistort_cv(kpts0[i].pt));
      n1.push_back(camera.undistort_cv(kpts1[i].pt));
    }
  }
  if (inliers.size() < 15)
    return;
  const double focal = camera.get_K()(0, 0);
  const cv::Mat essential = cv::findEssentialMat(n0, n1, 1.0, cv::Point2d(0, 0), cv::RANSAC, 0.999, 0.7 / focal);
  if (essential.rows != 3)
    return;
  const cv::Matx33d E = essential;

  const std::vector<uchar> inlier_mask = mask;
  const int half = 60;
  const cv::Point2f mid(half, half);
  const cv::TermCriteria term(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
  auto inside = [&](const cv::Point2f &p) { return p.x >= 30 && p.y >= 30 && p.x <= img1.cols - 31 && p.y <= img1.rows - 31; };
  size_t lost = 0, linked = 0;
  for (size_t i = 0; i < mask.size(); i++) {
    if (inlier_mask[i])
      continue;
    lost++;

    // Predicted pixel
    std::vector<std::pair<float, size_t>> near;
    for (size_t j : inliers)
      near.push_back({cv::norm(rotated[j] - rotated[i]), j});
    std::sort(near.begin(), near.end());
    std::vector<float> dx, dy;
    for (int k = 0; k < 8; k++) {
      const cv::Point2f d = kpts1[near[k].second].pt - rotated[near[k].second];
      dx.push_back(d.x);
      dy.push_back(d.y);
    }
    std::sort(dx.begin(), dx.end());
    std::sort(dy.begin(), dy.end());
    const cv::Point2f start = rotated[i] + 0.5f * cv::Point2f(dx[3] + dx[4], dy[3] + dy[4]);
    if (!inside(start))
      continue;

    // Match forward and backward: less than 20 px from the prediction, closes to 1 px
    const cv::Point2f c0(std::round(kpts0[i].pt.x), std::round(kpts0[i].pt.y)), c1(std::round(start.x), std::round(start.y));
    cv::Mat patch0, patch1;
    cv::getRectSubPix(img0, cv::Size(2 * half + 1, 2 * half + 1), c0, patch0);
    cv::getRectSubPix(img1, cv::Size(2 * half + 1, 2 * half + 1), c1, patch1);
    cv::filter2D(patch0, patch0, -1, ExposurePatch::blur_kernel(ExposurePatch::blur_path(message, camera, start, t1, e1)));
    cv::filter2D(patch1, patch1, -1, ExposurePatch::blur_kernel(ExposurePatch::blur_path(message, camera, kpts0[i].pt, t0, e0)));
    const std::vector<cv::Point2f> p0 = {kpts0[i].pt - c0 + mid};
    std::vector<cv::Point2f> p1 = {start - c1 + mid};
    const cv::Point2f p1_start = p1[0];
    std::vector<uchar> ok;
    std::vector<float> error;
    cv::calcOpticalFlowPyrLK(patch0, patch1, p0, p1, ok, error, win_size, 3, term, cv::OPTFLOW_USE_INITIAL_FLOW);
    if (!ok[0] || cv::norm(p1[0] - p1_start) > 20)
      continue;
    std::vector<cv::Point2f> back = {p0[0] + p1[0] - p1_start};
    cv::calcOpticalFlowPyrLK(patch1, patch0, p1, back, ok, error, win_size, 3, term, cv::OPTFLOW_USE_INITIAL_FLOW);
    if (!ok[0] || cv::norm(back[0] - p0[0]) > 1)
      continue;

    // Same appearance, and within 1 px (Sampson) of the epipolar geometry of the inliers
    cv::Mat a, b, score;
    cv::getRectSubPix(patch0, cv::Size(21, 21), p0[0], a, CV_32F);
    cv::getRectSubPix(patch1, cv::Size(21, 21), p1[0], b, CV_32F);
    cv::matchTemplate(a, b, score, cv::TM_CCOEFF_NORMED);
    const cv::Point2f found = p1[0] - mid + c1;
    const cv::Point2f u = camera.undistort_cv(kpts0[i].pt), v = camera.undistort_cv(found);
    const cv::Vec3d x(u.x, u.y, 1), y(v.x, v.y, 1), l = E * x, m = E.t() * y;
    const double sampson = focal * std::abs(y.dot(l)) / std::sqrt(l[0] * l[0] + l[1] * l[1] + m[0] * m[0] + m[1] * m[1]);
    if (score.at<float>(0, 0) < 0.8 || sampson > 1 || !inside(found))
      continue;
    kpts1[i].pt = found;
    mask[i] = 1;
    linked++;
  }
  PRINT_INFO("[RELINK]: %.6f inliers %zu lost %zu linked %zu\n", t1, inliers.size(), lost, linked);
}

void TrackKLT::perform_matching(const std::vector<cv::Mat> &img0pyr, const std::vector<cv::Mat> &img1pyr, std::vector<cv::KeyPoint> &kpts0,
                                std::vector<cv::KeyPoint> &kpts1, size_t id0, size_t id1, std::vector<uchar> &mask_out,
                                const std::map<size_t, std::pair<cv::Mat1f, cv::Mat1f>> &kernels) {

  // We must have equal vectors
  assert(kpts0.size() == kpts1.size());

  // Return if we don't have any points
  if (kpts0.empty() || kpts1.empty())
    return;

  // Convert keypoints into points (stupid opencv stuff)
  std::vector<cv::Point2f> pts0, pts1;
  for (size_t i = 0; i < kpts0.size(); i++) {
    pts0.push_back(kpts0.at(i).pt);
    pts1.push_back(kpts1.at(i).pt);
  }

  // If we don't have enough points for ransac just return empty
  // We set the mask to be all zeros since all points failed RANSAC
  if (pts0.size() < 10) {
    for (size_t i = 0; i < pts0.size(); i++)
      mask_out.push_back((uchar)0);
    return;
  }

  // Now do KLT tracking to get the valid new points
  std::vector<uchar> mask_klt;
  std::vector<float> error;
  cv::TermCriteria term_crit = cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
  const std::vector<cv::Point2f> pts1_start = pts1;
  cv::calcOpticalFlowPyrLK(img0pyr, img1pyr, pts0, pts1, mask_klt, error, win_size, pyr_levels, term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);

  // Do RANSAC outlier rejection on normalized points, since the distortion is nonlinear (max pixel error is in normalized cords)
  std::vector<uchar> mask_rsc;
  auto ransac = [&]() {
    std::vector<cv::Point2f> pts0_n, pts1_n;
    for (size_t i = 0; i < pts0.size(); i++) {
      pts0_n.push_back(camera_calib.at(id0)->undistort_cv(pts0.at(i)));
      pts1_n.push_back(camera_calib.at(id1)->undistort_cv(pts1.at(i)));
    }
    double max_focallength_img0 = std::max(camera_calib.at(id0)->get_K()(0, 0), camera_calib.at(id0)->get_K()(1, 1));
    double max_focallength_img1 = std::max(camera_calib.at(id1)->get_K()(0, 0), camera_calib.at(id1)->get_K()(1, 1));
    double max_focallength = std::max(max_focallength_img0, max_focallength_img1);
    cv::findFundamentalMat(pts0_n, pts1_n, cv::FM_RANSAC, 2.0 / max_focallength, 0.999, mask_rsc);
  };
  ransac();

  // Blur-to-blur: after convolving each patch with the other image's blur, both show the same doubly blurred texture.
  // KLT inliers start at their KLT result and keep it if this match fails. The others start at the gyro prediction plus
  // the median inlier offset, which stands for the translation that the gyro does not predict.
  size_t inliers = 0;
  for (size_t i = 0; i < mask_rsc.size(); i++)
    inliers += mask_klt[i] && mask_rsc[i];
  if (!kernels.empty() && inliers > 0) {
    std::vector<float> dx, dy;
    for (size_t i = 0; i < pts0.size(); i++) {
      if (mask_klt[i] && mask_rsc[i]) {
        dx.push_back(pts1[i].x - pts1_start[i].x);
        dy.push_back(pts1[i].y - pts1_start[i].y);
      }
    }
    std::nth_element(dx.begin(), dx.begin() + dx.size() / 2, dx.end());
    std::nth_element(dy.begin(), dy.begin() + dy.size() / 2, dy.end());
    const cv::Point2f offset(dx[dx.size() / 2], dy[dy.size() / 2]);
    for (const auto &item : kernels) {
      const size_t i = item.first;
      const bool inlier = mask_klt[i] && mask_rsc[i];
      const cv::Point2f start = inlier ? pts1[i] : pts1_start[i] + offset;
      const int half = 60;
      const cv::Point2f mid(half, half), c0(std::round(pts0[i].x), std::round(pts0[i].y)), c1(std::round(start.x), std::round(start.y));
      cv::Mat patch0, patch1;
      cv::getRectSubPix(img0pyr[0], cv::Size(2 * half + 1, 2 * half + 1), c0, patch0);
      cv::getRectSubPix(img1pyr[0], cv::Size(2 * half + 1, 2 * half + 1), c1, patch1);
      cv::filter2D(patch0, patch0, -1, item.second.second);
      cv::filter2D(patch1, patch1, -1, item.second.first);
      std::vector<cv::Point2f> p0 = {pts0[i] - c0 + mid}, p1 = {start - c1 + mid};
      std::vector<uchar> ok;
      cv::calcOpticalFlowPyrLK(patch0, patch1, p0, p1, ok, error, win_size, 3, term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);
      if (ok[0]) {
        pts1[i] = p1[0] - mid + c1;
        mask_klt[i] = 1;
      }
    }
    ransac();
  }

  // Loop through and record only ones that are valid
  for (size_t i = 0; i < mask_klt.size(); i++) {
    auto mask = (uchar)((i < mask_klt.size() && mask_klt[i] && i < mask_rsc.size() && mask_rsc[i]) ? 1 : 0);
    mask_out.push_back(mask);
  }

  // Copy back the updated positions
  for (size_t i = 0; i < pts0.size(); i++) {
    kpts0.at(i).pt = pts0.at(i);
    kpts1.at(i).pt = pts1.at(i);
  }
}
