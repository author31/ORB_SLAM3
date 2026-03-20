/**
 * This file is part of ORB-SLAM3
 *
 * Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
 * Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
 * Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós,
 * University of Zaragoza.
 *
 * ORB-SLAM3 is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version.
 *
 * ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
 * A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with
 * ORB-SLAM3. If not, see <http://www.gnu.org/licenses/>.
 */

#include "RerunLogger.h"

#include <rerun.hpp>

#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

namespace ORB_SLAM3 {

namespace {

rerun::archetypes::Transform3D ToTransform3D(const pangolin::OpenGlMatrix& pose) {
  rerun::datatypes::Vec3D columns[3] = {
      {pose.m[0], pose.m[1], pose.m[2]},
      {pose.m[4], pose.m[5], pose.m[6]},
      {pose.m[8], pose.m[9], pose.m[10]},
  };

  return rerun::archetypes::Transform3D(
      {pose.m[12], pose.m[13], pose.m[14]}, columns
  );
}

rerun::archetypes::Image ToRerunImage(const cv::Mat& image) {
  const auto resolution =
      rerun::WidthHeight({static_cast<uint32_t>(image.cols), static_cast<uint32_t>(image.rows)});

  if (image.channels() == 1) {
    return rerun::archetypes::Image(
        rerun::borrow(image.data, static_cast<size_t>(image.total())),
        resolution,
        rerun::ColorModel::L
    );
  }

  return rerun::archetypes::Image(
      rerun::borrow(
          image.data,
          static_cast<size_t>(image.total() * image.channels())
      ),
      resolution,
      rerun::ColorModel::BGR
  );
}

}  // namespace

RerunLogger::RerunLogger(System *pSystem, FrameDrawer *pFrameDrawer,
                         MapDrawer *pMapDrawer, Tracking *pTracking,
                         const string &strSettingPath, Settings *settings)
    : both(false), mpSystem(pSystem), mpFrameDrawer(pFrameDrawer),
      mpMapDrawer(pMapDrawer), mpTracker(pTracking), mbFinishRequested(false),
      mbFinished(true), mbStopped(true), mbStopRequested(false) {
  if (settings) {
    newParameterLoader(settings);
  } else {

    cv::FileStorage fSettings(strSettingPath, cv::FileStorage::READ);

    bool is_correct = ParseViewerParamFile(fSettings);

    if (!is_correct) {
      std::cerr << "**ERROR in the config file, the format is not correct**"
                << std::endl;
      try {
        throw -1;
      } catch (exception &e) {
      }
    }
  }

  mbStopTrack = false;
}

void RerunLogger::newParameterLoader(Settings *settings) {
  mImageViewerScale = 1.f;

  float fps = settings->fps();
  if (fps < 1)
    fps = 30;
  mT = 1e3 / fps;

  cv::Size imSize = settings->newImSize();
  mImageHeight = imSize.height;
  mImageWidth = imSize.width;

  mImageViewerScale = settings->imageViewerScale();
  mViewpointX = settings->viewPointX();
  mViewpointY = settings->viewPointY();
  mViewpointZ = settings->viewPointZ();
  mViewpointF = settings->viewPointF();
}

bool RerunLogger::ParseViewerParamFile(cv::FileStorage &fSettings) {
  bool b_miss_params = false;
  mImageViewerScale = 1.f;

  float fps = fSettings["Camera.fps"];
  if (fps < 1)
    fps = 30;
  mT = 1e3 / fps;

  cv::FileNode node = fSettings["Camera.width"];
  if (!node.empty()) {
    mImageWidth = node.real();
  } else {
    std::cerr
        << "*Camera.width parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  node = fSettings["Camera.height"];
  if (!node.empty()) {
    mImageHeight = node.real();
  } else {
    std::cerr
        << "*Camera.height parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  node = fSettings["Viewer.imageViewScale"];
  if (!node.empty()) {
    mImageViewerScale = node.real();
  }

  node = fSettings["Viewer.ViewpointX"];
  if (!node.empty()) {
    mViewpointX = node.real();
  } else {
    std::cerr
        << "*Viewer.ViewpointX parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  node = fSettings["Viewer.ViewpointY"];
  if (!node.empty()) {
    mViewpointY = node.real();
  } else {
    std::cerr
        << "*Viewer.ViewpointY parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  node = fSettings["Viewer.ViewpointZ"];
  if (!node.empty()) {
    mViewpointZ = node.real();
  } else {
    std::cerr
        << "*Viewer.ViewpointZ parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  node = fSettings["Viewer.ViewpointF"];
  if (!node.empty()) {
    mViewpointF = node.real();
  } else {
    std::cerr
        << "*Viewer.ViewpointF parameter doesn't exist or is not a real number*"
        << std::endl;
    b_miss_params = true;
  }

  return !b_miss_params;
}

void RerunLogger::Run() {
  mbFinished = false;
  mbStopped = false;

  auto rec = rerun::RecordingStream("ORB_SLAM3");
  rec.spawn().exit_on_failure();

  uint64_t frame_idx = 0;

  while (true) {
    rec.set_time_sequence("frame", frame_idx++);

    pangolin::OpenGlMatrix Twc, Ow;
    Twc.SetIdentity();
    Ow.SetIdentity();
    mpMapDrawer->GetCurrentOpenGLCameraMatrix(Twc, Ow);

    Map* active_map = mpMapDrawer->mpAtlas->GetCurrentMap();
    std::vector<MapPoint*> points =
        active_map ? active_map->GetAllMapPoints() : std::vector<MapPoint*>{};
    std::vector<KeyFrame*> keyframes =
        active_map ? active_map->GetAllKeyFrames() : std::vector<KeyFrame*>{};

    const float trackedImageScale = mpTracker->GetImageScale();
    cv::Mat im = mpFrameDrawer->DrawFrame(trackedImageScale);

    rec.log("world/camera", ToTransform3D(Twc));
    rec.log("debug/tracked_image_scale", rerun::archetypes::Scalars(static_cast<double>(trackedImageScale)));
    rec.log("debug/viewpoint_f", rerun::archetypes::Scalars(static_cast<double>(mViewpointF)));

    if (!im.empty()) {
      if (!im.isContinuous()) {
        im = im.clone();
      }
      rec.log("camera/image", ToRerunImage(im));
    }

    std::vector<rerun::components::Position3D> point_positions;
    point_positions.reserve(points.size());
    for (MapPoint* pMP : points) {
      if (!pMP || pMP->isBad()) {
        continue;
      }

      const Eigen::Vector3f pos = pMP->GetWorldPos();
      point_positions.emplace_back(pos.x(), pos.y(), pos.z());
    }
    rec.log("world/map_points", rerun::archetypes::Points3D(point_positions));

    std::vector<rerun::components::Position3D> keyframe_positions;
    keyframe_positions.reserve(keyframes.size());
    for (KeyFrame* pKF : keyframes) {
      if (!pKF || pKF->isBad()) {
        continue;
      }

      const Eigen::Vector3f center = pKF->GetCameraCenter();
      keyframe_positions.emplace_back(center.x(), center.y(), center.z());

      const Eigen::Matrix4f kf_pose = pKF->GetPoseInverse().matrix();
      rerun::datatypes::Vec3D kf_columns[3] = {
          {kf_pose(0, 0), kf_pose(1, 0), kf_pose(2, 0)},
          {kf_pose(0, 1), kf_pose(1, 1), kf_pose(2, 1)},
          {kf_pose(0, 2), kf_pose(1, 2), kf_pose(2, 2)},
      };

      rec.log(
          "world/keyframes/" + std::to_string(pKF->mnId),
          rerun::archetypes::Transform3D(
              {kf_pose(0, 3), kf_pose(1, 3), kf_pose(2, 3)},
              kf_columns
          )
      );
    }
    rec.log("world/keyframes", rerun::archetypes::Points3D(keyframe_positions));

    if (Stop()) {
      while (isStopped() && !CheckFinish()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
      }
    }

    if (CheckFinish()) {
      break;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(mT)));
  }

  SetFinish();
}

void RerunLogger::RequestFinish() {
  unique_lock<mutex> lock(mMutexFinish);
  mbFinishRequested = true;
}

bool RerunLogger::CheckFinish() {
  unique_lock<mutex> lock(mMutexFinish);
  return mbFinishRequested;
}

void RerunLogger::SetFinish() {
  unique_lock<mutex> lock(mMutexFinish);
  mbFinished = true;
}

bool RerunLogger::isFinished() {
  unique_lock<mutex> lock(mMutexFinish);
  return mbFinished;
}

void RerunLogger::RequestStop() {
  unique_lock<mutex> lock(mMutexStop);
  if (!mbStopped)
    mbStopRequested = true;
}

bool RerunLogger::isStopped() {
  unique_lock<mutex> lock(mMutexStop);
  return mbStopped;
}

bool RerunLogger::isStepByStep() {
  return false;
}

bool RerunLogger::Stop() {
  unique_lock<mutex> lock(mMutexStop);
  unique_lock<mutex> lock2(mMutexFinish);

  if (mbFinishRequested)
    return false;
  else if (mbStopRequested) {
    mbStopped = true;
    mbStopRequested = false;
    return true;
  }

  return false;
}

void RerunLogger::Release() {
  unique_lock<mutex> lock(mMutexStop);
  mbStopped = false;
}

/*void Viewer::SetTrackingPause()
{
    mbStopTrack = true;
}*/

} // namespace ORB_SLAM3
