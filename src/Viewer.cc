/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/

#include "Viewer.h"

#include <mutex>

namespace ORB_SLAM3
{

Viewer::Viewer(
    System* pSystem,
    FrameDrawer* pFrameDrawer,
    MapDrawer* pMapDrawer,
    Tracking* pTracking,
    const string& strSettingPath,
    Settings* settings
) :
    both(false),
    mpSystem(pSystem),
    mpFrameDrawer(pFrameDrawer),
    mpMapDrawer(pMapDrawer),
    mpTracker(pTracking),
    mT(0.0),
    mImageWidth(0.0f),
    mImageHeight(0.0f),
    mImageViewerScale(1.0f),
    mViewpointX(0.0f),
    mViewpointY(0.0f),
    mViewpointZ(0.0f),
    mViewpointF(0.0f),
    mbFinishRequested(false),
    mbFinished(true),
    mbStopped(true),
    mbStopRequested(false),
    mbStopTrack(false)
{
    (void)strSettingPath;
    if (settings) {
        newParameterLoader(settings);
    }
}

void Viewer::newParameterLoader(Settings* settings)
{
    if (!settings) {
        return;
    }

    float fps = settings->fps();
    if (fps < 1.0f) {
        fps = 30.0f;
    }
    mT = 1e3 / fps;

    const cv::Size imSize = settings->newImSize();
    mImageHeight = static_cast<float>(imSize.height);
    mImageWidth = static_cast<float>(imSize.width);

    mImageViewerScale = settings->imageViewerScale();
    mViewpointX = settings->viewPointX();
    mViewpointY = settings->viewPointY();
    mViewpointZ = settings->viewPointZ();
    mViewpointF = settings->viewPointF();
}

bool Viewer::ParseViewerParamFile(cv::FileStorage& fSettings)
{
    (void)fSettings;
    return true;
}

void Viewer::Run()
{
    unique_lock<mutex> finish_lock(mMutexFinish);
    mbFinished = true;
    finish_lock.unlock();

    unique_lock<mutex> stop_lock(mMutexStop);
    mbStopped = true;
}

void Viewer::RequestFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    mbFinishRequested = true;
    mbFinished = true;
}

bool Viewer::CheckFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinishRequested;
}

void Viewer::SetFinish()
{
    unique_lock<mutex> lock(mMutexFinish);
    mbFinished = true;
}

bool Viewer::isFinished()
{
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinished;
}

void Viewer::RequestStop()
{
    unique_lock<mutex> lock(mMutexStop);
    mbStopRequested = true;
    mbStopped = true;
}

bool Viewer::isStopped()
{
    unique_lock<mutex> lock(mMutexStop);
    return mbStopped;
}

bool Viewer::Stop()
{
    unique_lock<mutex> lock(mMutexStop);
    mbStopped = true;
    return true;
}

void Viewer::Release()
{
    unique_lock<mutex> lock(mMutexStop);
    mbStopped = false;
}

bool Viewer::isStepByStep()
{
    return false;
}

}  // namespace ORB_SLAM3
