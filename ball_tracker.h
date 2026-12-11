#pragma once
// =============================================================================
// ball_tracker.h — camera capture and ball detection. The only file that
// depends on OpenCV.
//
// Single-threaded: grab() blocks until the next frame, and the control loop
// acts on it immediately. That is lower latency than handing frames to a
// separate fixed-rate loop, and if the camera stalls the PC stops sending,
// so the firmware watchdog levels the platform.
//
// Pipeline: BGR -> HSV -> threshold -> morphological open -> largest blob ->
// centroid (image moments) -> homography -> platform mm.
// =============================================================================
#include <cmath>
#include <iostream>
#include <vector>

#include <opencv2/opencv.hpp>

#include "common.h"
#include "config.h"

class BallTracker {
public:
    bool open() {
        cap_.open(cfg::kCameraIndex, cv::CAP_ANY);   // cv::CAP_V4L2 on Linux gives more control
        if (!cap_.isOpened()) { std::cerr << "Camera open failed\n"; return false; }

        // MJPG usually unlocks higher frame rates on USB webcams.
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap_.set(cv::CAP_PROP_FRAME_WIDTH,  cfg::kFrameWidth);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cfg::kFrameHeight);
        cap_.set(cv::CAP_PROP_FPS,          cfg::kCameraFps);
        cap_.set(cv::CAP_PROP_BUFFERSIZE,   1);  // don't queue stale frames (backend-dependent)
        // Fixed exposure reduces motion blur and stops colours shifting mid-run.
        // Values are backend-specific (V4L2: 1 = manual):
        // cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);
        // cap_.set(cv::CAP_PROP_EXPOSURE, 100);

        std::vector<cv::Point2f> src, dst;
        for (int i = 0; i < 4; ++i) {
            src.emplace_back(cfg::kCalibPx[i][0], cfg::kCalibPx[i][1]);
            dst.emplace_back(cfg::kCalibMm[i][0], cfg::kCalibMm[i][1]);
        }
        H_ = cv::getPerspectiveTransform(src, dst);
        kernel_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        return true;
    }

    // Blocks until the next frame. Returns false if the camera delivered nothing.
    bool grab(BallMeasurement& m) {
        if (!cap_.read(frame_) || frame_.empty()) return false;
        m = BallMeasurement{};
        m.t = nowSeconds();

        cv::Point2f px;
        if (detect(px)) {
            std::vector<cv::Point2f> in{px}, out;
            cv::perspectiveTransform(in, out, H_);
            m.xMm  = out[0].x;
            m.yMm  = out[0].y;
            m.valid = std::hypot(m.xMm, m.yMm) <= cfg::kPlatformUsableRadiusMm;
        }
        return true;
    }

private:
    bool detect(cv::Point2f& centre) {
        cv::cvtColor(frame_, hsv_, cv::COLOR_BGR2HSV);
        cv::inRange(hsv_,
                    cv::Scalar(cfg::kHsvLow[0],  cfg::kHsvLow[1],  cfg::kHsvLow[2]),
                    cv::Scalar(cfg::kHsvHigh[0], cfg::kHsvHigh[1], cfg::kHsvHigh[2]),
                    mask_);
        cv::morphologyEx(mask_, mask_, cv::MORPH_OPEN, kernel_);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        int best = -1;
        double bestArea = 0.0;
        for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
            const double a = cv::contourArea(contours[i]);
            if (a > bestArea) { bestArea = a; best = i; }
        }
        if (best < 0 || bestArea < cfg::kMinBallAreaPx) return false;

        const cv::Moments mo = cv::moments(contours[best]);
        if (mo.m00 <= 0.0) return false;
        centre = {static_cast<float>(mo.m10 / mo.m00), static_cast<float>(mo.m01 / mo.m00)};
        return true;
    }

    cv::VideoCapture cap_;
    cv::Mat H_, kernel_, frame_, hsv_, mask_;    // reused buffers: no per-frame allocation
};
