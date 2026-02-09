#pragma once

#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <iostream>

class imageFilter {
private:
    cv::Mat kernel;

public:
    imageFilter() {
        kernel = cv::Mat::ones(5, 5, CV_8U);
    }

    void gray(const cv::Mat& in, cv::Mat& out) {
        cv::cvtColor(in, out, cv::COLOR_BGR2GRAY);
    }

    void blur(const cv::Mat& in, cv::Mat& out) {
        cv::medianBlur(in, out, 5);
    }

    void Threshold(const cv::Mat& in, cv::Mat& out, int low, int high) {
        cv::threshold(in, out, low, high, cv::THRESH_BINARY);
    }

    void closing(const cv::Mat& in, cv::Mat& out) {
        cv::morphologyEx(in, out, cv::MORPH_CLOSE, kernel);
    }

    void Canny(const cv::Mat& in, cv::Mat& out, int low, int high) {
        cv::Canny(in, out, low, high);
    }
};

class TrackBar {
public:
    int lowerC = 50, upperC = 150;
    int lowerT = 76, upperT = 130;

    int x1 = 111, y1 = 360;
    int x2 = 530, y2 = 360;
    int x3 = 425, y3 = 258;
    int x4 = 257, y4 = 258;

    Eigen::Matrix<int, 4, 2> get_roi() const {
        Eigen::Matrix<int, 4, 2> roi;
        roi << x1, y1,
               x2, y2,
               x3, y3,
               x4, y4;
        return roi;
    }
};


class ROI {
public:
    cv::Mat mask(const cv::Mat& image,
                 const Eigen::Matrix<int,4,2>& matrix) {

        cv::Mat mask = cv::Mat::zeros(image.size(), CV_8UC1);

        std::vector<cv::Point> poly = {
            {matrix(0,0), matrix(0,1)},
            {matrix(1,0), matrix(1,1)},
            {matrix(2,0), matrix(2,1)},
            {matrix(3,0), matrix(3,1)}
        };

        cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{poly}, 255);

        cv::Mat result;
        cv::bitwise_and(image, image, result, mask);
        return result;
    }

    void drawRoi(cv::Mat& image,
                 const Eigen::Matrix<int,4,2>& poly) {

        std::vector<cv::Point> pts = {
            {poly(0,0), poly(0,1)},
            {poly(1,0), poly(1,1)},
            {poly(2,0), poly(2,1)},
            {poly(3,0), poly(3,1)}
        };

        cv::polylines(image, pts, true, cv::Scalar(0,255,0), 2);
    }
};

class Lane_angle {
public:
    float compute(const cv::Mat& image,
                  const std::vector<cv::Vec4i>& lines) {

        if (lines.empty()) return 90.0f;

        int width = image.cols;
        int height = image.rows;

        std::vector<cv::Vec4i> left, right;

        for (auto& l : lines) {
            float dx = l[2] - l[0];
            float dy = l[3] - l[1];
            if (dx == 0) continue;

            float slope = dy / dx;
            if (std::abs(slope) < 0.5) continue;

            (slope < 0) ? left.push_back(l) : right.push_back(l);
        }

        if (left.empty() && right.empty()) return 90.0f;

        float lane_center_x = width / 2.0f;

        if (!left.empty() && !right.empty()) {
            float lx = (left[0][0] + left[0][2]) / 2.0f;
            float rx = (right[0][0] + right[0][2]) / 2.0f;
            lane_center_x = (lx + rx) / 2.0f;
        }

        float dx = lane_center_x - width / 2.0f;
        float dy = height * 0.5f;

        return std::atan2(dx, dy) * 180.0f / CV_PI + 90.0f;
    }
};



class serit {
private:
    imageFilter filter;
    TrackBar trackbar;
    ROI roi;
    Lane_angle lane_angle;

public:
    float process(const cv::Mat& frame,
                  cv::Mat& output,
                  cv::Mat& canny_out) {

        cv::Mat gray, blur, thresh, close;

        filter.gray(frame, gray);
        filter.blur(gray, blur);
        filter.Threshold(blur, thresh,
                         trackbar.lowerT,
                         trackbar.upperT);
        filter.closing(thresh, close);
        filter.Canny(close, canny_out,
                      trackbar.lowerC,
                      trackbar.upperC);

        output = frame.clone();

        auto roi_mat = trackbar.get_roi();
        cv::Mat roi_img = roi.mask(canny_out, roi_mat);
        roi.drawRoi(output, roi_mat);

        std::vector<cv::Vec4i> lines;
        cv::HoughLinesP(roi_img, lines, 1, CV_PI/180, 50, 30, 100);

        for (auto& l : lines) {
            cv::line(output,
                     {l[0], l[1]},
                     {l[2], l[3]},
                     {0,0,255}, 2);
        }

        return lane_angle.compute(frame, lines);
    }
};
