#ifndef _POLAR_CHANNEL_H
#define _POLAR_CHANNEL_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <cmath>
#include <algorithm>

const double EPSILON = 1e-8;
const double DOP_PERCENTILE = 95.0;

// Match the implementations in PolarChannel.cpp
double _calculatePercentile(const cv::Mat& mat, double percentile);
cv::Mat _raw_chnl_to_gray(const std::vector<cv::Mat>& img_xx);
std::vector<cv::Mat> raw2polar(const cv::Mat& img_raw);
cv::Mat raw2vis(const cv::Mat& img_raw);

#endif // _POLAR_CHANNEL_H
