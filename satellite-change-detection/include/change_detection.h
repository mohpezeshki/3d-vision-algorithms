/// wrritten by Mohammad Pezeshki

#pragma once
#include <opencv2/opencv.hpp>

class ChangeDetector {
public:


    static cv::Mat detect_change(const cv::Mat& before, const cv::Mat& after,
                    int open_kernel_size=3, int close_kernel_size=5);


};