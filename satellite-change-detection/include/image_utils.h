/// wrritten by Mohammad Pezeshki

#pragma once
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

class ImageUtils {
public:


    static cv::Mat imread_color(const std::string& path);
    static cv::Mat imread_gray(const std::string& path);
    static bool imwrite_u8(const std::string& path, const cv::Mat& img);

    static cv::Mat clahe_on_L(const cv::Mat& bgr, double clip=3.0, cv::Size 
        tile=cv::Size(8,8));
    static cv::Mat to_gray(const cv::Mat& bgr);
    static cv::Mat gaussian_blur(const cv::Mat& src, int ksize=5);
    static cv::Mat otsu_threshold(const cv::Mat& gray);
    static cv::Mat morph_open_close(const cv::Mat& bw, int open_ks=3, int close_ks=5);

    static std::vector<std::string> list_images(const std::string& dir);

    static bool same_size(const cv::Mat& a, const cv::Mat& b) { 
        return a.size() == b.size(); }


};

