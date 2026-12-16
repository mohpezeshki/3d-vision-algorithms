/// wrritten by Mohammad Pezeshki

#include "image_utils.h"
#include <filesystem>
#include <iostream>
#include <algorithm>


namespace fs = std::filesystem;

 cv::Mat ImageUtils::imread_color(const std::string &path)
{
    return cv::imread(path, cv::IMREAD_COLOR);
};
 cv::Mat ImageUtils::imread_gray(const std::string &path)
{
    return cv::imread(path, cv::IMREAD_GRAYSCALE);
};
 bool ImageUtils::imwrite_u8(const std::string &path, const cv::Mat &img)
{
    return cv::imwrite(path, img);
};

 cv::Mat ImageUtils::clahe_on_L(const cv::Mat &bgr, double clip, cv::Size tile)
{
    cv::Mat lab;
    cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
    std::vector<cv::Mat> ch(3);
    cv::split(lab, ch);
    auto clahe = cv::createCLAHE(clip, tile);
    clahe->apply(ch[0], ch[0]);
    cv::merge(ch, lab);
    cv::Mat out;
    cv::cvtColor(lab, out, cv::COLOR_Lab2BGR);
    return out;
};
 cv::Mat ImageUtils::to_gray(const cv::Mat &bgr)
{
    cv::Mat g;
    cv::cvtColor(bgr, g, cv::COLOR_BGR2GRAY);
    return g;
};
 cv::Mat ImageUtils::gaussian_blur(const cv::Mat &src, int ksize)
{
    cv::Mat out;
    cv::GaussianBlur(src, out, cv::Size(ksize, ksize), 0);
    return out;
};
 cv::Mat ImageUtils::otsu_threshold(const cv::Mat &gray)
{
    cv::Mat bw;
    cv::threshold(gray, bw, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    return bw;
};
 cv::Mat ImageUtils::morph_open_close(const cv::Mat &bw, int open_ks, int close_ks)
{
    cv::Mat out = bw.clone();
    if (open_ks > 0)
    {
        cv::Mat k = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(open_ks, open_ks));
        cv::morphologyEx(out, out, cv::MORPH_OPEN, k, {-1, -1}, 1);
    }
    if (close_ks > 0)
    {
        cv::Mat k = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(close_ks, close_ks));
        cv::morphologyEx(out, out, cv::MORPH_CLOSE, k, {-1, -1}, 1);
    }
    return out;
};

 std::vector<std::string> ImageUtils::list_images(const std::string &dir)
{
    std::vector<std::string> v;
    if (!fs::exists(dir))
        return v;
    for (auto &p : fs::directory_iterator(dir))
    {
        if (!p.is_regular_file())
            continue;
        auto ext = p.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".tif" || ext == ".tiff")
        {
            v.emplace_back(p.path().filename().string());
        }
    }
    std::sort(v.begin(), v.end());
    return v;
};
