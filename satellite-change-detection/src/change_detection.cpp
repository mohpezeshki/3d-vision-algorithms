/// wrritten by Mohammad Pezeshki

#include "change_detection.h"
#include "image_utils.h"

cv::Mat ChangeDetector::detect_change(const cv::Mat& before, const cv::Mat& after,
                       int open_kernel_size, int close_kernel_size) {
    cv::Mat before_clahe = ImageUtils::clahe_on_L(before);
    cv::Mat after_clahe = ImageUtils::clahe_on_L(after);

    cv::Mat before_gray = ImageUtils::to_gray(before_clahe);
    cv::Mat after_gray = ImageUtils::to_gray(after_clahe);

    cv::Mat diff;
    cv::absdiff(before_gray, after_gray, diff);
    diff = ImageUtils::gaussian_blur(diff, 5);

    cv::Mat binary_mask = ImageUtils::otsu_threshold(diff);
    binary_mask = ImageUtils::morph_open_close(binary_mask, open_kernel_size, close_kernel_size);
    return binary_mask;
}
