/// wrritten by Mohammad Pezeshki

#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

class FeatureMatcher {
public:
    struct MatchResult {
        std::vector<cv::KeyPoint> keypoints1, keypoints2;
        std::vector<cv::DMatch> good_matches;
        cv::Mat homography;
        bool ok = false;
    };

    static MatchResult orb_match_homography(
        const cv::Mat& I1c, 
        const cv::Mat& I2c, 
        int nfeatures, 
        float ratio, 
        double ransacReproj
    );

    
};
