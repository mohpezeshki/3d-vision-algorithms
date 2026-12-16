/// wrritten by Mohammad Pezeshki


#include "feature_matching.h"

FeatureMatcher::MatchResult FeatureMatcher::orb_match_homography(
    const cv::Mat &image1, const cv::Mat &image2,
    int num_features, float ratio_thresh, double ransac_reproj_thresh)
{
    MatchResult result;
    auto orb = cv::ORB::create(
        num_features, 1.2f, 8, 31, 0, 4, cv::ORB::HARRIS_SCORE, 31, 8);

    cv::Mat g1, g2;
    if (image1.channels() == 3)
        cv::cvtColor(image1, g1, cv::COLOR_BGR2GRAY);
    else
        g1 = image1;
    if (image2.channels() == 3)
        cv::cvtColor(image2, g2, cv::COLOR_BGR2GRAY);
    else
        g2 = image2;
    cv::Mat e1, e2;
    cv::Canny(g1, e1, 50, 150);
    cv::Canny(g2, e2, 50, 150);

    cv::Mat d1, d2;
    orb->detectAndCompute(g1, e1, result.keypoints1, d1);
    orb->detectAndCompute(g2, e2, result.keypoints2, d2);
    if (d1.empty() || d2.empty())
        return result;

    cv::BFMatcher bf(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> knn12, knn21;
    bf.knnMatch(d1, d2, knn12, 2);
    bf.knnMatch(d2, d1, knn21, 2);

    auto pass_ratio = [&](const std::vector<cv::DMatch> &v)
    {
        return v.size() >= 2 && v[0].distance < ratio_thresh * v[1].distance;
    };
    std::vector<cv::DMatch> filtered;
    filtered.reserve(knn12.size());
    for (size_t i = 0; i < knn12.size(); ++i)
    {
        if (!pass_ratio(knn12[i]))
            continue;
        const auto &best12 = knn12[i][0];
        const auto &back = knn21[best12.trainIdx];
        if (!pass_ratio(back))
            continue;
        if (back[0].trainIdx == best12.queryIdx)
        {
            filtered.push_back(best12);
        }
    }

    if (filtered.size() < 8)
        return result;

    std::vector<float> dists;
    dists.reserve(filtered.size());
    for (auto &m : filtered)
        dists.push_back(m.distance);
    std::nth_element(dists.begin(), dists.begin() + dists.size() / 2, dists.end());
    float med = dists[dists.size() / 2];
    const float trim_thr = med * 1.5f; 
    std::vector<cv::DMatch> tight;
    tight.reserve(filtered.size());
    for (auto &m : filtered)
        if (m.distance <= trim_thr)
            tight.push_back(m);
    if (tight.size() < 8)
        tight = filtered; 

    std::vector<cv::Point2f> p1;
    p1.reserve(tight.size());
    std::vector<cv::Point2f> p2;
    p2.reserve(tight.size());
    for (auto &m : tight)
    {
        p1.push_back(result.keypoints1[m.queryIdx].pt);
        p2.push_back(result.keypoints2[m.trainIdx].pt);
    }

    cv::Mat inlier_mask;
    cv::Mat H = cv::findHomography(p2, p1, cv::RANSAC, ransac_reproj_thresh, inlier_mask, 4000, 0.995);

    if (H.empty())
        return result;

    result.good_matches.clear();
    for (size_t i = 0; i < tight.size(); ++i)
    {
        if (inlier_mask.at<uchar>(static_cast<int>(i)))
        {
            result.good_matches.push_back(tight[i]);
        }
    }
    result.ok = (result.good_matches.size() >= 10);
    result.homography = H;
    return result;
}
