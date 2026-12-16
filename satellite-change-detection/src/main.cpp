/// wrritten by Mohammad Pezeshki



#include <opencv2/opencv.hpp>
#include <filesystem>
#include <iostream>
#include <numeric>
#include <vector>
#include "image_utils.h"
#include "change_detection.h"
#include "evaluation.h"
#include "feature_matching.h"


namespace fs = std::filesystem;

struct ImagePair
{
    fs::path before, after, gt;
    std::string stem;
};

static std::vector<ImagePair> initialize(const fs::path &dataset_root)
{
    fs::path A = dataset_root / "A";
    fs::path B = dataset_root / "B";
    fs::path L = dataset_root / "label";

    std::vector<ImagePair> res;
    auto image_list = ImageUtils::list_images(A.string());
    for (auto &name : image_list)
    {
        fs::path before = A / name, after = B / name, gt = L / name;
        if (fs::exists(after) && fs::exists(gt))
            res.push_back({before, after, gt, fs::path(name).stem().string()});
    }
    return res;
}
int main(int argc, char **argv)
{
    std::string dataset_root = "../data/LEVIR/test";
    fs::path output_dir = "../output";
    fs::create_directories(output_dir);

    std::vector<ImagePair> items;
    items = initialize(dataset_root);

    std::vector<double> IoUs, Ps, Rs, F1s;

    for (const auto &it : items)
    {
        cv::Mat befor_mat = ImageUtils::imread_color(it.before.string());
        cv::Mat after_mat = ImageUtils::imread_color(it.after.string());
        cv::Mat gt_mat = ImageUtils::imread_gray(it.gt.string());

        auto make_scaled = [](const cv::Mat &img, int max_side, double &scale)
        {
            int h = img.rows, w = img.cols;
            double s = 1.0;
            if (std::max(h, w) > max_side)
                s = double(max_side) / double(std::max(h, w));
            cv::Mat out;
            if (s < 1.0)
                cv::resize(img, out, cv::Size(int(w * s), int(h * s)), 0, 0, cv::INTER_AREA);
            else
                out = img;
            scale = s;
            return out;
        };

        cv::Mat before_for_kp = ImageUtils::to_gray(ImageUtils::clahe_on_L(befor_mat));
        cv::Mat after_for_kp = ImageUtils::to_gray(ImageUtils::clahe_on_L(after_mat));

        double sb = 1.0, sa = 1.0;
        cv::Mat b_scaled = make_scaled(before_for_kp, 1024, sb);
        cv::Mat a_scaled = make_scaled(after_for_kp, 1024, sa);

        auto reg_scaled = FeatureMatcher::orb_match_homography(
            b_scaled, a_scaled,
            4000,
            0.72f,
            3.0);



        //Registration Block
        cv::Mat after_reg;
        if (reg_scaled.ok)
        {
            cv::Mat S_b = (cv::Mat_<double>(3, 3) << 1.0 / sb, 0, 0, 0, 1.0 / sb, 0, 0, 0, 1);
            cv::Mat S_a = (cv::Mat_<double>(3, 3) << sa, 0, 0, 0, sa, 0, 0, 0, 1);
            cv::Mat H_full = S_b * reg_scaled.homography * S_a;

            cv::warpPerspective(after_mat, after_reg, H_full, befor_mat.size(),
                                cv::INTER_LINEAR, cv::BORDER_REPLICATE);

            if (reg_scaled.good_matches.size() < 25)
            {
                std::vector<cv::Point2f> p1, p2;
                p1.reserve(reg_scaled.good_matches.size());
                p2.reserve(reg_scaled.good_matches.size());
                for (const auto &m : reg_scaled.good_matches)
                {
                    p1.push_back(reg_scaled.keypoints1[m.queryIdx].pt);
                    p2.push_back(reg_scaled.keypoints2[m.trainIdx].pt);
                }
                cv::Mat inliers;
                cv::Mat A2x3 = cv::estimateAffine2D(p2, p1, inliers, cv::RANSAC, 3.0, 2000, 0.995, 10);
                if (!A2x3.empty())
                {
                    cv::Mat A = cv::Mat::eye(3, 3, CV_64F);
                    A2x3.copyTo(A(cv::Rect(0, 0, 3, 2))); 
                    cv::Mat A_full = (S_b * A * S_a);
                    cv::warpPerspective(after_mat, after_reg, A_full, befor_mat.size(),
                                        cv::INTER_LINEAR, cv::BORDER_REPLICATE);
                }
            }
        }
        else
        {
            after_reg = after_mat;
        }
    
        cv::Mat pred = ChangeDetector::detect_change(befor_mat, after_reg, 3, 5);
        ImageUtils::imwrite_u8((output_dir / (it.stem + "_pred.png")).string(), pred);

        cv::Mat overlay = befor_mat.clone();
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(pred, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::drawContours(overlay, contours, -1, cv::Scalar(0, 0, 255), 2);
        ImageUtils::imwrite_u8((output_dir / (it.stem + "_overlay.png")).string(), overlay);

        auto S = Evaluation::scoreComputation(pred, gt_mat);
        IoUs.push_back(S.iou);
        Ps.push_back(S.precision);
        Rs.push_back(S.recall);
        F1s.push_back(S.f1_score);
    }

    auto mean = [](const std::vector<double> &v)
    {
        return v.empty() ? 0.0 : std::accumulate(v.begin(), v.end(), 0.0) / double(v.size());
    };
    std::cout << "Processed " << items.size() << " pairs.\n";
    std::cout << "IoU: " << mean(IoUs) << "  Precision: " << mean(Ps)
                << "  Recall: " << mean(Rs) << "  F1_score: " << mean(F1s) << "\n";
    std::cout << "Outputs -> " << output_dir << "\n";


        return 0;
}
