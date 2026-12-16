/// wrritten by Mohammad Pezeshki

#pragma once
#include <opencv2/opencv.hpp>
#include <cstdint>

class Evaluation
{
    
    struct Scores
    {
        double iou = 0, precision = 0, recall = 0, f1_score = 0;
    };


public:

    static Scores scoreComputation(const cv::Mat &pred_u8, const cv::Mat &gt_u8);
};