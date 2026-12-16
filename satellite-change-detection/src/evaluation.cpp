/// wrritten by Mohammad Pezeshki

#include "evaluation.h"

Evaluation::Scores Evaluation::scoreComputation(const cv::Mat& pred_u8, const cv::Mat& gt_u8) {
    CV_Assert(pred_u8.size() == gt_u8.size());
    cv::Mat pred_mask = pred_u8 > 0, gt_mask = gt_u8 > 0;
    uint64_t true_positive = 0, false_positive = 0, false_negative = 0;

    for (int row = 0; row < pred_mask.rows; ++row) {
        const uint8_t* pred_ptr = pred_mask.ptr<uint8_t>(row);
        const uint8_t* gt_ptr = gt_mask.ptr<uint8_t>(row);
        for (int col = 0; col < pred_mask.cols; ++col) {
            if (pred_ptr[col]) {
                if (gt_ptr[col]) ++true_positive;
                else ++false_positive;
            } else {
                if (gt_ptr[col]) ++false_negative;
            }
        }
    }
    double iou = double(true_positive) / double(true_positive + false_positive + false_negative + 1e-8);
    double precision = double(true_positive) / double(true_positive + false_positive + 1e-8);
    double recall = double(true_positive) / double(true_positive + false_negative + 1e-8);
    double f1_score = 2.0 * precision * recall / (precision + recall + 1e-8);
    return {iou, precision, recall, f1_score};
}
