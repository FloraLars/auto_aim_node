//
// Created by floralord on 2026/4/10.
//

#ifndef HOMEWORK2026_COLOR_DETECTOR_H
#define HOMEWORK2026_COLOR_DETECTOR_H
#include <opencv2/opencv.hpp>
namespace auto_aim {
    //枚举颜色
    enum class ColorType{
        kRed=0,
        kBlue=1,
        kUnknown=-1
    };
    class ColorDetector {
    public:
        //先识别自己颜色
        ColorType DetectSelfColor(const cv::Mat& image);
    };
}
#endif //HOMEWORK2026_COLOR_DETECTOR_H
