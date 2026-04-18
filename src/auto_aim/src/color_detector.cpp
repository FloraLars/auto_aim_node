//
// Created by floralord on 2026/4/10.
//
#include "auto_aim/color_detector.h"
namespace auto_aim {
    //找自己颜色
    ColorType ColorDetector::DetectSelfColor(const cv::Mat& image) {
        int w=image.cols;
        int h=image.rows;
        cv::Rect rect(w/2-15,h-20,30,20);
        cv::Mat hsv;
        //转化图像判断
        cv::cvtColor(image, hsv, cv::COLOR_RGB2HSV);
        cv::Mat blue_mask,red_mask,mask1,mask2;
        //找蓝色
        cv::inRange(hsv, cv::Scalar(90,100,100),cv::Scalar(124,255,255),blue_mask);
        //找红色
        cv::inRange(hsv, cv::Scalar(0,120,70),cv::Scalar(10,255,255),mask1);
        cv::inRange(hsv, cv::Scalar(160,120,70),cv::Scalar(180,255,255),mask2);
        cv::bitwise_or(mask1, mask2, red_mask);
        //把找到的红蓝图转化成像素个数
        int blue = cv::countNonZero(blue_mask);
        int red = cv::countNonZero(red_mask);
        //比较得出自己的颜色
        return (blue > red) ? ColorType::kBlue : ColorType::kRed;
    }
}
