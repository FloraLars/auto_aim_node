//
// Created by floralord on 2026/2/26.
//

#ifndef ROS2_WORKPLACE2_AIM_NODE_H
#define ROS2_WORKPLACE2_AIM_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "cv_bridge/cv_bridge.h"
#include "auto_aim/target_detector.h"
#include "auto_aim/kalman.h"
#include "serials/communicator.h"
#include <std_msgs/msg/float32_multi_array.hpp>
#include "utils/logger.h"
#include <string>
#include "utils/reader.h"

namespace auto_aim {
    class AimNode : public rclcpp::Node {
        public:
        AimNode();
        //初始化kalman
        void Init();
        //析构函数
        ~AimNode()override;
        private:
        //图像数据回调
        void ImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
        //图像订阅
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
        //发布状态量
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_;
        //目标检测模块
        TargetDetector aim_detector_;
        //颜色检测模块
        ColorDetector color_detector_;
        //卡尔曼滤波模块
        Kalman kalman_;
        //通信模块
        serials::Communicator communicator_;
        //日志系统模块
        utils::Logger logger_;
        //参数读取模块
        utils::Reader reader_;
        //判断是否在终端改参了
        bool param_updated;
        //自身颜色初始化为未知
        ColorType self_color_ = ColorType::kUnknown;
        //是否检测到目标
        bool has_target_ = false;
        //上一次时间
        rclcpp::Time last_time_;
    };
}
#endif //ROS2_WORKPLACE2_AIM_NODE_H