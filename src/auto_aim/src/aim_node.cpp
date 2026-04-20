//
// Created by floralord on 2026/2/26.
//
#include "auto_aim/aim_node.h"
#include <cmath>
#include <unistd.h>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include "utils/reader.h"
#include "auto_aim/kalman.h"

namespace auto_aim {
    void DrawVisual(cv::Mat &img, float obs_x, float obs_y, float k_x, float k_y, float x_future, float y_future) {
        const float TURRET_X = 576.0;
        const float TURRET_Y = 610.0;
        //观测点（红）
        cv::circle(img, cv::Point(static_cast<int>(obs_x), static_cast<int>(obs_y)), 5, cv::Scalar(0, 0, 255), -1);
        //卡尔曼点（绿）
        cv::circle(img, cv::Point(static_cast<int>(k_x), static_cast<int>(k_y)), 6, cv::Scalar(0, 255, 0), -1);
        //预测点（蓝）
        cv::circle(img, cv::Point(static_cast<int>(x_future), static_cast<int>(y_future)), 7, cv::Scalar(255, 0, 0),
                   -1);
        //瞄准线（黄）
        cv::line(img, cv::Point(static_cast<int>(TURRET_X), static_cast<int>(TURRET_Y)),
                 cv::Point(static_cast<int>(x_future), static_cast<int>(y_future)), cv::Scalar(0, 255, 255), 2);
    }
    AimNode::AimNode() : Node("aim_node")
    {
        //时间定为当时
        last_time_=this->get_clock()->now();
        //接受改参请求
        add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&)->rcl_interfaces::msg::SetParametersResult {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            param_updated = true;
            return result;
        });
        //日志初始化
        logger_.Init();
        //订阅图像话题
        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", 10,
            std::bind(&AimNode::ImageCallback, this, std::placeholders::_1));
        pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/kalman", 10);
    }
    //初始化kalman参数
    void AimNode::Init() {
        //开串口
        communicator_.ReadSerialYaml(shared_from_this());
        communicator_.OpenSerial();
        kalman_.ReadKalmanYaml(shared_from_this());
    }
    void AimNode::ImageCallback(
        const sensor_msgs::msg::Image::SharedPtr msg) {
        //判断是否改参，改参则改卡尔曼
        if (param_updated) {
            reader_.ReadKalmanParams(this->shared_from_this());
            utils::KalmanParams new_params=reader_.GetKalmanParams();
            kalman_.SetParameters(new_params);
            param_updated = false;
        }
        //算时差
        auto current_time = this->get_clock()->now();
        float dt = (current_time - last_time_).seconds();
        last_time_ = current_time;
        //把ROS图像转化为OpenCV并把可视化调为RGB
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat img_bgr = cv_ptr->image;
        cv::Mat img;
        cv::cvtColor(img_bgr, img, cv::COLOR_RGB2BGR);
        //判断己方颜色
        if (self_color_ == ColorType::kUnknown) {
            self_color_ = color_detector_.DetectSelfColor(img);
        }
        //找敌方目标
        auto enemies = aim_detector_.DetectTargets(img, self_color_);
        auto target = aim_detector_.GetTarget(enemies);
        //若目标有效进入卡尔曼滤波
        if (target.is_valid) {
            float x, y, vx, a;
            if (!has_target_) {
                kalman_.Init(target.center_x, target.center_y);
                has_target_ = true;
                x = target.center_x;
                y = target.center_y;
                vx = 0;
                a = 0;
            } else {
                kalman_.Predict(dt);
                kalman_.Update(target.center_x, target.center_y);
                x = kalman_.GetX();
                y = kalman_.GetY();
                vx = kalman_.GetVx();
                a = kalman_.GetAx();
            }
            //发布状态量
            std_msgs::msg::Float32MultiArray msg_;
            msg_.data.clear();
            msg_.data.push_back(static_cast<float>(x));
            msg_.data.push_back(static_cast<float>(y));
            msg_.data.push_back(static_cast<float>(vx));
            pub_->publish(msg_);
            //子弹600像素/秒，炮台中心（576,610）
            const float BULLET_SPEED = 600.0;
            const float TURRET_X = 576.0;
            const float TURRET_Y = 610.0;
            //算目标和炮台距离
            float dx = x - TURRET_X;
            float dy = TURRET_Y - y;
            float dist = sqrt(dx * dx + dy * dy);
            //算子弹飞行时间
            float t_flight = dist / BULLET_SPEED;
            //预测位置
            float x_future = x + t_flight * vx + 1/2 *a * t_flight * t_flight;
            float y_future = y;
            //调用可视化
            DrawVisual(img_bgr, target.center_x, target.center_y, x, y, x_future, y_future);
            //算角度
            float angle = communicator_.CalculateAngle(x_future, y_future);
            //写入日志系统
            logger_.Write(dt,target.center_x,target.center_y,x,y,x_future,y_future,angle);
            //发角度数据
            communicator_.SendAngle(angle);
            //连开三次
            for (int i = 0; i < 2; i++) {
                communicator_.SendFire();
                usleep(10000);
            }
        } else {
            kalman_.Predict(dt);
            has_target_ = false;
        }
        //显示可视化
        cv::imshow("Aimshow", img_bgr);
        cv::waitKey(1);
    }
    //关闭日志系统
    AimNode::~AimNode() {
        logger_.Close();
    }
}

using namespace auto_aim;

int main(int argc, char **argv) {
    //初始化ROS2运行环境
    rclcpp::init(argc, argv);
    //实例化节点
    auto node = std::make_shared<AimNode>();
    //
    node->Init();
    //启动节点事件循环，等回调
    rclcpp::spin(node);
    //关闭ROS2环境，释放资源
    rclcpp::shutdown();
    //退出
    return 0;
}
