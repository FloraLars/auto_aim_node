//
// Created by floralord on 2026/4/10.
//
#include "utils/reader.h"
#include <rclcpp/rclcpp.hpp>

namespace utils {
    //内部函数1：声明参数
    void Reader::DeclareKalmanParams(rclcpp::Node::SharedPtr node) {
        if (!node->has_parameter("kalman.Q1")) {
            node->declare_parameter("kalman.Q1",0.3);
            node->declare_parameter("kalman.Q2",0.3);
            node->declare_parameter("kalman.Q3",8.0);
            node->declare_parameter("kalman.Q4",0.5);
            node->declare_parameter("kalman.R1",1.2);
            node->declare_parameter("kalman.R2",1.2);
            node->declare_parameter("kalman.P1",1.0);
            node->declare_parameter("kalman.P2",10.0);
            node->declare_parameter("kalman.P3",1.0);
            node->declare_parameter("kalman.P4",0.1);
        }
    }
    //内部函数2：读取数值，赋给结构体
    void Reader::ReadKalmanParams(rclcpp::Node::SharedPtr node) {
        param_.Q1=node->get_parameter("kalman.Q1").as_double();
        param_.Q2=node->get_parameter("kalman.Q2").as_double();
        param_.Q3=node->get_parameter("kalman.Q3").as_double();
        param_.Q4=node->get_parameter("kalman.Q4").as_double();
        param_.R1=node->get_parameter("kalman.R1").as_double();
        param_.R2=node->get_parameter("kalman.R2").as_double();
        param_.P1=node->get_parameter("kalman.P1").as_double();
        param_.P2=node->get_parameter("kalman.P2").as_double();
        param_.P3=node->get_parameter("kalman.P3").as_double();
        param_.P4=node->get_parameter("kalman.P4").as_double();
    }
    //内部函数3：声明串口
    void Reader::DeclareSerialParams(rclcpp::Node::SharedPtr node) {
        if (!node->has_parameter("serial_port")) {
            node->declare_parameter("serial_port","/dev/ttyUSB0");
        }
    }
    //内部函数4：获取串口
    void Reader::ReadSerialParams(rclcpp::Node::SharedPtr node) {
        serial_port = node->get_parameter("serial_port").as_string();
    }
    //读到所有参数
    Reader::Reader(rclcpp::Node::SharedPtr node) {
        DeclareKalmanParams(node);
        ReadKalmanParams(node);
        DeclareSerialParams(node);
        ReadSerialParams(node);
    }
    //将读到的数值传回去
    KalmanParams Reader::GetKalmanParams() const {
        return param_;
    }
    std::string Reader::GetSerialParams() {
        return serial_port;
    }
}
