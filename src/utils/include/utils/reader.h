//
// Created by floralord on 2026/4/10.
//

#ifndef HOMEWORK2026_READER_H
#define HOMEWORK2026_READER_H
#include <rclcpp/rclcpp.hpp>
namespace utils {
    //构造数据结构体
    struct KalmanParams{
        double Q1,Q2,Q3,Q4;
        double R1,R2;
        double P1,P2,P3,P4;
    };
    class Reader {
    public:
        //
        Reader()=default;
        //读参数
        Reader(rclcpp::Node::SharedPtr node);
        //获取参数函数
        KalmanParams GetKalmanParams()const;
        //获取串口
        std::string GetSerialParams();

        //从yaml中读取参数数值
        void ReadKalmanParams(rclcpp::Node::SharedPtr node);

    private:
        //用于存储参数的结构体
        KalmanParams param_;
        //串口
        std::string serial_port;
        //声明所有参数
        void DeclareKalmanParams(rclcpp::Node::SharedPtr node);
        // //从yaml中读取参数数值
        // void ReadKalmanParams(rclcpp::Node::SharedPtr node);
        //声明串口
        void DeclareSerialParams(rclcpp::Node::SharedPtr node);
        //从yaml中读取串口
        void ReadSerialParams(rclcpp::Node::SharedPtr node);
    };
}
#endif //HOMEWORK2026_READER_H
