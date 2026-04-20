//
// Created by floralord on 2026/2/25.
//
#include "auto_aim/kalman.h"
#include <iosfwd>
#include <fstream>
#include <iostream>
#include <string>
#include <asm-generic/errno.h>
#include "utils/reader.h"

namespace auto_aim {
    Kalman::Kalman() {
        //状态转移矩阵初始化为单位矩阵
        F_.setIdentity();
        //观测矩阵初始化为零矩阵
        H_.setZero();
        //协方差矩阵初始化为单位矩阵
        P_.setIdentity();
        //过程噪声协方差矩阵初始化为单位矩阵
        Q_.setIdentity();
        //观测噪声协方差矩阵初始化为单位矩阵
        R_.setIdentity();
    }
    //从yaml中读取参数
    void Kalman::ReadKalmanYaml(rclcpp::Node::SharedPtr node) {
        utils::Reader reader(node);
        this->params_=reader.GetKalmanParams();
        RCLCPP_INFO(node->get_logger(),"Read Kalman Params\n");
    }
    //初始化
    void Kalman::Init(float x_init, float y_init) {
       X_<<x_init,y_init,0,0;
        //观测矩阵只观测x,y
        H_<<1,0,0,0,
            0,1,0,0;
        Q_<<params_.Q1,0,0,0,
            0,params_.Q2,0,0,
            0,0,params_.Q3,0,
            0,0,0,params_.Q4;
        R_<<params_.R1,0,
            0,params_.R2;
        P_<<params_.P1,0,0,0,
            0,params_.P2,0,0,
            0,0,params_.P3,0,
            0,0,0,params_.P4;
    }
    void Kalman::Predict(float dt) {
        //赋值状态转移矩阵
        F_<<1,0,dt,0.5*dt*dt,
            0,1,0,0,
            0,0,1,dt,
            0,0,0,1;
        X_ = F_*X_;
        //预测更新P矩阵
        P_=F_*P_*F_.transpose()+Q_;
        x_=X_(0);
        y_=X_(1);
        vx_=X_(2);
        ax_=X_(3);
    }
    void Kalman::Update(float obs_x, float obs_y) {
        Eigen::Vector2f Z;
        Z<<obs_x,obs_y;
        Eigen::Vector2f y=Z-H_*X_;
        //计算残差协方差
        Eigen::Matrix2f S = H_*P_*H_.transpose()+R_;
        //计算卡尔曼增益
        Eigen::Matrix<float,4,2>K=P_*H_.transpose()*S.inverse();
        X_=X_+K*y;
        //更新P
        Eigen::Matrix4f I = Eigen::Matrix4f::Identity();
        P_=(I-K*H_)*P_;
        x_=X_(0);
        y_=X_(1);
        vx_=X_(2);
        ax_=X_(3);
    }
    //取值函数
    float Kalman::GetX() const {return x_;}
    float Kalman::GetY() const {return y_;}
    float Kalman::GetVx() const {return vx_;}
    float Kalman::GetAx() const {return ax_;}
    //终端改参后改卡尔曼
    void Kalman::SetParameters(utils::KalmanParams new_params) {
        params_=new_params;
        Q_<<params_.Q1,0,0,0,
           0,params_.Q2,0,0,
           0,0,params_.Q3,0,
           0,0,0,params_.Q4;
        R_<<params_.R1,0,
            0,params_.R2;
        P_<<params_.P1,0,0,0,
            0,params_.P2,0,0,
            0,0,params_.P3,0,
            0,0,0,params_.P4;

    }



}
