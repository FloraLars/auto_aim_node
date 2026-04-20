//
// Created by floralord on 2026/2/25.
//
#include "serials/communicator.h"
#include <cstdint>
#include <cstring>
#include <cmath>
#include <dirent.h>
#include <cctype>
#include <iostream>
#include "utils/reader.h"
namespace serials {
     Communicator::Communicator() {}
    void Communicator::ReadSerialYaml(rclcpp::Node::SharedPtr node) {
         utils::Reader reader(node);
         this->serial_port=reader.GetSerialParams();
         RCLCPP_INFO(node->get_logger(),"Read Serial Params\n");
     }
     //打开串口
     bool Communicator::OpenSerial( ) {
         if (serial_.IsOpen()) {
             serial_.Close();
         }
         serial_.SetPort(serial_port);
         serial_.SetBaudRate(BAUD_RATE);
         serial_.Open();
         return serial_.IsOpen();
     }
    //计算角度函数
    float Communicator::CalculateAngle(float target_x , float target_y) const {
        float dx = target_x - kX;
        float dy = kY - target_y;
        float angle = atan2(dy, dx) * 180 / M_PI;
        if (angle < -180.0) angle += 360.0;
        if (angle > 180.0) angle -= 360.0;
        return angle;
    }
    //发送角度通讯函数
     void Communicator::SendAngle(float angle) {
         uint8_t cmd[5]={0x01};
         std::memcpy(&cmd[1], &angle, sizeof(angle));
         if (serial_.IsOpen()) {
             serial_.write(cmd,5);
         }
     }
    //发送开火信息函数
     void Communicator::SendFire() {
         uint8_t cmd = 0x02;
         if (serial_.IsOpen()) {
                 serial_.write(&cmd,1);
          }
     }
}
