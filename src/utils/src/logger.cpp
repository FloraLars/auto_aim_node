//
// Created by floralord on 2026/4/10.
//
#include<utils/logger.h>
#include <fstream>
std::ofstream logfile_;
namespace utils {
    //打开文件，写入表头
    bool Logger::Init(const char* filename) {
        logfile_.open(filename, std::ios::out);
        logfile_ << "t obs_x obs_y k_x k_y x_future y_future angle" << std::endl;
        return logfile_.is_open();
    }
    //写入数据
    void Logger::Write(float t,float obs_x,float obs_y,float k_x,float k_y,float future_x,float future_y,float angle) {
        if (logfile_.is_open()) {
            logfile_ <<t<<" "<<obs_x<<" "<<obs_y<<" "<<k_x<<" "<<k_y<<" "<<future_x<<" "<<future_y<<" "<<angle<<"\n";
        }
    }
    //关闭文件
    void Logger::Close() {
        if (logfile_.is_open()) {
            logfile_.close();
        }
    }
}
