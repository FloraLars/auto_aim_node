//
// Created by floralord on 2026/4/10.
//

#ifndef HOMEWORK2026_LOGGER_H
#define HOMEWORK2026_LOGGER_H
#include <string>
#include <opencv2/core/persistence.hpp>

namespace utils {
    class Logger{
        public:
        //开文件
        bool Init(const char* filename = "aim_node.txt");
        //写入数据
        void Write(float t,float obs_x,float obs_y,float k_x,float k_y,float future_x,float future_y,float angle);
        //关文件
        void Close();
    };
}
#endif //HOMEWORK2026_LOGGER_H
