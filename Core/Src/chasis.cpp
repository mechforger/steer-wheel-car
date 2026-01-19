#include "chasis.hpp"
#include "pid.hpp"
#include <cstdint>

Chassis chassis(0.56f, 0.56f,
                PID_Config{
                    PID_POSITION, 10.0f, 
                    0.5f,                
                    0.0f,                
                    16384.0f, // [重点] 输出限幅：对应C620的最大接收值
                    5000.0f   // 积分限幅
                },            // drive speed PID
                PID_Config{PID_POSITION, 20.0f, 0.0f, 0.0f, 500.0f,
                           0.0f}, // steer angle PID
                PID_Config{PID_POSITION, 10.0f, 0.1f, 0.0f, 25000.0f, 10000.0f}
                // steer speed PID
);
