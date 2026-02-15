#pragma once
#include <algorithm>
#include <cmath>
#include "stdint.h"

enum PidMode {
    PID_POSITION = 0,  // 位置式PID
    PID_DELTA          // 增量式PID
};
struct PID_Config {
    PidMode mode;

    float Kp;
    float Ki;
    float Kd;

    float max_out;
    float max_iout;




};

class PID {
public:
    PID(PID_Config config) : cfg(config) {}

    void reset() {
    error[0] = error[1] = error[2] = 0.0f;
    Dbuf[0] = Dbuf[1] = Dbuf[2] = 0.0f;
    out = Pout = Iout = Dout = 0.0f;
    fdb = set = 0.0f;
    }

    float update(float target, float current) {
    error[2] = error[1];
    error[1] = error[0];
    set = target;
    fdb = current;
    error[0] = target - current;
    if(cfg.mode == PID_POSITION)
    {
        Pout = cfg.Kp * error[0];
        Iout += cfg.Ki * error[0];
        Dbuf[2] = Dbuf[1];
        Dbuf[1] = Dbuf[0];
        Dbuf[0] = (error[0] - error[1]);
        Dout = cfg.Kd * Dbuf[0];
        LimitMax(Iout, cfg.max_iout);
        out = Pout + Iout + Dout;
        LimitMax(out, cfg.max_out);
    }
    else if(cfg.mode == PID_DELTA)
    {
        Pout = cfg.Kp * (error[0] - error[1]);
        Iout = cfg.Ki * error[0];
        Dbuf[2] = Dbuf[1];
        Dbuf[1] = Dbuf[0];
        Dbuf[0] = (error[0] - 2.0f * error[1] + error[2]);
        Dout = cfg.Kd * Dbuf[0];
        out += Pout + Iout + Dout;
        LimitMax(out, cfg.max_out);
    }
    return out;
    }

private:
    PID_Config cfg;
        float set;
    float fdb;
    float out;
    float Pout{};
    float Iout{};
    float Dout{};
    float Dbuf[3]{};  //微分项 0最新 1上一次 2上上次
    float error[3]{}; //误差项 0最新 1上一次 2上上次
 void LimitMax(float& input, float max) {
        if (input > max) {
            input = max;
        } else if (input < -max) {
            input = -max;
        }
    }
};
