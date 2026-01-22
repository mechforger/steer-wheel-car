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

    float set;
    float fdb;

    float out{};
    float Pout{};
    float Iout{};
    float Dout{};
    float Dbuf[3]{};  //微分项 0最新 1上一次 2上上次
    float error[3]{}; //误差项 0最新 1上一次 2上上次
};

class PID {
public:
    PID(PID_Config config) : cfg(config) {}

    void reset() {
    cfg.error[0] = cfg.error[1] = cfg.error[2] = 0.0f;
    cfg.Dbuf[0] = cfg.Dbuf[1] = cfg.Dbuf[2] = 0.0f;
    cfg.out = cfg.Pout = cfg.Iout = cfg.Dout = 0.0f;
    cfg.fdb = cfg.set = 0.0f;
    }

    float update(float target, float current) {
    cfg.error[2] = cfg.error[1];
    cfg.error[1] = cfg.error[0];
    cfg.set = target;
    cfg.fdb = current;
    cfg.error[0] = target - current;
    if(cfg.mode == PID_POSITION)
    {
        cfg.Pout = cfg.Kp * cfg.error[0];
        cfg.Iout += cfg.Ki * cfg.error[0];
        cfg.Dbuf[2] = cfg.Dbuf[1];
        cfg.Dbuf[1] = cfg.Dbuf[0];
        cfg.Dbuf[0] = (cfg.error[0] - cfg.error[1]);
        cfg.Dout = cfg.Kd * cfg.Dbuf[0];
        LimitMax(cfg.Iout, cfg.max_iout);
        cfg.out = cfg.Pout + cfg.Iout + cfg.Dout;
        LimitMax(cfg.out, cfg.max_out);
    }
    else if(cfg.mode == PID_DELTA)
    {
        cfg.Pout = cfg.Kp * (cfg.error[0] - cfg.error[1]);
        cfg.Iout = cfg.Ki * cfg.error[0];
        cfg.Dbuf[2] = cfg.Dbuf[1];
        cfg.Dbuf[1] = cfg.Dbuf[0];
        cfg.Dbuf[0] = (cfg.error[0] - 2.0f * cfg.error[1] + cfg.error[2]);
        cfg.Dout = cfg.Kd * cfg.Dbuf[0];
        cfg.out += cfg.Pout + cfg.Iout + cfg.Dout;
        LimitMax(cfg.out, cfg.max_out);
    }
    return cfg.out;
    }

private:
    PID_Config cfg;
 void LimitMax(float& input, float max) {
        if (input > max) {
            input = max;
        } else if (input < -max) {
            input = -max;
        }
    }
};
