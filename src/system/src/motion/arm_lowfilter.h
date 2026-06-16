#pragma once
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <cmath>

// 滤波器参数配置结构体
struct FilterParams {
    unsigned char m_change = 1;       // 变惯量开关
    double acc_lim = 0.667;           // 加速度限制(rad/s²)
    double vel_lim = 0.167;            // 速度限制(rad/s)
    double deltat = 0.008;            // 控制周期(s)
    double m_lim = 1.0;               // 最小惯量限制
    double k_value = 500.0;           // 刚度系数
    double km = 1.0;                  // 变惯量增益
};

class LowFilter
{
private:
    double _tar;
    double theta_out;
    double acc_lim;
    double vel_lim;
    double vel = 0;
    double acc = 0;
    double deltat;
    double m_lim;
    double k;
    double m;
    double km;
    unsigned char m_change;
    double b;

public:
    // 默认构造函数
    LowFilter() = default;
    
    // 参数化构造函数
    LowFilter(const FilterParams& params)
        : acc_lim(params.acc_lim),
          vel_lim(params.vel_lim),
          deltat(params.deltat),
          m_lim(params.m_lim),
          k(params.k_value),
          km(params.km),
          m_change(params.m_change),
          m(m_lim),
          b(2 * 1.01 * sqrt(k * m))
    {
    }

    ~LowFilter() {}
    
    // 初始化滤波器状态
    double init(double tar)
    {
        _tar = tar;
        theta_out = _tar;
        return theta_out;
    }

    // 更新当前角度值
    void update(double tar)
    {
        _tar = tar;
    }

    // 执行滤波计算
    double get()
    {
        double delt_theta = theta_out - _tar;
        
        if (m_change == 1)
        {
            m = abs(km * delt_theta);
            if (m < m_lim)
                m = m_lim;
            b = 2 * 1.01 * sqrt(k * m);
        }

        acc = (-k * delt_theta - b * vel) / m;
        if (acc > acc_lim)
            acc = acc_lim;
        else if (acc < -acc_lim)
            acc = -acc_lim;

        vel = vel + acc * deltat;
        if (vel > vel_lim)
            vel = vel_lim;
        else if (vel < -vel_lim)
            vel = -vel_lim;
            
        theta_out = theta_out + vel * deltat + 0.5 * acc * deltat * deltat;
        return theta_out;
    }
};


inline void createArmFilters(LowFilter arm_filters[7], const FilterParams params[7]) {
    for (int i = 0; i < 7; ++i) {
        arm_filters[i] = LowFilter(params[i]);
    }
}