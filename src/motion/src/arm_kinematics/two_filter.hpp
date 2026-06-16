/*
Copyright 2026 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan/majiachen*** ============
=====================================================*/
#pragma once

class TwoFilter
{
private:
  float _dt;       // 采样周期，单位 s
  float _freq;     // 二阶系统频率，单位 Hz
  float _zeta;     // 阻尼比，无量纲
  float _max_vel;  // 最大关节角速度，单位 rad/s
  float _max_acc;  // 最大关节角加速度，单位 rad/s^2
  float _pos;      // 当前关节位置，单位 rad
  float _vel;      // 当前关节角速度，单位 rad/s
  bool _initialized;

public:
  TwoFilter(
    float dt = 0.001f, float freq = 1.0f, float zeta = 4.0f, float max_vel = 10.0f,
    float max_acc = 6.8f)
  : _dt(dt),
    _freq(freq),
    _zeta(zeta),
    _max_vel(max_vel),
    _max_acc(max_acc),
    _pos(0.0f),
    _vel(0.0f),
    _initialized(false)
  {
    if (_dt <= 0.0f) {
      _dt = 0.008f;
    }
    if (_freq <= 0.0f) {
      _freq = 2.0f;
    }
    if (_zeta <= 0.0f) {
      _zeta = 1.0f;
    }
    if (_max_vel <= 0.0f) {
      _max_vel = 1.0f;
    }
    if (_max_acc <= 0.0f) {
      _max_acc = 5.0f;
    }
  }

  void init(float current)  // current: 当前关节位置，单位 rad
  {
    _pos = current;
    _vel = 0.0f;
    _initialized = true;
  }

  float update(float target)  // target: 目标关节位置，单位 rad
  {
    if (!_initialized) {
      init(target);
      return _pos;
    }
    step(target);
    return _pos;
  }

  float update(float target, float current)  // target/current 单位均为 rad
  {
    if (!_initialized) {
      init(current);
    } else {
      _pos = current;
    }
    step(target);
    return _pos;
  }

  float get() const {return _pos;}

  float get_vel() const {return _vel;}

  void set_dt(float dt)
  {
    if (dt > 0.0f) {
      _dt = dt;
    }
  }

  void set_freq(float freq)
  {
    if (freq > 0.0f) {
      _freq = freq;
    }
  }

  void set_zeta(float zeta)
  {
    if (zeta > 0.0f) {
      _zeta = zeta;
    }
  }

  void set_max_vel(float max_vel)
  {
    if (max_vel > 0.0f) {
      _max_vel = max_vel;
    }
  }

  void set_max_acc(float max_acc)
  {
    if (max_acc > 0.0f) {
      _max_acc = max_acc;
    }
  }

private:
  void step(float target)
  {
    const float wn = 6.28318530718f * _freq;  // 自然角频率，wn = 2 * pi * f

    // 标准二阶跟踪模型：位置误差提供拉力，阻尼项抑制过冲。
    _vel += clamp_abs(wn * wn * (target - _pos) - 2.0f * _zeta * wn * _vel, _max_acc) * _dt;

    // 先限制速度，再用速度积分更新当前位置。
    _vel = clamp_abs(_vel, _max_vel);
    _pos += _vel * _dt;
  }

  float clamp_abs(float value, float limit)
  {
    if (value > limit) {
      return limit;
    }
    if (value < -limit) {
      return -limit;
    }
    return value;
  }
};
