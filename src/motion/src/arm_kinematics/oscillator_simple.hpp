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

#include <stdio.h>

class SimpleOscillator
{
private:
  float current;  // 内部输出值
  int direction;  // 1: 增加, -1: 减少

public:
  SimpleOscillator()
  : current(0.0), direction(1) {}

  // 安全版：只有 cur 到达边界才换向，输出值永远不会超限
  float get(float cur, float start, float max_offset, float min_offset, float d)
  {
    float min_val = start - min_offset;
    float max_val = start + max_offset;

    if (d < 0.0001f) {
      d = 0.0001f;
    }

    // ==============================================
    // 核心：根据实际位置 cur 换向
    // ==============================================
    if (direction == 1) {
      if (cur >= max_val) {
        direction = -1;
        printf("到达上限，开始向下\n");
      }
    } else {
      if (cur <= min_val) {
        direction = 1;
        printf("到达下限，开始向上\n");
      }
    }

    // ==============================================
    // 关键修复：计算下一步，但绝对不超出边界
    // ==============================================
    float next = current + direction * d;

    // 强制钳位，不会超限
    if (next > max_val) {
      next = max_val;
    }
    if (next < min_val) {
      next = min_val;
    }

    current = next;

    // 返回安全的输出值
    return current;
  }

  void reset()
  {
    current = 0.0;
    direction = 1;
  }
};
