/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人（上海）有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan*** ============
=====================================================*/

#ifndef DRIVER__SERVO__CHECK_TIMER_H_
#define DRIVER__SERVO__CHECK_TIMER_H_
#ifdef __cplusplus
extern "C" {
#endif

#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <stdint.h>

#define SERVO_NUM 4
#define TIMEOUT_MS 2000
#define CHECK_PERIOD_MS 500

typedef struct
{
  int node_id;
  long last_heartbeat;
  bool online;
  bool enabled;
  bool enable_ok;
  bool disable_ok;
  bool inited_ok;
  unsigned short error_code;
} servo_node_t;

void servos_online_init(void);
void servo_heartbeat_received(int node_id);
timer_t start_timer(void);
servo_node_t * get_servos(void);

#ifdef __cplusplus
}
#endif

#endif  // DRIVER__SERVO__MOTORS_H_