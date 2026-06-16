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
#include "check_timer.h"

static servo_node_t servos[SERVO_NUM];

static long get_time_ms(void);
static void timer_handler(union sigval arg);
static void check_servos(void);

const char* servo_name[4] = {
#ifdef WHEELLOONG
    "EYou_HP",
    "EYou_HR",
    "ZeroErr_WR",
    "Kinco_WL"
#endif

#ifdef BULTER
    "LS_HP",
    "LS_HR",
    "LS_WR",
    "LS_WL"
#endif
};

static long get_time_ms(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void timer_handler(union sigval arg) { check_servos(); }

static void check_servos(void)
{
  long now = get_time_ms();

  for (int i = 0; i < SERVO_NUM; i++) {
    if (servos[i].online && (now - servos[i].last_heartbeat > TIMEOUT_MS)) {
      servos[i].online = false;
      printf("Servo %s offline\n", servo_name[i]);
    }
  }
}

void servos_online_init(void)
{
  long now = get_time_ms();

  for (int i = 0; i < SERVO_NUM; i++) {
    servos[i].last_heartbeat = now;
    servos[i].online = false;
    servos[i].inited_ok = true;
    servos[i].enable_ok = true;
    servos[i].disable_ok = true;
  }

  servos[0].node_id = 0x04;
  servos[1].node_id = 0x03;
  servos[2].node_id = 0x01;
  servos[3].node_id = 0x02;
}

void servo_heartbeat_received(int node_id)
{
  for (int i = 0; i < SERVO_NUM; i++) {
    if (servos[i].node_id == node_id) {
      servos[i].last_heartbeat = get_time_ms();

      if (!servos[i].online) {
        servos[i].online = true;
        printf("Servo %d online\n", node_id);
      }
      return;
    }
  }
}

timer_t start_timer(void)
{
  timer_t timerid;
  struct sigevent sev;
  struct itimerspec its;

  memset(&sev, 0, sizeof(sev));
  sev.sigev_notify = SIGEV_THREAD;
  sev.sigev_notify_function = timer_handler;

  timer_create(CLOCK_MONOTONIC, &sev, &timerid);

  its.it_value.tv_sec = 0;
  its.it_value.tv_nsec = CHECK_PERIOD_MS * 1000000;

  its.it_interval.tv_sec = 0;
  its.it_interval.tv_nsec = CHECK_PERIOD_MS * 1000000;

  timer_settime(timerid, 0, &its, NULL);

  return timerid;
}

servo_node_t * get_servos(void) { return servos; }