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

#include "imu_task.hpp"

#include <iostream>

namespace Task
{
class IMUTaskClass::impClass
{
public:
  impClass();
  ~impClass();
  void init(float dt_);
  void work();
  float dt;
};

IMUTaskClass::impClass::impClass() {}

IMUTaskClass::impClass::~impClass() {}

void IMUTaskClass::impClass::init(float dt_) {this->dt = dt_;}

void IMUTaskClass::impClass::work() {}

IMUTaskClass::IMUTaskClass()
: imp(*new impClass()), dc(Data::dataCenterClass::instance())
{
  p_parsed_data = imu_get_data();
}

IMUTaskClass::~IMUTaskClass() {delete &imp;}

void IMUTaskClass::init(const string & name, float dt, int argc, char * argv[])
{
  (void)argc;
  (void)argv;
  taskName = name;
  this->dt = dt;
  imp.init(dt);

  struct sched_param task_param;
  task_param.sched_priority = 80;
  sched_setscheduler(0, SCHED_FIFO, &task_param);

  imu_init();
}

bool IMUTaskClass::step()
{
  imu_process();
  dc.shmImu.get(&dc.imu);
  dc.imu.acc[0] = p_parsed_data->ax;
  dc.imu.acc[1] = p_parsed_data->ay;
  dc.imu.acc[2] = p_parsed_data->az;

  dc.imu.gyr[0] = p_parsed_data->gx;
  dc.imu.gyr[1] = p_parsed_data->gy;
  dc.imu.gyr[2] = p_parsed_data->gz;

  dc.imu.rpy[0] = p_parsed_data->roll;
  dc.imu.rpy[1] = p_parsed_data->pitch;
  dc.imu.rpy[2] = p_parsed_data->yaw;
  dc.shmImu.set(&dc.imu);

  return running;
}

bool IMUTaskClass::is_running() {return running;}
}  // namespace Task
