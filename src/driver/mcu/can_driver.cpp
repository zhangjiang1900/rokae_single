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

#include "can_driver.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

bool CanDriver::init(const std::string & ifname)
{
  ifname_ = ifname;
  return open_socket();
}

bool CanDriver::open_socket()
{
  fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    return false;
  }

  struct ifreq ifr;
  snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", "can1");

  if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    return false;
  }

  struct sockaddr_can addr
  {
  };
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    return false;
  }

  // 设置CAN收发非阻塞
  fcntl(fd_, F_SETFL, O_NONBLOCK);

  connected_ = true;
  return true;
}

void CanDriver::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    connected_ = false;
    fd_ = -1;
  }
}

bool CanDriver::send(uint32_t id, const uint8_t * data, uint8_t len)
{
  if (!connected_) {
    return false;
  }

  struct can_frame frame
  {
  };
  frame.can_id = id;
  frame.can_dlc = len;
  memcpy(frame.data, data, len);

  int n = write(fd_, &frame, sizeof(frame));
  if (n <= 0) {
    connected_ = false;
    return false;
  }
  return true;
}

bool CanDriver::recv(struct can_frame & frame)
{
  if (!connected_) {
    return false;
  }

  int n = read(fd_, &frame, sizeof(frame));
  if (n <= 0) {
    return false;
  }

  return true;
}

bool CanDriver::is_ok()
{
  if (!connected_) {
    return open_socket();  // 发起重连
  }
  return true;
}
