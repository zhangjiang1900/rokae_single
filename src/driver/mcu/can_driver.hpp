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

#pragma once
#include <linux/can.h>

#include <string>

class CanDriver
{
public:
  bool init(const std::string & ifname);
  void close();

  bool send(uint32_t id, const uint8_t * data, uint8_t len);
  bool recv(struct can_frame & frame);

  bool is_ok();

private:
  int fd_ = -1;
  std::string ifname_;
  bool connected_ = false;

  bool open_socket();
};
