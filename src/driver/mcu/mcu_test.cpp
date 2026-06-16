// #include <unistd.h>

// #include <chrono>
// #include <cstdlib>
// #include <ctime>
// #include <iomanip>
// #include <iostream>
// #include <memory>

// #include "share_memory/data_center.h"

// // static double left_gripper_pos = 0.0;
// // static double right_gripper_pos = 0.0;

// int main() {
//   using namespace Data;
//   dataCenterClass& dc = Data::dataCenterClass::instance();
//   std::srand(std::time(nullptr));

//   for (;;) {

//     dc.shmIoSense.get(&dc.ioSense);
//     std::cout << "*************** Print ioSense ***************" << std::endl;
//     for (int i = 0; i < 10; i++) 
//     {
//         std::cout << "di_values[" << i << "]:" << dc.ioSense.di_values[i] << std::endl;
//     }

//     for(int i = 0; i < 10; i++)
//     {
//         std::cout << "do_values[" << i << "]:" << dc.ioSense.do_values[i] << std::endl;
//     }

//     for (int i = 0; i < 5; i++) 
//     {
//         std::cout << "gi[" << i << "]:" << dc.ioSense.gi[i] << std::endl;
//     }

//     for(int i = 0; i < 5; i++)
//     {
//         std::cout << "go[" << i << "]:" << dc.ioSense.go[i] << std::endl;
//     }

//     for(int i = 0; i < 7; i++)
//     {
//         std::cout << "ai[" << i << "]:" << dc.ioSense.ai[i] << std::endl;
//     }

//     for(int i = 0; i < 7; i++)
//     {
//         std::cout << "ao[" << i << "]:" << dc.ioSense.ao[i] << std::endl;
//     }

//     usleep(500000);
//   }
// }

#include <unistd.h>

#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "share_memory/data_center.h"

using namespace Data;

// ====================== 工具函数 ======================
void print_io(dataCenterClass& dc) {
  dc.shmIoSense.get(&dc.ioSense);

  std::cout << "\n=========== IO SENSE ===========\n";

  std::cout << "DI: ";
  for (int i = 0; i < 10; i++) std::cout << dc.ioSense.di_values[i] << " ";
  std::cout << "\n";

  std::cout << "DO: ";
  for (int i = 0; i < 10; i++) std::cout << dc.ioSense.do_values[i] << " ";
  std::cout << "\n";

//   std::cout << "CTRL DO: ";
//   for (int i = 0; i < 10; i++) std::cout << dc.ioCtrl.do_values[i] << " ";
//   std::cout << "\n";
}

// ====================== 设置继电器 ======================
// void set_relay(dataCenterClass& dc, int index, bool on) {
//   if (index < 0 || index >= 10) return;

//   dc.ioCtrl.do_values[index] = on ? 1 : 0;

//   std::cout << "[CMD] Relay " << index << (on ? " ON" : " OFF") << std::endl;
// }

// ====================== 批量控制 ======================
// void set_all(dataCenterClass& dc, bool on) {
//   for (int i = 0; i < 10; i++) {
//     dc.ioCtrl.do_values[i] = on ? 1 : 0;
//   }

//   std::cout << "[CMD] All Relays " << (on ? "ON" : "OFF") << std::endl;
// }

// ====================== 主函数 ======================
int main() {
  dataCenterClass& dc = dataCenterClass::instance();

  std::cout << "========= IO TEST CONTROLLER =========\n";
  std::cout << "Commands:\n";
  std::cout << "  r <id> 1   -> relay ON\n";
  std::cout << "  r <id> 0   -> relay OFF\n";
  std::cout << "  all 1      -> all ON\n";
  std::cout << "  all 0      -> all OFF\n";
  std::cout << "  f / b / s  -> motor control\n";
  std::cout << "  q          -> quit\n\n";

  std::string line;

  while (true) {
    // ========== 1. 读 sense ==========
    print_io(dc);

    std::cout << "\n> ";
    std::getline(std::cin, line);

    std::istringstream ss(line);
    std::string cmd;
    ss >> cmd;

    dc.shmIoCtrl.get(&dc.ioCtrl);

    // ========== 2. 解析命令 ==========
    if (cmd == "q") break;
    // -------- 单路继电器控制 --------
    else if (cmd == "r") {
      int32_t id, val;
      ss >> id >> val;
      dc.ioCtrl.do_index = id;
      dc.ioCtrl.do_value = val;
      dc.ioCtrl.do_enable = true;
      //   set_relay(dc, id, val);
    }

    // // -------- 全部继电器 --------
    // else if (cmd == "all") {
    //   int val;
    //   ss >> val;
    //   set_all(dc, val);
    // }

    // -------- 电机控制 --------
    else if (cmd == "f") {
    //   dc.ioCtrl.do_values[10] = 1;
      dc.ioCtrl.go_enable = true;
      dc.ioCtrl.go_index = 0;
    //   dc.ioCtrl.do_values[11] = 0;
      dc.ioCtrl.go_value = 1;
      std::cout << "[CMD] Motor Forward\n";
    }

    else if (cmd == "b") {
    //   dc.ioCtrl.do_values[10] = 0;
    //   dc.ioCtrl.do_values[11] = 1;
      dc.ioCtrl.go_enable = true;
      dc.ioCtrl.go_index = 0;
      dc.ioCtrl.go_value = 2;
      std::cout << "[CMD] Motor Backward\n";
    }

    else if (cmd == "s") {
    //   dc.ioCtrl.do_values[10] = 0;
    //   dc.ioCtrl.do_values[11] = 0;
        dc.ioCtrl.go_enable = true;
        dc.ioCtrl.go_index = 0;
        dc.ioCtrl.go_value = 0;
        std::cout << "[CMD] Motor Stop\n";
    }

    else {
      std::cout << "[ERR] Unknown command\n";
    }
    dc.shmIoCtrl.set(&dc.ioCtrl);

    usleep(200000);
  }

  return 0;
}