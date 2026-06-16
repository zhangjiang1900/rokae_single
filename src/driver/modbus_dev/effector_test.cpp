#include <iostream>
#include <string>

#include "share_memory/data_center.h"

int main()
{
  using namespace Data;
  dataCenterClass & dc = dataCenterClass::instance();

  std::cout << "left effector manual test\n";
  std::cout << "input 0 -> target 0.0 (close end)\n";
  std::cout << "input 1 -> target 1.0 (open end)\n";
  std::cout << "input q -> quit\n";

  for (;;) {
    std::cout << "cmd[0/1/q]> " << std::flush;

    std::string input;
    if (!std::getline(std::cin, input)) {
      break;
    }

    if (input == "q" || input == "quit") {
      break;
    }

    if (input != "0" && input != "1") {
      std::cout << "invalid input, use 0 / 1 / q\n";
      continue;
    }

    const float normalized_target = (input == "1") ? 1.0f : 0.0f;
    dc.gripperIn.gripper[0] = normalized_target;
    dc.gripperIn.gripper[1] = 0.0f;
    dc.shmGripperIn.set(&dc.gripperIn);

    // Keep the legacy mirror write for compatibility while the main driver path
    // reads shmGripperIn directly.
    dc.effectorCtrl.j[0][0] = normalized_target;
    dc.effectorCtrl.w[0][0] = 0.0f;
    dc.effectorCtrl.j[1][0] = 0.0f;
    dc.effectorCtrl.w[1][0] = 0.0f;
    dc.effectorCtrl.setToShm();

    std::cout << "left effector target sent: " << normalized_target << std::endl;
  }

  return 0;
}
