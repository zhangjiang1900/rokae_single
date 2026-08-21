#include "wheel_config/period_config.hpp"

#include <exception>
#include <iostream>

int main()
{
  try {
    const auto config =
      wheel_utils::wheel_config::PeriodConfig::LoadDefault();
    std::cout << "[period_config_check] OK\n"
              << config.summary() << std::endl;
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "[period_config_check][ERROR] " << error.what() << std::endl;
    return 2;
  }
}
