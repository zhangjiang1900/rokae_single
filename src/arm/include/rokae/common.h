#ifndef _COMMON_H_
#define _COMMON_H_

#define ASSERT_TRUE_OR_EXIT(expr, msg) \
    do { \
        if (!(expr)) \
        { \
            std::cout << (msg) << " fail:" << __LINE__ << std::endl; \
            std::flush(std::cout); \
            exit(EXIT_FAILURE); \
        } \
    } while (0)

#define ASSERT_TRUE_OR_LOG(expr, msg) \
    do { \
        if (!(expr)) \
        { \
            std::cout << (msg) << " fail:" << __LINE__ << std::endl; \
            std::flush(std::cout); \
        } \
    } while (0)

//#include "jktypes.h"
#include "data_types.h"
#define IP_0 "192.168.0.160"
#define IP_1 "192.168.0.161"
#define HOST_IP "192.168.0.99"
//class JAKAZuRobot;
namespace rokae {
    class xMateErProRobot;
};

int check_error(rokae::xMateErProRobot &robot, bool need_reset);

int check_state(rokae::xMateErProRobot &robot);

int check_inpos(rokae::xMateErProRobot &robot);

#endif // _COMMON_H_