// Includes for the Canfestival driver
#include "socketCan.h"

pthread_t can_recv_id; // CANopen接收线程的句柄
volatile int can_recv_running = 1;

typedef struct socketCanRes
{
  int socketCan_handle;
  struct ifreq socketCAN_ifr;
  struct sockaddr_can socketCAN_addr;
  int sockfd_can;
} socketCanRes_t;

socketCanRes_t socketCAN_servo;
socketCanRes_t socketCAN0_servo;
socketCanRes_t socketCAN1_servo;

static void dispatch_can_message(const Message* rxm);
// CAN ID映射表
struct CAN_Dispatch_Map {
  uint16_t cob_id;
  CO_Data * data;
};

// PDO/SDO映射

static const struct CAN_Dispatch_Map can_map[] = {
#ifdef WHEELLOONG
    {0x581, &ZeroErr_Ctrl_Data}, {0x181, &ZeroErr_Ctrl_Data}, {0x281, &ZeroErr_Ctrl_Data},
    {0x582, &Kinco_Ctrl_Data},   {0x182, &Kinco_Ctrl_Data},   {0x282, &Kinco_Ctrl_Data},
    {0x583, &EYou0_Ctrl_Data},   {0x183, &EYou0_Ctrl_Data},   {0x283, &EYou0_Ctrl_Data},
    {0x584, &EYou1_Ctrl_Data},   {0x184, &EYou1_Ctrl_Data},   {0x284, &EYou1_Ctrl_Data},
#endif
#ifdef BULTER
    {0x581, &LS_HP_Ctrl_Data},   {0x181, &LS_HP_Ctrl_Data},   {0x281, &LS_HP_Ctrl_Data},
    {0x582, &LS_WP_Ctrl_Data},   {0x182, &LS_WP_Ctrl_Data},   {0x282, &LS_WP_Ctrl_Data},
    {0x583, &LS_HR_Ctrl_Data},   {0x183, &LS_HR_Ctrl_Data},   {0x283, &LS_HR_Ctrl_Data},
    {0x584, &LS_WL_Ctrl_Data},   {0x184, &LS_WL_Ctrl_Data},   {0x284, &LS_WL_Ctrl_Data},
#endif
};

// 映射表大小
#define CAN_MAP_SIZE  (sizeof(can_map) / sizeof(can_map[0]))

// 核心CAN ID分发处理函数
static void dispatch_can_message(const Message * rxm)
{
  // 节点heartbeat包处理
  if((rxm->cob_id & 0x700) == 0x700) {
    uint8_t node_id = rxm->cob_id & 0x7F; // node_id:1~127
    servo_heartbeat_received(node_id);
    return;
  }

  // SDO/PDO映射
  for(size_t i = 0; i < CAN_MAP_SIZE; i++)
  {
    if(rxm->cob_id == can_map[i].cob_id) {
      canDispatch(can_map[i].data, (Message*)rxm);
      return;
    }
  }
}

bool socketCan0Init(void) {
  socketCAN0_servo.socketCan_handle = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socketCAN0_servo.socketCan_handle < 0) {
    perror("SocketCAN0 open failed.\n");
    return false;
  }

  strcpy(socketCAN0_servo.socketCAN_ifr.ifr_name, "can0");
  ioctl(socketCAN0_servo.socketCan_handle, SIOCGIFINDEX, &socketCAN0_servo.socketCAN_ifr);

  socketCAN0_servo.socketCAN_addr.can_family = AF_CAN;
  socketCAN0_servo.socketCAN_addr.can_ifindex = socketCAN0_servo.socketCAN_ifr.ifr_ifindex;

  int ret =
      bind(socketCAN0_servo.socketCan_handle, (struct sockaddr*)&socketCAN0_servo.socketCAN_addr,
           sizeof(socketCAN0_servo.socketCAN_addr));  // 绑定
  if (ret < 0) {
    perror("SocketCAN0 bind error.\n");
    return false;
  }
  // 回环功能配置
  int loopback = 1;  // 0:close 1:open
  // setsockopt(sockfd_can, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));
  ret = setsockopt(socketCAN0_servo.socketCan_handle, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback,
             sizeof(loopback));
  if (ret < 0) {
    perror("SocketCAN0 setopt error.\n");
    return false;
  }
}

bool socketCan1Init(void) {
  socketCAN1_servo.socketCan_handle = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socketCAN1_servo.socketCan_handle < 0) {
    perror("SocketCAN1 open failed.\n");
    return false;
  }

  strcpy(socketCAN1_servo.socketCAN_ifr.ifr_name, "can1");
  ioctl(socketCAN1_servo.socketCan_handle, SIOCGIFINDEX, &socketCAN1_servo.socketCAN_ifr);

  socketCAN1_servo.socketCAN_addr.can_family = AF_CAN;
  socketCAN1_servo.socketCAN_addr.can_ifindex = socketCAN1_servo.socketCAN_ifr.ifr_ifindex;

  int ret =
      bind(socketCAN1_servo.socketCan_handle, (struct sockaddr*)&socketCAN1_servo.socketCAN_addr,
           sizeof(socketCAN1_servo.socketCAN_addr));  // 绑定
  if (ret < 0) {
    perror("SocketCAN1 bind error.\n");
    return false;
  }
  // 回环功能配置
  int loopback = 1;  // 0:close 1:open
  ret = setsockopt(socketCAN1_servo.socketCan_handle, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback,
                   sizeof(loopback));
  if (ret < 0) {
    perror("SocketCAN1 setopt error.\n");
    return false;
  }
}

void socketCanInit(uint8_t can_inx) {
  socketCAN_servo.socketCan_handle = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socketCAN_servo.socketCan_handle < 0)
  {
    perror("SocketCAN open failed.\n");
    return;
  }
  // else
  // {
  //   printf("SocketCAN handle:%d\n", socketCAN_servo.socketCan_handle);
  // }

  if (can_inx == 0)
  {
    strcpy(socketCAN_servo.socketCAN_ifr.ifr_name, "can0");
  }
  else if (can_inx == 1)
  {
    strcpy(socketCAN_servo.socketCAN_ifr.ifr_name, "can1");
  }

  ioctl(socketCAN_servo.socketCan_handle, SIOCGIFINDEX, &socketCAN_servo.socketCAN_ifr);

  socketCAN_servo.socketCAN_addr.can_family = AF_CAN;
  socketCAN_servo.socketCAN_addr.can_ifindex = socketCAN_servo.socketCAN_ifr.ifr_ifindex;

  int ret = bind(socketCAN_servo.socketCan_handle,
                 (struct sockaddr *)&socketCAN_servo.socketCAN_addr,
                 sizeof(socketCAN_servo.socketCAN_addr)); // 绑定
  if (ret < 0)
  {
    perror("SocketCAN bind error.\n");
  }
  //回环功能配置
  int loopback = 1; // 0:close 1:open
  // setsockopt(sockfd_can, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));
  setsockopt(socketCAN_servo.socketCan_handle, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));
}

void * socketCanRecvTask(void)
{
  struct pollfd fds;
  fds.fd = socketCAN_servo.socketCan_handle; // can接收
  fds.events = POLLIN;
  fds.revents = 0; //

  // 设置CAN接收线程实时优先级
  struct sched_param param;
  param.sched_priority = 70;  // 建议低于控制线程

  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
    perror("pthread_setschedparam failed");
  }

  // 验证
  int policy;
  pthread_getschedparam(pthread_self(), &policy, &param);
  printf("CAN recv thread policy=%d priority=%d\n", policy, param.sched_priority);

  while (can_recv_running) {
    int ret = poll(&fds, 1, -1); // 使用poll进行接收数据 1表示fds里元素个数为1 -1为一直阻塞
    if (ret < 0)
    {
      if(errno != EINTR)
      {
        perror("CAN recv poll error");
      }
      continue;
    }

    if (fds.revents & POLLIN) // 接受到can数据
    {
      // printf("Received CAN frame.\r\n");
      // socketCanRecvHandler();
      struct can_frame frame;
      int n = read(socketCAN_servo.socketCan_handle, &frame, sizeof(frame));
      if(n < 0)
      {
        if(errno != EAGAIN && errno != EINTR){
          perror("socketCAN read error");
        }
        continue;
      }

      if(n != sizeof(frame)) // 数据异常，丢弃
      {
        continue;
      }

      // 只处理CAN标准帧
      if(frame.can_id & CAN_EFF_FLAG)
      {
        continue;
      }

      Message rxm;
      rxm.cob_id = frame.can_id & CAN_SFF_MASK;
      rxm.len = frame.can_dlc;
      memcpy(rxm.data, frame.data, rxm.len);

      dispatch_can_message(&rxm);
    }

    fds.revents = 0;
  }

  return NULL;
}

void* socketCanRecvBothTask(void) {
  struct pollfd fds[2];

  // CAN0
  fds[0].fd = socketCAN0_servo.socketCan_handle;
  fds[0].events = POLLIN;
  fds[0].revents = 0;

  // CAN1
  fds[1].fd = socketCAN1_servo.socketCan_handle;
  fds[1].events = POLLIN;
  fds[1].revents = 0;

  // 设置实时优先级
  struct sched_param param;
  param.sched_priority = 70;

  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
    perror("pthread_setschedparam failed");
  }

  int policy;
  pthread_getschedparam(pthread_self(), &policy, &param);

  printf("CAN recv thread policy=%d priority=%d\n", policy, param.sched_priority);

  while (can_recv_running) {
    int ret = poll(fds, 2, -1);

    if (ret < 0) {
      if (errno != EINTR) {
        perror("CAN recv poll error");
      }
      continue;
    }

    for (int i = 0; i < 2; i++) {
      if (fds[i].revents & POLLIN) {
        struct can_frame frame;

        int n = read(fds[i].fd, &frame, sizeof(frame));

        if (n < 0) {
          if (errno != EAGAIN && errno != EINTR) {
            perror("socketCAN read error");
          }
          continue;
        }

        if (n != sizeof(frame)) {
          continue;
        }

        // 跳过扩展帧
        if (frame.can_id & CAN_EFF_FLAG) {
          continue;
        }

        Message rxm;

        rxm.cob_id = frame.can_id & CAN_SFF_MASK;
        rxm.len = frame.can_dlc;

        memcpy(rxm.data, frame.data, rxm.len);

        dispatch_can_message(&rxm);
      }

      fds[i].revents = 0;
    }
  }

  return NULL;
}

int socketCanRecvTaskStart(void)
{
#ifdef WHEELLOONG
  if (pthread_create(&can_recv_id, NULL, socketCanRecvTask, NULL) != 0) {
    perror("pthread_create canRecvTask");
    return -1;
  }
  return 0;
#endif
#ifdef BULTER
  if (pthread_create(&can_recv_id, NULL, socketCanRecvBothTask, NULL) != 0)
  {
    perror("pthread_create canRecvBothTask");
    return -1;
  }
  return 0;
#endif
}

// The driver send a CAN message passed from the CANopen stack CAN_PORT dont use
unsigned char canSend(CAN_PORT port, Message *m)
{ 
#ifdef WHEELLOONG
  int i;
  struct can_frame TxMessage = {0};
  TxMessage.can_id = m->cob_id;  // 默认标准帧。如为扩展帧则can_id = CAN_EFF_FLAG | id
  TxMessage.can_dlc = m->len;

  // printf("TxMessage.can_id: 0x%x, TxMessage.can_dlc: 0x%x\r\n", TxMessage.can_id,
  // TxMessage.can_dlc);

  for (i = 0; i < m->len; i++) {
    TxMessage.data[i] = m->data[i];
  }

  int ret = 0;
  ret = write(socketCAN_servo.socketCan_handle, &TxMessage, sizeof(TxMessage));  // write frame
  // printf("canSend ret:%d\n", ret);
  if (ret != sizeof(TxMessage)) {
    // printf("canSend failed\r\n");
    return 1;  // error
  } else {
    return 0;  // success
  }
#endif
#ifdef BULTER 
  uint8_t send_port = *((uint8_t*)port);
  // printf("port:%d\n", *((uint8_t *)port));
  // printf("canSend is called.\r\n");

  // printf("[CAN TX] ID=0x%03x LEN=%d", m->cob_id, m->len);
  // if (m->len != 0)
  // {
  //   printf(" DATA=");
  //   for (int i = 0; i < m->len; i++)
  //   {
  //     printf("0x%02x ", m->data[i]);
  //   }
  // }
  // printf("\n");

  int i;
  struct can_frame TxMessage = {0};
  TxMessage.can_id = m->cob_id; // 默认标准帧。如为扩展帧则can_id = CAN_EFF_FLAG | id
  TxMessage.can_dlc = m->len;

  // printf("TxMessage.can_id: 0x%x, TxMessage.can_dlc: 0x%x\r\n", TxMessage.can_id, TxMessage.can_dlc);

  for (i = 0; i < m->len; i++)
  {
    TxMessage.data[i] = m->data[i];
  }

  int ret = 0;
  if (send_port == 0) {
    ret = write(socketCAN0_servo.socketCan_handle, &TxMessage, sizeof(TxMessage));  // write frame
    // printf("canSend ret:%d\n", ret);
    if (ret != sizeof(TxMessage)) {
      // printf("canSend failed\r\n");
      return 1;  // error
    } else {
      return 0;  // success
    }
  }
  else
  {
    ret = write(socketCAN1_servo.socketCan_handle, &TxMessage, sizeof(TxMessage));  // write frame
    // printf("can1Send ret:%d\n", ret);
    if (ret != sizeof(TxMessage)) {
      // printf("can1Send failed\r\n");
      return 1;  // error
    } else {
      return 0;  // success
    }
  }
#endif
}

void canRecvStop(void)
{
  printf("CANopen RECV stop\n");
  can_recv_running = 0;
}