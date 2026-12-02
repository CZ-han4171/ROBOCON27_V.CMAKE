/**
 * @file spi_can_config.cpp
 * @brief 第 4 路 CAN（MCP2518FD + SPI4）：板级配置 + 收发任务
 *
 * 与片上 FDCAN 完全隔离：只复用 CanDevice 基类（matchRx / onRx），
 * 总线、队列、任务、统计都是 CAN4 自己的
 */
#include "spi_can_config.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "main.h"
#include "spi.h"

#include "robot_devices.hpp"  // can4_motor1

#include <cstring>

namespace SpiCanApp {
namespace {

// 接线：SCK PE12 / MOSI PE14 / MISO PE13（AF5）、nCS PE11、INT# PE10；晶振 20 MHz
const BspCan::SpiCanPins kPins = {
    CS_CAN_GPIO_Port, CS_CAN_Pin, INT_CAN_GPIO_Port, INT_CAN_Pin, nullptr, 0,
};

constexpr uint32_t kTaskPeriodMs = 5;  // 空闲时 5 ms 醒一次
constexpr uint32_t kMaxRxPerCycle = BspCan::Mcp2518fd::kRxDepth;
constexpr uint32_t kFlagInt = 0x01u;  // INT# 拉低
constexpr uint32_t kFlagTx = 0x02u;   // 有新帧进发送队列
constexpr uint32_t kFlagWake = kFlagInt | kFlagTx;
constexpr uint32_t kRetryDelayMs = 1000;

// RX 假死自愈：tec/rec 都为 0（线是通的）却长时间收不到帧，整片重建一次
constexpr uint32_t kRxWatchdogSilentMs = 1500;
constexpr uint32_t kRxWatchdogRetryMs = 2000;

// 20 MHz 晶振、1 Mbps、采样点 80% -> NBTCFG = 0x000E0303
BspCan::SpiCanTransport::Options makeOptions() {
  BspCan::SpiCanTransport::Options o;
  o.sysclkHz = 20000000;
  o.usePll = false;
  o.nominalBitrate = 1000000;
  o.dataBitrate = 1000000;
  o.nominalSamplePoint = 80;
  o.dataSamplePoint = 80;
  o.isoCanFd = true;
  return o;
}

BspCan::SpiCanTransport g_transport(hspi4, kPins, makeOptions());

osThreadId_t g_taskId = nullptr;

void notifyTxPending() {
  if (g_taskId != nullptr && osThreadGetId() != g_taskId) {
    (void)osThreadFlagsSet(g_taskId, kFlagTx);
  }
}

// EXTI 上下文：只置标志、唤醒任务，中断里不碰 SPI
void onExti() {
  g_transport.onInterrupt();
  if (g_taskId != nullptr) {
    osThreadFlagsSet(g_taskId, kFlagInt);
  }
}

} // namespace

// 初始化进度 / 自愈计数（调试器看这几个）
volatile uint8_t g_initStep = 0;
volatile uint32_t g_rxRecover = 0;
volatile uint32_t g_rxSilentMs = 0;

Stats g_stats;

Stats snapshot() { return g_stats; }

Can4Bus can4_bus;

// ---- Can4Bus：设备表 + 发送队列 ----
uint8_t Can4Bus::registerDevice(CanDevice *device) {
  if (device == nullptr) {
    return 1;
  }
  for (uint8_t i = 0; i < kMaxDevices; ++i) {
    if (device_[i] == device) {
      return 0;  // 重复注册当成功
    }
  }
  for (uint8_t i = 0; i < kMaxDevices; ++i) {
    if (device_[i] == nullptr) {
      device_[i] = device;
      return 0;
    }
  }
  return 2;  // 设备表满
}

uint8_t Can4Bus::addCanMsg(const ClassicPack &pack) {
  if (txQueue_.TryPush(pack) != Algorithm::QueueError::OK) {
    return 1;                       // 队列满
  }
  if (tx_notify_ != nullptr) {
    tx_notify_();                   // 唤醒 can4BusTask
  }
  return 0;
}

void Can4Bus::dispatch(const BspCan::FdFrame &frame) {
  const uint8_t len = (frame.len > 8) ? 8 : frame.len;  // 上层接口固定 8 字节
  g_stats.lastRxId = frame.id;

  if (frame.rtr) {  // 远程帧没有数据段
    return;
  }

  FDCAN_RxHeaderTypeDef rx_header = {0};
  rx_header.Identifier = frame.id;
  rx_header.IdType = frame.ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
  rx_header.RxFrameType = FDCAN_DATA_FRAME;
  rx_header.DataLength = BspCan::lenToDlc(len);
  rx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  rx_header.BitRateSwitch = frame.brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
  rx_header.FDFormat = frame.fdf ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;

  for (uint8_t i = 0; i < kMaxDevices; ++i) {
    if (device_[i] != nullptr && device_[i]->matchRx(rx_header)) {
      device_[i]->onRx(frame.data, len);
    }
  }
}

void Can4Bus::txService() {

  ClassicPack pack;
  while (!g_transport.chip().txQueueFull() &&txQueue_.TryPop(pack) == Algorithm::QueueError::OK) {
    BspCan::FdFrame frame;
    frame.id  = pack.id;
    frame.ext = (pack.type == CanBus::Type::EXTENDED);
    frame.len = static_cast<uint8_t>(pack.DLC);   // DJI 帧恒 8
    frame.fdf = false;                            // 只用经典帧
    frame.brs = false;
    std::memcpy(frame.data, pack.data, 8);
    if (!g_transport.send(frame)) { 
      ++g_stats.txLost; 
    } 
    else { 
      ++g_stats.txFrames; 
    }
  }
}

} // namespace SpiCanApp
extern "C" void can4SendTask(void *argument) {
  // (void)argument;
  // using namespace SpiCanApp;

  // TickType_t currentTime = xTaskGetTickCount();
  // CanBus::ClassicPack pack;
  // pack.type = CanBus::Type::STANDARD;

  // uint8_t len = 8;
  // const uint32_t can4_motor_ids[4] = {0x201, 0, 0, 0};  // 槽位 0 = 电调 ID 1

  // for (;;) {
  //   pack.id = 0x200;  // DJI Group 1（ID1~4）
  //   int16_t commands[4] = {0};
  //   commands[0] = static_cast<int16_t>(can4_motor1.cmdTrans());  // 0x201
  //   packDJIMotorCanMsg(pack.id, can4_motor_ids, commands, 4, pack.data, len);
  //   (void)can4_bus.addCanMsg(pack);
  //   vTaskDelayUntil(&currentTime, 10);  // 100 Hz，MCP2518FD 的 TXQ 只有单槽
  // }
  (void)argument;
  using namespace SpiCanApp;

  TickType_t currentTime = xTaskGetTickCount();

  CanBus::ClassicPack pack_group1;
  pack_group1.type = CanBus::Type::STANDARD;
  const uint32_t motor_group1_ids[4] = {0x201, 0x202, 0x203, 0x204};

  CanBus::ClassicPack pack_group2;
  pack_group2.type = CanBus::Type::STANDARD;
  const uint32_t motor_group2_ids[4] = {0x205, 0x206, 0x207, 0x208};
  uint8_t len = 8;

  for (;;) {

    pack_group1.id = 0x200; // DJI Group 1
    int16_t commands_group1[4] = {0};
    commands_group1[0] = static_cast<int16_t>(0); // 0x201
    commands_group1[1] = static_cast<int16_t>(0); // 0x202
    commands_group1[2] = static_cast<int16_t>(0); // 0x203   
    commands_group1[3] = static_cast<int16_t>(0); // 0x204
    packDJIMotorCanMsg(pack_group1.id, motor_group1_ids, commands_group1, 4, pack_group1.data, len);
    (void)can4_bus.addCanMsg(pack_group1);

    // 一帧固定打包 2 个槽位：0x205~0x206
    pack_group2.id = 0x1FF; // DJI Group 2
    int16_t commands_group2[4] = {0};
    commands_group2[0] = static_cast<int16_t>(0); // 0x205
    commands_group2[1] = static_cast<int16_t>(0); // 0x206
    commands_group2[2] = static_cast<int16_t>(0); // 0x207
    commands_group2[3] = static_cast<int16_t>(0); // 0x208
    packDJIMotorCanMsg(pack_group2.id, motor_group2_ids, commands_group2, 4, pack_group2.data, len);
    (void)can4_bus.addCanMsg(pack_group2);

    vTaskDelayUntil(&currentTime, 10); // 100 Hz，MCP2518FD 的 TXQ 只有单槽
  }
}

extern "C" void can4BusTask(void *argument) {
  (void)argument;
  using namespace SpiCanApp;

  g_taskId = osThreadGetId();
  can4_bus.setTxNotify(&notifyTxPending);

  for (;;) {
    // 5 ms 超时，或被 INT# / 新帧立即唤醒
    (void)osThreadFlagsWait(kFlagWake, osFlagsWaitAny, kTaskPeriodMs);
    g_stats.irqCount = g_transport.irqCount();
    g_stats.rxLost = g_transport.chip().rxOverflowCount();

    // ---------------- 初始化 / 失败重试 ----------------
    if (g_stats.phase != Phase::Running) {
      uint8_t id = 0;
      uint8_t rev = 0;
      if (!g_transport.chip().readDevId(id, rev)) {
        // 本片 DEVID 恒回 0：先发复位指令，再用 SFR + RAM 往返判活
        (void)g_transport.chip().spiReset();
        osDelay(5);
        if (!g_transport.chip().linkSelfTest()) {
          g_stats.phase = Phase::SpiDead;
          g_stats.spiFail = g_transport.chip().spiFailCount();
          osDelay(kRetryDelayMs);
          continue;
        }
      }
      g_stats.phase = g_transport.start() ? Phase::Running : Phase::ConfigFail;
      g_initStep = g_transport.chip().initStep();
      if (g_stats.phase != Phase::Running) {
        osDelay(kRetryDelayMs);
      }
      continue;
    }

    // ---------------- 收帧 ----------------
    BspCan::FdFrame frame;
    for (uint32_t i = 0; i < kMaxRxPerCycle; ++i) {
      if (!g_transport.recv(frame)) {
        break;
      }
      ++g_stats.rxFrames;
      can4_bus.dispatch(frame);
    }

    // ---------------- 发帧 ----------------
    can4_bus.txService();

    // ---------------- 清中断标志 ----------------
    // INT# 是电平信号，不清标志就不会回到高电平
    if (g_transport.chip().readInterrupt() != 0) {
      g_transport.chip().clearInterrupt();
    }

    // ---------------- 总线状态 ----------------
    const BspCan::Mcp2518fd::Status st = g_transport.chip().status();
    g_stats.tec = st.tec;
    g_stats.rec = st.rec;
    g_stats.spiFail = g_transport.chip().spiFailCount();

    // SPI 出过错，芯片内部状态就不可信：停止出队，延时后重走初始化
    if (!g_transport.chip().spiHealthy() || st.busOff) {
      g_stats.phase = Phase::ConfigFail;
      osDelay(kRetryDelayMs);
      continue;
    }

    // ---------------- RX 假死自愈 ----------------
    {
      static uint32_t wdLastRxFrames = 0;
      static uint32_t wdLastTxFrames = 0;
      static uint32_t wdLastRxMs = 0;
      static uint32_t wdLastRecoverMs = 0;
      const uint32_t nowMs = osKernelGetTickCount();

      if (g_stats.rxFrames != wdLastRxFrames) {
        wdLastRxFrames = g_stats.rxFrames;
        wdLastRxMs = nowMs;
        g_rxSilentMs = 0;
      } else {
        g_rxSilentMs = nowMs - wdLastRxMs;
      }
      const bool txAlive = (g_stats.txFrames != wdLastTxFrames);
      wdLastTxFrames = g_stats.txFrames;
      const bool busAcked = (st.tec == 0) && (st.rec == 0);
      if (busAcked && txAlive && (g_rxSilentMs >= kRxWatchdogSilentMs) &&
          ((nowMs - wdLastRecoverMs) >= kRxWatchdogRetryMs)) {
        wdLastRecoverMs = nowMs;
        ++g_rxRecover;
        if (!g_transport.start()) {
          g_stats.phase = Phase::ConfigFail;
        }
        g_initStep = g_transport.chip().initStep();
        wdLastRxMs = osKernelGetTickCount();
        g_rxSilentMs = 0;
      }
    }
  }
}
 
// 真正写入帧的是can4BusTask


extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == INT_CAN_Pin) {
    SpiCanApp::onExti();
  }
}
