/**
 * @file spi_can_config.hpp
 * @brief 第 4 路 CAN：STM32H723 SPI4 + MCP2518FD（与三路片上 FDCAN 隔离）
 *
 * 调用方法见本文件末尾 "如何调用"
 * @attention 所有 SPI 事务只在 can4BusTask 里发起，芯片初始化也在该任务内完成
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "cmsis_os.h"

// 第 4 路 CAN 任务：5 ms 周期，同时被 INT# 和"有帧要发"唤醒
void can4BusTask(void *argument);

// 第 4 路 CAN 组帧发送任务：100 Hz，只负责组帧 + 入队（和 can3SendTask 同角色）
void can4SendTask(void *argument);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#include "Canbus.hpp"
#include "SpiCanTransport.hpp"
#include "lockfree_queue.hpp"

namespace SpiCanApp {

// 初始化进度：失败时用来区分"SPI 不通"和"SPI 通了但配置失败"
enum class Phase : uint8_t {
  Init = 0,
  SpiDead = 1,     // SPI / 报文 RAM 往返失败：接线、片选、供电、晶振
  ConfigFail = 2,  // SPI 通但配置失败：波特率组合、模式切换
  Running = 3,
};

// 调试快照，Ozone / J-Link 直接看
struct Stats {
  Phase phase = Phase::Init;
  uint32_t rxFrames = 0;
  uint32_t txFrames = 0;  // 成功推给芯片的帧数
  uint32_t txLost = 0;    // 推给芯片失败（涨但 tec 不动 = 帧没上总线）
  uint32_t rxLost = 0;    // RX FIFO 溢出次数
  uint32_t irqCount = 0;
  uint32_t spiFail = 0;  // 非 0 会触发重新初始化
  uint32_t lastRxId = 0;
  uint8_t tec = 0;  // 恒 0 = 总线上有节点在 ACK
  uint8_t rec = 0;
};

extern Stats g_stats;

// 初始化停在第几步（0xFF = 全部成功）、RX 自愈次数、已静默时长
extern volatile uint8_t g_initStep;
extern volatile uint32_t g_rxRecover;
extern volatile uint32_t g_rxSilentMs;

// 设备表 + 发送队列（消费者只有can4BusTask）
class Can4Bus {
public:
  static constexpr uint8_t kMaxDevices = 12;
  static constexpr uint8_t kTxDepth = 8;

  // 复用片上 CAN 的帧结构
  using ClassicPack = CanBus::ClassicPack;
  // 0 = 成功，1 = 参数非法，2 = 设备表已满
  uint8_t registerDevice(CanDevice *device);

  uint8_t addCanMsg(const ClassicPack &pack);
  
  /* bool addCanMsg(const Pack &pack); */

  void setTxNotify(void (*fn)(void)) { tx_notify_ = fn; }

  // 只能在 can4BusTask 里调用
  void txService();
  void dispatch(const BspCan::FdFrame &frame);

private:
  CanDevice *device_[kMaxDevices] = {};
  Algorithm::MpscQueue<ClassicPack, kTxDepth> txQueue_;
  void (*tx_notify_)(void) = nullptr;
};

extern Can4Bus can4_bus;

/* uint8_t can4Attach(CanDevice *dev); */

Stats snapshot();

} // namespace SpiCanApp

#endif
