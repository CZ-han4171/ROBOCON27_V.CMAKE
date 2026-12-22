/**
 * @file host_msgs.hpp
 * @author lxlx (1729649497@qq.com)
 * @brief USB 上位机消息定义与话题发布
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "UsbPort.hpp"
#include "host_comm.hpp"
#include "topics.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

// 与上位机共用小端 float32 布局，话题保留原始单位。
struct LidarPose {
    float x;    // m
    float y;    // m
    float yaw;  // deg
};

struct VisualTarget {
    float color;          // 蓝色 0.0f，红色 1.0f
    float area_valid;     // 各指标独立判断，1.0f 有效，0.0f 无效
    float angle_valid;
    float center_y_valid;
    float area_ratio;     // 面积占比
    float angle_deg;      // 有符号角度，单位 deg
    float center_y_ratio; // 中心纵坐标占比
};

struct VisualFrame {
    VisualTarget blue;
    VisualTarget red;
};

static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559);
static_assert(sizeof(LidarPose) == 12U && offsetof(LidarPose, yaw) == 8U);
static_assert(sizeof(VisualTarget) == 28U && offsetof(VisualTarget, area_ratio) == 16U);
static_assert(sizeof(VisualFrame) == 56U && offsetof(VisualFrame, red) == 28U);

// HostComm 完成 CRC、帧尾、ID 和长度检查后，在 USB 接收任务中回调。
template <typename Payload, uint8_t FrameId>
class USB_TopicMessage {
    static_assert(std::is_trivially_copyable_v<Payload>);
    static_assert(sizeof(Payload) <= HostComm::kMaxPayload);
    static_assert(sizeof(Payload) <= TOPICS_MAX_MESSAGE_SIZE);

public:
    static constexpr uint8_t id = FrameId;

    USB_TopicMessage(HostComm &host, UsbPort &port, const char *topic)
        : host_(host), port_(port), publisher_(topic) {}

    bool registerRx() {
        return publisher_.IsValid() &&
               host_.registerMessage(id, sizeof(Payload), onRx, this);
    }

    static void onRx(const uint8_t *data, uint8_t len, void *user) {
        if (user == nullptr || data == nullptr || len != sizeof(Payload)) return;
        auto *self = static_cast<USB_TopicMessage *>(user);
        // 接收缓冲区不保证按 float 对齐。无效的视觉指标也随帧发布，避免沿用旧值。
        std::memcpy(&self->data_, data, sizeof(Payload));
        self->publisher_.Publish(self->data_);
    }

    bool sendStruct(const Payload &data) {
        uint8_t frame[sizeof(Payload) + HostComm::kLenExceptData]{};
        const size_t len = host_.buildFrame(frame, sizeof(frame), id,
            reinterpret_cast<const uint8_t *>(&data), sizeof(Payload));
        return len > 0 && port_.WriteAsync(frame, len);
    }

    // 仅在接收任务中直接读取，跨任务使用 TypedTopicSubscriber。
    Payload readStruct() const { return data_; }

private:
    HostComm &host_;
    UsbPort &port_;
    TypedTopicPublisher<Payload> publisher_;
    Payload data_{};
};

using USB_LidarPose = USB_TopicMessage<LidarPose, 0x01>;
using USB_VisualFrame = USB_TopicMessage<VisualFrame, 0x13>;
