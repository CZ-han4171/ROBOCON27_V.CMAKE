/**
 * @file host_msgs.hpp
 * @author lxlx (1729649497@qq.com)
 * @brief   每条消息的结构体大小最好是4的倍数
 * @version 0.1
 * @date 2026-11-02
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

#include "UsbPort.hpp"
#include "host_comm.hpp"
#include "topic_pool.hpp"

// struct VisionPose {
//     static constexpr uint8_t id = 0x01;

//     float    x;
//     float    y;
//     float    yaw;
//     uint32_t timestamp_ms;
//     uint32_t seq;

//     static void unpack(const uint8_t *data, VisionPose &out) {
//         std::memcpy(&out.x,            &data[0],  4U);
//         std::memcpy(&out.y,            &data[4],  4U);
//         std::memcpy(&out.yaw,          &data[8],  4U);
//         std::memcpy(&out.timestamp_ms, &data[12], 4U);
//         std::memcpy(&out.seq,          &data[16], 4U);
//     }
// };
struct VisionPose{
    float    x;
    float    y;
    float    yaw;
    uint32_t timestamp_ms;
    uint32_t seq;
};
class USB_VisionPose {
public:

    explicit USB_VisionPose(HostComm* host_comm,UsbPort* usb_port):host_comm_(host_comm),usb_port_(usb_port){};

    static void onRx(const uint8_t *data, uint8_t len, void *user){
        if(data == nullptr || len != sizeof(VisionPose)) return;
        auto *self = static_cast<USB_VisionPose*>(user);
        self->unpack(data, self->VisionPose_data_);
        self->vision_pose_pub.Publish(self->VisionPose_data_);
    }

    void unpack(const uint8_t *data, VisionPose &out) {
        std::memcpy(&out.x,            &data[0],  4U);
        std::memcpy(&out.y,            &data[4],  4U);
        std::memcpy(&out.yaw,          &data[8],  4U);
        std::memcpy(&out.timestamp_ms, &data[12], 4U);
        std::memcpy(&out.seq,          &data[16], 4U);
    }

    bool sendStruct(const VisionPose &data){
        uint8_t frame[sizeof(data) + 8]{};
        const size_t len = host_comm_->buildFrame(frame, sizeof(frame), id, reinterpret_cast<const uint8_t*>(&data), sizeof(data));

         return len > 0 && UsbPort::Instance().WriteAsync(frame, len);
    }

    VisionPose readStruct(){
        return VisionPose_data_;
    }

    static constexpr uint8_t id = 0x01;

private:
    HostComm* host_comm_;
    UsbPort* usb_port_;
    VisionPose VisionPose_data_{};
    TypedTopicPublisher<VisionPose> vision_pose_pub{"vision_pose"};
    
};



static_assert(sizeof(VisionPose) == 20U, "VisionPose的结构体大小必须是20字节");
static_assert(offsetof(VisionPose, timestamp_ms) == 12U, "timestamp_ms偏移错");
static_assert(offsetof(VisionPose, seq) == 16U, "seq偏移错");
