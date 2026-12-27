#pragma once

#include "uart_statemachine.hpp"
#include "host_msgs.hpp"

class uart_board_sample : public UartDevice{
public:

    struct sample {
        uint8_t sub;
        uint8_t pub;
    };

    uart_board_sample(UartStateMachine& manger, uint8_t id):UartDevice(id),manger_(manger){}

    void sendStruct(sample T){
        manger_.sendStruct(T,id_);
    };

    void onRx(const uint8_t* data, uint8_t len) override {

    };

private:
    UartStateMachine& manger_;
};

class uart_LandPicker_cmd : public UartDevice {
public:
    // 0=extend 1=align 2=lift 3=pump
    // 00 缩回 01 伸出
    // 10 中点 11 +90  12 -90
    // 20 最高 21 下降
    // 30 关泵 31 开泵
    struct Payload {
        uint8_t part;
        uint8_t cmd;
    };

    uart_LandPicker_cmd(UartStateMachine& manger, uint8_t id)
            : UartDevice(id),manger_(manger){}

    void sendStruct(Payload T){
        manger_.sendStruct(T,id_);
    };
    
    void onRx(const uint8_t* data, uint8_t len) override {
        // if(len != sizeof(Payload))return;
        // Payload p{};
        // std::memcpy(&p,data,sizeof(Payload));
        // BlockPickerCmd::Manual(p.part,p.cmd);
    };

private:
    UartStateMachine& manger_;
};

class uart_SkyAndBallPicker_cmd : public UartDevice {
public:

    struct Payload {
        uint8_t team_color;
        uint8_t part;
        bool next;
    };

    uart_SkyAndBallPicker_cmd(UartStateMachine& manger, uint8_t id)
            : UartDevice(id),manger_(manger){}

    void sendStruct(Payload T){
        manger_.sendStruct(T,id_);
    };
    
    void onRx(const uint8_t* data, uint8_t len) override {
        // if(len != sizeof(Payload))return;
        // Payload p{};
        // std::memcpy(&p,data,sizeof(Payload));
        // BlockPickerCmd::Manual(p.part,p.cmd);
    };

private:
    UartStateMachine& manger_;
};

class uart_Visual_cmd : public UartDevice {
public:

    uart_Visual_cmd(UartStateMachine& manger, uint8_t id)
            : UartDevice(id),manger_(manger){}

    void sendStruct(VisualFrame T){
        manger_.sendStruct(T,id_);
    };
    
    void onRx(const uint8_t* data, uint8_t len) override {
        // if(len != sizeof(Payload))return;
        // Payload p{};
        // std::memcpy(&p,data,sizeof(Payload));
        // BlockPickerCmd::Manual(p.part,p.cmd);
    };

private:
    UartStateMachine& manger_;
};

class uart_BoardDone : public UartDevice {
public:
    explicit uart_BoardDone(uint8_t id) : UartDevice(id) {}

    void onRx(const uint8_t* data, uint8_t len) override {
        (void)data; (void)len;
        count_++;
    }

    uint32_t getCount() const { return count_; }

private:
    volatile uint32_t count_ = 0;
};