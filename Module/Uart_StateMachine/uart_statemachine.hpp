#pragma once

#include <cstring>
#include <type_traits>

#include "UartPort.hpp"
#include "FreeRTOS.h"
#include "task.h"

static constexpr size_t kUART_DataFrameBufferSize = 10; //缓存区的有效无重数据帧数量
static constexpr size_t kUART_DataMaxLength = 64;       //数据帧中数据的最大长度

class UartDevice
{
public:
    explicit UartDevice(uint8_t id) : id_(id) {}
    virtual ~UartDevice() = default;

    virtual bool matchRx(uint8_t id) const
    {
        return id == id_;
    }
    
    virtual void onRx(const uint8_t* data, uint8_t len)
    {
        (void)data;
        (void)len;
    }

    uint8_t id_;
};

class UartStateMachine {
public:
    struct UART_DataFrame{
        uint8_t id = 0;
        uint8_t length = 0;
        uint8_t data[kUART_DataMaxLength]{0};
    };

    enum class CRC_Kind {
        CRC_MODBUS,
        CRC_ARC,
        CRC_USB,
        CRC_CCITT_FALSE,
        CRC_XMODEM,
        CRC_KERMIT,
        CRC_X25,
    };

    struct Param{
        uint8_t head[2] = {0xFF, 0xFE};
        uint8_t tail[2] = {0xFD, 0xFB};
        CRC_Kind crc_kind = CRC_Kind::CRC_MODBUS;
    };

    struct CRC_Param{
        uint16_t poly;  //多项式
        uint16_t init;  //初始值
        bool refin;  
        bool refout; 
        uint16_t xorout;
    };

    struct ErrorCounter{
        uint32_t headsign_error_count = 0;
        uint32_t length_error_count = 0;
        uint32_t crc_error_count = 0;
        uint32_t tailsign_error_count = 0;
    };

    enum class State{
        HEADSIGN_1,
        HEADSIGN_2,
        GET_ID,
        GET_LENGTH,
        PROCESSING,
        CRC_CHECKSIGN_1,
        CRC_CHECKSIGN_2,
        TAILSIGN_1,
        TAILSIGN_2
    };

    uint8_t registerDevice(UartDevice* device) {
        if (device == nullptr)
            return 1;

        for (auto* item : device_) {
            if (item == device)
                return 0;
        }

        for (auto& item : device_) {
            if (item == nullptr) {
                item = device;
                return 0;
            }
        }

        return 2;
    }

    UartStateMachine(UartPort& uart_port, Param param)
    :uart_port_(uart_port), param_(param) 
    {
        ConfigCRCParam(param_.crc_kind);
    }

    template <typename T>
    HAL_StatusTypeDef sendStruct(const T& msg,uint8_t id)
    {   
        UART_DataFrame frame{};
        if(std::is_trivially_copyable<T>::value && sizeof(T) <= kUART_DataMaxLength)
        {
            frame.id = id;
            frame.length = static_cast<uint8_t>(sizeof(T));
            std::memcpy(frame.data, &msg, sizeof(T));
        }
        else
        {
            return HAL_ERROR;
        }
        return processTxData(frame);
    }

    template <typename T>
    bool readStruct(T& msg) const
    {
        UART_DataFrame frame{};
        if(std::is_trivially_copyable<T>::value && sizeof(T) <= kUART_DataMaxLength 
            && getDataFrameBuffer(frame, T::id) && frame.length == sizeof(T))
        {
            std::memcpy(&msg, frame.data, sizeof(T));
            return true;
        }
        else
        {
            return false;
        }
    }

    HAL_StatusTypeDef processTxData(const UART_DataFrame &input_uart_dataframe)
    {
        if(input_uart_dataframe.length > sizeof(input_uart_dataframe.data) || input_uart_dataframe.length > kUART_DataMaxLength)
        {
            return HAL_ERROR;
        }
        uint8_t pack_data[8 + kUART_DataMaxLength]{};

        pack_data[0] = param_.head[0];
        pack_data[1] = param_.head[1];
        pack_data[2] = input_uart_dataframe.id;
        pack_data[3] = input_uart_dataframe.length;
        
        for(uint8_t i = 0; i < input_uart_dataframe.length; ++i)
        {
            pack_data[4 + i] = input_uart_dataframe.data[i];
        }
        pack_data[4 + input_uart_dataframe.length] = static_cast<uint8_t>(crc16_calculate(pack_data + 2, 2 + input_uart_dataframe.length) & 0x00FFU);
        pack_data[5 + input_uart_dataframe.length] = static_cast<uint8_t>((crc16_calculate(pack_data + 2, 2 + input_uart_dataframe.length) >> 8) & 0x00FFU);
        pack_data[6 + input_uart_dataframe.length] = param_.tail[0];
        pack_data[7 + input_uart_dataframe.length] = param_.tail[1];
    
        return uart_port_.writeDma(pack_data, 8 + input_uart_dataframe.length);
        
    }

    
    ErrorCounter getErrorCounters() const
    {
        return error_counter_;
    }

    using RxFrameCallback = void (*)(const UART_DataFrame&);

    void processRxData(RxFrameCallback on_frame = nullptr)
    {
        UartPort::Packet packet{};
        while (uart_port_.Read(packet)) {
            for (uint16_t i = 0; i < packet.len; ++i) {
                uint8_t byte = packet.data[i];
                switch (current_state_) {
                    case State::HEADSIGN_1:
                        if (byte == param_.head[0])
                        {
                            current_state_ = State::HEADSIGN_2;
                        }
                        else
                        {
                            error_counter_.headsign_error_count++;
                        }
                        break;
                    case State::HEADSIGN_2:
                        if (byte == param_.head[1])
                        {
                            current_state_ = State::GET_ID;
                        }
                        else{
                            if(byte == param_.head[0])
                            {
                                current_state_ = State::HEADSIGN_2;
                            }
                            else
                            {
                                current_state_ = State::HEADSIGN_1;
                                error_counter_.headsign_error_count++;
                            }
                        }
                        break;
                    case State::GET_ID:
                        packet_id_ = byte;
                        current_state_ = State::GET_LENGTH;
                        crc_data_[0] = packet_id_;
                        break;
                    case State::GET_LENGTH:
                        packet_length_ = byte;
                        current_state_ = State::PROCESSING;
                        crc_data_[1] = packet_length_;
                        data_index_ = 0;

                        if (packet_length_ > sizeof(data_)) {
                            error_counter_.length_error_count++;
                            current_state_ = State::HEADSIGN_1;
                        }
                        else if (packet_length_ == 0) {
                            current_state_ = State::CRC_CHECKSIGN_1;
                            crc_value_ = crc16_calculate(crc_data_, 2);
                        }
                        else {
                            current_state_ = State::PROCESSING;
                        }
                        break;
                    case State::PROCESSING:
                        data_[data_index_++] = byte;
                        crc_data_[2 + data_index_ - 1] = byte;

                        if (data_index_ >= packet_length_) {
                            current_state_ = State::CRC_CHECKSIGN_1;
                            crc_value_ = crc16_calculate(crc_data_, 2 + packet_length_);
                        }
                        break;

                    case State::CRC_CHECKSIGN_1:
                        if (byte == static_cast<uint8_t>(crc_value_ & 0x00FFU)) {
                            current_state_ = State::CRC_CHECKSIGN_2;
                        } else {
                            error_counter_.crc_error_count++;
                            
                            if (byte == param_.head[0])
                            {
                                current_state_ = State::HEADSIGN_2;
                            }
                            else
                            {
                                current_state_ = State::HEADSIGN_1;
                            }
                        }
                        break;
                    case State::CRC_CHECKSIGN_2:
                        if(byte == static_cast<uint8_t>((crc_value_ >> 8) & 0x00FFU)) {
                            current_state_ = State::TAILSIGN_1;
                        } else {
                            error_counter_.crc_error_count++;
                            if (byte == param_.head[0]) {
                                current_state_ = State::HEADSIGN_2;
                            }
                            else {
                                current_state_ = State::HEADSIGN_1;
                            }
                        }
                        break;
                    case State::TAILSIGN_1:
                        if (byte == param_.tail[0]) {
                            current_state_ = State::TAILSIGN_2;
                        } else {
                            error_counter_.tailsign_error_count++;
                            if(byte == param_.head[0])
                            {
                                current_state_ = State::HEADSIGN_2;
                            }
                            else
                            {
                                current_state_ = State::HEADSIGN_1;
                            }
                        }
                        break;
                    case State::TAILSIGN_2:
                        if (byte == param_.tail[1]) {
                            current_state_ = State::HEADSIGN_1;
                            framecount_++;
                            AssembleDataBuffer(packet_id_, data_, packet_length_);
                            if (on_frame != nullptr) {
                                on_frame(data_frame_buffer_[0]);
                            }
                            for (uint8_t i = 0; i < kMaxDevices; ++i) {
                                if (device_[i] == nullptr)
                                    continue;

                                if (!device_[i]->matchRx(packet_id_))
                                    continue;

                                device_[i]->onRx(data_, packet_length_);
                            }
                        }
                        else {
                            error_counter_.tailsign_error_count++;
                            if(byte == param_.head[0])
                            {
                                current_state_ = State::HEADSIGN_2;
                            }
                            else
                            {
                                current_state_ = State::HEADSIGN_1;
                            }
                        }
                        break;
                }
            }
        }
    }   

    bool getDataFrameBuffer(UART_DataFrame &output, const uint8_t id)const
    {
        taskENTER_CRITICAL();
        for(uint8_t i = 0; i < buffer_dataidcount_; ++i)
        {
            if(data_frame_buffer_[i].id == id)
            {   
                output = data_frame_buffer_[i];
                taskEXIT_CRITICAL();
                return true;
            }
        }
        taskEXIT_CRITICAL();
        return false;
    }

    void ConfigCRCParam(CRC_Kind kind)
    {
        switch (kind) {
            case CRC_Kind::CRC_MODBUS:
                crc_param_ = crc16_modbus_param_;
                break;
            case CRC_Kind::CRC_ARC:
                crc_param_ = crc16_arc_param_;
                break;
            case CRC_Kind::CRC_USB:
                crc_param_ = crc16_usb_param_;
                break;
            case CRC_Kind::CRC_CCITT_FALSE:
                crc_param_ = crc16_ccitt_false_param_;
                break;
            case CRC_Kind::CRC_XMODEM:
                crc_param_ = crc16_xmdem_param_;
                break;
            case CRC_Kind::CRC_KERMIT:
                crc_param_ = crc16_kermit_param_;
                break;
            case CRC_Kind::CRC_X25:
                crc_param_ = crc16_x25_param_;
                break;
        }
    }
private:
    UartPort& uart_port_;
    uint8_t packet_id_ = 0;
    uint8_t packet_length_ = 0;

    State current_state_ = State::HEADSIGN_1;
    Param param_;

    size_t data_index_ = 0;
    uint8_t data_[64] = {0x0000};

    static uint16_t Ref16(uint16_t data)
    {
        data = ((data & 0xFF00U) >> 8) | ((data & 0x00FFU) << 8);  // 0xFF00 挑高8位右移，0x00FF 挑低8位左移
        data = ((data & 0xF0F0U) >> 4) | ((data & 0x0F0FU) << 4);  // F=1111，挑每字节的高4位/低4位
        data = ((data & 0xCCCCU) >> 2) | ((data & 0x3333U) << 2);  // C=1100、3=0011，挑每组的2位
        data = ((data & 0xAAAAU) >> 1) | ((data & 0x5555U) << 1);  // A=1010、5=0101，挑间隔的单比特
        return data;
    }

    uint16_t crc16_calculate(const uint8_t *data, size_t len) const
    {
        uint16_t crc = 0;
        if(crc_param_.refin)
        {
            crc = Ref16(crc_param_.init);
            const uint16_t ref_poly = Ref16(crc_param_.poly);
            for(size_t i = 0; i < len; ++i) {
                crc ^= data[i];
                for (int j = 0; j < 8; ++j) {           
                    if (crc & 0x0001U)
                    {
                        crc = (crc >> 1) ^ ref_poly; 
                    }                    
                    else
                    {
                        crc >>= 1;
                    }
                }
            }
        }
        else
        {
            crc = crc_param_.init;
            for(size_t i = 0; i < len; ++i) {
                crc ^= static_cast<uint16_t>(data[i]) << 8;
                for (int j = 0; j < 8; ++j) {           
                    if (crc & 0x8000U)                    
                        crc = (crc << 1) ^ crc_param_.poly;         
                    else
                        crc <<= 1;                          
                }
            }
        }
        if (crc_param_.refin != crc_param_.refout) {
            crc = Ref16(crc);
        }
            return crc ^ crc_param_.xorout;
        }

    CRC_Param crc16_modbus_param_{0x8005, 0xFFFF, true, true, 0x0000};
    CRC_Param crc16_arc_param_{0x8005, 0x0000, true, true, 0x0000};
    CRC_Param crc16_usb_param_{0x8005, 0xFFFF, true, true, 0xFFFF};
    CRC_Param crc16_ccitt_false_param_{0x1021, 0xFFFF, false, false, 0x0000};
    CRC_Param crc16_xmdem_param_{0x1021, 0x0000, false, false, 0x0000};
    CRC_Param crc16_kermit_param_{0x1021, 0x0000, true, true, 0x0000};
    CRC_Param crc16_x25_param_{0x1021, 0xFFFF, true, true, 0xFFFF};
    
        
    uint16_t crc_value_ = 0;
    CRC_Param crc_param_ = crc16_modbus_param_;
    uint8_t crc_data_[66] = {0x0000};
    

    UART_DataFrame data_frame_buffer_[kUART_DataFrameBufferSize]{};
    uint8_t framecount_ = 0;
    uint8_t buffer_dataidcount_ = 0;

    void AssembleDataBuffer(uint8_t packet_id, const uint8_t *data, uint8_t length)
    {
        taskENTER_CRITICAL();
        UART_DataFrame frame;
        frame.id = packet_id;
        frame.length = length;
        for (uint8_t i = 0; i < length; ++i) {
            frame.data[i] = data[i];
        }
        uint8_t index = 0;

        while(index < buffer_dataidcount_) {
            if (data_frame_buffer_[index].id == packet_id) {
                break;
            }
            ++index;
        }

        if(index == buffer_dataidcount_)
        {
            if(buffer_dataidcount_ < kUART_DataFrameBufferSize)
            {
                buffer_dataidcount_++;
            }
            else
            {
                index = kUART_DataFrameBufferSize - 1;
            }
        }

        while(index > 0) {
            data_frame_buffer_[index] = data_frame_buffer_[index - 1];
            index--;
        }

        data_frame_buffer_[0] = frame;
        taskEXIT_CRITICAL();
    }

    ErrorCounter error_counter_{0, 0,
                                 0, 0};
    

    static constexpr uint8_t kMaxDevices = 24;
    UartDevice* device_[kMaxDevices]{};
};
