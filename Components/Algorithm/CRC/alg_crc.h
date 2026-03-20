//
// Created by fish on 2025/1/24.
//

#pragma once

#include <cstdint>

namespace CRC16 {
    static constexpr unsigned offset = sizeof(uint16_t);//获取uint16_t的字节数
    uint16_t calc(const uint8_t *buf, unsigned len, uint16_t crc = 0xffff);//有问题，我查手册是0xffff，不知道为什么这里是0x00ff
    template <typename T>
    //reinterpret_cast：不相关类的转化且不能用于数值类型，在本代码中的意思是，把与uint8_t不相关的T型变量内容重新解释为字节数组
    uint16_t calc(const T& res) {
        return calc(reinterpret_cast <const uint8_t *> (&res), sizeof(T) - offset);
    }
    //检测变量类型为uint8_t的队伍的校验和
    inline bool verify(const uint8_t *res, unsigned len) {
        if(len < offset) return false;
        return *reinterpret_cast<const uint16_t *>(res + len - offset) == calc(res, len - offset);
    }
    template <typename T>
    //检测变量为未知的队伍的校验和
    bool verify(const T& res) {
        if(sizeof(T) < offset) return false;
        return *reinterpret_cast <const uint16_t *> (reinterpret_cast <const uint8_t *> (&res) + sizeof(T) - offset) == calc(res);
    }
    template <typename T>
    //计算校验和并写到队伍末尾
    void append(T& res) {
        *reinterpret_cast <uint16_t *> (reinterpret_cast <uint8_t *> (&res) + sizeof(T) - offset) = calc(res);
    }
}

//与上述雷同
namespace CRC8 {
    static constexpr unsigned offset = sizeof(uint8_t);
    uint8_t calc(const uint8_t *buf, unsigned len, uint8_t crc = 0xff);
    template <typename T> uint8_t calc(const T &res) {
        return calc(reinterpret_cast<const uint8_t *>(&res), sizeof(T) - offset);
    }
    inline bool verify(const uint8_t *res, unsigned len) {
        if(len < offset) return false;
        return *(res + len - offset) == calc(res, len - offset);
    }
    template <typename T>
    bool verify(const T& res) {
        if(sizeof(T) < offset) return false;
        return *(reinterpret_cast <const uint8_t *> (&res) + sizeof(T) - offset) == calc(res);
    }
    template <typename T>
    void append(T& res) {
        *(reinterpret_cast <uint8_t *> (&res) + sizeof(T) - offset) = calc(res);
    }
}