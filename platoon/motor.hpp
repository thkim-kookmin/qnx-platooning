// motor.hpp - Raspbot 모터/서보 (I2C /dev/i2c1, 주소 0x16)
//   주행: [0x01, 왼쪽방향, 왼쪽PWM, 오른쪽방향, 오른쪽PWM]   정지: [0x02, 0x00]   서보: [0x03, ID, 각도]
#pragma once
#include <cstdint>

class Motor {
public:
    ~Motor();
    bool open(const char* dev = "/dev/i2c1", int addr = 0x16);
    bool isOpen() const { return fd_ >= 0; }

    // 전진일 때 보내는 방향 비트 (바퀴 띄우고 확인해서 0/1 맞추기)
    void setForwardBits(int left, int right) { lfwd_ = left ? 1 : 0; rfwd_ = right ? 1 : 0; }

    // -255 ~ 255. 음수면 후진
    bool drive(int left, int right);
    bool stop();
    bool servo(int id, int angle);   // id 1: 좌우(팬), 2: 위아래(틸트) — 카메라 짐벌

private:
    bool write(const uint8_t* data, int len);
    int fd_   = -1;
    int addr_ = 0x16;
    int lfwd_ = 1, rfwd_ = 1;
};
