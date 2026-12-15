// motor.cpp - 예제 motor_min.cpp와 같은 방식(devctl DCMD_I2C_SEND)으로 I2C 명령 전송
#include "motor.hpp"

#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

Motor::~Motor()
{
    if (fd_ >= 0) {
        stop();
        ::close(fd_);
    }
}

bool Motor::open(const char* dev, int addr)
{
    fd_ = ::open(dev, O_RDWR);
    if (fd_ < 0) {
        std::perror("motor: open i2c");
        return false;
    }
    addr_ = addr;
    return true;
}

bool Motor::write(const uint8_t* data, int len)
{
    if (fd_ < 0) return false;
    struct {
        i2c_send_t hdr;
        uint8_t    buf[8];
    } msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.hdr.slave.addr = (uint32_t)addr_;
    msg.hdr.slave.fmt  = I2C_ADDRFMT_7BIT;
    msg.hdr.len        = (uint32_t)len;
    msg.hdr.stop       = 1;
    std::memcpy(msg.buf, data, (size_t)len);
    int rc = devctl(fd_, DCMD_I2C_SEND, &msg, sizeof(msg.hdr) + len, nullptr);
    if (rc != EOK) {
        static int errCount = 0;
        if (errCount++ < 5) std::fprintf(stderr, "motor: i2c send failed (%s)\n", std::strerror(rc));
        return false;
    }
    return true;
}

bool Motor::drive(int left, int right)
{
    auto pwm = [](int v) { v = std::abs(v); return (uint8_t)(v > 255 ? 255 : v); };
    uint8_t cmd[5] = {
        0x01,
        (uint8_t)(left  >= 0 ? lfwd_ : !lfwd_), pwm(left),
        (uint8_t)(right >= 0 ? rfwd_ : !rfwd_), pwm(right),
    };
    return write(cmd, 5);
}

bool Motor::stop()
{
    uint8_t cmd[2] = {0x02, 0x00};
    return write(cmd, 2);
}

bool Motor::servo(int id, int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint8_t cmd[3] = {0x03, (uint8_t)id, (uint8_t)angle};
    return write(cmd, 3);
}
