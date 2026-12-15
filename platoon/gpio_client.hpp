// gpio_client.hpp - QNX GPIO 리소스 매니저(/dev/gpio/msg) 클라이언트
//   obstacle 프로세스(초음파)가 씀
//
//   프로토콜은 QNX 공식 Raspberry-Pi-Hardware-Component-Samples의 rpi_gpio와 같음 (예제 qnx_gpio.cpp도 같음)
//     /dev/gpio/msg 에 MsgSend로 {_io_msg 헤더(type=_IO_MSG, subtype=명령, mgrid), gpio 번호, value}를 보냄
//     읽기(kRead)는 답장의 value에 0/1이 옴
//   핀 번호는 BCM 번호 (물리 핀 번호 아님)
#pragma once

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/iomgr.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <unistd.h>

namespace gpio {

constexpr unsigned kGpioCount    = 28;
constexpr unsigned kRpiGpioIomgr = _IOMGR_PRIVATE_BASE + 35;   // RPI_GPIO_IOMGR

// 명령 종류 (sys/rpi_gpio.h의 RPI_GPIO_* 순서와 같음)
enum Subtype : unsigned { kSetDirection = 0, kGetDirection, kWrite, kRead, kAddEvent, kPwmSetup, kPwmDuty, kSetPull };
enum : unsigned { DIR_IN = 0, DIR_OUT = 1 };
enum : unsigned { PULL_OFF = 0, PULL_DOWN = 1, PULL_UP = 2 };
enum : unsigned { EDGE_RISING = 1, EDGE_FALLING = 2, EDGE_BOTH = 3 };

struct Msg {
    _io_msg  header;
    unsigned gpio;
    unsigned value;
};

struct EventMsg {
    _io_msg  header;
    unsigned gpio;
    unsigned detect;
    sigevent event;
    unsigned match;
    unsigned reserved;
};

class Client {
public:
    Client() = default;
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;
    ~Client() { if (fd_ >= 0) ::close(fd_); }

    bool open() {
        fd_ = ::open("/dev/gpio/msg", O_RDWR);
        return fd_ >= 0;
    }
    bool setDir(unsigned pin, unsigned dir)   { return sendSimple(kSetDirection, pin, dir); }
    bool setPull(unsigned pin, unsigned pull) { return sendSimple(kSetPull, pin, pull); }
    bool write(unsigned pin, unsigned level)  { return sendSimple(kWrite, pin, level); }

    // 입력 핀 읽기: 답장의 value에 0/1이 옴
    bool read(unsigned pin, unsigned& level) {
        if (fd_ < 0) { errno = ENOTCONN; return false; }
        if (!valid(pin)) return false;
        Msg m{};
        initHeader(m.header, kRead);
        m.gpio  = pin;
        m.value = 1;
        if (MsgSend(fd_, &m, sizeof(m), &m, sizeof(m)) == -1) return false;
        level = m.value;
        return true;
    }

    // pin에 엣지가 생길 때마다 coid로 펄스(code=_PULSE_CODE_MINAVAIL, value=id, 우선순위 prio)가 오게 등록
    bool addEdgeEvent(unsigned pin, int coid, unsigned edge, int id, int prio) {
        if (!valid(pin)) return false;
        EventMsg m{};
        initHeader(m.header, kAddEvent);
        m.gpio   = pin;
        m.detect = edge;
        SIGEV_PULSE_INIT(&m.event, coid, prio, _PULSE_CODE_MINAVAIL, id);
        if (MsgRegisterEvent(&m.event, fd_) != 0) return false;
        return MsgSend(fd_, &m, sizeof(m), nullptr, 0) == 0;
    }

private:
    static void initHeader(_io_msg& h, unsigned subtype) {
        h.type    = _IO_MSG;
        h.subtype = subtype;
        h.mgrid   = kRpiGpioIomgr;
    }
    static bool valid(unsigned pin) {
        if (pin < kGpioCount) return true;
        errno = EINVAL;
        return false;
    }
    bool sendSimple(unsigned subtype, unsigned pin, unsigned value) {
        if (fd_ < 0) { errno = ENOTCONN; return false; }
        if (!valid(pin)) return false;
        Msg m{};
        initHeader(m.header, subtype);
        m.gpio  = pin;
        m.value = value;
        return MsgSend(fd_, &m, sizeof(m), nullptr, 0) == 0;
    }

    int fd_ = -1;
};

}  // namespace gpio
