// obstacle.cpp - 초음파 장애물 감지 프로세스 (fork()로 만든 자식 프로세스)
//
//   [main 스레드] prio 35, SCHED_FIFO
//     timer_create로 60ms마다 펄스를 받음 → 초음파 1회 측정 → 최근 win(3~5)번 중간값으로 정지/출발 판단
//     → drive 프로세스에 MsgSend(ObstacleMsg) → MsgReply(DriveReply) 받음
//
//   군집주행: drive는 정지 판단(비상 정지) 외에 중간값(median_cm)을 앞차까지 거리로 써서 ACC/CACC 제어
//     → 중간값 개수(win)를 3으로 줄여 거리 정보가 덜 늦게 함
//
//   초음파 측정 방식은 예제 ultrasonic_min.cpp, ultra_test.cpp와 같음
//     Trig = GPIO 23, Echo = GPIO 24, /dev/gpio/msg 에 MsgSend로 핀 명령, Echo 엣지는 펄스로 받음
#include "obstacle.hpp"
#include "gpio_client.hpp"
#include "ipc_msg.hpp"

#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/iomgr.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

// GPIO 클라이언트는 gpio_client.hpp

// ============================================================================
// 시간
// ============================================================================
int64_t diffNs(const timespec& a, const timespec& b) {
    return int64_t(b.tv_sec - a.tv_sec) * 1000000000LL + (b.tv_nsec - a.tv_nsec);
}
timespec nowTs() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t;
}
int64_t nowNs() {
    const timespec t = nowTs();
    return int64_t(t.tv_sec) * 1000000000LL + t.tv_nsec;
}

// 이 채널에 와 있는 펄스를 기다리지 않고 전부 버림. 버린 개수를 돌려줌
int drainPulses(int chid) {
    int n = 0;
    for (; n < 16; ++n) {
        const uint64_t t = 1000;   // 1us만 기다려 보고 없으면 끝
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &t, nullptr) == -1) break;
        _pulse p{};
        if (MsgReceivePulse(chid, &p, sizeof(p), nullptr) == -1) break;
    }
    return n;
}

// ============================================================================
// 초음파 센서 (ultra_test.cpp에서 확인한 코드)
// ============================================================================
class Ultrasonic {
public:
    struct Reading {
        int16_t res    = US_GPIO_ERR;
        float   cm     = 0.f;
        float   echoUs = 0.f;
        float   tookMs = 0.f;
        int     stale  = 0;   // 지난 측정에서 늦게 도착해서 버린 엣지 개수
    };

    static constexpr float kMinCm = 2.f;
    static constexpr float kMaxCm = 400.f;

    ~Ultrasonic() { close(); }

    bool open(unsigned trig, unsigned echo, int pulsePrio) {
        trig_ = trig;
        echo_ = echo;
        // 엣지 펄스만 받는 채널. 이 프로세스 안에서만 쓰니까 private
        chid_ = ChannelCreate(_NTO_CHF_PRIVATE);
        if (chid_ == -1) { std::perror("[US] ChannelCreate"); return false; }
        coid_ = ConnectAttach(0, 0, chid_, _NTO_SIDE_CHANNEL, 0);
        if (coid_ == -1) { std::perror("[US] ConnectAttach"); return false; }
        if (!gpio_.open()) {
            std::perror("[US] open /dev/gpio/msg failed (are you root?)");
            return false;
        }
        if (!gpio_.setDir(trig_, gpio::DIR_OUT) || !gpio_.write(trig_, 0) ||
            !gpio_.setDir(echo_, gpio::DIR_IN)  || !gpio_.setPull(echo_, gpio::PULL_OFF) ||
            !gpio_.addEdgeEvent(echo_, coid_, gpio::EDGE_BOTH, kEchoEvent, pulsePrio)) {
            std::perror("[US] GPIO setup failed");
            return false;
        }
        timespec settle{0, 100000000L};   // 100ms 안정화 (예제와 같음)
        nanosleep(&settle, nullptr);
        return true;
    }

    void close() {
        if (coid_ != -1) { ConnectDetach(coid_); coid_ = -1; }
        if (chid_ != -1) { ChannelDestroy(chid_); chid_ = -1; }
    }

    Reading measure() {
        Reading r;
        r.stale = drainPulses(chid_);    // 지난번에 못 받은 엣지가 늦게 와 있으면 먼저 버림

        const timespec t0 = nowTs();
        if (!gpio_.write(trig_, 1)) return r;
        timespec w{0, 10000L};            // 10us 이상 HIGH
        nanosleep(&w, nullptr);
        if (!gpio_.write(trig_, 0)) return r;

        timespec rise{}, fall{};
        if (!waitEdge(rise)) { r.res = US_NO_RISE; return fail(r, t0); }
        if (!waitEdge(fall)) { r.res = US_NO_FALL; return fail(r, t0); }

        r.echoUs = diffNs(rise, fall) / 1000.f;
        r.cm     = r.echoUs * kSoundCmPerUs / 2.f;
        r.tookMs = diffNs(t0, fall) / 1e6f;
        r.res    = r.cm < kMinCm ? US_NEAR : (r.cm > kMaxCm ? US_FAR : US_OK);
        return r;
    }

private:
    static constexpr int      kEchoEvent    = 1;
    static constexpr uint64_t kEdgeTimeout  = 50000000ULL;   // 50ms
    static constexpr float    kSoundCmPerUs = 0.0343f;

    // 시간 초과로 끝났을 때: 20ms 더 기다렸다가 늦게 온 엣지를 미리 버림 (다음 측정에 끼어들지 않게)
    Reading fail(Reading& r, const timespec& t0) {
        timespec w{0, 20000000L};
        nanosleep(&w, nullptr);
        r.stale += drainPulses(chid_);
        r.tookMs = diffNs(t0, nowTs()) / 1e6f;
        return r;
    }

    bool waitEdge(timespec& ts) {
        const uint64_t timeout = kEdgeTimeout;
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr) == -1)
            return false;
        _pulse p{};
        if (MsgReceivePulse(chid_, &p, sizeof(p), nullptr) == -1) return false;
        ts = nowTs();
        return p.code == _PULSE_CODE_MINAVAIL && p.value.sival_int == kEchoEvent;
    }

    unsigned     trig_ = 23, echo_ = 24;
    int          chid_ = -1, coid_ = -1;
    gpio::Client gpio_;
};

// 최근 win번(3~5) 측정의 중간값. 시간 초과는 빼고, "멀리"는 아주 먼 값, "너무 가까움"은 0으로 침
constexpr float kFar = 9999.f;
struct Recent {
    float v[5];
    int   cnt = 0, head = 0;
    int   win = 5;
    void push(const Ultrasonic::Reading& r) {
        float x;
        if (r.res == US_OK)        x = r.cm;
        else if (r.res == US_FAR)  x = kFar;
        else if (r.res == US_NEAR) x = 0.f;
        else                       x = NAN;
        v[head] = x;
        head = (head + 1) % 5;
        cnt = std::min(cnt + 1, 5);
    }
    bool median(float& out) const {
        float tmp[5];
        int k = 0;
        const int n = std::min(cnt, win);
        for (int i = 0; i < n; ++i) {                     // 가장 최근 것부터 n개
            const float x = v[(head - 1 - i + 5) % 5];
            if (!std::isnan(x)) tmp[k++] = x;
        }
        if (k < win / 2 + 1) return false;                // 절반 넘게는 쓸 만한 값이어야 믿음 (5개면 3, 3개면 2)
        for (int i = 1; i < k; ++i)
            for (int j = i; j > 0 && tmp[j - 1] > tmp[j]; --j) std::swap(tmp[j - 1], tmp[j]);
        out = tmp[k / 2];
        return true;
    }
};

volatile sig_atomic_t s_run = 1;
void onSignal(int) { s_run = 0; }

const int PULSE_TIMER = _PULSE_CODE_MINAVAIL + 1;

}  // namespace

// ============================================================================
// 프로세스 본체
// ============================================================================
int obstacleMain(const ObstacleConfig& cfg, pid_t parent, int chid)
{
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT,  &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);   // drive가 끝날 때 보내는 신호
    sigaction(SIGHUP,  &sa, nullptr);

    // 엣지 펄스를 받은 "뒤에" 시각을 찍는 방식이라, 늦게 깨면 그만큼 거리 오차가 생김 (1cm = 왕복 약 58us)
    // 그래서 측정 스레드는 control(30)보다도 높게. 대부분 펄스를 기다리며 자고 있어서 CPU는 거의 안 씀
    sched_param sp{};
    sp.sched_priority = cfg.prio;
    if (const int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
        std::printf("[US] priority %d failed (%s) - continuing with default\n", cfg.prio, std::strerror(e));

    // ---- drive 프로세스 채널에 연결 ----
    const int coid = ConnectAttach(0, parent, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) { std::perror("[US] connect to drive channel failed (ConnectAttach)"); return 1; }

    // ---- 센서 ----
    Ultrasonic us;
    if (!us.open(cfg.trig, cfg.echo, cfg.prio)) { ConnectDetach(coid); return 1; }

    // ---- 주기 타이머: timer_create → 60ms마다 이 프로세스 채널로 펄스 ----
    const int tchid = ChannelCreate(_NTO_CHF_PRIVATE);
    const int tcoid = tchid == -1 ? -1 : ConnectAttach(0, 0, tchid, _NTO_SIDE_CHANNEL, 0);
    if (tcoid == -1) { std::perror("[US] timer channel"); ConnectDetach(coid); return 1; }
    sigevent ev;
    SIGEV_PULSE_INIT(&ev, tcoid, cfg.prio, PULSE_TIMER, 0);
    timer_t timerId;
    if (timer_create(CLOCK_MONOTONIC, &ev, &timerId) == -1) {
        std::perror("[US] timer_create");
        ConnectDetach(coid);
        return 1;
    }
    const int periodMs = std::max(20, cfg.period_ms);
    itimerspec it{};
    it.it_value.tv_sec  = periodMs / 1000;
    it.it_value.tv_nsec = (long)(periodMs % 1000) * 1000000L;
    it.it_interval      = it.it_value;
    timer_settime(timerId, 0, &it, nullptr);

    std::printf("[US] started (pid %d, every %d ms, stop < %.0f cm, go when > %.0f cm for %d ms)\n",
                (int)getpid(), periodMs, cfg.stop_cm, cfg.go_cm, cfg.hold_ms);

    Recent   rec;
    rec.win = std::max(3, std::min(5, cfg.win));
    bool     obstacle   = false;
    int64_t  clearSince = 0;
    uint32_t seq        = 0;
    long     gpioErrs   = 0;
    int      noMed      = 0;     // 중간값을 못 낸 측정이 연속으로 나온 횟수
    const int kNoMedStop = 5;    // 이만큼 연속이면 정지 (60ms × 5 = 0.3초)
    int      rc         = 0;

    while (s_run) {
        _pulse p{};
        if (MsgReceivePulse(tchid, &p, sizeof(p), nullptr) == -1) {
            if (errno == EINTR) continue;          // 신호 → s_run 확인
            std::perror("[US] MsgReceivePulse");
            rc = 1;
            break;
        }
        if (p.code != PULSE_TIMER) continue;

        const Ultrasonic::Reading r = us.measure();
        rec.push(r);
        if (r.res == US_GPIO_ERR && (gpioErrs++ % 50) == 0) std::perror("[US] GPIO command failed");

        float med = -1.f;
        const bool hasMed = rec.median(med);
        const int64_t now = nowNs();

        // ---- 센서 고장 대비: 중간값을 연속으로 못 내면(Echo 선 빠짐 등) 앞을 모르는 상태라 정지 ----
        // 메시지는 계속 가니까 drive 쪽 ob_lost 감시로는 못 잡음. 다시 출발은 아래 규칙(ob_go 밖 + hold)대로
        if (!hasMed) {
            if (++noMed == kNoMedStop && !obstacle) {
                obstacle   = true;
                clearSince = 0;
                std::printf("[US] %d failed readings in a row -> STOP\n", kNoMedStop);
            }
        } else {
            noMed = 0;
        }

        // ---- 정지/출발 판단 (두 기준을 다르게 둬서 경계 근처에서 멈췄다 갔다 하지 않게) ----
        if (!obstacle) {
            if (hasMed && med < cfg.stop_cm) {
                obstacle   = true;
                clearSince = 0;
                std::printf("[US] obstacle %.1f cm -> STOP\n", med);
            }
        } else if (hasMed && med > cfg.go_cm) {
            if (clearSince == 0) clearSince = now;
            if (now - clearSince >= (int64_t)cfg.hold_ms * 1000000LL) {
                obstacle = false;
                if (med >= kFar) std::printf("[US] clear (nothing ahead) -> GO\n");
                else             std::printf("[US] clear (%.1f cm) -> GO\n", med);
            }
        } else {
            clearSince = 0;   // 아직 가깝거나 판단할 값이 부족하면 처음부터 다시 셈
        }

        // ---- drive 프로세스로 전송 (reply가 올 때까지 여기서 기다림) ----
        ObstacleMsg m{};
        m.type      = MSG_OBSTACLE;
        m.obstacle  = obstacle ? 1 : 0;
        m.status    = r.res;
        m.seq       = ++seq;
        m.dist_cm   = r.cm;
        m.median_cm = hasMed ? med : -1.f;
        m.t_ns      = now;
        DriveReply rep{};
        if (MsgSend(coid, &m, sizeof(m), &rep, sizeof(rep)) == -1) {
            if (errno == EINTR) continue;          // 신호 → s_run 확인
            if (s_run) std::perror("[US] send to drive failed -> exiting");
            break;                                 // drive가 끝났거나 채널이 없어짐
        }

        // 측정이 주기보다 오래 걸려서(시간 초과 등) 밀린 타이머 펄스는 버림 → 연달아 재지 않게
        drainPulses(tchid);
    }

    timer_delete(timerId);
    ConnectDetach(tcoid);
    ChannelDestroy(tchid);
    ConnectDetach(coid);
    std::printf("[US] exit\n");
    return rc;
}
