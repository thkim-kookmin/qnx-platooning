// v2v.hpp - 차량 간 통신 (Leader → Follower, UDP)
//
//   Leader  [v2v_tx 스레드] 20ms마다 자기 속도 명령/상태를 V2VMsg로 sendto
//   Follower[v2v_rx 스레드] recvfrom으로 받아서 g_lead에 기록 → control 스레드가 CACC에 사용
//
//   - 두 RPi5를 같은 Wi-Fi(공유기)에 붙이고, Leader는 peer=Follower IP (또는 255.255.255.255 브로드캐스트)로 보냄
//   - 두 차의 시계는 맞춰져 있지 않으므로 "메시지가 얼마나 오래됐는지"는 Follower가 받은 시각으로만 판단
#pragma once
#include <cstdint>
#include <netinet/in.h>

enum : uint32_t { V2V_MAGIC = 0x31544C50 };   // "PLT1" (리틀엔디안)

// Leader → Follower (32바이트)
struct V2VMsg {
    uint32_t magic;      // V2V_MAGIC (다른 패킷 거르기)
    uint32_t seq;        // 1부터 1씩 증가 → Follower가 빠진 번호로 손실 개수를 셈
    int64_t  t_ns;       // Leader 시각 (CLOCK_MONOTONIC). 시계가 달라서 참고용
    int16_t  v_cmd;      // Leader가 지금 내고 있는 속도 명령 (좌우 평균 PWM) ← CACC 피드포워드
    int16_t  v_target;   // Leader 속도 패턴의 목표값 (감속/정지 전)
    int16_t  outL;       // Leader 왼쪽 PWM
    int16_t  outR;       // Leader 오른쪽 PWM
    uint8_t  state;      // Leader drive 상태 (ST_*)
    uint8_t  flags;      // bit0: Leader가 서 있음(정지/장애물/차선 놓침 등)
    uint8_t  pad[6];
};
static_assert(sizeof(V2VMsg) == 32, "V2VMsg는 32바이트");

enum : uint8_t { V2V_FLAG_STOPPED = 0x01 };

class V2VSocket {
public:
    ~V2VSocket();
    // 송신용. peer: 받는 쪽 IP 문자열 ("255.255.255.255"면 브로드캐스트)
    bool openTx(const char* peer, int port);
    // 수신용. timeoutMs마다 recv가 0을 돌려서 종료 신호를 확인할 수 있게
    bool openRx(int port, int timeoutMs);
    bool send(const V2VMsg& m);
    // 1: 받음 / 0: 시간 초과 / -1: 오류 / -2: 모양이 다른 패킷(버림)
    int  recv(V2VMsg& m);
    void close();

private:
    int         fd_ = -1;
    sockaddr_in dst_{};
};
