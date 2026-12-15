// ipc_msg.hpp - 프로세스 사이에 주고받는 메시지 (obstacle 프로세스 → drive 프로세스)
//
//   obstacle 프로세스 (초음파)                  drive 프로세스 (ipc 스레드)
//   ─────────────────────────                  ──────────────────────────
//   MsgSend(ObstacleMsg)  ───────────────────▶  MsgReceive
//        (reply 기다림)    ◀───────────────────  MsgReply(DriveReply)
//
//   - 측정할 때마다(60ms) 한 번씩 보냄
//   - 평소: "멈춰야 하는지" 판단은 obstacle 프로세스가 하고(obstacle 필드), drive는 그 결과대로 모터를 세움
//   - drive는 median_cm도 씀: 앞차까지 거리 → Follower의 ACC/CACC 차간 거리 제어 (ipc 스레드가 변화율도 계산)
//   - 보고서 "사용한 IPC 방식과 메시지 구조"에 이 파일 내용을 그대로 쓰면 됨
#pragma once
#include <cstdint>
#include <sys/iomsg.h>   // _IO_MAX

// 메시지 종류: QNX 시스템 메시지(_IO_* 계열, 0 ~ _IO_MAX)와 겹치지 않게 _IO_MAX보다 큰 값을 씀
enum : uint16_t {
    MSG_OBSTACLE = _IO_MAX + 1,   // obstacle → drive (ObstacleMsg)
};

// 초음파 1회 측정 결과
enum : int16_t {
    US_OK = 0,      // 정상
    US_FAR,         // 측정 범위(4m) 밖 → 앞에 아무것도 없음
    US_NEAR,        // 2cm보다 가까움
    US_NO_RISE,     // Echo 상승 엣지가 안 옴 (시간 초과)
    US_NO_FALL,     // Echo 하강 엣지가 안 옴 (시간 초과)
    US_GPIO_ERR,    // GPIO 명령 실패
};

// obstacle → drive (32바이트)
struct ObstacleMsg {
    uint16_t type;       // MSG_OBSTACLE
    uint16_t obstacle;   // 1: 멈춰야 함 / 0: 가도 됨
    int16_t  status;     // 방금 측정 결과 (US_*)
    int16_t  reserved;
    uint32_t seq;        // 측정 번호 (1부터 1씩 증가)
    float    dist_cm;    // 방금 잰 거리 (status가 US_OK일 때만 의미 있음)
    float    median_cm;  // 최근 win(3~5)번 중간값 = 판단에 쓴 값. 모르면 -1, 앞이 비었으면 9999
    int64_t  t_ns;       // 측정 시각 (CLOCK_MONOTONIC, ns)
};

// drive → obstacle (8바이트)
struct DriveReply {
    uint32_t ack;          // 받은 seq를 그대로 돌려줌 (잘 받았다는 확인)
    int32_t  drive_state;  // drive의 지금 상태 (0 WAIT, 1 RUN, 2 COAST, 3 LOST, 4 NOCAM, 5 OBST, 6 NOGAP)
};
