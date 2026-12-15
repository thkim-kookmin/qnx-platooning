// obstacle.hpp - 초음파 장애물 감지 프로세스 (main에서 fork()한 자식 프로세스가 실행)
#pragma once
#include <sys/types.h>

struct ObstacleConfig {
    float    stop_cm   = 20.f;   // 중간값이 이보다 가까우면 "멈춤"
    float    go_cm     = 30.f;   // 이보다 먼 상태가 hold_ms 동안 이어지면 "출발" (stop_cm과 차이를 둬서 경계에서 덜컹대지 않게)
    int      hold_ms   = 500;    // 장애물이 치워진 뒤 출발까지 기다리는 시간
    int      period_ms = 60;     // 측정 주기 (HC-SR04는 60ms 이상 권장)
    int      prio      = 35;     // 측정 스레드 우선순위 (SCHED_FIFO)
    int      win       = 5;      // 중간값을 낼 최근 측정 개수 (3~5). 작을수록 빠르지만 잡음에 약함 → 군집주행(ACC)은 3
    unsigned trig      = 23;     // Trig 핀 (BCM)
    unsigned echo      = 24;     // Echo 핀 (BCM)
};

// 자식 프로세스의 본체. parent 프로세스의 chid 채널에 연결해서, 측정할 때마다 ObstacleMsg를 MsgSend.
// SIGTERM/SIGINT를 받거나 drive와 연결이 끊기면 끝나고 종료 코드를 돌려줌
int obstacleMain(const ObstacleConfig& cfg, pid_t parent, int chid);
