// platoon.cpp - Fault-Tolerant Cooperative Platooning on QNX 8.0
//
//  The same binary runs on both cars; only role=leader / role=follower differs.
//  Lane detection/steering comes from our earlier lane-keeping project; lane change
//  (obstacle avoidance) was removed because platooning does not need it.
//
//  * Both roles: camera lane detection (lane) + steering (control) + ultrasonic process (obstacle, e-stop)
//  * Leader  : drives with a speed profile (prof) + [v2v_tx] sends its speed command over UDP every 20 ms
//  * Follower: [v2v_rx] receives leader messages -> [control] gap control
//              V2V alive               -> CACC (leader speed feed-forward + gap PD, target gap_c)
//              V2V lost > v2v_lost ms  -> ACC  (ultrasonic gap PID only, target ramps to gap_a)
//              v2v_ok packets in a row -> back to CACC
//              nobody ahead            -> cruise at base speed
//
//  main() fork()s into two processes right away (before threads, camera or motors are opened)
//
//  * drive process (parent) - this file
//    [camera cb] libcamapi thread. Downscales frames to gray into g_frame and signals
//    [lane]    prio 20, SCHED_RR    lane detection on every new frame -> g_lane (error)
//                                   when the leader is within near_cm, only the lower image is used
//    [control] prio 30, SCHED_FIFO  20 ms period. steering + speed (leader: profile / follower: CACC/ACC) -> I2C motors
//    [ipc]     prio 25, SCHED_FIFO  receives ultrasonic messages -> stop decision (g_obstacle) + gap (g_gap)
//    [v2v]     prio 22, SCHED_FIFO  leader: tx / follower: rx. Runs BELOW control, so a stalled
//                                   network can never delay the control period
//    [debug]   prio 8,  SCHED_OTHER status every 1 s + /tmp/lane_snap.bmp, black-box snapshots
//    [main]    config, fork, open devices, start threads, watch the child, clean up on Ctrl+C + save logs
//  * obstacle process (child) - obstacle.cpp
//    [main]    prio 35, SCHED_FIFO  ultrasonic every 60 ms -> median of last ob_win -> MsgSend
//
//  While receiving, the ipc thread inherits the sender's priority (35): QNX message-passing priority inheritance.
//
//  Fault injection: drop V2V for cut_ms starting at cut_at (leader stops sending, follower discards);
//                   repeat every cut_per ms if cut_per > 0
//  Logs: on exit /tmp/platoon_leader.csv or /tmp/platoon_follower.csv (one row per 20 ms, incl. loop lateness)
//
// Examples:
//   Follower (start first): ./platoon role=follower go=1
//   Leader                : ./platoon role=leader   go=1 peer=<FOLLOWER_IP>
//   V2V cut experiment    : ./platoon role=leader go=1 peer=<FOLLOWER_IP> cut_at=8000 cut_ms=4000
//   Speed-change experiment: ./platoon role=leader go=1 peer=<FOLLOWER_IP> prof=1 base2=40 prof_ms=3000
//   ./platoon stop  (stop motors only)   ./platoon help  (list parameters)

#include <camera/camera_api.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/neutrino.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "ipc_msg.hpp"
#include "lane.hpp"
#include "motor.hpp"
#include "obstacle.hpp"
#include "v2v.hpp"

// ============================================================================
// 설정 (실행 인자 key=value로 바꿀 수 있음 → 트랙에서 다시 빌드 안 하고 튜닝)
//  차선 주행 기본값은 수정 3차에서 맞춘 값 (go=1 base=65 kp=30 near_w=1 bias=0.1 slow=0.2 inmin=35)
// ============================================================================
struct Config {
    int   unit    = 3;      // 카메라 unit (camera_mux -u 3 과 같은 번호)
    int   flip    = 0;      // 1: 영상 180도 회전 (카메라가 거꾸로 달렸을 때)
    int   maxw    = 320;    // 처리할 영상 폭 (원본을 이 정도로 줄여서 씀)
    int   go      = 0;      // 1이어야 실제로 바퀴를 돌림 (0이면 계산/출력만)
    int   start   = 2000;   // go=1일 때 출발 전 대기(ms) — 차 내려놓을 시간
    int   base    = 65;     // Leader 기본 속도 PWM / Follower는 앞차가 없을 때 정속 주행 속도
    int   maxpwm  = 150;    // PWM 상한
    float kp      = 30.f;   // 비례 게인: 오차 1.0일 때 좌우 PWM 차이의 절반
    float kd      = 0.f;    // 미분 게인: P만으로 흔들리면 조금씩 올리기
    float kc      = 0.f;    // 코너 추가 게인: |오차|가 c_err를 넘는 만큼에 더 곱함 (직선은 그대로, 0: 끔)
    float c_err   = 0.25f;  // 이 오차부터 코너로 봄
    float ki      = 0.f;    // 적분 게인: 직선에서 한쪽(흰 선 쪽)으로 계속 붙어 가면 올리기 (0: 끔). 직선에서만 쌓임
    float ki_err  = 0.3f;   // 오차가 이보다 작을 때만 적분 (코너에서는 안 쌓음)
    float ki_max  = 10.f;   // 적분 몫 상한 (PWM)
    float slow    = 0.2f;   // Leader: 오차가 클수록 감속 (오차 1.0이면 속도*(1-slow))
    int   lost    = 1000;   // 차선을 이 시간(ms) 넘게 놓치면 정지 (그 전까지는 마지막 조향 유지하며 감속)
    int   lfwd    = 1;      // 왼쪽 바퀴 "전진" 방향 비트 (바퀴 띄우고 확인)
    int   rfwd    = 1;      // 오른쪽 바퀴 "전진" 방향 비트
    int   pan     = -1;     // 시작할 때 카메라 좌우 각도 (−1: 안 건드림)
    int   tilt    = -1;     // 시작할 때 카메라 위아래 각도 (−1: 안 건드림)
    int   dump    = 1;      // 1: /tmp/lane_snap.bmp에 1초마다 검출 결과 그림 저장
    // 직선 가속 (Leader만): 오차가 작은 상태가 fast_ms 이어지면 fast까지 천천히 올리고, 오차가 커지면(코너 진입) 바로 base로
    //  군집주행 실험에서는 Leader 속도가 패턴(prof)대로만 바뀌는 게 그래프 보기 편해서 기본은 끔
    int   fast     = 0;      // 직선 속도 PWM (0: 끔). base보다 커야 의미 있음. 수정 3차 주행값은 85
    float fast_err = 0.10f;  // 오차가 이보다 작으면 직선
    int   fast_ms  = 300;    // 직선이 이 시간(ms) 이어져야 가속 시작
    float fast_acc = 60.f;   // 가속 속도 (PWM/초). 너무 크면 출발할 때 휘청
    float fast_cm  = 100.f;  // 앞에 이보다 가까이 뭔가 있으면 가속 안 함
    int   inmin   = 35;     // 코너에서 안쪽 바퀴 최소 PWM. 이보다 낮아지면 두 바퀴를 같이 올림(차이는 유지)
                            // → 안쪽 바퀴가 멈춰서 제자리 회전하듯 도는 것 방지. 0이면 끔
    int   mtest   = 0;      // 1: 바퀴가 돌기 시작하는 PWM 찾기 (10부터 5씩 올리며 출력) → vmin 정할 때
    int   rec     = 1;      // 1: 갑자기 확 꺾거나 차선을 놓친 순간 앞뒤 프레임을 /tmp/ev1~ev5에 저장
    int   log     = 1;      // 1: 프레임마다 값을 /tmp/lane_log.csv에 기록
    // 앞차가 가까울 때 차선 검출 (회피 코드의 av_near를 이름만 바꿔서 그대로 씀)
    float near_cm  = 70.f;   // 앞차가 이보다 가까우면(cm) 차선 검출이 화면 아래쪽 노란선만 봄 (0: 끔). Follower는 거의 항상 켜짐
    float near_err = 0.3f;   // 그건 직선(지난 프레임 오차 < 이 값)에서만. 코너에서 위쪽 노란선을 버리면 코너를 늦게 봄
    // 장애물 (초음파 프로세스) = 비상 정지. Follower는 이 거리로 ACC/CACC도 함
    int   obst    = 1;      // 1: 초음파 프로세스를 띄움. Follower는 반드시 1
    float ob_stop = 12.f;   // 비상 정지: 초음파 중간값이 이보다 가까우면 정지(cm). 군집주행이라 예전(20)보다 가깝게
    float ob_go   = 18.f;   // 이보다 먼 상태가 ob_hold 동안 이어지면 재출발(cm)
    int   ob_hold = 500;    // 장애물이 치워진 뒤 재출발까지 기다리는 시간(ms)
    int   ob_ms   = 60;     // 초음파 측정 주기(ms)
    int   ob_lost = 500;    // 초음파 메시지가 이 시간(ms) 넘게 안 오면 안전하게 정지
    int   ob_win  = 3;      // 중간값 개수 (3~5). 3이면 거리 반응이 빠름
    // ---- 군집주행 ----
    char  role[16] = "leader";           // leader / follower
    char  peer[64] = "255.255.255.255";  // Leader가 보낼 곳 (Follower IP 권장. 브로드캐스트도 됨)
    int   port     = 5005;   // V2V UDP 포트
    int   v2v_hz   = 50;     // Leader 송신 주기
    int   v2v_lost = 500;    // Follower: 이 시간(ms) 넘게 V2V가 안 오면 고장으로 보고 ACC로 (핫스팟 ping 실측 130~400ms → 500)
    int   v2v_ok   = 5;      // Follower: 다시 연속 이만큼 받으면 CACC로 복귀
    int   cut_at   = 0;      // 고장 주입: 출발 후 이 시각(ms)부터
    int   cut_ms   = 0;      //            이 시간 동안 V2V 끊기 (0: 안 끊음)
    int   cut_per  = 0;      //            0이 아니면 이 주기(ms)로 반복
    // Leader 속도 패턴 (base가 기본 속도)
    int   prof     = 0;      // 0: base로 일정 / 1: base ↔ base2를 prof_ms마다 번갈아 / 2: 1과 같지만 base2 구간에 완전 정지
    int   base2    = 40;     // 패턴의 두 번째 속도
    int   prof_ms  = 3000;   // 패턴 바꾸는 주기
    // Follower 거리 제어
    float gap_c    = 25.f;   // CACC 목표 거리(cm). 통신으로 미리 알 수 있어서 가깝게
    float gap_a    = 40.f;   // ACC 목표 거리(cm). 센서만 믿으니 넓게
    float gap_ramp = 15.f;   // 목표 거리를 바꿀 때 초당 이만큼(cm/s)씩만 (모드 바뀔 때 덜컹 방지)
    float g_kp     = 2.0f;   // 거리 오차 1cm당 PWM
    float g_ki     = 1.0f;   // ACC 적분 (Leader 속도를 모르니 적분으로 찾아감)
    float g_kd     = 0.6f;   // 거리 변화율 1cm/s당 PWM (앞차가 멀어지는/다가오는 속도)
    float ff       = 1.0f;   // CACC 피드포워드: Leader 속도 명령에 곱하는 값
    float gap_emax = 30.f;   // 거리 오차 상한(cm): 앞이 비었을 때 갑자기 튀어나가지 않게
    int   c_ff     = 1;      // 1: CACC에서 초음파를 못 믿을 때(코너/앞차 놓침/값 튐) Leader 속도만 따라감
    float gap_jump = 20.f;   // 초음파 값이 한 번에 이보다 크게 바뀌면 0.3초 동안 못 믿는 값으로 봄(cm)
    float rate_max = 40.f;   // 거리 변화율 상한(cm/s): 초음파 튐 때문에 D항이 폭주하지 않게
    float gap_max  = 150.f;  // 이보다 멀면 "앞차 없음"으로 보고 base로 정속 주행
    float fslow    = 0.2f;   // Follower 곡선 감속. Leader는 코너 감속 전 속도를 보내므로 Leader의 slow와 같게
    int   vmax     = 100;    // Follower 속도 상한(PWM)
    int   vmin     = 30;     // 이보다 낮은 속도 명령은 0 (모터가 안 도는 구간. mtest=1로 확인)
    float acc_up   = 150.f;  // 속도 명령 변화 제한: 올릴 때 초당 PWM
    float acc_dn   = 400.f;  //                      내릴 때 초당 PWM (브레이크는 빨리)
    int   log_s    = 600;    // 기록할 최대 시간(s)
    LaneParams lane;

    Config() {
        // 수정 3차 주행값 (lane.hpp 기본값과 다른 것만)
        lane.near_w = 1.0f;
        lane.bias   = 0.1f;
    }
};
static Config g_cfg;

// 우선순위 (보고서의 "스레드별 우선순위/스케줄링 정책" 표에 그대로 쓰면 됨)
static const int PRIO_OBSTACLE = 35;  // obstacle 프로세스: 엣지 펄스를 받자마자 시각을 찍어야 거리 오차가 작음
static const int PRIO_CONTROL  = 30;  // 모터 명령이 늦으면 바로 차선 이탈 / 차간 거리 붕괴
static const int PRIO_IPC      = 25;  // 초음파 메시지 수신. 받는 동안은 보낸 쪽(35)을 물려받아서 바로 처리됨
static const int PRIO_V2V      = 22;  // V2V 송수신: 제어보다 낮게 → 네트워크가 막혀도 제어 주기는 그대로
static const int PRIO_LANE     = 20;  // 영상 처리: 오래 걸려도 제어를 막지 않게 control보다 낮게
static const int PRIO_DEBUG    = 8;   // 제일 낮음: 출력/파일 저장은 남는 시간에만

// ============================================================================
// 공유 데이터
// ============================================================================
static std::atomic<bool> g_running{true};
static std::atomic<bool> g_obstacle{false};   // ipc 스레드가 초음파 메시지대로 바꿈 → control이 보고 비상 정지

// obstacle 프로세스 → ipc 스레드
static int                  g_ipcChid   = -1;    // drive가 메시지를 받는 채널 (fork 전에 만듦)

// obstacle 프로세스 (초음파)
static pid_t                g_obPid     = -1;    // obstacle 프로세스 pid
static std::atomic<bool>    g_obAlive{false};    // 연결이 살아 있는지 (끊김 펄스를 받으면 false)
static std::atomic<int64_t> g_obLastNs{0};       // 마지막으로 메시지를 받은 시각
static std::atomic<int>     g_obMedMm{-1};       // 중간값(mm). -1 모름, 99990 앞이 비었음 (lane 스레드도 봄)
static std::atomic<bool>    g_obWarned{false};   // "초음파 끊김" 경고를 이미 찍었는지

// 카메라 콜백 → lane 스레드
static pthread_mutex_t g_frameMtx;
static pthread_cond_t  g_frameCv;
static GrayImage       g_frameImg;
static uint64_t        g_frameSeq = 0;
static int64_t         g_frameT   = 0;

// lane 스레드 → control 스레드
struct LaneMsg {
    bool     valid = false;
    float    error = 0.f;    // -1~+1, +면 오른쪽으로 꺾어야 함
    uint64_t seq   = 0;      // 프레임 번호
    int64_t  t_ns  = 0;      // 프레임 받은 시각
    int      th    = 0;
    int      rows  = 0;
    float    curve = 0.f;    // 앞쪽 차선이 휜 정도 (왼쪽 −)
};
static pthread_mutex_t g_laneMtx;
static LaneMsg         g_lane;

// lane 스레드 → debug 스레드 (스냅샷)
static pthread_mutex_t g_dbgMtx;
static GrayImage       g_dbgImg;
static LaneResult      g_dbgRes;
static bool            g_dbgReady = false;

// 블랙박스: lane 스레드가 최근 프레임을 계속 보관하다가, 이상한 순간이 오면 debug 스레드에 넘겨 파일로 저장
struct RecFrame {
    GrayImage  img;
    LaneResult res;
    uint64_t   seq = 0;
    int64_t    t_ns = 0;
    int        outL = 0, outR = 0, state = 0;
};
static const int       REC_BEFORE = 30;    // 이상한 순간 전 1초
static const int       REC_AFTER  = 10;    // 후 0.3초
static pthread_mutex_t g_recMtx;
static std::vector<RecFrame> g_recPending;  // debug 스레드가 저장할 프레임들
static std::string     g_recReason;
static int             g_recCount = 0;      // 이번 실행에서 저장한 이벤트 수 (최대 5)

// control 스레드 → debug 스레드 (표시용)
//  NOGAP: Follower인데 초음파로 앞차 거리를 못 잼 (측정 실패가 이어짐) → 서서히 감속
enum State { ST_WAIT, ST_RUN, ST_COAST, ST_LOST, ST_NOCAM, ST_OBST, ST_NOGAP };
static const char*       kStateName[] = {"WAIT", "RUN", "COAST", "LOST", "NOCAM", "OBST", "NOGAP"};
static std::atomic<int>  g_state{ST_WAIT};
static std::atomic<int>  g_outL{0}, g_outR{0};
static std::atomic<int>  g_fpsX10{0};

static Motor           g_motor;
static camera_handle_t g_cam = CAMERA_HANDLE_INVALID;

// ============================================================================
// 군집주행 공유 데이터
// ============================================================================
static bool    g_isLeader = true;
static int64_t g_tStart   = 0;      // 출발 시각 (start(ms) 대기 후). 고장 주입 시각의 기준

// ipc 스레드 → control: 초음파로 잰 앞차까지 거리
struct GapMsg {
    bool     valid = false;   // 중간값이 있음
    bool     far   = false;   // 앞이 비었음 (4m 밖)
    float    cm    = 0.f;     // 거리
    float    rate  = 0.f;     // 거리 변화율(cm/s). +면 멀어짐 (= 앞차가 더 빠름)
    int64_t  t_ns  = 0;       // 측정 시각
};
static pthread_mutex_t g_gapMtx;
static GapMsg          g_gap;

// v2v_rx 스레드 → control: Leader가 보낸 최신 값
struct LeadMsg {
    bool     valid  = false;
    int      v_cmd  = 0;
    int      v_tgt  = 0;
    int      state  = 0;
    int      flags  = 0;
    uint32_t seq    = 0;
    int64_t  rx_ns  = 0;      // 받은 시각 (이 차 시계)
    int      okRun  = 0;      // 끊김 없이 연속으로 받은 개수 (CACC 복귀 판단)
};
static pthread_mutex_t       g_leadMtx;
static LeadMsg               g_lead;
static std::atomic<uint32_t> g_v2vRx{0}, g_v2vLoss{0}, g_v2vDrop{0};

// control → v2v_tx / debug
enum Mode { MD_LEAD, MD_CACC, MD_ACC };
static const char*           kModeName[] = {"LEAD", "CACC", "ACC"};
static std::atomic<int>      g_mode{MD_LEAD};
static std::atomic<int>      g_vCmd{0};      // 지금 속도 명령 (좌우 평균 PWM)
static std::atomic<bool>     g_ffOnly{false}; // Follower가 지금 Leader 속도만 따라가는 중
static std::atomic<int>      g_vLong{0};     // 앞뒤 방향 속도 명령 (코너 감속·조향·inmin 전). V2V로 보내는 값
static std::atomic<int>      g_vTgt{0};      // Leader 패턴 목표 / Follower 제어기 출력
static std::atomic<int>      g_gapRefX10{0}; // 표시용 목표 거리 ×10
static std::atomic<uint32_t> g_modeSwitch{0};

// 기록: control 스레드가 미리 잡아 둔 배열에 채우고, 종료할 때 main이 파일로 씀 (주행 중 파일 쓰기 없음)
struct LogRow {
    int64_t t_ns;
    int32_t late_us;   // 제어 주기 지연: 깨어나야 할 시각보다 늦게 깬 시간(us) → 지터 그래프
    int16_t state, mode;
    int16_t L, R;
    int16_t vCmd, vLead;
    int32_t v2vAgeMs;  // 마지막 V2V 이후 지난 시간 (Leader는 -1)
    float   gap, gapRef, gapRate, laneErr;
    uint8_t cut;
};
static std::vector<LogRow>  g_log;
static std::atomic<size_t>  g_logN{0};

// ============================================================================
// 시간 도우미
// ============================================================================
static int64_t nowNs()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
static void addNs(timespec& ts, int64_t ns)
{
    ts.tv_nsec += ns;
    while (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
}
static const int64_t MS = 1000000LL;

// ============================================================================
// 카메라: 프레임 → 흑백 축소 영상
// ============================================================================
static bool toGray(const camera_buffer_t* buf, GrayImage& out, int& srcW, int& srcH)
{
    const uint8_t* base = (const uint8_t*)buf->framebuf;
    int W, H, stride, kind;   // kind 0: Y가 1바이트씩, 1: YCbYCr(2바이트마다 Y), 2: RGB 32비트
    switch (buf->frametype) {
    case CAMERA_FRAMETYPE_NV12:
        W = buf->framedesc.nv12.width; H = buf->framedesc.nv12.height;
        stride = buf->framedesc.nv12.stride; kind = 0; break;
    case CAMERA_FRAMETYPE_GRAY8:
        W = buf->framedesc.gray8.width; H = buf->framedesc.gray8.height;
        stride = buf->framedesc.gray8.stride; kind = 0; break;
    case CAMERA_FRAMETYPE_YCBYCR:
        W = buf->framedesc.ycbycr.width; H = buf->framedesc.ycbycr.height;
        stride = buf->framedesc.ycbycr.stride; kind = 1; break;
    case CAMERA_FRAMETYPE_RGB8888:
        W = buf->framedesc.rgb8888.width; H = buf->framedesc.rgb8888.height;
        stride = buf->framedesc.rgb8888.stride; kind = 2; break;
    default:
        return false;
    }
    srcW = W; srcH = H;
    if (!base || W <= 0 || H <= 0) return false;

    const int s = std::max(1, (W + g_cfg.maxw - 1) / g_cfg.maxw);   // 축소 비율
    out.w = W / s;
    out.h = H / s;
    out.px.resize((size_t)out.w * out.h);
    // 색(Cb): 노란선/흰선 구분용. NV12는 Y 평면 뒤에 Cb,Cr이 번갈아 있는 평면(가로세로 절반 해상도)
    const bool hasColor = (buf->frametype == CAMERA_FRAMETYPE_NV12 || kind == 1 || kind == 2);
    if (hasColor) out.cb.resize(out.px.size()); else out.cb.clear();
    const uint8_t* uvBase = nullptr;
    int64_t uvStride = 0;
    if (buf->frametype == CAMERA_FRAMETYPE_NV12) {
        uvBase   = base + buf->framedesc.nv12.uv_offset;
        uvStride = buf->framedesc.nv12.uv_stride;
    }
    for (int oy = 0; oy < out.h; ++oy) {
        const int sy = g_cfg.flip ? (H - 1 - oy * s) : oy * s;
        const uint8_t* row = base + (size_t)sy * stride;
        const uint8_t* uvRow = uvBase ? uvBase + (size_t)(sy / 2) * uvStride : nullptr;
        uint8_t* dst = &out.px[(size_t)oy * out.w];
        uint8_t* dcb = hasColor ? &out.cb[(size_t)oy * out.w] : nullptr;
        for (int ox = 0; ox < out.w; ++ox) {
            const int sx = g_cfg.flip ? (W - 1 - ox * s) : ox * s;
            if (kind == 0) {
                dst[ox] = row[sx];
                if (uvRow) dcb[ox] = uvRow[(sx / 2) * 2];          // U(=Cb)
            } else if (kind == 1) {
                dst[ox] = row[sx * 2];
                dcb[ox] = row[(sx / 2) * 4 + 1];                     // Y0 Cb Y1 Cr
            } else {
                const uint8_t* p = row + sx * 4;                     // B G R A
                dst[ox] = (uint8_t)((p[2] * 77 + p[1] * 150 + p[0] * 29) >> 8);
                const int cb = 128 + ((-43 * p[2] - 85 * p[1] + 128 * p[0]) >> 8);
                dcb[ox] = (uint8_t)std::max(0, std::min(255, cb));
            }
        }
    }
    return true;
}

// camapi가 프레임마다 자기 스레드에서 호출. 여기서는 짧게 복사만 하고 바로 리턴
static void onFrame(camera_handle_t, camera_buffer_t* buf, void*)
{
    static GrayImage scratch;
    static bool      reported = false;
    int W = 0, H = 0;
    if (!toGray(buf, scratch, W, H)) {
        if (!reported) {
            std::fprintf(stderr, "camera: unsupported frame type=%d\n", (int)buf->frametype);
            reported = true;
        }
        return;
    }
    if (!reported) {
        std::printf("camera: source %dx%d type=%d -> processing %dx%d\n", W, H, (int)buf->frametype, scratch.w, scratch.h);
        reported = true;
    }
    pthread_mutex_lock(&g_frameMtx);
    std::swap(g_frameImg, scratch);   // 복사 대신 버퍼 교환
    g_frameSeq++;
    g_frameT = nowNs();
    pthread_cond_signal(&g_frameCv);
    pthread_mutex_unlock(&g_frameMtx);
}

static bool startCamera()
{
    // 예제(camera_imx708_min)처럼 읽기 전용으로 먼저 시도하고, 안 되면 읽기/쓰기로
    camera_error_t err = camera_open((camera_unit_t)g_cfg.unit, CAMERA_MODE_RO, &g_cam);
    if (err == CAMERA_EOK) {
        err = camera_start_viewfinder(g_cam, onFrame, nullptr, nullptr);
        if (err == CAMERA_EOK) {
            std::printf("camera: unit %d started (RO)\n", g_cfg.unit);
            return true;
        }
        std::fprintf(stderr, "camera: RO viewfinder failed err=%d -> retrying RW\n", (int)err);
        camera_close(g_cam);
        g_cam = CAMERA_HANDLE_INVALID;
    }
    err = camera_open((camera_unit_t)g_cfg.unit, CAMERA_MODE_RW, &g_cam);
    if (err != CAMERA_EOK) {
        std::fprintf(stderr, "camera_open failed err=%d (if camera_mux is running, stop it and retry)\n", (int)err);
        g_cam = CAMERA_HANDLE_INVALID;
        return false;
    }
    camera_set_vf_mode(g_cam, CAMERA_VFMODE_VIDEO);
    err = camera_start_viewfinder(g_cam, onFrame, nullptr, nullptr);
    if (err != CAMERA_EOK) {
        std::fprintf(stderr, "camera_start_viewfinder failed err=%d\n", (int)err);
        camera_close(g_cam);
        g_cam = CAMERA_HANDLE_INVALID;
        return false;
    }
    std::printf("camera: unit %d started (RW)\n", g_cfg.unit);
    return true;
}

static void stopCamera()
{
    if (g_cam == CAMERA_HANDLE_INVALID) return;
    camera_stop_viewfinder(g_cam);
    camera_close(g_cam);
    g_cam = CAMERA_HANDLE_INVALID;
}

// ============================================================================
// lane 스레드: 새 프레임 기다림 → 차선 검출 → 결과 공유
// ============================================================================
static void* laneThread(void*)
{
    LaneDetector det(g_cfg.lane);
    GrayImage    img;
    uint64_t     last   = 0;
    int          frames = 0;
    int64_t      tFps   = nowNs();

    // 블랙박스용
    std::vector<RecFrame> ring(REC_BEFORE + REC_AFTER);
    int         head = 0, filled = 0;       // 링버퍼 위치 / 채워진 수
    int         after = -1;                 // 이상한 순간 이후 남은 프레임 수 (-1: 대기 중)
    std::string reason;
    float       prevErr = 0.f;
    bool        prevValid = false;
    int         invalidRun = 0, cooldown = 0;

    FILE* logf = nullptr;
    if (g_cfg.log) {
        logf = std::fopen("/tmp/lane_log.csv", "w");
        if (logf) {
            setvbuf(logf, nullptr, _IOFBF, 1 << 16);
            std::fprintf(logf, "seq,t_ms,valid,glitch,raw_err,err,rows,th,L,R,state,mode,us_mm\n");
        }
    }
    const int64_t t0 = nowNs();

    while (g_running) {
        pthread_mutex_lock(&g_frameMtx);
        while (g_running && g_frameSeq == last) {
            timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            addNs(ts, 200 * MS);                 // 프레임이 안 와도 종료 신호는 확인하도록
            pthread_cond_timedwait(&g_frameCv, &g_frameMtx, &ts);
        }
        if (!g_running) { pthread_mutex_unlock(&g_frameMtx); break; }
        std::swap(img, g_frameImg);
        last = g_frameSeq;
        const int64_t tFrame = g_frameT;
        pthread_mutex_unlock(&g_frameMtx);

        {   // 앞차가 near_cm 안에 있으면 화면 아래쪽 노란선만 봄 (앞차의 노란 바퀴를 노란선으로 착각하지 않게)
            //  Follower는 앞차를 25~40cm 뒤에서 따라가니 직선에서는 거의 항상 켜짐
            const int mm = g_obMedMm.load();
            // 직선(지난 프레임 오차가 작음)일 때만. 코너에서는 초음파가 트랙 밖 벽 등을 잡아도 켜지면 안 됨
            //  → 반시계 코너의 안쪽 선이 노란선이라, 위쪽 노란선을 버리면 코너를 늦게 보고 확 꺾음
            const bool straight = prevValid && std::fabs(prevErr) < g_cfg.near_err;
            det.setNearCut(g_cfg.obst && g_cfg.near_cm > 0 && straight && mm >= 0 && mm < (int)(g_cfg.near_cm * 10.f));
        }
        LaneResult r = det.process(img);         // 락 밖에서 처리 (카메라 콜백을 막지 않음)

        pthread_mutex_lock(&g_laneMtx);
        g_lane.valid = r.valid;
        g_lane.error = r.error;
        g_lane.seq   = last;
        g_lane.t_ns  = tFrame;
        g_lane.th    = r.threshold;
        g_lane.rows  = r.rows_used;
        g_lane.curve = r.valid ? r.curve : 0.f;
        pthread_mutex_unlock(&g_laneMtx);

        ++frames;
        const int64_t now = nowNs();
        if (now - tFps >= 1000 * MS) {
            g_fpsX10 = (int)(frames * 10LL * 1000 * MS / (now - tFps));
            frames = 0;
            tFps   = now;
        }

        // 디버그 스냅샷: debug 스레드가 가져갈 때까지 하나만 보관. 락이 잡혀 있으면 기다리지 않고 건너뜀
        if (g_cfg.dump && pthread_mutex_trylock(&g_dbgMtx) == 0) {
            if (!g_dbgReady) { g_dbgImg = img; g_dbgRes = r; g_dbgReady = true; }
            pthread_mutex_unlock(&g_dbgMtx);
        }

        // 프레임별 기록 (버퍼에 모았다가 한 번에 씀 → 거의 안 느려짐)
        if (logf)
            std::fprintf(logf, "%llu,%lld,%d,%d,%.3f,%.3f,%d,%d,%d,%d,%s,%s,%d\n",
                         (unsigned long long)last, (long long)((tFrame - t0) / MS), (int)r.valid, (int)r.glitch,
                         r.raw_error, r.error, r.rows_used, r.threshold, g_outL.load(), g_outR.load(),
                         kStateName[g_state.load()], kModeName[g_mode.load()], g_obMedMm.load());

        if (g_cfg.rec) {
            RecFrame& f = ring[head];
            f.img = img; f.res = r; f.seq = last; f.t_ns = tFrame;
            f.outL = g_outL.load(); f.outR = g_outR.load(); f.state = g_state.load();
            head = (head + 1) % (int)ring.size();
            filled = std::min(filled + 1, (int)ring.size());

            // 이상한 순간 감지 (반시계 주행이라 오른쪽으로 크게 꺾을 일은 거의 없음)
            if (after < 0 && cooldown == 0 && g_recCount < 5) {
                char why[96] = "";
                if (r.glitch)
                    std::snprintf(why, sizeof why, "glitch (raw %+.2f, prev %+.2f)", r.raw_error, prevErr);
                else if (!r.yellow && r.valid && prevValid && std::fabs(r.error - prevErr) > 0.35f)
                    std::snprintf(why, sizeof why, "error jump %+.2f -> %+.2f", prevErr, r.error);
                else if (!r.yellow && r.valid && r.error > 0.35f)
                    std::snprintf(why, sizeof why, "hard right turn (err %+.2f)", r.error);
                else if (!r.valid && invalidRun == 5)
                    std::snprintf(why, sizeof why, "lane lost (rows %d)", r.rows_used);
                if (why[0]) { reason = why; after = REC_AFTER; }
            }
            if (after > 0) --after;
            if (after == 0 && filled == (int)ring.size()) {
                // 링버퍼를 시간 순서대로 꺼내 debug 스레드에 넘김 (파일 쓰기는 거기서)
                std::vector<RecFrame> out;
                out.reserve(ring.size());
                for (int i = 0; i < (int)ring.size(); ++i) out.push_back(std::move(ring[(head + i) % ring.size()]));
                pthread_mutex_lock(&g_recMtx);
                if (g_recPending.empty()) { g_recPending.swap(out); g_recReason = reason; ++g_recCount; }
                pthread_mutex_unlock(&g_recMtx);
                after = -1; cooldown = 60; filled = 0;
            }
            if (cooldown > 0) --cooldown;
        }
        invalidRun = r.valid ? 0 : invalidRun + 1;
        if (r.valid) { prevErr = r.error; prevValid = true; }
        else if (invalidRun > 3) prevValid = false;
    }
    if (logf) std::fclose(logf);
    return nullptr;
}

// 블랙박스 프레임 저장: 원본(재현용 .bin)과 검출 그림(.bmp), 값 목록(info.txt)
static void saveRecEvent(const std::vector<RecFrame>& fr, const std::string& why, int id)
{
    char dir[64];
    std::snprintf(dir, sizeof dir, "/tmp/ev%d", id);
    mkdir(dir, 0777);
    char path[128];
    std::snprintf(path, sizeof path, "%s/info.txt", dir);
    FILE* inf = std::fopen(path, "w");
    if (inf) {
        std::fprintf(inf, "reason: %s\n", why.c_str());
        std::fprintf(inf, "idx seq t_ms valid glitch raw_err err rows th L R state\n");
    }
    for (size_t i = 0; i < fr.size(); ++i) {
        const RecFrame& f = fr[i];
        if (f.img.w <= 0) continue;
        std::snprintf(path, sizeof path, "%s/f%02zu.bmp", dir, i);
        saveDebugBmp(path, f.img, f.res, g_cfg.lane);
        std::snprintf(path, sizeof path, "%s/f%02zu.bin", dir, i);
        if (FILE* b = std::fopen(path, "wb")) {
            const int32_t hdr[4] = {0x454E414C /* "LANE" */, f.img.w, f.img.h, f.img.cb.empty() ? 0 : 1};
            std::fwrite(hdr, sizeof hdr, 1, b);
            std::fwrite(f.img.px.data(), 1, f.img.px.size(), b);
            if (!f.img.cb.empty()) std::fwrite(f.img.cb.data(), 1, f.img.cb.size(), b);
            std::fclose(b);
        }
        if (inf)
            std::fprintf(inf, "%2zu %llu %lld %d %d %+.3f %+.3f %d %d %d %d %s\n", i, (unsigned long long)f.seq,
                         (long long)(f.t_ns / MS), (int)f.res.valid, (int)f.res.glitch, f.res.raw_error, f.res.error,
                         f.res.rows_used, f.res.threshold, f.outL, f.outR, kStateName[f.state]);
    }
    if (inf) std::fclose(inf);
    std::printf(">>> black box saved: %s (%s)\n", dir, why.c_str());
}

// ============================================================================
// control 스레드: 20ms 주기로 조향(차선 오차) + 속도(Leader 패턴 / Follower CACC·ACC) → 좌/우 PWM
// ============================================================================
static int clampPwm(float v)
{
    const int m = g_cfg.maxpwm;
    int i = (int)std::lround(v);
    return i > m ? m : (i < -m ? -m : i);
}

// 초음파 메시지가 제때 오고 있는지
static bool obstacleFresh(int64_t now)
{
    const int64_t last = g_obLastNs.load();
    return g_obAlive && last != 0 && now - last <= (int64_t)g_cfg.ob_lost * MS;
}

// 비상 정지해야 하는지 (모드와 상관없이)
// 초음파 프로세스와 연결이 끊겼거나 메시지가 ob_lost 넘게 안 오면 (프로세스가 죽거나 멈춤) 앞을 모르는 상태라 안전하게 멈춤
static bool obstacleStop(int64_t now)
{
    if (!g_cfg.obst) return false;
    if (!obstacleFresh(now)) return true;           // 첫 측정 결과가 오기 전에도 출발하지 않음
    return g_obstacle;
}

// 초음파 프로세스를 더는 못 믿게 됐을 때 (죽었거나 연결이 끊김). 경고는 한 번만
static void obstacleLost(const char* why)
{
    g_obAlive = false;
    if (g_running && !g_obWarned.exchange(true))
        std::printf("!!! obstacle process %s -> stopping\n", why);
}

// 고장 주입 구간인지 (cut_at부터 cut_ms 동안, cut_per마다 반복)
static bool v2vCut(int64_t now)
{
    if (g_cfg.cut_ms <= 0 || g_tStart == 0) return false;
    int64_t t = now - (g_tStart + (int64_t)g_cfg.cut_at * MS);
    if (t < 0) return false;
    if (g_cfg.cut_per > 0) t %= (int64_t)g_cfg.cut_per * MS;
    return t < (int64_t)g_cfg.cut_ms * MS;
}

// Leader 속도 패턴 (출발 후 경과 시간 → 목표 PWM)
static float leaderProfile(int64_t sinceStart)
{
    if (g_cfg.prof == 0 || g_cfg.prof_ms <= 0) return (float)g_cfg.base;
    const int64_t k = (sinceStart / ((int64_t)g_cfg.prof_ms * MS)) % 2;
    if (k == 0) return (float)g_cfg.base;
    return g_cfg.prof == 2 ? 0.f : (float)g_cfg.base2;
}

// ---------------------------------------------------------------------------
// Follower 거리 제어기
//   CACC: v = ff·v_leader + kp·e + kd·ė          (Leader 속도를 통신으로 미리 앎)
//   ACC : v = kp·e + I + kd·ė,  I += ki·e·dt      (Leader 속도를 모르니 적분으로 찾아감)
//   e = 거리 − 목표 거리, ė = 거리 변화율
//   CACC 동안 I를 "지금 출력과 같아지게" 계속 맞춰 둠 → ACC로 넘어가는 순간 속도가 튀지 않음 (bumpless transfer)
//   앞이 비어 있으면(gap_max 밖) base 속도로 정속 주행 (일반 ACC의 설정 속도)
// ---------------------------------------------------------------------------
struct FollowCtl {
    int     mode   = MD_ACC;
    float   gapRef = 0.f;
    float   I      = 0.f;
    float   e = 0.f, rate = 0.f, gap = -1.f;
    int     vLead  = -1;
    int64_t ageMs  = -1;
    bool    noGap  = false;
    bool    ffOnly = false;      // 이번 주기에 Leader 속도만 따라갔는지 (화면 표시용)
    float   lastCm = -1.f;       // 직전 초음파 값 (튐 감지)
    int64_t lastT  = 0;
    int64_t jumpUntil = 0;       // 이 시각까지는 초음파 값을 못 믿음
    float   goodCm = -1.f;       // 마지막으로 믿을 만했던 거리

    void reset() { I = 0.f; }

    // vOut: 지난 주기의 실제 속도 명령(변화 제한 후). 돌려주는 값: 이번 목표 속도(제한 전)
    // laneErr: 차선 오차 (|오차| > c_err면 코너 → 초음파가 앞차를 놓치기 쉬움)
    float update(int64_t now, float dt, float vOut, float laneErr)
    {
        pthread_mutex_lock(&g_leadMtx);
        const LeadMsg ld = g_lead;
        pthread_mutex_unlock(&g_leadMtx);
        pthread_mutex_lock(&g_gapMtx);
        const GapMsg gp = g_gap;
        pthread_mutex_unlock(&g_gapMtx);

        // ---- 모드 결정 (고장 감지) ----
        ageMs = ld.valid ? (now - ld.rx_ns) / MS : -1;
        const bool fresh = ld.valid && ageMs <= g_cfg.v2v_lost;
        int want = mode;
        if (mode == MD_CACC && !fresh)                                want = MD_ACC;    // 끊김 → Fallback
        else if (mode == MD_ACC && fresh && ld.okRun >= g_cfg.v2v_ok) want = MD_CACC;   // 안정적으로 복구됨
        if (want != mode) {
            std::printf(">>> %s -> %s (V2V %s, last rx %lld ms ago)\n", kModeName[mode], kModeName[want],
                        want == MD_ACC ? "lost" : "recovered", (long long)ageMs);
            mode = want;
            ++g_modeSwitch;
        }
        vLead = fresh ? ld.v_cmd : -1;

        // ---- 목표 거리: 모드에 맞게 천천히 바꿈 ----
        const float target = mode == MD_CACC ? g_cfg.gap_c : g_cfg.gap_a;
        if (gapRef <= 0.f) gapRef = target;
        const float step = g_cfg.gap_ramp * dt;
        if (gapRef < target) gapRef = std::min(target, gapRef + step);
        else                 gapRef = std::max(target, gapRef - step);

        // ---- 거리 측정값 ----
        noGap = !gp.valid || now - gp.t_ns > 300 * MS;
        if (noGap) {
            // 앞이 안 보임(측정 실패가 이어짐) → 아는 게 없으니 서서히 감속 (control에서 NOGAP 상태로 표시)
            gap = -1.f; e = 0.f; rate = 0.f;
            I = std::max(0.f, vOut - g_cfg.acc_dn * dt);
            return I;
        }
        const bool far = gp.far || gp.cm > g_cfg.gap_max;
        // 초음파 값이 갑자기 크게 바뀌면(코너에서 옆 벽을 보거나 앞차를 놓침) 잠깐 못 믿는 값으로 봄
        if (gp.t_ns != lastT) {
            const float cmNow = far ? 9999.f : gp.cm;
            if (lastCm >= 0.f && std::fabs(cmNow - lastCm) > g_cfg.gap_jump) jumpUntil = now + 300 * MS;
            lastCm = cmNow;
            lastT  = gp.t_ns;
        }
        const bool jump   = now < jumpUntil;
        const bool corner = std::fabs(laneErr) > g_cfg.c_err;
        if (!far && !jump) goodCm = gp.cm;
        if (far) { gap = gp.far ? 9999.f : gp.cm; e = g_cfg.gap_emax; rate = 0.f; }
        else if (jump && goodCm > 0.f) { gap = goodCm; e = std::min(goodCm - gapRef, g_cfg.gap_emax); rate = 0.f; }
        else     { gap = gp.cm; e = std::min(gp.cm - gapRef, g_cfg.gap_emax); rate = gp.rate; }
        rate = std::max(-g_cfg.rate_max, std::min(g_cfg.rate_max, rate));

        // ---- 제어 ----
        float v;
        ffOnly = false;
        if (mode == MD_CACC) {
            if (g_cfg.c_ff && (far || jump || corner)) {
                // 초음파를 못 믿는 구간: 통신으로 받은 Leader 속도만 따라감 (ACC는 이걸 못 함 → CACC의 장점)
                v = g_cfg.ff * (float)ld.v_cmd;
                ffOnly = true;
            } else {
                v = g_cfg.ff * (float)ld.v_cmd + g_cfg.g_kp * e + g_cfg.g_kd * rate;
            }
            I = vOut - g_cfg.g_kp * e - g_cfg.g_kd * rate;   // ACC로 바뀌어도 이어지게
        } else {
            const float Inext = I + g_cfg.g_ki * e * dt;
            v = g_cfg.g_kp * e + Inext + g_cfg.g_kd * rate;
            // anti-windup: 출력이 이미 상한/0에 붙어 있으면 그 방향으로는 더 쌓지 않음
            if (!((v > g_cfg.vmax && e > 0) || (v < 0 && e < 0))) I = Inext;
        }
        // 앞차 없음 → base로 정속. 적분도 거기에 맞춰 둠 (앞차가 다시 보일 때 튀지 않게)
        if (far && !ffOnly && v > (float)g_cfg.base) {
            v = (float)g_cfg.base;
            I = std::min(I, (float)g_cfg.base - g_cfg.g_kp * e);
        }
        I = std::max(-(float)g_cfg.vmax, std::min((float)g_cfg.vmax, I));
        return v;
    }
};

static void* controlThread(void*)
{
    const int64_t period  = 20 * MS;
    const float   dt      = 0.02f;
    timespec      next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    // 조향 (수정 3차 그대로)
    uint64_t  lastSeq  = 0;
    float     prevE    = 0.f, dE = 0.f;
    float     integ    = 0.f;     // 오차 적분 (직선에서만 쌓음)
    int64_t   prevT    = 0;
    int64_t   lastGood = 0;
    float     steer    = 0.f, slowK = 1.f;
    bool      moving   = false;
    int       stopCnt  = 0;
    // 속도
    float     vOut     = 0.f;     // 변화 제한까지 거친 실제 속도 명령
    float     boost    = 0.f;     // Leader 직선 가속분 (패턴 속도 위에 더하는 PWM)
    int64_t   fastT    = 0;       // 직선(오차 < fast_err)이 시작된 시각
    FollowCtl fc;
    const float slowCfg = g_isLeader ? g_cfg.slow : g_cfg.fslow;

    while (g_running) {
        addNs(next, period);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);   // 절대 시각 주기 → 오차 누적 없음
        const int64_t now  = nowNs();
        const int64_t late = now - ((int64_t)next.tv_sec * 1000000000LL + next.tv_nsec);   // 늦게 깬 시간

        pthread_mutex_lock(&g_laneMtx);
        const LaneMsg s = g_lane;
        pthread_mutex_unlock(&g_laneMtx);

        // ---- 조향: 새 프레임 결과가 왔을 때만 PID 계산 ----
        if (s.seq != lastSeq) {
            lastSeq = s.seq;
            if (s.valid) {
                float d = 0.f, dtS = 0.f;
                if (prevT != 0 && s.t_ns > prevT && s.t_ns - prevT < 200 * MS) {
                    dtS = (float)(s.t_ns - prevT) * 1e-9f;
                    d = (s.error - prevE) / dtS;
                }
                dE    = 0.7f * dE + 0.3f * d;            // 미분값은 잡음이 커서 살짝 평활화
                prevE = s.error;
                prevT = s.t_ns;
                lastGood = now;
                // 적분(ki): 직선에서 한쪽으로 계속 치우쳐 가는 것(모터 좌우 힘 차이로 생기는 쏠림)을 서서히 지움
                //  오차가 작을 때(직선)만 쌓고, 코너에서는 쌓지도 지우지도 않음(쏠림 보정값 유지)
                if (g_cfg.ki != 0.f && dtS > 0.f && std::fabs(s.error) < g_cfg.ki_err) {
                    integ += s.error * dtS;
                    const float lim = g_cfg.ki_max / std::fabs(g_cfg.ki);      // 적분 몫이 ki_max(PWM)를 넘지 않게
                    integ = std::max(-lim, std::min(lim, integ));
                }
                const float iTerm = std::copysign(g_cfg.ki, g_cfg.kp) * integ;
                steer = g_cfg.kp * s.error + g_cfg.kd * dE + iTerm;
                // 코너: 오차가 c_err를 넘는 부분만 kc를 더 곱해서 더 확 꺾음. 직선(작은 오차)은 kp 그대로
                const float over = std::fabs(s.error) - g_cfg.c_err;
                if (g_cfg.kc != 0.f && over > 0.f) steer += std::copysign(g_cfg.kc * over, g_cfg.kp * s.error);
                slowK = 1.f - slowCfg * std::min(1.f, std::fabs(s.error));
            } else {
                prevT = 0;
                dE    = 0.f;
            }
        }

        // ---- Follower 거리 제어 (상태 판단에 NOGAP이 필요해서 먼저) ----
        float vRaw = 0.f;
        if (!g_isLeader) {
            vRaw = fc.update(now, dt, vOut, s.valid ? s.error : 0.f);
            g_mode = fc.mode;
            g_ffOnly = fc.ffOnly;
            g_gapRefX10 = (int)std::lround(fc.gapRef * 10.f);
        } else {
            g_mode = MD_LEAD;
        }

        // ---- 상태 ----
        int st;
        const bool camAlive = s.seq != 0 && now - s.t_ns < 300 * MS;
        if (!camAlive)                                              st = ST_NOCAM;
        else if (obstacleStop(now))                                 st = ST_OBST;
        else if (lastGood == 0 || now - lastGood > g_cfg.lost * MS) st = ST_LOST;
        else if (now < g_tStart)                                    st = ST_WAIT;
        else if (!g_isLeader && fc.noGap)                           st = ST_NOGAP;
        else                                                        st = s.valid ? ST_RUN : ST_COAST;

        // ---- Leader 속도: 패턴 + 직선 가속 ----
        if (g_isLeader) {
            const float vp = now < g_tStart ? 0.f : leaderProfile(now - g_tStart);
            //  직선이 fast_ms 이어지고 앞이 비어 있으면 fast까지 fast_acc 속도로 올림. 조건이 깨지면 바로 0
            const bool straightNow = st == ST_RUN && vp > 0.f && std::fabs(s.error) < g_cfg.fast_err;
            if (straightNow) { if (fastT == 0) fastT = now; } else fastT = 0;
            const int  mmF   = g_obMedMm.load();
            const bool clear = !g_cfg.obst || (mmF >= 0 && mmF >= (int)(g_cfg.fast_cm * 10.f));
            const float room = (float)(g_cfg.fast) - vp;
            if (g_cfg.fast > 0 && room > 0.f && straightNow && clear && now - fastT >= g_cfg.fast_ms * MS)
                boost = std::min(room, boost + g_cfg.fast_acc * dt);
            else
                boost = 0.f;
            vRaw = vp + boost;
        }
        if (!g_isLeader && vRaw > (float)g_cfg.vmax) vRaw = (float)g_cfg.vmax;
        if (vRaw < 0.f) vRaw = 0.f;

        // ---- 속도 명령 변화 제한 (가속은 천천히, 감속은 빨리). 서 있어야 하는 상태면 바로 0 ----
        const bool canMove = (st == ST_RUN || st == ST_COAST || st == ST_NOGAP);
        if (!canMove) {
            vOut = 0.f;
            fc.reset();
        } else {
            const float up = g_cfg.acc_up * dt, dn = g_cfg.acc_dn * dt;
            vOut = std::max(vOut - dn, std::min(vOut + up, vRaw));
        }

        // ---- 바퀴 ----
        int L = 0, R = 0;
        float b = vOut * slowK;
        if (st == ST_COAST) b *= 0.6f;                         // 차선을 잠깐 놓치면 마지막 조향 유지 + 감속
        if (canMove && vOut >= (float)g_cfg.vmin) {            // 속도 목표가 모터 불동구간이면 세움. 조향·COAST 감속으로는 안 세움 (inmin이 바닥 보정)
            float l = b + steer, rr = b - steer;
            // 안쪽 바퀴가 inmin 아래로 떨어지면(=모터가 멈추는 구간) 두 바퀴를 같은 만큼 올린다.
            // 좌우 차이(=도는 정도)는 그대로라서, 안쪽 바퀴가 멈춘 채 끌려가지 않고 굴러가며 돈다
            if (g_cfg.inmin > 0) {
                const float lo = std::min(l, rr);
                if (lo < g_cfg.inmin) { l += g_cfg.inmin - lo; rr += g_cfg.inmin - lo; }
            }
            L = clampPwm(l);
            R = clampPwm(rr);
        }
        g_state = st;
        g_outL  = L;
        g_outR  = R;
        g_vCmd  = (L + R) / 2;
        g_vLong = canMove ? (int)std::lround(vOut) : 0;
        g_vTgt  = (int)std::lround(vRaw);

        if (g_cfg.go && g_motor.isOpen()) {
            if (L != 0 || R != 0) {
                g_motor.drive(L, R);
                moving = true;
            } else if (moving || ++stopCnt >= 25) {          // 멈출 때 한 번 + 0.5초마다 한 번 더
                g_motor.stop();
                moving  = false;
                stopCnt = 0;
            }
        }

        // ---- 기록 (미리 잡아 둔 배열에 채우기만. 파일 쓰기는 종료 후) ----
        const size_t n = g_logN.load(std::memory_order_relaxed);
        if (n < g_log.size()) {
            LogRow& r = g_log[n];
            r.t_ns     = now;
            r.late_us  = (int32_t)(late / 1000);
            r.state    = (int16_t)st;
            r.mode     = (int16_t)g_mode.load();
            r.L        = (int16_t)L;
            r.R        = (int16_t)R;
            r.vCmd     = (int16_t)((L + R) / 2);
            r.vLead    = (int16_t)(g_isLeader ? -1 : fc.vLead);
            r.v2vAgeMs = (int32_t)(g_isLeader ? -1 : fc.ageMs);
            r.gap      = g_isLeader ? -1.f : fc.gap;
            r.gapRef   = g_isLeader ? -1.f : fc.gapRef;
            r.gapRate  = g_isLeader ? 0.f : fc.rate;
            r.laneErr  = s.error;
            r.cut      = v2vCut(now) ? 1 : 0;
            g_logN.store(n + 1, std::memory_order_release);
        }
    }
    if (g_motor.isOpen()) g_motor.stop();
    return nullptr;
}

// ============================================================================
// V2V 스레드
// ============================================================================
// Leader: v2v_hz 주기로 지금 속도 명령/상태를 보냄. 고장 주입 구간이면 안 보냄
static void* v2vTxThread(void* arg)
{
    V2VSocket* sock   = (V2VSocket*)arg;
    const int64_t per = (int64_t)(1000 / std::max(1, g_cfg.v2v_hz)) * MS;
    timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    uint32_t seq = 0;
    bool     wasCut = false;
    long     fails  = 0;
    while (g_running) {
        addNs(next, per);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
        const int64_t now = nowNs();
        const bool cut = v2vCut(now);
        if (cut != wasCut) {
            std::printf(">>> [FAULT] V2V tx %s\n", cut ? "STOPPED" : "resumed");
            wasCut = cut;
        }
        if (cut) continue;
        V2VMsg m{};
        m.magic    = V2V_MAGIC;
        m.seq      = ++seq;
        m.t_ns     = now;
        m.v_cmd    = (int16_t)g_vLong.load();   // 바퀴 평균이 아니라 앞뒤 속도 명령 (코너에서 inmin 때문에 부풀지 않게)
        m.v_target = (int16_t)g_vTgt.load();
        m.outL     = (int16_t)g_outL.load();
        m.outR     = (int16_t)g_outR.load();
        m.state    = (uint8_t)g_state.load();
        m.flags    = (m.outL == 0 && m.outR == 0) ? V2V_FLAG_STOPPED : 0;
        if (sock->send(m)) g_v2vRx++;                  // Leader에서는 보낸 개수로 씀
        else if ((fails++ % 50) == 0) std::perror("[v2v] send failed");
    }
    return nullptr;
}

// Follower: 받은 값을 g_lead에 기록. 고장 주입 구간이면 받은 걸 버림
static void* v2vRxThread(void* arg)
{
    V2VSocket* sock    = (V2VSocket*)arg;
    uint32_t   lastSeq = 0;
    bool       wasCut  = false;
    while (g_running) {
        V2VMsg m;
        const int rc = sock->recv(m);
        const int64_t now = nowNs();
        const bool cut = v2vCut(now);
        if (cut != wasCut) {
            std::printf(">>> [FAULT] V2V rx %s\n", cut ? "BLOCKED" : "resumed");
            wasCut = cut;
        }
        if (rc == 0 || rc == -2) continue;           // 시간 초과(종료 확인) / 다른 패킷
        if (rc < 0) {
            if (g_running) std::perror("[v2v] recv error");
            usleep(100 * 1000);
            continue;
        }
        if (cut) { g_v2vDrop++; continue; }
        g_v2vRx++;
        pthread_mutex_lock(&g_leadMtx);
        if (lastSeq != 0 && m.seq > lastSeq + 1) g_v2vLoss += m.seq - lastSeq - 1;
        const bool continuous = g_lead.valid && now - g_lead.rx_ns <= (int64_t)g_cfg.v2v_lost * MS;
        g_lead.okRun = continuous ? g_lead.okRun + 1 : 1;
        g_lead.valid = true;
        g_lead.v_cmd = m.v_cmd;
        g_lead.v_tgt = m.v_target;
        g_lead.state = m.state;
        g_lead.flags = m.flags;
        g_lead.seq   = m.seq;
        g_lead.rx_ns = now;
        pthread_mutex_unlock(&g_leadMtx);
        lastSeq = m.seq;
    }
    return nullptr;
}

// ============================================================================
// ipc 스레드: obstacle 프로세스가 보낸 메시지 받기 (MsgReceive → 처리 → MsgReply)
//   메시지 맨 앞 type으로 종류를 확인하고, 보낸 프로세스 pid도 확인 (모르는 프로세스가 보낸 건 거절)
// ============================================================================
static void* ipcThread(void*)
{
    union {
        uint16_t      type;    // 메시지 맨 앞 2바이트 = 종류
        struct _pulse pulse;   // 커널이 보내는 펄스 (연결 끊김 알림)
        ObstacleMsg   ob;      // obstacle 프로세스 → MSG_OBSTACLE
    } msg;

    const pid_t obPid = g_obPid;                     // 스레드를 만들기 전에 fork가 끝나 있음
    int obScoid = -1;                                // 끊김 펄스에는 scoid만 와서, 메시지를 받을 때 기억해 둠

    while (g_running) {
        // 200ms 안에 아무것도 안 오면 한 번 깨서 종료 신호를 확인
        const uint64_t timeout = 200 * MS;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr);
        struct _msg_info info;
        const auto rcvid = MsgReceive(g_ipcChid, &msg, sizeof(msg), &info);
        if (rcvid == -1) {
            if (errno == ETIMEDOUT || errno == EINTR) continue;
            break;                                          // 채널이 없어짐 (종료 중)
        }

        if (rcvid == 0) {                                   // 펄스
            if (msg.pulse.code == _PULSE_CODE_DISCONNECT) {
                // obstacle 프로세스가 죽어서 연결이 모두 끊김. _NTO_CHF_DISCONNECT 채널은 scoid를 직접 정리해야 함
                const int scoid = msg.pulse.scoid;
                ConnectDetach(scoid);
                usleep(100 * 1000);                         // Ctrl+C로 다 같이 끝나는 중이면 경고는 안 찍음
                if (scoid == obScoid)      { obScoid = -1; obstacleLost("disconnected"); }
                // 메시지를 한 번도 못 보내고 죽은 경우는 main의 waitpid가 잡음
            }
            continue;
        }

        const size_t len = (size_t)info.msglen;
        DriveReply rep{};
        rep.drive_state = g_state.load();

        if (msg.type == MSG_OBSTACLE && len >= sizeof(ObstacleMsg) && info.pid == obPid) {
            obScoid = info.scoid;
            const ObstacleMsg& m = msg.ob;
            // ---- 차간 거리 (Follower ACC/CACC용) ----
            {
                static float   prevCm = -1.f;
                static int64_t prevT  = 0;
                static float   rate   = 0.f;
                GapMsg g;
                g.t_ns = m.t_ns;
                if (m.median_cm < 0.f) {                           // 판단할 값이 부족함
                    g.valid = false;
                    prevCm  = -1.f;
                } else if (m.median_cm >= 9999.f) {                // 앞이 비었음
                    g.valid = true;
                    g.far   = true;
                    g.cm    = 9999.f;
                    prevCm  = -1.f;
                    rate    = 0.f;
                } else {
                    g.valid = true;
                    g.cm    = m.median_cm;
                    if (prevCm >= 0.f && m.t_ns > prevT) {
                        const float dts = (float)(m.t_ns - prevT) * 1e-9f;
                        const float r   = (m.median_cm - prevCm) / dts;
                        rate = 0.6f * rate + 0.4f * r;            // 초음파 미분은 잡음이 커서 평활화
                    }
                    prevCm = m.median_cm;
                    prevT  = m.t_ns;
                    g.rate = rate;
                }
                pthread_mutex_lock(&g_gapMtx);
                g_gap = g;
                pthread_mutex_unlock(&g_gapMtx);
            }
            g_obstacle = m.obstacle != 0;
            g_obLastNs = nowNs();
            g_obAlive  = true;
            g_obMedMm  = m.median_cm < 0 ? -1 : (int)std::lround(std::min(m.median_cm, 9999.f) * 10.f);
            rep.ack = m.seq;
            MsgReply(rcvid, EOK, &rep, sizeof(rep));
        } else {
            MsgError(rcvid, ENOSYS);                        // 모르는 메시지(또는 모르는 프로세스)는 오류로 돌려보냄
        }
    }
    return nullptr;
}

// ============================================================================
// debug 스레드: 1초마다 상태 출력 + 스냅샷 저장
// ============================================================================
static void* debugThread(void*)
{
    GrayImage  img;
    LaneResult res;
    int        tick = 0;
    while (g_running) {
        usleep(200 * 1000);

        // 블랙박스 이벤트가 넘어왔으면 저장 (우선순위 제일 낮은 스레드라 주행에 영향 없음)
        std::vector<RecFrame> ev;
        std::string why;
        int id = 0;
        pthread_mutex_lock(&g_recMtx);
        if (!g_recPending.empty()) { ev.swap(g_recPending); why = g_recReason; id = g_recCount; }
        pthread_mutex_unlock(&g_recMtx);
        if (!ev.empty()) saveRecEvent(ev, why, id);

        if (++tick < 5) continue;
        tick = 0;

        pthread_mutex_lock(&g_laneMtx);
        const LaneMsg s = g_lane;
        pthread_mutex_unlock(&g_laneMtx);

        char us[24] = "";
        if (g_cfg.obst) {
            const int mm = g_obMedMm.load();
            if (!g_obAlive || g_obLastNs.load() == 0) std::snprintf(us, sizeof us, " | US none");
            else if (mm < 0)                          std::snprintf(us, sizeof us, " | US --");
            else if (mm >= 99990)                     std::snprintf(us, sizeof us, " | US far");
            else                                      std::snprintf(us, sizeof us, " | US %.1fcm", mm / 10.0);
        }
        std::printf("[%4.1ffps] %-6s lane=%s err=%+.2f th=%3d rows=%2d | L=%4d R=%4d%s%s\n",
                    g_fpsX10 / 10.0, kStateName[g_state.load()], s.valid ? "OK " : "---", s.error,
                    s.th, s.rows, g_outL.load(), g_outR.load(), us, g_cfg.go ? "" : "  (go=0: motors off)");

        // 군집주행 상태 한 줄
        if (g_isLeader) {
            std::printf("        [LEADER] v_tgt=%3d v_cmd=%3d send=%3d | V2V sent %u%s\n", g_vTgt.load(), g_vCmd.load(), g_vLong.load(),
                        g_v2vRx.load(), v2vCut(nowNs()) ? " (FAULT: tx stopped)" : "");
        } else {
            pthread_mutex_lock(&g_leadMtx);
            const LeadMsg ld = g_lead;
            pthread_mutex_unlock(&g_leadMtx);
            pthread_mutex_lock(&g_gapMtx);
            const GapMsg gp = g_gap;
            pthread_mutex_unlock(&g_gapMtx);
            char gapS[24], ageS[24];
            if (!gp.valid)   std::snprintf(gapS, sizeof gapS, "--");
            else if (gp.far) std::snprintf(gapS, sizeof gapS, "far");
            else             std::snprintf(gapS, sizeof gapS, "%.1f", gp.cm);
            if (!ld.valid)   std::snprintf(ageS, sizeof ageS, "none");
            else             std::snprintf(ageS, sizeof ageS, "%lldms ago", (long long)((nowNs() - ld.rx_ns) / MS));
            std::printf("        [%-4s]%s gap=%s/%.1fcm rate=%+.0f | v=%3d lead=%3d | V2V rx %u lost %u blocked %u (%s) switches %u\n",
                        kModeName[g_mode.load()], g_ffOnly.load() ? " FF" : "", gapS, g_gapRefX10 / 10.0, gp.rate, g_vCmd.load(),
                        ld.valid ? ld.v_cmd : -1, g_v2vRx.load(), g_v2vLoss.load(), g_v2vDrop.load(), ageS,
                        g_modeSwitch.load());
        }

        bool got = false;
        pthread_mutex_lock(&g_dbgMtx);
        if (g_dbgReady) { std::swap(img, g_dbgImg); res = g_dbgRes; g_dbgReady = false; got = true; }
        pthread_mutex_unlock(&g_dbgMtx);
        if (got) saveDebugBmp("/tmp/lane_snap.bmp", img, res, g_cfg.lane);   // 느린 파일 쓰기는 락 밖에서
    }
    return nullptr;
}

// ============================================================================
// 설정 파싱
// ============================================================================
struct Param { const char* key; char type; void* ptr; const char* help; int size; };   // type 's'는 문자열(size = 버퍼 크기)
static Param kParams[] = {
    // ---- 공통 (차선 주행) ----
    {"unit",    'i', &g_cfg.unit,           "camera unit number"},
    {"flip",    'i', &g_cfg.flip,           "1: rotate image 180 deg"},
    {"maxw",    'i', &g_cfg.maxw,           "processing image width (px)"},
    {"go",      'i', &g_cfg.go,             "1: actually drive the motors"},
    {"start",   'i', &g_cfg.start,          "wait before start (ms)"},
    {"base",    'i', &g_cfg.base,           "leader speed PWM / follower cruise speed when nothing ahead"},
    {"maxpwm",  'i', &g_cfg.maxpwm,         "PWM limit"},
    {"kp",      'f', &g_cfg.kp,             "steering P gain (negative if steering is reversed)"},
    {"kd",      'f', &g_cfg.kd,             "steering D gain"},
    {"kc",      'f', &g_cfg.kc,             "extra corner gain above c_err (0: off, straights unchanged)"},
    {"c_err",   'f', &g_cfg.c_err,          "error above this = corner (for kc)"},
    {"ki",      'f', &g_cfg.ki,             "steering I gain, straights only (0: off)"},
    {"ki_err",  'f', &g_cfg.ki_err,         "integrate only when |err| below this"},
    {"ki_max",  'f', &g_cfg.ki_max,         "max I contribution (PWM)"},
    {"slow",    'f', &g_cfg.slow,           "leader: slow down in curves, 0..1"},
    {"lost",    'i', &g_cfg.lost,           "stop after lane lost this long (ms)"},
    {"lfwd",    'i', &g_cfg.lfwd,           "left forward direction bit 0/1"},
    {"rfwd",    'i', &g_cfg.rfwd,           "right forward direction bit 0/1"},
    {"pan",     'i', &g_cfg.pan,            "camera pan angle (-1: keep)"},
    {"tilt",    'i', &g_cfg.tilt,           "camera tilt angle (-1: keep)"},
    {"dump",    'i', &g_cfg.dump,           "1: save /tmp/lane_snap.bmp"},
    {"fast",    'i', &g_cfg.fast,           "leader straight speed PWM (0: off)"},
    {"fast_err",'f', &g_cfg.fast_err,       "error below this = straight (for fast)"},
    {"fast_ms", 'i', &g_cfg.fast_ms,        "straight this long before speeding up (ms)"},
    {"fast_acc",'f', &g_cfg.fast_acc,       "speed-up rate (PWM per second)"},
    {"fast_cm", 'f', &g_cfg.fast_cm,        "no speed-up if something closer than this (cm)"},
    {"inmin",   'i', &g_cfg.inmin,          "min inner wheel PWM in corners (0: off)"},
    {"mtest",   'i', &g_cfg.mtest,          "1: motor test, find the PWM where wheels start (-> vmin)"},
    {"rec",     'i', &g_cfg.rec,            "1: save frames around odd moments (/tmp/ev*)"},
    {"log",     'i', &g_cfg.log,            "1: write /tmp/lane_log.csv"},
    {"roi_top", 'f', &g_cfg.lane.roi_top,   "ROI top (fraction of height)"},
    {"roi_bot", 'f', &g_cfg.lane.roi_bot,   "ROI bottom (fraction of height)"},
    {"step",    'i', &g_cfg.lane.row_step,  "scan every N rows"},
    {"th",      'i', &g_cfg.lane.th,        "brightness threshold (0: auto)"},
    {"th_min",  'i', &g_cfg.lane.th_min,    "auto threshold minimum"},
    {"th_max",  'i', &g_cfg.lane.th_max,    "auto threshold maximum (floor glare off the mat)"},
    {"min_run", 'i', &g_cfg.lane.min_run,   "min line width (px)"},
    {"lane_w",  'f', &g_cfg.lane.lane_w0,   "initial lane width (fraction of width)"},
    {"bias",    'f', &g_cfg.lane.bias,      "lane position offset: - right (outer), + left (inner)"},
    {"yside",   'i', &g_cfg.lane.yside,     "yellow line side: -1 left, +1 right, 0 no color"},
    {"cb_th",   'i', &g_cfg.lane.cb_th,     "Cb below this = yellow"},
    {"near_w",  'f', &g_cfg.lane.near_w,    "weight of near rows"},
    {"max_br",  'f', &g_cfg.lane.max_bright,"max bright fraction per row (skip stop lines)"},
    {"jump",    'f', &g_cfg.lane.jump,      "drop rows that jump from neighbors (0: off)"},
    {"gate",    'f', &g_cfg.lane.gate,      "search near last frame lines only (0: off)"},
    {"glitch",  'f', &g_cfg.lane.glitch,    "ignore sudden error jumps above this (0: off)"},
    {"glare",   'f', &g_cfg.lane.glare,     "bright blob wider than lane width x this = floor glare, ignored (0: off)"},
    {"ycolor",  'i', &g_cfg.lane.ycolor,    "1: find yellow line by color only (0: brightness+color, default)"},
    {"ybot",    'f', &g_cfg.lane.ybot,      "car ahead near: use only this bottom part of ROI for yellow"},
    {"near_cm", 'f', &g_cfg.near_cm,        "car ahead closer than this (cm): yellow from bottom rows only (0: off)"},
    {"near_err",'f', &g_cfg.near_err,       "...only when |lane err| below this (straight)"},
    // ---- 초음파 (비상 정지 + 차간 거리) ----
    {"obst",    'i', &g_cfg.obst,           "1: obstacle process (ultrasonic). follower needs 1"},
    {"ob_stop", 'f', &g_cfg.ob_stop,        "emergency stop when closer than this (cm)"},
    {"ob_go",   'f', &g_cfg.ob_go,          "go again when farther than this (cm)"},
    {"ob_hold", 'i', &g_cfg.ob_hold,        "wait after clear before going (ms)"},
    {"ob_ms",   'i', &g_cfg.ob_ms,          "ultrasonic period (ms)"},
    {"ob_lost", 'i', &g_cfg.ob_lost,        "stop if no obstacle message this long (ms)"},
    {"ob_win",  'i', &g_cfg.ob_win,         "ultrasonic median window 3..5"},
    // ---- 군집주행 ----
    {"role",    's', g_cfg.role,            "leader / follower", (int)sizeof(g_cfg.role)},
    {"peer",    's', g_cfg.peer,            "leader sends to this IP (follower IP or 255.255.255.255)", (int)sizeof(g_cfg.peer)},
    {"port",    'i', &g_cfg.port,           "V2V UDP port"},
    {"v2v_hz",  'i', &g_cfg.v2v_hz,         "leader send rate (Hz)"},
    {"v2v_lost",'i', &g_cfg.v2v_lost,       "follower: no V2V this long (ms) -> ACC"},
    {"v2v_ok",  'i', &g_cfg.v2v_ok,         "follower: this many in a row -> back to CACC"},
    {"cut_at",  'i', &g_cfg.cut_at,         "fault injection: start at this time after start (ms)"},
    {"cut_ms",  'i', &g_cfg.cut_ms,         "fault injection: cut V2V this long (ms, 0: off)"},
    {"cut_per", 'i', &g_cfg.cut_per,        "fault injection: repeat period (ms, 0: once)"},
    {"prof",    'i', &g_cfg.prof,           "leader speed pattern 0: const, 1: base<->base2, 2: base<->stop"},
    {"base2",   'i', &g_cfg.base2,          "leader pattern second speed"},
    {"prof_ms", 'i', &g_cfg.prof_ms,        "leader pattern switch period (ms)"},
    {"gap_c",   'f', &g_cfg.gap_c,          "CACC target gap (cm)"},
    {"gap_a",   'f', &g_cfg.gap_a,          "ACC target gap (cm)"},
    {"gap_ramp",'f', &g_cfg.gap_ramp,       "target gap change rate (cm/s)"},
    {"g_kp",    'f', &g_cfg.g_kp,           "gap P (PWM per cm)"},
    {"g_ki",    'f', &g_cfg.g_ki,           "gap I, ACC only (PWM per cm*s)"},
    {"g_kd",    'f', &g_cfg.g_kd,           "gap D (PWM per cm/s)"},
    {"ff",      'f', &g_cfg.ff,             "CACC feedforward ratio"},
    {"c_ff",    'i', &g_cfg.c_ff,           "1: CACC follows leader speed only when gap is unreliable (corner/far/jump)"},
    {"gap_jump",'f', &g_cfg.gap_jump,       "gap change bigger than this = unreliable for 0.3 s (cm)"},
    {"rate_max",'f', &g_cfg.rate_max,       "gap rate limit (cm/s)"},
    {"gap_emax",'f', &g_cfg.gap_emax,       "max gap error (cm)"},
    {"gap_max", 'f', &g_cfg.gap_max,        "farther than this = no car ahead -> cruise at base (cm)"},
    {"fslow",   'f', &g_cfg.fslow,          "follower: slow down in curves, 0..1"},
    {"vmax",    'i', &g_cfg.vmax,           "follower speed limit (PWM)"},
    {"vmin",    'i', &g_cfg.vmin,           "speed below this = 0 (motor dead zone)"},
    {"acc_up",  'f', &g_cfg.acc_up,         "speed-up limit (PWM/s)"},
    {"acc_dn",  'f', &g_cfg.acc_dn,         "slow-down limit (PWM/s)"},
    {"log_s",   'i', &g_cfg.log_s,          "max log time (s)"},
};

static void printParams()
{
    for (const Param& p : kParams) {
        if (p.type == 'i')      std::printf("  %-8s = %-6d %s\n", p.key, *(int*)p.ptr, p.help);
        else if (p.type == 's') std::printf("  %-8s = %-6s %s\n", p.key, (const char*)p.ptr, p.help);
        else                    std::printf("  %-8s = %-6.2f %s\n", p.key, *(float*)p.ptr, p.help);
    }
}

static bool parseArgs(int argc, char** argv)
{
    for (int i = 1; i < argc; ++i) {
        const char* eq = std::strchr(argv[i], '=');
        if (!eq) { std::fprintf(stderr, "unknown argument: %s (use key=value)\n", argv[i]); return false; }
        const size_t klen = (size_t)(eq - argv[i]);
        bool found = false;
        for (Param& p : kParams) {
            if (std::strlen(p.key) == klen && std::strncmp(p.key, argv[i], klen) == 0) {
                if (p.type == 'i')      *(int*)p.ptr = std::atoi(eq + 1);
                else if (p.type == 's') std::snprintf((char*)p.ptr, (size_t)p.size, "%s", eq + 1);
                else                    *(float*)p.ptr = (float)std::atof(eq + 1);
                found = true;
                break;
            }
        }
        if (!found) { std::fprintf(stderr, "unknown setting: %s\n", argv[i]); return false; }
    }
    return true;
}

// ============================================================================
// main
// ============================================================================
static void onSignal(int) { g_running = false; }

static pthread_t startThread(void* (*fn)(void*), int prio, int policy, const char* name, void* arg = nullptr)
{
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);   // 이걸 해야 아래 값이 적용됨
    pthread_attr_setschedpolicy(&attr, policy);
    sched_param sp;
    std::memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    pthread_attr_setschedparam(&attr, &sp);

    pthread_t tid;
    int rc = pthread_create(&tid, &attr, fn, arg);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        std::fprintf(stderr, "%s: priority %d failed (%s) -> using default\n", name, prio, std::strerror(rc));
        rc = pthread_create(&tid, nullptr, fn, arg);
        if (rc != 0) { std::fprintf(stderr, "%s thread create failed\n", name); std::exit(1); }
    }
    pthread_setname_np(tid, name);   // pidin에서 이름으로 보임
    return tid;
}

// ============================================================================
// obstacle 프로세스 띄우기 / 끝내기
// ============================================================================
// 자식 프로세스 하나 끝내기: SIGTERM → 최대 1초 기다림 → 그래도 안 끝나면 SIGKILL
static void stopChild(pid_t& pid)
{
    if (pid <= 0) return;
    kill(pid, SIGTERM);                            // 자식은 신호를 받으면 루프를 빠져나와 스스로 끝남
    for (int i = 0; i < 20 && pid > 0; ++i) {
        if (waitpid(pid, nullptr, WNOHANG) == pid) pid = -1;
        else usleep(50 * 1000);
    }
    if (pid > 0) {
        kill(pid, SIGKILL);
        waitpid(pid, nullptr, 0);
        pid = -1;
    }
}

// 자식 프로세스(obstacle) 끝내고 채널 정리
static void stopChildProcesses()
{
    stopChild(g_obPid);
    if (g_ipcChid != -1) {
        ChannelDestroy(g_ipcChid);
        g_ipcChid = -1;
    }
}

// 반드시 스레드·카메라·모터를 열기 전에 불러야 함.
// (스레드가 여러 개인 상태에서 fork하면 자식에는 fork를 부른 스레드 하나만 남아서 꼬임)
static bool startObstacleProcess()
{
    // drive가 메시지를 받을 채널
    //  - 자식(다른 프로세스)이 붙어야 하니 _NTO_CHF_PRIVATE는 쓰면 안 됨 (쓰면 ConnectAttach가 EPERM)
    //  - _NTO_CHF_DISCONNECT: 자식이 죽어서 연결이 끊기면 커널이 펄스로 알려 줌
    g_ipcChid = ChannelCreate(_NTO_CHF_DISCONNECT);
    if (g_ipcChid == -1) {
        std::perror("ChannelCreate failed (are you root? to drive without the obstacle process: obst=0)");
        return false;
    }

    ObstacleConfig oc;
    oc.stop_cm   = g_cfg.ob_stop;
    oc.go_cm     = std::max(g_cfg.ob_go, g_cfg.ob_stop);
    oc.hold_ms   = g_cfg.ob_hold;
    oc.period_ms = g_cfg.ob_ms;
    oc.prio      = PRIO_OBSTACLE;
    oc.win       = g_cfg.ob_win;

    const pid_t parent = getpid();
    std::fflush(nullptr);                // 버퍼에 남은 출력이 자식에서 한 번 더 찍히지 않게
    const pid_t pid = fork();
    if (pid == -1) {
        std::perror("fork failed");
        ChannelDestroy(g_ipcChid);
        g_ipcChid = -1;
        return false;
    }
    if (pid == 0) {
        // ---- 자식 프로세스: 여기서 초음파 일만 하고 끝. 아래 부모 코드로는 절대 안 내려감 ----
        // _exit: 부모한테 물려받은 전역 객체 소멸자, atexit 함수를 실행하지 않고 바로 끝냄
        _exit(obstacleMain(oc, parent, g_ipcChid));
    }

    // ---- 부모 프로세스 ----
    g_obPid     = pid;
    g_obAlive   = true;
    std::atexit(stopChildProcesses);    // 중간에 return 1로 끝나도 자식을 정리하게
    std::printf("obstacle process started: drive pid %d, obstacle pid %d\n", (int)parent, (int)pid);
    return true;
}

// 종료할 때 기록 파일 쓰기 (주행 중에는 control 스레드가 배열만 채움)
static void writeLog()
{
    const size_t n = g_logN.load(std::memory_order_acquire);
    if (n == 0) return;
    char path[64];
    std::snprintf(path, sizeof path, "/tmp/platoon_%s.csv", g_isLeader ? "leader" : "follower");
    FILE* f = std::fopen(path, "w");
    if (!f) { std::perror("log file"); return; }
    std::fprintf(f, "t_ms,late_us,state,mode,cut,L,R,v_cmd,v_lead,v2v_age_ms,gap_cm,gap_ref_cm,gap_rate,lane_err\n");
    const int64_t t0 = g_log[0].t_ns;
    int32_t worst = 0;
    double  sum = 0;
    for (size_t i = 0; i < n; ++i) {
        const LogRow& r = g_log[i];
        std::fprintf(f, "%.1f,%d,%s,%s,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.3f\n", (r.t_ns - t0) / 1e6, r.late_us,
                     kStateName[r.state], kModeName[r.mode], r.cut, r.L, r.R, r.vCmd, r.vLead, r.v2vAgeMs, r.gap,
                     r.gapRef, r.gapRate, r.laneErr);
        worst = std::max(worst, r.late_us);
        sum += r.late_us;
    }
    std::fclose(f);
    std::printf("log saved: %s (%zu rows, control period lateness avg %.0f us / max %d us, CACC<->ACC switches %u)\n",
                path, n, sum / n, worst, g_modeSwitch.load());
}

int main(int argc, char** argv)
{
    setvbuf(stdout, nullptr, _IOLBF, 0);

    if (argc > 1 && std::strcmp(argv[1], "stop") == 0) {
        if (!g_motor.open()) return 1;
        g_motor.stop();
        std::puts("motor stop sent");
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "help") == 0) {
        std::puts("usage: platoon role=leader|follower [key=value ...] | stop | help\ndefaults:");
        printParams();
        return 0;
    }
    if (!parseArgs(argc, argv)) return 1;
    if (std::strcmp(g_cfg.role, "leader") == 0)        g_isLeader = true;
    else if (std::strcmp(g_cfg.role, "follower") == 0) g_isLeader = false;
    else { std::fprintf(stderr, "role must be leader or follower\n"); return 1; }
    if (!g_isLeader && !g_cfg.obst && !g_cfg.mtest) {
        std::fprintf(stderr, "follower measures the gap with the ultrasonic sensor -> needs obst=1\n");
        return 1;
    }
    std::printf("=== platoon settings (%s) ===\n", g_isLeader ? "LEADER" : "FOLLOWER");
    printParams();
    if (!g_isLeader && g_cfg.ob_stop >= g_cfg.gap_c)
        std::puts("! ob_stop >= gap_c: follower will emergency-stop before reaching the CACC gap");

    // 프로세스 나누기: 스레드·카메라·모터를 열기 전에 해야 함
    if (g_cfg.obst && !g_cfg.mtest && !startObstacleProcess()) return 1;

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT,  &sa, nullptr);   // Ctrl+C
    sigaction(SIGTERM, &sa, nullptr);   // slay
    sigaction(SIGHUP,  &sa, nullptr);   // ssh 끊김 (Wi-Fi 끊겨도 멈추게)

    pthread_mutex_init(&g_frameMtx, nullptr);   // QNX mutex는 기본이 우선순위 상속
    pthread_mutex_init(&g_laneMtx, nullptr);
    pthread_mutex_init(&g_dbgMtx, nullptr);
    pthread_mutex_init(&g_recMtx, nullptr);
    pthread_mutex_init(&g_gapMtx, nullptr);
    pthread_mutex_init(&g_leadMtx, nullptr);
    g_log.resize((size_t)std::max(1, g_cfg.log_s) * 50);   // 20ms마다 한 줄. 미리 잡아서 주행 중 메모리 할당 없음
    if (g_cfg.rec && std::system("rm -rf /tmp/ev1 /tmp/ev2 /tmp/ev3 /tmp/ev4 /tmp/ev5") != 0) {}   // 지난 실행 기록 지우기
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_frameCv, &ca);
    pthread_condattr_destroy(&ca);

    // 모터: 열기 실패해도 go=0이면 인식만 계속
    if (g_motor.open()) {
        g_motor.setForwardBits(g_cfg.lfwd, g_cfg.rfwd);
        g_motor.stop();
        // 서보: stop 직후 바로 보내면 보드가 놓칠 수 있어서 잠깐 쉬고 3번 보냄. 실패하면 알려 줌
        for (int k = 0; k < 3 && (g_cfg.pan >= 0 || g_cfg.tilt >= 0); ++k) {
            usleep(50 * 1000);
            if (g_cfg.pan  >= 0 && !g_motor.servo(1, g_cfg.pan))  std::fprintf(stderr, "servo pan write failed\n");
            usleep(20 * 1000);
            if (g_cfg.tilt >= 0 && !g_motor.servo(2, g_cfg.tilt)) std::fprintf(stderr, "servo tilt write failed\n");
        }
        if (g_cfg.pan >= 0 || g_cfg.tilt >= 0) std::printf("servo: pan=%d tilt=%d sent\n", g_cfg.pan, g_cfg.tilt);
    } else if (g_cfg.go) {
        std::fprintf(stderr, "cannot open motor -> exiting (use go=0 to test vision only)\n");
        return 1;
    }

    if (g_cfg.mtest) {
        // 바닥에 놓고 실행: 차가 처음 움직이기 시작할 때 찍힌 PWM이 모터가 실제로 도는 최소값
        if (!g_motor.isOpen()) return 1;
        std::puts("motor test: raising PWM. note the value when the car starts moving (Ctrl+C to stop)");
        for (int pwm = 10; pwm <= 60 && g_running; pwm += 5) {
            std::printf("PWM %d\n", pwm);
            g_motor.drive(pwm, pwm);
            usleep(700 * 1000);
        }
        g_motor.stop();
        std::puts("motor test done");
        return 0;
    }

    // 초음파 메시지는 카메라보다 먼저 받기 시작 (자식이 MsgSend에서 오래 기다리지 않게)
    pthread_t tIpc = 0;
    if (g_ipcChid != -1) tIpc = startThread(ipcThread, PRIO_IPC, SCHED_FIFO, "ipc");

    if (!startCamera()) return 1;

    // 출발 시각: 이 시각 전에는 WAIT. 고장 주입(cut_at)도 이 시각 기준
    g_tStart = nowNs() + (int64_t)g_cfg.start * MS;

    // V2V: 실패해도 주행은 계속 (Follower는 처음부터 ACC로 달림 = 통신 없이도 동작)
    V2VSocket v2v;
    pthread_t tV2v = 0;
    if (g_isLeader) {
        if (v2v.openTx(g_cfg.peer, g_cfg.port)) {
            std::printf("V2V tx: %s:%d, %d Hz\n", g_cfg.peer, g_cfg.port, g_cfg.v2v_hz);
            tV2v = startThread(v2vTxThread, PRIO_V2V, SCHED_FIFO, "v2v_tx", &v2v);
        } else std::puts("!!! V2V tx socket failed -> driving without V2V (follower will use ACC)");
    } else {
        if (v2v.openRx(g_cfg.port, 200)) {
            std::printf("V2V rx: port %d (starts in ACC, CACC after %d messages in a row)\n", g_cfg.port, g_cfg.v2v_ok);
            tV2v = startThread(v2vRxThread, PRIO_V2V, SCHED_FIFO, "v2v_rx", &v2v);
        } else std::puts("!!! V2V rx socket failed -> ACC only");
    }

    pthread_t tCtrl = startThread(controlThread, PRIO_CONTROL, SCHED_FIFO,  "control");
    pthread_t tLane = startThread(laneThread,    PRIO_LANE,    SCHED_RR,    "lane");
    pthread_t tDbg  = startThread(debugThread,   PRIO_DEBUG,   SCHED_OTHER, "debug");

    std::printf("running (Ctrl+C to stop)%s\n", g_cfg.go ? "" : " - go=0: motors stay off");
    while (g_running) {
        usleep(100 * 1000);
        // 초음파 프로세스가 혼자 끝났는지 확인 (연결하기 전에 죽은 경우도 잡고, 좀비로 남지 않게 정리)
        if (g_obPid > 0 && waitpid(g_obPid, nullptr, WNOHANG) == g_obPid) {
            g_obPid = -1;
            obstacleLost("exited");
        }
    }

    std::puts("stopping...");
    pthread_join(tCtrl, nullptr);   // control이 끝나면서 모터 정지 명령을 보냄
    pthread_join(tLane, nullptr);
    pthread_join(tDbg,  nullptr);
    if (tIpc) pthread_join(tIpc, nullptr);
    if (tV2v) pthread_join(tV2v, nullptr);   // 수신은 최대 200ms 안에 깨서 끝남
    stopChildProcesses();          // 자식 프로세스에 SIGTERM → 끝날 때까지 기다림
    stopCamera();
    if (g_motor.isOpen()) g_motor.stop();
    writeLog();
    std::puts("done");
    return 0;
}
