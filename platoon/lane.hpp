// lane.hpp - 차선 검출 (카메라/QNX와 무관한 순수 C++이라 PC에서도 그대로 돌아감)
#pragma once
#include <cstdint>
#include <vector>

// 흑백(밝기) 이미지 한 장. 카메라 콜백에서 축소해서 채운다.
struct GrayImage {
    int w = 0, h = 0;
    std::vector<uint8_t> px;   // w*h, 밝기(Y), 한 줄씩 차례로
    std::vector<uint8_t> cb;   // w*h, 색(Cb). 노란색은 이 값이 낮음. 비어 있으면 색 정보 없음
};

// 튜닝 값 (실행 인자로 바꿀 수 있음, platoon.cpp 참고)
struct LaneParams {
    float roi_top    = 0.55f;  // 이미지 높이의 이 비율부터
    float roi_bot    = 0.95f;  // 이 비율까지만 본다 (차 바로 앞 바닥)
    int   row_step   = 4;      // 몇 줄마다 한 번씩 볼지
    int   th         = 0;      // 선으로 볼 밝기 기준. 0이면 프레임마다 자동(Otsu)
    int   th_min     = 90;     // 자동일 때 하한 (선이 하나도 없을 때 바닥 잡음을 선으로 착각하지 않게)
    int   th_max     = 240;    // 자동일 때 상한 (매트 밖 밝은 바닥이 보여도 기준이 안 튀게)
    int   min_run    = 2;      // 이 픽셀 수 이상 연달아 밝아야 선으로 인정
    float max_bright = 0.45f;  // 한 줄에서 밝은 픽셀 비율이 이보다 크면 횡단보도/정지선으로 보고 그 줄은 버림
    float lane_w0    = 0.70f;  // 차로 폭 첫 추정값 (이미지 폭 대비). 양쪽 선이 보이면 자동으로 학습됨
    int   min_rows   = 3;      // 쓸 수 있는 줄이 이보다 적으면 "검출 실패"
    float bias       = 0.0f;   // 차를 차로 안에서 옮기고 싶을 때: −면 오른쪽(바깥), +면 왼쪽(안쪽). 카메라가 중앙에 안 달렸을 때도
    int   yside      = -1;     // 노란선이 어느 쪽인지: -1 왼쪽(반시계 주행), +1 오른쪽, 0 색 안 씀(밝기만)
    float near_w     = 2.0f;   // 가까운 줄 가중치 (0: 모든 줄 같게). 코너에서 안쪽으로 파고들면 올리기
    int   cb_th      = 80;     // 밝은 픽셀 중 Cb가 이 값보다 작으면 노란색. 이 카메라 실측: 노란선 40~55, 흰선 100~108, 바닥 97
    float jump       = 0.30f;  // 이웃 줄 중심과 (차로 폭 × 이 값)보다 다른 줄은 버림. 0이면 끔
    float gate       = 0.25f;  // 지난 프레임 선 위치에서 (차로 폭 × 이 값) 안쪽만 이번 프레임 선 후보로 봄. 0이면 끔
    float glitch     = 0.45f;  // 전 프레임보다 오차가 이만큼 넘게 갑자기 바뀌면 최대 2프레임 무시. 0이면 끔
    float glare      = 0.35f;  // 한 줄에서 (차로 폭 × 이 값)보다 넓은 밝은 덩어리 = 바닥 반사광 → 횡단보도 판정·선 후보에서 뺌 (0: 끔)
    int   ycolor     = 0;      // 1: 평소 검출에서도 노란선을 색(Cb)만으로 찾음. 기본 0(밝기+색) — 색 정보는 해상도가 낮아 노란선 가장자리가 오른쪽으로 번져서 차가 흰 선 쪽으로 붙음
    float ybot       = 0.5f;   // 노란선 모드(회피 중)에서 쓸 줄: ROI 아래쪽 이 비율만 (위쪽은 앞차 바퀴가 노란선처럼 보임)
    float ycont      = 0.08f;  // 노란선 모드: 바로 아래 줄 노란선에서 (차로 폭 × 이 값) 안쪽으로 이어지는 것만 인정
};

struct LaneRow {
    int y;
    int left;     // 왼쪽 선 x (-1: 못 찾음)
    int right;    // 오른쪽 선 x (-1: 못 찾음)
    int center;   // 이 줄의 차로 중심 x (추정 포함)
};

struct LaneResult {
    bool  valid     = false;
    float error     = 0.f;  // -1 ~ +1. 차로 중심이 화면 중심보다 오른쪽이면 +  (→ 오른쪽으로 꺾어야 함)
    int   threshold = 0;
    int   rows_used = 0;
    float raw_error = 0.f;  // 걸러내기 전 오차 (glitch로 버린 프레임 확인용)
    bool  glitch    = false; // 갑자기 튄 값이라 이번 프레임은 버림
    bool  yellow    = false; // 노란선 모드로 검출한 결과 (rows의 left/right 중 하나가 노란선)
    float curve     = 0.f;   // 앞쪽(화면 위쪽 3줄)과 가까운 쪽(아래 3줄) 차로 중심 차이 / (폭/2). 왼쪽으로 휘면 −. 평소 검출에서만
    std::vector<LaneRow> rows;  // 디버그 그림용
};

class LaneDetector {
public:
    explicit LaneDetector(const LaneParams& p) : p_(p) {}
    LaneResult process(const GrayImage& img);

    // 노란선만 보고 가는 모드 (장애물 회피용. 흰 선은 전부 무시 → 안쪽 차로의 복잡한 흰 선에 안 헷갈림)
    //   차로 중심 = 노란선 위치 + off × 차로 폭
    //   off = +0.5: 노란선이 차 왼쪽에 반 차로 떨어져 있음 (반시계 바깥 차로 = 평소 주행 위치)
    //   off = -0.5: 노란선이 차 오른쪽 (안쪽 차로)
    //   off를 +0.5 → -0.5로 천천히 바꾸면 차가 노란선을 넘어 안쪽 차로로 옮겨 감
    // 색 정보가 없거나 yside=0이면 이 설정은 무시되고 평소처럼 검출함
    void setYellowFollow(bool on, float off);
    bool yellowFollow() const { return yMode_; }
    // 앞차가 가까울 때(평소 검출): ROI 아래쪽 ybot 비율만 봄 → 앞차의 노란 바퀴를 노란선으로 잡아 핸들이 흔들리는 것 방지
    void setNearCut(bool on) { nearCut_ = on; }
    // 초음파에 앞차가 가까이 보이는지 (노란선 모드: 아래쪽에서 선을 못 찾았을 때 위쪽까지 볼지 결정)
    void setObstNear(bool on) { obstNear_ = on; }

private:
    int autoThreshold(const GrayImage& img, int y0, int y1) const;

    LaneParams p_;
    float      wa_ = 0.f, wb_ = 0.f;  // 차로 폭(px) ≈ wa*y + wb  (원근: 아래가 넓고 위가 좁음)
    bool       wValid_ = false;
    int        wBad_ = 0;             // 모델과 안 맞는 측정이 연속으로 나온 횟수
    float      lastErr_ = 0.f;        // 지난 프레임 오차 (직선인지 판단, 튀는 값 거르기용)
    int        sinceValid_ = 100;     // 마지막으로 받아들인 프레임 뒤로 지난 프레임 수
    int        glitchCnt_ = 0;        // 연속으로 버린 프레임 수
    std::vector<int> prevL_, prevR_;  // 지난 프레임 줄(y)별 왼쪽/오른쪽 선 위치 (-1: 없음)
    int        seed_ = -1;            // 지난 프레임 맨 아래 줄 중심 → 다음 프레임 탐색 시작점
    bool       yMode_ = false;        // 노란선만 보는 모드
    bool       nearCut_ = false;      // 앞차가 가까워서 ROI 아래쪽만 보는 중
    bool       obstNear_ = false;     // 초음파에 앞차가 가까이 보임
    float      yOff_  = 0.5f;         // 차로 중심 = 노란선 + yOff_ × 차로 폭
    std::vector<int> prevY_;          // 노란선 모드: 지난 프레임 줄(y)별 노란선 위치 (-1: 없음)
};

// 디버그용: 검출 결과를 그린 24비트 BMP 저장 (윈도우에서 바로 열림)
bool saveDebugBmp(const char* path, const GrayImage& img, const LaneResult& r, const LaneParams& p);
