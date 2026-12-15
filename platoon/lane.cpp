// lane.cpp - 차선 검출 구현
//
// 방법 (OpenCV 없이 밝기 + 색(Cb)만 사용)
//  1. 검은 트랙 위의 흰 선/노란 선은 둘 다 밝기(Y)가 높다 → 밝기 기준(th)보다 밝으면 "선"
//     밝은 픽셀 중 Cb가 낮으면 노란선, 아니면 흰선
//  2. 화면 아래쪽(ROI)의 몇 줄만 아래에서 위로 훑는다
//  3. 각 줄에서 밝은 덩어리를 다 찾고, 노란 덩어리 = 왼쪽 경계, 흰 덩어리 = 오른쪽 경계로 고른다
//     (반시계 주행 기준. 예상 위치에 가장 가까운 것, 위치는 차로 안쪽 가장자리)
//     → 코너에서 선이 비스듬하거나 가로로 누워도, 횡단보도 줄무늬가 있어도 왼쪽/오른쪽을 헷갈리지 않음
//     색 정보가 없으면(yside=0) 지난 중심에서 좌우로 처음 만나는 선을 쓰는 예전 방식
//  4. 양쪽 다 찾으면 가운데가 차로 중심, 한쪽만 찾으면 (학습한 차로 폭 / 2)만큼 떨어진 곳을 중심으로 추정
//     → 노란 점선이 끊긴 구간에서도 흰 선 하나로 주행 가능
//  5. 한 줄 대부분이 밝으면 횡단보도/정지선이므로 그 줄은 버린다
//  6. 줄별 중심을 평균 내서 화면 중심과의 차이를 -1~+1 오차로 낸다
//  7. (회피용) 노란선 모드: 흰 선은 전부 무시하고 노란선만 찾아서 "노란선 + off × 차로 폭"을 중심으로 삼는다
//     off를 +0.5 → -0.5로 바꾸면 노란선을 넘어 안쪽 차로로 옮겨 가고, 다시 +0.5로 바꾸면 돌아온다
#include "lane.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// row[c]에서 dir 방향(-1: 왼쪽, +1: 오른쪽)으로 가며 처음 나오는 밝은 덩어리의 가운데 x. 없으면 -1
int findLine(const uint8_t* row, int w, int th, int c, int dir, int minRun)
{
    int run = 0, start = -1;
    for (int x = c; x >= 0 && x < w; x += dir) {
        if (row[x] >= th) {
            if (run == 0) start = x;
            ++run;
        } else if (run > 0) {
            if (run >= minRun) return (start + (x - dir)) / 2;
            run = 0;
        }
    }
    if (run >= minRun) return (start + (dir > 0 ? w - 1 : 0)) / 2;
    return -1;
}

struct Run { int s, e; bool yellow; };

// 한 줄의 밝은 덩어리를 전부 찾는다. 반환: 개수
int findRuns(const uint8_t* row, const uint8_t* cbrow, int w, int th, int cbTh, int minRun, Run* out, int maxRuns)
{
    int n = 0, start = -1, ycnt = 0;
    for (int x = 0; x <= w; ++x) {
        const bool on = x < w && row[x] >= th;
        if (on) {
            if (start < 0) { start = x; ycnt = 0; }
            if (cbrow && cbrow[x] < cbTh) ++ycnt;
        } else if (start >= 0) {
            const int len = x - start;
            if (len >= minRun && n < maxRuns) out[n++] = {start, x - 1, ycnt * 2 > len};
            start = -1;
        }
    }
    return n;
}

// 노란선 모드 전용: 밝기 기준 없이 색(Cb)만으로 노란 덩어리를 찾는다. 반환: 개수
//  밝기 기준(th)은 화면에 흰 선이 많으면 자동으로 올라가서(안쪽 차로로 넘어갈 때 105 → 128)
//  흰 선보다 어두운 노란선이 기준에 걸려 사라짐 → 노란선은 색만 본다
//  이 카메라 실측 Cb: 노란선 40~55, 흰선 100~108, 바닥 97 → cbTh(80)로 충분히 갈림
int findYellowRuns(const uint8_t* cbrow, int w, int cbTh, int minRun, Run* out, int maxRuns)
{
    int n = 0, start = -1;
    for (int x = 0; x <= w; ++x) {
        const bool on = x < w && cbrow[x] < cbTh;
        if (on) {
            if (start < 0) start = x;
        } else if (start >= 0) {
            if (x - start >= minRun && n < maxRuns) out[n++] = {start, x - 1, true};
            start = -1;
        }
    }
    return n;
}

} // namespace

void LaneDetector::setYellowFollow(bool on, float off)
{
    // 모드가 바뀌거나 목표가 한 번에 크게 바뀌면, 지난 프레임 기준의 추적/튀는 값 거르기를 한 프레임 쉰다
    // (지난 프레임과 기준이 달라서 정상 값도 "튄 값"으로 버려질 수 있음)
    if (on != yMode_ || std::fabs(off - yOff_) > 0.2f) {
        sinceValid_ = 100;
        glitchCnt_  = 0;
    }
    yMode_ = on;
    yOff_  = off;
}

int LaneDetector::autoThreshold(const GrayImage& img, int y0, int y1) const
{
    // Otsu: ROI 밝기 히스토그램을 "어두운 바닥 / 밝은 선" 두 덩어리로 가장 잘 나누는 값
    uint32_t hist[256] = {0};
    uint32_t total = 0;
    for (int y = y0; y <= y1; y += p_.row_step) {
        const uint8_t* row = &img.px[(size_t)y * img.w];
        for (int x = 0; x < img.w; ++x) hist[row[x]]++;
        total += img.w;
    }
    if (total == 0) return p_.th_min;

    double sumAll = 0;
    for (int i = 0; i < 256; ++i) sumAll += (double)i * hist[i];

    double sumB = 0, best = -1;
    uint32_t wB = 0;
    int th = p_.th_min;
    for (int t = 0; t < 256; ++t) {
        wB += hist[t];
        if (wB == 0) continue;
        uint32_t wF = total - wB;
        if (wF == 0) break;
        sumB += (double)t * hist[t];
        double mB = sumB / wB;
        double mF = (sumAll - sumB) / wF;
        double between = (double)wB * wF * (mB - mF) * (mB - mF);
        if (between > best) { best = between; th = t + 1; }
    }
    return clampi(th, p_.th_min, std::max(p_.th_min, std::min(240, p_.th_max)));
}

LaneResult LaneDetector::process(const GrayImage& img)
{
    LaneResult r;
    const int w = img.w, h = img.h;
    if (w < 16 || h < 16 || (int)img.px.size() < w * h) return r;

    const int y0 = clampi((int)(p_.roi_top * h), 0, h - 1);
    const int y1 = clampi((int)(p_.roi_bot * h), 0, h - 1);
    if (y1 <= y0) return r;

    const int th = p_.th > 0 ? p_.th : autoThreshold(img, y0, y1);
    r.threshold = th;

    // 차로 폭 예상값: 원근 때문에 위로 갈수록 좁아짐 → 폭 = wa*y + wb 직선으로 학습해 둔 값 사용
    auto modelW = [&](int y) { return wa_ * y + wb_; };

    // ---- 1단계: 아래 줄부터 위로 올라가며 왼쪽/오른쪽 선 찾기 ----
    const bool useColor = p_.yside != 0 && (int)img.cb.size() >= w * h;
    const bool yMode    = yMode_ && useColor;                   // 노란선 모드 (색 정보가 있어야 가능)
    r.yellow = yMode;
    int   c    = (seed_ > 0 && seed_ < w - 1) ? seed_ : w / 2;  // 탐색 시작점
    float curW = p_.lane_w0 * w;                                // 모델이 없을 때 쓰는 폭
    // 지난 프레임에서 받아들인 선 위치가 있으면, 이번 프레임은 그 근처에서만 찾는다 (선은 한 프레임에 많이 안 움직임)
    // → 판 이음매, 트랙 밖 바닥처럼 갑자기 나타난 밝은 것을 선으로 잡지 않음
    const bool track  = !yMode && useColor && p_.gate > 0 && sinceValid_ == 0 && (int)prevL_.size() == h;
    const bool trackY = yMode && p_.gate > 0 && sinceValid_ == 0 && (int)prevY_.size() == h;
    if ((int)prevL_.size() != h) { prevL_.assign(h, -1); prevR_.assign(h, -1); }
    if ((int)prevY_.size() != h) prevY_.assign(h, -1);
    // 노란선 모드: 아래쪽(차에 가까운 쪽) 일부 줄만 본다. 위쪽은 앞차 차체/바퀴가 가려서 노란선이 안 보이고 바퀴만 보임
    const int yTopY = y1 - (int)(std::min(1.f, std::max(0.1f, p_.ybot)) * (y1 - y0));
    int nYel = 0;                    // 노란선 모드: 지금까지 찾은 줄 수
    int lastY = -1, lastYrow = -1;   // 노란선 모드: 바로 아래 줄에서 찾은 노란선 위치 (위로 이어지는지 확인용)

    for (int y = y1; y >= y0; y -= p_.row_step) {
        const uint8_t* row = &img.px[(size_t)y * w];
        const float expW = wValid_ ? modelW(y) : curW;
        // 앞차가 가까우면 위쪽 줄에서는 노란 덩어리를 안 씀 (앞차 노란 바퀴). 흰 선은 계속 씀 (오른쪽 흰 선은 위쪽에만 보일 때가 많음)
        const bool noYel = !yMode && nearCut_ && y < yTopY;

        if (yMode) {
            // 노란 덩어리 중 예상 위치에 가장 가까운 것 하나만 쓴다. 흰 덩어리는 전부 무시
            //  예상 위치: 지난 프레임의 노란선 위치 (없으면 탐색 중심 − off × 차로 폭)
            //  밝은 줄(횡단보도/정지선) 거르기는 안 함 — 흰 줄무늬는 어차피 안 봄
            Run runs[24];
            const int nr = findYellowRuns(&img.cb[(size_t)y * w], w, p_.cb_th, p_.min_run, runs, 24);
            float expY = c - yOff_ * expW, tol = expW;
            if (trackY && prevY_[y] >= 0) { expY = (float)prevY_[y]; tol = p_.gate * expW; }
            // 앞차의 노란 바퀴도 색(Cb)으로는 노란색이라 선으로 잡힐 수 있음 → 이렇게 거름
            //  0) 아래쪽 ybot 비율의 줄만 봄 (위쪽은 앞차가 가림)
            //  1) 너무 넓은 덩어리는 버림 (선은 가늘고 바퀴는 두꺼움)
            //  2) 바로 아래 줄에서 노란선을 찾았으면, 거기서 이어지는 것만 인정 (바퀴는 바닥 선과 안 이어짐)
            //  3) 맨 처음 줄은 허용 범위 안에서 안쪽 차로 쪽(반시계면 왼쪽)에 있는 것
            //     앞차는 항상 노란선 바깥쪽(원래 차로)에 있으니까 안쪽 것이 진짜 노란선
            // 아래쪽에서 노란선을 충분히(min_rows) 찾았으면 위쪽은 안 봄 (앞차 바퀴). 모자라면 위쪽도 봄
            //  → 차가 안쪽 차로에서 비스듬하면 노란선이 화면 오른쪽 끝, 위쪽 줄에만 보임
            if (y < yTopY && (nYel >= p_.min_rows || obstNear_)) break;   // 앞차가 정면에 있으면 위쪽은 절대 안 봄
            const int   maxRunW = std::max(8, (int)(0.12f * expW));
            const bool  innerIsLeft = p_.yside < 0;
            const float contTol = lastY >= 0
                ? std::max(4.f, p_.ycont * expW) * std::max(1, (lastYrow - y) / std::max(1, p_.row_step))
                : 0.f;
            int Y = -1;
            for (int i = 0; i < nr; ++i) {
                if (!runs[i].yellow) continue;
                if (runs[i].e - runs[i].s + 1 > maxRunW) continue;
                const int m = (runs[i].s + runs[i].e) / 2;
                if (lastY >= 0) {
                    if (std::fabs((float)(m - lastY)) > contTol) continue;
                    if (Y < 0 || std::abs(m - lastY) < std::abs(Y - lastY)) Y = m;
                } else {
                    if (std::fabs(m - expY) >= tol) continue;
                    if (Y < 0 || (innerIsLeft ? m < Y : m > Y)) Y = m;
                }
            }
            if (Y < 0) continue;
            lastY = Y; lastYrow = y; ++nYel;
            const int center = Y + (int)std::lround(yOff_ * expW);
            // 그림에서 노란선이 중심 왼쪽이면 left(빨강), 오른쪽이면 right(파랑)에 넣음
            r.rows.push_back({y, yOff_ >= 0 ? Y : -1, yOff_ >= 0 ? -1 : Y, center});
            const int step = (int)(0.2f * expW);
            c = clampi(c + clampi(center - c, -step, step), 1, w - 2);
            continue;
        }

        // 바닥 반사광: 한 줄에서 아주 넓게 퍼진 밝은 덩어리 (선은 가늘다). 차로 폭 × glare보다 넓은 덩어리는
        //  횡단보도 판정에서도 빼고(안 그러면 줄 대부분이 밝아서 줄을 통째로 버림) 선 후보에서도 뺀다
        const int wideRun = (useColor && p_.glare > 0.f) ? std::max(12, (int)(p_.glare * expW)) : w + 1;
        Run runs[24];
        int nr = useColor ? findRuns(row, &img.cb[(size_t)y * w], w, th, p_.cb_th, p_.min_run, runs, 24) : 0;

        int bright = 0;
        for (int x = 0; x < w; ++x) bright += (row[x] >= th);
        for (int i = 0; i < nr; ++i)
            if (runs[i].e - runs[i].s + 1 > wideRun) bright -= runs[i].e - runs[i].s + 1;   // 반사광은 안 셈
        if (bright > p_.max_bright * w) continue;               // 횡단보도/정지선

        int L = -1, R = -1;

        if (useColor) {
            // 노란 덩어리 / 흰 덩어리 중 예상 위치에 가장 가까운 것. 위치는 차로 쪽 가장자리
            if (wideRun <= w) {                                  // 반사광(넓은 덩어리)은 선 후보에서 뺌
                int k = 0;
                for (int i = 0; i < nr; ++i) if (runs[i].e - runs[i].s + 1 <= wideRun) runs[k++] = runs[i];
                nr = k;
            }
            // 노란선은 밝기 기준과 상관없이 색(Cb)만으로 다시 찾음
            //  낮에 바닥이 밝으면 자동 밝기 기준이 170 근처까지 올라가서, 흰 선보다 어두운 노란선(140~180)이 빠짐
            //  → 왼쪽 경계를 잃고 오른쪽 흰 선만 보고 가다가 흰 선 쪽으로 붙음
            if (p_.ycolor) {
                int k = 0;
                for (int i = 0; i < nr; ++i) if (!runs[i].yellow) runs[k++] = runs[i];   // 밝기로 찾은 노란 덩어리는 버리고
                Run yr[12];
                const int ny = findYellowRuns(&img.cb[(size_t)y * w], w, p_.cb_th, p_.min_run, yr, 12);
                const int maxRunW = std::max(8, (int)(0.12f * expW));
                for (int i = 0; i < ny && k < 24; ++i)                                      // 색으로 찾은 것을 넣음
                    if (yr[i].e - yr[i].s + 1 <= maxRunW) runs[k++] = yr[i];
                nr = k;
            }
            const bool leftYellow = p_.yside < 0;
            float expL = c - expW / 2, expR = c + expW / 2, tolL = expW, tolR = expW;
            if (track && prevL_[y] >= 0) { expL = (float)prevL_[y]; tolL = p_.gate * expW; }
            if (track && prevR_[y] >= 0) { expR = (float)prevR_[y]; tolR = p_.gate * expW; }
            float best = tolL;
            for (int i = 0; i < nr; ++i)
                if (runs[i].yellow == leftYellow && !(noYel && runs[i].yellow)) {
                    const float d = std::fabs(runs[i].e - expL);
                    if (d < best) { best = d; L = runs[i].e; }
                }
            best = tolR;
            for (int i = 0; i < nr; ++i)
                if (runs[i].yellow != leftYellow && (L < 0 || runs[i].s > L) && !(noYel && runs[i].yellow)) {
                    const float d = std::fabs(runs[i].s - expR);
                    if (d < best) { best = d; R = runs[i].s; }
                }
            // 왼쪽 경계 오른쪽에 흰 덩어리가 3개 이상이면 횡단보도 줄무늬 → 오른쪽 경계는 믿지 않음
            int whites = 0;
            for (int i = 0; i < nr; ++i)
                if (runs[i].yellow != leftYellow && (L < 0 || runs[i].s > L)) ++whites;
            if (whites >= 3) R = -1;
            if (L < 0 && R < 0) continue;
        } else {
            L = findLine(row, w, th, c, -1, p_.min_run);
            R = findLine(row, w, th, c, +1, p_.min_run);
            if (L < 0 && R < 0) continue;                        // 이 줄은 선이 안 보임
        }

        // 양쪽 다 찾았는데 폭이 말이 안 되면(같은 선을 두 번 잡았거나 엉뚱한 걸 잡음)
        // 예상 위치에 더 가까운 쪽만 믿는다
        if (L >= 0 && R >= 0) {
            const float width = (float)(R - L);
            if (width < 0.4f * expW || width > 1.8f * expW) {
                const float dl = std::fabs(L - (c - expW / 2));
                const float dr = std::fabs(R - (c + expW / 2));
                if (dl <= dr) R = -1; else L = -1;
            }
        }
        // (밝기만 쓸 때) 한쪽만 보이면 예상 위치에서 너무 먼 선(옆 차로 선 등)은 버린다
        if (!useColor) {
            if (L >= 0 && R < 0 && std::fabs(L - (c - expW / 2)) > 0.5f * expW) continue;
            if (R >= 0 && L < 0 && std::fabs(R - (c + expW / 2)) > 0.5f * expW) continue;
        }

        int center;
        if (L >= 0 && R >= 0) { center = (L + R) / 2; curW = (float)(R - L); }
        else if (L >= 0)      center = L + (int)(expW / 2);
        else                  center = R - (int)(expW / 2);

        r.rows.push_back({y, L, R, center});
        // 윗줄은 이 중심 근처에서 찾되, 한 번에 많이 옮기지 않는다 (한 줄 오검출이 위쪽 줄로 번지지 않게)
        const int step = (int)(0.2f * expW);
        c = clampi(c + clampi(center - c, -step, step), 1, w - 2);
    }

    // ---- 1.5단계: 이웃 줄들과 따로 노는 줄 버리기 ----
    // 각 줄의 중심을 위아래 2줄씩(최대 4줄)의 중앙값과 비교해서 많이 다르면 버림.
    // 맨 아래 줄이 틀려도 나머지 줄을 다 버리는 일이 없음
    if (p_.jump > 0 && r.rows.size() >= 4) {
        const int m = (int)r.rows.size();
        std::vector<char> bad(m, 0);
        for (int i = 0; i < m; ++i) {
            int nb[4], k = 0;
            for (int j = i - 2; j <= i + 2; ++j)
                if (j != i && j >= 0 && j < m) nb[k++] = r.rows[j].center;
            if (k < 2) continue;
            for (int a = 1; a < k; ++a)                         // 최대 4개라 삽입 정렬
                for (int b = a; b > 0 && nb[b - 1] > nb[b]; --b) std::swap(nb[b - 1], nb[b]);
            const float med = (k % 2) ? nb[k / 2] : 0.5f * (nb[k / 2 - 1] + nb[k / 2]);
            const float ew  = wValid_ ? modelW(r.rows[i].y) : p_.lane_w0 * w;
            if (std::fabs(r.rows[i].center - med) > p_.jump * ew) bad[i] = 1;
        }
        std::vector<LaneRow> keep;
        for (int i = 0; i < m; ++i) if (!bad[i]) keep.push_back(r.rows[i]);
        r.rows.swap(keep);
    }

    // ---- 2단계: 양쪽 선이 다 보인 줄들로 폭 모델(wa, wb) 갱신 (노란선 모드에서는 안 함) ----
    if (!yMode) {
        double sy = 0, sw = 0, syy = 0, syw = 0;
        int    k = 0, yMin = h, yMax = -1;
        for (const LaneRow& lr : r.rows) {
            if (lr.left < 0 || lr.right < 0) continue;
            const double yy = lr.y, ww = lr.right - lr.left;
            sy += yy; sw += ww; syy += yy * yy; syw += yy * ww; ++k;
            yMin = std::min(yMin, lr.y); yMax = std::max(yMax, lr.y);
        }
        const double den = k * syy - sy * sy;
        // 차로 폭은 카메라 높이/각도로 정해지는 값이라 한 번 배우면 거의 안 변한다.
        //  - 코너에서는 선이 비스듬히 지나가서 잰 폭이 틀어지므로, 직선(지난 프레임 오차가 작을 때)에서만 배운다
        //  - 지금 모델과 15% 넘게 다르면 믿지 않고, 직선에서 계속 다르게 나올 때만(150프레임 ≈ 5초) 새로 배운다
        const bool straight = std::fabs(lastErr_) < 0.15f;
        auto consistent = [&](float a, float b) {
            if (!wValid_) return true;
            const float m0 = modelW(y0), m1 = modelW(y1);
            return std::fabs(a * y0 + b - m0) < 0.15f * m0 && std::fabs(a * y1 + b - m1) < 0.15f * m1;
        };
        if (straight && k >= 4 && yMax - yMin >= (y1 - y0) / 3 && den > 0) {
            const float a = (float)((k * syw - sy * sw) / den);
            const float b = (float)((sw - a * sy) / k);
            const bool  sane = a > 0 && a * y0 + b > 0.05f * w && a * y1 + b < 1.6f * w;  // 위가 아래보다 좁아야 정상
            // 직선이면 폭이 y에 대해 일직선이고 차로 중심들도 일직선 → 둘 다 직선에서 벗어나면 코너로 보고 안 배움
            double sc = 0, scy = 0;
            for (const LaneRow& lr : r.rows)
                if (lr.left >= 0 && lr.right >= 0) { sc += (lr.left + lr.right) / 2.0; scy += lr.y * (lr.left + lr.right) / 2.0; }
            const double ca = (k * scy - sy * sc) / den, cb = (sc - ca * sy) / k;
            float maxRes = 0;
            for (const LaneRow& lr : r.rows) {
                if (lr.left < 0 || lr.right < 0) continue;
                const float rw = std::fabs((lr.right - lr.left) - (a * lr.y + b));
                const float rc = std::fabs((lr.left + lr.right) / 2.0f - (float)(ca * lr.y + cb));
                maxRes = std::max(maxRes, std::max(rw, rc));
            }
            if (sane && maxRes < 0.02f * w) {
                if (consistent(a, b))          { wa_ = wValid_ ? 0.9f * wa_ + 0.1f * a : a;
                                                 wb_ = wValid_ ? 0.9f * wb_ + 0.1f * b : b;
                                                 wValid_ = true; wBad_ = 0; }
                else if (++wBad_ > 150)        { wa_ = a; wb_ = b; wBad_ = 0; }
            }
        }
    }

    // ---- 3단계: 한쪽만 보인 줄은 학습한 폭으로 중심 다시 계산 → 가중 중앙값 → 오차 ----
    // 가까운 줄(아래)에 가중치를 더 줌: 먼 줄만 믿으면 코너에 일찍 꺾어서 안쪽으로 파고듦
    // 평균 대신 중앙값: 몇 줄이 엉뚱한 값을 내도 결과가 끌려가지 않음
    std::vector<std::pair<int, double>> cw;   // (중심, 가중치)
    cw.reserve(r.rows.size());
    for (LaneRow& lr : r.rows) {
        if (!yMode && wValid_ && (lr.left < 0 || lr.right < 0)) {   // 노란선 모드는 1단계에서 이미 off로 계산함
            const int half = (int)(modelW(lr.y) / 2);
            lr.center = lr.left >= 0 ? lr.left + half : lr.right - half;
        }
        cw.push_back({lr.center, 1.0 + p_.near_w * (double)(lr.y - y0) / (double)(y1 - y0)});
    }

    const int n = (int)r.rows.size();
    // 앞쪽이 얼마나 휘었는지 (코너 입구 판단용): 위쪽 3줄 중심 평균 − 아래쪽 3줄 중심 평균. rows는 아래→위 순서
    if (!yMode && n >= 6) {
        float bt = 0.f, tp = 0.f;
        for (int k = 0; k < 3; ++k) { bt += r.rows[k].center; tp += r.rows[n - 1 - k].center; }
        r.curve = (tp - bt) / 3.f / (w / 2.0f);
    }
    r.rows_used = n;
    ++sinceValid_;
    if (n >= p_.min_rows) {
        std::sort(cw.begin(), cw.end());
        double wsum = 0;
        for (const auto& q : cw) wsum += q.second;
        double acc = 0;
        int    med = cw.back().first;
        for (const auto& q : cw) { acc += q.second; if (acc >= wsum / 2) { med = q.first; break; } }

        const float target = w / 2.0f * (1.0f + p_.bias);
        const float e = std::max(-1.5f, std::min(1.5f, (med - target) / (w / 2.0f)));
        r.raw_error = e;

        // 바로 전 프레임과 비교해서 갑자기 크게 바뀐 값은 최대 2프레임까지 무시 (한두 프레임 오검출로 확 꺾는 것 방지).
        // 3프레임 연속 같은 쪽이면 진짜로 보고 받아들임
        if (p_.glitch > 0 && sinceValid_ <= 3 && std::fabs(e - lastErr_) > p_.glitch && glitchCnt_ < 2) {
            ++glitchCnt_;
            r.glitch = true;
        } else {
            glitchCnt_   = 0;
            sinceValid_  = 0;
            r.error      = e;
            r.valid      = true;
            seed_        = clampi(r.rows.front().center, 1, w - 2);   // 맨 아래 줄 중심 → 다음 프레임 시작점
            lastErr_     = e;
            if (yMode) {
                std::fill(prevY_.begin(), prevY_.end(), -1);
                for (const LaneRow& lr : r.rows) prevY_[lr.y] = lr.left >= 0 ? lr.left : lr.right;
            } else {
                std::fill(prevL_.begin(), prevL_.end(), -1);
                std::fill(prevR_.begin(), prevR_.end(), -1);
                for (const LaneRow& lr : r.rows) { prevL_[lr.y] = lr.left; prevR_[lr.y] = lr.right; }
            }
        }
    }
    return r;
}

// ---------------------------------------------------------------------------
// 디버그 BMP: 흑백 영상 위에
//   하늘색 = 흰선으로 판단한 픽셀, 주황 = 노란선으로 판단한 픽셀(ROI 안), 빨강 = 왼쪽 경계, 파랑 = 오른쪽 경계,
//   초록 = 줄별 차로 중심, 노랑 가로선 = ROI 범위, 회색 세로선 = 화면 중심(목표)
bool saveDebugBmp(const char* path, const GrayImage& img, const LaneResult& r, const LaneParams& p)
{
    const int w = img.w, h = img.h;
    if (w <= 0 || h <= 0) return false;
    std::vector<uint8_t> rgb((size_t)w * h * 3);
    auto put = [&](int x, int y, uint8_t R, uint8_t G, uint8_t B) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        uint8_t* q = &rgb[((size_t)y * w + x) * 3];
        q[0] = B; q[1] = G; q[2] = R;
    };
    auto dot = [&](int x, int y, uint8_t R, uint8_t G, uint8_t B) {
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) put(x + dx, y + dy, R, G, B);
    };

    const int y0 = clampi((int)(p.roi_top * h), 0, h - 1);
    const int y1 = clampi((int)(p.roi_bot * h), 0, h - 1);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            uint8_t g = img.px[(size_t)y * w + x];
            const bool yel = !img.cb.empty() && img.cb[(size_t)y * w + x] < p.cb_th;
            if (y >= y0 && y <= y1 && g >= r.threshold && r.threshold > 0) {
                if (yel) put(x, y, 255, 140, 0);
                else     put(x, y, 0, g, g);
            } else put(x, y, g, g, g);
        }
    for (int x = 0; x < w; ++x) { put(x, y0, 255, 220, 0); put(x, y1, 255, 220, 0); }
    const int target = (int)(w / 2.0f * (1.0f + p.bias));
    for (int y = y0; y <= y1; y += 2) put(target, y, 160, 160, 160);
    for (const LaneRow& lr : r.rows) {
        if (lr.left  >= 0) dot(lr.left,  lr.y, 255, 0, 0);
        if (lr.right >= 0) dot(lr.right, lr.y, 0, 80, 255);
        dot(lr.center, lr.y, 0, 255, 0);
    }

    const int rowBytes = (w * 3 + 3) & ~3;
    const uint32_t dataSize = (uint32_t)rowBytes * h;
    uint8_t hdr[54] = {0};
    auto le32 = [&](int off, uint32_t v) { for (int i = 0; i < 4; ++i) hdr[off + i] = (uint8_t)(v >> (8 * i)); };
    hdr[0] = 'B'; hdr[1] = 'M';
    le32(2, 54 + dataSize); le32(10, 54); le32(14, 40);
    le32(18, (uint32_t)w); le32(22, (uint32_t)h);
    hdr[26] = 1; hdr[28] = 24;
    le32(34, dataSize);

    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    std::fwrite(hdr, 1, sizeof(hdr), f);
    std::vector<uint8_t> line(rowBytes, 0);
    for (int y = h - 1; y >= 0; --y) {          // BMP는 아래 줄부터 저장
        std::memcpy(line.data(), &rgb[(size_t)y * w * 3], (size_t)w * 3);
        std::fwrite(line.data(), 1, rowBytes, f);
    }
    std::fclose(f);
    return true;
}
