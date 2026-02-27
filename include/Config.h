//設定、共通データ
#pragma once
#include <Arduino.h>

// ==== 通信用の構造体 ====
struct PlaneData {
    float ax, ay, az;
    float gx, gy, gz;
    float altitude; 
};

struct GroundData {
    float p_adj, i_adj, d_adj;
    float roll, pitch, yaw;
};

// ==== グローバル変数の宣言 (実体はmain.cppに置く) ====
extern unsigned long dt, t_now, t_prev;
extern int counter;

// ==== スイッチやチャンネルの定義 ====
enum Sw {
    up,
    cen,
    down
};

namespace Ch {
    constexpr int ROLL = 0;
    constexpr int PITCH = 1;
    constexpr int THR = 2;
    constexpr int YAW = 3;
    constexpr int Ch5 = 4;
    constexpr int Ch6 = 5;
    constexpr int TH_CUT = 6;
    constexpr int Ch8 = 7;
    constexpr int Ch9 = 8;
    constexpr int Ch10 = 9;
}

// ==== タイミング制御 ====
namespace Timing {
    constexpr float FREQUENCY = 1000.0f;  // (Hz) 制御周期
    constexpr unsigned long dt_target = (1 * 1e6f / Timing::FREQUENCY); // microに合わせた一周期当たりの時間
}