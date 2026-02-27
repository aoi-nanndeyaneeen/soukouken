//入力系
#pragma once
#include <Arduino.h>
#include <sbus.h>
#include "Config.h"

class Sbus {
private:
    bfs::SbusRx *_sbus;
    bfs::SbusData _data;
    int i;
public:
    float des[16];

    Sbus(HardwareSerial *ser) {
        _sbus = new bfs::SbusRx(ser, true);
    }

    void begin() {
        _sbus->Begin();
    }

    void update() {
        if (_sbus->Read()) {
            _data = _sbus->data();
        }
        for (i = 0; i < 16; i++) {
            float val = (static_cast<float>(_data.ch[i]) - 172) / 1639.0f;
            val = (val < 0.0f) ? 0 : (val > 1.0f ? 1.0f : val);

            if (i != Ch::THR) {
                val = (abs(val) - 0.50f) < 0.02f ? 0.0f : val - 0.50f;
                val = val * 1000;
            } else {
                val = ((val) < 0.02f) ? 0.00 : val;
                val = val * 1000 + 1000;
            }
            des[i] = val;
        }
    }

    bool Ch_state(int ch, Sw Sw_) {
        float val = des[ch];
        if (Sw_ == up)   return val > 250;
        if (Sw_ == down) return val < -250;
        if (Sw_ == cen)  return val >= -250 && val <= 250;
        return false;
    }

    bool th_cut() {
        if (des[Ch::TH_CUT] > 250)   return true;
        if (des[Ch::TH_CUT] > -250)  return true;
        return false;
    }

    bool isSafe() {
        return !_data.failsafe && !_data.lost_frame;
    }
};