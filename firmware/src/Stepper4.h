#pragma once
#include <GyverIO.h>

class Stepper4 {
   public:
    Stepper4(uint8_t pin1, uint8_t pin2, uint8_t pin3, uint8_t pin4) {
        _pins[0] = pin1;
        _pins[1] = pin2;
        _pins[2] = pin3;
        _pins[3] = pin4;
        for (int i = 0; i < 4; ++i) {
            pinMode(_pins[i], OUTPUT);
        }
    }

    void disable() {
        _write4(0, 0, 0, 0);
    }

    void step() {
        _dir ? ++_pos : --_pos;
        (_dir ^ _rev) ? ++_count : --_count;

        switch (_count & 0b11) {
            case 0: _write4(1, 0, 1, 0); break;
            case 1: _write4(0, 1, 1, 0); break;
            case 2: _write4(0, 1, 0, 1); break;
            case 3: _write4(1, 0, 0, 1); break;
        }
    }

    void setReverse(bool rev) {
        _rev = rev;
    }

    void setPos(int32_t pos) {
        _pos = pos;
    }
    int32_t getPos() const {
        return _pos;
    }

    void setDir(bool dir) {
        _dir = dir;
    }
    bool getDir() const {
        return _dir;
    }

   private:
    uint8_t _pins[4];
    int32_t _pos = 0;
    int8_t _count = 0;
    bool _dir = 0;
    bool _rev = 0;

    void _write4(bool p0, bool p1, bool p2, bool p3) {
        gio::write(_pins[0], p0);
        gio::write(_pins[1], p1);
        gio::write(_pins[2], p2);
        gio::write(_pins[3], p3);
    }
};