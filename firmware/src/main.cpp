#include <Arduino.h>
#include <GyverDBFile.h>
#include <LittleFS.h>
#include <Servo.h>
#include <SettingsESP.h>

#include "Stepper4.h"

#define MOT_PIN1 D5
#define MOT_PIN2 D7
#define MOT_PIN3 D6
#define MOT_PIN4 D8
#define SERVO_PIN D4

// mot config
#define REVERSE_MOTOR false
#define PIX_PER_MM 2
#define BARREL_DIAM_MM 30
#define STEPS_PER_REV 2038
constexpr int STEPS_PER_PIX_X = STEPS_PER_REV / (M_PI * BARREL_DIAM_MM * PIX_PER_MM);

Servo servo;
GyverDBFile db(&LittleFS, "/settings.db");
SettingsESP sett("CNC-1D", &db);
Stepper4 mot(MOT_PIN1, MOT_PIN2, MOT_PIN3, MOT_PIN4);
uint16_t travelDelay, drawDelay;
uint16_t stepDelay;
int32_t target = 0;
File bitmap;
uint16_t width, height;
uint16_t curPix, curByte, curLine;

enum State {
    Idle,
    Manual,
    Target,
    Drawing,
};
State state = State::Idle;

DB_KEYS(
    kk,
    wifi_ssid,
    wifi_pass,
    servo_up,
    servo_down,
    servo_delay,
    travel_speed,
    draw_speed

);

void moveServo(bool down) {
    static bool servoDown = true;  // for up in init
    if (servoDown == down) return;

    servoDown = down;
    stepDelay = down ? drawDelay : travelDelay;
    servo.writeMicroseconds(down ? db[kk::servo_down] : db[kk::servo_up]);
    delay(db[kk::servo_delay]);
}
void servoUp() {
    moveServo(false);
}
void servoDown() {
    moveServo(true);
}

void runTarget(int32_t tar) {
    if (state == State::Drawing) return;
    mot.setDir(tar > mot.getPos());
    state = State::Target;
    target = tar;
}

void build(sets::Builder& b) {
    // draw
    {
        sets::Group g(b, "Drawing");
        if (b.SelectText("Выбрать файл", sett.fs.listDir())) {
            bitmap = sett.fs.openRead(b.build.value.c_str());
            if (bitmap) {
                bitmap.readBytes((char*)&width, 2);
                bitmap.readBytes((char*)&height, 2);
                b.reload();
            }
        }
        if (bitmap) {
            b.Label("Текущий", String(bitmap.name()) + ", w:" + width + ", h: " + height);
        }
        {
            sets::Buttons btns(b);
            if (b.Button("Старт")) {
                if (bitmap) {
                    mot.setDir(1);
                    mot.setPos(0);
                    bitmap.seek(4);
                    state = State::Drawing;
                    curPix = curByte = curLine = 0;
                }
            }
            if (b.Button("Стоп")) {
                state = State::Idle;
                mot.disable();
                servoUp();
            }
        }
    }

    // homing
    {
        sets::Group _(b, "Homing");
        {
            sets::Row _(b);
            if (b.Button("-200")) runTarget(mot.getPos() - 200);
            if (b.Button("-20")) runTarget(mot.getPos() - 20);
            if (b.Button("+20")) runTarget(mot.getPos() + 20);
            if (b.Button("+200")) runTarget(mot.getPos() + 200);
        }
        {
            sets::Row _(b);
            if (b.Button("Сброс")) mot.setPos(0);
            if (b.Button("Домой")) runTarget(0);
        }
    }

    // Config
    {
        sets::Group _(b, "Config");
        b.Slider(kk::travel_speed, "Скорость движения", 100, 500, 10);
        b.Slider(kk::draw_speed, "Скорость рисования", 100, 500, 10);
        {
            sets::Row _(b);
            if (b.Button("Вперёд") && state != State::Drawing) state = State::Manual, mot.setDir(1);
            if (b.Button("Назад") && state != State::Drawing) state = State::Manual, mot.setDir(0);
            if (b.Button("Стоп") && state != State::Drawing) state = State::Idle, mot.disable();
        }

        b.Slider(kk::servo_delay, "Серво задержка", 0, 200, 5);
        b.Slider(kk::servo_up, "Серво верх", 1500, 1600, 1);
        b.Slider(kk::servo_down, "Серво низ", 1500, 1600, 1);
        {
            sets::Row _(b);
            if (b.Button("Вверх")) servoUp();
            if (b.Button("Вниз")) servoDown();
        }
    }

    // WiFi
    {
        sets::Group _(b, "WiFi");
        b.Pass(kk::wifi_ssid, "SSID");
        b.Pass(kk::wifi_pass, "Pass", "");

        {
            sets::Row _(b);
            b.Label("IP", WiFi.localIP().toString());
            if (b.Button("Обновить")) b.reload();
        }
        if (b.Button("Подключить")) {
            WiFi.begin(db[kk::wifi_ssid], db[kk::wifi_pass]);
            db.update();
        }
    }
}

void onChange(size_t hash) {
    switch (hash) {
        case kk::travel_speed:
            travelDelay = 1000000 / db[kk::travel_speed].toInt();
            break;
        case kk::draw_speed:
            drawDelay = 1000000 / db[kk::draw_speed].toInt();
            break;
    }
}

void setup() {
    Serial.begin(115200);

    // init db
    LittleFS.begin();

    db.onChange(onChange);
    db.begin();
    db.init(kk::wifi_ssid, "");
    db.init(kk::wifi_pass, "");
    db.init(kk::servo_up, 1500);
    db.init(kk::servo_down, 2000);
    db.init(kk::servo_delay, 10);
    db.init(kk::travel_speed, 400);
    db.init(kk::draw_speed, 300);

    servo.attach(SERVO_PIN);
    servoUp();

    // init wifi
    WiFi.begin(db[kk::wifi_ssid], db[kk::wifi_pass]);
    WiFi.softAP("CNC-1D");

    // init sett
    sett.begin();
    sett.onBuild(build);

    mot.setReverse(REVERSE_MOTOR);
}

void loop() {
    sett.tick();

    static uint32_t tmr = 0;
    if (state != State::Idle && micros() - tmr >= stepDelay) {
        switch (state) {
            case State::Target:
                if (mot.getPos() == target) state = State::Idle;
                break;

            case State::Drawing: {
                uint16_t step = mot.getPos() % STEPS_PER_REV;         // step on line
                if (!step) curPix = 0;                                // new line
                if (step % STEPS_PER_PIX_X == 0 && curPix < width) {  // new pix
                    uint8_t b = curPix % 8;                           // current bit
                    if (!b) curByte = bitmap.read();                  // new byte
                    moveServo(bitRead(curByte, b));                   // cur bit in byte
                    if (++curPix == width) {                          // line end
                        servoUp();                                    //
                        if (++curLine == height) {                    // draw end
                            state = State::Idle;
                            mot.disable();
                            return;
                        }
                    }
                }
            } break;

            default:
                break;
        }

        mot.step();
        tmr = micros();
    }
}