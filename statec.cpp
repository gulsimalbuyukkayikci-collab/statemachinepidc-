#include <Arduino.h>
#include <ServoTimer2.h>
#include <Packet.h>
#include "Settings.h"

#define DEBUG

Packet pac(Serial);
ServoTimer2 brakeServo;

enum NewCarState {
  STATE_STOP,
  STATE_DRIVING,
  STATE_DECELERATION
};

enum SubState {
  SUB_NONE,
  SUB_COASTING,
  SUB_BRAKING
};

NewCarState carState = STATE_STOP;
SubState subState = SUB_NONE;

int8_t targetSpeed = 0;
int8_t currentSpeed = 0;
GearState lastGear = FORWARD;

float integral_hata = 0.0;
float Kp = 2.5;
float Ki = 0.5;
float dt = 0.1;

unsigned long eski_zaman = 0;

#ifdef DEBUG
bool ledState = false;
void triggerLed(){
    digitalWrite(LED_BUILTIN, ledState);
    ledState = !ledState;
}
#endif

#pragma region Abstraction

void setGear(GearState _state){
    digitalWrite(GEAR_PIN, _state == FORWARD ? HIGH : LOW);
    lastGear = _state;
}

void setBrakeDynamic(int yuzde){
    int servo_sinyali = map(yuzde, 0, 100, BRAKE_OFF, BRAKE_ON);
    brakeServo.write(servo_sinyali);
}

uint8_t getSpeedScaled(){
    float scaled = analogRead(READ_PIN) / 5;
    float mapped = map(scaled, SPEED_IN_MIN, SPEED_IN_MAX, 0, SPEED_RES);

    if(scaled < 5){
        return 0;
    }
    return constrain(mapped, 0, SPEED_RES);
}

void setSpeedScaled(uint8_t _speed){
    uint8_t speed = constrain(_speed, 0, SPEED_RES);
    if(speed == 0){
        analogWrite(MOTOR_PIN, 0);
    }
    else {
        analogWrite(MOTOR_PIN, map(speed, 1, SPEED_RES, SPEED_OUT_MIN, SPEED_OUT_MAX));
    }
}

#pragma endregion

#pragma region Listeners

bool speedListener(int16_t _payload){
    triggerLed();
    targetSpeed = constrain(_payload, -SPEED_RES, SPEED_RES);
    return true;
}

bool motorListener(int16_t _payload){
    triggerLed();
    targetSpeed = constrain(_payload, -SPEED_RES, SPEED_RES);
    setSpeedScaled(_payload);
    pac.sendDiag(_payload != 0 ? DIAG_BACK_MOTOR_RUNNING : DIAG_BACK_MOTOR_STOPPED);
    return true;
}

bool gearListener(int16_t _payload){
    triggerLed();
    setGear(_payload != 0 ? BACKWARD : FORWARD);
    pac.sendDiag(_payload != 0 ? DIAG_BACK_GEAR_BACKWARD : DIAG_BACK_GEAR_FORWARD);
    return true;
}

bool brakeListener(int16_t _payload){
    triggerLed();
    setBrakeDynamic(_payload != 0 ? 100 : 0);
    pac.sendDiag(_payload != 0 ? DIAG_BACK_BRAKE_PRESSED : DIAG_BACK_BRAKE_RELEASED);
    return true;
}

#pragma endregion

void handleControl(){
    float hata = abs(targetSpeed) - abs(currentSpeed);

    if (targetSpeed == 0) {
        carState = STATE_STOP;
        subState = SUB_NONE;
    } 
    else if (hata >= -1.0) {
        carState = STATE_DRIVING;
        subState = SUB_NONE;
    } 
    else {
        carState = STATE_DECELERATION;
        if (abs(hata) > 8.0) {
            subState = SUB_BRAKING;
        } else {
            subState = SUB_COASTING;
        }
    }

    int pwm_komut = 0;
    int fren_komut_yuzdesi = 0;

    switch (carState) {
        
        case STATE_STOP:
            fren_komut_yuzdesi = 100;
            setSpeedScaled(0);
            integral_hata = 0.0;
            break;

        case STATE_DRIVING:
            fren_komut_yuzdesi = 0;
            
            if(targetSpeed > 0 && lastGear != FORWARD) setGear(FORWARD);
            if(targetSpeed < 0 && lastGear != BACKWARD) setGear(BACKWARD);

            integral_hata += hata * dt;
            float pi_cikis = (Kp * hata) + (Ki * integral_hata);
            
            pwm_komut = (int)constrain(pi_cikis * 2, 0, SPEED_RES);
            setSpeedScaled(pwm_komut);
            break;

        case STATE_DECELERATION:
            setSpeedScaled(0);
            integral_hata = 0.0;

            if (subState == SUB_BRAKING) {
                fren_komut_yuzdesi = (int)min(100, abs(hata) * 6);
            } 
            else if (subState == SUB_COASTING) {
                fren_komut_yuzdesi = 0;
            }
            break;
    }

    setBrakeDynamic(fren_komut_yuzdesi);

    #ifdef DEBUG
    Serial.print("DURUM: "); Serial.print(carState);
    Serial.print(" | Hedef: "); Serial.print(targetSpeed);
    Serial.print(" | Anlik: "); Serial.print(currentSpeed);
    Serial.print(" | Motor PWM: "); Serial.print(pwm_komut);
    Serial.print(" | Fren: %"); Serial.println(fren_komut_yuzdesi);
    #endif
}

void setup(){
    pac.begin();

    brakeServo.attach(BRAKE_PIN);
    pinMode(MOTOR_PIN, OUTPUT);
    pinMode(GEAR_PIN, OUTPUT);
    pinMode(READ_PIN, INPUT);
    pinMode(11, OUTPUT);

    #ifdef DEBUG
    pinMode(LED_BUILTIN, OUTPUT);
    #endif

    pac.addListener(CMD_SET_SPEED, speedListener);
    pac.addListener(CMD_SET_MOTOR, motorListener);
    pac.addListener(CMD_SET_GEAR, gearListener);
    pac.addListener(CMD_SET_BRAKE, brakeListener);

    setSpeedScaled(0);
    setBrakeDynamic(100);
    setGear(FORWARD);
}

void loop(){
    pac.performRead();

    currentSpeed = getSpeedScaled() * (lastGear == FORWARD ? 1 : -1);

    pac.sendPacket(CMD_REPORT_SPEED, currentSpeed);

    unsigned long su_anki_zaman = millis();
    if (su_anki_zaman - eski_zaman >= 100) {
        eski_zaman = su_anki_zaman;
        handleControl();
    }
}