// scout_servo.ino — Arduino Uno 용 pan-tilt 서보 컨트롤러
//
// 핀 매핑:
//   D9  : pan servo  신호선 (노랑)
//   D10 : tilt servo 신호선 (노랑)
//   GND : DC-DC GND 와 공통 접지 필수 (서보 전원은 외부 5V DC-DC 사용)
//
// 시리얼 프로토콜 (115200 8N1, line 단위 ASCII, '\n' 종료):
//   PC -> Arduino:
//     "P<int>,T<int>\n"  목표 각도 (deg, -90 ~ +90 정수)
//                        예: "P0,T0"    (중앙)
//                            "P45,T-10" (우측 45°, 아래 10°)
//     "R\n"              목표를 (0, 0) 으로 리셋
//   Arduino -> PC:
//     "S<int>,<int>\n"   현재 추정 각도 (50Hz echo)
//     "B\n"              boot/ready (setup 직후 1회)
//
// 움직임은 1°/loop ramp 로 부드럽게 (≈ 50°/s). 서보 jitter 완화 + 외부 5V
// 전원의 inrush 부하 완화 목적.

#include <Servo.h>

const int PIN_PAN  = 9;
const int PIN_TILT = 10;

const int ANGLE_MIN = -90;
const int ANGLE_MAX = +90;
const int RAMP_STEP = 1;          // deg per loop iteration
const unsigned long LOOP_MS   = 20;   // 50Hz
const unsigned long REPORT_MS = 20;   // S 라인 echo 주기

Servo panServo, tiltServo;

int curPan  = 0,  curTilt  = 0;   // -90..+90 (signed)
int tgtPan  = 0,  tgtTilt  = 0;

String lineBuf;
unsigned long lastReport = 0;

static inline int clampDeg(int v) {
  if (v < ANGLE_MIN) return ANGLE_MIN;
  if (v > ANGLE_MAX) return ANGLE_MAX;
  return v;
}

// 시리얼 한 줄 처리 ("P15,T-5", "R")
void handleLine(const String& s) {
  if (s.length() == 0) return;
  if (s[0] == 'R') {
    tgtPan = 0;
    tgtTilt = 0;
    return;
  }
  // "P<int>,T<int>"
  if (s[0] != 'P') return;
  int commaIdx = s.indexOf(',');
  if (commaIdx < 2) return;
  int tIdx = s.indexOf('T', commaIdx);
  if (tIdx < 0) return;
  int p = s.substring(1, commaIdx).toInt();
  int t = s.substring(tIdx + 1).toInt();
  tgtPan  = clampDeg(p);
  tgtTilt = clampDeg(t);
}

void writeServos() {
  // Servo.write(0..180), 중앙 = 90
  panServo.write(curPan  + 90);
  tiltServo.write(curTilt + 90);
}

void setup() {
  Serial.begin(115200);
  lineBuf.reserve(32);

  panServo.attach(PIN_PAN);
  tiltServo.attach(PIN_TILT);
  // 중앙 (1500us = 90°) 으로 시작
  panServo.writeMicroseconds(1500);
  tiltServo.writeMicroseconds(1500);
  delay(500);                       // 서보 settle

  Serial.println("B");
}

void loop() {
  // 1) 시리얼 line 수집
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        handleLine(lineBuf);
        lineBuf = "";
      }
    } else {
      if (lineBuf.length() < 31) lineBuf += c;
    }
  }

  // 2) 목표로 1° ramp
  if      (curPan  < tgtPan)  curPan  += RAMP_STEP;
  else if (curPan  > tgtPan)  curPan  -= RAMP_STEP;
  if      (curTilt < tgtTilt) curTilt += RAMP_STEP;
  else if (curTilt > tgtTilt) curTilt -= RAMP_STEP;

  writeServos();

  // 3) 50Hz 상태 echo
  unsigned long now = millis();
  if (now - lastReport >= REPORT_MS) {
    Serial.print('S');
    Serial.print(curPan);
    Serial.print(',');
    Serial.println(curTilt);
    lastReport = now;
  }

  delay(LOOP_MS);
}
