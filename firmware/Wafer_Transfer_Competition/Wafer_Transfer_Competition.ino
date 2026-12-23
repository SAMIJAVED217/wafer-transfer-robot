// =====================================================================
// 1번, 3번 라인 이송 + 4번 선 + 집 복귀   (v2)
//   출발 -> 1번 선 경계 + 690 -> 초록(오른쪽) 5/6/7단 -> 맞은편 빨간 같은 단
//   -> 팔 접고 3번 선 경계 + 650 -> 5단 1장
//   -> 팔을 빨간 트레이 앞에서 조금 더 뺀 자세로 두고 4번 선 너머까지 (선 간격 + 바퀴 1바퀴)
//   -> 팔 접고 Z 올린 뒤 출발 자리로 후진 (엔코더 거리)
//
// 작동하던 v1 에서 바뀐 점
//  1) 주행 급출발/급정지 줄임: 출발은 파워를 램프로 올리고, 목표 선 직전에는 40 으로 감속.
//     선 경계 찾기(30)와 jog 마지막 300 카운트(25)는 v1 과 같아서 LINE_OFFSET 은 그대로 씀.
//  2) 직진 보정: 1·2번 바퀴 엔코더 차이를 0 으로 유지 (로봇이 1도 돌면 집는 자세 포크 끝이 약 10mm 밀림).
//     2번 엔코더 방향은 첫 주행에서 자동으로 알아냄. 값이 이상하면 보정을 끄고 v1 처럼 달림.
//  3) 엔코더를 중간에 0 으로 리셋하지 않음 (리셋 명령이 I2C 에서 빠지면 집 위치가 틀어짐). 튀는 값은 거름.
//  4) 손목: 시작 때 손목 명령이 실제로 나가게 하고, 팔 이동이 끝날 때마다 마지막 손목 값을 한 번 더 보냄.
//  5) BUTTON_A / 시리얼 '!' 정지를 주행·Z 이동 중에도 확인 (v1 은 팔 이동 중에만 robot.cpp 가 봤음).
//  6) 바퀴가 안 돌면 정지, 선을 놓쳐 너무 멀리 가면 정지, jog 시간 초과면 정지 (v1 은 그냥 진행).
//  7) 1·3번 선 경계로 선 간격을 재서 4번 선 거리에 씀.
//  8) 4분 관리: 다음 장 + 집까지 시간 안에 못 끝낼 것 같으면 그 장부터 건너뛰고 4번 선·집으로.
//  9) Z 속도: v1 의 z_set_speed(70) 은 robot.h 상한(60) 때문에 거부되어 실제로는 20mm/s 였음 -> 45 로, 결과 출력.
// 10) 로그: 정지할 때 좌우 엔코더 차, 작업 중 로봇이 밀렸는지, 단별/전체 시간.
// 위험하면 BUTTON_A, 시리얼 '!', 또는 전원. 시작 전 팔을 접은 상태로 출발 위치에 두세요.
// =====================================================================
#include "robot.h"

PRIZM prizm;

// ---------------- 시험 설정 ----------------
const int  NUM_LINES = 2;
const int  LINES[2]       = {1, 3};       // 갈 라인 (출발점 기준 몇 번째 검은선)
const long LINE_OFFSET[2] = {690, 650};   // 선 경계에서 더 갈 카운트 (v1 값 그대로)
const int  LINE_LEVELS[2] = {3, 1};       // 라인별로 옮길 장 수 (LEVELS 앞에서부터): 1번 5/6/7단, 3번 5단만
const long LINE_PITCH_COUNTS = 3400;      // 검은선 1칸 기본값. 3번 선에 도착하면 실측값으로 바뀜 (기본값 ±25% 안일 때만)
const long WHEEL_TURN_COUNTS = 2880;      // 바퀴 1바퀴 (약 32cm)
const long HOME_EXTRA_COUNTS = 0;         // 출발 자리보다 더 뒤로 갈 카운트
const int  FOLD_BEFORE_HOME  = 1;         // 1: 4번 선 뒤 팔 접고 Z 올린 다음 후진 (트레이 옆을 지날 때 안전). 0: v1 처럼 편 채로
const int  STEP_CONFIRM  = 0;             // 0: Enter 없이 쭉 진행. 문제 생기면 1 로 바꿔 단계별 확인
const int  NUM_LEVELS = 3;
const int  LEVELS[3]  = {5, 6, 7};        // 꺼내는(=놓는) 순서

// ---------------- 원인 찾기 시험 (대회 때는 반드시 0) ----------------
// 0: 대회 주행
// 1: 팔만 반복 - 주행 없이 실제 순서대로 (빨간 쪽 -> 초록 앞 -> 중간 -> 안) 들어갔다 나옴. 웨이퍼는 안 듦.
//    로봇을 손으로 작업 위치(선 경계 + LINE_OFFSET)에 놓고 실행.
//    매번 상자 가운데로 들어가면 -> 팔·손목은 괜찮음, 원인은 로봇이 서는 위치/방향 (주행)
//    로봇이 가만히 있는데도 왼쪽/오른쪽으로 빗나가면 -> 팔·손목 (손목 서보/혼 나사/유격)
// 2: 손목만 왕복 - 팔은 트레이에서 떨어진 자세에 두고 손목만 +10도/-10도 쪽에서 같은 목표로 돌아옴.
//    멈출 때마다 3초 쉼 -> 포크 끝 위치를 테이프에 표시. 표시가 2mm 넘게 흩어지면 손목 서보(또는 혼) 문제.
// 3: 직선 이동 시험 - 넣기/빼기를 멈춤 없이 한 번에 (robot.cpp 의 arm_linear_interpolation). 웨이퍼는 안 듦.
//    5번 연속 매끄럽게 가운데로 들어가고 나오면 그때 USE_LINEAR = 1.
//    드라이버가 지원 안 하면 'LINEAR_...' 로 멈춤 -> 보드 리셋, USE_LINEAR 는 0 그대로.
const int  TEST_MODE = 0;
const int  TEST_REPEAT = 6;               // 반복 횟수
const int  TEST_LINE_INDEX = 0;
// 넣기/빼기 방식. 0: 경유점마다 멈춤 (지금까지 성공한 방식, 포크가 직선에서 1.5~2.6mm 안)
//                1: 직선 이동 한 번 (멈춤 없음). TEST_MODE 3 으로 확인한 뒤에만 켜기
//                   (실패하면 robot.cpp 가 리셋 전까지 팔 명령을 모두 거부함 -> 그 판은 끝)
const int   USE_LINEAR    = 0;   // 0: 경유점 방식 (짧은 멈춤). 1 은 12월 6일 시험에서 첫 직선 이동 중 CAN 통신이 끊겨 실패 -> 배터리 충전 후 TEST_MODE 3 으로 다시 확인
const float LIN_EMPTY_MMS = 80;   // 빈 포크 직선 속도 (mm/s)
const float LIN_LOAD_MMS  = 50;   // 웨이퍼 든 채 직선 속도 (mm/s). 웨이퍼가 미끄러지면 낮추기           // 손목 보정을 어느 라인 값으로 (0: 1번 라인, 1: 3번 라인)

// ---------------- 4분 시간 관리 ----------------
// 시계는 초록 START 버튼을 누른 순간부터. 대회 시계가 더 일찍 시작하면 MISSION_LIMIT_MS 를 그만큼 줄이세요.
const int TIME_GUARD = 0;                          // 0: 4장(3+1) 항상 다 옮김, 시간이 빠듯하면 경고만 출력
                                                   // 1: 시간 안에 못 끝낼 것 같으면 남은 장 건너뜀
const unsigned long MISSION_LIMIT_MS   = 240000;  // 4분
const unsigned long TIME_MARGIN_MS     = 10000;   // 여유
const unsigned long LEVEL_EST_FIRST_MS = 30000;   // 첫 장을 재기 전 한 장 예상 시간 (재고 나면 실측 최대값 +15%)
const unsigned long LINE_MOVE_EST_MS   = 15000;   // 다음 라인까지 (팔 접기 + 주행 + 경계 찾기 + jog)
const unsigned long FINISH_EST_MS      = 30000;   // 마지막 라인 -> 4번 선 -> 팔 접기 -> 집

// ---------------- 팔 (출발 위치에서 성공한 값, v1 그대로) ----------------
const float APP_J1 = 19.17, APP_J2 = 82.37, APP_J3 = 160.92;
const float INS_J1 = 51.92, INS_J2 = 23.71, INS_J3 = 135.0;
const float MID_J1 = 32.72, MID_J2 = 60.73, MID_J3 = 152.82;   // 앞-안 가운데
const float W1_J1 = 27.97, W1_J2 = 68.76, W1_J3 = 156.1;       // 2/3 지점 (웨이퍼 들고 뺄 때)
const float W2_J1 = 37.91, W2_J2 = 51.44, W2_J3 = 148.72;      // 1/3 지점
const float OUT_J1 = 10.75, OUT_J2 = 93.76, OUT_J3 = 163.88;   // 트레이 앞에서 한 칸 더 뺀 자세
const int APPROACH_SPEED = 150;
const int EMPTY_WORK     = 150;
const int WORK_SPEED     = 120;
const int ACC_EMPTY = 30;   // 45, 70 은 드라이버 오류
const int ACC_LOAD  = 30;
int accNow = 0;
void setAcc(int a) {
  if (a == accNow) return;
  if (arm_acceleration(a, a, 800)) accNow = a;
}

// 손목: robot.cpp 는 J3(0~300도)를 서보 값 0~180 으로 반올림해서 보냄 -> 한 칸 = 1.667도.
// 그래서 트림을 1도 바꾸면 값이 안 바뀌기도(예: 집는 자세 트림 3과 4는 같은 값) 하고 한 칸 바뀌기도 함.
const int WRIST_SETTLE_MS = 0;            // 손목 값을 다시 보낸 뒤 기다리는 시간 (robot.cpp 가 이미 60ms 안정 대기)

const float Z_L5 = -160, Z_L6 = -145, Z_L7 = -130;
const float LIFT_L5 = 13, LIFT_L6 = 13, LIFT_L7 = 20;
const float CARRY_LIFT = 13;
const float Z_TRAVEL = -10;
const float Z_SPEED_MMS = 20;             // v1 이 실제로 쓰던 값 (70 은 robot.h 상한 60 이라 거부됐었음). 45 에서 웨이퍼 떨어짐 -> 20
const int   LIFT_SETTLE_MS = 150;         // 웨이퍼를 든 뒤 빼기 전에 잠깐 기다림 (웨이퍼가 포크 위에 가라앉게)
// 빨간 트레이에 내려놓을 때 단 높이보다 더 내리는 양 (mm). 5단(맨 아래)은 -160 에서 웨이퍼가 포크에서 안 떨어져
// 빼는 포크에 끌려 나왔음 -> 5단만 4mm 더 내림. 그래도 끌려 나오면 6, 8 로. 6·7단은 잘 놓이므로 0
const float PLACE_DOWN_L5 = 4, PLACE_DOWN_L6 = 0, PLACE_DOWN_L7 = 0;
const int   PLACE_SETTLE_MS = 150;        // 내려놓은 뒤 포크를 빼기 전에 잠깐 기다림 (웨이퍼가 트레이에 자리 잡게)
const int   CARRY_SPEED = 45;

float liftFor(int level) {
  if (level == 5) return LIFT_L5;
  if (level == 7) return LIFT_L7;
  return LIFT_L6;
}
float placeDownFor(int level) {
  if (level == 5) return PLACE_DOWN_L5;
  if (level == 7) return PLACE_DOWN_L7;
  return PLACE_DOWN_L6;
}
float zLevel(int level) {
  if (level == 5) return Z_L5;
  if (level == 7) return Z_L7;
  return Z_L6;
}

// ---------------- 주행 설정 ----------------
const int   DRIVE_LIKE_V1 = 1;       // 1: 주행을 v1 과 똑같이 (직진 보정·램프·감속 없음). 트림/오프셋이 v1 주행 자세로 맞춰져 있어서
                                      // 0: 램프 + 목표 선 앞 감속 + 좌우 엔코더 직진 보정
const int   LINE_SENSOR_PORT = 5;
const int   DRIVE_SIGN     = 1;       // +파워가 라인 번호 커지는 쪽이면 1
const int   FORWARD_POWER  = 70;
const int   APPROACH_POWER = 40;      // 목표 선 바로 앞 속도 (급정지 줄이기)
const float SLOW_AT        = 0.65;    // 직전 선(또는 출발)에서 선 간격의 이 비율을 지나면 APPROACH_POWER
const int   CREEP_POWER    = 30;      // 선 경계 찾기 (v1 과 같음)
const int   JOG_FAST_POWER = 60;
const int   JOG_POWER      = 25;      // jog 마지막 300 카운트 (v1 과 같음)
const int   DEBOUNCE_COUNT = 3;
const float RAMP_PER_MS    = 0.25;    // 출발 가속: 1ms 에 파워 0.25 (30 -> 70 에 160ms). 줄이는 건 바로
const int   RAMP_FREE_POWER = 30;     // 여기까지는 바로 냄 (기어가는 속도는 v1 과 똑같이)
const float HEADING_KP     = 0.04;    // 좌우 엔코더 차 1카운트당 파워 보정
const int   HEADING_MAX    = 10;      // 보정 최대 파워
const long  HEADING_GIVEUP = 400;     // 차이가 이만큼 벌어지면 보정 끄기 (방향 판단이 틀렸을 때 안전장치)
const long  STALL_COUNTS   = 5;
const unsigned long STALL_MS = 800;   // 파워를 주는데 이 시간 동안 안 움직이면 정지
const long  DRIFT_WARN_COUNTS = 20;   // 팔 작업 중 바퀴가 이만큼(약 2mm) 넘게 돌면 경고

// ---------------- 공통 상태 ----------------
float curZ = 0;
int lastL = 999, lastR = 999;
unsigned long lastSendMs = 0;
unsigned long missionStart = 0;
unsigned long missionMs() { return millis() - missionStart; }

void stopAll(const char *why) {
  z_stop();
  prizm.setMotorPowers(125, 125);
  delay(10);
  prizm.setMotorPowers(125, 125);
  arm_moves_stop();
  prizm.setRedLED(HIGH);
  Serial.print("STOP: ");
  Serial.println(why);
  Serial.print("  (시작 후 ");
  Serial.print(missionMs() / 1000.0, 1);
  Serial.println(" 초)");
  while (true) { delay(100); }
}

// 주행·Z 이동 중 정지 확인 (팔 이동 중에는 robot.cpp 가 직접 확인함)
void checkEStop() {
  if (prizm.getButton(BUTTON_A)) stopAll("정지 버튼 BUTTON_A");
  while (Serial.available() > 0) {
    if (Serial.read() == '!') stopAll("시리얼 ! 입력");
  }
}

// ---------------- 엔코더 ----------------
// 시작 때 한 번만 기준을 잡고, 그 뒤로는 0 으로 리셋하지 않음.
// I2C 읽기가 실패하면 엄청 큰 값이 오므로, 그 시간에 갈 수 없는 거리로 튀면 다시 읽고 그래도 이상하면 버림.
long encStart[3] = {0, 0, 0};
long encLast[3]  = {0, 0, 0};
unsigned long encLastMs[3] = {0, 0, 0};
int encGlitches = 0;

long readEnc(uint8_t ch) {
  long v = prizm.readEncoderCount(ch);
  unsigned long now = millis();
  long allow = 300 + 8L * (long)(now - encLastMs[ch]);
  for (int k = 0; k < 2 && labs(v - encLast[ch]) > allow; k++) v = prizm.readEncoderCount(ch);
  if (labs(v - encLast[ch]) > allow) { encGlitches++; return encLast[ch]; }
  encLast[ch] = v;
  encLastMs[ch] = now;
  return v;
}
long absPos() { return DRIVE_SIGN * (readEnc(1) - encStart[1]); }   // 출발점 기준 (앞 = +)
long rawR()   { return readEnc(2) - encStart[2]; }                   // 2번 엔코더 원래 부호 그대로

// ---------------- 직진 보정 ----------------
const int HDG_UNKNOWN = 0, HDG_ON = 1, HDG_OFF = 2;
int hdgState = HDG_UNKNOWN;
int enc2Sign = 1;

// 1번 바퀴가 2번 바퀴보다 앞으로 더 간 양 (카운트). 보정이 꺼져 있으면 0
long hdgDiff(long p) {
  if (hdgState != HDG_ON) return 0;
  return p - DRIVE_SIGN * enc2Sign * rawR();
}

int headingCorr(long p) {
  if (DRIVE_LIKE_V1) return 0;                   // v1 주행: 보정 없음
  if (hdgState == HDG_OFF) return 0;
  if (hdgState == HDG_UNKNOWN) {                 // 첫 400 카운트 동안 2번 엔코더 방향 알아내기
    long d1 = DRIVE_SIGN * p;
    if (labs(d1) < 400) return 0;
    long d2 = rawR();
    if (labs(d2) * 10 > labs(d1) * 7 && labs(d2) * 10 < labs(d1) * 13) {
      enc2Sign = ((d1 > 0) == (d2 > 0)) ? 1 : -1;
      hdgState = HDG_ON;
      Serial.print("  직진 보정 켬 (2번 엔코더 부호 ");
      Serial.print(enc2Sign);
      Serial.println(")");
    } else {
      hdgState = HDG_OFF;
      Serial.print("  2번 엔코더 값 이상 (1번 ");
      Serial.print(d1);
      Serial.print(", 2번 ");
      Serial.print(d2);
      Serial.println(") -> 직진 보정 끔, v1 처럼 주행");
      return 0;
    }
  }
  long d = hdgDiff(p);
  if (labs(d) > HEADING_GIVEUP) {
    hdgState = HDG_OFF;
    Serial.print("  좌우 엔코더 차 ");
    Serial.print(d);
    Serial.println(" 로 너무 큼 -> 직진 보정 끔");
    return 0;
  }
  int c = (int)lroundf(HEADING_KP * d);
  if (c > HEADING_MAX) c = HEADING_MAX;
  if (c < -HEADING_MAX) c = -HEADING_MAX;
  return c;
}

// ---------------- 바퀴 출력 ----------------
// 같은 값이어도 150ms 마다 다시 보냄 (I2C 한 번 빠져도 계속 그 파워로 달리지 않게)
void wheelPower(int l, int r) {
  unsigned long now = millis();
  if (l == lastL && r == lastR && now - lastSendMs < 150) return;
  prizm.setMotorPowers(l, r);
  lastL = l; lastR = r; lastSendMs = now;
}

float cmdP = 0;                 // 램프를 적용한 지금 기준 파워 (앞 = +)
unsigned long lastStepMs = 0;
long stallRef = 0;
unsigned long stallSince = 0;

void brake() {
  prizm.setMotorPowers(125, 125);
  delay(10);
  prizm.setMotorPowers(125, 125);  // 한 번 더: 명령 하나 빠져도 멈추게
  lastL = 125; lastR = 125; lastSendMs = millis();
  cmdP = 0;
  delay(190);
}

void driveBegin(long p) {
  lastStepMs = millis();
  stallRef = p;
  stallSince = millis();
}

// 주행 루프에서 매번 부름. target: 앞(+)/뒤(-) 파워, p: 방금 읽은 absPos()
// 올릴 때만 램프, 줄일 때는 바로. 방향이 바뀌면 0 에서 다시.
void driveStep(int target, long p) {
  checkEStop();
  unsigned long now = millis();
  unsigned long dt = now - lastStepMs;
  if (dt > 50) dt = 50;
  lastStepMs = now;
  if (target == 0 || (target > 0 && cmdP < 0) || (target < 0 && cmdP > 0)) cmdP = 0;
  float want = fabsf((float)target);
  float mag = fabsf(cmdP);
  if (DRIVE_LIKE_V1 || want <= mag) mag = want;   // v1 주행: 램프 없이 바로
  else if (mag < RAMP_FREE_POWER) mag = (want < RAMP_FREE_POWER) ? want : (float)RAMP_FREE_POWER;
  else { mag += RAMP_PER_MS * dt; if (mag > want) mag = want; }
  cmdP = (target >= 0) ? mag : -mag;

  int base = (int)lroundf(cmdP);
  int c = (base != 0) ? headingCorr(p) : 0;
  int pl = base - c, pr = base + c;            // 앞서간 바퀴를 늦추고 뒤처진 바퀴를 당김
  if (base > 0) { if (pl < 0) pl = 0; if (pr < 0) pr = 0; }
  if (base < 0) { if (pl > 0) pl = 0; if (pr > 0) pr = 0; }
  wheelPower(DRIVE_SIGN * pl, DRIVE_SIGN * pr);

  if (labs(p - stallRef) > STALL_COUNTS || mag < 15) { stallRef = p; stallSince = now; }
  else if (now - stallSince > STALL_MS) stopAll("바퀴가 안 돎: 막힘 / 1번 엔코더 선 / 모터 선 확인");
}

// ---------------- Z ----------------
// Z 펄스는 하드웨어 타이머가 냄 -> 팔과 동시에 움직여도 됨. 기다리는 동안 정지 버튼 확인
bool zBusy = false;
void zWait() {
  if (!zBusy) return;
  unsigned long t0 = millis();
  while (!z_move_update()) {
    checkEStop();
    if (millis() - t0 > 20000) stopAll("Z 이동 시간 초과");
    delay(1);
  }
  zBusy = false;
}
void zStart(float t) {
  zWait();                                   // 앞 이동이 안 끝났으면 먼저 끝냄
  int step = (int)lroundf(t - curZ);
  if (step == 0) return;
  z_move_start(step);
  curZ += step;
  zBusy = true;
}
void zTo(float t) { zStart(t); zWait(); }

void waitEnter(const char *what) {
  Serial.print("[다음] ");
  Serial.println(what);
  if (STEP_CONFIRM == 0) return;
  Serial.println("   -> Enter (기다리는 동안 z 1 / z -1 로 Z 미세 조정)");
  while (Serial.available() > 0) Serial.read();
  while (true) {
    while (Serial.available() == 0) { delay(10); }
    String in = Serial.readStringUntil('\n');
    in.trim();
    if (in.startsWith("z ")) {
      float d = in.substring(2).toFloat();
      if (d <= 10 && d >= -10) zTo(curZ + d);
      Serial.print("  Z = ");
      Serial.println(curZ, 1);
      continue;
    }
    return;
  }
}

// ---------------- 팔 ----------------
bool armTry(float j1, float j2, float j3, int speed) {
  // 한 관절은 많이, 다른 관절은 아주 조금 움직이면 라이브러리가 "비례 속도 < 1" 로 거부함
  // -> 그런 경우 조금 움직이는 관절을 먼저 따로 움직이고 나머지를 움직임
  int32_t p1 = 0, p2 = 0;
  if (arm_get_positions(p1, p2)) {
    float c1 = p1 * 90.0 / 25000.0;
    float c2 = p2 * 90.0 / 25000.0;
    float d1 = j1 - c1; if (d1 < 0) d1 = -d1;
    float d2 = j2 - c2; if (d2 < 0) d2 = -d2;
    float big = d1; float small = d2;
    if (d2 > d1) { big = d2; small = d1; }
    if (small > 0.05 && speed * small / big < 1.0) {
      Serial.println("  (한 관절 이동량이 너무 작아 두 번에 나눠 이동)");
      if (d1 < d2) { if (!arm_all_interpolation(j1, c2, j3, speed)) return false; }
      else         { if (!arm_all_interpolation(c1, j2, j3, speed)) return false; }
    }
  }
  return arm_all_interpolation(j1, j2, j3, speed);
}

// robot.cpp 와 PRIZM 라이브러리가 각각 "마지막에 보낸 손목 값"을 기억해서, 같은 값이면 안 보냄.
// I2C 로 한 번 빠지면 둘 다 보냈다고 믿고 다시 안 보냄 -> 팔 이동이 끝날 때마다 같은 값을 강제로 한 번 더 보냄.
// 값은 robot.cpp 와 같은 식(lroundf(J3 * 180/300))이라 robot.cpp 가 기억하는 값과 어긋나지 않음.
void wristResend(float j3) {
  int mapped = (int)lroundf(j3 * (180.0f / 300.0f));
  if (mapped < 0) mapped = 0;
  if (mapped > 180) mapped = 180;
  prizm.lastPosition_1 = 255;                // 라이브러리 캐시 무시
  prizm.setServoPosition(1, (uint8_t)mapped);
  delay(WRIST_SETTLE_MS);
}

void armTo(float j1, float j2, float j3, int speed) {
  if (!armTry(j1, j2, j3, speed)) {
    if (prizm.getButton(BUTTON_A)) stopAll("정지 버튼 (팔 이동 중)");
    Serial.println("  팔 이동 거부 -> arm_hold() 후 재시도");
    if (!arm_hold()) stopAll("arm_hold 실패");
    delay(300);
    if (!armTry(j1, j2, j3, speed)) stopAll(USE_LINEAR
        ? "팔 이동 실패 (직선 이동 중 중단된 것 같음: 드라이버가 직선 모드 미지원). 보드 리셋 후 USE_LINEAR = 0"
        : "팔 이동 실패. 라이브러리가 한 번 이동을 중단하면 리셋 전까지 팔 명령을 모두 거부함 -> 보드 리셋(필요하면 24V 껐다 켜기)");
  }
  wristResend(j3);
}

// 직선 이동 시도. 출발 전에 거부되면(경로 계산 실패 등) false -> 아래 경유점 방식으로 대신 감.
// 움직이는 도중 실패하면 robot.cpp 가 팔 명령을 잠그므로 다음 armTo 에서 정지함.
bool linTry(float j1, float j2, float j3, float mms) {
  if (!arm_linear_interpolation(j1, j2, j3, mms)) {
    Serial.println("  직선 이동 실패 -> 경유점 방식으로 대신 이동");
    return false;
  }
  wristResend(j3);
  return true;
}

// 포크 끝을 직선으로 한 번에 이동 (중간 멈춤 없음). 시험용: 실패하면 바로 정지
void linTo(float j1, float j2, float j3, float mms) {
  if (!arm_linear_interpolation(j1, j2, j3, mms))
    stopAll("직선 이동 실패 (드라이버 미지원 또는 경로 오차). 보드 리셋 후 USE_LINEAR = 0");
  wristResend(j3);
}

// 오른쪽(초록) 손목 보정 (v1 값 그대로)
const float RIGHT_J3_TRIM = 4;
const float LINE_RIGHT_J3_EXTRA[2] = {0, 1};
float lineExtraR = 0;
float rJ3(float j3) { return j3 + RIGHT_J3_TRIM + lineExtraR; }

// 맞은편(왼쪽, 빨강): 좌우 대칭 (v1 값 그대로)
float mJ1(float j1) { return -j1; }
float mJ2(float j2) { return -j2; }
const float MIRROR_J3_TRIM = 5;    // 놓는 쪽 손목 (사용자 설정 5)
float mJ3(float j3) { return 300.0 - j3 + MIRROR_J3_TRIM; }

void insertR() {                         // 빈 포크: 앞 -> 중간 -> 안
  setAcc(ACC_EMPTY);
  if (USE_LINEAR && linTry(INS_J1, INS_J2, rJ3(INS_J3), LIN_EMPTY_MMS)) return;
  armTo(MID_J1, MID_J2, rJ3(MID_J3), EMPTY_WORK);
  armTo(INS_J1, INS_J2, rJ3(INS_J3), EMPTY_WORK);
}
void retractR() {                        // 웨이퍼 든 채: 안 -> 1/3 -> 2/3 -> 4번째 빼기 자세
  setAcc(ACC_LOAD);
  if (USE_LINEAR && linTry(OUT_J1, OUT_J2, rJ3(OUT_J3), LIN_LOAD_MMS)) return;
  armTo(W2_J1, W2_J2, rJ3(W2_J3), WORK_SPEED);
  armTo(W1_J1, W1_J2, rJ3(W1_J3), WORK_SPEED);
  armTo(OUT_J1, OUT_J2, rJ3(OUT_J3), WORK_SPEED);
}
void insertL() {                         // 웨이퍼 든 채: 앞 -> 중간 -> 안
  if (USE_LINEAR && linTry(mJ1(INS_J1), mJ2(INS_J2), mJ3(INS_J3), LIN_LOAD_MMS)) return;
  armTo(mJ1(MID_J1), mJ2(MID_J2), mJ3(MID_J3), WORK_SPEED);
  armTo(mJ1(INS_J1), mJ2(INS_J2), mJ3(INS_J3), WORK_SPEED);
}
void retractL() {                        // 빈 포크: 안 -> 중간 -> 앞
  setAcc(ACC_EMPTY);
  if (USE_LINEAR && linTry(mJ1(APP_J1), mJ2(APP_J2), mJ3(APP_J3), LIN_EMPTY_MMS)) return;
  armTo(mJ1(MID_J1), mJ2(MID_J2), mJ3(MID_J3), EMPTY_WORK);
  armTo(mJ1(APP_J1), mJ2(APP_J2), mJ3(APP_J3), EMPTY_WORK);
}

void printVolt(const char *tag) {
  Serial.print("  [전압 ");
  Serial.print(tag);
  Serial.print("] PRIZM 배터리 = ");
  Serial.print(prizm.getBatteryVoltage(), 2);
  Serial.println(" V");
}

bool armAlive() {
  for (int i = 0; i < 10; i++) {
    int32_t p1 = 0, p2 = 0;
    int32_t sw = 0;
    bool ok = arm_get_positions(p1, p2) && drive[0].GetStatusword(sw);
    if (ok) {
      Serial.print("  팔 응답 OK  J1=");
      Serial.print(p1 * 90.0 / 25000.0, 2);
      Serial.print(" J2=");
      Serial.print(p2 * 90.0 / 25000.0, 2);
      Serial.print("  J1 상태=0x");
      Serial.println(sw, HEX);
      bool posMode = (drive[0].GetMode() == robowell::AServoMode::Position) && (drive[1].GetMode() == robowell::AServoMode::Position);
      if (!posMode) Serial.println("  하지만 위치(Position) 모드가 아님 -> 원점이 안 잡힌 상태");
      return ((sw & 0x6F) == 0x27) && posMode;
    }
    delay(300);
  }
  Serial.println("  팔 드라이버 응답 없음 (3초)");
  return false;
}

bool homeArm() {
  for (int k = 1; k <= 3; k++) {
    Serial.print("[팔 원점 시도 ");
    Serial.print(k);
    Serial.println("]");
    arm_home();
    delay(300);
    if (armAlive()) return true;
    delay(1500);
  }
  return false;
}

void ensureArm() {
  if (armAlive()) return;
  Serial.println("  -> 드라이버가 꺼졌다 켜진 것 같음. 팔이 접혀 있으니 원점을 다시 잡습니다");
  delay(1500);
  bool ok = homeArm();
  accNow = arm_acceleration(30, 30, 800) ? 30 : 0;
  if (!ok) stopAll("팔 드라이버 복구 실패: 24V 배터리/전원선/CAN 선 확인");
}

// ---------------- 주행 ----------------
long measuredPitch = 0;
long pitchEst() { return measuredPitch > 0 ? measuredPitch : LINE_PITCH_COUNTS; }

bool waitForSensor(int target, int power, unsigned long limitMs) {
  unsigned long t0 = millis();
  int streak = 0;
  long p = absPos();
  driveBegin(p);
  while (streak < DEBOUNCE_COUNT) {
    if (millis() - t0 >= limitMs) { brake(); return false; }
    if (prizm.getLineSensor(LINE_SENSOR_PORT) == target) streak++; else streak = 0;
    driveStep(power, p);
    delay(5);
    p = absPos();
  }
  return true;
}

// 앞으로 n 개의 검은선을 지나친 뒤, 마지막 선의 경계(출발 쪽 가장자리)에 정밀 정지
const int ST_SKIP = 0, ST_WHITE = 1, ST_BLACK = 2;
bool goToLine(int n) {
  int count = 0, black = 0, white = 0;
  long p = absPos();
  long startAbs = p;
  long lastLineAbs = p;
  bool havePrev = false;
  // 시작할 때 이미 검은선 위면 (직전 라인을 덜 벗어남) 그 선은 세지 않고 지나감
  int state = (prizm.getLineSensor(LINE_SENSOR_PORT) == 1) ? ST_SKIP : ST_WHITE;
  long overrun = (long)((n + 1.2f) * pitchEst());   // 이보다 멀리 가면 선을 놓친 것
  unsigned long t0 = millis();
  driveBegin(p);
  while (true) {
    if (millis() - t0 > 20000) { brake(); Serial.println("  20초 안에 선을 못 셈"); return false; }
    if (p - startAbs > overrun) { brake(); Serial.println("  예상 거리를 넘음 -> 선을 놓친 것"); return false; }
    int s = prizm.getLineSensor(LINE_SENSOR_PORT);
    if (s == 1) { black++; white = 0; } else { white++; black = 0; }
    if (state == ST_SKIP) {
      if (white >= DEBOUNCE_COUNT) state = ST_WHITE;
    } else if (state == ST_WHITE) {
      if (black >= DEBOUNCE_COUNT) state = ST_BLACK;
    } else if (white >= DEBOUNCE_COUNT) {          // 선을 다 지나감
      count++;
      lastLineAbs = p;
      havePrev = true;
      Serial.print("  선 통과 ");
      Serial.print(count);
      Serial.print("  (위치 ");
      Serial.print(p);
      Serial.println(")");
      if (count >= n) break;
      state = ST_WHITE;
    }
    // 다음이 목표 선이면 미리 감속 -> 급정지 줄임
    int pw = FORWARD_POWER;
    if (!DRIVE_LIKE_V1 && count == n - 1) {
      long from = havePrev ? lastLineAbs : startAbs;
      if (state == ST_BLACK || p - from >= (long)(SLOW_AT * pitchEst())) pw = APPROACH_POWER;
    }
    driveStep(pw, p);
    delay(5);
    p = absPos();
  }
  brake();
  // 경계 찾기: v1 과 같은 순서·속도 (그래서 LINE_OFFSET 그대로 유효)
  if (!waitForSensor(1, -CREEP_POWER, 4000)) return false;
  if (!waitForSensor(0, -CREEP_POWER, 4000)) return false;
  brake();
  if (!waitForSensor(1, CREEP_POWER, 4000)) return false;
  brake();
  return true;
}

void jog(long n) {
  long p = absPos();
  long goal = p + n;
  int dir = (n > 0) ? 1 : -1;
  unsigned long t0 = millis();
  driveBegin(p);
  while ((goal - p) * dir > 0) {
    long left = (goal - p) * dir;
    int pw = (left > 300) ? JOG_FAST_POWER : JOG_POWER;
    driveStep(dir * pw, p);
    if (millis() - t0 > 20000) { brake(); stopAll("jog 시간 초과 (v1 은 여기서 그냥 진행해서 엉뚱한 곳에서 팔을 폈음)"); }
    delay(5);
    p = absPos();
  }
  brake();
  Serial.print("  jog 끝: 목표보다 ");
  Serial.print(absPos() - goal);
  Serial.println(" 카운트");
}

// 출발 자리(위치 0)로 후진. 마지막 600 카운트는 천천히
bool goHome() {
  long goal = -HOME_EXTRA_COUNTS;
  unsigned long t0 = millis();
  long p = absPos();
  driveBegin(p);
  while (p > goal) {
    long left = p - goal;
    int pw = (left < 600) ? CREEP_POWER : FORWARD_POWER;
    driveStep(-pw, p);
    if (millis() - t0 > 25000) { brake(); return false; }
    delay(5);
    p = absPos();
  }
  brake();
  Serial.print("  출발점 기준 ");
  Serial.print(absPos());
  Serial.println(" 카운트에서 정지");
  return true;
}

void reportPose(const char *tag) {
  long p = absPos();
  Serial.print("  [");
  Serial.print(tag);
  Serial.print("] 위치 ");
  Serial.print(p);
  if (hdgState == HDG_ON) {
    Serial.print("  좌우 엔코더 차 ");
    Serial.print(hdgDiff(p));
  } else {
    Serial.print("  2번 엔코더 ");
    Serial.print(rawR());
  }
  Serial.print("  시간 ");
  Serial.print(missionMs() / 1000.0, 1);
  Serial.println(" 초");
}

// ---------------- 시간 관리 ----------------
unsigned long levelEstMs = LEVEL_EST_FIRST_MS;
unsigned long levelMaxMs = 0;
int levelsDone = 0, levelsSkipped = 0;

unsigned long finishEstFrom(int k) {      // k 번째 라인 작업이 끝난 뒤 집까지
  return (unsigned long)(NUM_LINES - 1 - k) * LINE_MOVE_EST_MS + FINISH_EST_MS;
}
bool timeAllows(unsigned long needMs) {
  return missionMs() + needMs + TIME_MARGIN_MS <= MISSION_LIMIT_MS;
}

// ---------------- 한 장 이송 (v1 순서 그대로) ----------------
void transferLevel(int level) {
  float zIn = zLevel(level);
  unsigned long t0 = millis();
  Serial.print("===== ");
  Serial.print(level);
  Serial.println("단 =====");

  zStart(zIn);
  setAcc(ACC_EMPTY);
  armTo(APP_J1, APP_J2, rJ3(APP_J3), APPROACH_SPEED);
  zWait();
  waitEnter("넣기");
  insertR();
  zTo(zIn + liftFor(level));            // 들기
  delay(LIFT_SETTLE_MS);
  waitEnter("빼기");
  retractR();

  zStart(zIn + CARRY_LIFT);
  armTo(mJ1(APP_J1), mJ2(APP_J2), mJ3(APP_J3), CARRY_SPEED);
  zWait();
  waitEnter("맞은편 넣기");
  insertL();
  zTo(zIn - placeDownFor(level));       // 내려놓기 (5단은 더 낮게)
  delay(PLACE_SETTLE_MS);
  retractL();

  Serial.print("  ");
  Serial.print(level);
  Serial.print("단 끝: ");
  Serial.print((millis() - t0) / 1000.0, 1);
  Serial.println(" 초");
}

// ---------------- 원인 찾기 시험 ----------------
void endTest(const char *what) {
  Serial.print("TEST END: ");
  Serial.println(what);
  prizm.setGreenLED(HIGH);
  while (true) { delay(100); }
}

// 시험 1: 주행 없이 실제 집기 순서만 반복 (웨이퍼는 들지 않음: 넣기 -> 3초 -> 빼기)
void testArmOnly() {
  lineExtraR = LINE_RIGHT_J3_EXTRA[TEST_LINE_INDEX];
  Serial.println("##### 시험 1: 팔만 반복. 로봇은 가만히 있어야 함 (바퀴 엔코더 변화도 찍음)");
  long p0 = prizm.readEncoderCount(1);
  zStart(zLevel(5));
  for (int r = 1; r <= TEST_REPEAT; r++) {
    Serial.print("--- ");
    Serial.print(r);
    Serial.println(" 번째");
    setAcc(ACC_EMPTY);
    armTo(mJ1(APP_J1), mJ2(APP_J2), mJ3(APP_J3), APPROACH_SPEED);   // 실제처럼 빨간 쪽에서 출발
    armTo(APP_J1, APP_J2, rJ3(APP_J3), APPROACH_SPEED);
    zWait();
    insertR();
    Serial.print("  안쪽 자세. 3초 동안 포크가 상자 가운데인지 보세요. 바퀴 엔코더 변화 ");
    Serial.println(prizm.readEncoderCount(1) - p0);
    delay(3000);
    armTo(MID_J1, MID_J2, rJ3(MID_J3), EMPTY_WORK);
    armTo(APP_J1, APP_J2, rJ3(APP_J3), EMPTY_WORK);
  }
  armTo(0, 0, 150, APPROACH_SPEED);
  zTo(Z_TRAVEL);
}

// 시험 2: 손목만. 팔은 트레이에서 떨어진 자세(OUT), Z 는 이동 높이
void testWrist() {
  lineExtraR = LINE_RIGHT_J3_EXTRA[TEST_LINE_INDEX];
  float target = rJ3(OUT_J3);
  Serial.println("##### 시험 2: 손목만 왕복. 멈출 때마다 포크 끝 위치를 테이프에 표시하세요");
  setAcc(ACC_EMPTY);
  armTo(OUT_J1, OUT_J2, target, APPROACH_SPEED);
  for (int r = 1; r <= TEST_REPEAT; r++) {
    bool fromAbove = (r % 2) == 1;
    armTo(OUT_J1, OUT_J2, fromAbove ? target + 10 : target - 10, EMPTY_WORK);
    armTo(OUT_J1, OUT_J2, target, EMPTY_WORK);
    Serial.print("--- ");
    Serial.print(r);
    Serial.print(" 번째: ");
    Serial.print(fromAbove ? "+10도 쪽" : "-10도 쪽");
    Serial.println("에서 목표로 돌아옴. 3초 안에 표시");
    delay(3000);
  }
  armTo(0, 0, 150, APPROACH_SPEED);
}

// 시험 3: 직선 이동. 로봇은 작업 위치에 가만히, 웨이퍼는 들지 않음 (빈 포크가 웨이퍼 아래로 들어갔다 나옴)
void testLinear() {
  lineExtraR = LINE_RIGHT_J3_EXTRA[TEST_LINE_INDEX];
  Serial.println("##### 시험 3: 넣기/빼기를 직선 한 번에. 멈춤 없이 매끄럽게, 상자 가운데로 가는지 보세요");
  zStart(zLevel(5));
  for (int r = 1; r <= TEST_REPEAT; r++) {
    Serial.print("--- ");
    Serial.print(r);
    Serial.println(" 번째");
    setAcc(ACC_EMPTY);
    armTo(mJ1(APP_J1), mJ2(APP_J2), mJ3(APP_J3), APPROACH_SPEED);
    armTo(APP_J1, APP_J2, rJ3(APP_J3), APPROACH_SPEED);
    zWait();
    linTo(INS_J1, INS_J2, rJ3(INS_J3), LIN_EMPTY_MMS);    // 앞 -> 안, 한 번에
    delay(2000);
    linTo(OUT_J1, OUT_J2, rJ3(OUT_J3), LIN_LOAD_MMS);     // 안 -> 빼기 자세, 한 번에 (웨이퍼 들 때 속도)
  }
  armTo(0, 0, 150, APPROACH_SPEED);
  zTo(Z_TRAVEL);
}

void setup() {
  serial_ready();
  prizm.PrizmBegin();                   // 초록 START 버튼을 누를 때까지 여기서 기다림
  missionStart = millis();              // 4분 시계 시작
  system_init();
  prizm.setMotorInvert(1, 0);
  prizm.setMotorInvert(2, 1);
  // 라이브러리 캐시(처음 90)와 robot.cpp 기억값(처음 90)이 같아서, 그냥 두면 아래 150도(=90) 명령이 서보로 안 나감
  prizm.lastPosition_1 = 255;
  setServoControl(1, 150, 50);
  delay(200);
  z_homing();
  delay(200);
  if (!homeArm()) stopAll("팔 원점 3번 실패: 24V 배터리 충전 상태, 드라이버 CAN 선 확인 후 전원 껐다 켜기");
  if (!z_set_speed(Z_SPEED_MMS)) Serial.println("  Z 속도 설정 거부 (robot.h 범위 1~60) -> 기본값 그대로");
  z_set_accel(100.0);
  Serial.print("  Z 속도 ");
  Serial.print(z_get_speed(), 1);
  Serial.println(" mm/s");
  accNow = arm_acceleration(30, 30, 800) ? 30 : 0;
  curZ = 0;
  zTo(Z_TRAVEL);
  Serial.println("READY (원점 완료)");
  printVolt("시작");
  if (TEST_MODE == 1) { testArmOnly(); printVolt("시험 끝"); endTest("팔만 반복"); }
  if (TEST_MODE == 2) { testWrist();   printVolt("시험 끝"); endTest("손목만 왕복"); }
  if (TEST_MODE == 3) { testLinear();  printVolt("시험 끝"); endTest("직선 이동"); }

  // ---------- 주행 ----------
  printVolt("주행 전");
  armAlive();
  prizm.resetEncoders();                // 출발 자리 = 위치 0 (이 뒤로는 리셋 안 함)
  delay(50);
  encStart[1] = readEnc(1);
  encStart[2] = readEnc(2);
  long lineEdge[2] = {0, 0};
  int atLine = 0;
  for (int k = 0; k < NUM_LINES; k++) {
    int target = LINES[k];
    if (k > 0) {                        // 주행 전 팔 접기 (Z 는 그대로: 접힌 팔은 로봇 몸 위)
      setAcc(ACC_EMPTY);
      armTo(0, 0, 150, APPROACH_SPEED);
    }
    Serial.print("### 라인 ");
    Serial.print(target);
    Serial.println(" 로 주행");
    if (!goToLine(target - atLine)) stopAll("선을 못 찾음 (또는 선을 놓쳐 너무 멀리 감)");
    lineEdge[k] = absPos();
    if (k == 0) {
      Serial.print("  출발 -> ");
      Serial.print(target);
      Serial.print("번 선 경계 ");
      Serial.print(lineEdge[k]);
      Serial.println(" 카운트");
    } else {
      long pm = (lineEdge[k] - lineEdge[k - 1]) / (LINES[k] - LINES[k - 1]);
      Serial.print("  선 간격 실측 ");
      Serial.print(pm);
      Serial.print(" 카운트 (기본값 ");
      Serial.print(LINE_PITCH_COUNTS);
      Serial.print(")");
      if (pm > LINE_PITCH_COUNTS * 3 / 4 && pm < LINE_PITCH_COUNTS * 5 / 4) {
        measuredPitch = pm;
        Serial.println(" -> 4번 선 거리에 사용");
      } else {
        Serial.println(" -> 범위 밖이라 기본값 사용");
      }
    }
    jog(LINE_OFFSET[k]);
    atLine = target;
    lineExtraR = LINE_RIGHT_J3_EXTRA[k];
    reportPose("작업 위치 도착");
    printVolt("주행 후");
    ensureArm();

    long arriveP = absPos();
    long arriveR = rawR();
    unsigned long tl = millis();
    for (int i = 0; i < LINE_LEVELS[k]; i++) {
      unsigned long need = levelEstMs + finishEstFrom(k);
      if (!timeAllows(need) && !TIME_GUARD) {
        Serial.print("  경고: 시간이 빠듯함 (지금 ");
        Serial.print(missionMs() / 1000.0, 1);
        Serial.println(" 초) - 그래도 옮김");
      }
      if (!timeAllows(need) && TIME_GUARD) {
        levelsSkipped += LINE_LEVELS[k] - i;
        Serial.print("  시간 부족: ");
        Serial.print(LEVELS[i]);
        Serial.print("단부터 건너뜀 (지금 ");
        Serial.print(missionMs() / 1000.0, 1);
        Serial.print(" 초, 필요 예상 ");
        Serial.print(need / 1000.0, 1);
        Serial.println(" 초)");
        break;
      }
      unsigned long ts = millis();
      transferLevel(LEVELS[i]);
      unsigned long used = millis() - ts;
      if (used > levelMaxMs) levelMaxMs = used;
      levelEstMs = levelMaxMs + levelMaxMs / 7;   // 실측 최대값 + 약 15%
      levelsDone++;
      // 팔이 움직이는 동안 로봇(바퀴)이 밀렸는지
      long dp = absPos() - arriveP;
      long dr = rawR() - arriveR;
      Serial.print("  작업 중 바퀴 변화: 1번 ");
      Serial.print(dp);
      Serial.print(", 2번 ");
      Serial.print(dr);
      if (labs(dp) > DRIFT_WARN_COUNTS || labs(dr) > DRIFT_WARN_COUNTS) Serial.println("  <- 팔이 움직일 때 로봇이 밀림 (포크가 어긋나는 원인)");
      else Serial.println("  (안 밀림)");
    }
    Serial.print("### 라인 ");
    Serial.print(target);
    Serial.print(" 끝: ");
    Serial.print((millis() - tl) / 1000.0, 1);
    Serial.print(" 초  (시작 후 ");
    Serial.print(missionMs() / 1000.0, 1);
    Serial.println(" 초)");
  }

  // ---------- 4번 선 너머까지 (팔은 빨간 트레이 앞에서 한 칸 더 뺀 자세) ----------
  setAcc(ACC_EMPTY);
  armTo(mJ1(OUT_J1), mJ2(OUT_J2), mJ3(OUT_J3), EMPTY_WORK);
  long fourth = pitchEst() + WHEEL_TURN_COUNTS;
  Serial.print("### 4번 선 밟으러 ");
  Serial.print(fourth);
  Serial.println(" 카운트 전진 (선 간격 + 바퀴 1바퀴, 선 감지 없이 거리로)");
  jog(fourth);
  reportPose("4번 선 너머");

  // ---------- 집으로 ----------
  if (FOLD_BEFORE_HOME) {
    zStart(Z_TRAVEL);                   // 팔 접는 동안 Z 도 같이 올림
    setAcc(ACC_EMPTY);
    armTo(0, 0, 150, APPROACH_SPEED);
    zWait();
  }
  Serial.println("### 집으로 (출발 자리까지 후진)");
  if (!goHome()) stopAll("집으로 가다가 시간 초과");
  reportPose("집 도착");
  prizm.setRedLED(HIGH);
  Serial.print("DONE  ");
  Serial.print(missionMs() / 1000.0, 1);
  Serial.print(" 초 (START 버튼부터)  옮긴 장 ");
  Serial.print(levelsDone);
  Serial.print("  건너뛴 장 ");
  Serial.print(levelsSkipped);
  Serial.print("  한 장 최대 ");
  Serial.print(levelMaxMs / 1000.0, 1);
  Serial.print(" 초  엔코더 튄 값 ");
  Serial.println(encGlitches);
}

void loop() {
  delay(100);
}
