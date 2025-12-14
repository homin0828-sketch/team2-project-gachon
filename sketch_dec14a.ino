#include <Adafruit_NeoPixel.h>  // 네오픽셀 제어 라이브러리

// ===== 시리얼(센서 모니터링) 옵션 =====
#define ENABLE_SERIAL            1       // 1: 시리얼 출력 활성, 0: 비활성
#define SERIAL_BAUD              9600    // 시리얼 통신 속도(baud)
#define SENSOR_LOG_PERIOD_MS     200     // 센서 로그 출력 주기(ms)
#define SERIAL_PLOTTER_FORMAT    0       // 1: Serial Plotter 형식, 0: 일반 텍스트

// ===== 핀 정의 =====
#define PIN_NEOPIXEL   6         // 네오픽셀 데이터 핀(D6)
#define NUM_PIXELS     12        // 네오픽셀 LED 개수(12구)
#define PIN_BUTTON     2         // 푸시버튼 핀(D2: 외부 인터럽트 가능)
#define PIN_LDR        A0        // 조도센서(LDR) 아날로그 입력 핀
#define PIN_HALL       A1        // 홀센서(자석) 아날로그 입력 핀

// ===== 히스테리시스 임계값(켜짐/꺼짐 분리) =====
// 켤 때는 더 높은 임계(ON), 끌 때는 더 낮은 임계(OFF)로 깜빡임 방지
static const int   LDR_ON_THRESHOLD         = 400;   // LDR ≥ 400일 때 '켜짐' 조건
static const int   LDR_OFF_THRESHOLD        = 300;   // LDR < 300이면 '꺼짐' 조건
static const int   HALL_ON_THRESHOLD        = 400;   // Hall ≥ 400일 때 '켜짐' 조건
static const int   HALL_OFF_THRESHOLD       = 300;   // Hall < 300이면 '꺼짐' 조건

// ===== 밝기/타이밍 설정 =====
static const uint8_t  CONST_BRIGHTNESS      = 170;   // 모드1(고정 밝기) 밝기(0~255)
static const unsigned long AUTO_UPDATE_PERIOD_MS  = 200;   // 모드2 밝기 갱신 주기(ms)
static const unsigned long SHORT_ON_DURATION_MS   = 5000;  // 버튼 짧게 눌렀을 때 점등 시간(ms)
static const unsigned long LONG_PRESS_THRESHOLD_MS= 2000;  // 길게 눌렀다 판단 기준(2초)

// ===== 모드 표시(픽셀 0만 사용) =====
static const uint8_t  MODE_INDICATOR_BRIGHTNESS    = 180;  // 모드 표시 밝기
static const unsigned long MODE_INDICATOR_DURATION_MS = 600; // 표시 지속 시간(ms)

// ===== 네오픽셀 객체 생성 =====
Adafruit_NeoPixel strip(NUM_PIXELS, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

// ===== 모드 및 상태 변수 =====
enum Mode { MODE_CONST = 1, MODE_AUTO = 2, MODE_SAVE = 3 }; // 1:고정, 2:조도연동, 3:절전
volatile Mode currentMode = MODE_CONST;   // 현재 모드

bool ledsOn = false;                      // 현재 LED 점등 여부
unsigned long lastAutoUpdate = 0;         // 모드2 밝기 마지막 갱신 시각
uint8_t lastActiveBrightness = CONST_BRIGHTNESS; // 최근 사용 밝기(복원용)

// ===== 버튼/인터럽트 관련 =====
volatile bool buttonChanged = false;      // 인터럽트에서 버튼 레벨 변화 감지
volatile int  rawButtonLevel = HIGH;      // 버튼 현재 레벨(풀업 → 평상시 HIGH, 눌림 LOW)
bool buttonPressed = false;               // 버튼이 눌린 상태인지
unsigned long pressStartMs = 0;           // 버튼 눌림 시작 시각
bool shortPressEvent = false;             // 짧게 눌림 이벤트 플래그
bool longPressEvent  = false;             // 길게 눌림 이벤트 플래그

// ===== 센서 모니터링 타이밍 =====
unsigned long lastSensorLog = 0;          // 마지막 센서 로그 출력 시각
bool sensorsActive = false;               // 히스테리시스 판정 상태(조건 만족 중인지)

// ===== 히스테리시스 판정 함수 =====
// 켤 조건: LDR/Hall 모두 ON 임계 이상일 때
inline bool shouldTurnOn(int ldrValue, int hallValue) {
  return (ldrValue >= LDR_ON_THRESHOLD) && (hallValue >= HALL_ON_THRESHOLD);
}
// 끌 조건: LDR 또는 Hall 중 하나라도 OFF 임계 미만이면
inline bool shouldTurnOff(int ldrValue, int hallValue) {
  return (ldrValue < LDR_OFF_THRESHOLD) || (hallValue < HALL_OFF_THRESHOLD);
}

// ===== 네오픽셀 전체 흰색 점등 =====
void setAllWhite(uint8_t brightness) {
  strip.setBrightness(brightness);               // 전체 밝기(0~255)
  uint32_t white = strip.Color(255, 255, 255);   // 흰색
  strip.fill(white, 0, NUM_PIXELS);              // 모든 픽셀을 흰색으로 채움
  strip.show();                                   // 적용
  ledsOn = true;
  lastActiveBrightness = brightness;
}

// ===== 네오픽셀 전체 소등 =====
void turnOffLeds() {
  strip.clear();
  strip.show();
  ledsOn = false;
}

// ===== 모드2: LDR 값을 밝기로 매핑(예시: 최소 50~최대 255) =====
uint8_t brightnessFromLDR(int ldrValue) {
  long clamped = ldrValue;
  if (clamped < LDR_OFF_THRESHOLD) clamped = LDR_OFF_THRESHOLD; // 너무 낮으면 하한으로 보정
  long b = map(clamped, LDR_OFF_THRESHOLD, 1023, 50, 255);      // 50~255로 선형 변환
  if (b < 50)  b = 50;
  if (b > 255) b = 255;
  return (uint8_t)b;
}

// ===== 모드 표시 색상(픽셀 0번에만 표시) =====
uint32_t modeColor(Mode m) {
  switch (m) {
    case MODE_CONST: return strip.Color(0, 0, 255);   // 파랑(모드1)
    case MODE_AUTO:  return strip.Color(0, 255, 0);   // 초록(모드2)
    case MODE_SAVE:  return strip.Color(255, 255, 0); // 노랑(모드3)
  }
  return strip.Color(255, 255, 255);                  // 기본: 흰색
}

// ===== 모드 변경 표시: 0번 픽셀 색상 점등 후 이전 상태 복원 =====
void showModeIndicator(Mode m) {
  bool wasOn = ledsOn;                  // 이전에 LED가 켜져 있었는지
  uint8_t prevBrightness = lastActiveBrightness; // 이전 밝기 기억

  strip.clear();
  strip.setBrightness(MODE_INDICATOR_BRIGHTNESS);
  strip.setPixelColor(0, modeColor(m)); // 0번 픽셀만 색상 표시
  strip.show();
  delay(MODE_INDICATOR_DURATION_MS);    // 표시 시간 대기

  // 원래 상태로 복원
  if (wasOn) setAllWhite(prevBrightness);
  else       turnOffLeds();
}

// ===== 버튼 인터럽트 핸들러 =====
// CHANGE: 눌림/떼기 모두 감지 → ISR에서는 현재 레벨만 기록, 실제 처리는 loop에서
void buttonISR() {
  rawButtonLevel = digitalRead(PIN_BUTTON); // LOW: 눌림, HIGH: 평상시
  buttonChanged = true;                     // 변경 플래그 세팅
}

// ===== 센서값 시리얼 출력(일반/Plotter 모드) =====
void logSensors(int ldr, int hall, Mode m, bool ledOn) {
  #if ENABLE_SERIAL
    unsigned long now = millis();
    if (now - lastSensorLog >= SENSOR_LOG_PERIOD_MS) {
      lastSensorLog = now;
      if (SERIAL_PLOTTER_FORMAT) {
        // Serial Plotter 친화형: 라벨+값을 각 줄로 출력(그래프화 가능)
        Serial.print("LDR: ");  Serial.println(ldr);
        Serial.print("Hall: "); Serial.println(hall);
        Serial.print("Mode: "); Serial.println((int)m);
        Serial.print("LED: ");  Serial.println(ledOn ? 1 : 0);
      } else {
        // 일반 로그: 한 줄 요약
        Serial.print("[ms ");     Serial.print(now);
        Serial.print("] LDR=");   Serial.print(ldr);
        Serial.print(" Hall=");   Serial.print(hall);
        Serial.print(" | sens="); Serial.print(sensorsActive ? "ACTIVE" : "INACTIVE");
        Serial.print(" Mode=");   Serial.print((int)m);
        Serial.print(" LED=");    Serial.println(ledOn ? "ON" : "OFF");
      }
    }
  #endif
}

// ===== 초기화 =====
void setup() {
  #if ENABLE_SERIAL
    Serial.begin(SERIAL_BAUD);
    delay(50); // 전원/USB 안정화 대기
    Serial.println(F("Bag Light Controller (12px) + Hysteresis (No Sleep/WDT)"));
  #endif

  // 버튼: 내부 풀업 사용(버튼 한쪽 GND, 다른쪽 D2)
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), buttonISR, CHANGE); // 에지 변화 감지

  // 센서 입력 핀
  pinMode(PIN_LDR, INPUT);
  pinMode(PIN_HALL, INPUT);

  // 네오픽셀 초기화
  strip.begin();
  strip.clear();
  strip.show();
  strip.setBrightness(0);

  // 상태 변수 초기화
  ledsOn = false;
  lastAutoUpdate = millis();
  lastSensorLog = millis();
  sensorsActive = false;
}

// ===== 메인 루프 =====
void loop() {
  // --- 버튼 이벤트 판정(인터럽트 플래그 기반) ---
  if (buttonChanged) {
    buttonChanged = false;
    bool nowPressed = (rawButtonLevel == LOW); // 눌림이면 LOW
    unsigned long now = millis();

    if (nowPressed && !buttonPressed) {
      // 눌리기 시작
      buttonPressed = true;
      pressStartMs = now;
    } else if (!nowPressed && buttonPressed) {
      // 방금 손을 뗌 → 눌린 시간으로 길게/짧게 판정
      buttonPressed = false;
      unsigned long held = now - pressStartMs;
      if (held >= LONG_PRESS_THRESHOLD_MS) {
        longPressEvent = true;   // 길게 눌림
      } else if (held >= 30) {
        shortPressEvent = true;  // 짧게 눌림(노이즈 방지 30ms 이상)
      }
    }
  }

  // --- 길게 눌림: 모드 변경(1→2→3→1) + 색상 알림 ---
  if (longPressEvent) {
    longPressEvent = false;
    if (currentMode == MODE_CONST)      currentMode = MODE_AUTO;
    else if (currentMode == MODE_AUTO)  currentMode = MODE_SAVE;
    else                                currentMode = MODE_CONST;
    showModeIndicator(currentMode);
  }

  // --- 짧게 눌림: 5초 점등 ---
  static bool shortOnActive = false;         // 5초 점등 활성 여부
  static unsigned long shortOnUntil = 0;     // 꺼질 예정 시각(ms)

  if (shortPressEvent) {
    shortPressEvent = false;
    // 모드1은 고정 밝기, 그 외 모드 최대 밝기 사용(원하면 조정 가능)
    uint8_t b = (currentMode == MODE_CONST ? CONST_BRIGHTNESS : 255);
    setAllWhite(b);
    shortOnActive = true;
    shortOnUntil = millis() + SHORT_ON_DURATION_MS;
  }

  // 5초 만료 시 즉시 소등
  if (shortOnActive && millis() >= shortOnUntil) {
    shortOnActive = false;
    turnOffLeds();
  }

  // --- 센서 읽기 ---
  int ldr  = analogRead(PIN_LDR);   // LDR 아날로그 값(0~1023)
  int hall = analogRead(PIN_HALL);  // Hall 아날로그 값(0~1023)

  // --- 자동 제어(히스테리시스), 단 5초 점등 중에는 자동 제어 제외 ---
  if (!shortOnActive) {

    // 히스테리시스 상태 갱신:
    //  INACTIVE → ON 조건 만족 시 ACTIVE
    //  ACTIVE   → OFF 조건 만족 시 INACTIVE
    if (!sensorsActive) {
      if (shouldTurnOn(ldr, hall)) sensorsActive = true;
    } else {
      if (shouldTurnOff(ldr, hall)) sensorsActive = false;
    }

    // 모드별 제어
    if (currentMode == MODE_CONST) {
      // 모드1: 조건 만족 중이면 고정 밝기 흰색 점등, 아니면 소등
      if (sensorsActive) {
        if (!ledsOn) setAllWhite(CONST_BRIGHTNESS);
      } else {
        if (ledsOn) turnOffLeds();
      }

    } else if (currentMode == MODE_AUTO) {
      // 모드2: 조건 만족 중이면 LDR 값에 따라 밝기 연동(주기 갱신)
      if (sensorsActive) {
        unsigned long now = millis();
        uint8_t b = brightnessFromLDR(ldr);
        if (!ledsOn) {
          setAllWhite(b);
          lastAutoUpdate = now;
        } else if (now - lastAutoUpdate >= AUTO_UPDATE_PERIOD_MS) {
          strip.setBrightness(b);
          strip.show();
          lastAutoUpdate = now;
          lastActiveBrightness = b;
        }
      } else {
        if (ledsOn) turnOffLeds();
      }

    } else if (currentMode == MODE_SAVE) {
      // 모드3: 절전 — 버튼으로만 점등(센서 자동 점등/소등 없음)
    }
  }

  // --- 센서 모니터링 시리얼 출력 ---
  logSensors(ldr, hall, currentMode, ledsOn);

  // 루프 휴지(노이즈 완화)
   delay(10);
}