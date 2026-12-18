#include <Arduino.h>
#include <Servo.h>

// ==============================================================
// CẤU HÌNH CHÂN KẾT NỐI STM32F103C8T6 (BLUE PILL)
// ==============================================================
// Servo kẹp
#define PIN_SERVO         PA8

// Driver động cơ bước TMC2209
#define STEP_PIN          PA0
#define DIR_PIN           PA1
#define EN_PIN            PA4

// 2 nút nhấn (nối giữa chân GPIO và GND, dùng điện trở kéo lên nội INPUT_PULLUP)
#define PIN_BTN_GRIP      PB12  // Nút 1: Bấm 1 lần -> kẹp đến ngưỡng; bấm lần nữa -> mở ra
#define PIN_BTN_STEPPER   PB13  // Nút 2: Bấm 1 lần -> lên 20 vòng rồi về 20 vòng

// Giao tiếp UART:
// - UART1 (Serial):        PA10 (RX1) nhận Cảm biến 1 (Mạch 2), PA9 (TX1) dự phòng
// - UART2 (SerialSensor2): PA3  (RX2) nhận Cảm biến 2 (Mạch 3), PA2 (TX2) dự phòng
// - UART3 (SerialPC):      PB10 (TX3) gửi dữ liệu lên Python qua USB-TTL, PB11 (RX3)
HardwareSerial SerialSensor2(PA3, PA2);
HardwareSerial SerialPC(PB11, PB10);

// ==============================================================
// THÔNG SỐ ĐỘNG CƠ BƯỚC & SERVO & CẢM BIẾN
// ==============================================================
const long STEPS_PER_REV      = 3200;
const int  SO_VONG            = 60;
const long TONG_BUOC          = STEPS_PER_REV * SO_VONG; // 60 vòng = 192,000 bước

const uint32_t TOC_DO_DELAY_US    = 75;
const uint32_t KHOI_DONG_DELAY_US = 3800;

const bool DIR_LIFT  = false;
const bool DIR_LOWER = true;

// Ngưỡng lực kẹp
const float TARGET_SENSOR1    = 5.0f;  // Ngưỡng kẹp Cảm biến 1 (UART1 - PA10)
const float TARGET_SENSOR2    = 5.0f;  // Ngưỡng kẹp Cảm biến 2 (UART2 - PA3)
const float MAX_SAFE_FORCE    = 10.0f; // Ngưỡng an toàn tối đa (chống bóp nát vật)

// Thông số Servo
const int SERVO_OPEN_ANGLE             = 0;
const int SERVO_MAX_CLOSE              = 120;
const unsigned long GRIP_STEP_MS       = 100; // Mỗi 100ms nhích servo thêm 1 độ khi kẹp
const unsigned long OPEN_STEP_MS       = 15;  // Mỗi 15ms mở nhả 2 độ (êm và tránh sụt áp nguồn 5V)
const int OPEN_STEP_DEG                = 2;

// Thông số chống dội nút nhấn & truyền dữ liệu PC
const unsigned long BTN_DEBOUNCE_MS          = 15;  // Bắt nhạy cả thao tác nhấn nhanh (15ms)
const unsigned long BTN_COOLDOWN_MS          = 250; // Khóa chống nhấn đúp / dội ngược 250ms
const unsigned long STEPPER_REVERSE_PAUSE_MS = 100; // Nghỉ 100ms trước khi đảo chiều về 0
const unsigned long TELEMETRY_INTERVAL_MS    = 50;  // Gửi dữ liệu lên Python ở 20 Hz

// ==============================================================
// CẤU TRÚC QUẢN LÝ NÚT NHẤN & CẢM BIẾN
// ==============================================================
struct DebouncedButton {
  uint8_t pin;
  bool lastReading;
  bool stablePressed;
  unsigned long lastChangeMs;
  unsigned long lastTriggerMs;

  void begin(uint8_t gpioPin) {
    pin = gpioPin;
    pinMode(pin, INPUT_PULLUP);
    bool pressed = (digitalRead(pin) == LOW);
    lastReading = pressed;
    stablePressed = pressed;
    lastChangeMs = millis();
    lastTriggerMs = 0;
  }

  // Trả về true đúng 1 lần khi phát hiện sự kiện nhấn xuống (chống dội + khóa nhấn đúp)
  bool pollPressedEvent() {
    bool rawPressed = (digitalRead(pin) == LOW);
    unsigned long now = millis();

    if (rawPressed != lastReading) {
      lastReading = rawPressed;
      lastChangeMs = now;
    }

    if ((now - lastChangeMs) >= BTN_DEBOUNCE_MS && rawPressed != stablePressed) {
      stablePressed = rawPressed;
      if (stablePressed && (now - lastTriggerMs) >= BTN_COOLDOWN_MS) {
        lastTriggerMs = now;
        return true;
      }
    }
    return false;
  }
};

struct SensorChannel {
  Stream *port;
  String buffer;
  float value;

  void begin(Stream *serialPort) {
    port = serialPort;
    buffer = "";
    value = 0.0f;
  }

  void poll() {
    while (port->available() > 0) {
      char c = (char)port->read();
      if (c == '\n') {
        buffer.trim();
        if (buffer.length() > 0) {
          value = buffer.toFloat();
        }
        buffer = "";
      } else if (c != '\r') {
        if (buffer.length() < 30) {
          buffer += c;
        }
      }
    }
  }
};

// ==============================================================
// TRẠNG THÁI HỆ THỐNG & BIẾN TOÀN CỤC
// ==============================================================
enum GripState {
  GRIP_OPEN = 0,    // Đang mở (chờ bấm Nút 1)
  GRIP_CLOSING = 1, // Đang kẹp dần đến ngưỡng
  GRIP_HOLDING = 2, // Đã chạm ngưỡng và đang giữ vật
  GRIP_OPENING = 3  // Đang nhả mượt về 0 độ
};

enum StepperPhase {
  STEPPER_IDLE = 0,          // Đang dừng tại vị trí gốc 0
  STEPPER_LIFTING = 1,       // Đang quay lên 20 vòng
  STEPPER_PAUSE_REVERSE = 2, // Nghỉ ngắn trước khi quay ngược về 0
  STEPPER_LOWERING = 3       // Đang quay về 20 vòng về vị trí 0
};

Servo gripperServo;
DebouncedButton btnGrip;
DebouncedButton btnStepper;
SensorChannel sensor1;
SensorChannel sensor2;

// Dùng TIM3 vì Servo trên STM32F103 dùng TIM4 (TIMER_SERVO = TIM4)
HardwareTimer stepperTimer;

GripState gripState = GRIP_OPEN;
int currentServoAngle = SERVO_OPEN_ANGLE;
unsigned long gripStepTimer = 0;

StepperPhase stepperPhase = STEPPER_IDLE;
unsigned long stepperPauseTimer = 0;
unsigned long telemetryTimer = 0;

// Biến dùng chung với ngắt HardwareTimer của stepper
volatile long currentPosSteps = 0;
volatile long moveTargetSteps = 0;
volatile long moveStepIndex = 0;
volatile long moveHalfSteps = 0;
volatile long rampN = 0;
volatile long rampAccelSteps = 0;
volatile uint32_t rampC_fp = 0;
volatile uint32_t rampMin_fp = 0;
volatile uint32_t rampMax_fp = 0;
volatile bool moveDirLift = true;
volatile bool moveFinishedFlag = false;

// ==============================================================
// NGẮT TIMER PHÁT XUNG STEPPER KHÔNG CHẶN (NON-BLOCKING)
// ==============================================================
void onStepperTimerISR() {
  if (moveStepIndex >= moveTargetSteps) {
    stepperTimer.pause();
    moveFinishedFlag = true;
    return;
  }

  // Phát xung STEP 5us giống cấu hình đã test ổn định với TMC2209
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(STEP_PIN, LOW);

  // Cập nhật vị trí tuyệt đối tính từ gốc 0
  if (moveDirLift) {
    currentPosSteps++;
  } else if (currentPosSteps > 0) {
    currentPosSteps--;
  }
  moveStepIndex++;

  if (moveStepIndex >= moveTargetSteps) {
    stepperTimer.pause();
    moveFinishedFlag = true;
    return;
  }

  // Tính chu kỳ bước kế tiếp (fixed-point x1024)
  if (moveStepIndex < moveHalfSteps && rampC_fp > rampMin_fp) {
    rampN++;
    rampAccelSteps = rampN;
    rampC_fp = rampC_fp - (2 * rampC_fp) / (4 * rampN + 1);
    if (rampC_fp < rampMin_fp) {
      rampC_fp = rampMin_fp;
    }
  } else if (moveStepIndex >= (moveTargetSteps - rampAccelSteps) && rampN > 0) {
    rampC_fp = rampC_fp + (2 * rampC_fp) / (4 * rampN - 1);
    if (rampC_fp > rampMax_fp) {
      rampC_fp = rampMax_fp;
    }
    rampN--;
  }

  uint32_t nextDelayUs = rampC_fp >> 10;
  if (nextDelayUs < TOC_DO_DELAY_US) {
    nextDelayUs = TOC_DO_DELAY_US;
  } else if (nextDelayUs > KHOI_DONG_DELAY_US) {
    nextDelayUs = KHOI_DONG_DELAY_US;
  }

  stepperTimer.setOverflow(nextDelayUs);
}

void initStepperTimer() {
  stepperTimer.setup(TIM3);
  uint32_t prescaler = stepperTimer.getTimerClkFreq() / 1000000;
  stepperTimer.setPrescaleFactor(prescaler); // 1 tick = 1 us
  stepperTimer.setPreloadEnable(false);      // Cập nhật chu kỳ tức thì cho bước tiếp theo
  stepperTimer.attachInterrupt(onStepperTimerISR);
  stepperTimer.pause();
}

void startStepperMove(long soBuoc, bool dirPinLevel) {
  if (soBuoc <= 0) {
    stepperPhase = STEPPER_IDLE;
    return;
  }

  stepperTimer.pause();
  digitalWrite(DIR_PIN, dirPinLevel ? HIGH : LOW);
  delayMicroseconds(5); // Chờ tín hiệu DIR ổn định trước khi phát xung STEP

  noInterrupts();
  moveTargetSteps = soBuoc;
  moveStepIndex = 0;
  moveHalfSteps = soBuoc / 2;
  rampN = 0;
  rampAccelSteps = 0;
  rampC_fp = KHOI_DONG_DELAY_US << 10;
  rampMin_fp = TOC_DO_DELAY_US << 10;
  rampMax_fp = KHOI_DONG_DELAY_US << 10;
  moveDirLift = (dirPinLevel == DIR_LIFT);
  moveFinishedFlag = false;
  interrupts();

  stepperTimer.setCount(0);
  stepperTimer.setOverflow(KHOI_DONG_DELAY_US);
  stepperTimer.resume();
}

// ==============================================================
// ĐIỀU KHIỂN TRẠNG THÁI KẸP (NÚT 1) & STEPPER (NÚT 2)
// ==============================================================
void openGripper() {
  currentServoAngle = SERVO_OPEN_ANGLE;
  gripperServo.write(SERVO_OPEN_ANGLE);
  gripState = GRIP_OPEN;
}

void updateGripper(bool btnPressed) {
  if (btnPressed) {
    if (gripState == GRIP_OPEN) {
      gripState = GRIP_CLOSING;
      gripStepTimer = millis();
      SerialPC.println("#BTN_GRIP: bat dau kep");
    } else if (gripState == GRIP_CLOSING || gripState == GRIP_HOLDING) {
      // Đang kẹp hoặc đang giữ -> bấm lần nữa sẽ mở mượt về góc 0
      gripState = GRIP_OPENING;
      gripStepTimer = millis();
      SerialPC.println("#BTN_GRIP: mo kep ve 0");
    }
  }

  if (gripState == GRIP_CLOSING && (millis() - gripStepTimer >= GRIP_STEP_MS)) {
    gripStepTimer = millis();

    bool bothGripped = (sensor1.value >= TARGET_SENSOR1) && (sensor2.value >= TARGET_SENSOR2);
    bool overForceProtect = (sensor1.value >= MAX_SAFE_FORCE) || (sensor2.value >= MAX_SAFE_FORCE);
    bool maxAngleReached = (currentServoAngle >= SERVO_MAX_CLOSE);

    if (bothGripped || overForceProtect || maxAngleReached) {
      gripState = GRIP_HOLDING;
      if (overForceProtect) {
        SerialPC.println("#GRIP_HOLD: vuot nguong an toan MAX_SAFE_FORCE");
      } else if (bothGripped) {
        SerialPC.println("#GRIP_HOLD: ca 2 cam bien dat nguong");
      } else {
        SerialPC.print("#GRIP_HOLD: cham goc toi da SERVO_MAX_CLOSE = ");
        SerialPC.println(SERVO_MAX_CLOSE);
      }
    } else {
      currentServoAngle++;
      gripperServo.write(currentServoAngle);
    }
  } else if (gripState == GRIP_OPENING && (millis() - gripStepTimer >= OPEN_STEP_MS)) {
    gripStepTimer = millis();
    if (currentServoAngle > SERVO_OPEN_ANGLE) {
      currentServoAngle -= OPEN_STEP_DEG;
      if (currentServoAngle < SERVO_OPEN_ANGLE) {
        currentServoAngle = SERVO_OPEN_ANGLE;
      }
      gripperServo.write(currentServoAngle);
    }
    if (currentServoAngle <= SERVO_OPEN_ANGLE) {
      gripState = GRIP_OPEN;
      SerialPC.println("#GRIP_OPEN: da ve goc 0");
    }
  }
}

void updateStepper(bool btnPressed) {
  if (btnPressed && stepperPhase == STEPPER_IDLE) {
    // Bấm nút: quay lên 20 vòng rồi tự động quay về 20 vòng
    currentPosSteps = 0;
    stepperPhase = STEPPER_LIFTING;
    startStepperMove(TONG_BUOC, DIR_LIFT);
    SerialPC.println("#BTN_STEPPER: bat dau quay len 20 vong -> ve 20 vong");
  }

  // Kiểm tra sự kiện hoàn thành chặng từ ngắt Timer
  bool finished = false;
  noInterrupts();
  if (moveFinishedFlag) {
    moveFinishedFlag = false;
    finished = true;
  }
  interrupts();

  if (finished) {
    if (stepperPhase == STEPPER_LIFTING) {
      stepperPhase = STEPPER_PAUSE_REVERSE;
      stepperPauseTimer = millis();
    } else if (stepperPhase == STEPPER_LOWERING) {
      stepperPhase = STEPPER_IDLE;
      SerialPC.println("#STEPPER: hoan thanh chu trinh ve 0");
    }
  }

  // Chờ hết thời gian nghỉ ngắn rồi đảo chiều quay về 20 vòng
  if (stepperPhase == STEPPER_PAUSE_REVERSE) {
    if (millis() - stepperPauseTimer >= STEPPER_REVERSE_PAUSE_MS) {
      stepperPhase = STEPPER_LOWERING;
      startStepperMove(TONG_BUOC, DIR_LOWER);
    }
  }
}

// ==============================================================
// GỬI DỮ LIỆU LÊN PYTHON QUA UART3 (PB10 TX)
// Định dạng: $DATA,<time_ms>,<avg1>,<avg2>,<grip_state>,<stepper_state>,<pos_revs>
// ==============================================================
void sendTelemetry() {
  if (millis() - telemetryTimer < TELEMETRY_INTERVAL_MS) {
    return;
  }
  telemetryTimer = millis();

  noInterrupts();
  long posStepsSnapshot = currentPosSteps;
  interrupts();

  float posRevs = (float)posStepsSnapshot / (float)STEPS_PER_REV;

  // Map trạng thái stepper gọn cho Python: 0=Dừng, 1=Đang lên, 2=Đang về 0
  int pcStepperState = 0;
  if (stepperPhase == STEPPER_LIFTING) {
    pcStepperState = 1;
  } else if (stepperPhase != STEPPER_IDLE) {
    pcStepperState = 2;
  }

  SerialPC.print("$DATA,");
  SerialPC.print(millis());
  SerialPC.print(',');
  SerialPC.print(sensor1.value, 2);
  SerialPC.print(',');
  SerialPC.print(sensor2.value, 2);
  SerialPC.print(',');
  SerialPC.print((int)gripState);
  SerialPC.print(',');
  SerialPC.print(pcStepperState);
  SerialPC.print(',');
  SerialPC.println(posRevs, 2);
}

// ==============================================================
// SETUP & LOOP
// ==============================================================
void setup() {
  Serial.begin(115200);        // UART1: RX = PA10 (Cảm biến 1)
  SerialSensor2.begin(115200); // UART2: RX = PA3  (Cảm biến 2)
  SerialPC.begin(115200);      // UART3: TX = PB10, RX = PB11 (PC / Python)

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, DIR_LOWER ? HIGH : LOW);
  digitalWrite(EN_PIN, LOW); // Giữ LOW để duy trì lực giữ (Holding Torque), chống tụt tay máy

  btnGrip.begin(PIN_BTN_GRIP);
  btnStepper.begin(PIN_BTN_STEPPER);

  sensor1.begin(&Serial);
  sensor2.begin(&SerialSensor2);

  gripperServo.attach(PIN_SERVO);
  openGripper();

  initStepperTimer();

  // Chờ 2.5s cho 2 mạch cảm biến hiệu chuẩn điểm 0 (baseline) sau khi cấp nguồn
  delay(2500);
  while (Serial.available() > 0) Serial.read();
  while (SerialSensor2.available() > 0) SerialSensor2.read();

  telemetryTimer = millis();
  SerialPC.println("#READY");
}

void loop() {
  sensor1.poll();
  sensor2.poll();

  bool gripPressed = btnGrip.pollPressedEvent();
  bool stepperPressed = btnStepper.pollPressedEvent();

  updateGripper(gripPressed);
  updateStepper(stepperPressed);
  sendTelemetry();
}
