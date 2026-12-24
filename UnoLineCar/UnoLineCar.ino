#include <SoftwareSerial.h>
#include <util/atomic.h>

// 站在车后面向车头，探头顺序为左外、左内、右内、右外。
const byte SENSOR_PINS[] = {A0, A1, A4, A5};
const int WEIGHTS[] = {-3, -1, 1, 3};
const int MAX_LINE_WEIGHT = 3;
const byte LINE_LEVEL = HIGH;  // 实测白底为 0，黑线为 1
const byte OUTER_LINE_MASK = (1 << 0) | (1 << 3);
const byte INNER_LINE_MASK = (1 << 1) | (1 << 2);
const int LINE_STEERING_SIGN = 1;  // 按真实压线方向计算纠偏和丢线找回
const byte LEFT_EN = 5, LEFT_IN1 = 7, LEFT_IN2 = 11;
const byte RIGHT_EN = 6, RIGHT_IN1 = 9, RIGHT_IN2 = 10;
const byte SONAR_TRIG = 12, SONAR_ECHO = 8;  // Uno D8 是 Timer1 的 ICP1
SoftwareSerial bluetooth(2, 3);  // Uno RX, TX
const unsigned long BT_BAUD = 9600;

const unsigned long SAMPLE_MS = 10, SEARCH_MS = 250;
const unsigned long LINE_REVERSE_MS = 1000;
const int LINE_REVERSE_PWM = 85;
const unsigned long SIDE_MEMORY_MS = 160, CORNER_TIMEOUT_MS = 650;
const unsigned long CURVE_GAP_MS = 80;
const unsigned long CORNER_SETTLE_MS = 120;
const byte CORNER_CONFIRM_SAMPLES = 14;
const int CURVE_SLOWDOWN_PWM = 18, CURVE_GAP_CORRECTION_PWM = 30;
const int CURVE_MAX_CORRECTION_PWM = 48, CURVE_CORRECTION_STEP_PWM = 6;
const int CURVE_MAX_SPEED_REDUCTION_PERCENT = 12;
const int CORNER_SETTLE_CORRECTION_PWM = 12;
const unsigned long CROSS_EDGE_WINDOW_MS = 180, CROSS_STRAIGHT_MS = 180, CROSS_TIMEOUT_MS = 650;
const byte CROSS_EXIT_SAMPLES = 3;
const int CROSS_CORRECTION_PWM = 30;
const unsigned long STEER_MS = 380, PIVOT_MS = 300, STEER_REPEAT_GAP_MS = 300;
const int BASE_PWM = 75, CORNER_PWM = 85;
const int MANUAL_FORWARD_PWM = 120, MANUAL_REVERSE_PWM = 100;
const int STEER_DELTA_PWM = 40, PIVOT_PWM = 110;
static_assert(STEER_DELTA_PWM > 0 && 2 * STEER_DELTA_PWM < MANUAL_FORWARD_PWM &&
              2 * STEER_DELTA_PWM < MANUAL_REVERSE_PWM,
              "Both wheels must keep their direction during manual steering");
const float KP = 30.0f, KD = 16.0f;  // 微分项按相邻采样的误差差值计算

const bool ENABLE_SONAR_AVOIDANCE = false;  // 临时关闭，需要避障时改为 true
const unsigned long PING_MS = 65, ECHO_TIMEOUT_MS = 45;
const int STOP_CM = 30, RESUME_CM = 35;
const unsigned long OBSTACLE_BRAKE_MS = 220;
const byte OBSTACLE_BRAKE_PWM = 160;
const byte CLEAR_SAMPLES = 2;
const unsigned int ECHO_TICK_US = 4;  // Uno 16 MHz，Timer1 分频 64

enum Mode { MANUAL, AUTO_LINE, LOCKED };
Mode mode = MANUAL;
bool moving = false;
bool obstacleBraking = false;
unsigned long obstacleBrakeStarted = 0;
int manualSpeed = 0, manualTurn = 0;  // 转向为 -1 左、0 直行、1 右
int lastTurnCommand = 0;
bool seenLine = false, previousValid = false;
bool reversingForLine = false;
int lastSide = 0, cornerSide = 0;
int lastCurveCorrection = 0, appliedCurveCorrection = 0;
bool cornerSettling = false, cornerSawWhite = false;
byte outerSamples = 0;
float previousError = 0;
unsigned long lastTurn = 0, lastSample = 0, lastSeen = 0, lastReport = 0;
unsigned long lastTurnCommandAt = 0;
unsigned long lastSideSeen = 0, cornerStarted = 0, lineReverseStarted = 0;
unsigned long cornerLineFoundAt = 0;
bool sawCenter = false, crossing = false;
byte lastOuterMask = 0, crossCenterSamples = 0;
unsigned long lastCenteredAt = 0, lastOuterSeen = 0, crossingStarted = 0;

enum EchoState : byte { ECHO_IDLE, ECHO_RISE, ECHO_FALL, ECHO_READY, ECHO_MISSED };
volatile EchoState echoState = ECHO_IDLE;
volatile uint16_t echoTicks = 0;  // 先存上升沿时间，捕获下降沿后存宽度
unsigned long lastPing = 0;
int distanceCm = -1;
byte clearSamples = 0;
bool frontBlocked = ENABLE_SONAR_AVOIDANCE;

ISR(TIMER1_CAPT_vect) {
  uint16_t captured = ICR1;
  if (echoState == ECHO_RISE) {
    echoTicks = captured;
    TCCR1B &= ~_BV(ICES1);  // 转为捕获下降沿
    echoState = ECHO_FALL;
    // 若软串口接收期间整个近距离脉冲已经结束，按无有效测距处理。
    if (digitalRead(SONAR_ECHO) == HIGH) return;
    echoState = ECHO_MISSED;
  } else {
    echoTicks = uint16_t(captured - echoTicks);
    echoState = ECHO_READY;
  }
  TIMSK1 &= ~_BV(ICIE1);
}

void updateSonar(unsigned long now) {
  uint16_t width = 0;
  bool finished = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (echoState != ECHO_IDLE &&
        (echoState == ECHO_READY || echoState == ECHO_MISSED ||
         now - lastPing >= ECHO_TIMEOUT_MS)) {
      if (echoState == ECHO_READY) width = echoTicks;
      TIMSK1 &= ~_BV(ICIE1);
      echoState = ECHO_IDLE;
      finished = true;
    }
  }

  if (finished) {
    distanceCm = width ? int((unsigned long)width * ECHO_TICK_US / 58) : -1;
    if (distanceCm < 0 || distanceCm <= STOP_CM) {
      frontBlocked = true;
      clearSamples = 0;
    } else if (frontBlocked) {
      if (distanceCm < RESUME_CM) {
        clearSamples = 0;
      } else if (++clearSamples >= CLEAR_SAMPLES) {
        frontBlocked = false;
        clearSamples = 0;
      }
    }
  }

  if (now - lastPing < PING_MS) return;
  lastPing = now;
  if (digitalRead(SONAR_ECHO) == HIGH) {
    // 空闲时仍为高电平，无法可靠地开始下一次测距。
    distanceCm = -1;
    clearSamples = 0;
    frontBlocked = true;
    return;
  }
  TCCR1B |= _BV(ICES1);
  TIFR1 = _BV(ICF1);
  echoState = ECHO_RISE;
  TIMSK1 |= _BV(ICIE1);
  digitalWrite(SONAR_TRIG, HIGH);
  delayMicroseconds(12);
  digitalWrite(SONAR_TRIG, LOW);
}

void motor(byte en, byte in1, byte in2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  analogWrite(en, 0);  // 改方向前先关闭使能
  digitalWrite(in1, pwm > 0);
  digitalWrite(in2, pwm < 0);
  analogWrite(en, abs(pwm));
}

void drive(int left, int right) {
  motor(LEFT_EN, LEFT_IN1, LEFT_IN2, left);
  motor(RIGHT_EN, RIGHT_IN1, RIGHT_IN2, right);
  moving = (left != 0 || right != 0);
}

void resetLineTracking() {
  seenLine = previousValid = false;
  lastSide = cornerSide = 0;
  lastCurveCorrection = appliedCurveCorrection = 0;
  cornerSettling = cornerSawWhite = false;
  outerSamples = 0;
  sawCenter = crossing = false;
  lastOuterMask = crossCenterSamples = 0;
}

void stopCar() {
  if (!obstacleBraking) drive(0, 0);
  manualSpeed = manualTurn = 0;
  lastTurnCommand = 0;
  if (mode != LOCKED) mode = MANUAL;
  reversingForLine = false;
  resetLineTracking();
}

void startLineReverse(unsigned long now) {
  resetLineTracking();
  reversingForLine = true;
  lineReverseStarted = now;
  drive(-LINE_REVERSE_PWM, -LINE_REVERSE_PWM);
}

void updateObstacleBrake(unsigned long now) {
  if (obstacleBraking) {
    if (now - obstacleBrakeStarted >= OBSTACLE_BRAKE_MS) {
      obstacleBraking = false;
      drive(0, 0);
    }
    return;
  }
  if (!frontBlocked || !moving || (mode != AUTO_LINE && manualSpeed <= 0)) return;

  // 先关使能并将每组方向输入都拉低，再用 ENA、ENB 的 PWM 施加动态制动。
  drive(0, 0);
  analogWrite(LEFT_EN, OBSTACLE_BRAKE_PWM);
  analogWrite(RIGHT_EN, OBSTACLE_BRAKE_PWM);
  obstacleBraking = true;
  obstacleBrakeStarted = now;
  if (mode == MANUAL) stopCar();  // 清除前进指令，保留当前制动脉冲
}

void driveManual() {
  if (manualTurn == 0) {
    drive(manualSpeed, manualSpeed);
  } else if (manualSpeed == 0) {
    drive(manualTurn * PIVOT_PWM, -manualTurn * PIVOT_PWM);
  } else {
    // 两轮保持原来的行进方向，内轮减速。转向以车头方向为准。
    int base = manualSpeed > 0 ? manualSpeed - STEER_DELTA_PWM
                               : manualSpeed + STEER_DELTA_PWM;
    int correction = manualTurn * STEER_DELTA_PWM;
    drive(base + correction, base - correction);
  }
}

void readCommands(unsigned long now) {
  // 每轮只处理已到达的一批字节，停车优先。溢出时按急停处理。
  int count = bluetooth.available();
  bool emergency = bluetooth.overflow();
  bool stop = false;
  int cmd = 0, turnCmd = 0;
  while (count-- > 0) {
    int c = bluetooth.read();
    if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
    if (c == '!') emergency = true;
    if (c == 'S') stop = true;
    if (c == 'M' || c == 'A' || c == 'F' || c == 'B') {
      cmd = c;
      turnCmd = 0;
    } else if (c == 'L' || c == 'R') {
      turnCmd = c;
    }
  }
  if (emergency || stop) {
    if (emergency) mode = LOCKED;
    stopCar();
    return;
  }
  if (cmd == 'M') {
    mode = MANUAL;  // 唯一的解锁指令，解锁时仍保持停车
    stopCar();
  } else if (mode == LOCKED || obstacleBraking) {
    return;
  } else if (cmd == 'A') {
    if (mode == AUTO_LINE) return;  // 重发 A 不能延长找线时间
    stopCar();
    mode = AUTO_LINE;
    lastSample = now - SAMPLE_MS;
  } else if (mode == MANUAL && (cmd != 0 || turnCmd != 0)) {
    if (cmd == 'F' && frontBlocked) {
      stopCar();
      return;
    }
    int speed = manualSpeed;
    if (cmd == 'F') speed = MANUAL_FORWARD_PWM;
    if (cmd == 'B') speed = -MANUAL_REVERSE_PWM;
    if (speed != manualSpeed) {
      manualSpeed = speed;
      manualTurn = 0;
      lastTurnCommand = 0;
    }
    if (turnCmd != 0) {
      // 同一方向的连续重发视作一次按键，不延长转弯。
      if (turnCmd != lastTurnCommand || now - lastTurnCommandAt >= STEER_REPEAT_GAP_MS) {
        manualTurn = turnCmd == 'L' ? -1 : 1;
        lastTurn = now;
      }
      lastTurnCommand = turnCmd;
      lastTurnCommandAt = now;
    }
    driveManual();
  }
}

void startCornerTurn(int side, unsigned long now, bool lineLost) {
  cornerSide = side;
  cornerStarted = now;
  cornerSawWhite = lineLost;
  previousValid = false;
  cornerSettling = false;
  lastCurveCorrection = appliedCurveCorrection = 0;
  outerSamples = 0;
  lastOuterMask = 0;
  drive(side * CORNER_PWM, -side * CORNER_PWM);
}

void driveLineCurve(int correction) {
  int slowdown = min(CURVE_SLOWDOWN_PWM, abs(correction) / 3);
  int speed = max(0, BASE_PWM - slowdown);
  int limit = min(speed, CURVE_MAX_CORRECTION_PWM);
  // 加大差速时逐步增加，回到黑线时可立即减小差速。
  int lower = min(0, appliedCurveCorrection) - CURVE_CORRECTION_STEP_PWM;
  int upper = max(0, appliedCurveCorrection) + CURVE_CORRECTION_STEP_PWM;
  appliedCurveCorrection = constrain(correction, max(-limit, lower), min(limit, upper));
  // 弯越急，两轮输出按同一比例减小。
  int speedPercent = 100 - abs(appliedCurveCorrection) * CURVE_MAX_SPEED_REDUCTION_PERCENT / CURVE_MAX_CORRECTION_PWM;
  drive((speed + appliedCurveCorrection) * speedPercent / 100,
        (speed - appliedCurveCorrection) * speedPercent / 100);
}

bool followCrossing(unsigned long now, byte outerMask, bool innerOnly, int signedSum, int hits) {
  if (!crossing && cornerSide == 0 && outerMask != 0) {
    // 斜着进路口时，两侧探头可能先后压到横线。
    bool bothSeen = outerMask == OUTER_LINE_MASK ||
                    ((outerMask | lastOuterMask) == OUTER_LINE_MASK &&
                     now - lastOuterSeen <= CROSS_EDGE_WINDOW_MS);
    lastOuterMask = outerMask;
    lastOuterSeen = now;
    if (bothSeen) {
      crossing = true;
      crossingStarted = now;
      crossCenterSamples = outerSamples = 0;
      lastSide = 0;
      lastCurveCorrection = appliedCurveCorrection = 0;
      sawCenter = previousValid = false;
      cornerSettling = false;
    }
  }
  if (!crossing) return false;

  unsigned long elapsed = now - crossingStarted;
  if (elapsed >= CROSS_TIMEOUT_MS) {
    if (hits == 0) {
      startLineReverse(now);
      return true;
    }
    resetLineTracking();
    return false;
  }
  if (elapsed < CROSS_STRAIGHT_MS || hits == 0 || outerMask == OUTER_LINE_MASK) {
    crossCenterSamples = 0;
    drive(BASE_PWM, BASE_PWM);
    return true;
  }
  if (innerOnly) {
    if (++crossCenterSamples >= CROSS_EXIT_SAMPLES) {
      crossing = false;
      lastOuterMask = 0;
      return false;
    }
  } else {
    crossCenterSamples = 0;
  }
  int correction = signedSum * CROSS_CORRECTION_PWM / (MAX_LINE_WEIGHT * hits);
  drive(BASE_PWM + correction, BASE_PWM - correction);
  return true;
}

void followLine(unsigned long now) {
  if (frontBlocked || obstacleBraking) {
    reversingForLine = false;
    resetLineTracking();
    return;
  }
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;
  int sum = 0, hits = 0;
  byte lineMask = 0;
  for (byte i = 0; i < sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]); ++i) {
    if (digitalRead(SENSOR_PINS[i]) == LINE_LEVEL) {
      sum += WEIGHTS[i];
      ++hits;
      lineMask |= (1 << i);
    }
  }

  if (reversingForLine) {
    if (hits == 0) {
      if (now - lineReverseStarted >= LINE_REVERSE_MS) {
        drive(0, 0);
        reversingForLine = false;
      }
      return;
    }
    reversingForLine = false;
  }

  byte outerMask = lineMask & OUTER_LINE_MASK;
  bool innerOnLine = (lineMask & INNER_LINE_MASK) != 0;
  bool innerOnly = innerOnLine && outerMask == 0;
  int signedSum = LINE_STEERING_SIGN * sum;
  if (followCrossing(now, outerMask, innerOnly, signedSum, hits)) return;

  if (cornerSide != 0) {
    bool timedOut = now - cornerStarted >= CORNER_TIMEOUT_MS;
    if (innerOnLine) {
      cornerSide = lastSide = 0;
      cornerSettling = true;
      cornerLineFoundAt = now;
    } else if (hits != 0 && (cornerSawWhite || timedOut)) {
      resetLineTracking();
    } else {
      if (timedOut) startLineReverse(now);
      else if (hits == 0) cornerSawWhite = true;
      return;
    }
  }
  if (cornerSettling && now - cornerLineFoundAt >= CORNER_SETTLE_MS) {
    cornerSettling = previousValid = false;
  }

  if (innerOnly) {
    sawCenter = true;
    lastCenteredAt = now;
  }
  // 刚对准过中线时，先等另一侧探头的读数，避免把横线误当成急弯。
  bool recentCenter = sawCenter && now - lastCenteredAt < CROSS_EDGE_WINDOW_MS;

  if (hits == 0) {
    if (!seenLine) return;  // 启动时或倒车结束后，全白就保持停车。
    previousValid = false;  // 找回时第一帧不计算微分
    outerSamples = 0;
    unsigned long lostFor = now - lastSeen;
    if (lostFor >= SEARCH_MS) {
      startLineReverse(now);
    } else if (lostFor < CURVE_GAP_MS && !cornerSettling) {
      int remainingMs = int(CURVE_GAP_MS - lostFor);
      driveLineCurve(lastCurveCorrection * remainingMs / int(CURVE_GAP_MS));
    } else if (lastSide != 0 && lastSeen - lastSideSeen <= SIDE_MEMORY_MS &&
               !recentCenter && !cornerSettling) {
      startCornerTurn(lastSide, now, true);
    } else {
      appliedCurveCorrection = 0;
      drive(BASE_PWM, BASE_PWM);
    }
    return;
  }

  int side = (signedSum > 0) - (signedSum < 0);
  if (hits == 1 && outerMask != 0) {
    outerSamples = side == lastSide ? outerSamples + 1 : 1;
  } else {
    outerSamples = 0;
  }
  seenLine = true;
  lastSeen = now;
  if (side != 0) {
    lastSide = side;
    lastSideSeen = now;
  }
  if (outerSamples >= CORNER_CONFIRM_SAMPLES && !recentCenter && !cornerSettling) {
    startCornerTurn(side, now, false);
    return;
  }

  float error = (2.0f * signedSum) / (MAX_LINE_WEIGHT * hits);
  float change = previousValid && !cornerSettling ? error - previousError : 0;
  float proportional = KP * error;
  lastCurveCorrection = constrain((int)proportional, -CURVE_GAP_CORRECTION_PWM, CURVE_GAP_CORRECTION_PWM);
  int correction = (int)(proportional + KD * change);
  if (cornerSettling) {
    correction = constrain(correction, -CORNER_SETTLE_CORRECTION_PWM, CORNER_SETTLE_CORRECTION_PWM);
    drive(BASE_PWM + correction, BASE_PWM - correction);
  } else {
    if (recentCenter && !innerOnly) {
      correction = constrain(correction, -CROSS_CORRECTION_PWM, CROSS_CORRECTION_PWM);
    }
    driveLineCurve(correction);
  }
  previousError = error;
  previousValid = true;
}

void reportSensors(unsigned long now) {
  if (moving || now - lastReport < 200) return;
  lastReport = now;
  if (mode == LOCKED) Serial.print(F("LOCK"));
  else if (obstacleBraking) Serial.print(F("BRAKE"));
  else if (mode == AUTO_LINE && frontBlocked) Serial.print(F("WAIT"));
  else if (mode == AUTO_LINE) Serial.print(F("LINE_WAIT"));
  else Serial.print(F("IDLE"));
  Serial.print(F(" DO="));
  for (byte pin : SENSOR_PINS) Serial.print(digitalRead(pin));
  if (ENABLE_SONAR_AVOIDANCE) {
    Serial.print(F(" CM="));
    if (distanceCm < 0) Serial.print(F("--"));
    else if (distanceCm > 400) Serial.print(F(">400"));
    else Serial.print(distanceCm);
    Serial.print(frontBlocked ? F(" BLOCK") : F(" CLEAR"));
  }
  Serial.println();
}

void setup() {
  const byte outputs[] = {LEFT_EN, RIGHT_EN, LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2};
  for (byte pin : outputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  stopCar();
  for (byte pin : SENSOR_PINS) pinMode(pin, INPUT_PULLUP);
  if (ENABLE_SONAR_AVOIDANCE) {
    digitalWrite(SONAR_TRIG, LOW);
    pinMode(SONAR_TRIG, OUTPUT);
    pinMode(SONAR_ECHO, INPUT);
    // 正常计数模式。D9、D10 仍作数字输出，电机 PWM 由 D5、D6 提供。
    TCCR1A = 0;
    TCCR1B = _BV(ICNC1) | _BV(ICES1) | _BV(CS11) | _BV(CS10);
    lastPing = millis() - PING_MS;
  }
  Serial.begin(115200);
  bluetooth.begin(BT_BAUD);
}

void loop() {
  unsigned long now = millis();
  if (ENABLE_SONAR_AVOIDANCE) {
    updateSonar(now);
    updateObstacleBrake(now);
  }
  readCommands(now);
  if (mode == AUTO_LINE) {
    followLine(now);
  } else if (manualTurn != 0 && now - lastTurn >= (manualSpeed == 0 ? PIVOT_MS : STEER_MS)) {
    manualTurn = 0;
    driveManual();
  }
  reportSensors(now);
}
