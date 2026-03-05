// Made by TheDevJared/CodeLagging, free to use just for you iOS peoples!

// ════════════════════════════════════════════════════════════════
//   S1 (pin 11) = BL:  fwd=0b00001000  bwd=0b00000100
//   S2 (pin 3)  = BR:  fwd=0b00010000  bwd=0b00000010
//   S3 (pin 6)  = FR:  fwd=0b10000000  bwd=0b00100000
//   S4 (pin 5)  = FL:  fwd=0b00000001  bwd=0b01000000
// ════════════════════════════════════════════════════════════════

#include <Arduino.h>
#include <SoftwareSerial.h>

SoftwareSerial mySerial(A0, A1);

// ─── Motor pins ───────────────────────────────────────────────────────────────
const int PWM2A     = 11;  // S1 = BL
const int PWM2B     = 3;   // S2 = BR
const int PWM0A     = 6;   // S3 = FR
const int PWM0B     = 5;   // S4 = FL
const int DIR_CLK   = 4;
const int DIR_EN    = 7;
const int DATA      = 8;
const int DIR_LATCH = 12;

// ─── Direction constants───────────────────────
const int Move_Forward     = 153;  // 0b10011001 — all fwd
const int Move_Backward    = 102;  // 0b01100110 — all bwd
const int Left_Move        = 202;  // 0b11001010 — strafe left
const int Right_Move       =  53;  // 0b00110101 — strafe right
const int Left_Rotate      = 212;  // 0b11010100 — spin left
const int Right_Rotate     =  43;  // 0b00101011 — spin right
const int Upper_Left_Move  = 136;  // 0b10001000 — diagonal fwd-left
const int Upper_Right_Move =  17;  // 0b00010001 — diagonal fwd-right
const int Lower_Left_Move  =  66;  // 0b01000010 — diagonal bwd-left
const int Lower_Right_Move =  36;  // 0b00100100 — diagonal bwd-right
const int Stop             =   0;

// ─── Zone thresholds ──────────────────────────────────────────────────────────
#define ZONE_LOW  340
#define ZONE_HIGH 683
#define SPEED     255

// ─── Arc turn ratio ───────────────────────────────────────────────────────────
// Inner wheel speed as fraction of SPEED when arcing
// 0.0 = inner wheels stop (sharp pivot-forward)
// 0.5 = gentle arc
// 1.0 = straight (no arc)
#define ARC_INNER 0.20f

// ─── State ────────────────────────────────────────────────────────────────────
String rxBuffer = "";
int j0X = 512, j0Y = 512;
int j1X = 512, j1Y = 512;
int lastDir = -1;

// ─── Motor ────────────────────────────────────────────────────────────────────
void Motor(int Dir, int S1, int S2, int S3, int S4) {
  analogWrite(PWM2A, S1);
  analogWrite(PWM2B, S2);
  analogWrite(PWM0A, S3);
  analogWrite(PWM0B, S4);
  digitalWrite(DIR_LATCH, LOW);
  shiftOut(DATA, DIR_CLK, MSBFIRST, Dir);
  digitalWrite(DIR_LATCH, HIGH);
}

// ─── Motor with arc support ───────────────────────────────────────────────────
void MotorArc(int newDir, int baseSpd, bool isJ0) {
  if (newDir == Stop) {
    Motor(Stop, 0, 0, 0, 0);
    return;
  }
  if (lastDir != Stop && lastDir != newDir) {
    Motor(Stop, 0, 0, 0, 0);
    delay(60);
  }

  int full  = baseSpd;
  int inner = (int)(baseSpd * ARC_INNER);
  if (isJ0) {
    switch (newDir) {
      case Upper_Left_Move:
        Motor(Move_Forward,  inner, full,  full,  inner); return;
      case Upper_Right_Move:
        Motor(Move_Forward,  full,  inner, inner, full);  return;
      case Lower_Left_Move:
        Motor(Move_Backward, inner, full,  full,  inner); return;
      case Lower_Right_Move:
        Motor(Move_Backward, full,  inner, inner, full);  return;
    }
  }

  Motor(newDir, baseSpd, baseSpd, baseSpd, baseSpd);
}

// ─── Zone resolver ────────────────────────────────────────────────────────────
int zone(int val) {
  if (val < ZONE_LOW)  return -1;
  if (val > ZONE_HIGH) return  1;
  return 0;
}

// ─── Direction from 3x3 zone grid ────────────────────────────────────────────
// mecanum=true  (J1): full holonomic — strafe + diagonals
// mecanum=false (J0): standard drive — fwd/bwd/rotate + arc turns on diagonals
int getDirection(int x, int y, bool mecanum) {
  int zx = zone(x);
  int zy = zone(y);

  if (zx == 0 && zy == 0) return Stop;

  if (mecanum) {
    if      (zy ==  1 && zx ==  0) return Move_Forward;
    else if (zy == -1 && zx ==  0) return Move_Backward;
    else if (zy ==  0 && zx == -1) return Left_Move;
    else if (zy ==  0 && zx ==  1) return Right_Move;
    else if (zy ==  1 && zx == -1) return Upper_Left_Move;
    else if (zy ==  1 && zx ==  1) return Upper_Right_Move;
    else if (zy == -1 && zx == -1) return Lower_Left_Move;
    else if (zy == -1 && zx ==  1) return Lower_Right_Move;
  } else {
    if      (zy ==  1 && zx ==  0) return Move_Forward;
    else if (zy == -1 && zx ==  0) return Move_Backward;
    else if (zy ==  0 && zx == -1) return Left_Rotate;
    else if (zy ==  0 && zx ==  1) return Right_Rotate;
    // Diagonals → arc turn constants (handled by MotorArc with differential PWM)
    else if (zy ==  1 && zx == -1) return Upper_Left_Move;
    else if (zy ==  1 && zx ==  1) return Upper_Right_Move;
    else if (zy == -1 && zx == -1) return Lower_Left_Move;
    else if (zy == -1 && zx ==  1) return Lower_Right_Move;
  }

  return Stop;
}

// ─── Packet parser ────────────────────────────────────────────────────────────
void parsePacket(const String& pkt) {
  if (pkt.length() < 7)                            return;
  if ((uint8_t)pkt.charAt(0) != 0x01)              return;
  if ((uint8_t)pkt.charAt(pkt.length()-1) != 0x03) return;
  if ((uint8_t)pkt.charAt(3) != 0x02)              return;

  char jid       = pkt.charAt(2);
  String payload = pkt.substring(4, pkt.length()-1);
  int comma      = payload.indexOf(',');
  if (comma == -1) return;

  int x = payload.substring(0, comma).toInt();
  int y = payload.substring(comma+1).toInt();

  if (jid == '0') { j0X = x; j0Y = y; }
  if (jid == '1') { j1X = x; j1Y = y; }
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  mySerial.begin(9600);
  Serial.begin(9600);

  pinMode(DIR_CLK,   OUTPUT);
  pinMode(DATA,      OUTPUT);
  pinMode(DIR_EN,    OUTPUT);
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(PWM0B,     OUTPUT);
  pinMode(PWM0A,     OUTPUT);
  pinMode(PWM2A,     OUTPUT);
  pinMode(PWM2B,     OUTPUT);

  Motor(Stop, 0, 0, 0, 0);
  Serial.println("Ready");
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  // ── Read HM-10 ──────────────────────────────────────────────
  while (mySerial.available()) {
    char c = mySerial.read();
    rxBuffer += c;
    if ((uint8_t)c == 0x03) {
      parsePacket(rxBuffer);
      rxBuffer = "";
    }
  }

  // ── Resolve active joystick ──────────────────────────────────
  int dir = Stop;
  bool j1Active = (zone(j1X) != 0 || zone(j1Y) != 0);
  bool j0Active = (zone(j0X) != 0 || zone(j0Y) != 0);

  if      (j1Active) dir = getDirection(j1X, j1Y, true);
  else if (j0Active) dir = getDirection(j0X, j0Y, false);

  // ── Only update motors on change ────────────────────────────
  if (dir != lastDir) {
    MotorArc(dir, SPEED, j0Active && !j1Active);
    lastDir = dir;
  }
}