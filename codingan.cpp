#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

extern unsigned int __heap_start;
extern void *__brkval;

int freeMemory() {
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

struct Node {
  float x;
  float y;
  Node* next;
};

class StackLinkedList {
public:
  Node* top;
  int count;

  StackLinkedList() {
    top = nullptr;
    count = 0;
  }

  bool isEmpty() {
    return top == nullptr;
  }

  void push(float x, float y) {
    Node* nodeBaru = new Node();
    if (nodeBaru == nullptr) {
      Serial.println(F("[ERROR] Heap penuh! Gagal alokasi Node."));
      return;
    }
    nodeBaru->x = x;
    nodeBaru->y = y;
    nodeBaru->next = top;
    top = nodeBaru;
    count++;

    Serial.print(F("[PUSH] ("));
    Serial.print(x, 2);
    Serial.print(F(", "));
    Serial.print(y, 2);
    Serial.print(F(") | Stack: "));
    Serial.print(count);
    Serial.print(F(" node ("));
    Serial.print(count * (int)sizeof(Node));
    Serial.print(F(" B) | Free SRAM: "));
    Serial.print(freeMemory());
    Serial.println(F(" B"));
  }

  bool pop(float &outX, float &outY) {
    if (isEmpty()) return false;
    Node* keluar = top;
    outX = keluar->x;
    outY = keluar->y;
    top = keluar->next;
    delete keluar;
    count--;
    return true;
  }
};

const int TRIG_PINS[8] = {22, 24, 26, 28, 30, 32, 34, 36};
const int ECHO_PINS[8] = {23, 25, 27, 29, 31, 33, 35, 37};

const int STEP_L = 2, DIR_L = 3;
const int STEP_R = 4, DIR_R = 5;
const int LED_HIJAU = 8;
const int LED_MERAH = 9;

const int MPU_ADDR = 0x68;
LiquidCrystal_I2C lcd(0x27, 16, 2);
StackLinkedList stack;

enum State { EXPLORE, TURNING, WAIT_PICKUP, BACKTRACK, STOP };
State state = EXPLORE;

float posX = 0.0, posY = 0.0, yaw = 0.0;
float lastPushX = 0.0, lastPushY = 0.0;
const float RACK_X = 2.0, RACK_Y = 0.0;

bool hasTarget = false;
float targetX = 0.0, targetY = 0.0;
int turnDir = 1;
float sudutTerputar = 0.0;
int blockedTicks = 0;
unsigned long pickupStart = 0;
unsigned long lastSensorMs = 0;
unsigned long lastLcdMs = 0;

float sDist[8] = {150, 150, 150, 150, 150, 150, 150, 150};

void initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
}

float bacaGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2, true);
  if (Wire.available() == 2) {
    int16_t rawZ = (Wire.read() << 8) | Wire.read();
    return (rawZ / 131.0) * (PI / 180.0);
  }
  return 0.0;
}

float bacaUltrasonikCm(int idx) {
  digitalWrite(TRIG_PINS[idx], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PINS[idx], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINS[idx], LOW);
  long durasi = pulseIn(ECHO_PINS[idx], HIGH, 15000);
  if (durasi == 0) return 250.0;
  return (durasi * 0.0343) / 2.0;
}

void bacaSemuaSensor() {
  for (int i = 0; i < 8; i++) {
    sDist[i] = bacaUltrasonikCm(i);
  }
}

void stepMotors(int dirL, int dirR, int steps) {
  digitalWrite(DIR_L, dirL > 0 ? HIGH : LOW);
  digitalWrite(DIR_R, dirR > 0 ? HIGH : LOW);

  for (int i = 0; i < steps; i++) {
    if (dirL != 0) digitalWrite(STEP_L, HIGH);
    if (dirR != 0) digitalWrite(STEP_R, HIGH);
    delayMicroseconds(1200);
    digitalWrite(STEP_L, LOW);
    digitalWrite(STEP_R, LOW);
    delayMicroseconds(1200);
  }

  float dL = dirL * steps * 0.005;
  float dR = dirR * steps * 0.005;
  float dCenter = (dL + dR) / 2.0;
  float dTheta = (dR - dL) / 0.30;

  yaw += dTheta;
  if (yaw > PI) yaw -= 2.0 * PI;
  if (yaw < -PI) yaw += 2.0 * PI;

  posX += dCenter * cos(yaw);
  posY += dCenter * sin(yaw);

  if (state == TURNING) {
    sudutTerputar += fabs(dTheta);
  }
}

void updateLCD() {
  lcd.setCursor(0, 0);
  if (state == EXPLORE)     lcd.print("MODE: EXPLORE   ");
  else if (state == TURNING) lcd.print("MODE: TURNING   ");
  else if (state == WAIT_PICKUP) lcd.print("PAKET DIAMBIL!  ");
  else if (state == BACKTRACK) lcd.print("MODE: RTH/POP   ");
  else                      lcd.print("MODE: DOCK STOP ");

  lcd.setCursor(0, 1);
  lcd.print("Stk:");
  lcd.print(stack.count);
  lcd.print(" RAM:");
  lcd.print(freeMemory());
  lcd.print("B  ");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  initMPU6050();

  for (int i = 0; i < 8; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
  }

  pinMode(STEP_L, OUTPUT); pinMode(DIR_L, OUTPUT);
  pinMode(STEP_R, OUTPUT); pinMode(DIR_R, OUTPUT);
  pinMode(LED_HIJAU, OUTPUT);
  pinMode(LED_MERAH, OUTPUT);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("ROBOT GUDANG");
  lcd.setCursor(0, 1);
  lcd.print("STACK LINKEDLIST");
  delay(1000);

  Serial.println(F("=== ROBOT GUDANG ARDUINO MEGA SIAP ==="));
  Serial.print(F("Ukuran 1 Node: "));
  Serial.print(sizeof(Node));
  Serial.println(F(" byte (2x float + 1x pointer)"));

  stack.push(0.0, 0.0);
  updateLCD();
}

void loop() {
  if (millis() - lastSensorMs >= 120) {
    lastSensorMs = millis();
    bacaSemuaSensor();
    yaw += bacaGyroZ() * 0.12;
  }

  if (millis() - lastLcdMs >= 300) {
    lastLcdMs = millis();
    updateLCD();
  }

  float dDepanKiri  = sDist[3];
  float dDepanKanan = sDist[4];
  float ruangKiri   = max(sDist[0], max(sDist[1], sDist[2]));
  float ruangKanan  = max(sDist[5], max(sDist[6], sDist[7]));

  const float BATAS_DEPAN_CM   = 26.0;
  const float BATAS_SAMPING_CM = 35.0;
  const float BATAS_UTURN_RAD  = 2.10;

  if (state == EXPLORE) {
    digitalWrite(LED_HIJAU, HIGH);
    digitalWrite(LED_MERAH, LOW);

    if (hypot(RACK_X - posX, RACK_Y - posY) <= 0.25) {
      Serial.println(F("\n=========================================="));
      Serial.println(F("[SUKSES] Paket telah diambil!"));
      Serial.println(F("=========================================="));
      pickupStart = millis();
      state = WAIT_PICKUP;
      return;
    }

    if (hypot(posX - lastPushX, posY - lastPushY) >= 0.25) {
      stack.push(posX, posY);
      lastPushX = posX;
      lastPushY = posY;
    }

    if (dDepanKiri < BATAS_DEPAN_CM && dDepanKanan < BATAS_DEPAN_CM) {
      blockedTicks++;
    } else {
      blockedTicks = 0;
    }

    if (blockedTicks < 3) {
      if (sDist[1] < 25.0 || sDist[2] < 25.0) {
        stepMotors(1, 0, 5);
      } else if (sDist[5] < 25.0 || sDist[6] < 25.0) {
        stepMotors(0, 1, 5);
      } else {
        stepMotors(1, 1, 8);
      }
    } else {
      blockedTicks = 0;
      if (ruangKanan > BATAS_SAMPING_CM && ruangKanan >= ruangKiri) {
        Serial.println(F("[INFO] Depan terhalang -> Coba Belok Kanan"));
        turnDir = 1;
        sudutTerputar = 0.0;
        state = TURNING;
      } else if (ruangKiri > BATAS_SAMPING_CM) {
        Serial.println(F("[INFO] Depan terhalang -> Coba Belok Kiri"));
        turnDir = -1;
        sudutTerputar = 0.0;
        state = TURNING;
      } else {
        Serial.println(F("\n[!] 3 SISI TERTUTUP! MEMULAI RTH (BACKTRACK) KE DOCK..."));
        state = BACKTRACK;
      }
    }
  }
    
  else if (state == TURNING) {
    if (sudutTerputar >= BATAS_UTURN_RAD) {
      Serial.println(F("\n[!] TERDETEKSI PUTAR BALIK (>120 deg) -> MEMULAI RTH!"));
      state = BACKTRACK;
      return;
    }

    if (turnDir == 1) stepMotors(1, -1, 6);
    else              stepMotors(-1, 1, 6);

    if (dDepanKiri > BATAS_DEPAN_CM + 15.0 && dDepanKanan > BATAS_DEPAN_CM + 15.0) {
      state = EXPLORE;
    }
  }

  else if (state == WAIT_PICKUP) {
    if (millis() - pickupStart >= 1500) {
      Serial.println(F("[INFO] Memulai RTH kembali ke DOCK (POP Stack)..."));
      state = BACKTRACK;
    }
  }

  else if (state == BACKTRACK) {
    digitalWrite(LED_HIJAU, LOW);
    digitalWrite(LED_MERAH, HIGH);

    if (!hasTarget) {
      if (!stack.pop(targetX, targetY)) {
        Serial.println(F("\n=== RTH SELESAI! ROBOT KEMBALI KE DOCK (0.00, 0.00) ==="));
        Serial.print(F("Free SRAM akhir: "));
        Serial.print(freeMemory());
        Serial.println(F(" B (0 memory leak)"));
        state = STOP;
        return;
      }
      hasTarget = true;
      Serial.print(F("[POP] Menuju ("));
      Serial.print(targetX, 2);
      Serial.print(F(", "));
      Serial.print(targetY, 2);
      Serial.print(F(") | Sisa Stack: "));
      Serial.print(stack.count);
      Serial.print(F(" | Free SRAM: "));
      Serial.print(freeMemory());
      Serial.println(F(" B"));
    }

    float dx = targetX - posX;
    float dy = targetY - posY;
    float jarak = hypot(dx, dy);

    if (jarak < 0.12) {
      hasTarget = false;
    } else {
      float sudutTarget = atan2(dy, dx);
      float err = sudutTarget - yaw;
      while (err > PI) err -= 2.0 * PI;
      while (err < -PI) err += 2.0 * PI;

      if (fabs(err) > 0.25) {
        if (err > 0) stepMotors(-1, 1, 5);
        else         stepMotors(1, -1, 5);
      } else {
        stepMotors(1, 1, 8);
      }
    }
  }

  else if (state == STOP) {
    digitalWrite(LED_HIJAU, LOW);
    digitalWrite(LED_MERAH, LOW);
  }
}
