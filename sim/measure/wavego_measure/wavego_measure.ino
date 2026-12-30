// WAVEGO measurement sketch. Upload it temporarily in place of the main firmware
// (Erase All Flash = Disabled, so the saved calibration survives), then run measure.py.
//
// The robot starts LIMP. Commands, one per line, joint index 0..11 as in {"T":106}:
//   X            limp
//   H            hold the current pose              -> H,p0..p11
//   L            limp, stream positions (any key stops) -> L,ms,p0..p11
//   S,<i>,<d>    step joint i by d units, log it    -> S,t_us,goal,pos,load,volt(0.1V)
//   P,<i>,<d>    push: goal = pos + d for 3 s       -> P,goal,pos,load,volt(0.1V),temp
//   I            2 s IMU average, g and deg/s       -> I,ax,ay,az,gx,gy,gz
// Every answer ends with a line "OK" or "ERR,<reason>".
#include <Wire.h>
#include <SCServo.h>
#include <ICM20948_WE.h>

const u8 ID[12] = {53, 52, 51, 41, 42, 43, 23, 22, 21, 31, 32, 33};
const int MAX_DELTA = 120;            // units, about 35 deg
const int POS_MIN = 20, POS_MAX = 1003;
const int N = 900;                    // step log length
const uint32_t PRE_US = 50000, LOG_US = 800000;

SCSCL sc;
ICM20948_WE imu(0x68);
bool imuOk = false;
uint32_t t[N];
int16_t p[N], l[N];
uint8_t v[N];

void limp() { sc.EnableTorque(254, 0); }

bool readAll(int *pos) {
  for (int i = 0; i < 12; i++) {
    pos[i] = sc.ReadPos(ID[i]);
    if (pos[i] < 0) { Serial.printf("ERR,no answer from servo %d\n", ID[i]); return false; }
  }
  return true;
}

void printPos(const char *tag, int *pos) {
  Serial.print(tag);
  for (int i = 0; i < 12; i++) Serial.printf(",%d", pos[i]);
  Serial.println();
}

bool hold() {
  int pos[12];
  if (!readAll(pos)) return false;
  for (int i = 0; i < 12; i++) sc.WritePos(ID[i], pos[i], 0, 0);
  printPos("H", pos);
  return true;
}

// Start position of joint i, or -1 if the move is not allowed.
int startPos(int i, int d) {
  if (i < 0 || i > 11 || abs(d) > MAX_DELTA) { Serial.println("ERR,bad joint or delta"); return -1; }
  int p0 = sc.ReadPos(ID[i]);
  if (p0 < 0) { Serial.println("ERR,no answer from servo"); return -1; }
  if (p0 + d < POS_MIN || p0 + d > POS_MAX) { Serial.println("ERR,target out of range"); return -1; }
  return p0;
}

void step(int i, int d) {
  if (!hold()) return;
  delay(500);
  int p0 = startPos(i, d);
  if (p0 < 0) return;
  int n = 0;
  bool sent = false;
  uint32_t t0 = micros(), tGoal = 0;
  while (n < N && micros() - t0 < PRE_US + LOG_US) {
    if (!sent && micros() - t0 >= PRE_US) {
      tGoal = micros() - t0;
      sc.WritePos(ID[i], p0 + d, 0, 0);
      sent = true;
    }
    uint32_t a = micros();
    if (sc.FeedBack(ID[i]) < 0) continue;
    t[n] = a - t0;
    p[n] = sc.ReadPos(-1);
    l[n] = sc.ReadLoad(-1);
    v[n] = sc.ReadVoltage(-1);
    n++;
    delayMicroseconds(300);
  }
  sc.WritePos(ID[i], p0, 1000, 0);   // go back slowly
  for (int k = 0; k < n; k++)
    Serial.printf("S,%u,%d,%d,%d,%d\n", t[k], t[k] < tGoal ? p0 : p0 + d, p[k], l[k], v[k]);
  Serial.println("OK");
}

void push(int i, int d) {
  int p0 = startPos(i, d);
  if (p0 < 0) return;
  sc.WritePos(ID[i], p0 + d, 0, 0);
  long sp = 0, sl = 0, sv = 0, n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    if (Serial.available()) { limp(); Serial.println("ERR,aborted"); return; }
    if (millis() - t0 > 1500 && sc.FeedBack(ID[i]) >= 0) {
      sp += sc.ReadPos(-1); sl += sc.ReadLoad(-1); sv += sc.ReadVoltage(-1); n++;
    }
    delay(10);
  }
  int temp = sc.ReadTemper(ID[i]);
  sc.WritePos(ID[i], p0, 300, 0);
  if (!n) { limp(); Serial.println("ERR,no answer from servo"); return; }
  Serial.printf("P,%d,%.1f,%.1f,%.1f,%d\nOK\n", p0 + d, (float)sp / n, (float)sl / n, (float)sv / n, temp);
}

void stream() {
  limp();
  int pos[12];
  while (!Serial.available()) {
    if (!readAll(pos)) return;
    Serial.printf("L,%lu", millis());
    printPos("", pos);
    delay(20);
  }
  Serial.println("OK");
}

void imuMean() {
  if (!imuOk) {
    Serial.printf("ERR,IMU not found (chip id 0x%02X, expected 0xEA). I2C devices:", imu.whoAmI());
    for (int a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
    }
    Serial.println();
    return;
  }
  float s[6] = {0};
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    xyzFloat a, g;
    imu.readSensor();
    imu.getGValues(&a);
    imu.getGyrValues(&g);
    s[0] += a.x; s[1] += a.y; s[2] += a.z; s[3] += g.x; s[4] += g.y; s[5] += g.z;
    n++;
    delay(5);
  }
  Serial.print("I");
  for (int k = 0; k < 6; k++) Serial.printf(",%.4f", s[k] / n);
  Serial.println("\nOK");
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, 18, 19);
  sc.pSerial = &Serial1;
  delay(500);
  limp();
  Wire.begin(32, 33);
  Wire.setClock(400000);
  // The IMU keeps its register bank when only the ESP32 reboots, but the library assumes bank 0.
  Wire.beginTransmission(0x68);
  Wire.write(0x7F);
  Wire.write(0);
  Wire.endTransmission();
  imuOk = imu.init();
  imu.setAccRange(ICM20948_ACC_RANGE_4G);
  imu.setGyrRange(ICM20948_GYRO_RANGE_1000);
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  int i = -1, d = 0;
  sscanf(s.c_str() + 1, ",%d,%d", &i, &d);
  switch (s.length() ? s[0] : 0) {
    case 'X': limp(); Serial.println("OK"); break;
    case 'H': if (hold()) Serial.println("OK"); break;
    case 'L': stream(); break;
    case 'S': step(i, d); break;
    case 'P': push(i, d); break;
    case 'I': imuMean(); break;
  }
}
