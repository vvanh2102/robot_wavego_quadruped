// WAVEGO bridge: the ESP32 only moves servos and reads sensors, the Raspberry Pi runs the policy.
// Upload in place of the main firmware (Erase All Flash = Disabled keeps the saved calibration).
// To go back to the normal robot, upload src/src.ino again.
//
// Serial 460800, one command per line. Servos are in firmware index order 0..11, raw units.
//   X               motors off                      -> OK
//   R               read                            -> R,p0..p11,ax,ay,az,gx,gy,gz
//                   (g and deg/s in the IMU's own axes; -1 = that servo did not answer)
//   G,p0,...,p11    move to these positions         (no reply)
// Motors also go off by themselves when no G arrives for 300 ms (Pi crashed, cable pulled).
#include <Wire.h>
#include <SCServo.h>
#include <ICM20948_WE.h>

u8 ID[12] = {53, 52, 51, 41, 42, 43, 23, 22, 21, 31, 32, 33};
const int POS_MIN = 20, POS_MAX = 1003;
const uint32_t WATCHDOG_MS = 300;

SCSCL sc;
ICM20948_WE imu(0x68);
bool imuOk = false, torque = false;
uint32_t lastGoal = 0;

void limp() {
  sc.EnableTorque(254, 0);
  torque = false;
}

void readState() {
  int pos[12];
  for (int i = 0; i < 12; i++) {
    pos[i] = sc.ReadPos(ID[i]);
    if (pos[i] < 0) pos[i] = sc.ReadPos(ID[i]);  // one retry
  }
  xyzFloat a, g;
  imu.readSensor();
  imu.getGValues(&a);
  imu.getGyrValues(&g);
  Serial.print("R");
  for (int i = 0; i < 12; i++) Serial.printf(",%d", pos[i]);
  Serial.printf(",%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n", a.x, a.y, a.z, g.x, g.y, g.z);
}

void setGoals(const char *s) {
  u16 goal[12];
  for (int i = 0; i < 12; i++) {
    s = strchr(s, ',');
    if (!s) return;  // damaged line: ignore it, the watchdog covers a dead link
    s++;
    goal[i] = constrain(atoi(s), POS_MIN, POS_MAX);
  }
  sc.SyncWritePos(ID, 12, goal, NULL, NULL);
  if (!torque) {  // after the goals, so no servo jumps to an old target
    sc.EnableTorque(254, 1);
    torque = true;
  }
  lastGoal = millis();
}

void setup() {
  Serial.begin(460800);
  Serial.setTimeout(20);
  Serial1.begin(1000000, SERIAL_8N1, 18, 19);
  sc.pSerial = &Serial1;
  sc.IOTimeOut = 5;  // ms; a missing servo must not stall the control loop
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
  imu.setAccDLPF(ICM20948_DLPF_3);  // about 50 Hz: servo vibration must not alias into 50 Hz sampling
  imu.setGyrDLPF(ICM20948_DLPF_3);
  Serial.println(imuOk ? "READY" : "ERR,IMU not found");
}

void loop() {
  if (torque && millis() - lastGoal > WATCHDOG_MS) limp();
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (s.startsWith("G,")) setGoals(s.c_str());
  else if (s == "R") readState();
  else if (s == "X") {
    limp();
    Serial.println("OK");
  }
}
