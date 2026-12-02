// Seeed Studio XIAO ESP32C3 tactile sensor + LSM6DSOX streamer.
// Select XIAO_ESP32C3 and enable USB CDC On Boot in Arduino IDE.
// Wiring: see README.md. Muxes must be 3.3 V-compatible 74HC4067s.
// Sends, for every scan (one "frame"):
//   T,<start_us>,<end_us>        capture time of the NEXT line, micros() since boot
//   F,<63 raw readings>          order: A0B0, A0B1 ... A0B6, A1B0 ... A8B6
// then one IMU sample per row (9 per frame), each preceded by its own T line:
//   T,<start_us>,<end_us>
//   I,ax,ay,az,gx,gy,gz          accel m/s^2 (+-16 g), gyro rad/s (+-2000 dps)
// Lines starting with # are status messages. F and I lines are unchanged from the
// original format, so heatmap.py (which ignores T lines) keeps working.
// micros() wraps every ~71.6 min; readers must unwrap it.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_LSM6DSOX.h>

#if !defined(ARDUINO_XIAO_ESP32C3)
#error "Select the Seeed Studio XIAO_ESP32C3 board; this pin map is board-specific."
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable Tools > USB CDC On Boot so Serial uses the USB-C connector."
#endif

// D labels are XIAO board labels, not GPIO numbers.
const uint8_t rowSel[] = {D2, D3, D6, D7}; // GPIO 4,5,21,20; Mux A S0-S3
const uint8_t colSel[] = {D8, D9, D10};    // GPIO 8,9,10; Mux B S0-S2 ONLY
const size_t ROW_SELECT_BITS = sizeof(rowSel) / sizeof(rowSel[0]);
const size_t COL_SELECT_BITS = sizeof(colSel) / sizeof(colSel[0]);
// Mux A SIG connects directly to 3V3. Mux B S3 connects directly to GND.
// Mux B SIG -> 4.7k resistor -> D1; D1 -> 10k resistor -> GND.
// Both mux EN pins connect to GND. Leave D0/GPIO2 unused.
const uint8_t COL_SIG = D1;               // GPIO3 / ADC1_CH3
// Sensor lead A9 (Mux A C9, nearest the club head) is broken and no longer scanned;
// the grip is now 9 rows. Mux A S3 is still needed: row A8 is channel 8 (S3 HIGH).
const int ROWS = 9, COLS = 7;      // 9 leads along the grip (Mux A), 7 around it (Mux B)
const long BAUD = 460800;                 // must match heatmap.py

int vals[ROWS][COLS];
Adafruit_LSM6DSOX imu;
bool imuOK = false;

// One IMU sample is read after each row, then all are printed after the frame.
struct ImuSample { uint32_t t0, t1; float ax, ay, az, gx, gy, gz; };
ImuSample imuBuf[ROWS];
int imuCount = 0;

void readImu() {
  sensors_event_t accel, gyro, temp;
  ImuSample &s = imuBuf[imuCount];
  s.t0 = micros();
  imu.getEvent(&accel, &gyro, &temp);   // one 14-byte I2C burst
  s.t1 = micros();
  s.ax = accel.acceleration.x; s.ay = accel.acceleration.y; s.az = accel.acceleration.z;
  s.gx = gyro.gyro.x;          s.gy = gyro.gyro.y;          s.gz = gyro.gyro.z;
  imuCount++;
}

void setMux(const uint8_t *pins, size_t count, int ch) {
  for (size_t i = 0; i < count; i++) digitalWrite(pins[i], (ch >> i) & 1);
}

void setup() {
  Serial.begin(BAUD);
  // Give a USB host time to connect, but also allow startup without a computer.
  const unsigned long started = millis();
  while (!Serial && millis() - started < 2000) delay(10);
  for (size_t i = 0; i < ROW_SELECT_BITS; i++) {
    digitalWrite(rowSel[i], LOW);
    pinMode(rowSel[i], OUTPUT);
  }
  for (size_t i = 0; i < COL_SELECT_BITS; i++) {
    digitalWrite(colSel[i], LOW);
    pinMode(colSel[i], OUTPUT);
  }
  pinMode(COL_SIG, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(COL_SIG, ADC_11db);

  Wire.begin(D4, D5);                     // IMU: GPIO6 SDA, GPIO7 SCL
  Wire.setClock(400000);
  imuOK = imu.begin_I2C(0x6A, &Wire) || imu.begin_I2C(0x6B, &Wire);
  if (imuOK) {
    // Library defaults are +-4 g / 104 Hz, which clip during a swing.
    imu.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
    imu.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
    imu.setAccelDataRate(LSM6DS_RATE_833_HZ);
    imu.setGyroDataRate(LSM6DS_RATE_833_HZ);
  }
  Serial.println("#XIAO ESP32C3: 9x7 tactile stream, 12-bit ADC, USB serial");
  Serial.println(imuOK ? "#IMU found" : "#IMU NOT found - check the IMU wires");
  Serial.println("#CFG,rows=9,cols=7,accel_g=16,gyro_dps=2000,odr_hz=833,imu_per_frame=9,ts=us");
}

void loop() {
  // Scan all 63 points, sampling the IMU once after each row
  imuCount = 0;
  const uint32_t scanStart = micros();
  for (int a = 0; a < ROWS; a++) {
    setMux(rowSel, ROW_SELECT_BITS, a);
    for (int b = 0; b < COLS; b++) {
      setMux(colSel, COL_SELECT_BITS, b);
      delayMicroseconds(100);
      // Discard the first conversion after switching the analog path.
      analogRead(COL_SIG);
      vals[a][b] = analogRead(COL_SIG);
    }
    if (imuOK) readImu();
  }
  // Every row takes the same time (7 nodes + 1 IMU read), so row a was read at
  // roughly scanStart + (a + 0.5) / ROWS * (scanEnd - scanStart).
  const uint32_t scanEnd = micros();

  // Send the frame
  Serial.printf("T,%lu,%lu\n", (unsigned long)scanStart, (unsigned long)scanEnd);
  Serial.print('F');
  for (int a = 0; a < ROWS; a++)
    for (int b = 0; b < COLS; b++) {
      Serial.print(',');
      Serial.print(vals[a][b]);
    }
  Serial.println();

  // Send the IMU samples taken during this scan
  for (int i = 0; i < imuCount; i++) {
    const ImuSample &s = imuBuf[i];
    Serial.printf("T,%lu,%lu\n", (unsigned long)s.t0, (unsigned long)s.t1);
    Serial.printf("I,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\n",
                  s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
  }
  // No delay: scan continuously. heatmap.py simply keeps the latest frame.
}
