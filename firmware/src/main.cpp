#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ---- Hardware pins ----
// GPIO number for I2C data. It must match the wire to the GY-521's SDA pin.
constexpr int I2C_SDA_PIN = 8;
// GPIO number for I2C clock. It must match the wire to the GY-521's SCL pin.
constexpr int I2C_SCL_PIN = 9;

// ---- IMU I2C address and registers ----
// 0x68 is the IMU's address when its AD0 pin is low (the GY-521 default).
constexpr uint8_t IMU_ADDR = 0x68;

constexpr uint8_t REG_CONFIG = 0x1A;         // Digital low-pass filter (gyro, and accel on 6050)
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;    // Gyro full-scale range
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;   // Accel full-scale range
constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;  // Accel low-pass filter (6500/9250 only)
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;   // First of 14 data bytes
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;     // Sleep and clock source
constexpr uint8_t REG_WHO_AM_I = 0x75;       // Fixed chip ID

// WHO_AM_I values we accept.
constexpr uint8_t ID_MPU6050 = 0x68;
constexpr uint8_t ID_MPU6500 = 0x70;
constexpr uint8_t ID_MPU9250 = 0x71;
constexpr uint8_t ID_MPU9255 = 0x73;  // Newer chip in the MPU-9250 family

// Burst read: accel X/Y/Z (6), temperature (2), gyro X/Y/Z (6).
constexpr size_t IMU_BURST_LEN = 14;

// ---- Scale factors (match the ranges written in configureImu) ----
constexpr float ACCEL_LSB_PER_G = 4096.0f;  // +/-8 g range
constexpr float STANDARD_GRAVITY = 9.80665f;  // m/s^2 per g
constexpr float GYRO_LSB_PER_DPS = 65.5f;   // +/-500 deg/s range

// ---- Timing (microseconds) ----
constexpr uint32_t SAMPLE_PERIOD_US = 20000UL;   // 1 s / 50 Hz
constexpr uint32_t ERROR_PERIOD_US = 1000000UL;  // 1 s

// ---- Math ----
constexpr float RAD_TO_DEG_F = 180.0f / static_cast<float>(PI);

// ---- Types ----
enum class ImuChip : uint8_t { Mpu6050, Mpu6500, Mpu9250Family };
enum class ImuStatus : uint8_t { Ready, NoResponse, UnknownId, ConfigFailed };

struct ImuSample {
  float ax, ay, az;  // m/s^2
  float gx, gy, gz;  // deg/s (read now, used by the control loop later)
};

// ---- State ----
ImuStatus imuStatus = ImuStatus::NoResponse;
ImuChip imuChip = ImuChip::Mpu6050;
uint8_t lastWhoAmI = 0;
uint32_t lastSampleUs = 0;
uint32_t lastErrorUs = 0;

// ---- I2C helpers ----

// Write one byte to one register. Returns true if the IMU acknowledged.
static bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDR);  // Queue the IMU's address
  Wire.write(reg);                   // Queue the register number
  Wire.write(value);                 // Queue the value
  // Send it all with a STOP. 0 means every byte was acknowledged.
  return Wire.endTransmission(true) == 0;
}

// Read `len` bytes starting at `reg`. Returns true only if all bytes arrived.
static bool readRegisters(uint8_t reg, uint8_t *out, size_t len) {
  Wire.beginTransmission(IMU_ADDR);  // Queue the IMU's address
  Wire.write(reg);                   // Queue the starting register
  // No STOP: keep the bus so the read follows with a repeated start.
  // This core only queues here and always returns 0; errors show up below.
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  // Send the register number, then read len bytes. Returns how many arrived.
  const size_t received = Wire.requestFrom(static_cast<uint16_t>(IMU_ADDR), len, true);
  if (received != len) {
    while (Wire.available() > 0) {
      Wire.read();  // Discard a partial read so it can't leak into the next one
    }
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    out[i] = static_cast<uint8_t>(Wire.read());  // Copy from Wire's buffer
  }
  return true;
}

// Combine a high and low byte into a signed 16-bit value (big-endian).
static int16_t toInt16(uint8_t high, uint8_t low) {
  return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

// ---- IMU driver ----

// Read WHO_AM_I and decide which chip is attached.
static ImuStatus identifyImu() {
  uint8_t id = 0;
  if (!readRegisters(REG_WHO_AM_I, &id, 1)) {
    return ImuStatus::NoResponse;
  }
  lastWhoAmI = id;
  switch (id) {
    case ID_MPU6050: imuChip = ImuChip::Mpu6050; return ImuStatus::Ready;
    case ID_MPU6500: imuChip = ImuChip::Mpu6500; return ImuStatus::Ready;
    case ID_MPU9250:
    case ID_MPU9255: imuChip = ImuChip::Mpu9250Family; return ImuStatus::Ready;
    default: return ImuStatus::UnknownId;
  }
}

// Write the configuration registers. Returns false if any write fails.
static bool configureImu() {
  // PWR_MGMT_1 = 0x01
  //   bit 6 SLEEP = 0     -> wake up (the chip powers on asleep)
  //   bits 2:0 CLKSEL = 1 -> clock from the gyro's PLL, more stable than
  //                          the internal oscillator (6500: auto-selects PLL)
  if (!writeRegister(REG_PWR_MGMT_1, 0x01)) return false;

  // CONFIG = 0x04
  //   bits 5:3 EXT_SYNC_SET = 0 -> no external sync input
  //   bits 2:0 DLPF_CFG = 4     -> low-pass filter at about 20 Hz
  //                                (6050: gyro and accel; 6500: gyro only)
  if (!writeRegister(REG_CONFIG, 0x04)) return false;

  // GYRO_CONFIG = 0x08
  //   bits 4:3 FS_SEL = 1        -> +/-500 deg/s, 65.5 LSB per deg/s
  //   bits 1:0 FCHOICE_B = 0     -> (6500) use the CONFIG low-pass filter
  if (!writeRegister(REG_GYRO_CONFIG, 0x08)) return false;

  // ACCEL_CONFIG = 0x10
  //   bits 4:3 AFS_SEL = 2       -> +/-8 g, 4096 LSB per g
  //   bits 7:5 self-test = 0     -> off
  if (!writeRegister(REG_ACCEL_CONFIG, 0x10)) return false;

  if (imuChip != ImuChip::Mpu6050) {
    // ACCEL_CONFIG2 = 0x04 (6500/9250 only; the 6050 has no such register)
    //   bit 3 ACCEL_FCHOICE_B = 0 -> use the accel low-pass filter
    //   bits 2:0 A_DLPF_CFG = 4   -> accel low-pass at about 20 Hz
    if (!writeRegister(REG_ACCEL_CONFIG2, 0x04)) return false;
  }
  return true;
}

// Find and configure the IMU. Safe to call again after a failure.
static void startImu() {
  imuStatus = identifyImu();
  if (imuStatus != ImuStatus::Ready) {
    return;
  }
  if (!configureImu()) {
    imuStatus = ImuStatus::ConfigFailed;
    return;
  }
  // '#' marks a comment line so CSV readers can skip it.
  Serial.print("# Detected ");
  switch (imuChip) {
    case ImuChip::Mpu6050: Serial.print("MPU-6050"); break;
    case ImuChip::Mpu6500: Serial.print("MPU-6500"); break;
    case ImuChip::Mpu9250Family: Serial.print("MPU-9250 family"); break;
  }
  Serial.print(" (WHO_AM_I=0x");
  Serial.print(lastWhoAmI, HEX);
  Serial.println(")");
}

// Read all 14 data bytes in one burst and convert them to units.
static bool readImu(ImuSample &s) {
  uint8_t raw[IMU_BURST_LEN];
  if (!readRegisters(REG_ACCEL_XOUT_H, raw, IMU_BURST_LEN)) {
    return false;
  }
  constexpr float ACCEL_SCALE = STANDARD_GRAVITY / ACCEL_LSB_PER_G;
  s.ax = toInt16(raw[0], raw[1]) * ACCEL_SCALE;
  s.ay = toInt16(raw[2], raw[3]) * ACCEL_SCALE;
  s.az = toInt16(raw[4], raw[5]) * ACCEL_SCALE;
  // raw[6], raw[7] are temperature: skipped.
  s.gx = toInt16(raw[8], raw[9]) / GYRO_LSB_PER_DPS;
  s.gy = toInt16(raw[10], raw[11]) / GYRO_LSB_PER_DPS;
  s.gz = toInt16(raw[12], raw[13]) / GYRO_LSB_PER_DPS;
  return true;
}

// ---- Scheduling ----

// True once per period. Unsigned subtraction gives the right elapsed time
// even when micros() wraps back to 0 (about every 71.6 minutes).
static bool periodElapsed(uint32_t nowUs, uint32_t &lastUs, uint32_t periodUs) {
  const uint32_t elapsedUs = nowUs - lastUs;
  if (elapsedUs < periodUs) {
    return false;
  }
  if (elapsedUs >= 2UL * periodUs) {
    lastUs = nowUs;  // A full period or more late: skip missed slots, no burst.
  } else {
    lastUs += periodUs;  // Step by exactly one period so lateness never adds up.
  }
  return true;
}

// ---- Output ----

static void printImuError() {
  switch (imuStatus) {
    case ImuStatus::NoResponse:
      Serial.println("# ERROR: no IMU at 0x68. Check wiring (SDA=8, SCL=9).");
      break;
    case ImuStatus::UnknownId:
      Serial.print("# ERROR: unknown IMU, WHO_AM_I=0x");
      Serial.println(lastWhoAmI, HEX);
      break;
    case ImuStatus::ConfigFailed:
      Serial.println("# ERROR: IMU found but configuration write failed.");
      break;
    case ImuStatus::Ready:
      break;
  }
}

// Read one sample and print t_us,ax,ay,az,pitch_deg, or an error line.
static void sampleAndPrint() {
  // Timestamp just before the read, so it marks when we asked for the data.
  const uint32_t tUs = micros();

  ImuSample s;
  if (!readImu(s)) {
    Serial.println("# I2C read error");  // Never print stale or partial data
    return;
  }

  // Tilt from gravity's direction. atan2 keeps the correct quadrant and is
  // safe when az is 0. This is only a true tilt when the rig is not shaking.
  const float pitchDeg = atan2f(s.ay, s.az) * RAD_TO_DEG_F;

  Serial.print(tUs);
  Serial.print(',');
  Serial.print(s.ax, 4);
  Serial.print(',');
  Serial.print(s.ay, 4);
  Serial.print(',');
  Serial.print(s.az, 4);
  Serial.print(',');
  Serial.println(pitchDeg, 3);
}

void setup() {
  // Start USB serial. The baud rate is ignored on native USB but matches
  // monitor_speed. We do not wait for a PC to connect.
  Serial.begin(115200);

  // Never wait for the PC to read: drop output instead of stalling the loop.
  Serial.setTxTimeoutMs(0);

  // Start I2C on our chosen pins (100 kHz default). Allocates Wire's
  // buffers once, here, never in loop().
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  startImu();

  // Start both timers now, so setup time does not count as lateness.
  const uint32_t nowUs = micros();
  lastSampleUs = nowUs;
  lastErrorUs = nowUs;
}

void loop() {
  // Read the chip's microsecond clock once, so this pass uses one "now".
  const uint32_t nowUs = micros();

  if (imuStatus != ImuStatus::Ready) {
    if (periodElapsed(nowUs, lastErrorUs, ERROR_PERIOD_US)) {
      printImuError();
      startImu();  // Retry once per second, e.g. after fixing a loose wire
    }
    return;
  }

  if (periodElapsed(nowUs, lastSampleUs, SAMPLE_PERIOD_US)) {
    sampleAndPrint();
  }
}
