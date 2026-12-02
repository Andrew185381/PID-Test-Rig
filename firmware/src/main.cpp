#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// ---- Hardware pins ----
// GPIO number for I2C data. It must match the wire to the GY-521's SDA pin.
constexpr int I2C_SDA_PIN = 8;
// GPIO number for I2C clock. It must match the wire to the GY-521's SCL pin.
constexpr int I2C_SCL_PIN = 9;

// ---- Timing (microseconds) ----
constexpr uint32_t SAMPLE_PERIOD_US = 20000UL;   // 1 s / 50 Hz
constexpr uint32_t ERROR_PERIOD_US = 1000000UL;  // 1 s

// ---- Math ----
constexpr float RAD_TO_DEG_F = 180.0f / static_cast<float>(PI);

// ---- State ----
Adafruit_MPU6050 mpu;
bool imuReady = false;
uint32_t lastSampleUs = 0;
uint32_t lastErrorUs = 0;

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

// Read one sample and print it as t_us,ax,ay,az,pitch_deg (accel in m/s^2).
static void sampleAndPrint() {
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  // Timestamp just before the read, so it marks when we asked for the data.
  const uint32_t tUs = micros();

  // Read accel, gyro and temperature over I2C. The library reads all three
  // together; only accel is used in this phase.
  mpu.getEvent(&accel, &gyro, &temp);

  const float ax = accel.acceleration.x;
  const float ay = accel.acceleration.y;
  const float az = accel.acceleration.z;

  // Tilt from gravity's direction. atan2 keeps the correct quadrant and is
  // safe when az is 0. This is only a true tilt when the rig is not shaking.
  const float pitchDeg = atan2f(ay, az) * RAD_TO_DEG_F;

  // Send the line over USB in pieces. print() uses small stack buffers here,
  // while printf() could allocate heap memory for a long line.
  Serial.print(tUs);
  Serial.print(',');
  Serial.print(ax, 4);
  Serial.print(',');
  Serial.print(ay, 4);
  Serial.print(',');
  Serial.print(az, 4);
  Serial.print(',');
  Serial.println(pitchDeg, 3);
}

void setup() {
  // Start USB serial so the PC can receive data. The baud rate is ignored on
  // native USB but matches monitor_speed. We do not wait for a PC to connect.
  Serial.begin(115200);

  // Never wait for the PC to read: drop output instead of stalling the loop.
  Serial.setTxTimeoutMs(0);

  // Start I2C on our chosen pins, because the ESP32-S3 can route I2C to many pins.
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  // Find the MPU-6050 at its default address (0x68), check its ID, and wake it.
  imuReady = mpu.begin();

  if (imuReady) {
    // +/-8 g range: leaves headroom for vibration without clipping.
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);

    // +/-500 deg/s range: gyro is unused for now, but ready for later phases.
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);

    // Chip's low-pass filter at 21 Hz: cuts vibration, but adds some lag.
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  // Start both timers now, so setup time does not count as lateness.
  const uint32_t nowUs = micros();
  lastSampleUs = nowUs;
  lastErrorUs = nowUs;
}

void loop() {
  // Read the chip's microsecond clock once, so this pass uses one "now".
  const uint32_t nowUs = micros();

  if (!imuReady) {
    if (periodElapsed(nowUs, lastErrorUs, ERROR_PERIOD_US)) {
      // Report the fault over USB. '#' marks it as not a CSV data line.
      Serial.println("# ERROR: MPU-6050 not found. Check wiring, then reset.");
    }
    return;
  }

  if (periodElapsed(nowUs, lastSampleUs, SAMPLE_PERIOD_US)) {
    sampleAndPrint();
  }
}
