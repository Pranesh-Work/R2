#include <Wire.h>
#include <7Semi_BMI323.h>

// Default I2C address for 7Semi ES-12252 is 0x69 (use 0x68 if SDO is tied to GND)
#define BMI323_ADDR 0x68

// Standard ESP32 Dev Module I2C pins
#define I2C_SDA 21
#define I2C_SCL 22

BMI323_7Semi imu;

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  // Initialize I2C on ESP32 default pins
  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.println("Initializing 7Semi BMI323...");

  // Initialize the BMI323 sensor
  if (!imu.beginI2C(BMI323_ADDR)) {
    Serial.println("BMI323 not detected! Check wiring or try address 0x68.");
    while (1) delay(10);
  }

  // Optional: Configure Accelerometer (100Hz, +/- 2G range)
  imu.setAccelConfig(
    BMI3_ACC_ODR_100HZ,
    BMI3_ACC_BW_ODR_QUARTER,
    BMI3_ACC_MODE_NORMAL,
    BMI3_ACC_RANGE_2G,
    BMI3_ACC_AVG1
  );

  Serial.println("BMI323 Ready!");
}

void loop() {
  float ax, ay, az;
  float gx, gy, gz;

  // Read scaled acceleration (in g) and angular velocity (in dps)
  if (imu.readAccel(ax, ay, az) && imu.readGyro(gx, gy, gz)) {
    Serial.print("Accel (g) -> X: "); Serial.print(ax, 3);
    Serial.print(" | Y: ");          Serial.print(ay, 3);
    Serial.print(" | Z: ");          Serial.print(az, 3);

    Serial.print("   ||   Gyro (dps) -> X: "); Serial.print(gx, 2);
    Serial.print(" | Y: ");                   Serial.print(gy, 2);
    Serial.print(" | Z: ");                   Serial.println(gz, 2);
  } else {
    Serial.println("Failed to read sensor data.");
  }

  delay(200);
}
