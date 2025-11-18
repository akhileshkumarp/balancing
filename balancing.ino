#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// -------------------- PIN CONFIGURATION --------------------
#define SDA_PIN 21
#define SCL_PIN 22

#define ENA_PIN 13
#define IN1_PIN 12
#define IN2_PIN 14

#define ENB_PIN 25
#define IN3_PIN 27
#define IN4_PIN 26

Adafruit_MPU6050 mpu;
BluetoothSerial SerialBT;

// PWM Configuration for ESP32
const int pwmFreq = 1000;      // 1 KHz PWM frequency
const int pwmResolution = 8;   // 8-bit resolution (0-255)
const int pwmChannelA = 0;     // Channel for Motor A
const int pwmChannelB = 1;     // Channel for Motor B

// PID variables
float setpoint = 5.0;  // Center at 5 degrees
float baseSetpoint = 5.0;  // Base balance point
float input, output;

// Tuned PID for your bot - balanced response
float Kp = 20;      // Proportional gain
float Ki = 9.0;     // Integral for drift correction (with 10x accumulation)
float Kd = 2.5;     // Derivative for damping

// PID computation variables
float previousError = 0;
float integral = 0;
float maxIntegral = 500;  // Allow strong integral action for drift correction

// Complementary filter
float angle = 0;
float alpha = 0.98;  // Complementary filter weight (98% gyro, 2% accel)
unsigned long lastTime = 0;

// Movement control
char movementCommand = 'S';  // F=Forward, S=Stop
float speedMultiplier = 1.0;  // L=0.5, M=1.0, H=1.5
float forwardOffset = 0.0;  // Offset to tilt forward for movement

// Safety and control limits
#define STABLE_ZONE_MIN -2.0    // Lower bound of stable zone
#define STABLE_ZONE_MAX 2.0     // Upper bound of stable zone
#define MIN_SAFE_ANGLE -15.0    // Minimum safe angle before stopping
#define MAX_SAFE_ANGLE 15.0     // Maximum safe angle before stopping
#define MIN_MOTOR_SPEED 130     // Minimum PWM for motors (higher for consistent torque)
#define MAX_MOTOR_SPEED 255     // Maximum PWM

// -------------------- MOTOR FUNCTION --------------------
void setMotorSpeed(int speed) {
  // Limit maximum speed
  speed = constrain(speed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  
  // Apply deadband to prevent motor jitter
  if (abs(speed) < MIN_MOTOR_SPEED) {
    speed = 0;
  }
  
  int pwm = abs(speed);

  if (speed > 0) {
    // forward
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
    ledcWrite(ENA_PIN, pwm);

    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, HIGH);
    ledcWrite(ENB_PIN, pwm);

  } else if (speed < 0) {
    // backward
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, pwm);

    digitalWrite(IN3_PIN, HIGH);
    digitalWrite(IN4_PIN, LOW);
    ledcWrite(ENB_PIN, pwm);

  } else {
    ledcWrite(ENA_PIN, 0);
    ledcWrite(ENB_PIN, 0);
  }
}

void setup() {
  // Disable brownout detector (temporary workaround for power supply issues)
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  
  // Small delay before serial to ensure ESP32 is stable
  delay(500);
  
  Serial.begin(115200);
  Serial.println();  // Print newline to clear garbage
  Serial.println();
  Serial.println("=== ESP32 Balancing Bot ===");
  Serial.println("Initializing...");
  
  // Initialize direction pins first (before PWM)
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  
  // Ensure motors are OFF at startup
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
  
  Serial.println("Motor pins initialized");
  delay(100);
  
  // Configure PWM channels using LEDC (proper ESP32 method)
  // New ESP32 core 3.x API
  ledcAttach(ENA_PIN, pwmFreq, pwmResolution);
  ledcAttach(ENB_PIN, pwmFreq, pwmResolution);
  
  // Set PWM to 0 initially
  ledcWrite(ENA_PIN, 0);
  ledcWrite(ENB_PIN, 0);
  
  Serial.println("PWM configured");
  delay(500);  // Longer delay before high-power operations
  
  // Initialize I2C and MPU6050 BEFORE Bluetooth (uses less power)
  Serial.println("Initializing MPU6050...");
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(100);

  if (!mpu.begin()) {
    Serial.println("ERROR: MPU6050 NOT FOUND!");
    Serial.println("Check connections:");
    Serial.println("  SDA -> Pin 21");
    Serial.println("  SCL -> Pin 22");
    while (1) {
      delay(1000);
      Serial.print(".");
    }
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  Serial.println("MPU6050 OK");
  delay(500);  // Allow power to stabilize before Bluetooth
  
  // Start Bluetooth LAST (draws most power)
  Serial.println("Starting Bluetooth...");
  SerialBT.begin("BalancingBot");
  Serial.println("Bluetooth started: BalancingBot");
  
  lastTime = millis();
  
  Serial.println();
  Serial.println("=== READY ===");
  Serial.println("Bluetooth: BalancingBot");
  Serial.println("Commands: F/S (move/stop), L/M/H (speed)");
  Serial.println("PID Tune: Kp20, Ki0.4, Kd3");
  Serial.println();
  
  SerialBT.println("Balancing Bot Ready!");
  SerialBT.println("F/S=move/stop, L/M/H=speed, Kp/Ki/Kd=tune");
  
  delay(200);
}

void loop() {
  // Process Bluetooth commands (non-blocking)
  processBluetoothCommands();
  
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  // Calculate angle from accelerometer (Angle YZ - pitch)
  float accelAngle = atan2(a.acceleration.y, a.acceleration.z) * 57.2958;
  
  // Gyroscope rate in degrees per second
  float gyroRate = g.gyro.x * 57.2958;
  
  // Complementary filter (98% gyro, 2% accel) - more stable
  angle = alpha * (angle + gyroRate * dt) + (1 - alpha) * accelAngle;
  
  // Use angle directly as input (no additional filtering)
  input = angle;
  
  // ===== FORWARD/STOP CONTROL - MODIFY HERE =====
  // Adjust BASE_FORWARD_TILT to change how much the bot leans forward
  // Negative value = forward tilt, Positive value = backward tilt
  const float BASE_FORWARD_TILT = -2.5;  // Base forward tilt angle (tuned for Kp=20)
  
  if (movementCommand == 'F' || movementCommand == 'f') {
    forwardOffset = BASE_FORWARD_TILT * speedMultiplier;  // Tilt forward to move
  } else {
    forwardOffset = 0.0;  // Stop - return to balance at baseSetpoint
  }
  
  setpoint = baseSetpoint + forwardOffset;
  
  // Safety check - if tilted too much, stop motors and reset
  if (abs(input - baseSetpoint) > 25.0) {
    setMotorSpeed(0);
    integral = 0;
    previousError = 0;
    SerialBT.println("STOPPED - Extreme angle");
    lastTime = currentTime;
    return;  // Skip rest of loop
  }
  
  // Compute PID manually with integral windup prevention
  float error = setpoint - input;
  
  // Integral term with anti-windup (always accumulating for drift correction)
  // Multiply by 10 to accumulate faster for drift correction
  integral += error * dt * 20.0;
  integral = constrain(integral, -maxIntegral, maxIntegral);
  
  // Derivative term
  float derivative = (error - previousError) / dt;
  
  // Calculate PID output
  output = Kp * error + Ki * integral + Kd * derivative;
  
  // Constrain output
  output = constrain(output, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  
  previousError = error;
  
  // Set motor speed directly (no zone scaling - full PID response)
  setMotorSpeed((int)output);
  
  lastTime = currentTime;
  
  // Debug output via Bluetooth every 200ms
  static unsigned long lastPrint = 0;
  if (currentTime - lastPrint > 200) {
    SerialBT.print(input, 1);
    SerialBT.print(" E:");
    SerialBT.print(error, 2);
    SerialBT.print(" I:");
    SerialBT.print(integral, 1);
    SerialBT.print(" P:");
    SerialBT.print(Kp, 0);
    SerialBT.print(" ");
    SerialBT.print(Ki, 0);
    SerialBT.print(" ");
    SerialBT.println(Kd, 1);
    lastPrint = currentTime;
  }
  
  delay(10);  // 10ms loop timing
}

// Process Bluetooth Commands (non-blocking)
void processBluetoothCommands() {
  while (SerialBT.available()) {
    String command = "";
    
    // Read characters until newline or timeout
    unsigned long startTime = millis();
    while (SerialBT.available() && (millis() - startTime < 100)) {
      char c = SerialBT.read();
      if (c == '\n' || c == '\r') break;
      command += c;
      delay(1);  // Small delay for next character
    }
    
    command.trim();
    if (command.length() == 0) continue;
    
    char cmd = command.charAt(0);
    
    // Movement commands
    if (cmd == 'F' || cmd == 'f') {
      movementCommand = 'F';
      SerialBT.println("Moving Forward");
      Serial.println("CMD: Moving Forward");
    }
    else if (cmd == 'S' || cmd == 's') {
      movementCommand = 'S';
      SerialBT.println("Stopped");
      Serial.println("CMD: Stopped");
    }
    // ===== SPEED CONTROL - MODIFY HERE =====
    // Speed levels tuned for current PID (Kp=20, Ki=9, Kd=2.5)
    else if (cmd == 'L' || cmd == 'l') {
      speedMultiplier = 0.3;  // LOW: 30% speed (gentle)
      SerialBT.println("Speed: LOW");
      Serial.println("CMD: Speed LOW");
    }
    else if (cmd == 'M' || cmd == 'm') {
      speedMultiplier = 0.6;  // MEDIUM: 60% speed (moderate)
      SerialBT.println("Speed: MEDIUM");
      Serial.println("CMD: Speed MEDIUM");
    }
    else if (cmd == 'H' || cmd == 'h') {
      speedMultiplier = 1.0;  // HIGH: 100% speed (full)
      SerialBT.println("Speed: HIGH");
      Serial.println("CMD: Speed HIGH");
    }
    // PID tuning commands
    else if (command.startsWith("Kp") || command.startsWith("kp")) {
      float newKp = command.substring(2).toFloat();
      if (newKp > 0 && newKp < 200) {
        Kp = newKp;
        SerialBT.print("Kp = ");
        SerialBT.println(Kp, 2);
        Serial.print("CMD: Kp = ");
        Serial.println(Kp, 2);
      } else {
        SerialBT.println("Invalid Kp (0-200)");
      }
    }
    else if (command.startsWith("Ki") || command.startsWith("ki")) {
      float newKi = command.substring(2).toFloat();
      if (newKi >= 0 && newKi < 100) {
        Ki = newKi;
        integral = 0;  // Reset integral when Ki changes
        SerialBT.print("Ki = ");
        SerialBT.println(Ki, 2);
        Serial.print("CMD: Ki = ");
        Serial.println(Ki, 2);
      } else {
        SerialBT.println("Invalid Ki (0-100)");
      }
    }
    else if (command.startsWith("Kd") || command.startsWith("kd")) {
      float newKd = command.substring(2).toFloat();
      if (newKd >= 0 && newKd < 50) {
        Kd = newKd;
        SerialBT.print("Kd = ");
        SerialBT.println(Kd, 2);
        Serial.print("CMD: Kd = ");
        Serial.println(Kd, 2);
      } else {
        SerialBT.println("Invalid Kd (0-50)");
      }
    }
    else {
      SerialBT.println("Unknown: F/S/L/M/H or Kp20/Ki0.4/Kd3");
    }
  }
}
