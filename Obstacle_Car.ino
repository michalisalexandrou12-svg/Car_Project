/*
Obstacle Avoiding Robot Car (Arduino UNO + HC-SR04 + L298N)
----------------------------------------------------------
The program reads the distance from the sensor.
Drives the two-motor robot car.
When the program sees an obstacle within a safety threshold, the robot car stops.
The robot car reverses briefly. The robot car turns to avoid the obstacle.

Notes:
- All comments must be in English.
- Ensure the GND of the Arduino, the GND of the motor driver, and the GND of the sensor are all tied together.
*/

// ---------------------------
// Pin configuration
// ---------------------------

// HC-SR04 pins
const int TRIG_PIN = 9;
const int ECHO_PIN = 10;

// L298N motor driver pins
// Motor A (Left motor)
const int ENA = 5; // PWM pin for speed control
const int IN1 = 2;
const int IN2 = 3;

// Motor B (Right motor)
const int ENB = 6; // PWM pin for speed control
const int IN3 = 4;
const int IN4 = 7;

// Optional indicator LED
const int LED_PIN = 13;

// ---------------------------
// Control parameters
// ---------------------------
const int SAFE_DISTANCE_CM = 25; // Safety threshold in centimeters
const int SPEED_FORWARD = 170;   // Speed range: 0..255
const int SPEED_BACK = 160;
const int SPEED_TURN = 170;

const int STOP_DELAY_MS = 120;
const int BACK_TIME_MS = 300;
const int TURN_TIME_MS = 420;
const int LOOP_DELAY_MS = 50;
const int SAMPLE_DELAY_MS = 20;  // Delay between each sample

const int NUM_SAMPLES = 5;       // Filtering samples
bool turnRightNext = true;       // Toggles turn direction

// ---------------------------
// Setup & main loop
// ---------------------------
void setup() {
  // Configure pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  pinMode(LED_PIN, OUTPUT);

  // Initial state
  stopMotors();
  digitalWrite(LED_PIN, LOW);
  
  // Start serial communication for debugging
  Serial.begin(9600);
  Serial.println("Obstacle Avoiding Robot - Started");
}

void loop() {
  long distance = readDistanceFiltered();
  
  Serial.print("Distance (cm): ");
  Serial.println(distance);

  if (distance < 0) {
    // Invalid measurement: pause briefly and try again
    stopMotors();
    digitalWrite(LED_PIN, LOW);
    delay(80);
    return;
  }

  if (distance > SAFE_DISTANCE_CM) {
    // Safe path: move forward
    digitalWrite(LED_PIN, LOW);
    moveForward(SPEED_FORWARD);
    delay(LOOP_DELAY_MS);
  } else {
    // Obstacle detected: start avoidance maneuver
    digitalWrite(LED_PIN, HIGH); // Turn on LED to indicate obstacle
    
    stopMotors();
    delay(STOP_DELAY_MS);
    
    moveBackward(SPEED_BACK);
    delay(BACK_TIME_MS);
    
    stopMotors();
    delay(STOP_DELAY_MS);
    
    if (turnRightNext) {
      turnRight(SPEED_TURN);
      delay(TURN_TIME_MS);
      turnRightNext = false; // Next time turn left
    } else {
      turnLeft(SPEED_TURN);
      delay(TURN_TIME_MS);
      turnRightNext = true;  // Next time turn right
    }
    
    stopMotors();
    delay(STOP_DELAY_MS);
  }
}

// ---------------------------
// Motor control helpers
// ---------------------------
void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void moveForward(int speedVal) {
  // Both motors forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void moveBackward(int speedVal) {
  // Both motors backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void turnLeft(int speedVal) {
  // Pivot left: Left motor backward, Right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void turnRight(int speedVal) {
  // Pivot right: Left motor forward, Right motor backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

// ---------------------------
// Ultrasonic distance helpers
// ---------------------------
long readDistanceCmRaw() {
  // Trigger a short ultrasonic pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure echo duration with timeout (microseconds)
  // 30000 microseconds means the max range is approx 5 meters.
  // Using 'pulseIn' with timeout requires 3 arguments: pin, state, timeout.
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    // No echo received (out of range or disconnected)
    return -1;
  }

  // Distance in cm: (duration * speed_of_sound) / 2
  // Speed of sound is approx 0.034 cm/us => 34/1000
  // Formula: (duration * 34) / 2000 avoids floating point math
  long distance = (duration * 34) / 2000;
  
  return distance;
}

long readDistanceFiltered() {
  // Read multiple samples and average the valid ones to reduce noise
  long sum = 0;
  int count = 0;
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    long d = readDistanceCmRaw();
    // Typical valid range for HC-SR04 is 2cm to 400cm
    if (d > 0 && d < 400) {
      sum += d;
      count++;
    }
    delay(SAMPLE_DELAY_MS);
  }
  
  if (count == 0) return -1; // No valid readings
  return sum / count;
}
