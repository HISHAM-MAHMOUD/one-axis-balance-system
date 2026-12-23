#include <Servo.h>
#include <math.h>

// ===== Pins =====
const int echoPin = 12;
const int trigPin = 11;
const int servoPin = 9;
const int potPin = A0;

Servo servo;

// ===== Setpoints and tolerances (in meters) =====
const double setpoints[3]  = {0.16, 0.22, 0.355};
const double tolerances[3] = {0.02, 0.01, 0.02};

int level = 1;
double setpoint = 0.22;
double tolerance = 0.01;

// ===== Main Variables =====
const double servoNeutral = 90.0;

double y = 0.22, y_prec = 0.22;
double error = 0;

double P = 0, I = 0, D = 0, U = 0;
double I_prec = 0, D_prec = 0;

boolean Saturation = false;

// ===== Anti-Stuck Variables =====
unsigned long stuckStartTimeMin = 0;
int currentMinServo = 70;

unsigned long stuckStartTimeMax = 0;
int currentMaxServo = 125;

// ===== PID Gains =====
double Kp = 5.5;
double Ki = 1.8;
double Kd = 2.4;

unsigned long lastLoopTime = 0;


// =====================================
// SETPOINT UPDATE
// =====================================

void update_setpoint(void) {

  int raw = analogRead(potPin);
  int newLevel = level;

  if (raw < 321) newLevel = 0;
  else if (raw > 361 && raw < 662) newLevel = 1;
  else if (raw > 702) newLevel = 2;

  if (newLevel != level) {

    level = newLevel;

    setpoint = setpoints[level];
    tolerance = tolerances[level];

    I = 0;
    I_prec = 0;
  }
}


// =====================================
// SETUP
// =====================================

void setup() {

  Serial.begin(115200);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  servo.attach(servoPin);

  delay(500);

  move_servo(servoNeutral);

  delay(1500);

  level = constrain(analogRead(potPin) * 3L / 1024, 0, 2);

  setpoint = setpoints[level];
  tolerance = tolerances[level];

  y_prec = measure_distance();
  y = y_prec;

  lastLoopTime = millis();

  Serial.print("Setpoint = ");
  Serial.println(setpoint * 100.0, 1);
}


// =====================================
// MAIN LOOP
// =====================================

void loop() {

  unsigned long now = millis();

  if (now - lastLoopTime < 40) {
    return;
  }

  double dt = (now - lastLoopTime) / 1000.0;

  if (dt > 0.1) dt = 0.04;

  lastLoopTime = now;

  update_setpoint();


  // 1. Read and smooth ball position

  double raw_y = measure_distance();

  y = 0.50 * raw_y + 0.50 * y_prec;


  // 2. Anti-stuck far end

  if ((y - setpoint) > tolerance &&
      (y * 100.0) > 25.0 &&
      fabs(y - y_prec) < 0.004) {

    if (stuckStartTimeMin == 0) {
      stuckStartTimeMin = now;
    }

    else if (now - stuckStartTimeMin >= 1000) {

      if (currentMinServo > 50) {
        currentMinServo--;
      }
    }

  } else {

    stuckStartTimeMin = 0;
    currentMinServo = 70;
  }


  // 3. Anti-stuck near end

  if ((y * 100.0) < 8.0 &&
      fabs(y - y_prec) < 0.004) {

    if (stuckStartTimeMax == 0) {
      stuckStartTimeMax = now;
    }

    else if (now - stuckStartTimeMax >= 1000) {

      if (currentMaxServo < 140) {
        currentMaxServo++;
      }
    }

  } else {

    stuckStartTimeMax = 0;
    currentMaxServo = 125;
  }


  // 4. Dynamic limits

  double Umin_rad_dynamic =
      (currentMinServo - servoNeutral) * M_PI / 180.0;

  double Umax_rad_dynamic =
      (currentMaxServo - servoNeutral) * M_PI / 180.0;


  // 5. Error calculation

  error = setpoint - y;

  boolean inZone = fabs(error) <= tolerance;

  if (inZone) {
    error = 0;
  }


  // 6. PID calculations

  P = Kp * error;

  if (!Saturation) {
    I = I_prec + dt * Ki * error;
  }

  I = constrain(I, -0.3, 0.3);

  double raw_D = (Kd / dt) * (y_prec - y);

  D = 0.45 * raw_D + 0.55 * D_prec;

  U = P + I + D;


  // Inside tolerance

  if (inZone) {

    I = 0;

    if (fabs(y - y_prec) < 0.006) {

      D = 0;
      U = 0;

    } else {

      U = 0.5 * D;
    }
  }


  // 7. Saturation control

  if (U < Umin_rad_dynamic) {

    U = Umin_rad_dynamic;
    Saturation = true;

  }

  else if (U > Umax_rad_dynamic) {

    U = Umax_rad_dynamic;
    Saturation = true;

  }

  else {

    Saturation = false;
  }


  // 8. Convert to servo degrees

  double servoTarget =
      servoNeutral + (U * 180.0 / M_PI);


  // Emergency brake

  if ((y * 100.0) < 9.0) {

    double brakeFloor = max(132.0, (double)currentMaxServo);

    if (servoTarget < brakeFloor) {

      servoTarget = brakeFloor;
      Saturation = true;
    }
  }


  servoTarget = constrain(
      servoTarget,
      (double)currentMinServo,
      (double)currentMaxServo
  );


  // 9. Move servo

  static double lastServo = 90.0;

  if (fabs(servoTarget - lastServo) >= 0.8) {

    move_servo(servoTarget);

    lastServo = servoTarget;
  }


  // 10. Serial Monitor

  Serial.print("Set: ");
  Serial.print(setpoint * 100.0, 1);

  Serial.print("cm | Tol: ");
  Serial.print(tolerance * 100.0, 0);

  Serial.print("cm | Pos: ");
  Serial.print(y * 100.0, 1);

  Serial.print("cm | Err: ");
  Serial.print(error * 100.0, 1);

  Serial.print("cm | Servo: ");
  Serial.println(lastServo, 1);


  // Save state

  I_prec = I;
  y_prec = y;
  D_prec = D;
}


// =====================================
// SENSOR FILTER
// MEDIAN FILTER + EMA INPUT
// =====================================

float read_single_distance() {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  long elapsed_time = pulseIn(echoPin, HIGH, 12000);

  if (elapsed_time == 0) return -1;

  float distance = (float)elapsed_time / 58.2;

  if (distance < 2.0 || distance > 38.0) {
    return -1;
  }

  return distance * 0.01;
}


float measure_distance() {

  float readings[3];
  int validCount = 0;

  // Take 3 readings

  for (int i = 0; i < 3; i++) {

    float d = read_single_distance();

    if (d > 0) {

      readings[validCount] = d;
      validCount++;
    }
  }


  // No valid readings

  if (validCount == 0) {
    return y_prec;
  }


  // One valid reading

  if (validCount == 1) {
    return y_prec;
  }


  // Two valid readings

  if (validCount == 2) {
    return (readings[0] + readings[1]) / 2.0;
  }


  // Sort readings

  if (readings[0] > readings[1]) {

    float temp = readings[0];
    readings[0] = readings[1];
    readings[1] = temp;
  }

  if (readings[1] > readings[2]) {

    float temp = readings[1];
    readings[1] = readings[2];
    readings[2] = temp;
  }

  if (readings[0] > readings[1]) {

    float temp = readings[0];
    readings[0] = readings[1];
    readings[1] = temp;
  }


  // Return median

  return readings[1];
}


// =====================================
// SERVO CONTROL
// =====================================

void move_servo(double angle) {

  int pulseWidth = round(
      544.0 + (angle * (2400.0 - 544.0) / 180.0)
  );

  servo.writeMicroseconds(pulseWidth);
}
