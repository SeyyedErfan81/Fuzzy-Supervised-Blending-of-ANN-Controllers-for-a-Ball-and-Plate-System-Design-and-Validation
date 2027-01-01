#include <Servo.h>
#include <math.h>

const int PIN_Y1 = A3;
const int PIN_Y2 = A1;
const int PIN_X1 = A0;
const int PIN_X2 = A2;
const int SERVO_X_PIN = 4;
const int SERVO_Y_PIN = 5;

Servo servoX;
Servo servoY;

int DIR_X = -1;
int DIR_Y = -1;

const int MIN_PULSE = 500;
const int MAX_PULSE = 2500;
const int MAX_SERVO_ANGLE = 270;
const int SERVO_X_CENTER = 163;
const int MIN_X_ANGLE = 70;
const int MAX_X_ANGLE = 200;
const int SERVO_Y_CENTER = 120;
const int MIN_Y_ANGLE = 70;
const int MAX_Y_ANGLE = 200;

const int TOUCH_MIN_X = 50;
const int TOUCH_MAX_X = 870;
const int TOUCH_MIN_Y = 120;
const int TOUCH_MAX_Y = 830;
const int RAW_THRESHOLD_MIN = 50;
const int RAW_THRESHOLD_MAX = 870;

const float SETPOINT_X = 0;
const float SETPOINT_Y = 0;

const float POS_TO_METERS = 0.001;
const float g = 9.81;
const float r_arm = 0.015;
const float Lpx = 0.235;
const float Lpy = 0.145;

const float K_x = (10.0 * g * r_arm) / (7.0 * Lpx);
const float K_y = (10.0 * g * r_arm) / (7.0 * Lpy);

const float P_val = 1.8;

const float desired_w_n_sq = P_val * P_val;
const float desired_2zeta_w_n = 2.0 * P_val;

const float k1_x = desired_w_n_sq / K_x;
const float k2_x = desired_2zeta_w_n / K_x;

const float k1_y = desired_w_n_sq / K_y;
const float k2_y = desired_2zeta_w_n / K_y;

float filtX = 0, filtY = 0;
float lastFiltX = 0, lastFiltY = 0;
bool wasTouching = false;
unsigned long lastTime = 0;
unsigned long lastPrintTime = 0;
unsigned long startTime = 0;

void write270Servo(Servo &servo, int angleDegrees) {
  angleDegrees = constrain(angleDegrees, 0, MAX_SERVO_ANGLE);
  int pulseWidth = map(angleDegrees, 0, MAX_SERVO_ANGLE, MIN_PULSE, MAX_PULSE);
  servo.writeMicroseconds(pulseWidth);
}

void setup() {
  Serial.begin(115200);
  servoX.attach(SERVO_X_PIN, MIN_PULSE, MAX_PULSE);
  servoY.attach(SERVO_Y_PIN, MIN_PULSE, MAX_PULSE);

  write270Servo(servoX, SERVO_X_CENTER);
  write270Servo(servoY, SERVO_Y_CENTER);

  Serial.println("time,x,y,xdot,ydot,xdesired,ydesired,ux,uy");

  startTime = millis();
  lastTime = millis();
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt < 0.02) return;
  lastTime = now;

  int rawX = readX();
  int rawY = readY();

  bool isTouching = (rawX > RAW_THRESHOLD_MIN && rawX < RAW_THRESHOLD_MAX &&
                     rawY > RAW_THRESHOLD_MIN && rawY < RAW_THRESHOLD_MAX);

  if (isTouching) {
    float targetX = map(rawX, TOUCH_MIN_X, TOUCH_MAX_X, -100, 100);
    float targetY = map(rawY, TOUCH_MIN_Y, TOUCH_MAX_Y, -100, 100);

    if (!wasTouching) {
      filtX = targetX; filtY = targetY;
      lastFiltX = targetX; lastFiltY = targetY;
    } else {
      filtX = 0.70 * filtX + 0.30 * targetX;
      filtY = 0.70 * filtY + 0.30 * targetY;
    }

    float x_dot = (filtX - lastFiltX) / dt;
    float y_dot = (filtY - lastFiltY) / dt;
    lastFiltX = filtX; lastFiltY = filtY;

    float eX = (filtX - SETPOINT_X) * POS_TO_METERS;
    float eY = (filtY - SETPOINT_Y) * POS_TO_METERS;
    float eDotX = x_dot * POS_TO_METERS;
    float eDotY = y_dot * POS_TO_METERS;

    wasTouching = true;

    float Vx = -k1_x * eX - k2_x * eDotX;
    float Vy = -k1_y * eY - k2_y * eDotY;

    Vx = constrain(Vx, -0.99, 0.99);
    Vy = constrain(Vy, -0.99, 0.99);

    float uX_deg = asin(Vx) * (180.0 / PI);
    float uY_deg = asin(Vy) * (180.0 / PI);

    int angleX = constrain(SERVO_X_CENTER + (DIR_X * uX_deg), MIN_X_ANGLE, MAX_X_ANGLE);
    int angleY = constrain(SERVO_Y_CENTER + (DIR_Y * uY_deg), MIN_Y_ANGLE, MAX_Y_ANGLE);

    write270Servo(servoX, angleX);
    write270Servo(servoY, angleY);

  if (now - lastPrintTime >= 100) {
    lastPrintTime = now;

    Serial.print(filtX, 2);      Serial.print(",");
    Serial.print(filtY, 2);      Serial.print(",");
    Serial.print(x_dot, 2);      Serial.print(",");
    Serial.print(y_dot, 2);      Serial.print(",");
    Serial.print(SETPOINT_X, 2); Serial.print(",");
    Serial.print(SETPOINT_Y, 2); Serial.print(",");
    Serial.print(uX_deg, 2);     Serial.print(",");
    Serial.println(uY_deg, 2);
  }
  } else {

    wasTouching = false;
    write270Servo(servoX, SERVO_X_CENTER);
    write270Servo(servoY, SERVO_Y_CENTER);
  }
}

int readX() {
  pinMode(PIN_Y1, INPUT); pinMode(PIN_Y2, INPUT);
  pinMode(PIN_X1, OUTPUT); digitalWrite(PIN_X1, LOW);
  pinMode(PIN_X2, OUTPUT); digitalWrite(PIN_X2, HIGH);
  delayMicroseconds(100);
  analogRead(PIN_Y1); return analogRead(PIN_Y1);
}

int readY() {
  pinMode(PIN_X1, INPUT); pinMode(PIN_X2, INPUT);
  pinMode(PIN_Y1, OUTPUT); digitalWrite(PIN_Y1, LOW);
  pinMode(PIN_Y2, OUTPUT); digitalWrite(PIN_Y2, HIGH);
  delayMicroseconds(100);
  analogRead(PIN_X1); return analogRead(PIN_X1);
}
