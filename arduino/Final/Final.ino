#include <Servo.h>
#include <math.h>

const int PIN_Y1 = A3; const int PIN_Y2 = A1;
const int PIN_X1 = A0; const int PIN_X2 = A2;
const int SERVO_X_PIN = 4; const int SERVO_Y_PIN = 5;

Servo servoX; Servo servoY;
int DIR_X = -1; int DIR_Y = -1;

const int MIN_PULSE = 500; const int MAX_PULSE = 2500;
const int MAX_SERVO_ANGLE = 270;
const int SERVO_X_CENTER = 168; const int SERVO_Y_CENTER = 120;
const int MIN_X_ANGLE = 70; const int MAX_X_ANGLE = 200;
const int MIN_Y_ANGLE = 70; const int MAX_Y_ANGLE = 200;

const float POS_TO_METERS = 0.001;
const float g = 9.81;
const float r_arm = 0.015;
const float Lpx = 0.235; const float Lpy = 0.145;
const float K_x = (10.0 * g * r_arm) / (7.0 * Lpx);
const float K_y = (10.0 * g * r_arm) / (7.0 * Lpy);

float Kp = 1.5; float Ki = 0.1; float Kd = 0.5;
float intX = 0; float intY = 0;

const float P_val = 2.0;
const float k1_x = (P_val * P_val) / K_x;
const float k2_x = (2.0 * P_val) / K_x;
const float k1_y = (P_val * P_val) / K_y;
const float k2_y = (2.0 * P_val) / K_y;

float lambda = 3.0; float rho = 0.15; float gamma_val = 10.0;
float zX = 0; float zY = 0;

float filtX = 0, filtY = 0;
float lastFiltX = 0, lastFiltY = 0;
bool wasTouching = false;
unsigned long lastTime = 0;

float w_pid = 0.0;
float w_smc = 0.0;
float w_ismc = 1.0;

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
  lastTime = millis();
}

void loop() {

  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    int firstComma = data.indexOf(',');
    int secondComma = data.indexOf(',', firstComma + 1);

    if (firstComma > 0 && secondComma > 0) {
      w_pid = data.substring(0, firstComma).toFloat();
      w_smc = data.substring(firstComma + 1, secondComma).toFloat();
      w_ismc = data.substring(secondComma + 1).toFloat();
    }
  }

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt < 0.02) return;
  lastTime = now;

  int rawX = readX(); int rawY = readY();
  bool isTouching = (rawX > 50 && rawX < 870 && rawY > 50 && rawY < 870);

  if (isTouching) {
    float targetX = map(rawX, 50, 870, -100, 100);
    float targetY = map(rawY, 120, 830, -100, 100);

    if (!wasTouching) {
      filtX = targetX; filtY = targetY;
      lastFiltX = targetX; lastFiltY = targetY;
      intX = 0; intY = 0;
    } else {
      filtX = 0.70 * filtX + 0.30 * targetX;
      filtY = 0.70 * filtY + 0.30 * targetY;
    }

    float x_dot = (filtX - lastFiltX) / dt;
    float y_dot = (filtY - lastFiltY) / dt;
    lastFiltX = filtX; lastFiltY = filtY;

    Serial.print("STATE:");
    Serial.print(filtX); Serial.print(",");
    Serial.print(filtY); Serial.print(",");
    Serial.print(x_dot); Serial.print(",");
    Serial.println(y_dot);

    float eX = (filtX - 0) * POS_TO_METERS;
    float eY = (filtY - 0) * POS_TO_METERS;
    float eDotX = x_dot * POS_TO_METERS;
    float eDotY = y_dot * POS_TO_METERS;

    intX += eX * dt; intY += eY * dt;
    float uX_PID = -(Kp * eX + Ki * intX + Kd * eDotX);
    float uY_PID = -(Kp * eY + Ki * intY + Kd * eDotY);

    float V0_X = -k1_x * eX - k2_x * eDotX;
    float V0_Y = -k1_y * eY - k2_y * eDotY;

    float sX_SMC = eDotX + lambda * eX;
    float sY_SMC = eDotY + lambda * eY;
    float uX_SMC = V0_X - rho * tanh(gamma_val * sX_SMC);
    float uY_SMC = V0_Y - rho * tanh(gamma_val * sY_SMC);

    if (!wasTouching) {
      zX = eDotX + lambda * eX;
      zY = eDotY + lambda * eY;
      wasTouching = true;
    } else {
      if (abs(V0_X) < 0.95) zX += (lambda * eDotX - k1_x * K_x * eX - k2_x * K_x * eDotX) * dt;
      if (abs(V0_Y) < 0.95) zY += (lambda * eDotY - k1_y * K_y * eY - k2_y * K_y * eDotY) * dt;
    }
    float sX_ISMC = (eDotX + lambda * eX) - zX;
    float sY_ISMC = (eDotY + lambda * eY) - zY;
    float uX_ISMC = V0_X - rho * tanh(gamma_val * sX_ISMC);
    float uY_ISMC = V0_Y - rho * tanh(gamma_val * sY_ISMC);

    float Vx = (w_pid * uX_PID) + (w_smc * uX_SMC) + (w_ismc * uX_ISMC);
    float Vy = (w_pid * uY_PID) + (w_smc * uY_SMC) + (w_ismc * uY_ISMC);

    Vx = constrain(Vx, -0.99, 0.99);
    Vy = constrain(Vy, -0.99, 0.99);

    float uX_deg = asin(Vx) * (180.0 / PI);
    float uY_deg = asin(Vy) * (180.0 / PI);

    write270Servo(servoX, SERVO_X_CENTER + (DIR_X * uX_deg));
    write270Servo(servoY, SERVO_Y_CENTER + (DIR_Y * uY_deg));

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
  return analogRead(PIN_Y1);
}

int readY() {
  pinMode(PIN_X1, INPUT); pinMode(PIN_X2, INPUT);
  pinMode(PIN_Y1, OUTPUT); digitalWrite(PIN_Y1, LOW);
  pinMode(PIN_Y2, OUTPUT); digitalWrite(PIN_Y2, HIGH);
  delayMicroseconds(100);
  return analogRead(PIN_X1);
}
