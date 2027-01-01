#include <Servo.h>

const char* CONTROLLER_NAME = "PID";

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

float Kp = 0.3;
float Ki = 0.4;
float Kd = 0.2;

float errX = 0;
float lastErrX = 0;
float integralX = 0;

float errY = 0;
float lastErrY = 0;
float integralY = 0;

float filtX = 0;
float filtY = 0;

float lastFiltX = 0;
float lastFiltY = 0;

bool wasTouching = false;

unsigned long lastTime = 0;
unsigned long lastPrintTime = 0;

bool collectingData = false;

unsigned long trialStartTime = 0;
unsigned long trialEndTime = 0;

unsigned long sampleCount = 0;

float sumSquaredError = 0;

float maximumError = 0;

const float SETTLING_TOLERANCE = 5.0;
const unsigned long SETTLING_HOLD_TIME = 1000;

bool settlingReached = false;
unsigned long settlingStartTime = 0;
float trialSettlingTime = -1;

float controlEffort = 0;

float actuatorMovement = 0;

float previousOutX = 0;
float previousOutY = 0;

unsigned long totalTrials = 0;

float totalRMSE = 0;
float totalMaximumError = 0;
float totalSettlingTime = 0;
float totalControlEffort = 0;
float totalActuatorMovement = 0;

unsigned long validSettlingTrials = 0;

void write270Servo(Servo &servo, int angleDegrees)
{
  angleDegrees = constrain(
    angleDegrees,
    0,
    MAX_SERVO_ANGLE
  );

  int pulseWidth = map(
    angleDegrees,
    0,
    MAX_SERVO_ANGLE,
    MIN_PULSE,
    MAX_PULSE
  );

  servo.writeMicroseconds(pulseWidth);
}

void resetTrialData()
{
  sampleCount = 0;

  sumSquaredError = 0;

  maximumError = 0;

  settlingReached = false;
  settlingStartTime = 0;
  trialSettlingTime = -1;

  controlEffort = 0;

  actuatorMovement = 0;

  previousOutX = 0;
  previousOutY = 0;
}

void startTrial()
{
  resetTrialData();

  collectingData = true;

  trialStartTime = millis();

  Serial.println();
  Serial.println("======================================");
  Serial.println("TRIAL STARTED");
  Serial.println("Touching = TRUE");
  Serial.println("======================================");
}

void finishTrial()
{
  if (!collectingData)
    return;

  if (sampleCount == 0)
  {
    collectingData = false;
    return;
  }

  trialEndTime = millis();

  float trialRMSE =
    sqrt(
      sumSquaredError /
      sampleCount
    );

  totalTrials++;

  totalRMSE += trialRMSE;

  totalMaximumError +=
    maximumError;

  totalControlEffort +=
    controlEffort;

  totalActuatorMovement +=
    actuatorMovement;

  if (trialSettlingTime >= 0)
  {
    totalSettlingTime +=
      trialSettlingTime;

    validSettlingTrials++;
  }

  Serial.println();
  Serial.println("--------------------------------------");
  Serial.print("TRIAL ");
  Serial.print(totalTrials);
  Serial.println(" FINISHED");
  Serial.println("--------------------------------------");

  Serial.print("Samples: ");
  Serial.println(sampleCount);

  Serial.print("Duration: ");
  Serial.print(
    trialEndTime - trialStartTime
  );
  Serial.println(" ms");

  Serial.print("RMSE: ");
  Serial.println(
    trialRMSE,
    4
  );

  Serial.print("Maximum Error: ");
  Serial.println(
    maximumError,
    4
  );

  Serial.print("Settling Time: ");

  if (trialSettlingTime >= 0)
  {
    Serial.print(
      trialSettlingTime,
      2
    );

    Serial.println(" ms");
  }
  else
  {
    Serial.println("NOT REACHED");
  }

  Serial.print("Control Effort: ");
  Serial.println(
    controlEffort,
    4
  );

  Serial.print("Actuator Movement: ");
  Serial.println(
    actuatorMovement,
    4
  );

  Serial.println("--------------------------------------");

  collectingData = false;
}

void printOverallMean()
{
  if (totalTrials == 0)
  {
    Serial.println("No completed trials.");
    return;
  }

  float meanRMSE =
    totalRMSE /
    totalTrials;

  float meanMaximumError =
    totalMaximumError /
    totalTrials;

  float meanControlEffort =
    totalControlEffort /
    totalTrials;

  float meanActuatorMovement =
    totalActuatorMovement /
    totalTrials;

  float meanSettlingTime = -1;

  if (validSettlingTrials > 0)
  {
    meanSettlingTime =
      totalSettlingTime /
      validSettlingTrials;
  }

  Serial.println();
  Serial.println();
  Serial.println("############################################");
  Serial.println("          OVERALL EXPERIMENT RESULT");
  Serial.println("############################################");

  Serial.print("Controller: ");
  Serial.println(CONTROLLER_NAME);

  Serial.print("Completed Trials: ");
  Serial.println(totalTrials);

  Serial.println();

  Serial.println("MEAN PERFORMANCE");
  Serial.println("--------------------------------------------");

  Serial.print("Mean RMSE: ");
  Serial.println(
    meanRMSE,
    4
  );

  Serial.print("Mean Maximum Error: ");
  Serial.println(
    meanMaximumError,
    4
  );

  Serial.print("Mean Settling Time: ");

  if (meanSettlingTime >= 0)
  {
    Serial.print(
      meanSettlingTime,
      2
    );

    Serial.println(" ms");
  }
  else
  {
    Serial.println("NOT REACHED");
  }

  Serial.print("Mean Control Effort: ");
  Serial.println(
    meanControlEffort,
    4
  );

  Serial.print("Mean Actuator Movement: ");
  Serial.println(
    meanActuatorMovement,
    4
  );

  Serial.println("--------------------------------------------");

  Serial.println();
  Serial.println("FINAL_RESULT_CSV");

  Serial.println(
    "Controller,"
    "Trials,"
    "Mean_RMSE,"
    "Mean_MaxError,"
    "Mean_SettlingTime,"
    "Mean_ControlEffort,"
    "Mean_ActuatorMovement"
  );

  Serial.print(CONTROLLER_NAME);
  Serial.print(",");

  Serial.print(totalTrials);
  Serial.print(",");

  Serial.print(meanRMSE, 6);
  Serial.print(",");

  Serial.print(meanMaximumError, 6);
  Serial.print(",");

  Serial.print(meanSettlingTime, 6);
  Serial.print(",");

  Serial.print(meanControlEffort, 6);
  Serial.print(",");

  Serial.println(
    meanActuatorMovement,
    6
  );

  Serial.println();
  Serial.println("############################################");
}

void setup()
{
  Serial.begin(115200);

  servoX.attach(
    SERVO_X_PIN,
    MIN_PULSE,
    MAX_PULSE
  );

  servoY.attach(
    SERVO_Y_PIN,
    MIN_PULSE,
    MAX_PULSE
  );

  write270Servo(
    servoX,
    SERVO_X_CENTER
  );

  write270Servo(
    servoY,
    SERVO_Y_CENTER
  );

  Serial.println();
  Serial.println("======================================");
  Serial.println("BALL-AND-PLATE EVALUATION");
  Serial.print("Controller: ");
  Serial.println(CONTROLLER_NAME);
  Serial.println();
  Serial.println("Touching TRUE  -> START TRIAL");
  Serial.println("Touching FALSE -> END TRIAL");
  Serial.println();
  Serial.println("Number of trials is NOT predefined.");
  Serial.println("======================================");

  lastTime = millis();
}

void loop()
{
  unsigned long now = millis();

  float dt =
    (now - lastTime) / 1000.0;

  if (dt < 0.02)
    return;

  lastTime = now;

  int rawX = readX();
  int rawY = readY();

  bool isTouching =
    (
      rawX > RAW_THRESHOLD_MIN &&
      rawX < RAW_THRESHOLD_MAX &&
      rawY > RAW_THRESHOLD_MIN &&
      rawY < RAW_THRESHOLD_MAX
    );

  if (isTouching)
  {

    if (!wasTouching)
    {
      startTrial();

      float initialX =
        map(
          rawX,
          TOUCH_MIN_X,
          TOUCH_MAX_X,
          -100,
          100
        );

      float initialY =
        map(
          rawY,
          TOUCH_MIN_Y,
          TOUCH_MAX_Y,
          -100,
          100
        );

      filtX = initialX;
      filtY = initialY;

      lastFiltX = initialX;
      lastFiltY = initialY;

      lastErrX = 0;
      lastErrY = 0;

      integralX = 0;
      integralY = 0;
    }

    float targetX =
      map(
        rawX,
        TOUCH_MIN_X,
        TOUCH_MAX_X,
        -100,
        100
      );

    float targetY =
      map(
        rawY,
        TOUCH_MIN_Y,
        TOUCH_MAX_Y,
        -100,
        100
      );

    filtX =
      0.70 * filtX +
      0.30 * targetX;

    filtY =
      0.70 * filtY +
      0.30 * targetY;

    float x_dot =
      (filtX - lastFiltX) / dt;

    float y_dot =
      (filtY - lastFiltY) / dt;

    lastFiltX = filtX;
    lastFiltY = filtY;

    errX =
      SETPOINT_X - filtX;

    integralX =
      constrain(
        integralX + errX * dt,
        -30,
        30
      );

    float derivativeX =
      wasTouching ?
      (errX - lastErrX) / dt :
      0;

    float outX =
      Kp * errX +
      Ki * integralX +
      Kd * derivativeX;

    lastErrX = errX;

    errY =
      SETPOINT_Y - filtY;

    integralY =
      constrain(
        integralY + errY * dt,
        -30,
        30
      );

    float derivativeY =
      wasTouching ?
      (errY - lastErrY) / dt :
      0;

    float outY =
      Kp * errY +
      Ki * integralY +
      Kd * derivativeY;

    lastErrY = errY;

    wasTouching = true;

    int angleX =
      constrain(
        SERVO_X_CENTER +
        DIR_X * outX,
        MIN_X_ANGLE,
        MAX_X_ANGLE
      );

    int angleY =
      constrain(
        SERVO_Y_CENTER +
        DIR_Y * outY,
        MIN_Y_ANGLE,
        MAX_Y_ANGLE
      );

    write270Servo(
      servoX,
      angleX
    );

    write270Servo(
      servoY,
      angleY
    );

    if (collectingData)
    {

      float positionError =
        sqrt(
          errX * errX +
          errY * errY
        );

      sumSquaredError +=
        positionError * positionError;

      sampleCount++;

      if (positionError > maximumError)
      {
        maximumError =
          positionError;
      }

      controlEffort +=
        (
          outX * outX +
          outY * outY
        ) * dt;

      actuatorMovement +=
        abs(outX - previousOutX) +
        abs(outY - previousOutY);

      previousOutX = outX;
      previousOutY = outY;

      if (positionError <= SETTLING_TOLERANCE)
      {
        if (
          !settlingReached &&
          settlingStartTime == 0
        )
        {
          settlingStartTime = now;
        }

        if (
          !settlingReached &&
          now - settlingStartTime >=
          SETTLING_HOLD_TIME
        )
        {
          settlingReached = true;

          trialSettlingTime =
            settlingStartTime -
            trialStartTime;
        }
      }
      else
      {
        if (!settlingReached)
        {
          settlingStartTime = 0;
        }
      }
    }

    if (now - lastPrintTime >= 100)
    {
      lastPrintTime = now;

      Serial.print(filtX);
      Serial.print(",");

      Serial.print(filtY);
      Serial.print(",");

      Serial.print(x_dot);
      Serial.print(",");

      Serial.print(y_dot);
      Serial.print(",");

      Serial.print(SETPOINT_X);
      Serial.print(",");

      Serial.print(SETPOINT_Y);
      Serial.print(",");

      Serial.print(outX);
      Serial.print(",");

      Serial.println(outY);
    }
  }

  else
  {

    if (wasTouching)
    {
      finishTrial();
    }

    wasTouching = false;

    integralX = 0;
    integralY = 0;

    lastErrX = 0;
    lastErrY = 0;

    write270Servo(
      servoX,
      SERVO_X_CENTER
    );

    write270Servo(
      servoY,
      SERVO_Y_CENTER
    );
  }
}

int readX()
{
  pinMode(PIN_Y1, INPUT);
  pinMode(PIN_Y2, INPUT);

  pinMode(PIN_X1, OUTPUT);
  digitalWrite(PIN_X1, LOW);

  pinMode(PIN_X2, OUTPUT);
  digitalWrite(PIN_X2, HIGH);

  delayMicroseconds(100);

  analogRead(PIN_Y1);

  return analogRead(PIN_Y1);
}

int readY()
{
  pinMode(PIN_X1, INPUT);
  pinMode(PIN_X2, INPUT);

  pinMode(PIN_Y1, OUTPUT);
  digitalWrite(PIN_Y1, LOW);

  pinMode(PIN_Y2, OUTPUT);
  digitalWrite(PIN_Y2, HIGH);

  delayMicroseconds(100);

  analogRead(PIN_X1);

  return analogRead(PIN_X1);
}
