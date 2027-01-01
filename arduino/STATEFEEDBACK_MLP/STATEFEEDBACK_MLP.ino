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

const float PLATE_MIN_X = -100.0;
const float PLATE_MAX_X =  100.0;

const float PLATE_MIN_Y = -62.0;
const float PLATE_MAX_Y =  62.0;

const float scale_means[4] = {
  -29.570677540777915,
   26.107060644081972,
   5.618275198661648,
  -0.0035759096612296205
};

const float scale_stds[4] = {
  31.968467715698587,
  22.88119770738746,
  179.26997510465085,
  33.5609531307177
};

const float W1[4][16] = {

  {
     0.026885713,
     0.7476768,
    -0.19523188,
     0.1082137,
    -0.093719006,
     0.337871,
    -0.04368557,
    -0.10563305,
     0.14226054,
    -0.01038889,
     0.042757962,
     0.1261423,
    -0.47174138,
     0.1099175,
    -0.093447834,
    -0.1911878
  },

  {
     0.13741642,
    -0.031093752,
     0.04557444,
    -0.005213647,
    -0.006004922,
     0.09007356,
    -0.23963812,
    -0.004896828,
     0.0076544816,
    -0.045935117,
    -0.37119234,
     0.17707588,
     0.24400684,
     0.018874777,
     0.0020852701,
    -0.19995748
  },

  {
     0.40334058,
    -0.059376974,
    -0.1804442,
     0.87909883,
    -0.79288155,
    -0.14082804,
    -0.27966675,
    -0.8379541,
     0.9360754,
    -0.19502592,
    -0.050325673,
     0.04466182,
    -0.030724194,
     0.738015,
    -0.7576073,
     0.020340085
  },

  {
     0.23813803,
     0.2548116,
     0.17333208,
    -0.024974916,
     0.008701317,
     0.2738846,
    -0.5766623,
     0.012831712,
    -0.00663465,
     0.1293548,
    -0.33701763,
     0.09000222,
     0.1333116,
    -0.005812835,
    -0.09407536,
    -0.25701913
  }
};

const float b1[16] = {
  1.471349,
  1.663214,
  1.2912644,
  1.3352553,
  1.3354784,
  1.9321581,
  1.9663107,
  1.404779,
  1.4282289,
  1.2869413,
  1.774081,
  1.4204282,
  2.209791,
  1.2250255,
  1.3246862,
  1.4595748
};

const float W2[16][16] = {

  {
    -0.72302437, -0.37447175, -0.08464504, -0.5401141,
    -0.12603018,  0.87916154, -0.46346974, -2.479384,
     0.7207299,  -0.29970804,  9.106993e-05, 0.44626048,
    -0.003770116, -0.19930464, 0.32764968, -0.43357807
  },

  {
     0.5404678,  0.16593058,  0.23128554,  0.42363057,
     0.30519912,  0.78151995,  0.4465428, -0.6559561,
     0.8025729, -0.047090482, -0.044401463, 0.8777213,
     0.42755067, -0.032500423, 0.33948424, 0.16135949
  },

  {
    -0.053503305, -0.6388976, 0.4957829, 0.056651358,
    -0.030761022, 0.4280572, 0.65613765, 0.56800187,
    -0.026182568, 0.23871471, 0.37533948, 0.52940214,
     0.44113052, 0.23112553, 0.0924524, 0.59550285
  },

  {
    -1.314359, -0.7493041, -1.3682258, -1.5886016,
    -0.33882603, 0.2538654, -0.52201986, -1.401256,
     0.29881787, -0.54879504, -0.87528324, 0.42604178,
    -1.0774617, -0.6086877, 0.7271279, -1.0852079
  },

  {
     0.33793518, 0.20557179, 0.45765615, 0.4291218,
    -0.4880776, -2.018345, 0.35788843, 1.2876537,
    -1.9025313, -0.096493356, -0.08120607, -1.9205066,
     0.490947, 0.53008324, -1.0742296, 0.49026
  },

  {
     0.2638678, -0.24906221, 0.53999656, 0.0104660075,
    -0.0640289, 0.82901716, 0.2985347, -0.18192859,
     0.5783765, 0.67237693, 0.91803616, 0.95857763,
     0.45708242, 0.6590599, 0.34999728, 0.8775873
  },

  {
     0.47430694, 1.2125162, 0.69672114, 0.2188745,
     0.25583926, 0.45891547, 0.6867635, -0.24212237,
     0.9914782, 0.3421013, 0.70275974, 0.35194868,
     0.6872617, 0.42010882, 1.0431633, 0.20438519
  },

  {
     0.40713742, 0.80821097, -0.1999989, 0.25056472,
    -0.34693128, -1.603422, 0.0932454, 1.0138124,
    -1.6887969, -0.18299222, 0.4240361, -0.96890026,
     0.16747937, -0.1425624, -1.1404543, -0.23640406
  },

  {
    -0.6385723, 0.87244385, -0.51684594, -0.3391012,
    -0.25182322, 0.72716326, -0.48287657, -2.3588614,
     0.51427513, -1.2419829, -0.9296303, 0.185254,
    -0.95971715, -0.60078007, 0.3981503, -0.8871809
  },

  {
     0.45679227, -0.23134395, 0.6271728, 0.5547374,
    -0.09946706, 0.6735832, 0.23270802, 0.83478016,
     0.14468792, 0.86182904, 0.5827847, 0.35443923,
     0.14612426, 0.72991085, 0.3295038, 0.05720934
  },

  {
     0.4141419, 1.8633235, 0.8380289, 1.0754622,
    -0.17323184, 0.09458202, 0.16813466, -0.96232456,
     0.7272771, 0.8617313, 0.6540641, 0.5659156,
     0.89085263, 0.5468279, 0.74782294, 0.8476923
  },

  {
     0.3780276, -0.09065726, 0.69835496, 0.85436875,
    -0.17598592, 0.4143729, 0.45276454, -0.44761115,
     0.5466937, 0.9617482, 0.43204972, 0.37159535,
     0.35064894, 0.7273266, 0.56524175, 0.6901573
  },

  {
     1.3062202, 0.049416777, 1.048629, 0.7669913,
     0.17116284, 1.1472421, 0.888084, -0.96815175,
     1.1163284, 0.8186916, 0.79659516, 1.0746485,
     1.1789517, 0.7133975, 0.86025053, 0.90738344
  },

  {
    -0.13049284, 0.82626766, -1.1752445, -0.40656155,
    -0.06289649, 0.3452734, -1.0214429, -3.7973697,
     0.64066654, -0.6406733, -0.9059645, 0.7020013,
    -0.83409566, -1.1397301, 0.8192552, -0.7218902
  },

  {
     0.53729755, 0.79606575, 0.10293819, 0.5867991,
     0.050732214, -0.83169454, 0.07373979, 1.2062697,
    -1.0417798, 0.063141406, -0.2595571, -1.1881399,
     0.32500035, 0.07615978, -1.0481783, -0.21606955
  },

  {
    -0.022878787, 0.6491512, -0.29943484, 0.110529386,
    -0.30534244, 0.766291, -0.2401859, -1.1262938,
     0.6542153, -0.379717, -0.33597893, 0.4437313,
    -0.3583572, -0.18892644, 0.73622036, 0.28618756
  }
};

const float b2[16] = {
  0.9685916,
  0.7970512,
  0.80932784,
  1.1011136,
 -0.093765534,
  1.0543028,
  0.8446506,
 -0.105723314,
  0.87812215,
  0.79607195,
  1.1059321,
  0.8707966,
  0.8291884,
  0.9246549,
  0.9594332,
  0.9412651
};

const float W3[16][2] = {

  { 1.1055404,   0.9655673 },
  { 0.0038344008, 1.9323851 },
  { 1.1714243,  -0.29817548 },
  { 0.48960143,   1.0598347 },
  { 0.24854074,   0.15432356 },
  {-1.0042223,   -0.72231525 },
  { 1.0233318,   -1.1731493 },
  {-2.5251758,   -0.79997855 },
  {-1.5244715,   -0.016874313 },
  { 0.9581378,   -0.97126305 },
  { 0.76090974,  -0.7196261 },
  {-1.3342842,   -0.6556381 },
  { 1.1330211,   -0.19328056 },
  { 0.7812127,   -0.9968129 },
  {-1.1971731,    0.25149298 },
  { 1.2540816,   -0.66898733 }
};

const float b3[2] = {
  -0.39435983,
  -0.41161174
};

float filtX = 0;
float filtY = 0;

float lastFiltX = 0;
float lastFiltY = 0;

float filt_x_dot = 0;
float filt_y_dot = 0;

bool wasTouching = false;

unsigned long lastTime = 0;

float mapFloat(
  float x,
  float in_min,
  float in_max,
  float out_min,
  float out_max
) {

  return (x - in_min) *
         (out_max - out_min) /
         (in_max - in_min) +
         out_min;
}

void write270Servo(
  Servo &servo,
  int angleDegrees
) {

  angleDegrees =
      constrain(
        angleDegrees,
        0,
        MAX_SERVO_ANGLE
      );

  int pulseWidth =
      map(
        angleDegrees,
        0,
        MAX_SERVO_ANGLE,
        MIN_PULSE,
        MAX_PULSE
      );

  servo.writeMicroseconds(
      pulseWidth
  );
}

void computeMLP(
  float x,
  float y,
  float x_dot,
  float y_dot,
  float &outX_deg,
  float &outY_deg
) {

  float input[4];

  input[0] =
      (x - scale_means[0]) /
      scale_stds[0];

  input[1] =
      (y - scale_means[1]) /
      scale_stds[1];

  input[2] =
      (x_dot - scale_means[2]) /
      scale_stds[2];

  input[3] =
      (y_dot - scale_means[3]) /
      scale_stds[3];

  float hidden1[16] = {0};

  for (int j = 0; j < 16; j++) {

    for (int i = 0; i < 4; i++) {

      hidden1[j] +=
          input[i] * W1[i][j];
    }

    hidden1[j] += b1[j];

    if (hidden1[j] < 0) {

      hidden1[j] = 0;
    }
  }

  float hidden2[16] = {0};

  for (int j = 0; j < 16; j++) {

    for (int i = 0; i < 16; i++) {

      hidden2[j] +=
          hidden1[i] * W2[i][j];
    }

    hidden2[j] += b2[j];

    if (hidden2[j] < 0) {

      hidden2[j] = 0;
    }
  }

  float output[2] = {0};

  for (int j = 0; j < 2; j++) {

    for (int i = 0; i < 16; i++) {

      output[j] +=
          hidden2[i] * W3[i][j];
    }

    output[j] += b3[j];
  }

  outX_deg = output[0];
  outY_deg = output[1];
}

void setup() {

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

  lastTime = millis();

}

void loop() {

  unsigned long now = millis();

  float dt =
      (now - lastTime) / 1000.0;

  if (dt < 0.02) {

    return;
  }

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

  if (isTouching) {

    float targetX =
        mapFloat(
          rawX,
          TOUCH_MIN_X,
          TOUCH_MAX_X,
          PLATE_MIN_X,
          PLATE_MAX_X
        );

    float targetY =
        mapFloat(
          rawY,
          TOUCH_MIN_Y,
          TOUCH_MAX_Y,
          PLATE_MIN_Y,
          PLATE_MAX_Y
        );

    if (!wasTouching) {

      filtX = targetX;
      filtY = targetY;

      lastFiltX = targetX;
      lastFiltY = targetY;

      filt_x_dot = 0;
      filt_y_dot = 0;

    }

    else {

      filtX =
          0.70 * filtX +
          0.30 * targetX;

      filtY =
          0.70 * filtY +
          0.30 * targetY;
    }

    float raw_x_dot =
        (filtX - lastFiltX) /
        dt;

    float raw_y_dot =
        (filtY - lastFiltY) /
        dt;

    filt_x_dot =
        0.60 * filt_x_dot +
        0.40 * raw_x_dot;

    filt_y_dot =
        0.60 * filt_y_dot +
        0.40 * raw_y_dot;

    lastFiltX = filtX;
    lastFiltY = filtY;

    if (
      abs(filtX) < 2.0 &&
      abs(filtY) < 2.0
    ) {

      filt_x_dot = 0;
      filt_y_dot = 0;
    }

    wasTouching = true;

    float uX_deg = 0;
    float uY_deg = 0;

    computeMLP(
      filtX,
      filtY,
      filt_x_dot,
      filt_y_dot,
      uX_deg,
      uY_deg
    );

    if (
      isnan(uX_deg) ||
      isnan(uY_deg) ||
      isinf(uX_deg) ||
      isinf(uY_deg)
    ) {

      uX_deg = 0;
      uY_deg = 0;
    }

    Serial.print(filtX, 2);
    Serial.print(",");
    Serial.print(filtY, 2);
    Serial.print(",");
    Serial.print(uX_deg, 2);
    Serial.print(",");
    Serial.println(uY_deg, 2);

    int angleX =
        constrain(
          SERVO_X_CENTER +
          (DIR_X * uX_deg),
          MIN_X_ANGLE,
          MAX_X_ANGLE
        );

    int angleY =
        constrain(
          SERVO_Y_CENTER +
          (DIR_Y * uY_deg),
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

  }

  else {

    wasTouching = false;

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

int readX() {

  pinMode(
    PIN_Y1,
    INPUT
  );

  pinMode(
    PIN_Y2,
    INPUT
  );

  pinMode(
    PIN_X1,
    OUTPUT
  );

  digitalWrite(
    PIN_X1,
    LOW
  );

  pinMode(
    PIN_X2,
    OUTPUT
  );

  digitalWrite(
    PIN_X2,
    HIGH
  );

  delayMicroseconds(100);

  analogRead(PIN_Y1);

  return analogRead(
    PIN_Y1
  );
}

int readY() {

  pinMode(
    PIN_X1,
    INPUT
  );

  pinMode(
    PIN_X2,
    INPUT
  );

  pinMode(
    PIN_Y1,
    OUTPUT
  );

  digitalWrite(
    PIN_Y1,
    LOW
  );

  pinMode(
    PIN_Y2,
    OUTPUT
  );

  digitalWrite(
    PIN_Y2,
    HIGH
  );

  delayMicroseconds(100);

  analogRead(PIN_X1);

  return analogRead(
    PIN_X1
  );
}
