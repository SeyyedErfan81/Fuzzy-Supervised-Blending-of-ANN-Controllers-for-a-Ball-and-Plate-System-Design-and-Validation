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
const float PLATE_MAX_X = 100.0;

const float PLATE_MIN_Y = -62.0;
const float PLATE_MAX_Y = 62.0;

const float scale_means[4] = {
  -21.09288869537682,
   9.610144078530716,
   4.124749841671944,
  -0.49942131095630143
};

const float scale_stds[4] = {
  30.098177335742104,
  15.761198202318933,
  184.76413310959586,
  51.18532013816497
};

const float W1[4][16] = {
  {
    -0.21584809,  0.40064567, -0.20252131,  0.5108221,
    -0.57040936, -0.28347942, -1.3467618,  0.17642312,
     0.63343984, -0.58271176, -0.6607731, -0.09362186,
    -0.07232779,  0.19265221,  0.7173545,  0.056016777
  },
  {
     0.11360681,  0.18736555,  0.3138797, -0.59499466,
     0.6932492,   0.15633968, -0.44547933, -0.089878865,
     0.10815096, -0.25366324, -0.2905482,  0.0040993714,
    -0.019545648, 0.22146428,  0.30910945,  0.024261897
  },
  {
    -1.1249719,  1.2650646, -0.31273946,  0.82316506,
    -0.90615106, -1.0555918, -0.7458455,  1.4128824,
    -0.66941565, -1.2489489, -1.3091378,  0.94286937,
    -1.153497,    0.09853745, 1.4379177, -1.0426168
  },
  {
     0.79205406,  0.748404,   0.08902263, -0.80771047,
     0.990121,    0.6457928,  0.25472438, -0.7414915,
    -0.43156868, -0.63776857, -0.19200838,  0.4594681,
    -0.61971253,  0.08986912, 0.2900933,  0.29090768
  }
};

const float b1[16] = {
   0.020348588,
  -0.29483503,
   1.6672363,
   0.17630303,
  -0.23736556,
   0.38198486,
   0.38947606,
  -0.24304895,
   0.91056544,
   0.25507894,
   0.30680034,
   0.22585468,
  -0.1280519,
   1.1626598,
  -0.28997567,
   0.0532735
};

const float W2[16][16] = {
  {
    -0.141875, 0.9916704, -0.04163312, 0.26919287,
    -0.16562234, 0.32523596, -0.2724503, -0.10763878,
    -0.52692133, 0.5226653, 0.49723202, 0.3099808,
    -0.23750503, -0.20114145, 0.7623013, 0.22736372
  },
  {
     0.037069906, 0.42300293, 0.24181697, 0.672029,
     0.9651268, 0.46463925, -0.1548142, 0.6676697,
     0.32847667, -0.54306495, 0.15686993, 0.9107591,
     0.42092794, 0.48703867, 0.42763576, 0.74434966
  },
  {
    -0.4739177, 0.8366287, 0.47995043, 0.45192024,
    -0.18599096, 0.15667287, -0.33938664, -0.03175592,
    -0.030666336, 0.5739305, 1.2793238, 0.09789758,
     0.116652034, -0.016052516, 0.6151114, 0.35483417
  },
  {
    -0.37161693, -0.041309398, 0.34651962, 0.58045983,
     0.23980577, 0.14569016, 1.3617913, 0.80915016,
     1.2307321, 1.3106825, 0.0080361795, -0.07592027,
     0.5115097, 0.9320498, 0.6871333, 0.04096255
  },
  {
    -0.42050335, 0.9833751, 0.3222271, 0.31903708,
     0.42360762, 0.56098664, -0.25869292, 0.24960384,
    -0.29321697, 0.3700173, 0.8950545, 0.66783804,
     0.045445133, -0.3183161, 0.61946917, 0.37628037
  },
  {
     0.26321006, 0.90070814, -0.08703527, 0.5387927,
     0.38234743, 0.15578642, 0.27378654, 0.6176506,
     0.30759034, 0.35018587, 0.53738993, 0.12324303,
    -0.2546375, 0.4398861, 1.1486436, -0.37682667
  },
  {
     0.15786313, 1.1040561, 0.89625585, 0.41046023,
     0.31262848, 0.7307306, 0.39551017, 0.3454153,
     0.774923, 0.62201875, 0.7413058, -0.13053553,
     0.035722274, 0.7628052, 0.7958007, 0.32768768
  },
  {
     0.13919564, -0.28036335, 0.9092752, 0.45580328,
     0.72071105, 0.7360405, 0.9151957, 0.89026666,
     1.2695735, 0.77529085, -0.55282706, 0.07461405,
     1.0056757, 0.49654773, -0.13666432, 0.35685983
  },
  {
     0.0071823415, 0.28852755, 0.66264486, 0.5963897,
     0.47710904, 0.43969378, 0.47345322, 0.51052296,
     0.20655145, 1.2008817, 0.51582205, 0.31037667,
     0.4620697, 0.44178814, 0.9447227, 0.17329802
  },
  {
    -0.15572889, 1.2444426, 0.0115263965, -0.32955763,
     0.27567932, -0.36998874, 1.1118066, -0.046327446,
     0.95379835, 0.79156804, 0.94905466, 0.13364328,
     0.9485685, 0.075767964, 1.2867095, -0.2618699
  },
  {
    -0.258314, 1.1176333, -0.42915013, -0.27175546,
    -0.23941806, -0.395184, 0.21783082, -0.30625796,
     0.17629142, 0.79411757, 1.1633809, -0.4236432,
     0.4650337, -0.24888703, 1.3571008, -0.10379938
  },
  {
    -0.21279146, 0.08419974, 0.87179995, 0.6460095,
     0.95608735, 0.6541623, 0.7643727, 0.8842924,
     0.81648666, 0.0270056, 0.097515084, 0.75817764,
     0.5847956, 0.52026784, -0.35637715, 1.0789933
  },
  {
    -0.24907172, 0.46310496, -0.7909783, -0.38910723,
    -0.7941725, -0.4001433, 0.2634706, -0.27735046,
    -0.179857, 1.5220989, 0.8991207, 0.24634475,
    -0.22114457, -0.69819725, 0.7909619, -0.0585411
  },
  {
    -0.12507442, 0.27369213, 0.60540575, 0.5077762,
     0.8617575, 0.5143362, 0.51805884, 0.105507106,
     0.20781729, 0.04972334, 0.66879743, 0.8320354,
     0.23538247, 0.14379911, 0.35148364, 0.77613586
  },
  {
    -0.09116087, -0.045464873, 1.0362443, 0.9866903,
     1.1024996, 0.5735542, 0.27829364, 1.0190607,
     0.4401696, -0.33259097, 0.37839204, 0.3430566,
     0.3253932, 1.1133666, -0.5667984, 0.85386026
  },
  {
    -0.18994193, 1.0064172, 0.024450438, -0.15168549,
     0.1175709, 0.1007922, -0.01822192, -0.43336368,
     0.16348782, 0.5426315, 0.9455515, 0.4394515,
    -0.26206973, -0.09390464, 0.58396083, 0.20587792
  }
};

const float b2[16] = {
  -0.091555305,
   0.7182066,
   0.35746723,
   0.34350297,
   0.32133457,
   0.278613,
   0.5136713,
   0.30506626,
   0.5895261,
   1.163479,
   0.7171306,
  -0.029623292,
   0.2836815,
   0.24132586,
   0.8818955,
   0.1338596
};

const float W3[16][2] = {
  { 0.27984872, -0.27729315 },
  { 1.4248785,  -0.68307734 },
  {-1.1277199,  -0.3617475  },
  {-0.9492373,  -0.8922824  },
  {-0.8694312,  -0.35219854 },
  {-0.5912374,  -0.40823802 },
  {-0.40087906,  1.367287   },
  {-0.9630998,  -0.253352   },
  {-1.0797309,  1.3801011  },
  { 0.98547024,  0.92947435 },
  { 1.4965416,  -0.7728541  },
  {-0.10474719, -1.1799289  },
  {-0.9727761,   0.91089743 },
  {-0.9636164,   0.0059201363 },
  { 1.1314971,   0.22975978 },
  {-1.0427814,  -0.7712952  }
};

const float b3[2] = {
  0.49028406,
  0.07945986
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

  servo.writeMicroseconds(pulseWidth);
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

  input[0] = (x - scale_means[0]) / scale_stds[0];
  input[1] = (y - scale_means[1]) / scale_stds[1];
  input[2] = (x_dot - scale_means[2]) / scale_stds[2];
  input[3] = (y_dot - scale_means[3]) / scale_stds[3];

  float hidden1[16] = {0};

  for (int j = 0; j < 16; j++) {
    for (int i = 0; i < 4; i++) {
      hidden1[j] += input[i] * W1[i][j];
    }
    hidden1[j] += b1[j];

    if (hidden1[j] < 0)
      hidden1[j] = 0;
  }

  float hidden2[16] = {0};

  for (int j = 0; j < 16; j++) {
    for (int i = 0; i < 16; i++) {
      hidden2[j] += hidden1[i] * W2[i][j];
    }
    hidden2[j] += b2[j];

    if (hidden2[j] < 0)
      hidden2[j] = 0;
  }

  float output[2] = {0};

  for (int j = 0; j < 2; j++) {
    for (int i = 0; i < 16; i++) {
      output[j] += hidden2[i] * W3[i][j];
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

  float dt = (now - lastTime) / 1000.0;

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
    } else {
      filtX =
          0.70 * filtX +
          0.30 * targetX;

      filtY =
          0.70 * filtY +
          0.30 * targetY;
    }

    float raw_x_dot = (filtX - lastFiltX) / dt;
    float raw_y_dot = (filtY - lastFiltY) / dt;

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

int readY() {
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
