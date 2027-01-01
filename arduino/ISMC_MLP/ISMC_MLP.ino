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

const float scale_means[4] = {
  -37.68329615760339,
   27.55333441875611,
    5.560897915988277,
    0.36101107131227606
};

const float scale_stds[4] = {
   28.995073687279817,
   20.838362292497788,
  165.51703612318553,
   35.734942797865635
};

const float W1[4][16] = {

  {-0.50259465, 0.13098262, -0.31123957, -0.08116874,
   -0.028337363, 0.5637076, -0.35756278, -0.133926,
   -0.04357705, 0.22105893, 0.049128257, 0.2701324,
    0.09963136, 0.11690299, 0.0907384, 0.095295794},

  {-0.058995325, -0.33288428, -0.16675258, 0.0261109,
    0.031929005, 0.09925952, 0.072234266, -0.020622581,
    0.30336192, 0.024419248, 0.05723918, -0.15711743,
    0.0028962062, 0.014208888, 0.006514867, -0.018024053},

  {0.031888783, -0.1174504, 0.12293335, -0.08548308,
   0.10587658, 0.33934745, 0.17284648, -0.8911961,
   -0.07769835, 1.4252537, 0.529025, 1.3628274,
    0.7045015, 0.9051906, 0.6725059, 0.654197},

  {-0.5547239, -0.47758317, 0.28996, -0.20201944,
    0.38517666, 0.11916132, 0.025519008, -0.017369114,
    0.23721293, 0.07616278, -0.031648934, -0.3218091,
   -0.001382873, 0.058970287, -0.0015906822, -0.16414233}
};

const float b1[16] = {
  1.6697133, 2.6356962, 1.6256585, 1.4375681,
  1.4086721, 2.2040198, 1.5835197, 1.5602461,
  1.5804635, -1.8394176, 1.0554931, -2.2380748,
  1.1737336, 1.5094169, 1.1174157, 1.2300304
};

const float W2[16][16] = {

  {0.25992408, 0.49536306, 0.27918094, 0.34493738,
   0.23068838, 0.7169177, -0.0514405, 0.030027244,
   0.43285033, 0.30546758, 0.43153346, 0.62827575,
   0.41199633, 0.07664325, 0.3199448, 0.3176033},

  {0.53716236, -0.025407255, 0.6475858, 1.2346096,
   1.4506733, 1.4868025, 0.0148765715, 0.37526423,
   0.4421044, 0.69597715, 0.5777826, 1.2778504,
   0.48009562, 0.56302667, 0.66406125, 0.43265367},

  {-0.23189768, 0.5304741, 0.94289935, -0.10067851,
   0.43847233, 0.18521771, 0.35991663, 0.77206856,
  -0.072835214, 0.7251675, 0.37005416, -0.26300475,
   0.7846938, 0.58155423, 0.7525841, 0.2927446},

  {-0.399492, 0.17753556, 0.3140054, 0.24994643,
   1.2092328, 0.8253961, -0.7728692, 0.62832034,
  -0.41061556, 0.37375394, 0.16599363, 0.2745563,
   0.34766713, 0.51071703, 0.84185433, -0.8778007},

  {0.71266407, 0.4451981, 0.26906565, 0.66145164,
  -0.25991613, 0.40688822, 1.1692911, 0.06413259,
   0.2918973, -0.080403924, 0.51846415, 0.65555733,
  -0.35254237, -0.29774362, -0.4347978, 0.40297776},

  {0.5154168, 1.1338438, 1.1360631, 0.5864152,
   0.9291012, 0.20617084, 1.0248555, 1.3855457,
   0.7059635, 1.0715855, 0.5454385, 0.6386308,
   1.1842339, 1.0544121, 0.926609, 0.55795413},

  {0.42560914, 0.7095172, 0.3799359, 0.18620738,
   0.7319197, -0.09901685, 0.6993009, 0.7559399,
   0.16420552, 0.67485905, -0.18993835, 0.42676106,
   0.45055318, 0.7159989, 0.37627676, 0.07235335},

  {-1.2803402, 0.52275103, 0.10536859, -1.6975589,
   0.2529685, -1.066594, -0.55102354, 0.50804627,
  -1.2020515, -0.06656661, -1.8053515, -0.87882847,
   0.47191566, 0.11200863, 0.3360177, -1.1881926},

  {0.10139119, 0.612044, 0.7518206, -0.09637056,
  -0.21490842, 0.1976285, 0.7356343, 0.4768175,
   0.091528244, 0.104314186, 0.26619717, -0.2901192,
   0.8541892, 0.8685559, 0.07059181, 0.42649928},

  {-0.431829, -1.556964, -2.541901, -0.9808907,
   -2.1853118, -0.49904376, 1.0657003, -2.8539724,
   -0.48818824, -2.1988568, -0.86217767, -0.32276046,
   -2.2499356, -2.4695308, -2.3187547, 0.01820532},

  {0.15523213, -0.012030755, -0.010049751, 0.41295618,
  -0.22176209, 0.4846278, 1.0035795, 0.0038166412,
   0.65977484, 0.09026699, 0.3444677, 0.28264278,
   0.2922072, -0.035505053, -0.15150397, 0.8839808},

  {-1.3989377, -0.43846044, -0.98498535, 0.053947065,
   -0.56457424, -0.11434163, -1.7770007, -0.39638028,
   -1.5235965, -1.4128726, -0.8971236, 0.19131334,
   -0.9786811, -0.77344984, -1.0092821, -1.9001751},

  {0.49029988, -0.4790541, -0.80145377, 0.8376393,
   -0.55246603, 0.35388395, 0.36770982, -0.29016873,
   0.6707537, -0.4314999, 0.03548181, 0.42954367,
  -0.5362941, -0.57416797, -0.6266395, 0.50027937},

  {0.7376408, -1.5328882, -1.5166801, 0.20544682,
   -0.6050582, 0.5714758, 0.6617192, -1.5248128,
   0.402522, -1.2706815, 0.66009146, 0.82471037,
  -1.1662861, -0.8970973, -1.0288001, 0.3938604},

  {0.5738326, -0.67222136, -0.93517256, 0.5195743,
   -1.7209077, 0.1169005, 0.91473985, -0.7945428,
   0.6931808, -0.82843566, 0.7488792, 0.31010136,
  -1.1166964, -0.94292986, -0.65137255, 0.198286},

  {0.16867688, -0.22088037, -0.07729574, 0.77118593,
   -0.4602942, 0.6532784, 0.62018776, -0.59363574,
   0.10121281, -0.42076665, 0.3624984, 0.32481533,
  -0.5919635, -0.6048172, -0.0995096, 0.5501672}
};

const float b2[16] = {
  0.536069, 1.222213, 1.1460412, 0.2505439,
  1.0468414, 0.9066292, 0.7246932, 1.2546582,
  0.6033494, 1.1632867, 0.6228413, 0.6792439,
  1.3137097, 1.2565651, 1.1480149, 0.5723571
};

const float W3[16][2] = {

  {-0.91990316, -0.21438366},
  {1.0901822, -1.3091584},
  {1.5337744, -0.4455267},
  {-0.99533784, 0.91334116},
  {1.1722294, 1.4479917},
  {-0.7273301, 0.9076851},
  {-0.44511116, -1.3111877},
  {1.1885756, -0.38872612},
  {-1.2323267, -0.48161772},
  {1.5659577, 0.083033465},
  {-1.3382411, -0.020778785},
  {-0.5510112, 0.661098},
  {0.96857774, -0.519756},
  {1.1354076, -0.47614405},
  {1.1118281, 0.62735534},
  {-0.87082124, -0.7392886}
};

const float b3[2] = {
  0.5203543,
 -0.20414694
};

float filtX = 0;
float filtY = 0;

float lastFiltX = 0;
float lastFiltY = 0;

float filt_x_dot = 0;
float filt_y_dot = 0;

bool wasTouching = false;

unsigned long lastTime = 0;

void write270Servo(Servo &servo, int angleDegrees)
{
  angleDegrees = constrain(angleDegrees, 0, MAX_SERVO_ANGLE);

  int pulseWidth = map(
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
)
{

  float input[4];

  input[0] = (x     - scale_means[0]) / scale_stds[0];
  input[1] = (y     - scale_means[1]) / scale_stds[1];
  input[2] = (x_dot - scale_means[2]) / scale_stds[2];
  input[3] = (y_dot - scale_means[3]) / scale_stds[3];

  float hidden1[16] = {0};

  for (int j = 0; j < 16; j++)
  {

    for (int i = 0; i < 4; i++)
    {
      hidden1[j] += input[i] * W1[i][j];
    }

    hidden1[j] += b1[j];

    if (hidden1[j] < 0)
      hidden1[j] = 0;
  }

  float hidden2[16] = {0};

  for (int j = 0; j < 16; j++)
  {

    for (int i = 0; i < 16; i++)
    {
      hidden2[j] += hidden1[i] * W2[i][j];
    }

    hidden2[j] += b2[j];

    if (hidden2[j] < 0)
      hidden2[j] = 0;
  }

  float output[2] = {0};

  for (int j = 0; j < 2; j++)
  {

    for (int i = 0; i < 16; i++)
    {
      output[j] += hidden2[i] * W3[i][j];
    }

    output[j] += b3[j];
  }

  outX_deg = output[0];
  outY_deg = output[1];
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

  Serial.println("AI Behavioral Cloning Active (ISMC Weights)");

  lastTime = millis();
}

void loop()
{

  unsigned long now = millis();

  float dt = (now - lastTime) / 1000.0;

  if (dt < 0.02)
    return;

  lastTime = now;

  int rawX = readX();
  int rawY = readY();

  bool isTouching =
    (rawX > RAW_THRESHOLD_MIN &&
     rawX < RAW_THRESHOLD_MAX &&
     rawY > RAW_THRESHOLD_MIN &&
     rawY < RAW_THRESHOLD_MAX);

  if (isTouching)
  {

    float targetX =
      -100.0 +
      200.0 *
      ((float)(rawX - TOUCH_MIN_X) /
       (float)(TOUCH_MAX_X - TOUCH_MIN_X));

    float targetY =
      -100.0 +
      200.0 *
      ((float)(rawY - TOUCH_MIN_Y) /
       (float)(TOUCH_MAX_Y - TOUCH_MIN_Y));

    if (!wasTouching)
    {

      filtX = targetX;
      filtY = targetY;

      lastFiltX = targetX;
      lastFiltY = targetY;

      filt_x_dot = 0;
      filt_y_dot = 0;
    }

    else
    {

      filtX =
        0.70 * filtX +
        0.30 * targetX;

      filtY =
        0.70 * filtY +
        0.30 * targetY;
    }

    float raw_x_dot =
      (filtX - lastFiltX) / dt;

    float raw_y_dot =
      (filtY - lastFiltY) / dt;

    filt_x_dot =
      0.60 * filt_x_dot +
      0.40 * raw_x_dot;

    filt_y_dot =
      0.60 * filt_y_dot +
      0.40 * raw_y_dot;

    lastFiltX = filtX;
    lastFiltY = filtY;

    if (fabs(filtX) < 2.0 &&
        fabs(filtY) < 2.0)
    {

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

    if (isnan(uX_deg) ||
        isnan(uY_deg) ||
        isinf(uX_deg) ||
        isinf(uY_deg))
    {

      uX_deg = 0;
      uY_deg = 0;
    }

    int angleX =
      constrain(
        (int)(SERVO_X_CENTER + DIR_X * uX_deg),
        MIN_X_ANGLE,
        MAX_X_ANGLE
      );

    int angleY =
      constrain(
        (int)(SERVO_Y_CENTER + DIR_Y * uY_deg),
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

    Serial.print(filtX, 3);
    Serial.print(",");
    Serial.println(filtY, 3);
  }

  else
  {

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
