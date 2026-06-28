#include <ESP32Servo.h>

Servo servo_0, servo_1, servo_2, servo_3;

int sensorPin0 = 32;
int sensorPin1 = 33;
int sensorPin2 = 34;
int sensorPin3 = 35;

#define SERVO0_PIN 16
#define SERVO1_PIN 17
#define SERVO2_PIN 18
#define SERVO3_PIN 19

unsigned long previousMillis1 = 0;

int SensVal[4];
float ist[4];        // target posisi (dari pot)
float current[4];    // posisi servo SAAT INI (dihaluskan)

bool DEBUG_MODE = true;

// ====== TUNING ======
float filterAlpha = 0.15;   // 0.05 (halus,lambat) - 0.5 (responsif,kasar)
float maxStepUs   = 8.0;    // batas perubahan max per siklus (us) -> kontrol kecepatan

void setup()
{
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  servo_0.attach(SERVO0_PIN);
  servo_1.attach(SERVO1_PIN);
  servo_2.attach(SERVO2_PIN);
  servo_3.attach(SERVO3_PIN);

  Serial.begin(9600);

  // inisialisasi posisi awal biar tidak "kaget" pas pertama nyala
  readPot();
  mapping();
  for (int i = 0; i < 4; i++) current[i] = ist[i];

  Serial.println("ESP32 robot ready (smoothed + speed limited)");
}

void loop()
{
  unsigned long currentMillis = millis();

  if (currentMillis - previousMillis1 > 15)   // loop sedikit lebih cepat, gerakan jadi halus
  {
    previousMillis1 = currentMillis;

    readPot();
    mapping();
    smoothAndLimit();
    move_servo();

    if (DEBUG_MODE) debugPrint();
  }
}

void readPot()
{
  SensVal[0] = readPotSmooth(sensorPin0);
  SensVal[1] = readPotSmooth(sensorPin1);
  SensVal[2] = readPotSmooth(sensorPin2);
  SensVal[3] = readPotSmooth(sensorPin3);
}

int readPotSmooth(int pin)
{
  long total = 0;
  const int samples = 8;
  for (int i = 0; i < samples; i++)
  {
    total += analogRead(pin);
    delayMicroseconds(50); // beri jeda kecil antar sample, bantu redam noise
  }
  return total / samples;
}

void mapping()
{
  ist[0] = map(SensVal[0], 0, 4095, 500, 2400);
  ist[1] = map(SensVal[1], 0, 4095, 500, 2400);
  ist[2] = map(SensVal[2], 0, 4095, 500, 2400);
  ist[3] = map(SensVal[3], 0, 4095, 500, 2400);

  for (int i = 0; i < 4; i++)
    ist[i] = constrain(ist[i], 500, 2400);
}

// Low-pass filter (meredam noise/jitter) + speed limiter (gerakan tidak ngebut)
void smoothAndLimit()
{
  for (int i = 0; i < 4; i++)
  {
    // 1. Low-pass filter -> redam noise sesaat (brownout pendek, ADC spike)
    float target = current[i] + filterAlpha * (ist[i] - current[i]);

    // 2. Speed limiter -> batasi perubahan maksimal per siklus
    float diff = target - current[i];
    if (diff > maxStepUs) diff = maxStepUs;
    if (diff < -maxStepUs) diff = -maxStepUs;

    current[i] += diff;
    current[i] = constrain(current[i], 500, 2400);
  }
}

void move_servo()
{
  servo_0.writeMicroseconds((int)current[0]);
  servo_1.writeMicroseconds((int)current[1]);
  servo_2.writeMicroseconds((int)current[2]);
  servo_3.writeMicroseconds((int)current[3]);
}

void debugPrint()
{
  Serial.print("RAW P0:");
  Serial.print(SensVal[0]);
  Serial.print(" P1:");
  Serial.print(SensVal[1]);
  Serial.print(" P2:");
  Serial.print(SensVal[2]);
  Serial.print(" P3:");
  Serial.print(SensVal[3]);

  Serial.print(" || US S0:");
  Serial.print((int)current[0]);
  Serial.print(" S1:");
  Serial.print((int)current[1]);
  Serial.print(" S2:");
  Serial.print((int)current[2]);
  Serial.print(" S3:");
  Serial.println((int)current[3]);
}