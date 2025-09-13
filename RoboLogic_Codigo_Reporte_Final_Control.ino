#include <Wire.h>
#include <Servo.h>
#include "SparkFun_BNO080_Arduino_Library.h"
#include <LiquidCrystal_I2C.h>

// LCD 
LiquidCrystal_I2C lcd(0x27, 16, 2);

//  Botón de emergencia 
const int PIN_STOP = 2;  

//  Motores
Servo esc1, esc2;
int pwmValue1, pwmValue2;

//  IMU 
const uint16_t SAMPLE_PERIOD_MS = 20; // 20 Hz (50 ms)
float RollRad = 0.0;
BNO080 myIMU;

//  Control (PID intacto) 
const unsigned long Ts_ms = 20; // tiempo de sampleo en ms
static unsigned long tPrev = 0;
const float Ts = Ts_ms / 1000.0;

float theta_ref = 0; // (deg)
float theta = 0;     // (deg)
float theta_f = 0;   // (deg) filtrada (opcional)
float e = 0;
float Kp, Ki, Kd, Kp_dis, Ki_dis, Kd_dis;

// Rangos potenciómetros 
float Kp_min = 0.0, Kp_max = 10.20;
float Ki_min = 0.0, Ki_max = 35.37;
float Kd_min = 0.0, Kd_max = 20.20;

float up, ui, ud, u;
float u_map_1, u_map_2;
float e_prev, e_prev2;

// >>> Ajustes que ya tenías
const float GAIN2   = 1.15f;
const float GAINTEST= 1.15f;

// Mínimos de emergencia coherentes con tus mapeos actuales
const int EMERGENCY_US_D9  = 1400; // D9 rango 1400..1590
const int EMERGENCY_US_D10 = 1400; // D10 rango 1400..1590

// ------------------ Pots ------------------
int adcP = 0, adcI = 0, adcD = 0, adcSP= 0;

// ------------------ Anti-azotes (nuevo, NO altera el PID) ------------------
// 1) Deadband en u (si u es pequeño, mantén mínimos)
const float U_DEADBAND = 15.0f;  // sube/baja 10–30 según vibración

// 2) Slew-rate en µs (máximo cambio por ciclo de 20 ms)
const int SLEW_US_PER_CYCLE = 18; // prueba 10–25 µs por ciclo

// 3) Filtro suave de medición (opcional, ALPHA=1.0 lo desactiva)
const float ALPHA_TH = 0.85f;  // 0.85 = filtro leve; 1.0 = sin filtro

// Estado para slew
static int us1_prev = 1400;
static int us2_prev = 1400;

static inline int slew(int prev, int target, int maxStep) {
  if (target > prev + maxStep) return prev + maxStep;
  if (target < prev - maxStep) return prev - maxStep;
  return target;
}

static inline float mapFloat(float x, float in_min, float in_max, float out_min, float out_max)
{
  return out_min + (out_max - out_min) * ((x - in_min) / (in_max - in_min));
}

void setup()
{
  Serial.begin(115200);

  // LCD
  lcd.init();
  lcd.backlight();

  // Botón emergencia
  pinMode(PIN_STOP, INPUT_PULLUP); // activo en LOW

  // Motores
  while (!Serial) {}
  esc1.attach(9);   // D9
  esc2.attach(10);  // D10
  // Arranque seguro
  esc1.writeMicroseconds(1400);
  esc2.writeMicroseconds(1400);
  us1_prev = 1400;
  us2_prev = 1400;
  Serial.println("Listo: motores en MINIMO (1400us)");
  delay(1500);

  // IMU
  Wire.begin();
  if (!myIMU.begin())
  {
    Serial.println(F("No se detectó el BNO080. Verifica cableado y dirección I²C."));
    while (1);
  }
  Wire.setClock(400000);  // I²C rápido (400 kHz)
  myIMU.enableRotationVector(SAMPLE_PERIOD_MS);

  Serial.println(F("Lectura de Roll (ángulo sobre eje X) iniciada"));
  Serial.println(F("---------------------------------------------------------------"));
}

void loop() {

  //  EMERGENCIA: evaluación inmediata
  if (digitalRead(PIN_STOP) == LOW) {  // botón presionado (LOW)
    esc1.writeMicroseconds(EMERGENCY_US_D9);
    esc2.writeMicroseconds(EMERGENCY_US_D10);
    us1_prev = EMERGENCY_US_D9;
    us2_prev = EMERGENCY_US_D10;

    lcd.clear();
    lcd.setCursor(0,0); lcd.print("EMERGENCIA");
    lcd.setCursor(0,1); lcd.print("Motores a MIN");

    Serial.println("!! EMERGENCIA: D9=1400us, D10=1400us");
    delay(5);      // anti-rebote breve
    return;        // saltar el control este ciclo
  }

  if (millis() - tPrev >= Ts_ms) {
    tPrev += Ts_ms;
    
    /* 1) Leer potenciómetros */
    adcP  = analogRead(A0);
    adcI  = analogRead(A1);
    adcD  = analogRead(A8);
    adcSP = analogRead(A9);

    Kp = Kp_min + (adcP/1023.0)*(Kp_max-Kp_min); 
    Ki = Ki_min + (adcI/1023.0)*(Ki_max-Ki_min);
    Kd = Kd_min + (adcD/1023.0)*(Kd_max-Kd_min);
    theta_ref = map(adcSP,0,1023,-10,10);

    /* 2) IMU y error */
    if (myIMU.dataAvailable()) {
      RollRad = myIMU.getRoll();       // rad
      theta   = RollRad * 180.0 / PI;  // deg
      // Filtro suave de medición (opcional)
      theta_f = (ALPHA_TH * theta_f) + ((1.0f - ALPHA_TH) * theta);
      e = theta_ref - theta_f;         // usa medición filtrada para reducir ruido
    }
  
    /* 3) PID discreto (INTACTO) */
    Kp_dis = Kp;
    Ki_dis = Ki * Ts;
    Kd_dis = Kd / Ts;
  
    up = Kp_dis * e; 
    ui = Ki_dis * (e + e_prev) / 2.0;
    ud = Kd_dis * (e - e_prev);
  
    u = up + ui + ud; // Ley de control

    /* 4) TUS MAPEOS a PWM (constrain correcto) */
    // D9: 1400..1590
    float pwm1_tgt = map(u, -670, 590, 1450, 1590);
    pwm1_tgt = constrain((int)pwm1_tgt, 1450, 1590);

    // D10 opuesto: 1590..1400
    float pwm2_tgt = map(u, -670, 590, 1590, 1450);
    pwm2_tgt = constrain((int)pwm2_tgt, 1450, 1590);

    // 5) Enviar a ESC
    esc1.writeMicroseconds(us1);
    esc2.writeMicroseconds(us2);

    /* 6) SERIAL: todo en una línea limpia */
    Serial.print("Kp="); Serial.print(Kp,2);
    Serial.print(" | Ki="); Serial.print(Ki,2);
    Serial.print(" | Kd="); Serial.print(Kd,2);
    Serial.print(" | th_ref="); Serial.print(theta_ref,2);
    Serial.print(" | th="); Serial.print(theta,2);
    Serial.print(" | th_f="); Serial.print(theta_f,2);
    Serial.print(" | e="); Serial.print(e,2);
    Serial.print(" | u="); Serial.print(u,2);
    Serial.print(" | PWM1_tgt="); Serial.print((int)pwm1_tgt);
    Serial.print(" | PWM1_out="); Serial.print(us1);
    Serial.print(" | PWM2_tgt="); Serial.print((int)pwm2_tgt);
    Serial.print(" | PWM2_out="); Serial.println(us2);

    /* 7) LCD (como lo tenías) */
    lcd.setCursor(0,0);
    lcd.print("KP"); lcd.print(Kp,1);
    lcd.print(" KI"); lcd.print(Ki,1);
    lcd.setCursor(0,1);
    lcd.print("KD"); lcd.print(Kd,1);
    lcd.print(" Th "); lcd.print(theta,1);

    /* 8) Memoria */
    e_prev2 = e_prev;
    e_prev  = e;
  }
}
