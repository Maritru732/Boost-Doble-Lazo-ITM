// =====================================================================
//  Convertidor Boost 12 V -> 24 V  -  Control en cascada (doble lazo) PI-PI
//  Lazo externo: voltaje  -> genera la referencia de corriente iL*
//  Lazo interno: corriente -> genera el ciclo de trabajo d
//  Misma estructura del codigo de la practica anterior (PI incremental)
// =====================================================================

// ---------- Pines ----------
const int PMW_out  = 9;      // Salida PWM (Timer1) -> bornera PWM de la placa
const int pinVo    = A0;     // DIV_OUT  (voltaje de salida)
const int pinIL    = A1;     // OUT_I    (sensor de corriente ACS712)

// ---------- Referencia ----------
double Setpoint = 24.0;      // Voltaje deseado en la salida (V)
double Vref = 0;             // Referencia con rampa (arranque suave)

// ---------- Muestreo ----------
const unsigned long TsUs = 100;      // Lazo de corriente cada 100 us
const int NV = 5;                    // Lazo de voltaje cada 5 lazos de corriente (500 us)
unsigned long time_1 = 0, time_2 = 0;
int cuentaV = 0;

// ---------- Ganancias PI (cancelacion polo-cero, fci = 500 Hz, fcv = 100 Hz) ----------
// Lazo de corriente: cero del PI en r/L  = 559 rad/s
double kp_i = 0.0288;
double ki_i = 16.10;
// Lazo de voltaje:   cero del PI en 1/RC = 31.57 rad/s
double kp_v = 0.4147;
double ki_v = 13.09;

// ---------- Sensores ----------
const double divisor = 8.0;          // Divisor de Vo: (R3 + R4)/R4 = (70k + 10k)/10k
const double sensI   = 0.066;        // ACS712-30A: 0.066 V/A
double offsetI = 512;                // Lectura del ACS712 sin corriente (se calibra en setup)

// ---------- Limites ----------
const double Imax = 2.0;             // Limite de la referencia de corriente (A)
const int OCR_MIN = 50;              // d minimo ~ 0.10
const int OCR_MAX = 410;             // d maximo ~ 0.80

// ---------- Variables del control ----------
double Vo = 0, iL = 0;
double ev = 0, ev1 = 0, iref = 0;    // lazo de voltaje: error, error anterior, salida
double ei = 0, ei1 = 0, u = 0;       // lazo de corriente: error, error anterior, salida (cuentas OCR1A)
double a0v, a1v, a0i, a1i;           // coeficientes de las ecuaciones en diferencias
unsigned long tmax = 0;              // tiempo maximo de calculo (diagnostico)
int cuentaPrint = 0;

void setup() {
  Serial.begin(115200);
  pinMode(pinVo, INPUT);
  pinMode(pinIL, INPUT);
  pinMode(PMW_out, OUTPUT);
  digitalWrite(PMW_out, LOW);        // PWM apagado mientras se calibra

  // ADC mas rapido (prescaler 16 -> ~16 us por lectura)
  ADCSRA = (ADCSRA & 0xF8) | 0x04;

  // Calibrar el cero del sensor de corriente
  // (encender el Arduino ANTES de encender la fuente de 12 V)
  double suma = 0;
  for (int i = 0; i < 200; i++) {
    suma += analogRead(pinIL);
    delay(1);
  }
  offsetI = suma / 200.0;

  // PI discreto (Tustin), igual que en la practica anterior:
  //   y(k) = y(k-1) + kp*(e(k) - e(k-1)) + ki*(Ts/2)*(e(k) + e(k-1))
  //        = y(k-1) + a0*e(k) + a1*e(k-1)
  double Tsi = TsUs / 1000000.0;
  double Tsv = NV * Tsi;
  a0v =  kp_v + ki_v * Tsv / 2.0;
  a1v = -kp_v + ki_v * Tsv / 2.0;
  // La salida del lazo de corriente se calcula directamente en cuentas de OCR1A (d*512)
  a0i = ( kp_i + ki_i * Tsi / 2.0) * 512.0;
  a1i = (-kp_i + ki_i * Tsi / 2.0) * 512.0;

  // Timer1: Fast PWM, TOP = ICR1 = 511 -> 16 MHz / 512 = 31.25 kHz en el pin 9
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);
  ICR1 = 511;
  u = OCR_MIN;
  OCR1A = OCR_MIN;

  // Arranque suave: la referencia parte del voltaje actual (~Vin)
  Vo = analogRead(pinVo) * (5.0 / 1023.0) * divisor;
  Vref = Vo;

  Serial.print("Offset ACS712: ");
  Serial.println(offsetI);

  time_1 = micros();
}

void loop() {
  time_2 = micros();

  if (time_2 - time_1 >= TsUs) {
    time_1 += TsUs;

    // ================= LAZO EXTERNO: VOLTAJE (cada NV muestras) =================
    cuentaV++;
    if (cuentaV >= NV) {
      cuentaV = 0;

      Vo = analogRead(pinVo) * (5.0 / 1023.0) * divisor;   // Voltaje real de salida

      // Rampa de la referencia: sube 0.05 V cada 500 us (12 -> 24 V en ~0.12 s)
      if (Vref < Setpoint) Vref = min(Vref + 0.05, Setpoint);
      if (Vref > Setpoint) Vref = max(Vref - 0.05, Setpoint);

      ev = Vref - Vo;                                      // error de voltaje
      iref = iref + a0v * ev + a1v * ev1;                  // PI de voltaje -> iL*

      // Saturacion (anti-windup): la referencia de corriente queda entre 0 e Imax
      if (iref < 0)    iref = 0;
      if (iref > Imax) iref = Imax;

      ev1 = ev;
    }

    // ================= LAZO INTERNO: CORRIENTE (cada muestra) =================
    // Se lee iL en la MITAD del pulso PWM: ahi la corriente es igual a su promedio
    // y se evita el rizado de la bobina.
    unsigned int mitad = OCR1A / 2;
    while (TCNT1 > mitad) { }        // esperar a que empiece un nuevo periodo PWM
    while (TCNT1 < mitad) { }        // esperar a la mitad del pulso
    int lecturaI = analogRead(pinIL);

    iL = (lecturaI - offsetI) * (5.0 / 1023.0) / sensI;   // corriente real (A)

    ei = iref - iL;                                       // error de corriente
    u = u + a0i * ei + a1i * ei1;                         // PI de corriente -> d (en cuentas)

    // Saturacion (anti-windup) del ciclo de trabajo
    if (u < OCR_MIN) u = OCR_MIN;
    if (u > OCR_MAX) u = OCR_MAX;

    OCR1A = (int)u;                                       // Actualizar PWM
    ei1 = ei;

    // Tiempo de calculo (debe ser menor que TsUs)
    unsigned long dt = micros() - time_2;
    if (dt > tmax) tmax = dt;

    // ================= MONITOR SERIE (cada ~0.3 s) =================
    cuentaPrint++;
    if (cuentaPrint >= 3000) {
      cuentaPrint = 0;
      Serial.print("Vo:");    Serial.print(Vo, 2);
      Serial.print(" iL:");   Serial.print(iL, 2);
      Serial.print(" iref:"); Serial.print(iref, 2);
      Serial.print(" d:");    Serial.print(u / 512.0, 3);
      Serial.print(" t:");    Serial.println(tmax);
      tmax = 0;
    }
  }
}