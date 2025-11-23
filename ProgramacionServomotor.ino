#include <Servo.h>
#include <math.h>

// -------------------- Configuración general --------------------
const int PIN_SERVO = 9;
const long BAUD = 115200;

// Calibración (extremos reales y tiempo 180°):
const int US_MIN = 500;                // ~0°
const int US_MAX = 2500;               // ~180°
const unsigned int T_REC_180_MS = 840; // tiempo para 180° a máxima velocidad (tu calibración)

// Ángulos de posiciones directas (puedes cambiarlos)
const float ANG_TARGET_0_DEG      = 10.0f;    // opción 2 y EXTREMO INFERIOR de la opción 6
const float ANG_TARGET_48_19_DEG  = 40.10f;   // opción 4
const float ANG_TARGET_54_134_DEG = 55.134f;  // opción 5 y EXTREMO SUPERIOR de la opción 6

// -------------------- Servo y estado --------------------
Servo servo;

// Modos principales
enum Mode { MODE_IDLE, MODE_CONTINUOUS, MODE_OFF, MODE_HOLD, MODE_CONT_RANGE };
Mode mode = MODE_IDLE;

// Para opción 1 (continuo 0↔180)
bool contGoingUp = true;

// Para opción 6 (continuo ANG_TARGET_0_DEG ↔ ANG_TARGET_54_134_DEG)
bool cont2GoingUp = true;
int  usRangeMin = 0;
int  usRangeMax = 0;
unsigned int tRangeMs = 0;  // tiempo proporcional al arco

// Timing
unsigned long t0 = 0;

// Último pulso comandado (para info/re-attach seguro)
int lastUs = US_MIN;

// Pre-cálculo de µs para opciones directas
int usTarget0      = 0;
int usTarget48_19  = 0;
int usTarget54_134 = 0;

// -------------------- Utilidades --------------------
static inline int degToUs(float deg) {
  // 0–180° -> US_MIN–US_MAX
  float us = US_MIN + deg * (US_MAX - US_MIN) / 180.0f;
  return (int)(us + 0.5f);
}

static inline float usToDeg(int us) {
  return (float)(us - US_MIN) * 180.0f / (float)(US_MAX - US_MIN);
}

static inline unsigned int timeForArcMs(float degArc) {
  if (degArc < 0) degArc = -degArc;
  float ms = (float)T_REC_180_MS * (degArc / 180.0f);
  return (unsigned int)(ms + 0.5f);
}

void printMenu() {
  Serial.println();
  Serial.println(F("===== MENU SERVO ====="));
  Serial.println(F("1) Modo continuo 0° <-> 180° (sin pausas, no bloqueante)"));
  Serial.print  (F("2) Ir a ")); Serial.print(ANG_TARGET_0_DEG, 3); Serial.println(F("° y quedarse"));
  Serial.println(F("3) Apagar servo (detach)"));
  Serial.print  (F("4) Ir a ")); Serial.print(ANG_TARGET_48_19_DEG, 3); Serial.println(F("° y quedarse"));
  Serial.print  (F("5) Ir a ")); Serial.print(ANG_TARGET_54_134_DEG, 3); Serial.println(F("° y quedarse"));
  Serial.print  (F("6) Modo continuo "));
  Serial.print(ANG_TARGET_0_DEG, 3); Serial.print(F("° <-> "));
  Serial.print(ANG_TARGET_54_134_DEG, 3); Serial.println(F("° (sin pausas, proporcional)"));
  Serial.println(F("s) Stop y volver a IDLE"));
  Serial.println(F("m) Mostrar menú"));
  Serial.println(F("======================"));
  Serial.println();
}

// Forzamos attach cuando un modo activo inicia (garantiza señal limpia)
void forceAttachIfNeeded() {
  servo.detach();
  delay(3);
  servo.attach(PIN_SERVO);
  servo.writeMicroseconds(lastUs);
  delay(3);
}

// -------------------- Entradas a modos --------------------
void enterIdle() {
  mode = MODE_IDLE;
  Serial.println(F("\n[IDLE] Esperando comando. Presiona 'm' para ver el menú."));
}

void enterContinuous() {
  mode = MODE_CONTINUOUS;
  contGoingUp = true;

  // Asegurar señal activa y arrancar desde 0° real (US_MIN)
  lastUs = US_MIN;
  forceAttachIfNeeded();

  servo.writeMicroseconds(lastUs);
  t0 = millis();

  Serial.println(F("\n[Modo 1] Continuo 0° <-> 180° (sin pausas)."));
  Serial.println(F("   Calibración: 0°=500us, 180°=2500us, T(180°)=840ms"));
  Serial.println(F("   Comandos: 's' stop, 'm' menú, '3' apagar."));
}

// Nueva: Modo continuo entre ANG_TARGET_0_DEG y ANG_TARGET_54_134_DEG, con velocidad proporcional
void enterContinuousRange() {
  mode = MODE_CONT_RANGE;
  cont2GoingUp = true;

  // Microsegundos de los extremos
  usRangeMin = degToUs(ANG_TARGET_0_DEG);
  usRangeMax = degToUs(ANG_TARGET_54_134_DEG);

  // Tiempo proporcional al arco (misma velocidad angular que 0-180)
  float arcDeg = ANG_TARGET_54_134_DEG - ANG_TARGET_0_DEG;
  tRangeMs = timeForArcMs(arcDeg);

  // Asegurar señal activa y arrancar desde el extremo inferior
  lastUs = usRangeMin;
  forceAttachIfNeeded();

  servo.writeMicroseconds(lastUs);
  t0 = millis();

  Serial.print(F("\n[Modo 6] Continuo "));
  Serial.print(ANG_TARGET_0_DEG, 3); Serial.print(F("° <-> "));
  Serial.print(ANG_TARGET_54_134_DEG, 3); Serial.println(F("° (sin pausas, proporcional)."));
  Serial.print(F("   usMin=")); Serial.print(usRangeMin);
  Serial.print(F(" usMax=")); Serial.print(usRangeMax);
  Serial.print(F(" tRangeMs=")); Serial.println(tRangeMs);
  Serial.println(F("   Comandos: 's' stop, 'm' menú, '3' apagar."));
}

// Mover a un objetivo en grados (us calc) y quedarse (luego IDLE)
void gotoAngleHold(float angleDeg, int usTarget) {
  forceAttachIfNeeded();
  servo.writeMicroseconds(usTarget);
  lastUs = usTarget;

  Serial.print(F("\n[Goto] Moviendo a "));
  Serial.print(angleDeg, 3);
  Serial.print(F("° ("));
  Serial.print(usTarget);
  Serial.println(F(" us) y quedándose ahí."));

  enterIdle();
  printMenu();
}

void enterOff() {
  servo.detach();
  mode = MODE_OFF;
  Serial.println(F("\n[OFF] Servo apagado (detach)."));
  Serial.println(F("   - Selecciona '1', '2', '4', '5' o '6' para reactivar el control (reattach)."));
  Serial.println(F("   - 'm' para ver el menú."));
}

// -------------------- Setup --------------------
void setup() {
  Serial.begin(BAUD);
  // En Nano/UNO no uses while(!Serial); en placas con USB nativo sí:
  #if defined(USBCON) || defined(ARDUINO_ARCH_MEGAAVR)
    while (!Serial) { ; }
  #endif

  servo.attach(PIN_SERVO);
  servo.writeMicroseconds(US_MIN);
  lastUs = US_MIN;

  // Precalcular destinos (µs)
  usTarget0      = degToUs(ANG_TARGET_0_DEG);
  usTarget48_19  = degToUs(ANG_TARGET_48_19_DEG);
  usTarget54_134 = degToUs(ANG_TARGET_54_134_DEG);

  Serial.println(F("\nSistema listo."));
  Serial.print  (F("Calibración: US_MIN=")); Serial.print(US_MIN);
  Serial.print  (F(" US_MAX=")); Serial.print(US_MAX);
  Serial.print  (F(" T_REC_180_MS=")); Serial.println(T_REC_180_MS);
  Serial.print  (F("Objetivo ")); Serial.print(ANG_TARGET_0_DEG, 3); Serial.print(F("° -> "));
  Serial.print(usTarget0); Serial.println(F(" us"));
  Serial.print  (F("Objetivo ")); Serial.print(ANG_TARGET_48_19_DEG, 3); Serial.print(F("° -> "));
  Serial.print(usTarget48_19); Serial.println(F(" us"));
  Serial.print  (F("Objetivo ")); Serial.print(ANG_TARGET_54_134_DEG, 3); Serial.print(F("° -> "));
  Serial.print(usTarget54_134); Serial.println(F(" us"));

  printMenu();
}

// -------------------- Loop --------------------
void loop() {
  // --- Lectura de comandos UART ---
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') continue; // ignorar CR/LF

    switch (c) {
      case '1':
        enterContinuous();
        break;

      case '2':
        gotoAngleHold(ANG_TARGET_0_DEG, usTarget0);
        break;

      case '3':
        enterOff();
        break;

      case '4':
        gotoAngleHold(ANG_TARGET_48_19_DEG, usTarget48_19);
        break;

      case '5':
        gotoAngleHold(ANG_TARGET_54_134_DEG, usTarget54_134);
        break;

      case '6':
        enterContinuousRange();
        break;

      case 's':
      case 'S':
        Serial.println(F("\n[STOP] Deteniendo modo actual y volviendo a IDLE..."));
        enterIdle();
        printMenu();
        break;

      case 'm':
      case 'M':
        printMenu();
        break;

      default:
        Serial.print(F("[?] Comando desconocido: "));
        Serial.println(c);
        break;
    }
  }

  // --- Lógica no bloqueante de cada modo ---
  unsigned long ahora = millis();

  if (mode == MODE_CONTINUOUS) {
    if (ahora - t0 >= T_REC_180_MS) {
      int target = contGoingUp ? US_MAX : US_MIN;
      servo.writeMicroseconds(target);
      lastUs = target;
      contGoingUp = !contGoingUp;
      t0 = ahora;
    }
  }
  else if (mode == MODE_CONT_RANGE) {
    if (ahora - t0 >= tRangeMs) {
      int target = cont2GoingUp ? usRangeMax : usRangeMin;
      servo.writeMicroseconds(target);
      lastUs = target;
      cont2GoingUp = !cont2GoingUp;
      t0 = ahora;
    }
  }
  else if (mode == MODE_OFF) {
    // No generar señales. Espera comandos.
  }
  else {
    // MODE_IDLE / MODE_HOLD: nada especial que hacer.
  }
}
