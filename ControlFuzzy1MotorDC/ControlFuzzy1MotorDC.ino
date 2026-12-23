/* =============================================================================
   ControlFuzzy1MotorDC.ino
   Control difuso 5x5 de la POSICIÓN de un motor DC con encoder: la primera
   articulación del brazo. Lleva el eje a un ángulo y lo deja quieto.

   Arduino Mega 2560 + puente H BTS7960 (IBT-2) + motor CQRobot 37D con
   reductora 270:1 y encoder Hall de 64 CPR en el eje del motor.

   RECORRIDO DE LA SEÑAL (cada 3 ms)

     destino --> error [pulsos] ----+
                                    +--> difuso 5x5 --> reposo --> golpes --> protecciones --> PWM --> motor
     velocidad filtrada [p/s] ------+                              de par                                |
          ^                                                                                              v
          +--------------------------- posición [pulsos] <------------------------------------------- encoder

   ÍNDICE
     1. Ajustes
     2. Estado
     3. Encoder
     4. Difuso 5x5
     5. Golpes de par             (MEJORA 44 y 45: los últimos pulsos)
     6. Protecciones
     7. Salida al puente H
     8. Registro                  (stream, captura, impresión y reporte)
     9. Lazo de control           <- el control completo, en 10 pasos
    10. Destinos y comandos
    11. Arranque
    12. Bucle principal

   CONEXIONES
     Encoder A -> pin 2 (PE4)      Encoder B -> pin 3 (PE5)
     RPWM -> pin 12 (OC1B, sube la posición)      LPWM -> pin 11 (OC1A, la baja)
     R_EN y L_EN del BTS7960 puenteados a VCC.
     Cruzar RPWM con LPWM invierte el giro y el lazo realimenta al revés:
     el motor huye del destino. La protección de fuga (sección 6) lo corta.

   COMANDOS (Monitor Serie, 115200 baudios, con salto de línea)
     90g  -45g   ir a un ángulo            1440     ir a un número de pulsos
     r15g r-500  avanzar o retroceder desde donde está
     z    p      poner el cero aquí; mostrar la posición
     cp          golpes de par sí/no (arranca apagado)
     ca          asentamiento adaptable de los golpes sí/no (arranca apagado)
     y A t n     n golpes de prueba de amplitud A y t ciclos (identificación)
     s           stream binario de cada ciclo del próximo movimiento (para la PC)
     b           grabar cada ciclo del próximo movimiento y mostrarlo al llegar
     e  e15  x   pasos de 12 (o 15...) grados hasta 360; x detiene la secuencia
     m    ?      tiempo de cálculo del lazo; ayuda

   Este archivo tiene solo el control oficial. El difuso 3x3, el 7x7 y el modo
   de trayectoria (MEJORA 36) están en el programa completo, guardado en
   Programas_anteriores\ControlFuzzy1MotorDC_completo_20261212, que además lleva
   en su cabecera la historia numerada de cada mejora. Las mediciones están en
   HISTORIAL.md y en Documentacion\.
   ============================================================================= */

#include <util/atomic.h>


// =============================================================================
// 1. AJUSTES
// =============================================================================

// --- Pines ---
const int PIN_RPWM  = 12;                    // OC1B: PWM que sube la posición
const int PIN_LPWM  = 11;                    // OC1A: PWM que la baja
const int PIN_ENC_A = 2;                     // PE4
const int PIN_ENC_B = 3;                     // PE5

// --- Motor y encoder ---
const long  PULSOS_VUELTA    = 17280;        // 64 CPR x 270: pulsos por vuelta del eje de salida
const float GRADOS_POR_PULSO = 360.0 / 17280.0;   // 0,0208 grados; son 48 pulsos por grado
const long  LIMITE_MAX       = 10L * 17280L; // recorrido permitido: +-10 vueltas. Con topes mecánicos,
                                             // bajarlo al recorrido real (90 grados = 4320 pulsos)

// --- Lazo ---
const unsigned long TS_US = 3000;            // [us] período fijo: 333 Hz. El cálculo tarda 0,53 ms
const float DT       = TS_US / 1.0e6;        // [s]
const float TAU_D    = 0.020;                // [s] filtro de la velocidad: corta en 8 Hz. Medido: sin él empeora
const float ALFA_VEL = DT / (TAU_D + DT);    // peso de la medida nueva en el filtro

// --- PWM (Timer1, phase-correct) ---
const uint16_t PWM_TOP  = 2000;              // 16 MHz / (2 x 2000) = 4 kHz. El duty va de 0 a 2000
const float    FRAC_PWM = 0.300;
const float    PWM_MAX  = PWM_TOP * FRAC_PWM;     // 600: tope de potencia (30 %)

// --- Reposo: zona muerta con histéresis ---
const long  TOL_ENTRA      = 4;              // [pulsos] entra en reposo con |error| <= 4 y el eje quieto
const long  TOL_SALE       = 8;              // [pulsos] despierta con |error| > 8
const float VEL_QUIETA_PPS = 200.0;          // [p/s] por debajo, el eje se considera quieto (0,7 rpm)

// --- Gravedad (apagada: K_GRAVEDAD = 0) ---
// PWM que sostiene el brazo en horizontal; el programa suma K_GRAVEDAD x cos(ángulo).
// PENDIENTE antes de activarla: sacar este término del corte por zumbido (sección 6),
// o el corte soltaría el brazo a los 0,3 s.
const float K_GRAVEDAD        = 0.0;
const float OFFSET_HORIZONTAL = 0.0;         // [grados] ángulo en que el brazo queda horizontal

// --- Protecciones ---
const uint16_t      ZUMBIDO_CICLOS = 100;    // 0,3 s empujando sin avanzar: se corta el PWM
const long          FUGA_PULSOS    = 720;    // el error crece 15 grados: motor apagado
const unsigned long TIMEOUT_COM    = 0;      // [ms] sin comandos: motor apagado. 0 = desactivado
                                             // (banco). Con el brazo montado: 500

// --- Golpes de par (MEJORA 44): corrigen los últimos pulsos con el 5x5 en reposo ---
const long    P44_EMAX   = 40;               // [pulsos] actúa con P44_TOL < |error| <= P44_EMAX
const long    P44_TOL    = 1;                // meta: |error| <= 1. Con 0 persigue dientes duros y empeora
const uint8_t P44_ESPERA = 70;               // ciclos de asentamiento tras cada golpe (210 ms)
const uint8_t P44_NMAX   = 12;               // golpes por destino, como máximo
const float   P44_AMAX   = 260.0;            // amplitud máxima de la prueba 'y', en PWM
const uint8_t P44_TAUMAX = 6;                // duración máxima de la prueba 'y', en ciclos
// Escalera medida en este banco (11-10-2026, 220 golpes): el primer golpe después de
// asentarse mueve según amplitud x duración: ~200 -> 1 pulso, ~320 -> 2, ~520 -> 3.
// Los golpes repetidos mueven solo el 28 %.
const uint8_t P44_NIV = 6;
const float   P44_LA[P44_NIV] = { 200, 160, 220, 260, 260, 260 };   // amplitud de cada peldaño, PWM
const uint8_t P44_LT[P44_NIV] = {   1,   2,   2,   2,   3,   4 };   // duración de cada peldaño, ciclos
const float    P44_A_SONDA   = 120.0;        // sonda: el primer golpe de cada destino
const uint8_t  P44_T_SONDA   = 1;
const uint8_t  P44_SECOS     = 3;            // golpes sin progreso antes de la retoma
const long     P44_CHICO     = 4;            // error inicial <= 4: la escalera no pasa de 260 x 2
const long     P44_EXCURSION = 60;           // [pulsos] si la etapa se aleja más que esto, se detiene
const uint16_t P44_CALMA     = 200;          // ciclos quieto antes de la sonda (600 ms). Recién llegado,
                                             // cualquier golpe patea de 15 a 25 pulsos
const float    P44_RETOMA_A  = 200.0;        // retoma: empuje sostenido para salir de un diente duro
const float    P44_RETOMA_A2 = 260.0;        // segundo intento de la retoma
const uint8_t  P44_RETOMA_C  = 45;           // ciclos de cada intento (45 + 45 < corte por zumbido)

// --- Asentamiento adaptable (MEJORA 45, comando 'ca') ---
// Datos crudos del 11-10-2026 (63 golpes): tras un golpe el pulso deja de cambiar a los
// 39 ms (mediana) y antes de 90 ms en 61 de 63. Con 'ca' la espera dura al menos P45_MIN
// y termina cuando el pulso no cambió en P45_QUIETO ciclos; el tope sigue en P44_ESPERA.
const uint8_t P45_MIN    = 20;               // 60 ms como mínimo
const uint8_t P45_QUIETO = 25;               // 75 ms sin cambio de pulso

// --- Aviso de fin de movimiento (#LISTO) ---
const uint16_t LISTO_QUIETO = 100;           // 300 ms sin cambio de pulso y nada pendiente

// --- Stream binario (comando 's') ---
const unsigned long STR_POST_MS    = 600;    // sin golpes: el stream sigue 0,6 s tras el reporte
const unsigned long LISTO_POST_MS  = 300;    // con golpes: sigue 0,3 s tras el aviso #LISTO
const unsigned long STR_TOPE_CP_MS = 6000;   // con golpes: tope si el aviso #LISTO no llega
const unsigned long STR_MAX_US     = 120000000UL;   // corte de seguridad: 120 s

// --- Impresión y captura ---
const unsigned long PRINT_MS = 50;           // una línea de estado cada 50 ms (20 por segundo)
const uint16_t      RAF_MAX  = 600;          // ciclos que guarda la captura 'b' (3,6 kB de RAM)
const float VEL_MAX_RPM = 40.0;              // velocidad nominal del motor: escala de la columna dE
const float VEL_MAX_PPS = VEL_MAX_RPM / 60.0 * 17280;   // 11 520 p/s
const float K_VEL_NORM  = 10.0 / VEL_MAX_PPS;

// --- Secuencia de pasos (comando 'e') ---
const unsigned long SEC_PERIODO_MS = 2000;   // un paso cada 2 s


// =============================================================================
// 2. ESTADO
// =============================================================================

// --- Encoder (lo cambia la interrupción) ---
volatile long    posi      = 0;              // posición en pulsos
volatile uint8_t estadoAnt = 0;              // estado anterior de los canales A y B

// --- Lazo ---
long  setpoint = 0;                          // destino, en pulsos
long  pos      = 0;                          // posición leída en este ciclo
long  posPrev  = 0;                          // posición del ciclo anterior
float velFilt  = 0;                          // velocidad filtrada, p/s
float dE       = 0;                          // -velocidad en escala +-10 (solo para mostrar)
float u5       = 0.0;                        // salida del difuso, PWM con signo
bool  enReposo = false;
bool  tablaOK  = true;                       // la tabla de reglas pasó la verificación de simetría
unsigned long lastLoop = 0;
unsigned long tCalcUlt = 0, tCalcMax = 0;    // tiempo de cálculo del lazo, us (comando 'm')

// --- Golpes de par ---
enum { F_ESPERA = 0, F_EMPUJE, F_ASIENTA, F_RETOMA };   // fases de la etapa
bool     pulsosOn   = false;                 // 'cp'
bool     asentAdapt = false;                 // 'ca'
uint8_t  p44Fase  = F_ESPERA;
uint8_t  p44Tau = 0, p44Esp = 0, p44N = 0;   // ciclos de empuje, ciclos de espera, golpes dados
float    p44A     = 0.0;                     // amplitud del golpe en curso, PWM con signo
long     p44Dest  = 0x7FFFFFFFL;             // destino para el que cuenta la etapa
uint8_t  p44Idx   = 0;                       // peldaño actual de la escalera
long     p44PvAnt = 0;                       // posición antes del último golpe
long     p44EAnt  = 0;                       // |error| antes del último golpe
long     p44E0    = 0;                       // |error| al empezar la etapa en este destino
uint16_t p44Quieto = 0;                      // ciclos seguidos en reposo y quieto
bool     p44Hubo  = false;                   // ya hubo un golpe para este destino
bool     p44Sonda = false;                   // el golpe anterior fue la sonda
uint8_t  p44Seco  = 0;                       // golpes seguidos sin progreso
bool     p44RetomaUsada = false;             // la retoma se usa una vez por destino
long     p44RetomaPv = 0;
long     p44Enganche = 0;                    // posición del primer golpe del destino
uint8_t  p45SinCambio = 0;                   // ciclos sin cambio de pulso en el asentamiento
long     p45PvUlt = 0;
// Prueba de identificación 'y'
uint8_t  yRestan = 0, yTau = 0, yK = 0;
float    yA = 0.0;
long     yPv0 = 0;

// --- Protecciones ---
bool     fuga = false;
uint16_t zumbCnt = 0;                        // ciclos seguidos con PWM y sin avance
long     zumbPv  = 0;
unsigned long ultimoComando = 0;
bool     avisoFailsafe = false;

// --- Movimiento en curso (para el reporte) ---
bool movEnCurso = false, movYaLlego = false;
unsigned long movT0 = 0, movTllego = 0;
long movPv0 = 0, movPvMax = 0, movPvMin = 0;
bool     listoAvisado = true;                // ya se imprimió #LISTO para este destino
uint16_t listoQuieto  = 0;
long     listoPv      = 0;

// --- Stream, captura e impresión ---
bool strArmado = false, strActivo = false;
bool strSecuencia = false;                   // el stream cubre una secuencia 'e' entera
uint16_t strSeq = 0;
unsigned long strT0 = 0, strFinMs = 0;
struct Rafaga { int16_t pv_rel; int16_t pwm; int16_t dE100; };
Rafaga   rafaga[RAF_MAX];
uint16_t rafN = 0;
bool     rafArmada = false;
long     rafPv0 = 0;
unsigned long ultPrint = 0;

// --- Secuencia de pasos ---
bool          secActiva = false;
uint8_t       secPaso = 0, secN = 0;
long          secP0 = 0, secDelta = 0;
unsigned long secT = 0;

// --- Comandos ---
char    rxBuf[16];
uint8_t rxLen = 0;


// =============================================================================
// 3. ENCODER
// =============================================================================

// Cuadratura x4: índice = (estado anterior << 2) | estado nuevo.
const int8_t QEM[16] = { 0, 1,-1, 0,
                        -1, 0, 0, 1,
                         1, 0, 0,-1,
                         0,-1, 1, 0 };

// Interrupción en cada flanco de A y de B. Lee los dos canales de una sola vez.
void readEncoder() {
  uint8_t p = PINE;
  uint8_t s = ((p & _BV(PE4)) ? 2 : 0) | ((p & _BV(PE5)) ? 1 : 0);
  posi += QEM[(estadoAnt << 2) | s];
  estadoAnt = s;
}


// =============================================================================
// 4. DIFUSO 5x5
// =============================================================================
// Sugeno de orden 0: cada regla entrega un PWM fijo y la salida es el promedio
// ponderado de las reglas activas (de 1 a 4), con el producto como «Y».
//
// Entradas: el error en pulsos y la velocidad filtrada en p/s (dE = -velocidad).
//   error: Z = trapecio de +-3 pulsos | NS y PS = pico en +-4 | NL y PL desde +-E5_GRANDE
//   dE   : Z = 0 | NS y PS = +-800 p/s | NL y PL desde +-3000 p/s
// El conjunto Z del error hace de banda muerta: dentro de +-3 pulsos la tabla pide 0.
//
// Las filas NL y PL están saturadas: «si estoy lejos, a fondo». Con la tabla del
// cuaderno el eje se quedaba en unos 800 p/s.

enum { NL = 0, NS, Z, PS, PL };              // etiquetas lingüísticas

const uint8_t T5[5][5] = {
  //  dE:    NL  NS  Z   PS  PL
  /* NL */ { NL, NL, NL, NL, NL },
  /* NS */ { NL, NS, NS, Z,  PS },
  /* Z  */ { NL, NS, Z,  PS, PL },
  /* PS */ { NS, Z,  PS, PS, PL },
  /* PL */ { PL, PL, PL, PL, PL },
};

// PWM de cada conjunto de salida. El arranque medido es 120 hacia + y 100 hacia -.
const float PWM_PS5 = 170.0;
const float SAL5[5] = { -PWM_MAX, -PWM_PS5, 0.0, PWM_PS5, PWM_MAX };

// Puntos de quiebre de cada entrada y la etiqueta de cada punto.
const float   E5_GRANDE = 400.0;
const float   E5_X[6] = { -E5_GRANDE, -4.0, -3.0, 3.0, 4.0, E5_GRANDE };
const uint8_t E5_L[6] = { NL, NS, Z, Z, PS, PL };
const float   D5_X[5] = { -3000.0, -800.0, 0.0, 800.0, 3000.0 };
const uint8_t D5_L[5] = { NL, NS, Z, PS, PL };

// Los conjuntos suman 1, así que a lo sumo hay 2 activos: el de la izquierda
// (c1, con grado m1) y el de la derecha (c2, con grado 1 - m1).
void fuzzificar5(float x, const float *xs, const uint8_t *lab, uint8_t n,
                 uint8_t &c1, float &m1, uint8_t &c2) {
  if (x <= xs[0])     { c1 = c2 = lab[0];     m1 = 1.0; return; }
  if (x >= xs[n - 1]) { c1 = c2 = lab[n - 1]; m1 = 1.0; return; }
  uint8_t k = 0;
  while (x > xs[k + 1]) k++;
  c1 = lab[k];
  c2 = lab[k + 1];
  m1 = (xs[k + 1] - x) / (xs[k + 1] - xs[k]);
}

// e en pulsos (destino - posición), v en p/s. Devuelve el PWM con signo:
// positivo = RPWM = sube la posición.
float difuso5x5(float e, float v) {
  uint8_t e1, e2, d1, d2;
  float me, md;
  fuzzificar5(e,  E5_X, E5_L, 6, e1, me, e2);
  fuzzificar5(-v, D5_X, D5_L, 5, d1, md, d2);    // dE = -v con el destino fijo
  // los pesos ya suman 1: no hace falta dividir
  return        me  *        md  * SAL5[T5[e1][d1]]
       +        me  * (1.0 - md) * SAL5[T5[e1][d2]]
       + (1.0 - me) *        md  * SAL5[T5[e2][d1]]
       + (1.0 - me) * (1.0 - md) * SAL5[T5[e2][d2]];
}

// Una tabla de control de posición debe ser IMPAR: u(-e, -dE) = -u(e, dE).
// Si no lo es, el motor se comporta distinto de ida que de vuelta.
bool tablaImpar(const uint8_t *t, uint8_t n) {
  for (uint8_t i = 0; i < n; i++)
    for (uint8_t j = 0; j < n; j++)
      if (t[(n - 1 - i) * n + (n - 1 - j)] != (n - 1) - t[i * n + j]) return false;
  return true;
}


// =============================================================================
// 5. GOLPES DE PAR  (MEJORA 44 y 45)
// =============================================================================
// El 5x5 reposa dentro de +-4 pulsos y solo despierta con más de 8: nunca corrige
// los últimos pulsos. Esta etapa lo hace con el 5x5 en reposo: da un golpe corto de
// PWM, espera a que el eje se asiente, mide y repite hasta dejar |error| <= 1.
//
//   F_ESPERA  -> elige el próximo golpe (o no hace nada)
//   F_EMPUJE  -> aplica el golpe durante p44Tau ciclos
//   F_ASIENTA -> PWM en 0 mientras el eje se detiene
//   F_RETOMA  -> empuje sostenido para salir de un diente duro, una vez por destino
//
// Los contadores son sin signo: un decremento en 0 da la vuelta a 255 (pasó el
// 11-10-2026: 765 ms de empuje). Por eso cada decremento lleva su guarda.

// Peldaño inicial de la escalera según lo que falta.
uint8_t p44Base(long eAbs) {
  if (eAbs <= 1) return 0;                   // amplitud x duración ~200 -> ~1 pulso
  if (eAbs == 2) return 1;                   // ~320 -> ~2 pulsos
  return 2;                                  // ~520 -> ~3 pulsos
}

// Prueba 'y': dispara el siguiente golpe de lazo abierto cuando el eje está quieto.
void golpeDePrueba() {
  if (labs(pos) > LIMITE_MAX - 2000) {
    yRestan = 0;
    Serial.println(F("# Y ABORTADA: cerca del limite de recorrido"));
  } else if (fabs(velFilt) < VEL_QUIETA_PPS) {
    yPv0 = pos;
    p44A = yA; p44Tau = yTau; p44Fase = F_EMPUJE; yK++;
    ultimoComando = millis();
  }
}

// Etapa en lazo cerrado: decide si hace falta un golpe y cuál.
void golpeElegir() {
  long eP = setpoint - pos;

  // destino nuevo: la etapa empieza de cero
  if (setpoint != p44Dest) {
    p44Dest = setpoint; p44N = 0; p44Hubo = false;
    p44Sonda = false; p44Seco = 0; p44Quieto = 0; p44RetomaUsada = false;
  }

  // calma: cuenta los ciclos seguidos con el eje quieto
  if (fabs(velFilt) < VEL_QUIETA_PPS) {
    if (p44Quieto < 60000) p44Quieto++;
  } else p44Quieto = 0;

  bool hayQueGolpear = p44N < P44_NMAX && labs(eP) > P44_TOL && labs(eP) <= P44_EMAX &&
                       fabs(velFilt) < VEL_QUIETA_PPS &&
                       (p44Hubo || p44Quieto >= P44_CALMA);
  if (!hayQueGolpear) return;

  // progreso: el error bajó respecto del golpe anterior (el eje puede moverse
  // +-1 por rebote sin progresar)
  bool progreso = p44Hubo && (labs(eP) < p44EAnt);
  // vuelo: el último golpe saltó 8 pulsos o más (el salto de arranque es de 7 a 11)
  bool vuelo = p44Hubo && labs(pos - p44PvAnt) >= 8;
  bool chico = (p44Hubo && p44E0 <= P44_CHICO);

  // Se rinde si el error quedó peor que al empezar, o si un vuelo cruzó el destino
  // sin mejorarlo: el destino cae entre dos dientes y hoy no se alcanza.
  if (p44Hubo && (labs(eP) >= p44E0 + (chico ? 2 : 6) ||
                  (vuelo && labs(eP) >= p44E0))) {
    p44N = P44_NMAX;
    return;
  }

  if (!p44Hubo) {
    // primer golpe del destino: la sonda
    p44A   = (eP > 0) ? P44_A_SONDA : -P44_A_SONDA;
    p44Tau = P44_T_SONDA;
    p44Seco = 0;
    p44Sonda = true;
    p44E0  = labs(eP);
    p44Enganche = pos;
  } else if (p44Sonda) {
    // después de la sonda: el peldaño que corresponde al error
    p44Sonda = false;
    p44Idx  = p44Base(labs(eP));
    p44Seco = progreso ? 0 : 1;
    p44A   = (eP > 0) ? P44_LA[p44Idx] : -P44_LA[p44Idx];
    p44Tau = P44_LT[p44Idx];
  } else if (!progreso && p44Seco >= P44_SECOS && !p44RetomaUsada && !chico) {
    // retoma: la escalera se agotó en un diente duro. Empuje sostenido hasta que
    // el eje despegue; desde ahí los golpes vuelven a responder.
    p44RetomaUsada = true;
    p44A   = (eP > 0) ? P44_RETOMA_A : -P44_RETOMA_A;
    p44RetomaPv = pos;
    p44Esp = P44_RETOMA_C;
    p44Seco = 0;
    p44PvAnt = pos;
    p44EAnt  = labs(eP);
    p44Fase = F_RETOMA; p44N++;
    ultimoComando = millis();
  } else if (!progreso && p44Seco >= P44_SECOS) {
    p44N = P44_NMAX;                         // sin retoma disponible: se rinde
  } else {
    // escalera: con progreso vuelve al peldaño del error; sin progreso sube uno.
    // Con error inicial chico no pasa de 260 x 2: el 260 x 3 voló 7 pulsos.
    uint8_t tope = chico ? (uint8_t)(P44_NIV - 3) : (uint8_t)(P44_NIV - 1);
    if (progreso) { p44Idx = p44Base(labs(eP)); p44Seco = 0; }
    else {
      if (p44Idx < tope) p44Idx++;
      p44Seco++;
    }
    p44A   = (eP > 0) ? P44_LA[p44Idx] : -P44_LA[p44Idx];
    p44Tau = P44_LT[p44Idx];
  }

  // dispara el golpe elegido (la retoma ya arrancó; la rendición no dispara)
  if (p44Fase != F_RETOMA && p44N < P44_NMAX) {
    p44PvAnt = pos;
    p44EAnt  = labs(eP);
    p44Hubo  = true;
    p44Fase = F_EMPUJE; p44N++;
    ultimoComando = millis();
  }
}

// Termina el asentamiento. En la prueba 'y' informa cuánto movió el golpe.
void golpeFinAsentamiento() {
  p44Esp = 0;
  p44Fase = F_ESPERA;
  if (yRestan > 0) {
    long d = pos - yPv0;
    Serial.print(F("# Y "));    Serial.print(yK);
    Serial.print(F(" A="));     Serial.print(yA, 0);
    Serial.print(F(" tau="));   Serial.print(yTau);
    Serial.print(F(" delta=")); Serial.print(d);
    Serial.print(F(" pv="));    Serial.println(pos);
    yRestan--;
    if (yRestan == 0) {
      Serial.println(F("# Y FIN"));
      if (strActivo && !strSecuencia) strFinMs = millis() + STR_POST_MS;
    }
  }
}

// Paso de la etapa en cada ciclo. Puede reemplazar el PWM que pidió el difuso.
void golpesPaso(float &pwm) {
  if (!(pulsosOn || yRestan > 0 || p44Fase != F_ESPERA)) return;

  if (p44Fase == F_ESPERA) {
    if (yRestan > 0)                 golpeDePrueba();
    else if (pulsosOn && enReposo)   golpeElegir();
  }

  // tope absoluto: acota cualquier desboque de la etapa
  if (p44Fase != F_ESPERA && yRestan == 0 &&
      labs(pos - p44Enganche) > P44_EXCURSION) {
    p44Fase = F_ESPERA;
    p44N = P44_NMAX;
    pwm = 0;
  }

  // el conteo de quietud del asentamiento arranca al terminar el empuje
  if (p44Fase == F_EMPUJE || p44Fase == F_RETOMA) {
    p45SinCambio = 0; p45PvUlt = pos;
  }

  if (p44Fase == F_RETOMA) {
    // sostiene el empuje hasta que el eje despegue (2 pulsos o más)
    pwm = p44A;
    if (labs(pos - p44RetomaPv) >= 2) {
      p44Fase = F_ASIENTA; p44Esp = P44_ESPERA;
    } else if (--p44Esp == 0) {
      if (fabs(p44A) < P44_RETOMA_A2) {
        p44A = (p44A > 0) ? P44_RETOMA_A2 : -P44_RETOMA_A2;
        p44Esp = P44_RETOMA_C;               // segundo intento, más fuerte
      } else {
        p44Fase = F_ASIENTA; p44Esp = P44_ESPERA;
      }
    }
  } else if (p44Fase == F_EMPUJE) {
    pwm = p44A;
    if (p44Tau == 0 || --p44Tau == 0) { p44Fase = F_ASIENTA; p44Esp = P44_ESPERA; }
  } else if (p44Fase == F_ASIENTA && yRestan == 0 && !enReposo) {
    // un vuelo sacó al eje de la banda y el 5x5 despertó: se le deja la salida
    p44Fase = F_ESPERA;
  } else if (p44Fase == F_ASIENTA) {
    pwm = 0;                                 // si el eje aún gira, actúa el freno
    // MEJORA 45: con 'ca', la espera termina cuando el pulso ya no cambia
    if (pos != p45PvUlt) { p45PvUlt = pos; p45SinCambio = 0; }
    else if (p45SinCambio < 255) p45SinCambio++;
    bool yaQuieto = asentAdapt && yRestan == 0 &&
                    (uint8_t)(P44_ESPERA - p44Esp) >= P45_MIN &&
                    p45SinCambio >= P45_QUIETO;
    if (--p44Esp == 0 || yaQuieto) golpeFinAsentamiento();
  }
}

// Aviso de fin de movimiento: "#LISTO e=<error> n=<golpes>". Sale cuando no queda
// nada por hacer: 5x5 en reposo, ningún golpe en curso ni pendiente, y el pulso sin
// cambiar LISTO_QUIETO ciclos. Con golpes, cierra el stream LISTO_POST_MS después.
void avisarListo() {
  if (listoAvisado || yRestan != 0) return;
  if (pos != listoPv) { listoPv = pos; listoQuieto = 0; }
  else if (listoQuieto < 60000) listoQuieto++;
  long eL = setpoint - pos;
  bool etapaPend = pulsosOn && p44N < P44_NMAX &&
                   labs(eL) > P44_TOL && labs(eL) <= P44_EMAX;
  if (enReposo && p44Fase == F_ESPERA && !etapaPend && listoQuieto >= LISTO_QUIETO) {
    listoAvisado = true;
    Serial.print(F("#LISTO e="));  Serial.print(eL);
    Serial.print(F(" n="));        Serial.println(p44N);
    if (strActivo && !strSecuencia && pulsosOn) strFinMs = millis() + LISTO_POST_MS;
  }
}


// =============================================================================
// 6. PROTECCIONES
// =============================================================================
// Van después del control y de los golpes: cualquiera de las tres puede dejar el
// PWM en 0.

void proteger(float &pwm) {
  // --- Sin comandos (desactivada con TIMEOUT_COM = 0) ---
  if (TIMEOUT_COM > 0 && ultimoComando > 0 &&
      (millis() - ultimoComando) > TIMEOUT_COM) {
    pwm = 0;
    if (!avisoFailsafe) {
      Serial.println(F("# !! FAILSAFE: sin comandos, motor apagado"));
      avisoFailsafe = true;
    }
  } else if ((millis() - ultimoComando) < TIMEOUT_COM) {
    avisoFailsafe = false;
  }

  // --- Zumbido: PWM aplicado y el eje sin avanzar ---
  // Corta tras ZUMBIDO_CICLOS seguidos sin avanzar 2 pulsos: el motor solo zumbaría
  // y calentaría. Se rearma cuando el PWM vuelve a 0 o el eje se mueve.
  // PENDIENTE: no se rearma con un destino nuevo (en el STM32 ya lo hace).
  if (pwm != 0) {
    if (labs(pos - zumbPv) < 2) {
      if (zumbCnt < 60000) zumbCnt++;
    } else {
      zumbCnt = 0;
      zumbPv  = pos;
    }
  } else {
    zumbCnt = 0;
    zumbPv  = pos;
  }
  if (zumbCnt > ZUMBIDO_CICLOS) pwm = 0;

  // --- Fuga: el error crece en vez de bajar ---
  // Pasa con RPWM y LPWM cruzados o un signo invertido. Apaga hasta el próximo destino.
  if (movEnCurso && !fuga &&
      labs(setpoint - pos) > labs(setpoint - movPv0) + FUGA_PULSOS) {
    fuga = true;
    Serial.println(F("# !! FUGA: el error crece en vez de bajar. Motor apagado."));
    Serial.println(F("#    Revisar cableado RPWM/LPWM. Rearma con un comando nuevo."));
  }
  if (fuga) pwm = 0;
}


// =============================================================================
// 7. SALIDA AL PUENTE H
// =============================================================================
// Se escribe directo en OCR1A y OCR1B: analogWrite() desharía la configuración
// del Timer1. PWM positivo -> RPWM (OCR1B); negativo -> LPWM (OCR1A).

void pwmIniciar() {
  pinMode(PIN_RPWM, OUTPUT);
  pinMode(PIN_LPWM, OUTPUT);
  TCCR1A = _BV(COM1A1) | _BV(COM1B1);        // PWM no invertido en A y en B
  TCCR1B = _BV(WGM13)  | _BV(CS10);          // phase-correct con tope en ICR1, sin prescaler
  ICR1   = PWM_TOP;                          // fija la frecuencia: 4 kHz
  OCR1A  = 0;
  OCR1B  = 0;
}

void escribirPuente(float pwm) {
  if (pwm > 0) {
    OCR1A = 0;
    OCR1B = (uint16_t)fabs(pwm);
  } else if (pwm < 0) {
    OCR1B = 0;
    OCR1A = (uint16_t)fabs(pwm);
  } else if (fabs(velFilt) > VEL_QUIETA_PPS) {
    // Freno: las dos ramas al 100 % ponen el motor en corto y su propia fuerza
    // contraelectromotriz lo frena. PENDIENTE: solo actúa por encima de 200 p/s.
    OCR1A = PWM_TOP;
    OCR1B = PWM_TOP;
  } else {
    OCR1A = 0;                               // eje detenido: sin PWM
    OCR1B = 0;
  }
}


// =============================================================================
// 8. REGISTRO: STREAM, CAPTURA, IMPRESIÓN Y REPORTE
// =============================================================================
// Nada de esta sección cambia el control: solo muestra lo que pasó.

// El freno activo se registra como PWM 9999.
int16_t pwmParaRegistro(float pwm) {
  return (pwm == 0 && fabs(velFilt) > VEL_QUIETA_PPS) ? 9999 : (int16_t)pwm;
}

// Arma el stream: empieza con el próximo movimiento, secuencia o prueba 'y'.
void streamEmpezar(bool deSecuencia) {
  strArmado = false; strActivo = true; strSecuencia = deSecuencia;
  strSeq = 0; strFinMs = 0; strT0 = micros();
}

// Stream 's': una trama binaria de 16 bytes por ciclo, para medir en la PC.
//   A5 5A | secuencia u16 | t_us u32 | posición i32 | PWM i16 | marcas u8 | xor u8
// Con la secuencia y el xor la PC comprueba que no faltó ninguna muestra. t_us es el
// reloj del Arduino al empezar el ciclo. Son 5,3 kB/s, el 46 % del puerto.
// Marcas: bit 0 reposo | bit 1 fuga | bit 6 'cp' | bit 7 'ca'. Los bits 2, 4 y 5 van
// siempre en 1 (control 5x5), para que las tramas sean iguales a las de las campañas
// anteriores.
void streamEnviar(float pwm, unsigned long tCiclo) {
  if (!strActivo) return;
  uint8_t  b[16];
  uint32_t t  = tCiclo - strT0;
  int32_t  p  = (int32_t)pos;
  int16_t  u  = pwmParaRegistro(pwm);
  uint8_t  fl = (enReposo ? 1 : 0) | (fuga ? 2 : 0) | 0x34
              | (pulsosOn ? 64 : 0) | (asentAdapt ? 128 : 0);
  b[0] = 0xA5; b[1] = 0x5A;
  memcpy(&b[2], &strSeq, 2);
  memcpy(&b[4], &t, 4);
  memcpy(&b[8], &p, 4);
  memcpy(&b[12], &u, 2);
  b[14] = fl;
  uint8_t x = 0;
  for (uint8_t i = 2; i < 15; i++) x ^= b[i];
  b[15] = x;
  Serial.write(b, 16);
  strSeq++;
  bool fin = (strFinMs != 0 && millis() >= strFinMs) || (t > STR_MAX_US);
  if (fin) {
    strActivo = false; strSecuencia = false;
    Serial.print(F("\n#STREAM_FIN n="));
    Serial.println(strSeq);
  }
}

// Captura 'b': guarda cada ciclo del movimiento en RAM, como anillo de RAF_MAX.
void capturaGuardar(float pwm) {
  if (!(rafArmada && movEnCurso)) return;
  Rafaga &r = rafaga[rafN % RAF_MAX];
  r.pv_rel = (int16_t)(pos - rafPv0);
  r.pwm    = pwmParaRegistro(pwm);
  r.dE100  = (int16_t)(dE * 100.0);
  rafN++;
}

// Vuelca la captura con el motor ya quieto.
void capturaVolcar() {
  uint16_t n = (rafN < RAF_MAX) ? rafN : RAF_MAX;
  Serial.print(F("#RAFAGA n="));
  Serial.print(n);
  Serial.print(F(" de "));
  Serial.println(rafN);
  for (uint16_t i = rafN - n; i < rafN; i++) {
    Rafaga &r = rafaga[i % RAF_MAX];
    Serial.print(F("#R,"));
    Serial.print(i);         Serial.print(',');
    Serial.print(r.pv_rel);  Serial.print(',');
    Serial.print(r.pwm);     Serial.print(',');
    Serial.println(r.dE100);
  }
  Serial.println(F("#FIN"));
  rafArmada = false;
}

// Una línea de estado cada PRINT_MS. Sirve para mirar, no para medir: es 1 de cada
// 16 ciclos. Se suspende durante el stream.
void imprimirEstado(float pwm) {
  if (strActivo || (millis() - ultPrint) < PRINT_MS) return;
  ultPrint = millis();
  Serial.print(F("pos="));
  Serial.print(pos);
  Serial.print(F(" ("));
  Serial.print(pos * GRADOS_POR_PULSO, 2);
  Serial.print(F("gr)  sp="));
  Serial.print(setpoint);
  Serial.print(F("  err="));
  Serial.print(setpoint - pos);
  Serial.print(F(" ("));
  Serial.print((setpoint - pos) * GRADOS_POR_PULSO, 2);
  Serial.print(F("gr)  pwm="));
  Serial.print((int)pwm);
  Serial.print(F("  vel="));
  Serial.print(velFilt / PULSOS_VUELTA * 60.0, 1);
  Serial.print(F("rpm  dE="));
  Serial.print(dE, 2);
  Serial.print(F("  u5="));
  Serial.println((int)u5);
}

// Sigue el movimiento en curso y, al entrar en reposo, imprime el reporte: de dónde
// salió, hasta dónde se pasó y dónde quedó. Con golpes de par el reporte sale ANTES
// de los golpes; el final de verdad lo marca el aviso #LISTO.
void reportarMovimiento() {
  if (!movEnCurso) return;
  if (pos > movPvMax) movPvMax = pos;
  if (pos < movPvMin) movPvMin = pos;

  // primera llegada a la banda
  if (!movYaLlego && labs(setpoint - pos) <= TOL_ENTRA) {
    movYaLlego = true;
    movTllego  = millis();
  }
  if (!(enReposo && (millis() - movT0) > 250)) return;

  long errC = setpoint - pos;
  // sobrepaso: cuánto se pasó del destino en el sentido del viaje
  long extremo = (setpoint >= movPv0) ? movPvMax : movPvMin;
  long over    = (setpoint >= movPv0) ? (movPvMax - setpoint) : (setpoint - movPvMin);
  if (over < 0) over = 0;

  Serial.println(F("   ---------------------------------------------"));
  Serial.println(F("   CONTROL  : difuso 5x5 (PWM directo)"));
  Serial.print(F("   SALIO DE : "));
  Serial.print(movPv0);
  Serial.print(F(" pulsos = "));
  Serial.print(movPv0 * GRADOS_POR_PULSO, 3);
  Serial.println(F(" gr"));

  Serial.print(F("   OBJETIVO : "));
  Serial.print(setpoint);
  Serial.print(F(" pulsos = "));
  Serial.print(setpoint * GRADOS_POR_PULSO, 3);
  Serial.println(F(" gr"));

  Serial.print(F("   EXTREMO  : "));
  Serial.print(extremo);
  Serial.print(F(" pulsos = "));
  Serial.print(extremo * GRADOS_POR_PULSO, 3);
  Serial.print(F(" gr"));
  if (over > 0) {
    Serial.print(F("   <-- SOBREPASO "));
    Serial.print(over);
    Serial.print(F(" pulsos ("));
    Serial.print(over * GRADOS_POR_PULSO, 3);
    Serial.print(F(" gr)"));
  } else {
    Serial.print(F("   (sin sobrepaso)"));
  }
  Serial.println(F(""));

  Serial.print(F("   SE QUEDO : "));
  Serial.print(pos);
  Serial.print(F(" pulsos = "));
  Serial.print(pos * GRADOS_POR_PULSO, 3);
  Serial.print(F(" gr   |  error "));
  Serial.print(errC);
  Serial.print(F(" pulsos ("));
  Serial.print(errC * GRADOS_POR_PULSO, 3);
  Serial.println(F(" gr)"));

  Serial.print(F("   TIEMPO   : "));
  Serial.print((millis() - movT0) / 1000.0, 2);
  Serial.print(F(" s total"));
  if (movYaLlego) {
    Serial.print(F("   |  primera llegada "));
    Serial.print((movTllego - movT0) / 1000.0, 2);
    Serial.print(F(" s   |  asentamiento "));
    Serial.print((millis() - movTllego) / 1000.0, 2);
    Serial.print(F(" s"));
  }
  Serial.println(F(""));
  Serial.println(F("   ---------------------------------------------"));
  Serial.println(F(""));
  movEnCurso = false;

  // Cierre del stream. Sin golpes: 0,6 s después del reporte. Con golpes lo cierra
  // #LISTO y aquí solo se pone el tope. En una secuencia 'e', solo tras la vuelta final.
  if (strActivo && (!strSecuencia || !secActiva)) {
    if (!pulsosOn)          strFinMs = millis() + STR_POST_MS;
    else if (!listoAvisado) strFinMs = millis() + STR_TOPE_CP_MS;
  }

  if (rafArmada) capturaVolcar();
}


// =============================================================================
// 9. LAZO DE CONTROL
// =============================================================================
// Un ciclo completo, cada 3 ms. El orden importa: las protecciones mandan sobre los
// golpes, y los golpes sobre el difuso.

void cicloDeControl() {
  unsigned long tCiclo = micros();           // inicio del ciclo: reloj del stream y de 'm'

  // 1. Posición: copia atómica del contador que mueve la interrupción
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pos = posi;
  }

  // 2. Velocidad: diferencia de posición en un ciclo, con filtro de primer orden
  float velPPS = (float)(pos - posPrev) / DT;
  posPrev = pos;
  velFilt += ALFA_VEL * (velPPS - velFilt);
  dE = -velFilt * K_VEL_NORM;                // solo para la línea de estado y la captura
  if (dE >  10.0) dE =  10.0;
  if (dE < -10.0) dE = -10.0;

  // 3. Difuso 5x5: del error y la velocidad sale el PWM con signo
  u5 = tablaOK ? difuso5x5((float)(setpoint - pos), velFilt) : 0.0;
  if (fabs(u5) < 1.0) u5 = 0.0;

  // 4. Reposo: entra con el error dentro de TOL_ENTRA y el eje quieto; despierta
  //    cuando el error pasa de TOL_SALE. En reposo el difuso no empuja.
  long errAbs = labs(setpoint - pos);
  bool quieto = (fabs(velFilt) < VEL_QUIETA_PPS);
  if (enReposo) {
    if (errAbs > TOL_SALE) enReposo = false;
  } else {
    if (errAbs <= TOL_ENTRA && quieto) enReposo = true;
  }
  if (enReposo) u5 = 0;

  // 5. Tope de potencia
  float pwm = u5;
  if (pwm >  PWM_MAX) pwm =  PWM_MAX;
  if (pwm < -PWM_MAX) pwm = -PWM_MAX;

  // 6. Gravedad (apagada con K_GRAVEDAD = 0): sostiene el peso del brazo aunque
  //    el difuso pida 0
  if (K_GRAVEDAD != 0.0) {
    float theta = (pos * GRADOS_POR_PULSO - OFFSET_HORIZONTAL) * 0.0174533;
    pwm += K_GRAVEDAD * cos(theta);
    if (pwm >  PWM_MAX) pwm =  PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
  }

  // 7. Golpes de par para los últimos pulsos, y aviso de fin de movimiento
  golpesPaso(pwm);
  avisarListo();

  // 8. Protecciones: sin comandos, zumbido y fuga
  proteger(pwm);

  // 9. Salida al puente H
  escribirPuente(pwm);

  // 10. Registro
  capturaGuardar(pwm);
  streamEnviar(pwm, tCiclo);
  tCalcUlt = micros() - tCiclo;
  if (tCalcUlt > tCalcMax) tCalcMax = tCalcUlt;
  imprimirEstado(pwm);
  reportarMovimiento();
}


// =============================================================================
// 10. DESTINOS Y COMANDOS
// =============================================================================

// Fija un destino nuevo y prepara el reporte del movimiento.
void irA(long destino) {
  bool recortado = false;
  if (destino >  LIMITE_MAX) { destino =  LIMITE_MAX; recortado = true; }
  if (destino < -LIMITE_MAX) { destino = -LIMITE_MAX; recortado = true; }

  setpoint      = destino;
  ultimoComando = millis();
  fuga          = false;
  if (rafArmada) { rafN = 0; rafPv0 = pos; }
  if (strArmado) streamEmpezar(strSecuencia);
  movEnCurso    = true;
  movT0         = millis();
  movPv0        = pos;
  movPvMax      = pos;
  movPvMin      = pos;
  movYaLlego    = false;
  movTllego     = 0;
  listoAvisado  = false;
  listoQuieto   = 0;
  listoPv       = pos;

  Serial.println(F(""));
  Serial.print(F("--> DESTINO "));
  Serial.print(destino);
  Serial.print(F(" pulsos = "));
  Serial.print(destino * GRADOS_POR_PULSO, 3);
  Serial.print(F(" grados   (recorrido "));
  Serial.print((destino - pos) * GRADOS_POR_PULSO, 2);
  Serial.println(F(" gr)"));
  if (recortado) Serial.println(F("    (recortado al limite de recorrido)"));
}

void mostrarPos() {
  long p;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { p = posi; }
  Serial.print(F("POS: "));
  Serial.print(p);
  Serial.print(F(" pulsos = "));
  Serial.print(p * GRADOS_POR_PULSO, 3);
  Serial.print(F(" grados   (destino "));
  Serial.print(setpoint);
  Serial.print(F(" = "));
  Serial.print(setpoint * GRADOS_POR_PULSO, 3);
  Serial.println(F(" gr)"));
}

void mostrarAyuda() {
  Serial.println(F("---------------------------------------------------"));
  Serial.println(F(" COMANDOS"));
  Serial.println(F("   90g      ir a 90 grados"));
  Serial.println(F("   -45g     ir a -45 grados"));
  Serial.println(F("   1440     ir a 1440 pulsos"));
  Serial.println(F("   r+90g    avanzar 90 grados desde donde este"));
  Serial.println(F("   r-30g    retroceder 30 grados"));
  Serial.println(F("   z        poner la posicion actual a cero"));
  Serial.println(F("   p        mostrar posicion"));
  Serial.println(F("   cp       golpes de par para los ultimos pulsos (MEJORA 44)"));
  Serial.println(F("   ca       asentamiento adaptable tras cada golpe (MEJORA 45)"));
  Serial.println(F("   y A t n  n golpes de prueba de amplitud A y t ciclos"));
  Serial.println(F("   s        stream binario de cada ciclo (para el PC)"));
  Serial.println(F("   b        grabar cada ciclo del proximo movimiento"));
  Serial.println(F("   e        pasos de 12 gr cada 2 s hasta 360, luego vuelve a 0"));
  Serial.println(F("   e15      lo mismo con pasos de 15 gr (e30, e45, e90...)"));
  Serial.println(F("   x        detener la secuencia"));
  Serial.println(F("   m        tiempo de calculo del lazo (us)"));
  Serial.println(F("   ?        esta ayuda"));
  Serial.println(F(""));
  Serial.print  (F(" 1 vuelta = "));
  Serial.print(PULSOS_VUELTA);
  Serial.print(F(" pulsos   |   1 pulso = "));
  Serial.print(GRADOS_POR_PULSO, 4);
  Serial.println(F(" grados"));
  Serial.print  (F(" recorrido permitido: +-"));
  Serial.print(LIMITE_MAX);
  Serial.print(F(" pulsos (+-"));
  Serial.print(LIMITE_MAX * GRADOS_POR_PULSO, 0);
  Serial.println(F(" gr)"));
  Serial.println(F(" control: difuso 5x5, PWM directo"));
  Serial.println(F("---------------------------------------------------"));
}

// 'e' o 'e15': pasos de 12 (o 15...) grados cada SEC_PERIODO_MS hasta completar 360,
// y después vuelve al punto de partida en un solo movimiento. Un grado son 48 pulsos
// exactos, así que los pasos suman una vuelta justa.
void secuenciaEmpezar(char *txt) {
  long paso = (txt[1] >= '0' && txt[1] <= '9') ? atol(txt + 1) : 12;
  if (paso < 1 || paso > 180 || (360 % paso) != 0) {
    Serial.println(F("El paso debe dividir a 360 (ej.: e12, e15, e30, e45, e90)"));
    return;
  }
  secDelta  = paso * 48L;
  secN      = (uint8_t)(360 / paso);
  secP0     = setpoint;                      // punto de partida: el destino actual
  secPaso   = 0;
  secT      = millis() - SEC_PERIODO_MS;     // el primer paso sale ya
  secActiva = true;
  if (strArmado) streamEmpezar(true);        // con 's' antes: un stream para toda la secuencia
  Serial.print(F("SECUENCIA: "));
  Serial.print(secN);
  Serial.print(F(" pasos de "));
  Serial.print(paso);
  Serial.print(F(" gr cada "));
  Serial.print(SEC_PERIODO_MS / 1000.0, 1);
  Serial.print(F(" s desde "));
  Serial.print(secP0 * GRADOS_POR_PULSO, 1);
  Serial.println(F(" gr; al final vuelve al inicio de una vez. 'x' la detiene."));
}

// Avanza la secuencia sin bloquear el lazo. Se llama en cada vuelta de loop().
void secuenciaAvanzar() {
  if (!(secActiva && (millis() - secT) >= SEC_PERIODO_MS)) return;
  secT += SEC_PERIODO_MS;
  if (secPaso < secN) {
    secPaso++;
    Serial.print(F("\n=== PASO "));
    Serial.print(secPaso);
    Serial.print(F(" de "));
    Serial.println(secN);
    irA(secP0 + (long)secPaso * secDelta);
  } else {
    secActiva = false;
    Serial.println(F("\n=== VUELTA AL INICIO (fin de la secuencia)"));
    irA(secP0);
    // si la vuelta no llegara a reportar, el stream igual se cierra a los 8 s
    if (strActivo && strSecuencia) strFinMs = millis() + 8000;
  }
}

// 'y A t n': n golpes de lazo abierto de amplitud A (el signo da el sentido) y
// t ciclos, con asentamiento y reporte de cada uno. Sirve para identificar la
// escalera de los golpes en este banco.
void pruebaDeGolpes(char *txt) {
  char *q = txt + 1;
  long a  = strtol(q, &q, 10);
  long ta = strtol(q, &q, 10);
  long n  = strtol(q, &q, 10);
  if (n < 1) n = 5;
  if (labs(a) < 20 || labs(a) > (long)P44_AMAX ||
      ta < 1 || ta > P44_TAUMAX || n > 30) {
    Serial.println(F("Uso: y <A +-20..260> <tau 1..6> <n 1..30>"));
    return;
  }
  yA = (float)a; yTau = (uint8_t)ta; yRestan = (uint8_t)n; yK = 0;
  p44Fase = F_ESPERA;
  if (strArmado) streamEmpezar(false);       // con 's' antes: un stream para toda la prueba
  Serial.print(F("PULSOS DE PRUEBA: "));
  Serial.print(n); Serial.print(F(" x (A="));
  Serial.print(a); Serial.print(F(", tau="));
  Serial.print(ta); Serial.println(F(" ciclos)"));
}

// Destino numérico: '1440' son pulsos y '30g' son grados. El signo '-' es parte
// del número ('-30g' es ir a -30 grados). Con 'r' delante es relativo a la
// posición actual: r+500, r-15g.
void destinoNumerico(char *txt) {
  bool relativo = false;
  if (txt[0] == 'r' || txt[0] == 'R') {
    relativo = true;
    txt++;
  }
  bool enGrados = false;
  for (uint8_t i = 0; txt[i]; i++) {
    if (txt[i] == 'g' || txt[i] == 'G') { enGrados = true; txt[i] = '\0'; break; }
  }
  bool hayDigito = false;
  for (uint8_t i = 0; txt[i]; i++) {
    if (txt[i] >= '0' && txt[i] <= '9') { hayDigito = true; break; }
  }
  if (!hayDigito) {
    Serial.print(F("No entiendo: "));
    Serial.println(txt);
    Serial.println(F("Escribe ? para ver los comandos"));
    return;
  }

  long valor = atol(txt);
  long destino;
  if (enGrados) destino = (long)(valor / GRADOS_POR_PULSO);
  else          destino = valor;
  if (relativo) destino += pos;

  if (secActiva) {                           // una orden manual cancela la secuencia
    secActiva = false;
    Serial.println(F("SECUENCIA cancelada por un destino manual"));
  }
  irA(destino);
}

void procesarComando(char *txt) {
  char c = txt[0];
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';  // la letra del comando vale en mayúscula o minúscula

  if (c == '?') { mostrarAyuda(); return; }
  if (c == 'e') { secuenciaEmpezar(txt); return; }
  if (c == 'x') {
    if (secActiva) {
      secActiva = false;
      Serial.print(F("SECUENCIA detenida en el paso "));
      Serial.print(secPaso);
      Serial.print(F(" de "));
      Serial.println(secN);
    } else {
      Serial.println(F("No hay secuencia en curso"));
    }
    return;
  }
  if (c == 'm') {
    Serial.print(F("CALCULO del lazo: ultimo "));
    Serial.print(tCalcUlt);
    Serial.print(F(" us, maximo "));
    Serial.print(tCalcMax);
    Serial.print(F(" us de "));
    Serial.print(TS_US);
    Serial.print(F(" us de periodo ("));
    Serial.print(tCalcMax * 100.0 / TS_US, 1);
    Serial.println(F("%)"));
    tCalcMax = 0;
    return;
  }
  if (c == 'c') {
    if (txt[1] == 'p' || txt[1] == 'P') {
      pulsosOn = !pulsosOn;
      p44Fase = F_ESPERA; p44N = 0; p44Dest = 0x7FFFFFFFL; p44Hubo = false;
      p44Sonda = false; p44Seco = 0; p44Quieto = 0;
      Serial.print(F("ETAPA DE PULSOS (MEJORA 44): "));
      Serial.println(pulsosOn ? F("ENCENDIDA") : F("apagada"));
    } else if (txt[1] == 'a' || txt[1] == 'A') {
      asentAdapt = !asentAdapt;
      Serial.print(F("ASENTAMIENTO ADAPTABLE (MEJORA 45): "));
      Serial.println(asentAdapt ? F("ENCENDIDO") : F("apagado"));
    } else if (txt[1] == '3' || txt[1] == '7') {
      Serial.println(F("c3 y c7 no estan en este programa: ver ControlFuzzy1MotorDC_completo_20261212"));
    } else {
      Serial.println(F("CONTROL: difuso 5x5, PWM directo"));
    }
    return;
  }
  if (c == 'y') { pruebaDeGolpes(txt); return; }
  if (c == 's') {
    strArmado = true;
    Serial.println(F("STREAM armado: el proximo movimiento sale ciclo a ciclo"));
    return;
  }
  if (c == 'b') {
    rafArmada = true;
    Serial.println(F("CAPTURA armada: se graba el proximo movimiento"));
    return;
  }
  if (c == 'p') { mostrarPos(); return; }
  if (c == 'z') {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { posi = 0; }
    setpoint = 0; pos = 0; posPrev = 0; velFilt = 0; enReposo = true;
    fuga = false;
    secActiva = false;                       // un cero nuevo invalida la secuencia
    Serial.println(F("CERO establecido en la posicion actual"));
    return;
  }
  destinoNumerico(txt);
}

// Lee el puerto sin bloquear: un carácter por vuelta, y procesa la línea al llegar
// el salto de línea.
void leerPuerto() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r') {
    if (rxLen > 0) {
      rxBuf[rxLen] = '\0';
      procesarComando(rxBuf);
      rxLen = 0;
    }
  } else if (rxLen < sizeof(rxBuf) - 1) {
    rxBuf[rxLen++] = c;
  }
}


// =============================================================================
// 11. ARRANQUE
// =============================================================================

void setup() {
  pwmIniciar();
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  Serial.begin(115200);

  // cuadratura x4: interrupción en los dos canales y en los dos flancos
  estadoAnt = ((PINE & _BV(PE4)) ? 2 : 0) | ((PINE & _BV(PE5)) ? 1 : 0);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), readEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), readEncoder, CHANGE);

  // Si la tabla de reglas no es impar, el difuso queda en 0: el motor no se mueve.
  tablaOK = tablaImpar(&T5[0][0], 5);

  delay(300);
  Serial.println(F(""));
  Serial.println(F("==================================================="));
  Serial.println(F(" CONTROL DIFUSO DE POSICION - listo"));
  Serial.println(F(" Motor CQRobot 270:1 | encoder x4 | BTS7960"));
  Serial.println(tablaOK ? F(" tabla 5x5: simetrica (OK)")
                         : F(" !! TABLA 5x5 NO SIMETRICA: el difuso queda en 0"));
  Serial.println(F("==================================================="));
  mostrarAyuda();
  Serial.println(F("Escribe un destino y pulsa ENTER."));
  Serial.println(F(""));
}


// =============================================================================
// 12. BUCLE PRINCIPAL
// =============================================================================

void loop() {
  leerPuerto();
  secuenciaAvanzar();

  // Período fijo: el ciclo de control corre cada TS_US exactos. Sumar TS_US (en vez
  // de copiar el reloj) evita la deriva; si se perdieron más de 4 ciclos, resincroniza.
  unsigned long ahora = micros();
  if ((unsigned long)(ahora - lastLoop) < TS_US) return;
  lastLoop += TS_US;
  if ((unsigned long)(ahora - lastLoop) > TS_US * 4) lastLoop = ahora;

  cicloDeControl();
}
