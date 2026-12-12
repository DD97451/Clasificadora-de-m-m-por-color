/*
 * Firmware para Arduino Nano (ATmega328P - Old Bootloader)
 * -------------------------------------------------------------------------
 * Comunicación: Configurado para operar mediante conexión USB. El módulo
 *               Bluetooth integrado en la placa permanece deshabilitado.
 *
 * ADVERTENCIA DE CONEXIÓN:
 * Para garantizar un funcionamiento correcto y sin fallos, NO conectar el
 * cable de alimentación de la línea 5V_LOGICO al pin 5V del Arduino Nano.
 */

// =====================================================================
//  Clasificadora de M&M por colores — comunicación por USB Serial
//  Diseño Mecatrónico I · Unipamplona
//
//  Versión para la interfaz (gemelo digital "Interfaz Clasificadora"): es funcionando_2.ino
//  con líneas extra que la interfaz lee para llenar su apartado de calibración:
//    CALD=COLOR,n,%R,%G,%B,C (milésimas)  VASOS=a1..a6  ANGS=grados  OFF=r,g,b  AMB=r,g,b,c
//    PASO=0|1  y  CONFIG (pide todo eso de una vez).
//  Se puede seguir usando igual desde el Monitor Serial por USB (9600 baudios):
//    AMBIENTE             lectura continua (G=guardar resta, CERO=reset, STOP=salir)
//    OFFSET r g b         fija manualmente la resta de R, G, B (OFFSET 0 = reiniciar)
//    CAL ROJO             calibra un color y lo guarda en la EEPROM
//    SET ROJO %R %G %B C  edita manualmente %R %G %B y C de un solo color
//    VASO ROJO 45         cambia, guarda y prueba el ángulo de un vaso (0-180)
//    VER                  muestra la calibración guardada
//    BORRAR ROJO          borra un color   ·  BORRAR TODO  borra todo
//    LEER                 lleva el disco al sensor y dice qué color ve
//    SENSOR 85            cambia, guarda y prueba el ángulo del sensor (0-180)
//    PASO                 activa/desactiva esperar S antes de mandar cada dulce al vaso
//    START                empieza a clasificar (PAUSA / STOP para pausar o parar)
//    RESET                rearma la máquina tras liberar la parada de emergencia (D2)
//    AYUDA                muestra esta lista
//  Colores: MARRON (o CAFE) NARANJA ROJO VERDE AZUL AMARILLO VACIO
//  VACIO = el hueco del disco sin dulce: sirve para detectar que la tolva se acabó.
// =====================================================================
#include <Servo.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_TCS34725.h>

// ================= PINES =================
const uint8_t PIN_EMERG = 2;   // Botón de parada de emergencia (INT0, a GND con INPUT_PULLUP)
const uint8_t PIN_VIB   = 3;   // Motor vibrador (por Q1)
const uint8_t PIN_LED   = 4;   // LED verde: encendido en marcha, parpadeo 2 Hz en emergencia
const uint8_t PIN_LUZ   = 7;   // LEDs blancos (por Q2)
const uint8_t PIN_DISCO = 9;   // Servo del disco
const uint8_t PIN_RAMPA = 10;  // Servo de la rampa

// ================= PARADA DE EMERGENCIA =================
// false = botón NA (normalmente abierto) entre D2 y GND -> se activa en LOW.
// true  = seta industrial NC (normalmente cerrada) entre D2 y GND -> se activa en HIGH.
const bool     EMERG_NC       = false;
// IEC 60073 banda rápida de emergencia/alarma (1.4 - 2.8 Hz): 2 Hz = 250 ms ON / 250 ms OFF
const uint16_t EMERG_BLINK_MS = 250;
volatile bool  paroEmergencia = false;

// Prender los LEDs blancos antes de leer y esperar 1 segundo para estabilizar.
const bool     LUZ_AL_SENSAR = true;
const uint16_t LUZ_ESTAB_MS  = 1000;  // 1 segundo prendidos antes de iniciar la medición

// ================= VIBRADOR =================
const uint8_t  VIB_PWM         = 220;  // fuerza 0-255 (255 = 9 V completos)
const uint16_t VIB_ARRANQUE_MS = 250;  // golpe inicial al 100 % para arrancar

// ================= DISCO =================
const int ANG_CARGA      = 150;  // Disco en la tolva
int       angSensor      = 80;   // Disco debajo del TCS34725 (configurable con SENSOR)
const int ANG_SOLTAR     = 30;   // Disco soltando el dulce
const int      OSC_AMPLITUD = 8;   // oscilación al recoger (grados a cada lado)
const uint8_t  OSC_VECES    = 6;
const uint16_t OSC_MS       = 90;
const uint8_t  MS_PASO_DISCO = 15;  // movimiento suave: 1 grado cada 15 ms

// ================= RAMPA =================
int angRampa[6] = {
  5,    // MARRON
  22,   // NARANJA
  40,   // ROJO
  58,   // VERDE
  74,   // AZUL
  95    // AMARILLO
};
const int      RAMPA_OSC_GRADOS = 3;     // mini vibración en el vaso
const uint8_t  RAMPA_OSC_VECES  = 5;
const uint16_t RAMPA_OSC_MS     = 60;
const uint16_t RAMPA_ESPERA_MS  = 1000;  // quieta en el vaso para que el dulce caiga

// ================= CLASIFICACIÓN =================
const uint8_t  DIV_BRILLO      = 4;   // cuánto pesa el brillo (C): más alto = pesa menos
const uint16_t UMBRAL_DUDOSO   = 60;  // distancia (en milésimas) a partir de la cual avisa "DUDOSO"
const uint8_t  VACIOS_ANTIATASCO = 3;   // huecos vacíos seguidos -> ráfaga anti-atasco
const uint8_t  VACIOS_FALLA      = 2;   // intentos extra tras la ráfaga -> "tolva vacía"
const uint16_t T_ANTIATASCO      = 1500;  // ms de la ráfaga larga del vibrador
const uint8_t  MAX_PESO        = 20;  // a partir de 20 muestras, cada nueva sigue contando un 5 %

enum ColorID { MARRON = 0, NARANJA, ROJO, VERDE, AZUL, AMARILLO, VACIO, N_CLASES };
const char* const NOMBRE[N_CLASES] = {
  "MARRON", "NARANJA", "ROJO", "VERDE", "AZUL", "AMARILLO", "VACIO"
};

// ================= EEPROM =================
// Calibración: 200-263 | Sensor: 280-282 | Offset: 290-296 | Vasos rampa: 300-312
const int     EE_MARCA_DIR       = 200;
const uint8_t EE_MARCA           = 0xC7;
const int     EE_CAL_DIR         = 201;
const int     EE_ANG_MARCA_DIR   = 280;
const uint8_t EE_ANG_MARCA       = 0xA5;
const int     EE_ANG_DIR         = 281;
const int     EE_OFF_MARCA_DIR   = 290;
const uint8_t EE_OFF_MARCA       = 0x5B;
const int     EE_OFF_DIR         = 291;
const int     EE_RAMPA_MARCA_DIR = 300;
const uint8_t EE_RAMPA_MARCA     = 0x6D;
const int     EE_RAMPA_DIR       = 301;

struct Lectura {                 // lo que mide el sensor (ya con resta de ambiente)
  uint16_t r, g, b, c;           // valores netos de R, G, B y brillo C
  uint16_t rn, gn, bn;           // proporción de cada color en milésimas (suman 1000)
};

struct Cal {                     // lo que se guarda por color
  uint16_t rn, gn, bn;           // promedio de las proporciones
  uint16_t c;                    // promedio del brillo
  uint8_t  n;                    // cuántas muestras lleva
};

struct OffsetRGB {               // valores de ambiente a restar a R, G y B
  uint16_t r, g, b;
};

Cal cal[N_CLASES];
OffsetRGB off = {0, 0, 0};
bool modoPaso = false;
char linea[40];

Servo servoDisco;
Servo servoRampa;
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

// ===================================================================
//  PARADA DE EMERGENCIA
// ===================================================================
inline bool botonEmergenciaActivo() {
  bool nivel = digitalRead(PIN_EMERG);
  return EMERG_NC ? (nivel == HIGH) : (nivel == LOW);
}

void isrEmergencia() {
  if (botonEmergenciaActivo()) {
    paroEmergencia = true;
    digitalWrite(PIN_VIB, LOW);
    digitalWrite(PIN_LUZ, LOW);
  }
}

void servosOn() {
  if (paroEmergencia) return;
  if (!servoDisco.attached()) servoDisco.attach(PIN_DISCO);
  if (!servoRampa.attached()) servoRampa.attach(PIN_RAMPA);
}

void servosOff() {
  servoDisco.detach();
  servoRampa.detach();
}

bool hayEmergencia() {
  if (paroEmergencia || botonEmergenciaActivo()) {
    paroEmergencia = true;
    digitalWrite(PIN_VIB, LOW);
    digitalWrite(PIN_LUZ, LOW);
    servosOff();
    return true;
  }
  return false;
}

// Reemplaza delay() para abortar al instante si se activa la emergencia
bool esperarMs(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) {
    if (hayEmergencia()) return false;
  }
  return true;
}

// ===================================================================
//  EEPROM
// ===================================================================
void guardarCal(uint8_t i) {
  EEPROM.put(EE_CAL_DIR + i * sizeof(Cal), cal[i]);
}

void borrarCal(uint8_t i) {
  cal[i] = Cal{0, 0, 0, 0, 0};
  guardarCal(i);
}

void cargarCal() {
  if (EEPROM.read(EE_MARCA_DIR) != EE_MARCA) {
    for (uint8_t i = 0; i < N_CLASES; i++) borrarCal(i);
    EEPROM.write(EE_MARCA_DIR, EE_MARCA);
    Serial.println(F("EEPROM nueva: calibracion vacia."));
    return;
  }
  for (uint8_t i = 0; i < N_CLASES; i++) EEPROM.get(EE_CAL_DIR + i * sizeof(Cal), cal[i]);
}

void guardarAngSensor() {
  EEPROM.write(EE_ANG_MARCA_DIR, EE_ANG_MARCA);
  EEPROM.put(EE_ANG_DIR, angSensor);
}

void cargarAngSensor() {
  if (EEPROM.read(EE_ANG_MARCA_DIR) == EE_ANG_MARCA) {
    int v;
    EEPROM.get(EE_ANG_DIR, v);
    if (v >= 0 && v <= 180) angSensor = v;
  }
}

void guardarOffset() {
  EEPROM.write(EE_OFF_MARCA_DIR, EE_OFF_MARCA);
  EEPROM.put(EE_OFF_DIR, off);
}

void cargarOffset() {
  if (EEPROM.read(EE_OFF_MARCA_DIR) == EE_OFF_MARCA) {
    EEPROM.get(EE_OFF_DIR, off);
  }
}

void guardarAngRampa() {
  EEPROM.write(EE_RAMPA_MARCA_DIR, EE_RAMPA_MARCA);
  EEPROM.put(EE_RAMPA_DIR, angRampa);
}

void cargarAngRampa() {
  if (EEPROM.read(EE_RAMPA_MARCA_DIR) == EE_RAMPA_MARCA) {
    int tmp[6];
    EEPROM.get(EE_RAMPA_DIR, tmp);
    for (uint8_t i = 0; i < VACIO; i++) {
      if (tmp[i] >= 0 && tmp[i] <= 180) angRampa[i] = tmp[i];
    }
  }
}

uint8_t coloresCalibrados() {
  uint8_t k = 0;
  for (uint8_t i = 0; i < VACIO; i++) if (cal[i].n > 0) k++;
  return k;
}

// ===================================================================
//  ÓRDENES POR USB SERIAL
// ===================================================================
bool leerLinea() {
  static uint8_t n = 0;
  static uint32_t tUlt = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    tUlt = millis();
    if (ch == '\n' || ch == '\r') {
      if (n == 0) continue;
      linea[n] = '\0'; n = 0;
      return true;
    }
    if (n < sizeof(linea) - 1) linea[n++] = toupper(ch);
  }
  if (n > 0 && millis() - tUlt >= 200) {
    linea[n] = '\0'; n = 0;
    return true;
  }
  return false;
}

bool leerPermil(char*& p, uint16_t& out) {
  while (*p == ' ') p++;
  if (!isdigit(*p)) return false;
  uint32_t ent = 0;
  while (isdigit(*p)) { ent = ent * 10UL + (*p - '0'); p++; }
  uint8_t dec = 0;
  if (*p == '.' || *p == ',') {
    p++;
    if (isdigit(*p)) { dec = *p - '0'; p++; }
    while (isdigit(*p)) p++;
  }
  if (ent > 100) return false;
  uint32_t v = ent * 10UL + dec;
  if (v > 1000) return false;
  out = (uint16_t)v;
  return true;
}

// Devuelve false si se activó parada de emergencia mientras esperaba orden
bool esperarLinea() {
  servosOff();
  uint32_t t = millis();
  bool led = false;
  while (!leerLinea()) {
    if (hayEmergencia()) { digitalWrite(13, LOW); return false; }
    if (millis() - t >= 500) { t += 500; led = !led; digitalWrite(13, led); }
  }
  digitalWrite(13, LOW);
  servosOn();
  return true;
}

int8_t buscarColor(const char* s) {
  if (strstr(s, "CAFE")) return MARRON;
  for (uint8_t i = 0; i < N_CLASES; i++) if (strstr(s, NOMBRE[i])) return i;
  return -1;
}

// ===================================================================
//  MOVIMIENTOS
// ===================================================================
int angDisco = ANG_CARGA;

void discoA(int g) {
  if (hayEmergencia()) return;
  servoDisco.write(g);
  angDisco = g;
}

bool moverDiscoSuave(int destino) {
  while (angDisco != destino) {
    if (hayEmergencia()) return false;
    angDisco += (destino > angDisco) ? 1 : -1;
    servoDisco.write(angDisco);
    if (!esperarMs(MS_PASO_DISCO)) return false;
  }
  return true;
}

bool recogerConOscilacion() {
  discoA(ANG_CARGA);
  if (!esperarMs(300)) return false;
  digitalWrite(PIN_VIB, HIGH);
  if (!esperarMs(VIB_ARRANQUE_MS)) return false;
  analogWrite(PIN_VIB, VIB_PWM);
  for (uint8_t k = 0; k < OSC_VECES; k++) {
    discoA(ANG_CARGA - OSC_AMPLITUD); if (!esperarMs(OSC_MS)) return false;
    discoA(ANG_CARGA + OSC_AMPLITUD); if (!esperarMs(OSC_MS)) return false;
  }
  discoA(ANG_CARGA);
  if (!esperarMs(150)) return false;
  digitalWrite(PIN_VIB, LOW);
  return esperarMs(300);
}

bool llevarAlSensor() {
  if (!moverDiscoSuave(angSensor)) return false;
  return esperarMs(300);
}

bool rafagaAntiatasco() {
  discoA(ANG_CARGA);
  if (hayEmergencia()) return false;
  digitalWrite(PIN_VIB, HIGH);
  uint32_t t = millis();
  while (millis() - t < T_ANTIATASCO) {
    discoA(ANG_CARGA - OSC_AMPLITUD - 4); if (!esperarMs(OSC_MS)) return false;
    discoA(ANG_CARGA + OSC_AMPLITUD + 4 > 180 ? 180 : ANG_CARGA + OSC_AMPLITUD + 4);
    if (!esperarMs(OSC_MS)) return false;
  }
  discoA(ANG_CARGA);
  digitalWrite(PIN_VIB, LOW);
  return esperarMs(300);
}

bool vibrarRampa(int angVaso) {
  uint32_t inicio = millis();
  int bajo = angVaso - RAMPA_OSC_GRADOS;  if (bajo < 0) bajo = 0;
  int alto = angVaso + RAMPA_OSC_GRADOS;  if (alto > 180) alto = 180;
  for (uint8_t k = 0; k < RAMPA_OSC_VECES; k++) {
    if (hayEmergencia()) return false;
    servoRampa.write(bajo); if (!esperarMs(RAMPA_OSC_MS)) return false;
    servoRampa.write(alto); if (!esperarMs(RAMPA_OSC_MS)) return false;
  }
  if (hayEmergencia()) return false;
  servoRampa.write(angVaso);
  while (millis() - inicio < RAMPA_ESPERA_MS) {
    if (hayEmergencia()) return false;
  }
  return true;
}

bool depositar(uint8_t color) {
  if (hayEmergencia()) return false;
  servoRampa.write(angRampa[color]);
  if (!esperarMs(450)) return false;
  if (!moverDiscoSuave(ANG_SOLTAR)) return false;
  if (!esperarMs(300)) return false;
  return vibrarRampa(angRampa[color]);
}

// ===================================================================
//  SENSOR Y RESTA DE AMBIENTE
// ===================================================================
bool leerCrudo(uint16_t& rOut, uint16_t& gOut, uint16_t& bOut, uint16_t& cOut) {
  uint32_t sR = 0, sG = 0, sB = 0, sC = 0;
  uint16_t r, g, b, c;
  for (uint8_t k = 0; k < 3; k++) {
    if (hayEmergencia()) return false;
    tcs.getRawData(&r, &g, &b, &c);
    sR += r; sG += g; sB += b; sC += c;
  }
  rOut = sR / 3; gOut = sG / 3; bOut = sB / 3; cOut = sC / 3;
  return true;
}

void aplicarOffset(uint16_t rRaw, uint16_t gRaw, uint16_t bRaw, uint16_t cRaw, Lectura& L) {
  L.r = (rRaw > off.r) ? (rRaw - off.r) : 0;
  L.g = (gRaw > off.g) ? (gRaw - off.g) : 0;
  L.b = (bRaw > off.b) ? (bRaw - off.b) : 0;
  L.c = cRaw;
  uint32_t suma = (uint32_t)L.r + L.g + L.b;
  if (suma == 0) suma = 1;
  L.rn = (uint32_t)L.r * 1000UL / suma;
  L.gn = (uint32_t)L.g * 1000UL / suma;
  L.bn = (uint32_t)L.b * 1000UL / suma;
}

bool leerSensor(Lectura& L) {
  if (hayEmergencia()) return false;
  if (LUZ_AL_SENSAR) {
    digitalWrite(PIN_LUZ, HIGH);
    if (!esperarMs(LUZ_ESTAB_MS)) return false;
  }
  uint16_t rRaw, gRaw, bRaw, cRaw;
  bool ok = leerCrudo(rRaw, gRaw, bRaw, cRaw);
  if (LUZ_AL_SENSAR) digitalWrite(PIN_LUZ, LOW);
  if (!ok) return false;
  aplicarOffset(rRaw, gRaw, bRaw, cRaw, L);
  return true;
}

void imprimirPermil(uint16_t v) {
  Serial.print(v / 10); Serial.print('.'); Serial.print(v % 10);
}

void imprimirOffset() {
  Serial.print(F("Offset ambiente -> R:")); Serial.print(off.r);
  Serial.print(F(" G:")); Serial.print(off.g);
  Serial.print(F(" B:")); Serial.println(off.b);
  Serial.print(F("OFF=")); Serial.print(off.r); Serial.print(',');   // para la interfaz
  Serial.print(off.g); Serial.print(','); Serial.println(off.b);
}

// ---- líneas cortas para la interfaz (una por dato, fáciles de leer) ----
void enviarCalColor(uint8_t i) {
  Serial.print(F("CALD=")); Serial.print(NOMBRE[i]);
  Serial.print(','); Serial.print(cal[i].n);
  Serial.print(','); Serial.print(cal[i].rn);
  Serial.print(','); Serial.print(cal[i].gn);
  Serial.print(','); Serial.print(cal[i].bn);
  Serial.print(','); Serial.println(cal[i].c);
}

void enviarVasos() {
  Serial.print(F("VASOS="));
  for (uint8_t i = 0; i < VACIO; i++) { if (i) Serial.print(','); Serial.print(angRampa[i]); }
  Serial.println();
}

void enviarAngSensor() {
  Serial.print(F("ANGS=")); Serial.println(angSensor);
}

void enviarConfig() {                       // todo lo que muestra el apartado de calibración
  for (uint8_t i = 0; i < N_CLASES; i++) enviarCalColor(i);
  enviarVasos();
  enviarAngSensor();
  Serial.print(F("OFF=")); Serial.print(off.r); Serial.print(',');
  Serial.print(off.g); Serial.print(','); Serial.println(off.b);
  Serial.print(F("PASO=")); Serial.println(modoPaso ? 1 : 0);
}

void imprimirAngRampa() {
  Serial.println(F("--- Angulos de los vasos (rampa) ---"));
  for (uint8_t i = 0; i < VACIO; i++) {
    Serial.print(NOMBRE[i]); Serial.print(F(": "));
    Serial.println(angRampa[i]);
  }
  enviarVasos();
}

void imprimirLectura(const Lectura& L) {
  Serial.print(F("R:")); Serial.print(L.r);
  Serial.print(F(" G:")); Serial.print(L.g);
  Serial.print(F(" B:")); Serial.print(L.b);
  Serial.print(F(" C:")); Serial.print(L.c);
  Serial.print(F(" | %R:")); imprimirPermil(L.rn);
  Serial.print(F(" %G:")); imprimirPermil(L.gn);
  Serial.print(F(" %B:")); imprimirPermil(L.bn);
  Serial.println();
}

int8_t clasificar(const Lectura& L, uint16_t& distancia) {
  int8_t mejorId = -1;
  uint32_t mejor = 0xFFFFFFFFUL;
  for (uint8_t i = 0; i < N_CLASES; i++) {
    if (cal[i].n == 0) continue;
    int32_t dr = (int32_t)L.rn - cal[i].rn;
    int32_t dg = (int32_t)L.gn - cal[i].gn;
    int32_t db = (int32_t)L.bn - cal[i].bn;
    int32_t ref = cal[i].c > 0 ? cal[i].c : 1;
    int32_t dc = ((int32_t)L.c - (int32_t)cal[i].c) * 1000L / ref / DIV_BRILLO;
    if (dc > 1000) dc = 1000;
    if (dc < -1000) dc = -1000;
    uint32_t d = (uint32_t)(dr * dr) + (uint32_t)(dg * dg) + (uint32_t)(db * db) + (uint32_t)(dc * dc);
    if (d < mejor) { mejor = d; mejorId = i; }
  }
  distancia = (mejorId >= 0) ? (uint16_t)sqrt((float)mejor) : 0;
  return mejorId;
}

// ===================================================================
//  MENSAJES PARA LA INTERFAZ
// ===================================================================
void fase(const __FlashStringHelper* f) {
  Serial.print(F("FASE:")); Serial.println(f);
}

int8_t enviarColor(const Lectura& L, uint16_t& d) {
  int8_t id = clasificar(L, d);
  Serial.print(F("COLOR=")); Serial.print(id < 0 ? "?" : NOMBRE[id]);
  Serial.print(F(";RGB=")); Serial.print(L.r); Serial.print(','); Serial.print(L.g); Serial.print(','); Serial.print(L.b);
  Serial.print(F(";PCT=")); Serial.print(L.rn); Serial.print(','); Serial.print(L.gn); Serial.print(','); Serial.print(L.bn);
  Serial.print(F(";C=")); Serial.print(L.c);
  Serial.print(F(";D=")); Serial.print(d);
  if (id >= 0 && d > UMBRAL_DUDOSO) Serial.print(F(";DUDOSO=1"));
  Serial.println();
  return id;
}

void enviarCuenta(const uint16_t cuenta[]) {
  Serial.print(F("CNT="));
  for (uint8_t i = 0; i < VACIO; i++) { if (i) Serial.print(','); Serial.print(cuenta[i]); }
  Serial.println();
}

// Bloqueo de seguridad: corta todo y parpadea PIN_LED a 2 Hz (IEC 60073) hasta liberar D2 y recibir RESET
void manejarEmergencia() {
  digitalWrite(PIN_VIB, LOW);
  digitalWrite(PIN_LUZ, LOW);
  digitalWrite(13, LOW);
  servosOff();

  Serial.println(F("EVT=E00,PARADA DE EMERGENCIA ACTIVADA"));
  fase(F("EMERGENCIA"));
  Serial.println(F("Todo detenido. Libera el boton (D2) y envia RESET para volver a REPOSO."));

  uint32_t tBlink = millis();
  bool ledEstado = true;
  digitalWrite(PIN_LED, HIGH);

  for (;;) {
    if (millis() - tBlink >= EMERG_BLINK_MS) {
      tBlink = millis();
      ledEstado = !ledEstado;
      digitalWrite(PIN_LED, ledEstado);
    }

    if (leerLinea()) {
      if (strcmp(linea, "RESET") == 0 || strcmp(linea, "REARME") == 0) {
        if (botonEmergenciaActivo()) {
          Serial.println(F("No se puede rearmar: el boton de emergencia (D2) sigue activo."));
        } else {
          noInterrupts();
          paroEmergencia = false;
          interrupts();
          digitalWrite(PIN_LED, LOW);
          Serial.println(F("OK RESET: emergencia despejada. Maquina en REPOSO."));
          fase(F("REPOSO"));
          return;
        }
      } else {
        Serial.println(F("En EMERGENCIA: libera el boton (D2) y envia RESET."));
        fase(F("EMERGENCIA"));                // la interfaz pregunta ESTADO al conectarse
      }
    }
  }
}

// ---- órdenes durante la marcha ----
bool esParar(const char* t)  { return strstr(t, "STOP") || strncmp(t, "PAR", 3) == 0 || strcmp(t, "X") == 0; }
bool esPausa(const char* t)  { return strncmp(t, "PAU", 3) == 0 || strcmp(t, "P") == 0; }

bool revisarOrdenes() {
  if (hayEmergencia()) return true;
  if (!leerLinea()) return false;
  if (esParar(linea)) return true;
  if (!esPausa(linea)) return false;
  digitalWrite(PIN_VIB, LOW);
  fase(F("PAUSA"));
  Serial.println(F("En pausa: START para seguir, STOP para parar."));
  for (;;) {
    if (!esperarLinea()) return true;
    if (esParar(linea)) return true;
    if (!esPausa(linea)) { Serial.println(F("OK START")); return false; }
  }
}

// ===================================================================
//  COMANDOS
// ===================================================================
void ayuda() {
  Serial.println(F("--- Comandos ---"));
  Serial.println(F("AMBIENTE             lectura continua (G=guardar resta, CERO=reset, STOP=salir)"));
  Serial.println(F("OFFSET r g b         fija resta manual de R G B (OFFSET 0 = reiniciar)"));
  Serial.println(F("CAL ROJO             calibra un color"));
  Serial.println(F("SET ROJO %R %G %B C  edita un color a mano (ej: SET ROJO 62.3 0.0 36.7 2708)"));
  Serial.println(F("VASO [COLOR] [ANG]   ver, probar o cambiar angulo de un vaso (ej: VASO ROJO 45)"));
  Serial.println(F("  colores: MARRON NARANJA ROJO VERDE AZUL AMARILLO VACIO"));
  Serial.println(F("VER                  muestra la calibracion"));
  Serial.println(F("BORRAR ROJO / BORRAR TODO"));
  Serial.println(F("LEER                 dice que color ve en el sensor"));
  Serial.println(F("SENSOR 85            cambia y prueba el angulo del sensor (0-180)"));
  Serial.println(F("PASO                 esperar S antes de cada vaso (si/no)"));
  Serial.println(F("START                clasificar"));
  Serial.println(F("PAUSA / STOP         pausar o parar mientras clasifica"));
  Serial.println(F("RESET                rearmar tras parada de emergencia (D2)"));
}

void verCal() {
  Serial.println(F("--- Calibracion guardada ---"));
  imprimirOffset();
  for (uint8_t i = 0; i < N_CLASES; i++) {
    Serial.print(NOMBRE[i]); Serial.print(F(": "));
    if (cal[i].n == 0) { Serial.println(F("sin calibrar")); continue; }
    Serial.print(cal[i].n); Serial.print(F(" muestras | %R:")); imprimirPermil(cal[i].rn);
    Serial.print(F(" %G:")); imprimirPermil(cal[i].gn);
    Serial.print(F(" %B:")); imprimirPermil(cal[i].bn);
    Serial.print(F(" C:")); Serial.println(cal[i].c);
  }
  for (uint8_t i = 0; i < N_CLASES; i++) enviarCalColor(i);
}

void comandoSet(char* p) {
  while (*p == ' ') p++;
  int8_t col = buscarColor(p);
  if (col < 0) {
    Serial.println(F("Uso: SET COLOR %R %G %B C (ej: SET ROJO 62.3 0.0 36.7 2708)"));
    return;
  }
  while (*p && *p != ' ') p++;

  uint16_t rn, gn, bn;
  if (!leerPermil(p, rn) || !leerPermil(p, gn) || !leerPermil(p, bn)) {
    Serial.println(F("Faltan o son invalidos %R %G %B (0.0 a 100.0). Ej: SET ROJO 62.3 0.0 36.7 2708"));
    return;
  }
  while (*p == ' ') p++;
  if (!isdigit(*p)) {
    Serial.println(F("Falta el valor C (Clear). Ej: SET ROJO 62.3 0.0 36.7 2708"));
    return;
  }
  uint32_t cVal = strtoul(p, &p, 10);
  if (cVal > 65535UL) cVal = 65535UL;

  cal[col].rn = rn;
  cal[col].gn = gn;
  cal[col].bn = bn;
  cal[col].c  = (uint16_t)cVal;
  if (cal[col].n == 0) cal[col].n = 1;
  guardarCal(col);

  Serial.print(F("Guardado manual -> ")); Serial.print(NOMBRE[col]);
  Serial.print(F(" | %R:")); imprimirPermil(cal[col].rn);
  Serial.print(F(" %G:")); imprimirPermil(cal[col].gn);
  Serial.print(F(" %B:")); imprimirPermil(cal[col].bn);
  Serial.print(F(" C:")); Serial.println(cal[col].c);
  enviarCalColor(col);
}

void comandoVaso(char* p) {
  while (*p == ' ') p++;
  if (*p == '\0') {
    imprimirAngRampa();
    return;
  }
  int8_t col = buscarColor(p);
  if (col < 0 || col >= VACIO) {
    Serial.println(F("Color invalido. Usa: MARRON NARANJA ROJO VERDE AZUL AMARILLO"));
    Serial.println(F("Ejemplo: VASO ROJO 45"));
    return;
  }
  while (*p && *p != ' ') p++;
  while (*p == ' ') p++;

  if (*p == '\0') {
    Serial.print(F("Vaso ")); Serial.print(NOMBRE[col]);
    Serial.print(F(" actual: ")); Serial.println(angRampa[col]);
    enviarVasos();
    servosOn();
    servoRampa.write(angRampa[col]);
    esperarMs(450);
    return;
  }

  if (!isdigit(*p)) {
    Serial.println(F("Uso: VASO ROJO 45 (grados de 0 a 180)"));
    return;
  }
  int nuevo = atoi(p);
  if (nuevo < 0 || nuevo > 180) {
    Serial.println(F("Angulo invalido (usa 0 a 180). Ejemplo: VASO ROJO 45"));
    return;
  }
  angRampa[col] = nuevo;
  guardarAngRampa();
  Serial.print(F("Vaso ")); Serial.print(NOMBRE[col]);
  Serial.print(F(" guardado en: ")); Serial.println(angRampa[col]);
  enviarVasos();
  servosOn();
  servoRampa.write(angRampa[col]);
  esperarMs(450);
}

void modoAmbiente() {
  fase(F("MANUAL"));
  if (!llevarAlSensor()) return;
  servosOff();

  if (LUZ_AL_SENSAR) {
    digitalWrite(PIN_LUZ, HIGH);
    if (!esperarMs(LUZ_ESTAB_MS)) return;
  }

  Serial.println(F("--- Lectura continua de ambiente ---"));
  Serial.println(F("G = guardar lectura actual como resta | CERO = borrar resta | STOP = salir"));
  imprimirOffset();

  for (;;) {
    uint16_t rRaw, gRaw, bRaw, cRaw;
    if (!leerCrudo(rRaw, gRaw, bRaw, cRaw)) break;
    Lectura L;
    aplicarOffset(rRaw, gRaw, bRaw, cRaw, L);

    Serial.print(F("CRUDO R:")); Serial.print(rRaw);
    Serial.print(F(" G:")); Serial.print(gRaw);
    Serial.print(F(" B:")); Serial.print(bRaw);
    Serial.print(F(" C:")); Serial.print(cRaw);
    Serial.print(F(" || NETO "));
    imprimirLectura(L);
    Serial.print(F("AMB=")); Serial.print(rRaw); Serial.print(',');   // para la interfaz
    Serial.print(gRaw); Serial.print(','); Serial.print(bRaw); Serial.print(','); Serial.println(cRaw);

    uint32_t t = millis();
    bool salir = false;
    while (millis() - t < 400) {
      if (hayEmergencia()) { salir = true; break; }
      if (!leerLinea()) { if (!esperarMs(10)) { salir = true; break; } continue; }
      if (esParar(linea) || esPausa(linea) || strcmp(linea, "FIN") == 0 || strcmp(linea, "SALIR") == 0) {
        salir = true;
        break;
      } else if (linea[0] == 'G') {
        off.r = rRaw; off.g = gRaw; off.b = bRaw;
        guardarOffset();
        Serial.print(F("Guardado! "));
        imprimirOffset();
        break;
      } else if (strcmp(linea, "CERO") == 0 || strcmp(linea, "0") == 0) {
        off = {0, 0, 0};
        guardarOffset();
        Serial.println(F("Offset reiniciado a 0, 0, 0."));
        break;
      }
    }
    if (salir) break;
  }

  if (LUZ_AL_SENSAR) digitalWrite(PIN_LUZ, LOW);
  if (!paroEmergencia) {
    Serial.println(F("Lectura continua detenida."));
    fase(F("REPOSO"));
  }
}

void sumarMuestra(uint8_t i, const Lectura& L) {
  uint8_t n = cal[i].n < MAX_PESO ? cal[i].n : MAX_PESO;
  cal[i].rn = ((uint32_t)cal[i].rn * n + L.rn) / (n + 1);
  cal[i].gn = ((uint32_t)cal[i].gn * n + L.gn) / (n + 1);
  cal[i].bn = ((uint32_t)cal[i].bn * n + L.bn) / (n + 1);
  cal[i].c  = ((uint32_t)cal[i].c  * n + L.c ) / (n + 1);
  if (cal[i].n < 255) cal[i].n++;
  guardarCal(i);
  enviarCalColor(i);
}

void calibrar(uint8_t col) {
  fase(F("MANUAL"));
  Serial.print(F("Calibrando ")); Serial.println(NOMBRE[col]);
  if (col == VACIO) Serial.println(F("(la tolva debe estar vacia)"));
  else Serial.println(F("(pon solo dulces de este color en la tolva)"));

  if (!recogerConOscilacion()) return;
  if (!llevarAlSensor()) return;

  for (;;) {
    Lectura L;
    if (!leerSensor(L)) return;
    imprimirLectura(L);
    uint16_t d;
    enviarColor(L, d);
    Serial.println(F("G = guardar  R = leer otra vez  M = recoger otro  N = no guardar"));
    if (!esperarLinea()) return;
    if (linea[0] == 'R') continue;
    if (linea[0] == 'M') {
      if (!recogerConOscilacion()) return;
      if (!llevarAlSensor()) return;
      continue;
    }
    if (linea[0] == 'G') {
      sumarMuestra(col, L);
      Serial.print(F("Guardado. ")); Serial.print(NOMBRE[col]);
      Serial.print(F(" lleva ")); Serial.print(cal[col].n); Serial.println(F(" muestras."));
    } else {
      Serial.println(F("No se guardo."));
    }
    break;
  }

  if (col == VACIO) discoA(ANG_CARGA);
  else if (!depositar(col)) return;
  if (!paroEmergencia) {
    Serial.println(F("Listo. Repite CAL para otra muestra (ideal 4 o 5 por color)."));
    fase(F("REPOSO"));
  }
}

void leerAqui() {
  if (!llevarAlSensor()) return;
  Lectura L;
  if (!leerSensor(L)) return;
  imprimirLectura(L);
  uint16_t d;
  enviarColor(L, d);
}

void clasificarTodo() {
  if (coloresCalibrados() == 0) {
    Serial.println(F("Primero calibra los colores (CAL ROJO, CAL AZUL...)."));
    return;
  }
  if (cal[VACIO].n == 0) {
    Serial.println(F("OJO: falta CAL VACIO. Sin eso no sabe si el hueco llego sin dulce."));
  }
  uint16_t cuenta[N_CLASES] = {0};
  uint8_t vaciosSeguidos = 0;
  bool falla = false, primero = true;
  Serial.println(F("OK START: clasificando. PAUSA para pausar, STOP para parar."));
  enviarCuenta(cuenta);
  digitalWrite(PIN_LED, HIGH);

  for (;;) {
    if (hayEmergencia()) break;
    if (!primero) fase(F("RETORNO"));
    primero = false;
    fase(F("VIBRAR"));
    if (!recogerConOscilacion()) break;
    if (revisarOrdenes()) break;

    fase(F("CARGAR"));
    if (!llevarAlSensor()) break;
    fase(F("LEER"));
    Lectura L;
    if (!leerSensor(L)) break;
    uint16_t d;
    int8_t id = enviarColor(L, d);

    if (id == VACIO) {
      vaciosSeguidos++;
      Serial.print(F("Hueco sin dulce, intento ")); Serial.println(vaciosSeguidos);
      if (vaciosSeguidos == VACIOS_ANTIATASCO) {
        Serial.println(F("EVT=A01,posible puente en la tolva: rafaga anti-atasco"));
        fase(F("ANTIATASCO"));
        if (!rafagaAntiatasco()) break;
      } else if (vaciosSeguidos >= VACIOS_ANTIATASCO + VACIOS_FALLA) {
        Serial.println(F("EVT=A09,tolva vacia: ciclo detenido"));
        fase(F("FALLA"));
        falla = true;
        break;
      }
      if (revisarOrdenes()) break;
      continue;
    }

    vaciosSeguidos = 0;
    if (modoPaso) {
      fase(F("ESPERA"));
      Serial.println(F("START = al vaso   STOP = parar"));
      bool parar = false;
      for (;;) {
        if (!esperarLinea()) { parar = true; break; }
        if (esParar(linea)) { parar = true; break; }
        if (!esPausa(linea)) break;
      }
      if (parar) break;
    }
    if (revisarOrdenes()) break;

    fase(F("DIRIGIR"));
    servoRampa.write(angRampa[id]);
    if (!esperarMs(450)) break;
    fase(F("DESCARGAR"));
    if (!moverDiscoSuave(ANG_SOLTAR)) break;
    if (!esperarMs(300)) break;
    if (!vibrarRampa(angRampa[id])) break;
    cuenta[id]++;
    enviarCuenta(cuenta);

    if (revisarOrdenes()) break;
  }

  digitalWrite(PIN_VIB, LOW);
  digitalWrite(PIN_LUZ, LOW);
  if (!paroEmergencia) {
    discoA(ANG_CARGA);
    servoRampa.write(0);
    digitalWrite(PIN_LED, LOW);
  }
  Serial.println(F("--- Fin. Conteo ---"));
  for (uint8_t i = 0; i < VACIO; i++) {
    Serial.print(NOMBRE[i]); Serial.print(F(": ")); Serial.println(cuenta[i]);
  }
  if (!falla && !paroEmergencia) fase(F("REPOSO"));
}

// ===================================================================
void setup() {
  Serial.begin(9600);

  // Con INPUT a secas, el botón a GND deja D2 "al aire" cuando el contacto está abierto y puede
  // disparar paradas falsas. INPUT_PULLUP lo sostiene en HIGH (sirve para NA y NC, y no estorba
  // si ya hay una resistencia externa a 5 V).
  pinMode(PIN_EMERG, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_VIB, OUTPUT);
  pinMode(PIN_LUZ, OUTPUT);
  pinMode(13, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_VIB, LOW);
  digitalWrite(PIN_LUZ, LOW);

  attachInterrupt(digitalPinToInterrupt(PIN_EMERG), isrEmergencia, EMERG_NC ? RISING : FALLING);
  if (botonEmergenciaActivo()) paroEmergencia = true;

  if (!tcs.begin()) {
    Serial.println(F("ERROR: no encuentro el TCS34725. Revisa SDA=A4, SCL=A5, 5 V y GND."));
  }
  cargarCal();
  cargarAngSensor();
  cargarOffset();
  cargarAngRampa();

  if (!paroEmergencia) {
    servoDisco.attach(PIN_DISCO);
    servoRampa.attach(PIN_RAMPA);
    discoA(ANG_CARGA);
    servoRampa.write(0);
    esperarMs(600);
    servosOff();
  }

  Serial.println(F("Clasificadora M&M lista."));
  Serial.print(F("Colores calibrados: ")); Serial.print(coloresCalibrados()); Serial.println(F(" de 6"));
  Serial.print(F("Angulo del sensor: ")); Serial.println(angSensor);
  imprimirOffset();
  ayuda();
  enviarConfig();
  if (!paroEmergencia) fase(F("REPOSO"));
}

void loop() {
  if (hayEmergencia()) {
    manejarEmergencia();
    return;
  }

  if (!leerLinea()) return;

  if (strncmp(linea, "CAL", 3) == 0) {
    int8_t c = buscarColor(linea + 3);
    if (c < 0) Serial.println(F("Que color? Ejemplo: CAL ROJO"));
    else { servosOn(); calibrar(c); }
  } else if (strncmp(linea, "SET", 3) == 0 && (linea[3] == ' ' || linea[3] == '\0')) {
    comandoSet(linea + 3);
  } else if (strncmp(linea, "VASO", 4) == 0 && (linea[4] == ' ' || linea[4] == '\0')) {
    comandoVaso(linea + 4);
  } else if (strncmp(linea, "RAMPA", 5) == 0 && (linea[5] == ' ' || linea[5] == '\0')) {
    comandoVaso(linea + 5);
  } else if (strncmp(linea, "BORRAR", 6) == 0) {
    if (strstr(linea, "TODO")) {
      for (uint8_t i = 0; i < N_CLASES; i++) borrarCal(i);
      Serial.println(F("Calibracion borrada."));
      for (uint8_t i = 0; i < N_CLASES; i++) enviarCalColor(i);
    } else {
      int8_t c = buscarColor(linea + 6);
      if (c < 0) Serial.println(F("Que color? Ejemplo: BORRAR ROJO"));
      else { borrarCal(c); Serial.print(NOMBRE[c]); Serial.println(F(" borrado.")); enviarCalColor(c); }
    }
  } else if (strcmp(linea, "CONFIG") == 0) {
    enviarConfig();
  } else if (strcmp(linea, "VER") == 0) {
    verCal();
  } else if (strcmp(linea, "LEER") == 0) {
    servosOn();
    leerAqui();
  } else if (strcmp(linea, "AMBIENTE") == 0 || strcmp(linea, "CONTINUO") == 0) {
    servosOn();
    modoAmbiente();
  } else if (strncmp(linea, "OFFSET", 6) == 0) {
    char* p = linea + 6;
    while (*p == ' ') p++;
    if (*p == '\0') {
      imprimirOffset();
    } else if (strcmp(p, "0") == 0 || strcmp(p, "CERO") == 0) {
      off = {0, 0, 0};
      guardarOffset();
      Serial.println(F("Offset reiniciado a 0, 0, 0."));
    } else {
      unsigned int r, g, b;
      if (sscanf(p, "%u %u %u", &r, &g, &b) == 3) {
        off.r = r; off.g = g; off.b = b;
        guardarOffset();
        imprimirOffset();
      } else {
        Serial.println(F("Uso: OFFSET r g b (ej: OFFSET 15 12 10) o OFFSET 0"));
      }
    }
  } else if (strncmp(linea, "SENSOR", 6) == 0) {
    char* p = linea + 6;
    while (*p == ' ') p++;
    if (*p == '\0') {
      Serial.print(F("Angulo del sensor actual: "));
      Serial.println(angSensor);
      enviarAngSensor();
    } else if (!isdigit(*p)) {
      Serial.println(F("Uso: SENSOR 85 (grados de 0 a 180)"));
    } else {
      int nuevo = atoi(p);
      if (nuevo < 0 || nuevo > 180) {
        Serial.println(F("Angulo invalido (usa 0 a 180). Ejemplo: SENSOR 85"));
      } else {
        angSensor = nuevo;
        guardarAngSensor();
        Serial.print(F("Nuevo angulo del sensor: "));
        Serial.println(angSensor);
        enviarAngSensor();
        servosOn();
        moverDiscoSuave(angSensor);
      }
    }
  } else if (strcmp(linea, "PASO") == 0) {
    modoPaso = !modoPaso;
    Serial.println(modoPaso ? F("Modo paso: SI (espera S antes de cada vaso)") : F("Modo paso: NO"));
    Serial.print(F("PASO=")); Serial.println(modoPaso ? 1 : 0);
  } else if (strcmp(linea, "START") == 0 || strcmp(linea, "INICIO") == 0 || strcmp(linea, "S") == 0) {
    servosOn();
    clasificarTodo();
  } else if (strcmp(linea, "RESET") == 0 || strcmp(linea, "REARME") == 0) {
    Serial.println(F("No hay emergencia activa."));
    fase(F("REPOSO"));
  } else if (strcmp(linea, "AYUDA") == 0) {
    ayuda();
  } else if (esParar(linea) || esPausa(linea) || strcmp(linea, "ESTADO") == 0) {
    fase(F("REPOSO"));
  } else {
    Serial.print(F("No entendi: ")); Serial.println(linea);
    ayuda();
  }
  if (!paroEmergencia && servoDisco.attached()) { esperarMs(300); servosOff(); }
}
