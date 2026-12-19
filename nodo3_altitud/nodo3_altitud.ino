#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <Adafruit_MPU6050.h>
#include <SPI.h>
#include <math.h>
#include <LoRa.h>

// =========================================================================
// IDENTIDAD DEL NODO
// =========================================================================
#define ID_NODO   3

// =========================================================================
// PINES
// =========================================================================
// SPI para ESP32-C3
#define SCK_PIN  4
#define MOSI_PIN 6
#define MISO_PIN 5
#define NSS      10

#define RST      0
#define DIO0     9      // ver nota sobre GPIO9 al final del archivo

// I2C
#define SDA_PIN  8
#define SCL_PIN  7

// Salida de activacion del paracaidas
const int pinActivacion = 3;

// =========================================================================
// SENSORES
// =========================================================================
Adafruit_MPU6050 mpu;
#define BME280_I2C_ADDRESS 0x76
Adafruit_BME280 bme;
#define PRECIONNIVELDELMAR (1018.4)   // Presion CDMX

bool bmePresente = false;
bool mpuPresente = false;

// =========================================================================
// LOGICA DE VUELO
// =========================================================================
const unsigned long intervaloLogica = 100;    // 10 Hz
unsigned long proximaLogica = 0;

bool activado = false;
unsigned long tiempoActivacion = 0;
const unsigned long duracionActivacion = 1000;

float REF = 0;
bool  refTomada = false;
bool  subiendo = false;
bool  bajando = false;
float AltMax = 0;
float NuevaAltura = 0;
float porcentajeAltura = 0;
float Altactivacion = 0;
const int porcentajeActivacion = 95;

// -------------------------------------------------------------------------
// REFERENCIA DE SUELO (el cero de altitud)
// -------------------------------------------------------------------------
// *** UNICO CAMBIO DE COMPORTAMIENTO EN LA LOGICA DE VUELO ***
// Antes, REF se tomaba de UNA sola lectura, ~100 ms despues del arranque. Dos
// problemas: el BME280 esta configurado con FILTER_X16, un filtro IIR que
// necesita del orden de 16 muestras (~0.6 s) para converger, asi que a los
// 100 ms todavia estaba lejos de su valor estable; y una unica muestra del
// BME280 tiene un ruido de varios metros. El cero del que cuelga TODA la
// deteccion de apogeo salia de ahi.
//
// Ahora se espera a que el filtro asiente y se promedian varias muestras.
// Para volver EXACTAMENTE al comportamiento anterior: ESPERA a 100 y
// MUESTRAS a 1.
const unsigned long REF_ESPERA_MS = 1500;
const int           REF_MUESTRAS  = 20;

// =========================================================================
// RADIO
// =========================================================================
const long FRECUENCIA_CANAL_1 = 433.0E6;

// 3100 ms: el turno de este nodo en el reparto del canal (nodo 1 a 1000 ms,
// nodo 2 a 2600 ms). Los tres periodos no son multiplos entre si a proposito.
// Lee la nota sobre la fase de vuelo al final del archivo.
const unsigned long INTERVALO_ENVIO_MS = 3100;
const unsigned long JITTER_MAX_MS = 120;

unsigned long proximoEnvio = 0;
uint32_t paquetesEnviados = 0;
bool loraPresente = false;

// =========================================================================
// PAQUETE DE TELEMETRIA
// -------------------------------------------------------------------------
// Copia EXACTA del struct TelemetriaAltitud del receptor. El receptor valida
// por ID y por tamano; el static_assert convierte un descuadre en un error de
// compilacion en vez de una telemetria que desaparece sin decir por que.
// =========================================================================
// -------------------------------------------------------------------------
// POR QUE VIAJA TAMBIEN LA ALTITUD MAXIMA
// -------------------------------------------------------------------------
// Este nodo mide a 10 Hz pero solo transmite cada ~3 s. Un vuelo entero cabe
// entre dos envios: la estacion terrena podia no muestrear NUNCA el instante
// del apogeo y calcularlo por lo bajo, sin ninguna senal de que lo estaba
// haciendo mal. El apogeo es justo el numero que se quiere de un vuelo.
//
// La solucion no es transmitir mas rapido -- eso choca con el presupuesto de
// aire de los tres nodos -- sino mandar el maximo YA CALCULADO aqui, donde se
// ve cada 100 ms. La cifra deja de depender de cuando toque transmitir.
// -------------------------------------------------------------------------
// -------------------------------------------------------------------------
struct __attribute__((packed)) TelemetriaAltitud {
  uint8_t  id;              // ID = 3
  uint32_t tiempo_ms;
  float    altitud_m;
  float    altitud_max_m;   // apogeo medido a bordo, no muestreado en tierra
};

static_assert(sizeof(TelemetriaAltitud) == 13,
              "TelemetriaAltitud debe medir 13 bytes para que el receptor la acepte");

TelemetriaAltitud paquete;

// =========================================================================
// SETUP
// =========================================================================
void setup() {
  // Lo PRIMERO: dejar la salida del paracaidas en estado seguro, antes que
  // cualquier otra cosa que pueda fallar o tardar.
  pinMode(pinActivacion, OUTPUT);
  digitalWrite(pinActivacion, LOW);

  Serial.begin(115200);

  // El sketch anterior tenia aqui  while (!Serial);
  // En el ESP32-C3 con USB CDC eso espera a que un ordenador ABRA el puerto.
  // Volando con bateria no lo abre nadie: el nodo no arrancaba, no medía
  // altitud y no desplegaba el paracaidas. Una espera acotada da la misma
  // comodidad en el banco sin convertir el monitor serie en un requisito de
  // vuelo.
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { delay(10); }

#if ARDUINO_USB_CDC_ON_BOOT
  // Sin esto, con USB CDC y NADIE leyendo al otro lado (o sea, en vuelo con
  // bateria), cada Serial.print espera a que se vacie un bufer que no se vacia
  // nunca y bloquea hasta 100 ms. La logica de vuelo imprime 10 veces por
  // segundo: se habria quedado atascada justo cuando no hay quien lo vea.
  // Con timeout 0 las escrituras se descartan si no hay host y no cuestan nada.
  Serial.setTxTimeoutMs(0);
#endif

  Serial.println("--- INICIALIZANDO NODO 3 (ALTITUD Y PARACAIDAS) ---");

  Wire.begin(SDA_PIN, SCL_PIN);

  // --- BME280: es la fuente de altitud, pero su fallo NO detiene el nodo ---
  // Antes era  while (1);  y con el sensor averiado el vehiculo se quedaba sin
  // computadora de vuelo Y sin telemetria, sin que en tierra se supiera por
  // que. Ahora sigue vivo: transmite altitud NaN, que la HMI pinta como FALLA,
  // y la logica de despliegue queda inhibida sola (toda comparacion con NaN es
  // falsa), que es el comportamiento seguro.
  bmePresente = bme.begin(BME280_I2C_ADDRESS);
  if (bmePresente) {
    Serial.println("BME280 detectado correctamente.");
    // Configuración (Indoor Navigation)
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X2,     // Temperatura
                    Adafruit_BME280::SAMPLING_X16,    // Presión (precisión alta)
                    Adafruit_BME280::SAMPLING_NONE,   // Humedad anulada
                    Adafruit_BME280::FILTER_X16,      // filtro Suavizado
                    Adafruit_BME280::STANDBY_MS_0_5);
  } else {
    Serial.println("ERROR: no se encontro el BME280. SIN ALTITUD:");
    Serial.println("   no habra despliegue automatico de paracaidas.");
  }

  // --- MPU6050: opcional ---
  // Se inicializa por si lo quieres usar, pero su fallo tampoco detiene nada.
  // Nota: en el sketch anterior se leia en cada vuelta del loop y NO se usaba
  // para nada; ese getEvent() se ha quitado (gastaba I2C en cada ciclo de la
  // logica de vuelo para descartar el resultado).
  mpuPresente = mpu.begin();
  Serial.println(mpuPresente ? "MPU6050 detectado." : "AVISO: MPU6050 no detectado (no se usa).");

  // --- LORA ---
  Serial.println("Iniciando LoRa...");
  LoRa.setPins(NSS, RST, DIO0);
  loraPresente = LoRa.begin(FRECUENCIA_CANAL_1);

  if (!loraPresente) {
    // Ya era no bloqueante en tu sketch, y esta bien: sin radio se pierde la
    // telemetria, pero el paracaidas sigue siendo cosa de este nodo.
    Serial.println("Error al iniciar LoRa. El nodo vuela igual, sin telemetria.");
  } else {
    // PERFIL DE MAXIMO ALCANCE. Identico a los nodos 1 y 2 y al receptor.
    LoRa.setSpreadingFactor(10);       // SF10: -132 dBm
    LoRa.setSignalBandwidth(125E3);    // 125 kHz
    LoRa.setCodingRate4(5);            // CR 4/5
    LoRa.setPreambleLength(10);        // Preambulo de 10 simbolos
    LoRa.setTxPower(17);               // 17 dBm por PA_BOOST
    LoRa.enableCrc();
    Serial.println("LoRa inicializado correctamente (SF10 / BW125 / CR4-5).");
  }

  paquete.id = ID_NODO;

  randomSeed(micros() ^ (ID_NODO * 7919UL));
  proximoEnvio  = millis() + random(0, JITTER_MAX_MS);
  proximaLogica = millis();
}

// =========================================================================
// TOMA DE LA REFERENCIA DE SUELO
// =========================================================================
void intentarTomarReferencia() {
  if (refTomada || !bmePresente) return;
  if (millis() < REF_ESPERA_MS) return;      // que asiente el filtro IIR

  double suma = 0; int validas = 0;
  for (int i = 0; i < REF_MUESTRAS; i++) {
    float a = bme.readAltitude(PRECIONNIVELDELMAR);
    if (!isnan(a)) { suma += a; validas++; }
    delay(10);
  }

  if (validas == 0) return;                  // se reintenta en la vuelta siguiente

  REF = (float)(suma / validas);
  AltMax = 0;
  refTomada = true;
  digitalWrite(pinActivacion, LOW);

  Serial.print("Referencia de suelo tomada: ");
  Serial.print(REF, 2);
  Serial.print(" m (");
  Serial.print(validas);
  Serial.println(" muestras)");
}

// =========================================================================
// LOGICA DE VUELO  (10 Hz)
// =========================================================================
void pasoLogicaVuelo() {
  float alt = bmePresente ? bme.readAltitude(PRECIONNIVELDELMAR) : NAN;
  NuevaAltura = alt - REF;                   // NaN si el sensor no responde
  Altactivacion = 0;

  // Desactivar la salida tras la duracion del pulso
  if (activado && (millis() - tiempoActivacion >= duracionActivacion)) {
    digitalWrite(pinActivacion, LOW);
    // 'activado' NO se reinicia: el disparo es de una sola vez.
  }

  if (!refTomada) return;                    // sin cero no hay altura relativa

  if (NuevaAltura >= -100 && NuevaAltura <= 20) {
    subiendo = false;
    bajando  = false;
    AltMax   = 20;                          // Umbral en reposo
  } else if (!isnan(NuevaAltura)) {
    if (NuevaAltura > AltMax) {
      subiendo = true;
      bajando  = false;
      AltMax   = NuevaAltura;
    } else if (subiendo && NuevaAltura < AltMax) {
      bajando  = true;
      subiendo = false;
    }

    porcentajeAltura = (AltMax > 0) ? (NuevaAltura / AltMax) * 100.0 : 0;
    porcentajeAltura = constrain(porcentajeAltura, 0, 100);

    if (bajando && !activado && porcentajeAltura < porcentajeActivacion) {
      digitalWrite(pinActivacion, HIGH);
      tiempoActivacion = millis();
      activado = true;
      Altactivacion = NuevaAltura;

      Serial.print("PIN ACTIVADO - Paracaidas desplegado a ");
      Serial.print(porcentajeAltura);
      Serial.print("% (");
      Serial.print(NuevaAltura);
      Serial.println(" m)");
    }
  }

  Serial.print("Tiempo: ");        Serial.print(millis());
  Serial.print(" ms, Alt: ");      Serial.print(NuevaAltura);
  Serial.print(" m, Max: ");       Serial.print(AltMax);
  Serial.print(" m, %: ");         Serial.print(porcentajeAltura);
  Serial.print("%, Alt Activacion: "); Serial.println(Altactivacion);
}

// =========================================================================
// LOOP PRINCIPAL
// =========================================================================
void loop() {
  unsigned long ahora = millis();

  intentarTomarReferencia();

  // 1. LOGICA DE VUELO a ritmo fijo, sin delay(): el delay(100) del sketch
  //    anterior bloqueaba el nodo entero, radio incluida.
  if ((long)(ahora - proximaLogica) >= 0) {
    pasoLogicaVuelo();
    proximaLogica = ahora + intervaloLogica;
  }

  // 2. TELEMETRIA
  if (loraPresente && (long)(ahora - proximoEnvio) >= 0) {
    paquete.tiempo_ms     = ahora;
    paquete.altitud_m     = NuevaAltura;
    paquete.altitud_max_m = refTomada ? AltMax : NAN;   // sin cero no hay apogeo

    // beginPacket() devuelve 0 si la radio sigue transmitiendo el paquete
    // anterior; en ese caso se deja para la vuelta siguiente.
    if (LoRa.beginPacket()) {
      LoRa.write((uint8_t*)&paquete, sizeof(paquete));

      // endPacket(true) = ASINCRONO: vuelve enseguida en vez de esperar los
      // ~264 ms que tarda un paquete a SF10. Con la version bloqueante, cada
      // envio congelaba la deteccion de apogeo durante un cuarto de segundo.
      // En un vehiculo que cae, eso es tiempo que no se puede regalar.
      LoRa.endPacket(true);

      proximoEnvio = ahora + INTERVALO_ENVIO_MS + random(0, JITTER_MAX_MS);
      paquetesEnviados++;

      Serial.print("TX#");
      Serial.print(paquetesEnviados);
      Serial.print("  alt ");
      Serial.print(paquete.altitud_m, 2);
      Serial.print("  max ");
      Serial.println(paquete.altitud_max_m, 2);
    }
  }
}

