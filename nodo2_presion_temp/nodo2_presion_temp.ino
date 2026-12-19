// =========================================================================
// EMISORA NODO 2 - TELEMETRIA DE PRESION Y TEMPERATURA  (ID = 2)
// -------------------------------------------------------------------------
// Envia SOLO el struct TelemetriaPresionTemp (13 bytes) que espera la
// estacion terrena. El peso lo manda el nodo 1 y la altitud el nodo 3.
//
// La configuracion de radio debe ser IDENTICA a la de LoRa1 en el receptor
// (433 MHz, SF10, BW 125 kHz, CR 4/5, preambulo 10, CRC on). El spreading
// factor y el ancho de banda en particular: si no coinciden, la estacion
// terrena no demodula nada en absoluto.
// =========================================================================

// -------------------------------------------------------------------------
// GUARDA DE PLACA
// Con cinco sketches para tres familias de microcontrolador distintas, dejar
// seleccionada la placa del sketch anterior es facil, y el compilador lo
// delata con errores que no apuntan al problema real (por ejemplo, que
// HardwareSerial::begin no acepta pines: eso no es un fallo del codigo, es
// que se esta compilando con el core equivocado).
// -------------------------------------------------------------------------
#if !defined(ARDUINO_ARCH_STM32)
  #error "Placa equivocada. Este sketch es el NODO 2 (STM32). En Herramientas > Placa elige tu placa STM32."
#endif

#include <max6675.h>
#include <SPI.h>
#include <LoRa.h>
#include <SdFat.h>

// =========================================================================
// IDENTIDAD DEL NODO
// =========================================================================
#define ID_NODO   2

// =========================================================================
// SENSOR DE PRESION (ADC)
// =========================================================================
const int pinSensorPresion = PB1;
const float ADC_CERO_PSI   = 310.0;
const float ADC_MAX_PSI    = 2794.0;
const float MAX_PSI_SENSOR = 1000.0;

const int MUESTRAS_PRESION = 5;

// =========================================================================
// TERMOPAR 1 (MAX6675)
// -------------------------------------------------------------------------
// El MAX6675 tarda ~220 ms en cada conversion; leerlo mas rapido devuelve el
// mismo valor una y otra vez. De ahi el intervalo de 250 ms.
//
// Se queda solo el termopar 1: el formato de trama nuevo lleva una sola
// temperatura. Si tu placa tiene fisicamente el segundo termopar y lo quieres
// en el registro local, se añade aqui y en la linea del CSV de la SD; en la
// radio no cabe sin cambiar el struct en los dos extremos.
// =========================================================================
#define THERMO_CLK  PC14
#define THERMO_DO   PC15
#define THERMO_CS1  PB0

MAX6675 thermocouple1(THERMO_CLK, THERMO_CS1, THERMO_DO);

unsigned long ultimoTiempoTermopar = 0;
const unsigned long intervaloTermopar = 250;

// =========================================================================
// LORA Ra-02 (BUS SPI1)
// =========================================================================
#define LORA_SCK   PB3
#define LORA_MISO  PB4
#define LORA_MOSI  PB5

// *** VERIFICA ESTE PIN ANTES DE DAR EL ENLACE POR FALLIDO ***
// En el nodo 1 este mismo #define decia PA2 y el chip select real resulto ser
// PB9. El sintoma era exactamente "no llega nada a la estacion terrena", sin
// ningun error en el arranque: LoRa.begin() puede tener exito hablando con un
// NSS equivocado si el modulo responde por otro camino. Si no recibes nada y
// el contador TX de abajo avanza, empieza por aqui.
#define LORA_NSS   PA2   // <-- en el nodo 1 era PB9

// Sin RST ni DIO0 cableados. La libreria lo admite (-1 = no usado): el envio
// se confirma por sondeo del registro de IRQ, no por interrupcion.
#define LORA_RST   -1
#define LORA_DIO0  -1

const long FRECUENCIA_CANAL_1 = 433.0E6;

// -------------------------------------------------------------------------
// CADENCIA DE TRANSMISION
// -------------------------------------------------------------------------
// A SF10 / BW125 / CR4-5 un paquete de 13 bytes ocupa ~305 ms de aire (mas
// que los 264 ms del nodo 1: son 4 bytes mas de carga util). 2600 ms deja
// este nodo en el 11.7 % del canal.
//
// 2600 y no 2000 o 3000 a proposito: los tres periodos (1000 / 2600 / 3100)
// no son multiplos entre si. Periodos que se dividen limpiamente hacen que
// dos nodos coincidan siempre en la misma fase y choquen indefinidamente.
//
// El dato fino NO depende de esta cadencia: la MicroSD registra a 10 Hz.
const unsigned long INTERVALO_ENVIO_MS = 2600;

// Jitter aleatorio: rompe el enganche si dos nodos llegan a alinearse.
const unsigned long JITTER_MAX_MS = 120;

unsigned long proximoEnvio = 0;

// =========================================================================
// MICROSD - BUS SPI2 (OPCIONAL / RESILIENTE)
// =========================================================================
#define SD_CS_PIN    PB12
#define SD_SCK_PIN   PB13
#define SD_MISO_PIN  PB14
#define SD_MOSI_PIN  PB15

#define BOARD_LED    LED_BUILTIN

SPIClass SPI_2(SD_MOSI_PIN, SD_MISO_PIN, SD_SCK_PIN);
SdFat sd;
FsFile myFile;
char fileName[20];

bool sdDisponible = false;
unsigned long ultimoGuardadoSD = 0;
const unsigned long intervaloGuardadoSD = 100;   // el registro local si puede ir rapido

// =========================================================================
// PAQUETE DE TELEMETRIA
// -------------------------------------------------------------------------
// Copia EXACTA del struct TelemetriaPresionTemp del receptor. El receptor
// valida por ID y por tamano: si estos campos dejan de coincidir, descarta el
// paquete en silencio. El static_assert convierte ese fallo de campo en un
// error de compilacion.
// =========================================================================
struct __attribute__((packed)) TelemetriaPresionTemp {
  uint8_t  id;                 // ID = 2
  uint32_t tiempo_ms;
  float    presion_PSI;
  float    temperatura_C1;
};

static_assert(sizeof(TelemetriaPresionTemp) == 13,
              "TelemetriaPresionTemp debe medir 13 bytes para que el receptor la acepte");

TelemetriaPresionTemp paquete;

// Contador de paquetes enviados. Distingue "el emisor no transmite" de "el
// receptor no oye" durante la puesta en marcha.
uint32_t paquetesEnviados = 0;

// =========================================================================
// UTILIDADES
// =========================================================================
void blinkLED(int times, int delayTimeMs) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BOARD_LED, LOW);   // Enciende (Logica invertida PC13)
    delay(delayTimeMs);
    digitalWrite(BOARD_LED, HIGH);  // Apaga
    delay(delayTimeMs);
  }
}

bool generateUniqueFileName() {
  int fileIndex = 0;
  do {
    sprintf(fileName, "ptmp_%03d.csv", fileIndex);
    fileIndex++;
    if (fileIndex > 999) return false;
  } while (sd.exists(fileName));

  return true;
}

// =========================================================================
// LECTURA DE PRESION
// =========================================================================
float leerPresionPSI() {
  long sumaADC = 0;
  for (int i = 0; i < MUESTRAS_PRESION; i++) {
    sumaADC += analogRead(pinSensorPresion);
    delayMicroseconds(50);
  }
  float adcPromedio = (float)sumaADC / MUESTRAS_PRESION;
  float psi = (adcPromedio - ADC_CERO_PSI) * MAX_PSI_SENSOR / (ADC_MAX_PSI - ADC_CERO_PSI);

  // Banda muerta cerca de cero, como en el sketch original.
  if (psi < 3.0) psi = 0.0;
  return psi;
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
  pinMode(BOARD_LED, OUTPUT);
  digitalWrite(BOARD_LED, HIGH);   // Apagado por defecto

  delay(1500);
  blinkLED(2, 100);

  Serial.begin(115200);
  Serial.println("--- INICIALIZANDO NODO 2 (PRESION Y TEMPERATURA) ---");

  analogReadResolution(12);
  pinMode(pinSensorPresion, INPUT_ANALOG);

  // El MAX6675 necesita ~220 ms desde el arranque para su primera conversion.
  delay(300);

  // --- MICROSD (OPCIONAL) ---
  SPI_2.begin();
  SdSpiConfig configSD(SD_CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(12), &SPI_2);

  if (sd.begin(configSD)) {
    if (generateUniqueFileName()) {
      if (myFile.open(fileName, O_RDWR | O_CREAT | O_AT_END)) {
        myFile.println("Tiempo_ms,Presion_PSI,Temperatura_C1");
        myFile.close();

        sdDisponible = true;
        Serial.print("MicroSD OK. Guardando en: ");
        Serial.println(fileName);
        blinkLED(3, 100);           // 3 destellos = SD lista
      }
    }
  }

  if (!sdDisponible) {
    Serial.println("ADVERTENCIA: no se detecto la MicroSD o fallo al iniciar.");
    Serial.println("   El nodo continuara transmitiendo solo por LoRa.");
  }

  // --- LORA Ra-02 (BUS SPI1) ---
  SPI.setMOSI(LORA_MOSI);
  SPI.setMISO(LORA_MISO);
  SPI.setSCLK(LORA_SCK);
  SPI.begin();

  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

  Serial.println("Enlazando Ra-02 en Canal 1 (433 MHz)...");
  if (!LoRa.begin(FRECUENCIA_CANAL_1)) {
    Serial.println("Error critico: el modulo Ra-02 no responde.");
    while (1) {
      blinkLED(1, 500);
    }
  }

  // PERFIL DE MAXIMO ALCANCE. Identico al del nodo 1 y al de LoRa1 en el
  // receptor. Cambiar uno solo de estos valores sin cambiar los otros dos
  // extremos deja este nodo mudo para la estacion terrena.
  LoRa.setSpreadingFactor(10);       // SF10: -132 dBm
  LoRa.setSignalBandwidth(125E3);    // 125 kHz
  LoRa.setCodingRate4(5);            // CR 4/5
  LoRa.setPreambleLength(10);        // Preambulo de 10 simbolos
  LoRa.enableCrc();                  // CRC activado

  // 17 dBm y no 20: el modo +20 dBm del SX1278 esta especificado para un 1 %
  // de ciclo de trabajo y este nodo ocupa el canal casi un 12 %.
  LoRa.setTxPower(17);

  // El ID no cambia nunca: se escribe una sola vez.
  paquete.id = ID_NODO;

  // Semilla del jitter, mezclada con el ID para que los tres nodos no generen
  // la misma secuencia "aleatoria" y el jitter sirva de algo.
  randomSeed(micros() ^ (ID_NODO * 7919UL));
  proximoEnvio = millis() + random(0, JITTER_MAX_MS);

  Serial.println("Nodo 2 en linea.");
  Serial.println("---------------------------------------------");
  Serial.println("Tiempo_ms,Presion_PSI,Temperatura_C1");
}

// =========================================================================
// LOOP PRINCIPAL
// =========================================================================
void loop() {
  unsigned long tiempo = millis();

  // 1. PRESION: se lee en cada vuelta, es barato y no bloquea.
  paquete.presion_PSI = leerPresionPSI();

  // 2. TERMOPAR: solo cada 250 ms, que es lo que tarda su conversion.
  if (tiempo - ultimoTiempoTermopar >= intervaloTermopar) {
    float t = thermocouple1.readCelsius();

    // NaN significa termopar abierto o mal conectado. El sketch original lo
    // convertia en 0.00, y 0 grados es un valor perfectamente plausible: la
    // estacion terrena lo aceptaba como bueno y el operador veia una lectura
    // normal de un sensor que no estaba midiendo nada. Se deja pasar el NaN:
    // la HMI lo pinta como FALLA y deja hueco en la grafica, que es lo que
    // corresponde a un sensor que no responde.
    paquete.temperatura_C1 = t;

    ultimoTiempoTermopar = tiempo;
  }

  // 3. TRANSMISION LORA
  // Comparacion con signo: sobrevive al desbordamiento de millis() a los 49
  // dias, cosa que "tiempo >= proximoEnvio" no haria.
  if ((long)(tiempo - proximoEnvio) >= 0) {
    paquete.tiempo_ms = tiempo;

    LoRa.beginPacket();
    LoRa.write((uint8_t*)&paquete, sizeof(paquete));
    LoRa.endPacket();

    proximoEnvio = tiempo + INTERVALO_ENVIO_MS + random(0, JITTER_MAX_MS);
    paquetesEnviados++;

    // Monitor local, a la cadencia de la radio. Imprimirlo en cada vuelta del
    // loop saturaba el puerto serie sin aportar muestras nuevas.
    Serial.print("TX#");
    Serial.print(paquetesEnviados);
    Serial.print("  ");
    Serial.print(paquete.tiempo_ms);
    Serial.print(",");
    Serial.print(paquete.presion_PSI, 2);
    Serial.print(",");
    Serial.println(paquete.temperatura_C1, 2);
  }

  // 4. REGISTRO EN MICROSD (solo si la tarjeta respondio al arrancar)
  if (sdDisponible && (tiempo - ultimoGuardadoSD >= intervaloGuardadoSD)) {
    if (myFile.open(fileName, O_RDWR | O_CREAT | O_AT_END)) {
      myFile.print(tiempo);
      myFile.print(",");
      myFile.print(paquete.presion_PSI, 2);
      myFile.print(",");
      myFile.println(paquete.temperatura_C1, 2);
      myFile.close();               // close() ya vuelca a disco; sync() sobraba

      digitalWrite(BOARD_LED, LOW); // destello sutil de escritura
      delayMicroseconds(500);
      digitalWrite(BOARD_LED, HIGH);
    } else {
      sdDisponible = false;
      Serial.println("La tarjeta SD fallo durante la escritura. Almacenamiento desactivado.");
    }
    ultimoGuardadoSD = tiempo;
  }
}

// =========================================================================
// NOTA: PRESUPUESTO DE AIRE DEL CANAL 1 CON LOS TRES NODOS
// -------------------------------------------------------------------------
// A SF10 / BW125 / CR4-5:
//
//   nodo 1 (peso,     9 B)  264 ms  cada 1000 ms  ->  26.4 %
//   nodo 2 (pres+tmp,13 B)  305 ms  cada 2600 ms  ->  11.7 %
//   nodo 3 (altitud,  9 B)  264 ms  cada 3100 ms  ->   8.5 %
//                                                    -------
//                                                     46.6 %
//
// Sigue habiendo colisiones a ese nivel de ocupacion, pero LoRa decodifica el
// mas fuerte de dos paquetes solapados y el CRC descarta el resto: se pierden
// refrescos sueltos, nunca se cuela un dato corrupto. Y el registro de la
// corrida vive en las tarjetas SD a 10 Hz, no en la radio.
// =========================================================================
