// -------------------------------------------------------------------------
// GUARDA DE PLACA
// Con cinco sketches para tres familias de microcontrolador distintas, dejar
// seleccionada la placa del sketch anterior es facil, y el compilador lo
// delata con errores que no apuntan al problema real (por ejemplo, que
// HardwareSerial::begin no acepta pines: eso no es un fallo del codigo, es
// que se esta compilando con el core equivocado).
// -------------------------------------------------------------------------
#if !defined(ARDUINO_ARCH_STM32)
  #error "Placa equivocada. Este sketch es la ESTACION TERRENA (STM32). En Herramientas > Placa elige tu placa STM32."
#endif

#include <SPI.h>
#include <LoRa.h>

// =========================================================================
// CONFIGURACIÓN DE PINES: LORA 1 (TELEMETRÍA MULTI-NODO) - SPI 1
// =========================================================================
#define LORA_SCK1   PA5
#define LORA_MISO1  PA6
#define LORA_MOSI1  PA7
#define LORA_NSS1   PB10
#define LORA_RST1   PB1
#define LORA_DIO01  PB0

const long FRECUENCIA_CANAL_1 = 433.0E6;

// =========================================================================
// CONFIGURACIÓN DE PINES: LORA 2 (COMANDOS RELÉS) - SPI 2
// =========================================================================
#define LORA_SCK_2  PB13
#define LORA_MISO_2 PB14
#define LORA_MOSI_2 PB15
#define LORA_NSS_2  PA8
#define LORA_RST1_2 PA0
#define LORA_DIO0_2 PA1

const long FRECUENCIA_CANAL_2 = 434.0E6;

// =========================================================================
// INSTANCIAS DE BUSES SPI Y OBJETOS LORA
// =========================================================================
SPIClass SPI_1(LORA_MOSI1, LORA_MISO1, LORA_SCK1);
SPIClass SPI_2(LORA_MOSI_2, LORA_MISO_2, LORA_SCK_2);

LoRaClass LoRa1;
LoRaClass LoRa2;

// Watchdog por Software para LoRa 1
// -------------------------------------------------------------------------
// 8 s, no 3. Los 3 s originales estaban pensados para telemetria a 10 Hz. Con
// el perfil de alcance (SF10) el nodo mas rapido emite cada ~1 s, asi que tres
// perdidas seguidas -- normales en un canal compartido -- bastaban para
// disparar un reinicio de radio que no hacia falta. Y reiniciar LoRa 1 cuesta
// paquetes: el watchdog se convertia en la causa de la perdida que pretendia
// corregir. 8 s siguen detectando un enlace realmente caido.
unsigned long ultimaRecepcion = 0;
const unsigned long TIMEOUT_RECEPCION = 8000;

// Paquetes que la radio ha demodulado con CRC correcto, encajen o no en el
// protocolo. Separa "no llega senal" de "llega senal con formato erroneo".
uint32_t paquetesOidos = 0;

// =========================================================================
// ESTRUCTURAS DE DATOS POR EMISORA
// =========================================================================
struct __attribute__((packed)) DataPackage {
  bool relay1;
  bool relay2;
  bool relay3;
  bool relay4;
  bool relay5;
};

// -------------------------------------------------------------------------
// ACUSE DE ESTADO DEL NODO DE RELES
// -------------------------------------------------------------------------
// Antes, la linea CSV publicaba 'data', es decir, el comando que ESTA placa
// habia enviado. La HMI lo pintaba como "posicion confirmada por la tarjeta"
// y encendia el LED verde aunque el rele no hubiese actuado, o aunque el nodo
// de reles estuviese apagado. Una confirmacion que no puede fallar no
// confirma nada, y ademas dejaba muerta la deteccion de discrepancia que la
// HMI trae precisamente para cazar un solenoide que no responde.
//
// Ahora se publica 'confirmado', que solo cambia cuando el nodo de reles dice
// por radio lo que tiene aplicado. Arranca todo en falso: mientras no haya
// acuse, la HMI muestra las valvulas cerradas y marca discrepancia si mandas
// abrir y nadie contesta, que es el aviso correcto.
const uint8_t ACK_ID = 0xA5;

struct __attribute__((packed)) AckRelays {
  uint8_t id;
  bool relay1;
  bool relay2;
  bool relay3;
  bool relay4;
  bool relay5;
};

DataPackage confirmado;             // posicion real segun el nodo de reles
bool hayAcuse = false;              // ¿ha contestado alguna vez?
unsigned long ultimoAcuse = 0;

// Ultimo nodo del que se recibio telemetria. Solo se usa para etiquetar las
// filas que se publican por un cambio de valvula, que no vienen de ningun nodo.
uint8_t ultimoIdNodo = 0;

struct __attribute__((packed)) TelemetriaPeso {
  uint8_t id;          // ID = 1
  uint32_t tiempo_ms;
  float peso_100Kg;
};

struct __attribute__((packed)) TelemetriaPresionTemp {
  uint8_t id;          // ID = 2
  uint32_t tiempo_ms;
  float presion_PSI;
  float temperatura_C1;
};

// El nodo 3 mide a 10 Hz y transmite cada ~3 s: la estacion terrena podia no
// muestrear nunca el apogeo. Por eso el maximo viaja YA CALCULADO a bordo, en
// vez de deducirse de las muestras que llegan.
//
// Nota: este struct mide ahora 13 bytes, igual que TelemetriaPresionTemp. No
// hay ambiguedad porque se valida ID y tamano juntos, y el CRC de la radio
// descarta los paquetes con el ID corrompido antes de llegar aqui.
struct __attribute__((packed)) TelemetriaAltitud {
  uint8_t id;          // ID = 3
  uint32_t tiempo_ms;
  float altitud_m;
  float altitud_max_m;
};

DataPackage data;

// Variables globales para consolidar la telemetría en la Estación Terrena
uint32_t t_peso = 0, t_presion = 0, t_altitud = 0;
float val_peso = 0.0;
float val_presion = 0.0;
float val_temp = 0.0;
float val_altitud = 0.0;
float val_altitud_max = 0.0;


// Buffer no bloqueante para comandos entrantes por Serial
String comandoBuffer = "";

// =========================================================================
// INICIALIZACIÓN DE LORA 1
// =========================================================================
void iniciarLoRa1() {
  LoRa1.setSPI(SPI_1);
  LoRa1.setPins(LORA_NSS1, LORA_RST1, LORA_DIO01);

  if (!LoRa1.begin(FRECUENCIA_CANAL_1)) {
    Serial.println("❌ Error iniciando LoRa 1");
    return;
  }

  // PERFIL DE MAXIMO ALCANCE. Debe ser IDENTICO en los tres nodos emisores:
  // un solo parametro distinto y la trama no se decodifica.
  LoRa1.setSpreadingFactor(10);       // SF10: -132 dBm
  LoRa1.setSignalBandwidth(125E3);    // 125 kHz
  LoRa1.setCodingRate4(5);            // CR 4/5
  LoRa1.setPreambleLength(10);
  LoRa1.enableCrc();

  Serial.println("✔️ LoRa 1 (Receptor Multi-Nodo) listo");
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(2000);

  data.relay1 = false;
  data.relay2 = false;
  data.relay3 = false;
  data.relay4 = false;
  data.relay5 = false;

  // Sin acuse todavia: se asume cerrado, que es el estado seguro para mostrar
  // cuando no se sabe.
  confirmado = data;

  // 1. LORA 1 (RECEPTOR MULTI-EMISORA)
  SPI_1.begin();
  iniciarLoRa1();

  // 2. LORA 2 (TRANSMISOR DE COMANDOS)
  SPI_2.begin();
  LoRa2.setSPI(SPI_2);
  LoRa2.setPins(LORA_NSS_2, LORA_RST1_2, LORA_DIO0_2);

  if (!LoRa2.begin(FRECUENCIA_CANAL_2)) {
    Serial.println("❌ Error iniciando LoRa 2");
    while (true);
  }
  // CANAL DE COMANDOS: tambien a SF10.
  // Estaba en SF7, unos 9 dB por debajo del enlace de telemetria. Eso hacia
  // del mando el eslabon debil del sistema: los reles habrian dejado de
  // responder mucho antes de perder la telemetria, y a un operador que sigue
  // viendo datos en pantalla eso le parece un fallo del rele, no del alcance.
  // Aqui no hay presupuesto de aire que cuidar: los comandos son esporadicos
  // y el canal 2 no lo comparte nadie.
  // El nodo de reles debe usar estos mismos parametros.
  LoRa2.setSpreadingFactor(10);
  LoRa2.setSignalBandwidth(125E3);
  LoRa2.setCodingRate4(5);
  LoRa2.setPreambleLength(10);
  LoRa2.setTxPower(17);
  LoRa2.enableCrc();

  ultimaRecepcion = millis();

  // Encabezado CSV Unificado
  // FIX HMI: la interfaz HMI-Web3 selecciona el layout por NUMERO DE CAMPOS.
  // Con 11 campos caia en el layout LEGADO (v1..v5,tiempo,peso300,empuje,
  // presion,temp1,temp2) y la altitud se perdia. El formato v3 son 13 campos,
  // terminados en lat,lon.
  Serial.println("Relay1,Relay2,Relay3,Relay4,Relay5,ID_Nodo,T_Receptor_ms,Peso_100Kg,Presion_PSI,Temperatura_C1,Altitud_m,Altitud_Max_m,GPS_Lat,GPS_Lon");
}

// =========================================================================
// PUBLICAR UNA LINEA CSV HACIA LA HMI
// -------------------------------------------------------------------------
// Se emite en dos ocasiones:
//   - cuando llega telemetria de cualquier nodo (el caso normal), y
//   - cuando un acuse cambia la posicion de los actuadores.
//
// El segundo caso es lo que hace que la HMI responda al instante: si solo se
// publicara con la telemetria, el LED de la valvula tardaria hasta un segundo
// entero en reflejar el cambio, que es el tiempo entre tramas del nodo 1.
// Cada fila lleva ya todos los ultimos valores conocidos, asi que publicar una
// de mas no inventa ningun dato: repite los vigentes con la posicion nueva.
// =========================================================================
void publicarLinea(uint8_t idNodo) {
  // Estado REAL de los actuadores, segun el ultimo acuse del nodo de reles.
  // No es lo que se mando: es lo que el nodo dice tener puesto.
  Serial.print(confirmado.relay1); Serial.print(",");
  Serial.print(confirmado.relay2); Serial.print(",");
  Serial.print(confirmado.relay3); Serial.print(",");
  Serial.print(confirmado.relay4); Serial.print(",");
  Serial.print(confirmado.relay5); Serial.print(",");

  Serial.print(idNodo); Serial.print(",");

  // FIX HMI: se emite el millis() DEL RECEPTOR, no el tiempo_ms del nodo.
  // Cada emisora tiene su propio millis(); al consolidarlas en una sola
  // fila, mezclar los tres relojes hacia saltar hacia atras el eje X de
  // las graficas y disparaba "REINICIO DE EMISORA" continuamente.
  // El tiempo propio de cada nodo sigue guardado en t_peso/t_presion/
  // t_altitud por si se quiere usar internamente.
  Serial.print(millis()); Serial.print(",");

  Serial.print(val_peso, 2); Serial.print(",");
  Serial.print(val_presion, 2); Serial.print(",");
  Serial.print(val_temp, 2); Serial.print(",");
  Serial.print(val_altitud, 2); Serial.print(",");

  // Apogeo calculado A BORDO del nodo 3. No es el maximo de lo que llega aqui:
  // con un envio cada ~3 s, el instante del apogeo casi nunca cae en una
  // muestra transmitida.
  Serial.print(val_altitud_max, 2); Serial.print(",");

  // GPS: la HMI espera el par lat,lon al final y lee 0.000000,0.000000 como
  // "sin fix". Ningun nodo manda posicion por ahora, asi que va fijo.
  Serial.println("0.000000,0.000000");
}

// =========================================================================
// DIAGNOSTICO DE RECEPCION
// -------------------------------------------------------------------------
// Un paquete que llega y no encaja se descartaba en SILENCIO. Eso hace que
// "el radio no alcanza" y "el radio alcanza perfectamente pero la trama no
// coincide" se vean exactamente igual desde la estacion terrena: no llega
// nada. Son fallos opuestos y se arreglan en sitios distintos.
//
// Si estas lineas aparecen, el enlace de radio FUNCIONA (hay RSSI) y lo que
// falla es el formato. Si no aparece ninguna y el contador de oidos sigue en
// 0, no esta entrando energia: antena, frecuencia o el emisor.
//
// Las lineas empiezan por '#'. La HMI las marcara como descartadas, que es lo
// correcto: son diagnostico, no telemetria. Se pueden borrar cuando el enlace
// este estable.
// =========================================================================
void diagnosticoDescarte(int bytes, uint8_t id, const char* motivo) {
  Serial.print("# RX descartado: ");
  Serial.print(motivo);
  Serial.print(" | bytes=");
  Serial.print(bytes);
  Serial.print(" (esperados 9/13/13 para ID 1/2/3) | id=");
  Serial.print(id);
  Serial.print(" | RSSI=");
  Serial.print(LoRa1.packetRssi());
  Serial.print(" dBm | SNR=");
  Serial.println(LoRa1.packetSnr(), 1);
}

// =========================================================================
// ENVIAR COMANDOS Y NOTIFICAR
// =========================================================================
void enviarYNotificar() {
  LoRa2.beginPacket();
  LoRa2.write((uint8_t*)&data, sizeof(data));
  LoRa2.endPacket();

  Serial.print("TX_UPDATE:");
  Serial.print(data.relay1); Serial.print(",");
  Serial.print(data.relay2); Serial.print(",");
  Serial.print(data.relay3); Serial.print(",");
  Serial.print(data.relay4); Serial.print(",");
  Serial.println(data.relay5);
}

void imprimirEstados() {
  Serial.println("\n===== ESTADOS RELÉS =====");
  Serial.println("R1: " + String(data.relay1 ? "ON" : "OFF"));
  Serial.println("R2: " + String(data.relay2 ? "ON" : "OFF"));
  Serial.println("R3: " + String(data.relay3 ? "ON" : "OFF"));
  Serial.println("R4: " + String(data.relay4 ? "ON" : "OFF"));
  Serial.println("R5: " + String(data.relay5 ? "ON" : "OFF"));
  Serial.println("=========================\n");
}

// =========================================================================
// PROCESAR UN COMANDO YA COMPLETO (línea terminada en '\n')
// =========================================================================
void procesarComando(String command) {
  command.trim();
  if (command.length() == 0) return;

  bool comandoValido = true;

  if (command == "1")       { data.relay1 = true; }
  else if (command == "01") { data.relay1 = false; }
  else if (command == "2")  { data.relay2 = true; }
  else if (command == "02") { data.relay2 = false; }
  else if (command == "3")  { data.relay3 = true; }
  else if (command == "03") { data.relay3 = false; }
  else if (command == "4")  { data.relay4 = true; }
  else if (command == "04") { data.relay4 = false; }
  else if (command == "5")  { data.relay5 = true; }
  else if (command == "05") { data.relay5 = false; }
  else if (command == "estado") {
    imprimirEstados();
    comandoValido = false;
  }
  else {
    comandoValido = false;
  }

  if (comandoValido) {
    enviarYNotificar();
  }
}

// =========================================================================
// LOOP PRINCIPAL
// =========================================================================
void loop() {

  // --- PARTE 1: ESCUCHA Y DESEMPAQUETADO MULTI-NODO ---
  int tamanoPaquete = LoRa1.parsePacket();

  if (tamanoPaquete > 0) {
    const size_t MAX_PAQUETE = 32;

    paquetesOidos++;

    // FIX: descartar paquetes más grandes que el buffer para evitar
    // desbordamiento de memoria (buffer overflow).
    if ((size_t)tamanoPaquete > MAX_PAQUETE) {
      while (LoRa1.available()) LoRa1.read();
      diagnosticoDescarte(tamanoPaquete, 0, "demasiado grande");
    } else {
      uint8_t buffer[MAX_PAQUETE];
      int leidos = LoRa1.readBytes(buffer, tamanoPaquete);

      // FIX: verificar que se hayan leído realmente todos los bytes
      // esperados antes de interpretar el contenido.
      if (leidos != tamanoPaquete) {
        diagnosticoDescarte(tamanoPaquete, 0, "lectura incompleta");
      } else {
        uint8_t idNodo = buffer[0]; // Primer byte siempre es el ID
        bool paqueteValido = false;

        // DESCRIMINACIÓN POR ID Y TAMAÑO EXACTO
        if (idNodo == 1 && tamanoPaquete == sizeof(TelemetriaPeso)) {
          TelemetriaPeso nodoPeso;
          memcpy(&nodoPeso, buffer, sizeof(TelemetriaPeso));

          t_peso = nodoPeso.tiempo_ms;
          val_peso = nodoPeso.peso_100Kg;
          paqueteValido = true;
        }
        else if (idNodo == 2 && tamanoPaquete == sizeof(TelemetriaPresionTemp)) {
          TelemetriaPresionTemp nodoPT;
          memcpy(&nodoPT, buffer, sizeof(TelemetriaPresionTemp));

          t_presion = nodoPT.tiempo_ms;
          val_presion = nodoPT.presion_PSI;
          val_temp = nodoPT.temperatura_C1;
          paqueteValido = true;
        }
        else if (idNodo == 3 && tamanoPaquete == sizeof(TelemetriaAltitud)) {
          TelemetriaAltitud nodoAlt;
          memcpy(&nodoAlt, buffer, sizeof(TelemetriaAltitud));

          t_altitud = nodoAlt.tiempo_ms;
          val_altitud = nodoAlt.altitud_m;
          val_altitud_max = nodoAlt.altitud_max_m;
          paqueteValido = true;
        }

        // SI EL PAQUETE FUE VÁLIDO, IMPRIMIR LÍNEA CSV
        if (paqueteValido) {
          ultimaRecepcion = millis();
          ultimoIdNodo = idNodo;
          publicarLinea(idNodo);
        } else {
          diagnosticoDescarte(tamanoPaquete, idNodo, "ID o tamano no reconocido");
        }
      }
    }
  }

  // --- PARTE 1b: ACUSES DEL NODO DE RELES (CANAL 2) ---
  // LoRa2 era solo transmisor. Ahora tambien escucha: parsePacket() lo deja
  // en recepcion por si solo entre comando y comando, y como los comandos son
  // esporadicos el canal esta libre practicamente siempre.
  int tamanoAck = LoRa2.parsePacket();
  if (tamanoAck == sizeof(AckRelays)) {
    AckRelays ack;
    if (LoRa2.readBytes((uint8_t*)&ack, sizeof(ack)) == sizeof(ack) && ack.id == ACK_ID) {

      bool cambio = (confirmado.relay1 != ack.relay1) ||
                    (confirmado.relay2 != ack.relay2) ||
                    (confirmado.relay3 != ack.relay3) ||
                    (confirmado.relay4 != ack.relay4) ||
                    (confirmado.relay5 != ack.relay5) ||
                    !hayAcuse;

      confirmado.relay1 = ack.relay1;
      confirmado.relay2 = ack.relay2;
      confirmado.relay3 = ack.relay3;
      confirmado.relay4 = ack.relay4;
      confirmado.relay5 = ack.relay5;
      hayAcuse = true;
      ultimoAcuse = millis();

      // Solo si la posicion cambio: publicar en cada latido de 5 s duplicaria
      // filas sin aportar nada.
      if (cambio) publicarLinea(ultimoIdNodo);
    }
  }

  // El nodo de reles late cada 5 s. Si deja de hacerlo, la posicion que se
  // esta mostrando ya no esta respaldada por nadie y hay que decirlo: seguir
  // pintando la ultima posicion conocida como si fuera actual es la misma
  // mentira que se acaba de quitar de encima.
  if (hayAcuse && (millis() - ultimoAcuse > 15000)) {
    Serial.println("# ENLACE DE MANDO: sin acuse del nodo de reles en 15 s.");
    Serial.println("# La posicion de las valvulas mostrada ya no esta confirmada.");
    ultimoAcuse = millis();   // no repetir el aviso en cada vuelta
  }

  // --- AUTORRECUPERACIÓN POR HARDWARE (RESET LORA 1) ---
  if (millis() - ultimaRecepcion > TIMEOUT_RECEPCION) {
    // Se distingue el reinicio del arranque normal: si en la puesta en marcha
    // solo aparece esta linea una y otra vez, el receptor esta vivo y no oye
    // NADA en el aire; el problema esta en el emisor o en la antena, no aqui.
    Serial.print("# WATCHDOG: sin paquetes validos en ");
    Serial.print(TIMEOUT_RECEPCION / 1000);
    Serial.print(" s. Paquetes oidos desde el arranque: ");
    Serial.println(paquetesOidos);
    iniciarLoRa1();
    ultimaRecepcion = millis();
  }

  // --- PARTE 2: PROCESAMIENTO DE COMANDOS POR SERIAL (LORA 2), NO BLOQUEANTE ---
  // FIX: en vez de Serial.readStringUntil('\n') (que bloquea el loop hasta
  // 1 segundo si no llega el '\n'), se acumulan caracteres sin bloquear y
  // solo se procesa el comando cuando la línea está completa.
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      procesarComando(comandoBuffer);
      comandoBuffer = "";
    } else if (c != '\r') {
      comandoBuffer += c;
      // Salvaguarda: evitar que un comando mal formado crezca sin límite
      if (comandoBuffer.length() > 16) {
        comandoBuffer = "";
      }
    }
  }
}

