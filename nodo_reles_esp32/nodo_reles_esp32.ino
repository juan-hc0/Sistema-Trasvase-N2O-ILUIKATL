// =====================================================
// NODO DE ACTUADORES (RELES + SERVO) - ESP32
// -----------------------------------------------------
// Recibe comandos de la estacion terrena por LoRa canal 2 (434 MHz) y
// DEVUELVE sus estados reales, para que la estacion terrena informe de la
// posicion que tienen los actuadores y no de la que ella misma pidio.
//
// La configuracion de radio debe ser IDENTICA a la de LoRa2 en la estacion
// terrena. El spreading factor en particular: con SF distinto la senal no es
// demodulable y este nodo no oye absolutamente nada.
// =====================================================

// -------------------------------------------------------------------------
// GUARDA DE PLACA
// Con cinco sketches para tres familias de microcontrolador distintas, dejar
// seleccionada la placa del sketch anterior es facil, y el compilador lo
// delata con errores que no apuntan al problema real (por ejemplo, que
// HardwareSerial::begin no acepta pines: eso no es un fallo del codigo, es
// que se esta compilando con el core equivocado).
// -------------------------------------------------------------------------
#if !defined(ARDUINO_ARCH_ESP32)
  #error "Placa equivocada. Este sketch es el NODO DE RELES (ESP32). En Herramientas > Placa elige una placa ESP32."
#endif

#include "BluetoothSerial.h"
#include <SPI.h>
#include <LoRa.h>
#include <ESP32Servo.h> // Librería requerida para control de servos en ESP32

// =====================================================
// BLUETOOTH
// =====================================================
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Bluetooth no está habilitado. Por favor, ejecute 'make menuconfig' para habilitarlo."
#endif

BluetoothSerial SerialBT;

// =====================================================
// SERVO VÁLVULA DE LLENADO (GPIO 14)
// =====================================================
Servo servoLlenado;
const int pinServo = 14; //13 y 14

// Ajusta estos ángulos según el tope mecánico de tu válvula
const int ANGULO_CERRADO = 55;
const int ANGULO_ABIERTO = 185;

// =====================================================
// INDICADORES ACÚSTICOS Y VISUALES
// =====================================================
const int pinBuzzer = 4;  // BZ_1 en D4 (Transistor NPN 2N2222A)
const int pinLED    = 2;  // LED_1 en D2

// =====================================================
// RELAYS / VÁLVULAS
// =====================================================
/*
const int relay1 = 33; // Válvula Llenado (Solenoide / Control Servo)
const int relay2 = 32;
const int relay3 = 27;
const int relay4 = 26;
const int relay5 = 25; // Válvula Principal / Despegue
*/

const int relay1 = 26; // Válvula Llenado (Solenoide / Control Servo)
const int relay2 = 26;
const int relay3 = 25;
const int relay4 = 33;
const int relay5 = 32; // Válvula Principal / Despegue



// =====================================================
// LORA PINS (ESP32 VSPI NATIVO)
// =====================================================
#define SCK   18
#define MISO  19
#define MOSI  23
#define SS    5

#define RST   -1
#define DIO0  -1

const long FRECUENCIA_CANAL_2 = 434.0E6;

// =====================================================
// VARIABLES DE ESTADO
// =====================================================
bool estadoRelay1 = false;
bool estadoRelay2 = false;
bool estadoRelay3 = false;
bool estadoRelay4 = false;
bool estadoRelay5 = false;

struct __attribute__((packed)) DataPackage {
  bool relay1;
  bool relay2;
  bool relay3;
  bool relay4;
  bool relay5;
};

DataPackage data;

// =====================================================
// ACUSE DE ESTADO HACIA LA ESTACION TERRENA
// -----------------------------------------------------
// Hasta ahora la estacion terrena publicaba en la telemetria SU PROPIA
// variable de comando, asi que el LED verde de "valvula confirmada" en la HMI
// se encendia aunque el rele no hubiese actuado -- incluso con este nodo
// apagado o fuera de alcance. Confirmaba que el comando se habia enviado, no
// que la valvula se hubiese movido, que es justo lo que hay que saber.
//
// El acuse lleva un byte de identificacion y mide 6 bytes, distinto de los 5
// del comando: asi ninguno de los dos extremos puede confundir un paquete con
// el otro aunque compartan frecuencia.
// =====================================================
const uint8_t ACK_ID = 0xA5;

struct __attribute__((packed)) AckRelays {
  uint8_t id;
  bool relay1;
  bool relay2;
  bool relay3;
  bool relay4;
  bool relay5;
};

static_assert(sizeof(AckRelays) == 6,
              "AckRelays debe medir 6 bytes: la estacion terrena valida por tamano");
static_assert(sizeof(DataPackage) == 5,
              "DataPackage debe medir 5 bytes para coincidir con la estacion terrena");

// Latido: aunque nadie mande comandos, el nodo repite su estado cada pocos
// segundos. Sin esto, un reinicio de esta placa (que deja los reles cerrados)
// pasaria inadvertido en la estacion terrena, que seguiria mostrando la ultima
// posicion conocida indefinidamente.
unsigned long ultimoAck = 0;
const unsigned long INTERVALO_ACK_MS = 5000;

// Buffers de linea para USB y Bluetooth (lectura no bloqueante, ver loop)
String bufUSB = "";
String bufBT  = "";

// =====================================================
// AVISADOR ACUSTICO NO BLOQUEANTE
// -----------------------------------------------------
// Antes los avisos se hacian con delay() y ADEMAS sonaban ANTES de conmutar,
// asi que el rele no se movia hasta que terminaba el pitido: 100 ms en las
// valvulas 1-4 y 3.2 SEGUNDOS en la principal. Ese era el retraso que se veia
// en la interfaz, y durante el, el nodo no atendia la radio: un comando de
// cierre lanzado dentro de esa ventana se perdia entero.
//
// Ahora el aviso es una maquina de estados que avanza desde el loop(). La
// conmutacion es inmediata y el sonido acompana, no precede.
//
// OJO AL CAMBIO DE COMPORTAMIENTO: la valvula principal ya NO tiene 3.2 s de
// pre-aviso antes de abrir; abre al instante y la alarma suena a la vez. La
// barrera previa a abrirla sigue existiendo, pero esta en la HMI (hay que
// ARMAR V-05, el armado caduca a los 60 s y se consume al abrir).
// =====================================================
enum TipoAviso { AVISO_NINGUNO, AVISO_CORTO, AVISO_PRINCIPAL };

TipoAviso avisoActivo = AVISO_NINGUNO;
int  avisoPaso = 0;
bool avisoSonando = false;
unsigned long avisoProximoCambio = 0;

const int AVISO_PRINCIPAL_CICLOS = 20;

// Decide que aviso corresponde comparando el estado nuevo con el actual.
// No suena nada aqui: solo decide.
TipoAviso decidirAviso(bool nuevo1, bool nuevo2, bool nuevo3, bool nuevo4, bool nuevo5) {
  if (nuevo5 && !estadoRelay5) return AVISO_PRINCIPAL;

  if ((nuevo1 && !estadoRelay1) ||
      (nuevo2 && !estadoRelay2) ||
      (nuevo3 && !estadoRelay3) ||
      (nuevo4 && !estadoRelay4)) {
    return AVISO_CORTO;
  }
  return AVISO_NINGUNO;
}

void iniciarAviso(TipoAviso tipo) {
  if (tipo == AVISO_NINGUNO) return;

  avisoActivo  = tipo;
  avisoPaso    = 0;
  avisoSonando = true;

  if (tipo == AVISO_PRINCIPAL) {
    Serial.println("⚠️ ALERTA: ¡Válvula Principal ABIERTA!");
    SerialBT.println("⚠️ ALERTA: ¡Válvula Principal ABIERTA!");
    tone(pinBuzzer, 4000);
    digitalWrite(pinLED, LOW);
    avisoProximoCambio = millis() + 90;
  } else {
    tone(pinBuzzer, 3800);
    avisoProximoCambio = millis() + 100;
  }
}

// Se llama en cada vuelta del loop. Nunca espera.
void atenderAviso() {
  if (avisoActivo == AVISO_NINGUNO) return;
  if ((long)(millis() - avisoProximoCambio) < 0) return;

  if (avisoActivo == AVISO_CORTO) {
    noTone(pinBuzzer);
    avisoActivo = AVISO_NINGUNO;
    return;
  }

  // AVISO_PRINCIPAL: alterna 90 ms de tono y 70 ms de silencio
  if (avisoSonando) {
    noTone(pinBuzzer);
    digitalWrite(pinLED, HIGH);
    avisoSonando = false;
    avisoPaso++;
    if (avisoPaso >= AVISO_PRINCIPAL_CICLOS) {
      avisoActivo = AVISO_NINGUNO;
      return;
    }
    avisoProximoCambio = millis() + 70;
  } else {
    tone(pinBuzzer, 4000);
    digitalWrite(pinLED, LOW);
    avisoSonando = true;
    avisoProximoCambio = millis() + 90;
  }
}

// =====================================================
// ACTUALIZAR RELAYS Y SERVO FÍSICOS
// =====================================================
void actualizarRelays() {
  // Manejo de Relés (Lógica Inversa habitual en módulos optoacoplados)
  digitalWrite(relay1, estadoRelay1 ? LOW : HIGH);
  digitalWrite(relay2, estadoRelay2 ? LOW : HIGH);
  digitalWrite(relay3, estadoRelay3 ? LOW : HIGH);
  digitalWrite(relay4, estadoRelay4 ? LOW : HIGH);
  digitalWrite(relay5, estadoRelay5 ? LOW : HIGH);

  // Control en paralelo de la válvula Servo
  if (estadoRelay1) {
    servoLlenado.write(ANGULO_ABIERTO);
  } else {
    servoLlenado.write(ANGULO_CERRADO);
  }
}

// =====================================================
// ENVIAR ACUSE DE ESTADO
// -----------------------------------------------------
// Se llama SIEMPRE despues de actualizarRelays(), nunca antes: lo que viaja
// tiene que ser la posicion ya aplicada, no la intencion.
// =====================================================
void enviarAck() {
  AckRelays ack;
  ack.id     = ACK_ID;
  ack.relay1 = estadoRelay1;
  ack.relay2 = estadoRelay2;
  ack.relay3 = estadoRelay3;
  ack.relay4 = estadoRelay4;
  ack.relay5 = estadoRelay5;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&ack, sizeof(ack));
  LoRa.endPacket();

  ultimoAck = millis();
}

// =====================================================
// PROCESAR COMANDOS LOCALES (USB / BLUETOOTH)
// =====================================================
void procesarComando(String command, String origen) {
  command.trim();
  if (command.length() == 0) return;

  // Guardamos copias de los estados actuales para evaluar el cambio antes de sobreescribir
  bool prox1 = estadoRelay1;
  bool prox2 = estadoRelay2;
  bool prox3 = estadoRelay3;
  bool prox4 = estadoRelay4;
  bool prox5 = estadoRelay5;

  if (command == "1")       { prox1 = true; }
  else if (command == "01") { prox1 = false; }
  else if (command == "2")  { prox2 = true; }
  else if (command == "02") { prox2 = false; }
  else if (command == "3")  { prox3 = true; }
  else if (command == "03") { prox3 = false; }
  else if (command == "4")  { prox4 = true; }
  else if (command == "04") { prox4 = false; }
  else if (command == "5")  { prox5 = true; }
  else if (command == "05") { prox5 = false; }
  else if (command == "estado") {
    // Función de consulta rápida, no altera estados
    String e1 = estadoRelay1 ? "ENCENDIDO" : "APAGADO";
    String e5 = estadoRelay5 ? "ENCENDIDO" : "APAGADO";
    Serial.println("Relay 1: " + e1 + " | Relay 5: " + e5);
    SerialBT.println("Relay 1: " + e1 + " | Relay 5: " + e5);
    return;
  } else {
    Serial.println(origen + ": Comando no reconocido");
    return;
  }

  // Se decide el aviso ANTES de sobrescribir los estados (necesita comparar),
  // pero no suena hasta despues de conmutar.
  TipoAviso aviso = decidirAviso(prox1, prox2, prox3, prox4, prox5);

  // Guardamos los estados finales
  estadoRelay1 = prox1;
  estadoRelay2 = prox2;
  estadoRelay3 = prox3;
  estadoRelay4 = prox4;
  estadoRelay5 = prox5;

  actualizarRelays();   // conmutacion INMEDIATA

  // Un mando local (USB o BT) tambien tiene que verse en la estacion terrena:
  // si no, la HMI mostraria una posicion desfasada sin saberlo.
  enviarAck();

  iniciarAviso(aviso);  // el sonido acompana, no precede

  Serial.println(origen + ": Actuadores actualizados");
  SerialBT.println(origen + ": Actuadores actualizados");
}

// =====================================================
// LECTURA DE LINEA NO BLOQUEANTE (USB / BT)
// -----------------------------------------------------
// readStringUntil('\n') bloquea hasta 1 s si la linea llega incompleta, y
// durante ese segundo este nodo no atiende la radio: un comando de la
// estacion terrena que caiga en esa ventana se pierde entero.
// =====================================================
void leerLinea(Stream& puerto, String& buffer, const char* origen) {
  while (puerto.available()) {
    char c = puerto.read();
    if (c == '\n') {
      procesarComando(buffer, origen);
      buffer = "";
    } else if (c != '\r') {
      buffer += c;
      if (buffer.length() > 16) buffer = "";   // linea absurda: se descarta
    }
  }
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  pinMode(pinBuzzer, OUTPUT);
  pinMode(pinLED, OUTPUT);
  digitalWrite(pinBuzzer, LOW);
  digitalWrite(pinLED, LOW);

  pinMode(relay1, OUTPUT);
  pinMode(relay2, OUTPUT);
  pinMode(relay3, OUTPUT);
  pinMode(relay4, OUTPUT);
  pinMode(relay5, OUTPUT);

  // Inicialización y calibración de rango del Servo (500us a 2400us estándar para servos de 180°)
  ESP32PWM::allocateTimer(0);
  servoLlenado.setPeriodHertz(50);
  servoLlenado.attach(pinServo, 500, 2400);

  // Estado inicial de seguridad: Relés apagados y Servo en ángulo cerrado
  actualizarRelays();

  Serial.begin(115200);
  SerialBT.begin("ESP32_Valvulas");

  SPI.begin(SCK, MISO, MOSI, SS);
  LoRa.setPins(SS, RST, DIO0);

  Serial.println("Iniciando LoRa en Canal 2 (434.0 MHz)...");

  if (!LoRa.begin(FRECUENCIA_CANAL_2)) {
    Serial.println("❌ Error iniciando LoRa en Canal 2");
    while (true) {
      digitalWrite(pinLED, HIGH);
      tone(pinBuzzer, 400);
      delay(100);
      digitalWrite(pinLED, LOW);
      noTone(pinBuzzer);
      delay(100);
    }
  }

  // -----------------------------------------------------
  // PERFIL DE RADIO. IDENTICO al de LoRa2 en la estacion terrena.
  //
  // El SF era 7 y la estacion terrena paso a 10: esa sola diferencia dejo
  // este nodo completamente sordo. El spreading factor y el ancho de banda
  // tienen que coincidir SIEMPRE en los dos extremos; el coding rate y la
  // longitud viajan dentro de la cabecera explicita y se deducen solos, y un
  // preambulo mas largo del esperado es inofensivo. Se fijan los cinco de
  // todos modos para que ambos lados queden descritos igual.
  // -----------------------------------------------------
  LoRa.setSpreadingFactor(10);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(10);
  LoRa.setTxPower(17);
  LoRa.enableCrc();

  // Tono Musical de Éxito al encender la placa
  digitalWrite(pinLED, HIGH);
  tone(pinBuzzer, 3500);
  delay(100);
  noTone(pinBuzzer);
  delay(50);
  tone(pinBuzzer, 4000);
  delay(120);
  noTone(pinBuzzer);

  // Primer acuse: anuncia a la estacion terrena que este nodo arranco y que
  // todos los actuadores estan cerrados.
  enviarAck();

  Serial.println("==================================================");
  Serial.println("Sistema PCB Actuadores (Relés + Servo) Listo");
  Serial.println("LoRa canal 2 @ SF10 - acuse de estado activo");
  Serial.println("==================================================");
}

// =====================================================
// LOOP PRINCIPAL
// =====================================================
void loop() {
  // Avanza la secuencia acustica en curso, si la hay. No espera nunca.
  atenderAviso();

  // Comandos locales, sin bloquear la radio
  leerLinea(SerialBT, bufBT,  "BT");
  leerLinea(Serial,   bufUSB, "USB");

  // Procesamiento de comandos entrantes vía Radio LoRa
  int packetSize = LoRa.parsePacket();

  if (packetSize == sizeof(DataPackage)) {
    LoRa.readBytes((uint8_t*)&data, sizeof(data));

    // Se decide el aviso antes de sobrescribir los estados; suena despues.
    TipoAviso aviso = decidirAviso(data.relay1, data.relay2, data.relay3,
                                   data.relay4, data.relay5);

    // Actualizamos los estados globales
    estadoRelay1 = data.relay1;
    estadoRelay2 = data.relay2;
    estadoRelay3 = data.relay3;
    estadoRelay4 = data.relay4;
    estadoRelay5 = data.relay5;

    // Ejecutamos la conmutación física (Relés + Servo). Es lo PRIMERO que
    // ocurre tras decodificar: nada se interpone entre el comando y el rele.
    actualizarRelays();

    // Y contestamos de inmediato con lo que quedo aplicado, para que la HMI
    // pueda pintar la posicion real sin esperar.
    enviarAck();

    iniciarAviso(aviso);

    Serial.println("===== PAQUETE LORA CANAL 2 RECIBIDO =====");
    Serial.print("Relay 1 / Servo Llenado: "); Serial.println(estadoRelay1);
    Serial.print("Relay 5 (Válvula Principal): "); Serial.println(estadoRelay5);
    Serial.print("RSSI: ");    Serial.println(LoRa.packetRssi());
    Serial.println("========================================");
  }

  // Latido de estado
  if (millis() - ultimoAck >= INTERVALO_ACK_MS) {
    enviarAck();
  }
}
