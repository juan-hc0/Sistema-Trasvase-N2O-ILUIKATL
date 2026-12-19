# Sistema de trasvase de N₂O — ILUIKATL

Código fuente de los nodos electrónicos desarrollados para la tesis:

> **Implementación de un sistema electrónico de monitoreo y accionamiento remoto para el trasvase de óxido nitroso en un cohete experimental de propulsión híbrida**
>
> Instituto Politécnico Nacional — Escuela Superior de Ingeniería Mecánica y Eléctrica (ESIME)
>
> Arias Blancas Alan Bladimir · Hernández Casillas Juan José · Vieyra Trejo Jonathan Emiliano

## Introducción

En la cohetería híbrida, el **trasvase** es la operación mediante la cual el óxido nitroso (N₂O) se transfiere desde un cilindro de suministro hacia el tanque de oxidante del cohete, con el vehículo ya colocado en la plataforma de lanzamiento y momentos antes del despegue. El flujo se basa en la diferencia de presión entre ambos recipientes, que se mantiene liberando vapor del tanque del cohete a través de una válvula de venteo.

Por razones de seguridad, esta operación debe realizarse de forma remota. Además, la cantidad de óxido nitroso cargada y sus condiciones de presión y temperatura al final del llenado determinan el desempeño del motor: definen la masa de oxidante disponible, el flujo de oxidante y el empuje al momento del encendido. Por ello, un sistema de trasvase debe permitir medir con precisión la cantidad de N₂O cargada, operarse de manera remota y segura, y monitorear en todo momento las condiciones del tanque.

Este repositorio contiene el firmware de los nodos que conforman dicho sistema, desarrollado para el cohete híbrido del equipo **ILUIKATL Space**, equipo de estudiantes y egresados del IPN que obtuvo el segundo lugar en la categoría de cohetes híbridos de la *Latin America Space Challenge (LASC) 2026*.

## Arquitectura general

Los nodos se comunican de forma inalámbrica con una estación terrena mediante radios **LoRa**, lo que permite al operador accionar las válvulas y monitorear las variables del proceso desde una distancia segura.

| Nodo | Carpeta | Microcontrolador | Función |
|------|---------|------------------|---------|
| Estación terrena | [`estacion_terrena_corregido`](estacion_terrena_corregido) | STM32 | Usa dos radios LoRa: el canal 1 (433 MHz) recibe la telemetría de los nodos y el canal 2 (434 MHz) envía los comandos al nodo de relés. Publica por puerto serie una línea CSV unificada que consume la interfaz HMI del operador, y recibe de ella los comandos de accionamiento. |
| Nodo de relés (actuadores) | [`nodo_reles_esp32`](nodo_reles_esp32) | ESP32 | Recibe comandos de la estación terrena por LoRa (canal 2, 434 MHz) y acciona los relés de las válvulas y el servo de la válvula de llenado. Devuelve el estado real de los actuadores como confirmación. |
| Nodo 2 — Presión y temperatura | [`nodo2_presion_temp`](nodo2_presion_temp) | STM32 | Mide la presión (transductor analógico) y la temperatura (termopar con MAX6675), envía la telemetría por LoRa y registra los datos en una memoria microSD. |
| Nodo 3 — Altitud | [`nodo3_altitud`](nodo3_altitud) | ESP32-C3 | Estima la altitud con un sensor BME280 e IMU MPU6050, transmite la telemetría por LoRa y gestiona la salida de activación del paracaídas. |

## Uso

Cada carpeta contiene un sketch de Arduino (`.ino`) con el mismo nombre que la carpeta, por lo que puede abrirse directamente en el IDE de Arduino. Antes de compilar, selecciona la placa correspondiente a cada nodo (ESP32, STM32 o ESP32-C3; la estación terrena usa STM32) e instala las bibliotecas indicadas en los `#include` de cada archivo (por ejemplo `LoRa`, `ESP32Servo`, `max6675`, `SdFat`, `Adafruit_BME280` y `Adafruit_MPU6050`).

La configuración de radio LoRa (frecuencia, *spreading factor*, ancho de banda, etc.) de cada nodo debe ser idéntica a la del receptor correspondiente en la estación terrena.
