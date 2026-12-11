// Trazas de depuracion por serie, para el sketch y para los modulos de src/.
//
// Con DebugSerial definido, DebugSerialPrint/Println/Printf escriben por Serial;
// sin el, desaparecen al compilar.

#ifndef COMUN_DEPURACION_H
#define COMUN_DEPURACION_H

#include <Arduino.h>

// Descomentar solo para debug
#define DebugSerial
#ifdef DebugSerial
#define DebugSerialPrint(x) Serial.print(x)
#define DebugSerialPrintln(x) Serial.println(x)
#define DebugSerialPrintf(x, ...) Serial.printf(x, ##__VA_ARGS__)
#else
#define DebugSerialPrint(x)
#define DebugSerialPrintln(x)
#define DebugSerialPrintf(x, ...)
#endif

#endif // COMUN_DEPURACION_H
