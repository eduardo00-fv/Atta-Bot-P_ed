// Arduino.h falso para compilar en la PC la logica de src/<modulo>/*.h.
//
// Da solo lo que esas cabeceras usan del core del ESP32 (3.3.11): las macros de
// matematica, String y un millis() que la prueba controla con relojFalso. Si una
// cabecera de src/ empieza a usar algo mas de Arduino, la prueba no compila: es
// la senal de que esa cabecera ya no es logica pura.

#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>

#define PI         3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

using std::abs;
using std::isfinite;
using std::sqrt;

using String = std::string;

inline unsigned long relojFalso = 0;

inline unsigned long millis() {
	return relojFalso;
}

#endif // ARDUINO_STUB_H
