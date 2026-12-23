// Arduino.h falso para compilar en la PC la logica de src/<modulo>/.
//
// Da solo lo que esos modulos usan del core del ESP32 (3.3.11): las macros de
// matematica, String, Serial, ESP y un reloj que la prueba controla con
// relojFalso (delay() lo adelanta). Si un modulo de src/ empieza a usar algo
// mas de Arduino, la prueba no compila: es la senal de que hay que decidir si
// eso es parte de su contrato.

#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define PI         3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define HEX 16
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

using std::abs;
using std::isfinite;
using std::sqrt;

class String : public std::string {
public:
	String() = default;
	String(const char *s) : std::string(s) {}
	String(const std::string &s) : std::string(s) {}
	String(uint32_t v, int base) {
		char b[16];
		std::snprintf(b, sizeof(b), base == HEX ? "%x" : "%u", (unsigned)v);
		assign(b);
	}
#ifdef FIRMWARE_COMPLETO
	// Solo para compilar el sketch entero (firmware_test.cpp).
	String(int v) : std::string(std::to_string(v)) {}
	int indexOf(char c, int desde = 0) const { return Pos(find(c, desde)); }
	String substring(int a) const { return String(substr(a)); }
	String substring(int a, int b) const { return String(substr(a, b - a)); }
	long toInt() const { return std::atol(c_str()); }
	float toFloat() const { return std::atof(c_str()); }
	void trim() {
		size_t a = find_first_not_of(" \t\r\n");
		*this = a == npos ? String() : String(substr(a, find_last_not_of(" \t\r\n") - a + 1));
	}

private:
	static int Pos(size_t p) { return p == npos ? -1 : (int)p; }
#endif
};

inline unsigned long relojFalso = 0;

inline unsigned long millis() {
	return relojFalso;
}

inline void delay(unsigned long ms) {
	relojFalso += ms;
}

// Serial descarta lo que se imprime: las pruebas miran el estado, no el texto.
struct SerialFalso {
	void print(const char *) {}
	void println(const char *) {}
	int printf(const char *, ...) { return 0; }
#ifdef FIRMWARE_COMPLETO
	void begin(unsigned long) {}
	int available() { return 0; }
	String readStringUntil(char) { return String(); }
	void println(const String &) {}
	void println() {}
#endif
};
inline SerialFalso Serial;

struct EspFalso {
	uint64_t getEfuseMac() { return 0x0000a1b2c3d4ULL; }
	void restart() {}
};
inline EspFalso ESP;

#endif // ARDUINO_STUB_H
