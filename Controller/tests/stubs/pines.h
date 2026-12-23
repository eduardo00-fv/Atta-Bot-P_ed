// Pines, interrupciones y LEDC falsos, para los modulos que tocan hardware.
//
// Va aparte de Arduino.h a proposito: solo la prueba que lo incluye deja que su
// modulo use pines. Un modulo de logica pura que empiece a usarlos no compila.

#ifndef PINES_STUB_H
#define PINES_STUB_H

#include <Arduino.h>

#define IRAM_ATTR
#define INPUT 1
#define INPUT_PULLUP 5
#define CHANGE 3
#define digitalPinToInterrupt(p) (p)

inline int nivelPin[40] = {};
inline int modoPin[40] = {};
inline uint32_t dutyPin[40] = {};
inline int bitsPin[40] = {};
inline void (*interrupcionPin[40])() = {};

inline void pinMode(int pin, int modo) { modoPin[pin] = modo; }
inline int digitalRead(int pin) { return nivelPin[pin]; }
inline void attachInterrupt(int pin, void (*f)(), int) { interrupcionPin[pin] = f; }
inline void noInterrupts() {}
inline void interrupts() {}

inline bool ledcAttach(int pin, uint32_t, int bits) {
	bitsPin[pin] = bits;
	return true;
}
inline void ledcWrite(int pin, uint32_t duty) { dutyPin[pin] = duty; }
inline uint32_t ledcReadFreq(int) { return 20000; }

// Cambia un pin y dispara su interrupcion, como el flanco de un encoder.
inline void flanco(int pin, int nivel) {
	if (nivelPin[pin] != nivel) {
		nivelPin[pin] = nivel;
		if (interrupcionPin[pin]) {
			interrupcionPin[pin]();
		}
	}
}

#endif // PINES_STUB_H
