// Dos ruedas simuladas para las pruebas: motor de primer orden con zona muerta
// que lee el duty de sus pines y mueve los encoders por sus interrupciones.

#ifndef RUEDAS_H
#define RUEDAS_H

#include "pines.h"

// Pines del robot, escritos aparte del modulo: si alguien los cambia, falla.
inline const int IZQ_AD = 12, IZQ_AT = 14, DER_AD = 13, DER_AT = 15;

struct Rueda {
	int adelante, atras;   // pines del motor
	int alto, bajo;        // canales que la ISR lee como bit alto y bajo
	float mmPulso;
	bool trabada = false;
	float v = 0, x = 0;    // mm/s, mm
	long pulsos = 0;

	// Secuencia de Gray que la ISR cuenta como avance: 00, 10, 11, 01.
	void Escribir() {
		static const int sec[4] = {0b00, 0b10, 0b11, 0b01};
		int c = sec[((pulsos % 4) + 4) % 4];
		flanco(alto, (c >> 1) & 1);
		flanco(bajo, c & 1);
	}
	void Paso(float dt) {
		float duty = ((float)dutyPin[adelante] - (float)dutyPin[atras]) / 2047.0f;
		float util = std::fabs(duty) > 0.25f ? duty : 0.0f;
		v += (util * 260.0f - v) * dt / 0.04f;
		if (trabada) {
			v = 0;
		}
		x += v * dt;
		long meta = std::lround(x / mmPulso);
		while (pulsos != meta) {
			pulsos += meta > pulsos ? 1 : -1;
			Escribir();
		}
	}
};

inline const float mmFabrica = 3.14159265f * 44.5f / 574.0f;
inline Rueda izq{IZQ_AD, IZQ_AT, 35, 32, mmFabrica};
inline Rueda der{DER_AD, DER_AT, 23, 25, mmFabrica};

inline void Milisegundo() {
	relojFalso++;
	izq.Paso(0.001f);
	der.Paso(0.001f);
}

#endif // RUEDAS_H
