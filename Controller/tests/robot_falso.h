// El firmware entero corriendo en la PC: los .ino con hardware falso, sobre dos
// ruedas simuladas, un yaw que sale de ellas y la Base al otro lado del UDP.

#ifndef ROBOT_FALSO_H
#define ROBOT_FALSO_H

#define FIRMWARE_COMPLETO
#define RED_SECRETOS "secretos_prueba.h"
#include "firmware/sketch.h"
#include "ruedas.h"

#include "AttaBot/src/red/red.cpp"
#include "AttaBot/src/configuracion/configuracion.cpp"
#ifndef SIN_MODULO_MOVIMIENTO   // para comparar con versiones viejas
#include "AttaBot/src/movimiento/movimiento.cpp"
#endif
// En el orden en que los concatena Arduino.
#include "AttaBot/AttaBot.ino"
#include "AttaBot/comandos.ino"
#include "AttaBot/estados.ino"
#include "AttaBot/motores.ino"
#include "AttaBot/navegacion.ino"
#include "AttaBot/perifericos.ino"
#include "AttaBot/sensores.ino"

namespace robot {

const double trochaMm = 83.0;   // centerToWheelDistance * 2

inline double avance() { return (izq.x + der.x) / 2; }

// Obstaculo delante: la proximidad lo ve hasta que el robot retrocede 30 mm o
// gira mas de 45 grados.
inline bool caja = false;
inline double cajaRumbo = 0;
inline double cajaAvance = 0;

inline bool veCaja() {
	return caja && std::fabs(rumboFalso - cajaRumbo) < 45 && avance() > cajaAvance - 30;
}

// Un milisegundo: fisica, sensores y una vuelta de loop().
inline void ms(int n = 1) {
	for (int i = 0; i < n; i++) {
		Milisegundo();
		// TURN positivo: rueda izquierda adelante, y el yaw de la IMU sube.
		rumboFalso = (izq.x - der.x) / trochaMm * RAD_TO_DEG;
		proximidadFalsa = veCaja() ? 200 : 0;
		loop();
	}
}

inline void ponerCaja() {
	caja = true;
	cajaRumbo = rumboFalso;
	cajaAvance = avance();
}

inline void manda(const char *comando) {
	udpFalso.entrante = comando;
	udpFalso.origen = IPAddress(192, 168, 0, 100);
	ms();
}

// Cuantos mensajes enviados desde el indice dado empiezan con un texto.
inline int enviados(const char *prefijo, size_t desde = 0) {
	int n = 0;
	for (size_t i = desde; i < udpFalso.enviados.size(); i++) {
		n += udpFalso.enviados[i].rfind(prefijo, 0) == 0;
	}
	return n;
}

inline bool espera(int tope, bool (*listo)()) {
	for (int i = 0; i < tope; i++) {
		if (listo()) {
			return true;
		}
		ms();
	}
	return false;
}

inline bool quieto() {
	return instructionList.empty() && (state == WAIT || state == READ_INSTRUCTION) &&
	       std::fabs(izq.v) < 0.5f && std::fabs(der.v) < 0.5f;
}

inline void arranca() {
	relojFalso = 1000;
	WiFi.estado = WL_CONNECTED;
	setup();
	manda("CONFIG|1");
	manda("CONFIG|START|192.168.0.255");
	ms(1000);
}

}  // namespace robot

#endif // ROBOT_FALSO_H
