// Estructuras que todavia no tienen modulo: los contadores de encoder y el LED
// de estado. Tocan hardware o se llenan desde una
// interrupcion, y pasan a sus modulos (configuracion, movimiento, indicadores)
// cuando esos modulos tengan su .cpp.
//
// La logica sin hardware vive en src/<modulo>/*.h y se prueba en la PC
// (Controller/tests). Esta cabecera las incluye todas, asi que los .ino siguen
// viendo los mismos tipos que antes.

#ifndef UTILS_H
#define UTILS_H

#include <Arduino.h>
#include <deque>
#include <map>
#include <array>

#include "src/comun/geometria.h"
#include "src/movimiento/control.h"
#include "src/estimacion/ekf.h"
#include "src/estimacion/registro.h"
#include "src/decision/reglas.h"
#include "src/enjambre/reactiva.h"
#include "src/conducta/estado.h"
#include "src/configuracion/configuracion.h"

//******************************************************************************
// Contadores de encoder y velocidades de las ruedas.
//
// leftPulseCount y rightPulseCount son del lazo de control y se ponen en cero
// entre instrucciones. odoLeft y odoRight son los MISMOS pulsos acumulados desde
// el arranque, que nadie resetea: los usa el EKF, que no puede perder lo que se
// movio entre un reset y otro ni lo que se mueve con PWM crudo fuera del lazo.
// Con 32 bits alcanzan para unos 500 km.
//******************************************************************************
struct MovementMetrics {
	volatile int leftPulseCount = 0;
	volatile int rightPulseCount = 0;
	volatile long odoLeft = 0;
	volatile long odoRight = 0;
	int pastLeftPulseCount = 0;
	int pastRightPulseCount = 0;
	float currentLeftSpeed = 0.0;
	float currentRightSpeed = 0.0;
	float leftSpeedRef = 0.0;
	float rightSpeedRef = 0.0;
	unsigned long previousMillis = 0;
	unsigned long steadyStatePreviousMillis = 0;

	//**************************************************************************
	// Pone en cero los contadores y velocidades del lazo de control (no los de
	// odometria).
	//**************************************************************************
	void Reset() {
		leftPulseCount = 0;
		rightPulseCount = 0;
		pastLeftPulseCount = 0;
		pastRightPulseCount = 0;
		currentLeftSpeed = 0.0;
		currentRightSpeed = 0.0;
		leftSpeedRef = 0.0;
		rightSpeedRef = 0.0;
	}
};


//******************************************************************************
// Control no bloqueante del LED WS2812 de estado: apagado, color fijo o
// parpadeo.
//
// Los metodos solo cambian el modo; Update(), que se llama en cada vuelta de
// loop(), es la que escribe en el LED.
//******************************************************************************
struct LedController {
	enum State { OFF, SOLID, BLINKING };
	State currentState = OFF;
	uint8_t red = 0, green = 0, blue = 0, brightness = 0;
	unsigned long lastUpdate = 0, interval = 500;
	bool blinkState = false;

	//**************************************************************************
	// Pone el LED en un color fijo.
	//
	// @param r Rojo, 0-255.
	// @param g Verde, 0-255.
	// @param b Azul, 0-255.
	// @param bright Brillo, 0-255.
	//**************************************************************************
	void SetSolid(uint8_t r, uint8_t g, uint8_t b, uint8_t bright = 255) {
		red = r;
		green = g;
		blue = b;
		brightness = bright;
		currentState = SOLID;
	}

	//**************************************************************************
	// Pone el LED a parpadear en un color.
	//
	// @param r Rojo, 0-255.
	// @param g Verde, 0-255.
	// @param b Azul, 0-255.
	// @param bright Brillo, 0-255.
	// @param intervalMs Medio periodo del parpadeo, en ms.
	//**************************************************************************
	void SetBlink(uint8_t r, uint8_t g, uint8_t b, uint8_t bright = 255, unsigned long intervalMs = 250) {
		red = r;
		green = g;
		blue = b;
		brightness = bright;
		interval = intervalMs;
		currentState = BLINKING;
		lastUpdate = 0;
	}

	//**************************************************************************
	// Apaga el LED.
	//**************************************************************************
	void SetOff() {
		currentState = OFF;
	}


	void Update();
};

#endif // UTILS_H
