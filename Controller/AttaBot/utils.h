// El LED de estado, que pasa a su modulo (indicadores) cuando tenga su .cpp.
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
#include "src/movimiento/giro.h"
#include "src/movimiento/movimiento.h"
#include "src/estimacion/ekf.h"
#include "src/estimacion/registro.h"
#include "src/decision/reglas.h"
#include "src/enjambre/reactiva.h"
#include "src/conducta/estado.h"
#include "src/configuracion/configuracion.h"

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
