// Estructuras que todavia no tienen modulo: los sesgos de la IMU, los contadores
// de encoder y el LED de estado. Tocan hardware o se llenan desde una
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
#include "src/decision/reglas.h"
#include "src/enjambre/reactiva.h"
#include "src/conducta/estado.h"

//******************************************************************************
// Sesgos de giroscopo, acelerometro y magnetometro de la IMU.
//
// Se guardan en la NVS (namespace attabot-config) con SaveIMUBias y SetupIMU los
// restaura en cada arranque.
//******************************************************************************
struct BiasStore {
	int32_t biasGyroX  = 0;
	int32_t biasGyroY  = 0;
	int32_t biasGyroZ  = 0;
	int32_t biasAccelX = 0;
	int32_t biasAccelY = 0;
	int32_t biasAccelZ = 0;
	int32_t biasCPassX = 0;
	int32_t biasCPassY = 0;
	int32_t biasCPassZ = 0;

	//**************************************************************************
	// Dice si hay una calibracion guardada: alguno de los sesgos del giroscopo
	// es distinto de cero.
	//
	// @return true si la calibracion es utilizable.
	//**************************************************************************
	bool IsValid() const {
		return biasGyroX != 0 || biasGyroY != 0 || biasGyroZ != 0;
	}

	//**************************************************************************
	// Pone todos los sesgos en cero.
	//**************************************************************************
	void Clear() {
		biasGyroX  = 0;
		biasGyroY  = 0;
		biasGyroZ  = 0;
		biasAccelX = 0;
		biasAccelY = 0;
		biasAccelZ = 0;
		biasCPassX = 0;
		biasCPassY = 0;
		biasCPassZ = 0;
	}
};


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
