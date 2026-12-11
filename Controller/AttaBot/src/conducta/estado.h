// Estado de la conducta del robot: los estados de la maquina, la busqueda por
// color, la instruccion interrumpida, el contador de evasiones y los sensores
// de obstaculo.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef CONDUCTA_ESTADO_H
#define CONDUCTA_ESTADO_H

#include <Arduino.h>

//******************************************************************************
// Estados de la maquina de estados del robot.
//******************************************************************************
enum RobotState {
	WAIT = 0,
	READ_INSTRUCTION,
	MOVE,
	TURN,
	STOP,
	REVERSE,
	RANDOM_WALK,
	MESSAGE_BASE,
	IDENTIFY_OBSTACLE,
	ACTIVE_EVASION,
	REQUEST_POSITION,
	RESUME_AFTER_EVASION,
	SEARCH_APPROACH
};


//******************************************************************************
// Estado de la busqueda de un objeto por color (SEARCH_OBJECT|color).
//
// El robot patrulla con RANDOM_WALK; al ver un obstaculo se acerca despacio,
// lee el color y, si coincide, avisa OBJECT_FOUND y se detiene; si no, evade y
// sigue patrullando. Con zona (x0,y0)-(x1,y1) solo son candidatos los
// obstaculos dentro de ella, y si el robot sale vuelve hacia su centro.
//******************************************************************************
struct SearchState {
	bool active = false;
	char targetColor[12] = "";
	unsigned long approachStart = 0;
	bool hasZone = false;
	float zoneX0 = 0, zoneY0 = 0, zoneX1 = 0, zoneY1 = 0;

	// Muestreo en dos urnas (SAMPLE): targetColor es la urna A y colorB la B.
	// Cada candidato leido se clasifica en A, B o ninguno, la busqueda no se
	// detiene al acertar, y las aproximaciones agotadas tambien se cuentan,
	// porque una muestra fallida es dato del costo de muestrear.
	bool sampling = false;
	char colorB[12] = "";
	uint16_t countA = 0, countB = 0, countNone = 0, countTimeout = 0;
	unsigned long sampleEndMs = 0;

	//**************************************************************************
	// @return true si el punto (x, y) cae dentro de la zona de busqueda.
	//**************************************************************************
	bool InZone(float x, float y) const {
		return x >= zoneX0 && x <= zoneX1 && y >= zoneY0 && y <= zoneY1;
	}

	//**************************************************************************
	// Termina la busqueda.
	//**************************************************************************
	void Reset() {
		active = false;
		targetColor[0] = '\0';
		approachStart = 0;
		hasZone = false;
		sampling = false;
		colorB[0] = '\0';
		countA = countB = countNone = countTimeout = 0;
		sampleEndMs = 0;
	}
};


//******************************************************************************
// Lo que faltaba de una instruccion que un obstaculo interrumpio, para
// retomarla despues de la evasion.
//******************************************************************************
struct InterruptionContext {
	bool wasInterrupted = false;
	RobotState previousState = WAIT;
	float remainingValue = 0;
	int leftPulsesBeforeStop = 0;
	int rightPulsesBeforeStop = 0;

	//**************************************************************************
	// Olvida la instruccion interrumpida.
	//**************************************************************************
	void Clear() {
		wasInterrupted = false;
		previousState = WAIT;
		remainingValue = 0;
		leftPulsesBeforeStop = 0;
		rightPulsesBeforeStop = 0;
	}
};


//******************************************************************************
// Cuenta las evasiones seguidas para detectar que el robot quedo trabado.
//
// Si ocurren maxConsecutiveEvasions evasiones sin que pasen evasionResetTime
// entre una y otra, pide el escape de deadlock (ShouldRetreat).
//******************************************************************************
struct EvasionTracker {
	int consecutiveEvasions = 0;
	unsigned long lastEvasionTime = 0;
	const int maxConsecutiveEvasions = 3;
	const unsigned long evasionResetTime = 5000;
	bool forceRetreat = false;

	//**************************************************************************
	// Anota una evasion; si la anterior fue hace mucho, empieza a contar de
	// nuevo.
	//**************************************************************************
	void RecordEvasion() {
		unsigned long now = millis();

		if (now - lastEvasionTime > evasionResetTime) {
			consecutiveEvasions = 0;
		}

		consecutiveEvasions++;
		lastEvasionTime = now;

		if (consecutiveEvasions >= maxConsecutiveEvasions) {
			forceRetreat = true;
		}
	}

	//**************************************************************************
	// Vuelve a cero la cuenta y el pedido de escape.
	//**************************************************************************
	void Reset() {
		consecutiveEvasions = 0;
		forceRetreat = false;
		lastEvasionTime = millis();
	}

	//**************************************************************************
	// @return true si hay que hacer el escape de deadlock.
	//**************************************************************************
	bool ShouldRetreat() {
		return forceRetreat;
	}
};


//******************************************************************************
// Estado de los tres sensores de obstaculo.
//
// obstacleSensors es el patron de ocupacion izquierda-centro-derecha en tres
// bits. robotDetected y fromRobotID dicen si un companero contesto que el
// obstaculo es el.
//******************************************************************************
struct ObstacleState {
	bool leftObstacle = false;
	bool centralObstacle = false;
	bool rightObstacle = false;
	bool robotDetected = false;
	String fromRobotID = "";
	int obstacleSensors = 0;

	//**************************************************************************
	// Da todos los sensores por libres.
	//**************************************************************************
	void Clear() {
		leftObstacle = false;
		centralObstacle = false;
		rightObstacle = false;
		robotDetected = false;
		fromRobotID = "";
		obstacleSensors = 0;
	}

	//**************************************************************************
	// @return true si algun sensor ve un obstaculo.
	//**************************************************************************
	bool HasAnyObstacle() {
		return leftObstacle || centralObstacle || rightObstacle;
	}

	//**************************************************************************
	// Arma obstacleSensors a partir de los tres sensores.
	//**************************************************************************
	void UpdateBitmap() {
		obstacleSensors = (leftObstacle << 2) | (centralObstacle << 1) | rightObstacle;
	}

	//**************************************************************************
	// @return true si el obstaculo esta al frente: el sensor central o los dos
	//         laterales a la vez.
	//**************************************************************************
	bool IsFrontalObstacle() {
		return centralObstacle || (leftObstacle && rightObstacle);
	}

	//**************************************************************************
	// @return El patron de ocupacion en texto, para los mensajes de depuracion.
	//**************************************************************************
	String GetObstaclePattern() {
		if (obstacleSensors == 0b100) {
			return "LEFT";
		}
		if (obstacleSensors == 0b010) {
			return "CENTER";
		}
		if (obstacleSensors == 0b001) {
			return "RIGHT";
		}
		if (obstacleSensors == 0b110) {
			return "LEFT+CENTER";
		}
		if (obstacleSensors == 0b011) {
			return "CENTER+RIGHT";
		}
		if (obstacleSensors == 0b111) {
			return "ALL";
		}
		return "NONE";
	}
};

#endif // CONDUCTA_ESTADO_H
