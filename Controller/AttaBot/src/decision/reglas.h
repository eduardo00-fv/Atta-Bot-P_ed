// Estado de la decision colectiva (DECIDE): opinion propia, vecinos oidos y
// reglas DMVD, DMMD y DC.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef DECISION_REGLAS_H
#define DECISION_REGLAS_H

#include <Arduino.h>

//******************************************************************************
// Capa de decision colectiva sobre el muestreo en dos urnas (DECIDE).
//
// El robot alterna dos fases, como en el benchmark de Valentini et al. 2016:
// EXPLORAR (muestrea y estima la calidad q de su opinion = fraccion de sus
// muestras que dieron su color) y DIFUNDIR (anuncia su opinion por broadcast
// durante un tiempo exponencial de media proporcional a q, y escucha a los
// vecinos que tambien difunden). Al terminar de difundir aplica la regla:
// DMVD copia a un vecino al azar, DMMD toma la mayoria (con la suya; empate =
// se queda) y DC copia a un vecino al azar solo si ese anuncio mejor calidad.
// La opinion es 0 = urna A (search.targetColor) o 1 = urna B (search.colorB).
//******************************************************************************
enum DecisionRule : uint8_t { RULE_DMVD = 0, RULE_DMMD = 1, RULE_DC = 2 };

struct NeighborOpinion {
	int id = -1;
	uint8_t opinion = 0;
	float quality = 0;
};

struct DecisionState {
	static const int maxNeighbors = 12;

	bool active = false;
	DecisionRule rule = RULE_DMVD;
	uint8_t opinion = 0;
	bool disseminating = false;
	// Fin de la difusion, o tope de la exploracion si no junta las muestras.
	unsigned long phaseEndMs = 0;
	unsigned long lastBroadcastMs = 0;
	// Muestras de la exploracion en curso, por urna.
	uint16_t explA = 0, explB = 0;
	float quality = 0;
	uint16_t rounds = 0, switches = 0;
	NeighborOpinion heard[maxNeighbors];
	int heardCount = 0;

	//**************************************************************************
	// Guarda la ultima opinion oida de un vecino; una por vecino.
	//**************************************************************************
	void Hear(int id, uint8_t op, float q) {
		for (int i = 0; i < heardCount; i++) {
			if (heard[i].id == id) {
				heard[i].opinion = op;
				heard[i].quality = q;
				return;
			}
		}
		if (heardCount < maxNeighbors) {
			heard[heardCount].id = id;
			heard[heardCount].opinion = op;
			heard[heardCount].quality = q;
			heardCount++;
		}
	}

	//**************************************************************************
	// Termina la decision.
	//**************************************************************************
	void Reset() {
		active = false;
		rule = RULE_DMVD;
		opinion = 0;
		disseminating = false;
		phaseEndMs = lastBroadcastMs = 0;
		explA = explB = 0;
		quality = 0;
		rounds = switches = 0;
		heardCount = 0;
	}
};

#endif // DECISION_REGLAS_H
