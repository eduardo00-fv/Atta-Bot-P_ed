#include "AttaBot/src/decision/reglas.h"
#include "prueba.h"

int main() {
	DecisionState d;
	CHECK(!d.active && d.heardCount == 0);

	// Una entrada por vecino: oir de nuevo actualiza, no agrega.
	d.Hear(3, 0, 0.5f);
	d.Hear(4, 1, 0.8f);
	d.Hear(3, 1, 0.9f);
	CHECK(d.heardCount == 2);
	CHECK(d.heard[0].id == 3 && d.heard[0].opinion == 1);
	CERCA(d.heard[0].quality, 0.9, 1e-6);
	CHECK(d.heard[1].id == 4 && d.heard[1].opinion == 1);

	// No pasa de maxNeighbors; los que sobran se ignoran.
	for (int id = 10; id < 10 + 2 * DecisionState::maxNeighbors; id++) {
		d.Hear(id, 0, 0.1f);
	}
	CHECK(d.heardCount == DecisionState::maxNeighbors);
	// Uno ya guardado se sigue actualizando aunque la lista este llena.
	d.Hear(4, 0, 0.2f);
	CHECK(d.heard[1].opinion == 0);

	// Reset deja todo como recien creado.
	d.active = true;
	d.rule = RULE_DC;
	d.opinion = 1;
	d.disseminating = true;
	d.explA = 3;
	d.rounds = 2;
	d.switches = 1;
	d.quality = 0.7f;
	d.Reset();
	CHECK(!d.active && d.rule == RULE_DMVD && d.opinion == 0 && !d.disseminating);
	CHECK(d.explA == 0 && d.explB == 0 && d.rounds == 0 && d.switches == 0);
	CHECK(d.quality == 0 && d.heardCount == 0);

	FIN("reglas");
}
