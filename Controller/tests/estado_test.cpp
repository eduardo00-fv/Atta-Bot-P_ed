#include "AttaBot/src/conducta/estado.h"
#include "prueba.h"

int main() {
	// Tres evasiones seguidas (menos de 5 s entre una y otra) piden escape.
	EvasionTracker t;
	relojFalso = 10000;
	t.Reset();
	t.RecordEvasion();
	relojFalso += 1000;
	t.RecordEvasion();
	CHECK(!t.ShouldRetreat());
	relojFalso += 4999;
	t.RecordEvasion();
	CHECK(t.ShouldRetreat());
	t.Reset();
	CHECK(!t.ShouldRetreat() && t.consecutiveEvasions == 0);

	// Si pasan mas de 5 s, la cuenta vuelve a empezar.
	t.RecordEvasion();
	relojFalso += 1000;
	t.RecordEvasion();
	relojFalso += 5001;
	t.RecordEvasion();
	CHECK(!t.ShouldRetreat() && t.consecutiveEvasions == 1);

	// Sensores de obstaculo: patron de bits y texto.
	ObstacleState o;
	CHECK(!o.HasAnyObstacle());
	o.UpdateBitmap();
	CHECK(o.obstacleSensors == 0 && o.GetObstaclePattern() == "NONE");
	o.leftObstacle = true;
	o.UpdateBitmap();
	CHECK(o.obstacleSensors == 0b100 && o.GetObstaclePattern() == "LEFT");
	CHECK(o.HasAnyObstacle() && !o.IsFrontalObstacle());
	o.rightObstacle = true;
	o.UpdateBitmap();
	CHECK(o.obstacleSensors == 0b101 && o.GetObstaclePattern() == "NONE");
	CHECK(o.IsFrontalObstacle());
	o.centralObstacle = true;
	o.UpdateBitmap();
	CHECK(o.GetObstaclePattern() == "ALL");
	o.leftObstacle = false;
	o.UpdateBitmap();
	CHECK(o.GetObstaclePattern() == "CENTER+RIGHT");
	o.rightObstacle = false;
	o.leftObstacle = true;
	o.UpdateBitmap();
	CHECK(o.GetObstaclePattern() == "LEFT+CENTER");
	o.leftObstacle = false;
	o.UpdateBitmap();
	CHECK(o.GetObstaclePattern() == "CENTER" && o.IsFrontalObstacle());
	o.centralObstacle = false;
	o.rightObstacle = true;
	o.UpdateBitmap();
	CHECK(o.GetObstaclePattern() == "RIGHT");
	o.Clear();
	CHECK(!o.HasAnyObstacle() && o.obstacleSensors == 0);

	// Zona de busqueda, bordes incluidos.
	SearchState s;
	s.zoneX0 = 0;
	s.zoneY0 = 0;
	s.zoneX1 = 100;
	s.zoneY1 = 50;
	CHECK(s.InZone(0, 0) && s.InZone(100, 50) && s.InZone(50, 25));
	CHECK(!s.InZone(101, 25) && !s.InZone(50, -1));
	s.sampling = true;
	s.countA = 4;
	s.Reset();
	CHECK(!s.sampling && s.countA == 0 && !s.active);

	// La instruccion interrumpida se olvida entera.
	InterruptionContext ic;
	ic.wasInterrupted = true;
	ic.previousState = TURN;
	ic.remainingValue = 30;
	ic.Clear();
	CHECK(!ic.wasInterrupted && ic.previousState == WAIT && ic.remainingValue == 0);

	FIN("estado");
}
