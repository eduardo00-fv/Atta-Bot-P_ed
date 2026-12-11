#include "AttaBot/src/enjambre/reactiva.h"
#include "prueba.h"

int main() {
	// Mediana de las ultimas tres distancias; con dos lecturas, la mayor.
	DisperseState d;
	CHECK(!d.IsActive());
	CERCA(d.SmoothDmin(100), 100, 1e-6);
	CERCA(d.SmoothDmin(300), 300, 1e-6);
	CERCA(d.SmoothDmin(200), 200, 1e-6);
	CERCA(d.SmoothDmin(1000), 300, 1e-6);
	CERCA(d.SmoothDmin(50), 200, 1e-6);
	CERCA(d.SmoothDmin(50), 50, 1e-6);
	d.target = 400;
	CHECK(d.IsActive());
	d.Reset();
	CHECK(!d.IsActive() && d.dminCount == 0 && d.nCount == 0);
	CERCA(d.SmoothDmin(700), 700, 1e-6);

	// Navegador: llegada por debajo del umbral y abandono por tiempo.
	relojFalso = 1000;
	ReactiveNav nav;
	nav.Start(500, 500);
	CHECK(nav.isActive && !nav.pendingInit);
	CHECK(nav.HasReached(530, 520));
	CHECK(!nav.HasReached(560, 500));
	CHECK(!nav.HasTimedOut());
	relojFalso = 1000 + nav.maxNavTime;
	CHECK(!nav.HasTimedOut());
	relojFalso = 1000 + nav.maxNavTime + 1;
	CHECK(nav.HasTimedOut());
	nav.Reset();
	CHECK(!nav.isActive && nav.goalX == 0);

	// Congregacion: activa con lider, y el pedido de pose vence a los 1500 ms.
	CongregationState c;
	CHECK(!c.IsActive());
	c.leaderID = "3";
	CHECK(c.IsActive());
	relojFalso = 5000;
	CHECK(!c.HasTimedOut());
	c.StartRequest();
	relojFalso = 5000 + c.requestTimeout;
	CHECK(!c.HasTimedOut());
	relojFalso = 5000 + c.requestTimeout + 1;
	CHECK(c.HasTimedOut());
	c.CompleteRequest();
	CHECK(!c.HasTimedOut());
	c.formationShape = "linea";
	c.slotRadius = 450;
	c.Reset();
	CHECK(!c.IsActive() && c.formationShape == "" && c.slotRadius == 300);

	FIN("reactiva");
}
