#include "AttaBot/src/estimacion/ekf.h"
#include "prueba.h"

int main() {
	// Mat3Inverse: identidad y singular.
	float I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	float R[3][3];
	CHECK(Mat3Inverse(I, R));
	CHECK(R[0][0] == 1 && R[1][1] == 1 && R[2][2] == 1 && R[0][1] == 0);
	float S[3][3] = {{1, 2, 3}, {2, 4, 6}, {0, 0, 1}};
	CHECK(!Mat3Inverse(S, R));
	float A[3][3] = {{4, 1, 0}, {1, 3, 0}, {0, 0, 2}};
	float AiA[3][3];
	CHECK(Mat3Inverse(A, R));
	Mat3Mult(A, R, AiA);
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			CERCA(AiA[i][j], i == j ? 1 : 0, 1e-5);
		}
	}

	CERCA(EKFState::WrapRad(3 * PI / 2), -PI / 2, 1e-5);
	CERCA(EKFState::WrapRad(-3 * PI / 2), PI / 2, 1e-5);

	// Sin inicializar, Predict no hace nada.
	EKFState e;
	e.Predict(100, 0, 0.1f);
	CHECK(!e.initialized && e.x == 0);

	// Init: pose en grados, sigma de posicion = la de la camara.
	e.Init(100, 200, 90);
	CHECK(e.initialized && e.IsHealthy());
	CERCA(e.AngleDeg(), 90, 1e-3);
	CERCA(e.PosSigma(), EKFState::rPosSigmaMm, 1e-4);
	e.Init(0, 0, -90);
	CERCA(e.AngleDeg(), 270, 1e-3);

	// Predict en linea recta a 0 grados avanza en x y la incertidumbre crece.
	e.Init(0, 0, 0);
	float s0 = e.PosSigma();
	e.Predict(100, 0, 0.5f);
	CERCA(e.x, 100, 1e-3);
	CERCA(e.y, 0, 1e-3);
	CHECK(e.PosSigma() > s0);
	CHECK(e.accDist == 100);

	// A 90 grados avanza en y; un avance negativo retrocede.
	e.Init(0, 0, 90);
	e.Predict(50, 0, 0.1f);
	CERCA(e.x, 0, 1e-3);
	CERCA(e.y, 50, 1e-3);
	e.Predict(-20, 0, 0.1f);
	CERCA(e.y, 30, 1e-3);

	// Sin avance, Q depende del recorrido y no de en cuantos pasos se parte.
	EKFState uno, diez;
	uno.Init(0, 0, 0);
	diez.Init(0, 0, 0);
	uno.Predict(0, 30, 1.0f);
	for (int i = 0; i < 10; i++) {
		diez.Predict(0, 3, 0.1f);
	}
	CERCA(uno.P[0][0], diez.P[0][0], 1e-2);
	CERCA(uno.P[2][2], diez.P[2][2], 1e-6);
	CERCA(uno.AngleDeg(), diez.AngleDeg(), 1e-3);
	// El aumento de Q se reparte mitad a cada eje.
	CERCA(uno.P[0][0], uno.P[1][1], 1e-4);

	// Borde del gate: recien inicializado, S = P + R = 32 + 64 = 96 mm² por eje,
	// asi que md2 = dx²/96 pasa de gateChi2 = 25 a partir de dx ≈ 49 mm.
	EKFState g;
	g.Init(0, 0, 0);
	g.UpdateAruco(40, 0, 0);
	CHECK(g.x > 0 && g.gateRejects == 0);
	g.Init(0, 0, 0);
	g.UpdateAruco(60, 0, 0);
	CHECK(g.x == 0 && g.gateRejects == 1);

	// Una pose cercana se acepta: tira el estado hacia ella, achica sigma y
	// vuelve a cero lo recorrido a ciegas.
	e.Init(0, 0, 0);
	for (int i = 0; i < 10; i++) {
		e.Predict(50, 0, 0.1f);
	}
	float antes = e.PosSigma();
	float innov = e.UpdateAruco(520, 0, 0);
	CERCA(innov, 20, 1e-2);
	CHECK(e.x > 500 && e.x < 520);
	CHECK(e.PosSigma() < antes);
	CHECK(e.accDist == 0 && e.gateRejects == 0);

	// Una pose atipica se descarta, y tras maxGateRejects seguidas se re-ancla.
	e.Init(0, 0, 0);
	float x0 = e.x;
	for (int i = 1; i < EKFState::maxGateRejects; i++) {
		e.UpdateAruco(1000, 1000, 0);
		CHECK(e.x == x0);
		CHECK(e.gateRejects == i);
	}
	e.UpdateAruco(1000, 1000, 0);
	CHECK(e.x == 1000 && e.y == 1000);
	CHECK(e.gateRejects == 0);

	// Sin inicializar, la primera pose lo inicializa.
	EKFState f;
	CHECK(f.UpdateAruco(10, 20, 45) == 0);
	CHECK(f.initialized && f.x == 10 && f.y == 20);

	// Un estado con NaN no esta sano, y la proxima pose lo re-inicializa.
	f.x = NAN;
	CHECK(!f.IsHealthy());
	f.UpdateAruco(30, 40, 0);
	CHECK(f.IsHealthy() && f.x == 30);

	// Reset des-ancla.
	f.Reset();
	CHECK(!f.initialized);

	FIN("ekf");
}
