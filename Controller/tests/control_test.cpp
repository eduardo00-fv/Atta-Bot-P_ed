#include "AttaBot/src/movimiento/control.h"
#include "prueba.h"

// Los mismos valores que AttaBot.ino: PWM de 14 bits, piso del 20 %, lazo de 10 ms.
const float maxPwm = 16383;
const float minPwm = 3276;
const float dt = 0.01f;

PidController Nuevo(float kp, float ki, float kd) {
	return PidController(KalmanFilter(6.0, 1.0, 1.0), PidConstants(kp, ki, kd), dt, minPwm, maxPwm);
}

int main() {
	// El filtro converge a una entrada constante y Reset lo olvida.
	KalmanFilter kf(6.0, 1.0, 1.0);
	float v = 0;
	for (int i = 0; i < 200; i++) {
		v = kf.Calculate(100);
	}
	CERCA(v, 100, 0.5);
	kf.Reset();
	CHECK(kf.P == 0 && kf.K == 0 && kf.predictedValue == 0);

	// Con Q = 0 y P = 0 la ganancia es cero: el filtro no se mueve nunca.
	KalmanFilter quieto(6.0, 1.0, 0.0);
	CHECK(quieto.Calculate(100) == 0);

	// La salida nunca pasa de +-maxPwm.
	PidController pid = Nuevo(110, 375, 2);
	for (int i = 0; i < 500; i++) {
		int out = pid.Calculate(1e6, 0);
		CHECK(out <= maxPwm && out >= -maxPwm);
	}
	for (int i = 0; i < 500; i++) {
		int out = pid.Calculate(-1e6, 0);
		CHECK(out <= maxPwm && out >= -maxPwm);
	}

	// La integral se recorta para que ki·sumError no pase de maxPwm.
	PidController soloI = Nuevo(0, 375, 0);
	for (int i = 0; i < 5000; i++) {
		soloI.Calculate(300, 0);
	}
	CHECK(std::fabs(soloI.pidConst.ki * soloI.sumError) <= maxPwm + 1e-2);

	// Anti-windup antes del tope de la integral: el primer paso no satura (el
	// filtro arranca con P = 0 y su salida es 0) y suma error·dt = 10; desde el
	// segundo la salida filtrada satura y la integracion de cada paso se deshace.
	PidController w = Nuevo(1000, 375, 0);
	for (int i = 0; i < 3; i++) {
		w.Calculate(1000, 0);
	}
	CERCA(w.sumError, 10, 1e-3);

	// Saturado y empujando mas alla, la integral no crece.
	PidController sat = Nuevo(1000, 375, 0);
	for (int i = 0; i < 300; i++) {
		sat.Calculate(1000, 0);
	}
	float antes = sat.sumError;
	sat.Calculate(1000, 0);
	CERCA(sat.sumError, antes, 1e-3);

	// Error cero desde el reposo: salida cero.
	PidController cero = Nuevo(110, 375, 2);
	CHECK(cero.Calculate(0, 0) == 0);

	// El signo sigue al error.
	PidController adelante = Nuevo(110, 375, 2);
	PidController atras = Nuevo(110, 375, 2);
	int a = 0, b = 0;
	for (int i = 0; i < 20; i++) {
		a = adelante.Calculate(100, 0);
		b = atras.Calculate(-100, 0);
	}
	CHECK(a > 0 && b < 0);
	CHECK(a == -b);

	// El derivativo solo actua por debajo del piso de PWM.
	PidController conD = Nuevo(1, 0, 2);
	conD.Calculate(10, 0);
	CHECK(conD.differentialError != 0);
	PidController sinD = Nuevo(1000, 0, 2);
	sinD.Calculate(10, 0);
	CHECK(sinD.differentialError == 0);

	// Reset olvida integral, error anterior y filtro.
	pid.Reset();
	CHECK(pid.sumError == 0 && pid.previousError == 0 && pid.kf.predictedValue == 0);

	FIN("control");
}
