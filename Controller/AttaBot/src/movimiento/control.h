// Control de velocidad de las ruedas: ganancias, el filtro de Kalman escalar que
// suaviza la salida y el PID con anti-windup.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef MOVIMIENTO_CONTROL_H
#define MOVIMIENTO_CONTROL_H

#include <Arduino.h>

//******************************************************************************
// Ganancias de un controlador PID.
//******************************************************************************
struct PidConstants {
	float kp, ki, kd;

	PidConstants(float p, float i, float d) : kp(p), ki(i), kd(d) {}
};


//******************************************************************************
// Filtro de Kalman escalar que suaviza la salida del PID.
//
// R es la varianza de la medicion, H la ganancia de observacion y Q la
// varianza del proceso; P y K son la covarianza y la ganancia de Kalman, que el
// filtro actualiza en cada paso.
//******************************************************************************
struct KalmanFilter {
	float R;
	float H;
	float Q;
	float P;
	float K;
	float predictedValue;

	KalmanFilter(float r, float h, float q)
	    : R(r), H(h), Q(q), P(0), K(0), predictedValue(0) {}

	//**************************************************************************
	// Olvida el estado del filtro.
	//**************************************************************************
	void Reset() {
		P = 0;
		K = 0;
		predictedValue = 0;
	}

	//**************************************************************************
	// Filtra una muestra.
	//
	// @param val Valor sin filtrar.
	//
	// @return Valor filtrado.
	//**************************************************************************
	float Calculate(float val) {
		K = (P * H) / (H * P * H + R);
		predictedValue = predictedValue + K * (val - H * predictedValue);
		P = (1 - K * H) * P + Q;
		return predictedValue;
	}
};


//******************************************************************************
// Controlador PID de velocidad de una rueda, con la salida suavizada por un
// filtro de Kalman.
//
// El derivativo solo actua cuando la salida esta por debajo del ciclo util
// minimo (minWorkCycleLimit), que es donde ayuda a arrancar. La integral se
// recorta para que ki·sumError no pase del ciclo util maximo (antes se recortaba
// sumError, en mm, contra el PWM maximo, y el tope no actuaba nunca) y, si la
// salida ya esta saturada y el error empujaria mas alla, la integracion de ese
// paso se deshace (anti-windup).
//******************************************************************************
struct PidController {
	KalmanFilter kf;
	PidConstants pidConst;
	const float samplingTime;
	const float minWorkCycleLimit;
	const float maxWorkCycleLimit;
	float sumError;
	float previousError;
	float error;
	float differentialError;

	PidController(KalmanFilter k, PidConstants p, float tiempo, float limiteMin, float limiteMax)
	    : kf(k), pidConst(p), sumError(0), previousError(0), error(0),
	      samplingTime(tiempo), minWorkCycleLimit(limiteMin), maxWorkCycleLimit(limiteMax) {}

	//**************************************************************************
	// Olvida la integral, el error anterior y el estado del filtro.
	//**************************************************************************
	void Reset() {
		sumError = 0;
		previousError = 0;
		kf.Reset();
	}

	//**************************************************************************
	// Calcula el PWM de un paso de control.
	//
	// @param reference Velocidad objetivo, en mm/s.
	// @param currentValue Velocidad medida, en mm/s.
	//
	// @return PWM con signo, recortado a +-maxWorkCycleLimit.
	//**************************************************************************
	int Calculate(const float reference, const float currentValue) {
		error = reference - currentValue;
		sumError += error * samplingTime;
		float integralLimit = (pidConst.ki > 0) ? maxWorkCycleLimit / pidConst.ki : 0;
		sumError = constrain(sumError, -integralLimit, integralLimit);
		float pidPwm = (pidConst.kp * error) + (pidConst.ki * sumError);
		differentialError = (abs(pidPwm) < minWorkCycleLimit) ? (error - previousError) / samplingTime : 0;
		pidPwm += pidConst.kd * differentialError;
		pidPwm = kf.Calculate(pidPwm);

		float constrainedPwm = constrain(pidPwm, -maxWorkCycleLimit, maxWorkCycleLimit);
		if (abs(constrainedPwm) >= maxWorkCycleLimit && abs(pidPwm) > abs(constrainedPwm)) {
			sumError -= error * samplingTime;
		}

		previousError = error;
		return static_cast<int>(constrainedPwm);
	}
};

#endif // MOVIMIENTO_CONTROL_H
