// EKF de la pose del robot (x, y, θ): prediccion con la odometria, correccion
// con las poses de la camara y gate de Mahalanobis.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef ESTIMACION_EKF_H
#define ESTIMACION_EKF_H

#include <Arduino.h>

//******************************************************************************
// Multiplica dos matrices de 3x3.
//
// @param A Primer factor.
// @param B Segundo factor.
// @param R Devuelve A·B.
//******************************************************************************
static inline void Mat3Mult(const float A[3][3], const float B[3][3], float R[3][3]) {
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			R[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
		}
	}
}

//******************************************************************************
// Invierte una matriz de 3x3 por cofactores.
//
// Si la matriz es singular o el resultado no es finito devuelve false en vez de
// dividir por cero: un determinante degenerado metia NaN en la covarianza y el
// filtro quedaba muerto para siempre.
//
// @param A Matriz a invertir.
// @param R Devuelve la inversa.
//
// @return true si la inversa es valida.
//******************************************************************************
static inline bool Mat3Inverse(const float A[3][3], float R[3][3]) {
	const float singularDeterminant = 1e-9f;
	float a = A[0][0], b = A[0][1], c = A[0][2];
	float d = A[1][0], e = A[1][1], f = A[1][2];
	float g = A[2][0], h = A[2][1], i = A[2][2];
	float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
	if (!isfinite(det) || fabsf(det) < singularDeterminant) {
		return false;
	}
	R[0][0] = (e * i - f * h) / det;
	R[0][1] = (c * h - b * i) / det;
	R[0][2] = (b * f - c * e) / det;
	R[1][0] = (f * g - d * i) / det;
	R[1][1] = (a * i - c * g) / det;
	R[1][2] = (c * d - a * f) / det;
	R[2][0] = (d * h - e * g) / det;
	R[2][1] = (b * g - a * h) / det;
	R[2][2] = (a * e - b * d) / det;
	for (int r = 0; r < 3; r++) {
		for (int cc = 0; cc < 3; cc++) {
			if (!isfinite(R[r][cc])) {
				return false;
			}
		}
	}
	return true;
}

//******************************************************************************
// EKF del robot: estado [x, y, θ] en el marco de la camara.
//
// Es la pose de respaldo: mientras la camara conteste manda el ArUco, y cuando
// deja de contestar la navegacion sigue con esta estimacion (BLIND_NAV) en vez
// de quedarse quieta. Predict propaga con la odometria en cada lectura de la
// IMU; UpdateAruco corrige con cada pose de la camara. θ se guarda en
// radianes; los grados son solo para entrar y salir.
//
// R es el temblor del ArUco medido con el robot quieto. Los valores atipicos no
// se cubren inflando R sino con el gate de Mahalanobis de UpdateAruco.
//
// Q crece con lo que el robot HIZO desde la ultima correccion (distancia, giro
// y tiempo), no con la cantidad de llamadas: si se sumara un termino fijo por
// paso, el filtro seria mas confiado cuanto mas rapido corriera el lazo. El
// termino por grado no es el error del gyro sino la traslacion que el filtro no
// ve al girar (en un giro el promedio de encoders da ~0). Los coeficientes se
// calibraron para que el error real quede dentro de 2 sigma en el 95% de los
// huecos de camara; hay que re-medirlos con analyze_logs.py --ekf despues de
// tocar la odometria, la calibracion de PPR o yawScale, o el lazo de motores.
//
// Una correccion cuya innovacion no cabe en la incertidumbre (distancia de
// Mahalanobis mayor que gateChi2, 3 grados de libertad) se descarta como error
// de lectura; pero tras maxGateRejects seguidas el que esta mal es el filtro y
// se re-ancla a la camara.
//******************************************************************************
struct EKFState {
	bool initialized = false;
	float x = 0, y = 0;
	float th = 0;
	float P[3][3] = {{0}};

	static constexpr float rPosSigmaMm = 8.0f;
	static constexpr float rAngSigmaDeg = 4.0f;

	static constexpr float qPosPerMm = 0.7f;
	static constexpr float qPosPerDeg = 1.5f;
	static constexpr float qPosPerSqrtS = 15.0f;
	static constexpr float qAngPerDeg = 0.15f;
	static constexpr float qAngPerMm = 0.08f;
	static constexpr float qAngPerSqrtS = 6.0f;

	float accDist = 0, accTurn = 0, accTime = 0;

	static constexpr float gateChi2 = 25.0f;
	static constexpr int   maxGateRejects = 3;
	int gateRejects = 0;

	//**************************************************************************
	// Lleva un angulo en radianes al rango [-π, π].
	//
	// @param a Angulo en radianes.
	//
	// @return El mismo angulo, dentro del rango.
	//**************************************************************************
	static float WrapRad(float a) {
		while (a >  PI) {
			a -= 2.0f * PI;
		}
		while (a < -PI) {
			a += 2.0f * PI;
		}
		return a;
	}

	//**************************************************************************
	// Des-ancla el filtro: la proxima correccion lo re-inicializa.
	//
	// Hace falta porque Predict sigue integrando odometria sin correcciones
	// (entre comandos, en evasiones, con la navegacion parada) y esa deriva se
	// acumulaba de una sesion a otra.
	//**************************************************************************
	void Reset() {
		initialized = false;
		gateRejects = 0;
		ClearAccum();
	}

	//**************************************************************************
	// Varianza de posicion acumulada por un recorrido.
	//
	// Predict la evalua antes y despues de cada paso y suma la diferencia, asi
	// el resultado depende del recorrido y no de en cuantos pasos se lo partio.
	//
	// @param dist Distancia recorrida, en mm.
	// @param turn Giro, en grados.
	// @param secs Tiempo, en segundos.
	//
	// @return Varianza de posicion, en mm².
	//**************************************************************************
	static float VarPos(float dist, float turn, float secs) {
		float a = qPosPerMm * dist, b = qPosPerDeg * turn;
		return a * a + b * b + qPosPerSqrtS * qPosPerSqrtS * secs;
	}

	//**************************************************************************
	// Varianza de rumbo acumulada por un recorrido (ver VarPos).
	//
	// @param dist Distancia recorrida, en mm.
	// @param turn Giro, en grados.
	// @param secs Tiempo, en segundos.
	//
	// @return Varianza de rumbo, en rad².
	//**************************************************************************
	static float VarAng(float dist, float turn, float secs) {
		float a = (qAngPerDeg * turn) * DEG_TO_RAD;
		float b = (qAngPerMm * dist) * DEG_TO_RAD;
		float c = qAngPerSqrtS * DEG_TO_RAD;
		return a * a + b * b + c * c * secs;
	}

	//**************************************************************************
	// Vuelve a cero lo recorrido desde la ultima correccion.
	//**************************************************************************
	void ClearAccum() {
		accDist = accTurn = accTime = 0.0f;
	}

	//**************************************************************************
	// Inicializa el filtro en una pose, con la incertidumbre de una lectura de
	// la camara.
	//
	// La varianza de posicion se reparte entre los dos ejes porque PosSigma los
	// suma: asi, recien corregido, informa rPosSigmaMm.
	//
	// @param px Posicion x, en mm.
	// @param py Posicion y, en mm.
	// @param angleDeg Rumbo, en grados.
	//**************************************************************************
	void Init(float px, float py, float angleDeg) {
		x = px;
		y = py;
		th = WrapRad(angleDeg * DEG_TO_RAD);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = 0;
			}
		}
		P[0][0] = P[1][1] = rPosSigmaMm * rPosSigmaMm * 0.5f;
		P[2][2] = (rAngSigmaDeg * DEG_TO_RAD) * (rAngSigmaDeg * DEG_TO_RAD);
		initialized = true;
		gateRejects = 0;
		ClearAccum();
	}

	//**************************************************************************
	// Propaga el filtro un paso con la odometria.
	//
	// El aumento de Q se reparte mitad a cada eje, porque PosSigma es la sigma
	// radial, la que se compara contra un error medido con hypot.
	//
	// @param d Avance, en mm; negativo al retroceder.
	// @param dthDeg Giro medido por el gyro (ya escalado con yawScale), en grados.
	// @param dtS Tiempo desde la llamada anterior, en segundos.
	//**************************************************************************
	void Predict(float d, float dthDeg, float dtS) {
		if (!initialized) {
			return;
		}
		float dth = dthDeg * DEG_TO_RAD;
		float c = cosf(th), s = sinf(th);
		x += d * c;
		y += d * s;
		th = WrapRad(th + dth);

		float F[3][3] = {{1, 0, -d * s}, {0, 1, d * c}, {0, 0, 1}};
		float Ft[3][3] = {{1, 0, 0}, {0, 1, 0}, {-d * s, d * c, 1}};
		float FP[3][3], FPFt[3][3];
		Mat3Mult(F, P, FP);
		Mat3Mult(FP, Ft, FPFt);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = FPFt[i][j];
			}
		}

		float pos0 = VarPos(accDist, accTurn, accTime);
		float ang0 = VarAng(accDist, accTurn, accTime);
		accDist += fabsf(d);
		accTurn += fabsf(dthDeg);
		accTime += (dtS > 0.0f ? dtS : 0.0f);
		float dPos = VarPos(accDist, accTurn, accTime) - pos0;
		float dAng = VarAng(accDist, accTurn, accTime) - ang0;

		P[0][0] += 0.5f * dPos;
		P[1][1] += 0.5f * dPos;
		P[2][2] += dAng;
	}

	//**************************************************************************
	// Corrige el filtro con una pose de la camara.
	//
	// Sin inicializar, o si el filtro no esta sano, se inicializa en esa pose.
	// Pasa por el gate de Mahalanobis y, si se acepta, aplica la ganancia de
	// Kalman (H es la identidad, asi que K = P·S⁻¹). La covarianza nueva se
	// simetriza, porque (I-K)·P en float acumula asimetria y es la que termina en
	// determinantes degenerados. Una correccion aceptada pone en cero lo
	// recorrido a ciegas.
	//
	// @param zx Posicion x medida, en mm.
	// @param zy Posicion y medida, en mm.
	// @param zthDeg Rumbo medido, en grados.
	//
	// @return La innovacion de posicion, en mm: cuanto se habia alejado la
	//         prediccion de la medicion.
	//**************************************************************************
	float UpdateAruco(float zx, float zy, float zthDeg) {
		if (!initialized || !IsHealthy()) {
			Init(zx, zy, zthDeg);
			return 0.0f;
		}
		float nu[3] = {zx - x, zy - y, WrapRad(zthDeg * DEG_TO_RAD - th)};
		float innov = sqrtf(nu[0] * nu[0] + nu[1] * nu[1]);
		float S[3][3];
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				S[i][j] = P[i][j];
			}
		}
		S[0][0] += rPosSigmaMm * rPosSigmaMm;
		S[1][1] += rPosSigmaMm * rPosSigmaMm;
		S[2][2] += (rAngSigmaDeg * DEG_TO_RAD) * (rAngSigmaDeg * DEG_TO_RAD);

		float Sinv[3][3], K[3][3];
		if (!Mat3Inverse(S, Sinv)) {
			Init(zx, zy, zthDeg);
			return innov;
		}

		float md2 = 0.0f;
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				md2 += nu[i] * Sinv[i][j] * nu[j];
			}
		}
		if (md2 > gateChi2) {
			gateRejects++;
			if (gateRejects < maxGateRejects) {
				return innov;
			}
			Init(zx, zy, zthDeg);
			return innov;
		}
		gateRejects = 0;

		Mat3Mult(P, Sinv, K);

		x  += K[0][0] * nu[0] + K[0][1] * nu[1] + K[0][2] * nu[2];
		y  += K[1][0] * nu[0] + K[1][1] * nu[1] + K[1][2] * nu[2];
		th  = WrapRad(th + K[2][0] * nu[0] + K[2][1] * nu[1] + K[2][2] * nu[2]);

		float IK[3][3], newP[3][3];
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				IK[i][j] = (i == j ? 1.0f : 0.0f) - K[i][j];
			}
		}
		Mat3Mult(IK, P, newP);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = 0.5f * (newP[i][j] + newP[j][i]);
			}
		}

		ClearAccum();

		if (!IsHealthy()) {
			Init(zx, zy, zthDeg);
		}
		return innov;
	}

	//**************************************************************************
	// Dice si el estado sirve para navegar: sin NaN ni infinitos y con una
	// covarianza que no se disparo.
	//
	// Hay que preguntarlo antes de usar la pose a ciegas: un EKF enfermo manda al
	// robot a cualquier lado con toda confianza.
	//
	// @return true si el filtro esta sano.
	//**************************************************************************
	bool IsHealthy() const {
		if (!isfinite(x) || !isfinite(y) || !isfinite(th)) {
			return false;
		}
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				if (!isfinite(P[i][j])) {
					return false;
				}
			}
		}
		return P[0][0] >= 0.0f && P[1][1] >= 0.0f && P[2][2] >= 0.0f;
	}

	//**************************************************************************
	// @return La desviacion estandar de la posicion estimada, en mm: cuanto se
	//         le puede confiar la navegacion mientras la camara no contesta.
	//**************************************************************************
	float PosSigma() const {
		float v = P[0][0] + P[1][1];
		return (v > 0.0f && isfinite(v)) ? sqrtf(v) : 0.0f;
	}

	//**************************************************************************
	// @return El rumbo estimado, en grados de 0 a 360.
	//**************************************************************************
	float AngleDeg() const {
		float deg = th * RAD_TO_DEG;
		while (deg < 0) {
			deg += 360.0f;
		}
		return deg;
	}
};

#endif // ESTIMACION_EKF_H
