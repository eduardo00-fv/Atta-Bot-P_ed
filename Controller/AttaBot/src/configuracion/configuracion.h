// Calibracion propia de cada robot, guardada en la NVS (namespace
// attabot-config).
//
// Es el unico modulo que conoce las claves de la NVS. Los valores todavia viven
// en globales del sketch: este modulo solo los lee y los escribe. El formato no
// cambia respecto de antes de los modulos, asi que ningun robot hay que
// recalibrarlo; Controller/tests/configuracion_test.cpp fija las claves.

#ifndef CONFIGURACION_H
#define CONFIGURACION_H

#include <Arduino.h>

//******************************************************************************
// Sesgos de giroscopo, acelerometro y magnetometro de la IMU.
//
// Se guardan con configuracion::guardarBiasIMU y SetupIMU los restaura en cada
// arranque con configuracion::cargarBiasIMU.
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

namespace configuracion {

//******************************************************************************
// Lo que cada robot guarda de si mismo, calibrado contra el ArUco.
//******************************************************************************
struct Calibracion {
	float ppr;              // pulsos de encoder por vuelta de rueda
	bool pprNuevo;          // true si no habia y se guardo el valor por defecto
	float yawScale;         // escala del gyro
	float balanceRuedas;    // cuanto anda de mas por pulso la rueda izquierda (+) o la derecha (-)
	int umbralIRCentral;    // proximidad del APDS9960 que cuenta como obstaculo
	uint16_t wbR, wbG, wbB; // balance de blancos del color; 0 = sin calibrar
	float colorK;           // umbral de color
};

//******************************************************************************
// Resultado de buscar las ganancias del PID en la NVS.
//******************************************************************************
enum class EstadoPID { Valido, OtraResolucion, NoHay };

//******************************************************************************
// Lee la calibracion del robot. Si no hay PPR guardado, guarda el por defecto.
//
// @param pprPorDefecto PPR de fabrica.
// @param umbralIRPorDefecto Umbral del IR central de fabrica.
// @param colorKPorDefecto Umbral de color de fabrica.
//
// @return La calibracion; lo que falte en la NVS viene con su valor de fabrica.
//******************************************************************************
Calibracion cargar(float pprPorDefecto, int umbralIRPorDefecto, float colorKPorDefecto);

//******************************************************************************
// Lee las ganancias del PID guardadas.
//
// Solo valen si se guardaron con la misma resolucion de PWM, porque las
// ganancias dependen de la escala de la salida.
//
// @param resolucion Bits de PWM vigentes.
// @param kp Devuelve la ganancia proporcional guardada (-1 si no hay).
// @param ki Devuelve la ganancia integral guardada.
// @param kd Devuelve la ganancia derivativa guardada.
// @param resolucionGuardada Devuelve los bits con que se guardo (-1 si no hay).
//
// @return Valido, OtraResolucion o NoHay.
//******************************************************************************
EstadoPID cargarPID(int resolucion, float &kp, float &ki, float &kd, int &resolucionGuardada);

//******************************************************************************
// @param ppr Pulsos por vuelta de rueda a guardar.
//******************************************************************************
void guardarPPR(float ppr);

//******************************************************************************
// @param resolucion Bits de PWM con que valen las ganancias.
// @param kp Ganancia proporcional.
// @param ki Ganancia integral.
// @param kd Ganancia derivativa.
//******************************************************************************
void guardarPID(int resolucion, float kp, float ki, float kd);

//******************************************************************************
// @param r Rojo sobre el patron neutro; 0 desactiva.
// @param g Verde sobre el patron neutro; 0 desactiva.
// @param b Azul sobre el patron neutro; 0 desactiva.
//******************************************************************************
void guardarBalanceBlancos(uint16_t r, uint16_t g, uint16_t b);

//******************************************************************************
// @param escala Escala del gyro.
//******************************************************************************
void guardarYawScale(float escala);

//******************************************************************************
// @param balance Balance de ruedas: fraccion en que la rueda izquierda avanza
//                mas por pulso que el promedio (la derecha, lo mismo de menos).
//******************************************************************************
void guardarBalanceRuedas(float balance);

//******************************************************************************
// @param umbral Umbral del IR central, 0-255.
//******************************************************************************
void guardarUmbralIRCentral(int umbral);

//******************************************************************************
// @param k Umbral de color.
//******************************************************************************
void guardarColorK(float k);

//******************************************************************************
// @param bias Sesgos de la IMU a guardar.
//******************************************************************************
void guardarBiasIMU(const BiasStore &bias);

//******************************************************************************
// @return Los sesgos guardados de la IMU; en cero si no hay.
//******************************************************************************
BiasStore cargarBiasIMU();

}  // namespace configuracion

#endif // CONFIGURACION_H
