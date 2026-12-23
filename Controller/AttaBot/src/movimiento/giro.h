// Giro en el lugar cerrado con el yaw de la IMU: cuanto se lleva girado, cuanto
// falta, cuando dejar que la inercia lo termine y si hace falta corregir.
//
// No toca hardware ni la cola: se compila y se prueba en la PC
// (Controller/tests). Los angulos van en grados, positivos antihorarios.

#ifndef MOVIMIENTO_GIRO_H
#define MOVIMIENTO_GIRO_H

#include <Arduino.h>

//******************************************************************************
// Seguimiento de un giro y de la cadena de correcciones que puede traer detras.
//
// Uso: Iniciar() al empezar, Medir() con cada lectura del yaw, mover las ruedas
// lo que diga PorGirar() y, al llegar, Asentar(). Cuando Asentado() da true,
// Verificar() dice si hay que corregir.
//
// El objetivo lo define la IMU y no la geometria supuesta, asi que la rueda loca
// o un centerToWheelDistance mal calibrado no dejan deficit. Medir() acumula el
// giro desenrollando el salto de 360 a 0, de modo que soporta mas de 180 grados.
//******************************************************************************
struct GiroImu {
	// Todas medidas contra el ArUco.
	// Cortar motores antes y que la inercia complete el giro; el coast medido en
	// 66 giros reales (Atta 1,2,3,4,7, ago-oct 2026) tiene mediana 0.5° y p90
	// 1.3-2.2°. Con el 3° de antes todos los giros quedaban ~2.5° cortos, bajo la
	// tolerancia, y nunca se corregian.
	static constexpr float adelantoFrenado = 0.5f;
	// Ventana para que ese coast termine antes de verificar.
	static constexpr unsigned long asentamientoMs = 400;
	// Residuo bajo el cual el giro se da por bueno.
	static constexpr float tolerancia = 3.0f;
	// Tope de correcciones por giro, para no perseguir el ruido del gyro.
	static constexpr int maxCorrecciones = 4;
	// Si una rueda anduvo mas que esto sin que el yaw llegara (IMU congelada), el
	// giro se cierra por encoders: factor sobre el arco pedido mas un margen.
	static constexpr float factorEstancado = 1.5f;
	static constexpr float margenEstancadoMm = 20.0f;

	bool activo = false;
	bool esCorreccion = false;
	int correcciones = 0;
	float yawInicial = 0.0f;
	float yawPrevio = 0.0f;
	float acumulado = 0.0f;
	float objetivo = 0.0f;
	unsigned long asentarHasta = 0;

	//**************************************************************************
	// Empieza un giro. No toca la cadena de correcciones: el que empieza puede
	// ser una de ellas.
	//**************************************************************************
	void Iniciar(float objetivoDeg, float yaw) {
		activo = true;
		yawInicial = yaw;
		yawPrevio = yaw;
		acumulado = 0.0f;
		asentarHasta = 0;
		objetivo = objetivoDeg;
	}

	//**************************************************************************
	// Suma lo girado desde la lectura anterior.
	//
	// @param escala Razon entre el giro fisico y el que reporta la IMU.
	//**************************************************************************
	void Medir(float yaw, float escala) {
		float d = yaw - yawPrevio;
		if (d > 180.0f) {
			d -= 360.0f;
		}
		if (d < -180.0f) {
			d += 360.0f;
		}
		acumulado += d * escala;
		yawPrevio = yaw;
	}

	//**************************************************************************
	// @return Lo que falta mover las ruedas, con el adelanto de frenado
	//         descontado. Las correcciones van sin adelanto: el arco es chico y
	//         con el se cancelarian solas.
	//**************************************************************************
	float PorGirar() const {
		float adelanto = esCorreccion ? 0.0f
		                 : ((objetivo >= 0) ? adelantoFrenado : -adelantoFrenado);
		return objetivo - adelanto - acumulado;
	}

	//**************************************************************************
	// @return Error del giro: positivo si quedo corto hacia la izquierda.
	//**************************************************************************
	float Error() const {
		return objetivo - acumulado;
	}

	//**************************************************************************
	// @param recorridoMm Lo que anduvo una rueda en este giro.
	// @param arcoMm El arco que se le pidio.
	//
	// @return true si la rueda anduvo de mas sin que el yaw llegara.
	//**************************************************************************
	bool Estancado(float recorridoMm, float arcoMm) const {
		return fabs(recorridoMm) > fabs(arcoMm) * factorEstancado + margenEstancadoMm;
	}

	//**************************************************************************
	// Los motores ya se cortaron: abre la ventana en la que solo se mide.
	//**************************************************************************
	void Asentar(unsigned long ahora) {
		asentarHasta = ahora + asentamientoMs;
	}

	bool Asentando() const {
		return asentarHasta != 0;
	}

	bool Asentado(unsigned long ahora) const {
		return asentarHasta != 0 && ahora >= asentarHasta;
	}

	//**************************************************************************
	// Cierra el giro ya asentado y decide si hace falta corregirlo.
	//
	// @return true si hay que girar otra vez Error() grados; ese giro ya queda
	//         marcado como correccion.
	//**************************************************************************
	bool Verificar() {
		activo = false;
		asentarHasta = 0;
		if (fabs(Error()) > tolerancia && correcciones < maxCorrecciones) {
			esCorreccion = true;
			correcciones++;
			return true;
		}
		esCorreccion = false;
		correcciones = 0;
		return false;
	}

	//**************************************************************************
	// Olvida el giro en curso y su cadena de correcciones. Hay que llamarla
	// siempre que algo corta un TURN: si no, el proximo TURN sigue con el
	// objetivo y lo acumulado del cortado.
	//**************************************************************************
	void Cancelar() {
		activo = false;
		esCorreccion = false;
		correcciones = 0;
		asentarHasta = 0;
	}
};

#endif // MOVIMIENTO_GIRO_H
