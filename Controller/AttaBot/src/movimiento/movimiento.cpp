// Implementacion de movimiento.h: el unico archivo que toca los pines de los
// motores y de los encoders.

#include "movimiento.h"

#include "../comun/depuracion.h"
#include "control.h"

namespace movimiento {

// ============================================================================
// PINES Y CONSTANTES
// ============================================================================

static const int pinMotorIzqAdelante = 12;
static const int pinMotorIzqAtras = 14;
static const int pinMotorDerAdelante = 13;
static const int pinMotorDerAtras = 15;

static const int pinEncoderIzqC1 = 32;
static const int pinEncoderIzqC2 = 35;   // solo entrada, sin pull-up interno
static const int pinEncoderDerC1 = 23;
static const int pinEncoderDerC2 = 25;

static const int frecuenciaPwmHz = 20000;
static const int resolucionPin = 11;
// Bits que se descartan al pasar del PWM logico al del pin.
static const int desplazamientoPwm = resolucionPwm - resolucionPin;
// Duty minimo para verificar la frecuencia real: ledcReadFreq da 0 con duty 0.
static const uint32_t dutyDePrueba = 1;

static const float periodoS = periodoMs * 0.001;
// Ruedas quietas este tiempo despues de haberse movido: atascado.
static const unsigned int tiempoQuietoMs = 800;

// Constantes del robot. El PPR de arranque es el de fabrica; el de cada robot
// llega de la NVS con fijarPulsosPorVuelta().
static const double diametroRuedaMm = 44.5;
static const float circunferenciaMm = PI * diametroRuedaMm;
static const float pprDeFabrica = 574;

// Estas tres salen del PPR de fabrica en todos los robots, tambien en los del
// lote de 820: el tope de velocidad es el mismo para toda la flota.
static const float margenLlegadaMm = 1 * (circunferenciaMm / pprDeFabrica);
static const float velocidadBase = (circunferenciaMm / pprDeFabrica) / periodoS;
static const float velocidadMaxima = velocidadBase * 5;
static const float velocidadMinima = 12;
// Rampas de la velocidad objetivo, en mm/s². Con el escalon de antes la
// referencia saltaba al maximo de golpe: el PI acumulaba integral mientras la
// rueda vencia la zona muerta y despues se pasaba (en un TURN|360 Atta_1 y
// Atta_3 llegaban a ~145 mm/s con 116 de referencia). Con estos valores el
// arranque dura ~0.2 s y el frenado empieza a ~17 mm del final.
static const float aceleracion = 500;
static const float frenado = 400;

// Fraccion del PWM maximo por debajo de la cual los motores no arrancan.
static const double fraccionPwmMinimo = 0.20;
static const int pwmMinimo = pwmMaximo * fraccionPwmMinimo;

// ============================================================================
// ESTADO
// ============================================================================

static float ppr = pprDeFabrica;
static float balanceRuedas = 0.0f;
static float mmPorPulso = circunferenciaMm / ppr;
static float mmIzq = mmPorPulso;
static float mmDer = mmPorPulso;

static PidController controlIzq(KalmanFilter(6.0, 1.0, 1.0), PidConstants(110, 375, 2),
                                periodoS, pwmMinimo, pwmMaximo);
static PidController controlDer(KalmanFilter(6.0, 1.0, 1.0), PidConstants(110, 375, 2),
                                periodoS, pwmMinimo, pwmMaximo);

// Los llenan las interrupciones. pulsos* son del tramo; odo* son los MISMOS
// pulsos acumulados desde el arranque. Con 32 bits alcanzan para unos 500 km.
static volatile int pulsosIzq = 0;
static volatile int pulsosDer = 0;
static volatile long odoIzq = 0;
static volatile long odoDer = 0;
static int encoderIzqPrevio = 0;
static int encoderDerPrevio = 0;

// Del lazo de control.
static int pasoPulsosIzq = 0;
static int pasoPulsosDer = 0;
static float velocidadIzq = 0.0;
static float velocidadDer = 0.0;
static float referenciaIzq = 0.0;
static float referenciaDer = 0.0;
static unsigned long ultimoPasoMs = 0;
static unsigned long ultimoGiroMs = 0;   // ultima vez que alguna rueda andaba
static int duracionPasoMs = 0;

static Ritmo ritmoLazo;
// false si el proximo paso no sigue a otro del mismo tramo.
static bool pasoSeguido = false;

static bool pasoHecho = false;
static Paso ultimoPaso = {};

// ============================================================================
// ENCODERS
// ============================================================================

//******************************************************************************
// Cuenta los pulsos en cuadratura de la rueda izquierda.
//
// Junta la lectura anterior de los dos canales con la nueva y, segun la
// transicion, suma o resta un pulso: los cuatro codigos de cada lista son los
// pasos validos hacia adelante y hacia atras. Asi el conteo lleva signo y los
// rebotes (transiciones invalidas) no cuentan.
//******************************************************************************
static void IRAM_ATTR contarIzquierda() {
	int msb = digitalRead(pinEncoderIzqC2);
	int lsb = digitalRead(pinEncoderIzqC1);
	int encoder = (msb << 1) | lsb;
	int sum = (encoderIzqPrevio << 2) | encoder;
	if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
		pulsosIzq = pulsosIzq + 1;
		odoIzq = odoIzq + 1;
	} else if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
		pulsosIzq = pulsosIzq - 1;
		odoIzq = odoIzq - 1;
	}
	encoderIzqPrevio = encoder;
}

//******************************************************************************
// Espejo de contarIzquierda, con los canales en el orden que corresponde al
// montaje de ese lado.
//******************************************************************************
static void IRAM_ATTR contarDerecha() {
	int msb = digitalRead(pinEncoderDerC1);
	int lsb = digitalRead(pinEncoderDerC2);
	int encoder = (msb << 1) | lsb;
	int sum = (encoderDerPrevio << 2) | encoder;
	if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
		pulsosDer = pulsosDer + 1;
		odoDer = odoDer + 1;
	} else if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
		pulsosDer = pulsosDer - 1;
		odoDer = odoDer - 1;
	}
	encoderDerPrevio = encoder;
}

void iniciarEncoders() {
	pinMode(pinEncoderIzqC1, INPUT_PULLUP);
	pinMode(pinEncoderIzqC2, INPUT);
	pinMode(pinEncoderDerC1, INPUT_PULLUP);
	pinMode(pinEncoderDerC2, INPUT_PULLUP);

	attachInterrupt(digitalPinToInterrupt(pinEncoderIzqC1), contarIzquierda, CHANGE);
	attachInterrupt(digitalPinToInterrupt(pinEncoderIzqC2), contarIzquierda, CHANGE);
	attachInterrupt(digitalPinToInterrupt(pinEncoderDerC1), contarDerecha, CHANGE);
	attachInterrupt(digitalPinToInterrupt(pinEncoderDerC2), contarDerecha, CHANGE);
}

Pulsos pulsosTramo() {
	return {pulsosIzq, pulsosDer};
}

Pulsos pulsosUltimoPaso() {
	return {pasoPulsosIzq, pasoPulsosDer};
}

Pulsos odometria() {
	return {odoIzq, odoDer};
}

// ============================================================================
// CALIBRACION
// ============================================================================

static void recalcularMmPorPulso() {
	mmPorPulso = circunferenciaMm / ppr;
	mmIzq = mmPorPulso * (1.0f + balanceRuedas);
	mmDer = mmPorPulso * (1.0f - balanceRuedas);
}

void fijarPulsosPorVuelta(float valor) {
	ppr = valor;
	recalcularMmPorPulso();
}

void fijarBalance(float valor) {
	balanceRuedas = valor;
	recalcularMmPorPulso();
}

float pulsosPorVuelta() {
	return ppr;
}

float balance() {
	return balanceRuedas;
}

float mmPorPulsoIzq() {
	return mmIzq;
}

float mmPorPulsoDer() {
	return mmDer;
}

void fijarGanancias(float kp, float ki, float kd) {
	controlIzq.pidConst = PidConstants(kp, ki, kd);
	controlDer.pidConst = PidConstants(kp, ki, kd);
}

void ganancias(float &kp, float &ki, float &kd) {
	kp = controlIzq.pidConst.kp;
	ki = controlIzq.pidConst.ki;
	kd = controlIzq.pidConst.kd;
}

void fijarFiltro(float r, float h, float q) {
	for (PidController *c : {&controlIzq, &controlDer}) {
		c->kf.R = r;
		c->kf.H = h;
		c->kf.Q = q;
	}
}

// ============================================================================
// PUENTE H
// ============================================================================

void iniciarMotores() {
	bool ok = ledcAttach(pinMotorIzqAdelante, frecuenciaPwmHz, resolucionPin)
	        & ledcAttach(pinMotorIzqAtras, frecuenciaPwmHz, resolucionPin)
	        & ledcAttach(pinMotorDerAdelante, frecuenciaPwmHz, resolucionPin)
	        & ledcAttach(pinMotorDerAtras, frecuenciaPwmHz, resolucionPin);
	if (!ok) {
		DebugSerialPrintf("[3] ERROR: ledcAttach falló — freq=%d res=%d "
		                  "incompatibles, o algo más se quedó con el "
		                  "reloj del LEDC (ver nota en [2])\n",
		                  frecuenciaPwmHz, resolucionPin);
	}
	ledcWrite(pinMotorIzqAdelante, dutyDePrueba);
	uint32_t frecuenciaReal = ledcReadFreq(pinMotorIzqAdelante);
	ledcWrite(pinMotorIzqAdelante, 0);
	DebugSerialPrintf("[3] Motores PWM: %dHz %d-bit en el pin, %d-bit logico "
	                  "(max=%d) %s — real=%uHz\n",
	                  frecuenciaPwmHz, resolucionPin, resolucionPwm, pwmMaximo,
	                  ok ? "OK" : "FALLO", (unsigned)frecuenciaReal);
	(void)frecuenciaReal;
}

static void escribirRueda(int pinAdelante, int pinAtras, int pwm) {
	if (pwm >= 0) {
		ledcWrite(pinAtras, 0);
		ledcWrite(pinAdelante, pwm >> desplazamientoPwm);
	} else {
		ledcWrite(pinAdelante, 0);
		ledcWrite(pinAtras, -pwm >> desplazamientoPwm);
	}
}

void aplicarPwm(int izquierda, int derecha) {
	escribirRueda(pinMotorIzqAdelante, pinMotorIzqAtras, izquierda);
	escribirRueda(pinMotorDerAdelante, pinMotorDerAtras, derecha);
}

void frenar() {
	pasoSeguido = false;
	aplicarPwm(0, 0);
}

// ============================================================================
// LAZO DE CONTROL
// ============================================================================

void reiniciarPulsos() {
	noInterrupts();
	pulsosIzq = 0;
	pulsosDer = 0;
	interrupts();
}

void reiniciar() {
	controlIzq.Reset();
	controlDer.Reset();
	reiniciarPulsos();
	pasoPulsosIzq = 0;
	pasoPulsosDer = 0;
	velocidadIzq = 0.0;
	velocidadDer = 0.0;
	referenciaIzq = 0.0;
	referenciaDer = 0.0;
	pasoSeguido = false;
}

Ritmo ritmo() {
	return ritmoLazo;
}

void reiniciarRitmo() {
	ritmoLazo = Ritmo();
	pasoSeguido = false;
}

static void anotarRitmo(int ms) {
	if (pasoSeguido) {
		if (ritmoLazo.pasos == 0 || ms < ritmoLazo.minimoMs) {
			ritmoLazo.minimoMs = ms;
		}
		if (ms > ritmoLazo.maximoMs) {
			ritmoLazo.maximoMs = ms;
		}
		ritmoLazo.pasos++;
		ritmoLazo.sumaMs += ms;
		if (2 * ms >= 3 * (int)periodoMs) {
			ritmoLazo.tarde++;
		}
	}
	pasoSeguido = true;
}

unsigned long relojMs() {
	return ultimoPasoMs;
}

void marcarReloj() {
	ultimoPasoMs = millis();
	pasoSeguido = false;
}

//******************************************************************************
// Si ya paso periodoMs, mide la velocidad de cada rueda con los pulsos desde el
// paso anterior.
//
// Divide por el periodo nominal, no por el medido (hallazgo 7 de la revision de
// diciembre 2026): si la vuelta llega tarde la velocidad sale inflada. Se cambia
// cuando el paso real este medido en el robot sin las trazas prendidas.
//
// @return true si hubo paso de control.
//******************************************************************************
static bool medirVelocidades() {
	unsigned long ahora = millis();
	int transcurrido = ahora - ultimoPasoMs;
	if ((unsigned int)transcurrido < periodoMs) {
		return false;
	}
	duracionPasoMs = transcurrido;
	anotarRitmo(transcurrido);
	ultimoPasoMs = ahora;

	velocidadIzq = ((pulsosIzq - pasoPulsosIzq) * mmIzq) / periodoS;
	pasoPulsosIzq = pulsosIzq;
	velocidadDer = ((pulsosDer - pasoPulsosDer) * mmDer) / periodoS;
	pasoPulsosDer = pulsosDer;
	return true;
}

//******************************************************************************
// Velocidad objetivo de una rueda para lo que le falta del tramo.
//
// Perfil trapezoidal: sube desde la referencia anterior a razon de aceleracion
// y, cerca del final, baja como la velocidad desde la que se frena con frenado
// en lo que falta (sqrt(2·a·d)). Queda entre velocidadMinima y velocidadMaxima.
//
// @return Velocidad objetivo en mm/s; el signo indica el sentido.
//******************************************************************************
static float velocidadObjetivo(float distancia, float recorrido, float anterior) {
	float falta = distancia - recorrido;
	float subida = abs(anterior) + aceleracion * periodoS;
	float bajada = sqrt(2.0f * frenado * abs(falta));
	float objetivo = constrain(fminf(subida, bajada), velocidadMinima, velocidadMaxima);

	return (falta < 0) ? -objetivo : objetivo;
}

//******************************************************************************
// Detecta si el robot quedo trabado: ruedas quietas tiempoQuietoMs despues de
// haber avanzado algo en el tramo.
//******************************************************************************
static bool estaAtascado(float recorridoIzq, float recorridoDer) {
	bool quietas = (static_cast<int>(abs(velocidadIzq) + abs(velocidadDer)) == 0);
	bool seMovieron = (static_cast<int>(abs(recorridoIzq) + abs(recorridoDer)) != 0);
	if (!quietas) {
		ultimoGiroMs = millis();
	} else if ((millis() - ultimoGiroMs >= tiempoQuietoMs) && seMovieron) {
		return true;
	}
	return false;
}

void avanzarConstante(float velocidad) {
	if (!medirVelocidades()) {
		return;
	}
	aplicarPwm(controlIzq.Calculate(velocidad, velocidadIzq),
	           controlDer.Calculate(velocidad, velocidadDer));
}

Resultado avanzar(float izquierdaMm, float derechaMm) {
	pasoHecho = medirVelocidades();
	if (!pasoHecho) {
		return Resultado::EnCurso;
	}

	float recorridoIzq = pasoPulsosIzq * mmIzq;
	referenciaIzq = velocidadObjetivo(izquierdaMm, recorridoIzq, referenciaIzq);
	int pwmIzq = controlIzq.Calculate(referenciaIzq, velocidadIzq);

	float recorridoDer = pasoPulsosDer * mmDer;
	referenciaDer = velocidadObjetivo(derechaMm, recorridoDer, referenciaDer);
	int pwmDer = controlDer.Calculate(referenciaDer, velocidadDer);

	aplicarPwm(pwmIzq, pwmDer);

	ultimoPaso = {pulsosIzq, pulsosDer, velocidadIzq, velocidadDer, pwmIzq, pwmDer,
	              controlIzq.error, controlDer.error, controlIzq.sumError,
	              controlDer.sumError, recorridoIzq, recorridoDer, duracionPasoMs};

	if (((abs(recorridoIzq) + margenLlegadaMm) >= abs(izquierdaMm)) &&
	    ((abs(recorridoDer) + margenLlegadaMm) >= abs(derechaMm))) {
		return Resultado::Listo;
	}
	return estaAtascado(recorridoIzq, recorridoDer) ? Resultado::Atascado
	                                                : Resultado::EnCurso;
}

bool huboPaso(Paso &paso) {
	if (pasoHecho) {
		paso = ultimoPaso;
	}
	return pasoHecho;
}

}  // namespace movimiento
