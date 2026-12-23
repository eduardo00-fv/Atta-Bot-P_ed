// Movimiento de las ruedas: encoders, puente H, PI de velocidad y tramos por
// distancia.
//
// No sabe que hay una cola de instrucciones ni una maquina de estados: ejecuta
// un paso de lo que le piden y devuelve como va. Que hacer despues lo decide
// quien llama. Tampoco conoce los sensores de obstaculo ni la IMU.

#ifndef MOVIMIENTO_H
#define MOVIMIENTO_H

#include <Arduino.h>

namespace movimiento {

// Periodo del lazo de control.
const unsigned int periodoMs = 10;

// Los motores van a 20 kHz, fuera del rango audible: a 1 kHz zumbaban. A esa
// frecuencia el LEDC da como mucho 11 bits (frecuencia x 2^bits <= 80 MHz), pero
// el PID, sus ganancias guardadas en NVS, el piso del PWM y el SELFTEST estan
// todos en cuentas de 14 bits. Por eso el firmware sigue pensando en 14 bits
// (resolucionPwm) y solo aplicarPwm() baja el valor a los 11 del pin.
const int resolucionPwm = 14;
const int pwmMaximo = (1 << resolucionPwm) - 1;

//******************************************************************************
// Como va el tramo tras un paso de avanzar().
//******************************************************************************
enum class Resultado {
	EnCurso,
	Listo,     // las dos ruedas llegaron
	Atascado   // ruedas quietas demasiado tiempo despues de haberse movido
};

//******************************************************************************
// Pulsos de encoder de las dos ruedas, con signo.
//******************************************************************************
struct Pulsos {
	long izquierda;
	long derecha;
};

//******************************************************************************
// Detalle del ultimo paso de control de avanzar(), para las trazas.
//******************************************************************************
struct Paso {
	int pulsosIzq, pulsosDer;
	float velocidadIzq, velocidadDer;   // mm/s medidos
	int pwmIzq, pwmDer;
	float errorIzq, errorDer;
	float sumaErrorIzq, sumaErrorDer;
	float distanciaIzq, distanciaDer;   // mm recorridos en el tramo
	int duracionMs;                     // tiempo real desde el paso anterior
};

//******************************************************************************
// Cuanto tardo de verdad cada paso de control, contra los periodoMs nominales.
//
// Solo cuenta pasos seguidos de un mismo tramo: el primero despues de reiniciar(),
// frenar() o marcarReloj() mide la pausa y no el lazo.
//******************************************************************************
struct Ritmo {
	unsigned long pasos = 0;
	unsigned long sumaMs = 0;
	int minimoMs = 0;
	int maximoMs = 0;
	unsigned long tarde = 0;   // pasos de una vez y media el periodo o mas

	float medioMs() const { return pasos ? (float)sumaMs / pasos : 0.0f; }
	float porcentajeTarde() const { return pasos ? 100.0f * tarde / pasos : 0.0f; }
};

//******************************************************************************
// Toma los canales del LEDC para los motores y verifica la frecuencia real.
//
// ledcSetClockSource() tiene que haber corrido antes: ver setup().
//******************************************************************************
void iniciarMotores();

//******************************************************************************
// Configura los pines de los encoders y sus interrupciones.
//******************************************************************************
void iniciarEncoders();

//******************************************************************************
// Fija los pulsos por revolucion y recalcula los mm por pulso.
//******************************************************************************
void fijarPulsosPorVuelta(float ppr);

//******************************************************************************
// Fija el balance de ruedas y recalcula los mm por pulso.
//
// Las dos ruedas no avanzan lo mismo por pulso (diametro, montaje) y el control
// iguala distancias de encoder, asi que sin esto el robot se curva al avanzar.
// La izquierda avanza mm * (1 + b) por pulso y la derecha mm * (1 - b). Se mide
// con la camara y se fija con NAV_CONFIG|WHEEL_BAL|b[|SAVE]: un robot que se
// curva a la derecha (la izquierda anda de mas) lleva b positivo,
// b = giro * centerToWheelDistance / avance, con el giro en radianes. Atta_1 se
// curvaba 7 grados cada 500 mm (2026-12-11), b ~ 0.01.
//******************************************************************************
void fijarBalance(float balance);

float pulsosPorVuelta();
float balance();
float mmPorPulsoIzq();
float mmPorPulsoDer();

//******************************************************************************
// Cambia las ganancias del PI de las dos ruedas.
//******************************************************************************
void fijarGanancias(float kp, float ki, float kd);

//******************************************************************************
// Devuelve las ganancias vigentes.
//******************************************************************************
void ganancias(float &kp, float &ki, float &kd);

//******************************************************************************
// Cambia los parametros del filtro de Kalman que suaviza el PWM.
//******************************************************************************
void fijarFiltro(float r, float h, float q);

//******************************************************************************
// Reinicia los dos PI y los contadores de pulsos del tramo.
//
// Hay que llamarla antes de cada tramo, o el error acumulado y lo recorrido en
// el anterior se arrastran. No toca la odometria ni el reloj del lazo.
//******************************************************************************
void reiniciar();

//******************************************************************************
// Pone en cero solo los pulsos del tramo, sin tocar los PI (SELFTEST).
//******************************************************************************
void reiniciarPulsos();

//******************************************************************************
// Un paso de un tramo por distancia. Se llama en cada vuelta: si todavia no
// paso periodoMs no hace nada y devuelve EnCurso.
//
// @param izquierdaMm Lo que tiene que recorrer la rueda izquierda desde
//                    reiniciar(); negativo es hacia atras.
// @param derechaMm Lo mismo para la derecha.
//
// @return Listo cuando las dos llegaron; Atascado si llevan quietas 800 ms
//         despues de haberse movido.
//******************************************************************************
Resultado avanzar(float izquierdaMm, float derechaMm);

//******************************************************************************
// Un paso de avance recto a velocidad constante, sin distancia objetivo. Hay que
// llamar a reiniciar() antes de empezar.
//
// @param velocidad Velocidad de las dos ruedas, en mm/s.
//******************************************************************************
void avanzarConstante(float velocidad);

//******************************************************************************
// Corta los dos motores.
//******************************************************************************
void frenar();

//******************************************************************************
// Aplica un PWM con signo a cada rueda, en la escala de resolucionPwm. El signo
// elige el sentido; con cero la rueda queda frenada.
//******************************************************************************
void aplicarPwm(int izquierda, int derecha);

//******************************************************************************
// @return Los pulsos del tramo en este instante.
//******************************************************************************
Pulsos pulsosTramo();

//******************************************************************************
// @return Los pulsos del tramo en el ultimo paso de control.
//******************************************************************************
Pulsos pulsosUltimoPaso();

//******************************************************************************
// @return Los pulsos acumulados desde el arranque, que nadie reinicia. Los usa
//         el EKF, que no puede perder lo que se movio entre dos tramos.
//******************************************************************************
Pulsos odometria();

//******************************************************************************
// @return true si la ultima llamada a avanzar() hizo un paso de control, y con
//         el su detalle.
//******************************************************************************
bool huboPaso(Paso &paso);

//******************************************************************************
// @return El ritmo del lazo acumulado desde reiniciarRitmo().
//******************************************************************************
Ritmo ritmo();
void reiniciarRitmo();

//******************************************************************************
// Reloj del lazo: millis() del ultimo paso de control o del ultimo marcarReloj().
//
// La maquina de estados tambien mide con el las esperas (WAIT,
// IDENTIFY_OBSTACLE) y ReadSensors, el hueco entre dos pasos. Es a proposito que
// siga siendo uno solo: separarlos cambia cuanto dura la espera que sigue a un
// movimiento, y eso va aparte.
//******************************************************************************
unsigned long relojMs();
void marcarReloj();

}  // namespace movimiento

#endif // MOVIMIENTO_H
