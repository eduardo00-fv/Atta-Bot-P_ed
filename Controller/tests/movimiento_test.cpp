// El modulo movimiento contra dos ruedas simuladas: motor de primer orden con
// zona muerta, que mueve los encoders en cuadratura por sus interrupciones.

#include "pines.h"
#include "AttaBot/src/movimiento/movimiento.cpp"
#include "prueba.h"

using movimiento::Resultado;

// Pines del robot, escritos aparte del modulo: si alguien los cambia, falla.
const int IZQ_AD = 12, IZQ_AT = 14, DER_AD = 13, DER_AT = 15;

struct Rueda {
	int adelante, atras;   // pines del motor
	int alto, bajo;        // canales que la ISR lee como bit alto y bajo
	float mmPulso;
	bool trabada = false;
	float v = 0, x = 0;    // mm/s, mm
	long pulsos = 0;

	// Secuencia de Gray que la ISR cuenta como avance: 00, 10, 11, 01.
	void Escribir() {
		static const int sec[4] = {0b00, 0b10, 0b11, 0b01};
		int c = sec[((pulsos % 4) + 4) % 4];
		flanco(alto, (c >> 1) & 1);
		flanco(bajo, c & 1);
	}
	void Paso(float dt) {
		float duty = ((float)dutyPin[adelante] - (float)dutyPin[atras]) / 2047.0f;
		float util = std::fabs(duty) > 0.25f ? duty : 0.0f;
		v += (util * 260.0f - v) * dt / 0.04f;
		if (trabada) {
			v = 0;
		}
		x += v * dt;
		long meta = std::lround(x / mmPulso);
		while (pulsos != meta) {
			pulsos += meta > pulsos ? 1 : -1;
			Escribir();
		}
	}
};

const float mmFabrica = 3.14159265f * 44.5f / 574.0f;
Rueda izq{IZQ_AD, IZQ_AT, 35, 32, mmFabrica};
Rueda der{DER_AD, DER_AT, 23, 25, mmFabrica};

void Milisegundo() {
	relojFalso++;
	izq.Paso(0.001f);
	der.Paso(0.001f);
}

// Corre un tramo hasta que termina; devuelve como termino.
Resultado Tramo(float a, float b, int topeMs = 20000) {
	movimiento::reiniciar();
	for (int i = 0; i < topeMs; i++) {
		Milisegundo();
		Resultado r = movimiento::avanzar(a, b);
		if (r != Resultado::EnCurso) {
			movimiento::frenar();
			return r;
		}
	}
	return Resultado::EnCurso;
}

void Asentar() {
	for (int i = 0; i < 500; i++) {
		Milisegundo();
	}
}

int main() {
	relojFalso = 1000;
	movimiento::iniciarMotores();
	movimiento::iniciarEncoders();
	CHECK(bitsPin[IZQ_AD] == 11 && bitsPin[DER_AT] == 11 && dutyPin[IZQ_AD] == 0);
	CHECK(modoPin[35] == INPUT && modoPin[32] == INPUT_PULLUP);

	// El encoder cuenta con signo y los rebotes no suman.
	for (int i = 0; i < 6; i++) {
		izq.pulsos++;
		izq.Escribir();
	}
	CHECK(movimiento::pulsosTramo().izquierda == 6);
	for (int i = 0; i < 9; i++) {
		izq.pulsos--;
		izq.Escribir();
		der.pulsos--;
		der.Escribir();
	}
	CHECK(movimiento::pulsosTramo().izquierda == -3);
	CHECK(movimiento::pulsosTramo().derecha == -9);
	izq.x = izq.pulsos * mmFabrica;
	der.x = der.pulsos * mmFabrica;

	// reiniciar() borra el tramo y no la odometria.
	movimiento::reiniciar();
	CHECK(movimiento::pulsosTramo().izquierda == 0);
	CHECK(movimiento::odometria().izquierda == -3 && movimiento::odometria().derecha == -9);

	// Puente H: el signo elige el pin y se bajan 3 bits; cero suelta los dos.
	movimiento::aplicarPwm(16383, -8000);
	CHECK(dutyPin[IZQ_AD] == 2047 && dutyPin[IZQ_AT] == 0);
	CHECK(dutyPin[DER_AD] == 0 && dutyPin[DER_AT] == 1000);
	movimiento::frenar();
	CHECK(dutyPin[IZQ_AD] + dutyPin[IZQ_AT] + dutyPin[DER_AD] + dutyPin[DER_AT] == 0);

	// Antes de 10 ms no hay paso: ni PWM ni detalle.
	movimiento::Paso p;
	movimiento::marcarReloj();
	CHECK(movimiento::relojMs() == relojFalso);
	relojFalso += 9;
	CHECK(movimiento::avanzar(100, 100) == Resultado::EnCurso);
	CHECK(!movimiento::huboPaso(p) && dutyPin[IZQ_AD] == 0);
	relojFalso += 1;
	movimiento::avanzar(100, 100);
	CHECK(movimiento::huboPaso(p) && p.duracionMs == 10);
	CHECK(movimiento::relojMs() == relojFalso);
	movimiento::frenar();

	// Tramos: adelante, atras y giro llegan con el signo que se pidio.
	float x0 = izq.x, y0 = der.x;
	CHECK(Tramo(300, 300) == Resultado::Listo);
	Asentar();
	CERCA(izq.x - x0, 300, 8);
	CERCA(der.x - y0, 300, 8);
	x0 = izq.x;
	CHECK(Tramo(-60, -60) == Resultado::Listo);
	Asentar();
	CERCA(izq.x - x0, -60, 8);
	x0 = izq.x;
	y0 = der.x;
	CHECK(Tramo(65, -65) == Resultado::Listo);
	Asentar();
	CERCA(izq.x - x0, 65, 8);
	CERCA(der.x - y0, -65, 8);

	// La falla del 18-12: sin reiniciar(), un tramo corto tras otro largo ve lo
	// recorrido antes y se da por terminado en el primer paso.
	Tramo(300, 300);
	relojFalso += 10;
	CHECK(movimiento::avanzar(-60, -60) == Resultado::Listo);
	movimiento::frenar();
	Asentar();

	// Trabado a mitad de tramo: Atascado, y solo tras 800 ms quieto.
	movimiento::reiniciar();
	Resultado r = Resultado::EnCurso;
	for (int i = 0; i < 1000; i++) {
		Milisegundo();
		r = movimiento::avanzar(500, 500);
	}
	CHECK(r == Resultado::EnCurso);
	izq.trabada = der.trabada = true;
	unsigned long desde = relojFalso;
	while (r == Resultado::EnCurso && relojFalso - desde < 5000) {
		Milisegundo();
		r = movimiento::avanzar(500, 500);
	}
	CHECK(r == Resultado::Atascado);
	CHECK(relojFalso - desde >= 790 && relojFalso - desde <= 830);
	movimiento::frenar();
	izq.trabada = der.trabada = false;

	// Un robot que nunca se movio no esta atascado: sigue empujando.
	izq.trabada = der.trabada = true;
	CHECK(Tramo(100, 100, 3000) == Resultado::EnCurso);
	movimiento::frenar();
	izq.trabada = der.trabada = false;

	// Calibracion: PPR y balance llegan a los mm por pulso, en cualquier orden.
	movimiento::fijarBalance(0.01f);
	movimiento::fijarPulsosPorVuelta(820);
	CERCA(movimiento::mmPorPulsoIzq(), 3.14159265 * 44.5 / 820 * 1.01, 1e-6);
	CERCA(movimiento::mmPorPulsoDer(), 3.14159265 * 44.5 / 820 * 0.99, 1e-6);
	CHECK(movimiento::balance() == 0.01f && movimiento::pulsosPorVuelta() == 820);
	movimiento::fijarBalance(0);
	movimiento::fijarPulsosPorVuelta(574);

	// Las ganancias van a las dos ruedas.
	movimiento::fijarGanancias(1, 2, 3);
	float kp, ki, kd;
	movimiento::ganancias(kp, ki, kd);
	CHECK(kp == 1 && ki == 2 && kd == 3);
	CHECK(movimiento::controlDer.pidConst.kp == 1 && movimiento::controlDer.pidConst.kd == 3);
	movimiento::fijarFiltro(7, 8, 9);
	CHECK(movimiento::controlIzq.kf.R == 7 && movimiento::controlDer.kf.H == 8 &&
	      movimiento::controlDer.kf.Q == 9);
	movimiento::fijarGanancias(110, 375, 2);
	movimiento::fijarFiltro(6, 1, 1);

	// Velocidad constante: las dos ruedas quedan cerca de lo pedido.
	Asentar();
	movimiento::reiniciar();
	x0 = izq.x;
	for (int i = 0; i < 3000; i++) {
		Milisegundo();
		movimiento::avanzarConstante(60);
	}
	CERCA((izq.x - x0) / 3.0, 60, 6);
	movimiento::frenar();

	FIN("movimiento");
}
