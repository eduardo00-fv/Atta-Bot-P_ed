// El modulo movimiento contra dos ruedas simuladas: motor de primer orden con
// zona muerta, que mueve los encoders en cuadratura por sus interrupciones.

#include "pines.h"
#include "AttaBot/src/movimiento/movimiento.cpp"
#include "prueba.h"
#include "ruedas.h"

using movimiento::Resultado;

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

	// reiniciar() tambien borra lo medido: el primer paso arranca de cero.
	Tramo(100, 100);
	movimiento::reiniciar();
	CHECK(movimiento::pulsosUltimoPaso().izquierda == 0);
	CHECK(movimiento::pulsosUltimoPaso().derecha == 0);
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

	// Ritmo del lazo: solo pasos seguidos de un tramo.
	movimiento::reiniciarRitmo();
	CHECK(movimiento::ritmo().pasos == 0 && movimiento::ritmo().medioMs() == 0);
	for (int ms : {500, 10, 14, 15, 25}) {   // el primero es la pausa previa
		relojFalso += ms;
		movimiento::avanzar(300, 300);
	}
	movimiento::Ritmo t = movimiento::ritmo();
	CHECK(t.pasos == 4 && t.minimoMs == 10 && t.maximoMs == 25 && t.tarde == 2);
	CERCA(t.medioMs(), 16, 1e-4);
	CERCA(t.porcentajeTarde(), 50, 1e-4);
	void (*pausas[])() = {movimiento::frenar, movimiento::reiniciar, movimiento::marcarReloj};
	for (auto pausa : pausas) {
		pausa();
		relojFalso += 400;
		movimiento::avanzar(300, 300);
	}
	CHECK(movimiento::ritmo().pasos == 4 && movimiento::ritmo().maximoMs == 25);
	movimiento::frenar();

	FIN("movimiento");
}
