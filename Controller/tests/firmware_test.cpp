// El firmware completo de punta a punta: comandos por UDP y lo que hace el robot.

#include "robot_falso.h"
#include "prueba.h"

using namespace robot;

// Corta un TURN|90 a mitad con un comando y pide un TURN|40: tiene que girar 40
// desde donde quedo. Antes de DetenerTodo() seguia con el objetivo de 90.
void CortaUnGiro(const char *comando, const char *despues = nullptr) {
	manda("TURN|90");
	double r0 = rumboFalso;
	CHECK(espera(5000, [] { return state == TURN; }));
	while (rumboFalso - r0 < 30) {
		ms();
	}
	size_t desde = udpFalso.enviados.size();
	manda(comando);
	if (despues) {
		ms(5);
		manda(despues);
	}
	ms(1500);
	CHECK(quieto());
	CHECK(enviados("CHECK_OBSTACLE", desde) == 0);
	CHECK(rumboFalso - r0 < 45);
	double r1 = rumboFalso;
	manda("TURN|40");
	ms(6000);
	CHECK(quieto());
	CERCA(rumboFalso - r1, 40, 3.5);
	if (std::fabs(rumboFalso - r1 - 40) > 3.5) {
		std::printf("    con %s giro %.1f\n", comando, rumboFalso - r1);
	}
}

// Un GT con la Base contestando cada REQUEST_POSITION y una caja que aparece dos
// veces. Cada evasion dejaba otro plan de navegacion en la cola: crecia sin
// tope y el robot hacia giros calculados para otra pose.
void GtConObstaculos() {
	double x = 500, y = 800, previo = avance();
	const double metaX = 1900, metaY = 900;
	const double cero = rumboFalso;   // la camara lo ve mirando a +x
	size_t cola = 0, desde = udpFalso.enviados.size();
	int cajas = 0, avanzado = 0;
	char texto[80];
	std::snprintf(texto, sizeof(texto), "GT|%.0f|%.0f", metaX, metaY);
	manda(texto);
	for (int t = 0; t < 90000 && (t < 1000 || nav.isActive || nav.pendingInit); t++) {
		bool pide = enviados("REQUEST_POSITION", desde) > 0;
		desde = udpFalso.enviados.size();
		if (pide) {
			std::snprintf(texto, sizeof(texto), "POSITION_RESPONSE|%.1f|%.1f|%.1f", x, y,
			              std::fmod(std::fmod(rumboFalso - cero, 360) + 360, 360));
			manda(texto);
		} else {
			ms();
		}
		double d = avance() - previo;
		previo = avance();
		x += d * std::cos((rumboFalso - cero) * DEG_TO_RAD);
		y += d * std::sin((rumboFalso - cero) * DEG_TO_RAD);
		cola = std::max(cola, instructionList.size());
		avanzado = state == MOVE && !isEvading && !resumeScheduled ? avanzado + 1 : 0;
		if (cajas < 2 && avanzado == 1000) {
			ponerCaja();
			cajas++;
		}
		if (resumeScheduled && state == MOVE) {
			caja = false;
		}
	}
	caja = false;
	CHECK(cajas == 2);
	CHECK(!nav.isActive && std::hypot(x - metaX, y - metaY) < 60);
	CHECK(cola <= 8);
	if (cola > 8 || nav.isActive) {
		std::printf("    GT: a %.0f mm, cola maxima %d\n", std::hypot(x - metaX, y - metaY), (int)cola);
	}
	manda("ABORT_NAV");
	ms(1500);
	CHECK(quieto());
}

int main() {
	arranca();
	CHECK(enviados("CONFIG|RECEIVED") == 1);
	CHECK(imuAvailable && frontSensorInitialized && quieto());

	// Movimientos sueltos.
	double x0 = avance(), r0 = rumboFalso;
	manda("MOVE|300");
	ms(8000);
	CHECK(quieto());
	CERCA(avance() - x0, 300, 8);
	CERCA(rumboFalso, r0, 1);
	manda("TURN|-120");
	ms(8000);
	CHECK(quieto());
	CERCA(rumboFalso - r0, -120, 3.5);
	manda("TURN|270");
	ms(12000);
	CERCA(rumboFalso - r0, 150, 3.5);

	// Cada comando que corta deja el proximo giro limpio.
	CortaUnGiro("ABORT_NAV");
	CortaUnGiro("CANCEL_CONGREGATION");
	CortaUnGiro("CLEAR_EVASION");
	CortaUnGiro("CONFIG|START|192.168.0.255");
	CortaUnGiro("SEARCH_OBJECT|rojo", "ABORT_NAV");
	CortaUnGiro("SAMPLE|rojo|verde|60", "ABORT_NAV");

	// Un MOVE cortado frena y no pregunta por un obstaculo que no hay.
	x0 = avance();
	manda("MOVE|600");
	while (avance() - x0 < 100) {
		ms();
	}
	size_t desde = udpFalso.enviados.size();
	manda("CANCEL_CONGREGATION");
	ms(1500);
	CHECK(avance() - x0 < 125 && quieto());
	CHECK(enviados("CHECK_OBSTACLE", desde) == 0);

	// Evasion completa: retrocede, rodea y retoma lo que faltaba del MOVE.
	x0 = avance();
	desde = udpFalso.enviados.size();
	manda("MOVE|600");
	while (avance() - x0 < 200) {
		ms();
	}
	ponerCaja();
	CHECK(espera(3000, [] { return state == REVERSE; }));
	double tope = avance();
	CHECK(enviados("CHECK_OBSTACLE", desde) == 1);
	CHECK(espera(6000, [] { return state == TURN; }));
	CERCA(avance() - tope, -60, 12);
	ms(25000);
	caja = false;
	CHECK(quieto());
	// 200 y pico, menos 60, mas 150 del rodeo, mas el resto: ~690.
	CERCA(avance() - x0, 690, 40);

	// Una conducta nueva a mitad de una evasion: la siguiente interrupcion tiene
	// que volver a encolar su RESUME y terminar el MOVE.
	x0 = avance();
	manda("MOVE|600");
	while (avance() - x0 < 200) {
		ms();
	}
	ponerCaja();
	CHECK(espera(3000, [] { return state == REVERSE; }));
	caja = false;
	CHECK(resumeScheduled && intContext.wasInterrupted);
	manda("DISPERSE");
	CHECK(!resumeScheduled && !intContext.wasInterrupted);
	ms(8000);
	manda("CANCEL_CONGREGATION");
	ms(2000);
	CHECK(quieto() && !resumeScheduled && !intContext.wasInterrupted);
	x0 = avance();
	manda("MOVE|600");
	while (avance() - x0 < 200) {
		ms();
	}
	ponerCaja();
	ms(30000);
	caja = false;
	CERCA(avance() - x0, 690, 40);

	// Una correccion que se va con la cola no marca al proximo TURN; la de un
	// giro en marcha se respeta.
	giro.esCorreccion = true;
	giro.correcciones = 2;
	manda("DISPERSE");
	CHECK(!giro.esCorreccion && giro.correcciones == 0);
	manda("CANCEL_CONGREGATION");
	ms(1000);
	manda("TURN|90");
	CHECK(espera(3000, [] { return giro.activo; }));
	giro.esCorreccion = true;
	manda("DISPERSE");
	CHECK(giro.activo && giro.esCorreccion);
	manda("CANCEL_CONGREGATION");
	CHECK(!giro.activo && !giro.esCorreccion);
	ms(1500);

	GtConObstaculos();

	// Sin red frena, aunque loop() no llegue al control.
	manda("MOVE|600");
	ms(3000);
	CHECK(dutyPin[IZQ_AD] > 0);
	WiFi.estado = WL_DISCONNECTED;
	ms(2);
	CHECK(dutyPin[IZQ_AD] == 0 && dutyPin[DER_AD] == 0);
	WiFi.estado = WL_CONNECTED;
	ms(8000);
	CHECK(quieto());

	// Sin IMU gira por encoders.
	imuAvailable = false;
	r0 = rumboFalso;
	manda("TURN|90");
	ms(5000);
	CHECK(quieto());
	CERCA(rumboFalso - r0, 90, 8);
	imuAvailable = true;
	ms(100);

	manda("GET_STATUS");
	CHECK(enviados("STATUS|ID:1|") == 1);
	// Con vueltas de 1 ms el lazo va justo a 10; CONFIG|DEBUG lo cuenta de nuevo.
	CHECK(udpFalso.enviados.back().find("|Lazo:(n=0,") == std::string::npos);
	CHECK(udpFalso.enviados.back().find("min=10,med=10.0,max=10,tarde=0%)") != std::string::npos);
	manda("CONFIG|DEBUG|0");
	manda("GET_STATUS");
	CHECK(udpFalso.enviados.back().find("|Lazo:(n=0,min=0,med=0.0,max=0,tarde=0%)") != std::string::npos);

	FIN("firmware");
}
