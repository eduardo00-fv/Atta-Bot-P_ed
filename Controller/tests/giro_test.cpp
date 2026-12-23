#include "AttaBot/src/movimiento/giro.h"
#include "prueba.h"

// Gira de a pasos hasta el angulo relativo pedido, con el yaw envuelto a +-180.
float yaw = 0;
void Girar(GiroImu &g, float grados, float escala = 1.0f) {
	int n = std::ceil(std::fabs(grados) / 5.0f);
	for (int i = 0; i < n; i++) {
		yaw += grados / n;
		if (yaw > 180) {
			yaw -= 360;
		}
		if (yaw < -180) {
			yaw += 360;
		}
		g.Medir(yaw, escala);
	}
}

int main() {
	// Cruza el salto de +-180 y pasa de media vuelta sin perder la cuenta.
	GiroImu g;
	yaw = 170;
	g.Iniciar(270, yaw);
	CHECK(g.activo && !g.Asentando());
	CERCA(g.PorGirar(), 269.5, 1e-3);
	Girar(g, 269.5);
	CERCA(g.acumulado, 269.5, 1e-2);
	CERCA(g.PorGirar(), 0, 1e-2);

	// Asentamiento: 400 ms justos.
	CHECK(!g.Asentado(5000));
	g.Asentar(1000);
	CHECK(g.Asentando() && !g.Asentado(1399) && g.Asentado(1400));

	// Residuo bajo la tolerancia: no corrige.
	CHECK(!g.Verificar());
	CHECK(!g.activo && !g.Asentando() && g.correcciones == 0);

	// Hacia el otro lado el adelanto cambia de signo.
	g.Iniciar(-90, yaw);
	CERCA(g.PorGirar(), -89.5, 1e-3);
	Girar(g, -80);
	CERCA(g.Error(), -10, 1e-2);

	// Queda corto: corrige, sin adelanto, y a la cuarta se rinde.
	for (int i = 1; i <= 4; i++) {
		CHECK(g.Verificar());
		CHECK(g.esCorreccion && g.correcciones == i);
		g.Iniciar(-10, yaw);
		CERCA(g.PorGirar(), -10, 1e-3);
	}
	CHECK(!g.Verificar());
	CHECK(!g.esCorreccion && g.correcciones == 0);

	// Justo en la tolerancia no corrige; apenas pasada, si.
	g.Iniciar(3.0f, yaw);
	CHECK(!g.Verificar());
	g.Iniciar(3.1f, yaw);
	CHECK(g.Verificar());
	g.Cancelar();

	// La escala del gyro multiplica lo medido.
	g.Iniciar(90, yaw);
	Girar(g, 50, 1.02f);
	CERCA(g.acumulado, 51, 1e-2);

	// IMU muda: se cierra cuando la rueda pasa 1.5 veces el arco mas 20 mm.
	CHECK(!g.Estancado(-117.4f, 65) && g.Estancado(-117.6f, 65));
	CHECK(g.Estancado(117.6f, -65));

	// Un giro cortado y cancelado no contamina al siguiente.
	g.Verificar();
	CHECK(g.esCorreccion);
	g.Iniciar(90, yaw);
	Girar(g, 30);
	g.Asentar(1);
	g.Cancelar();
	CHECK(!g.activo && !g.esCorreccion && g.correcciones == 0 && !g.Asentando());

	FIN("giro");
}
