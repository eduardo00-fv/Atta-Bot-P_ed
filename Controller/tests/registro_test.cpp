#include "AttaBot/src/estimacion/registro.h"
#include "prueba.h"

#include <cstring>
#include <string>

int main() {
	RegistroImu r;
	char msg[1100];
	const int16_t a[3] = {12, -8190, 8200};
	const int16_t g[3] = {-3, 5, 1640};
	const int16_t b[3] = {1, -2, 3};

	// Apagado no junta nada.
	r.AgregarMuestra(1000, a, g, true);
	r.AgregarEncoders(1000, 10, 20);
	CHECK(r.Vacio() && r.seq == 0);
	CHECK(!r.ListoParaEnviar(5000));

	// Prendido: formato de cada registro y del mensaje.
	r.Prender(0);
	r.AgregarMuestra(20000, a, g, true);
	r.AgregarMuestra(20000, a, g, false);
	r.AgregarEncoders(20000, 1234, -56);
	r.AgregarSesgo(20000, b);
	CHECK(r.seq == 2);
	CHECK(!r.ListoParaEnviar(50));   // ni lleno ni pasaron 100 ms
	CHECK(r.ListoParaEnviar(100));
	int n = r.Armar("1", msg, sizeof(msg), 100);
	CHECK(n == (int)strlen(msg));
	CHECK(std::string(msg) ==
	      "IMU_LOG|1|0|I,0,20000,12,-8190,8200,-3,5,1640,1;"
	      "I,1,20000,12,-8190,8200,-3,5,1640,0;E,20000,1234,-56;B,20000,1,-2,3");
	CHECK(r.Vacio() && r.lote == 1);
	CHECK(!r.ListoParaEnviar(150));  // el periodo se cuenta desde el envio
	CHECK(r.Armar("1", msg, sizeof(msg), 150) == 0);

	// El lote cuenta los mensajes; seq sigue de corrido entre lotes.
	r.AgregarMuestra(40000, a, g, true);
	r.Armar("1", msg, sizeof(msg), 300);
	CHECK(strncmp(msg, "IMU_LOG|1|1|I,2,40000,", 22) == 0);

	// Con valores extremos el mensaje nunca pasa de 1024 bytes: se llena antes.
	const int16_t amax[3] = {-32768, -32768, -32768};
	r.Prender(0);
	r.seq = 4000000000u;
	int agregados = 0;
	while (!r.Lleno()) {
		r.AgregarMuestra(4294967295u, amax, amax, true);
		r.AgregarEncoders(4294967295u, -2147483647L, -2147483647L);
		agregados++;
	}
	CHECK(agregados > 5);
	CHECK(r.perdidas == 0);
	CHECK(r.ListoParaEnviar(1));     // lleno manda aunque no pasaron 100 ms
	n = r.Armar("10", msg, sizeof(msg), 1);
	CHECK(n > 0 && n < 1024);

	// Si se insiste sin mandar, lo que no entra se cuenta y no se corta.
	r.Prender(0);
	for (int i = 0; i < 100; i++) {
		r.AgregarMuestra(1, amax, amax, true);
	}
	CHECK(r.perdidas > 0);
	n = r.Armar("1", msg, sizeof(msg), 1);
	CHECK(n > 0 && n < 1024);
	CHECK(msg[n - 1] != ';');

	// Salida chica: no arma nada y no pierde el lote.
	r.Prender(0);
	r.AgregarMuestra(1, a, g, true);
	char chica[16];
	CHECK(r.Armar("1", chica, sizeof(chica), 1) == 0);
	CHECK(!r.Vacio() && r.lote == 0);

	// Apagar descarta lo pendiente.
	r.Apagar();
	CHECK(r.Vacio() && !r.activo);
	CHECK(!r.ListoParaEnviar(1000));

	FIN("registro");
}
