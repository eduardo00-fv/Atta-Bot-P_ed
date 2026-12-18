// Registro de datos crudos para estimacion fuera de linea (PIM de GTSAM, EKF).
//
// Junta en lotes las muestras crudas de la IMU (acelerometro y giroscopio del
// DMP) y los pulsos acumulados de los encoders, y los arma como un mensaje de
// texto para la Base. No manda nada ni lee hardware: el sketch le pasa los
// datos y manda el mensaje cuando listoParaEnviar() lo dice. Asi se prueba en
// la PC (tests/registro_test.cpp).
//
// Mensaje: IMU_LOG|<robot>|<lote>|<registro>;<registro>;...
//   I,<seq>,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<a_nueva>
//       una muestra del giroscopio. seq cuenta las muestras desde que se prendio
//       el registro; t_us es micros() del vaciado del FIFO en que llego (todas
//       las de un mismo vaciado comparten t_us: el tiempo de cada una se
//       reconstruye ajustando t = t0 + seq / tasa). Unidades crudas: acelerometro
//       a +-4 g (8192 LSB/g), giroscopio a +-2000 dps (16.4 LSB por grado/s).
//       a_nueva = 1 si el acelerometro vino en el mismo paquete; 0 si se repite
//       el ultimo.
//   E,<t_us>,<odoL>,<odoR>
//       pulsos acumulados de cada rueda (los de la ISR, los mismos que usa el
//       EKF), una vez por vaciado del FIFO.
//   B,<t_us>,<bx>,<by>,<bz>
//       sesgo del giroscopio que estima el DMP, una vez por lote.
//
// <lote> cuenta los mensajes: un salto en la Base es un lote perdido. Cada
// mensaje cabe en un datagrama de menos de 1024 bytes (la Base lee con
// recvfrom(1024)).

#ifndef REGISTRO_H
#define REGISTRO_H

#include <cstdint>
#include <cstdio>
#include <cstring>

class RegistroImu {
public:
	// Capacidad de los registros. Con la cabecera (<40 bytes) queda bajo 1024.
	static constexpr int capacidad = 900;
	// Registro mas largo posible (una I con todos los campos al tope), con margen.
	static constexpr int registroMax = 80;
	// Se manda al juntar este tiempo de datos, aunque quede lugar.
	static constexpr uint32_t periodoEnvioMs = 100;

	bool activo = false;
	uint32_t seq = 0;        // muestras I agregadas desde que se prendio
	uint32_t lote = 0;       // mensajes armados desde que se prendio
	uint32_t perdidas = 0;   // registros que no entraron (no deberia pasar)

	void Prender(uint32_t ahoraMs) {
		activo = true;
		seq = 0;
		lote = 0;
		perdidas = 0;
		Vaciar(ahoraMs);
	}

	void Apagar() {
		activo = false;
		largo = 0;
		buffer[0] = 0;
	}

	// true si no entra otro registro: hay que mandar antes de agregar.
	bool Lleno() const { return largo + registroMax > capacidad; }

	bool Vacio() const { return largo == 0; }

	// true si toca mandar: se lleno o paso periodoEnvioMs desde el ultimo envio.
	bool ListoParaEnviar(uint32_t ahoraMs) const {
		if (!activo || largo == 0) {
			return false;
		}
		return Lleno() || (ahoraMs - ultimoEnvioMs) >= periodoEnvioMs;
	}

	void AgregarMuestra(uint32_t tUs, const int16_t a[3], const int16_t g[3],
	                    bool aNueva) {
		if (!activo) {
			return;
		}
		Agregar("I,%lu,%lu,%d,%d,%d,%d,%d,%d,%d", (unsigned long)seq,
		        (unsigned long)tUs, a[0], a[1], a[2], g[0], g[1], g[2],
		        aNueva ? 1 : 0);
		seq++;
	}

	void AgregarEncoders(uint32_t tUs, long odoL, long odoR) {
		if (!activo) {
			return;
		}
		Agregar("E,%lu,%ld,%ld", (unsigned long)tUs, odoL, odoR);
	}

	void AgregarSesgo(uint32_t tUs, const int16_t b[3]) {
		if (!activo) {
			return;
		}
		Agregar("B,%lu,%d,%d,%d", (unsigned long)tUs, b[0], b[1], b[2]);
	}

	// Arma el mensaje en salida y deja el buffer vacio. Devuelve el largo, o 0
	// si no habia nada (o salida es muy chica).
	int Armar(const char *robot, char *salida, int tamSalida, uint32_t ahoraMs) {
		if (largo == 0) {
			return 0;
		}
		int n = snprintf(salida, tamSalida, "IMU_LOG|%s|%lu|%s", robot,
		                 (unsigned long)lote, buffer);
		if (n < 0 || n >= tamSalida) {
			return 0;
		}
		lote++;
		Vaciar(ahoraMs);
		return n;
	}

private:
	char buffer[capacidad + 1] = {0};
	int largo = 0;
	uint32_t ultimoEnvioMs = 0;

	void Vaciar(uint32_t ahoraMs) {
		largo = 0;
		buffer[0] = 0;
		ultimoEnvioMs = ahoraMs;
	}

	template <typename... Args>
	void Agregar(const char *formato, Args... args) {
		char reg[registroMax + 8];
		int n = snprintf(reg, sizeof(reg), formato, args...);
		int sep = largo > 0 ? 1 : 0;
		if (n < 0 || largo + sep + n > capacidad) {
			perdidas++;
			return;
		}
		if (sep) {
			buffer[largo++] = ';';
		}
		memcpy(buffer + largo, reg, n + 1);
		largo += n;
	}
};

#endif // REGISTRO_H
