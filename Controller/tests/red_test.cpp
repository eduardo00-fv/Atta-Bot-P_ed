// Vigilancia del enlace WiFi y el socket UDP, contra una radio falsa.

#define RED_SECRETOS "secretos_prueba.h"
#include "AttaBot/src/red/red.cpp"
#include "prueba.h"

int main() {
	using red::Enlace;

	CHECK(red::nombreHost() == "AttaBot-a1b2c3d4");
	red::iniciar(red::nombreHost());
	CHECK(WiFi.modo == WIFI_STA && WiFi.host == "AttaBot-a1b2c3d4" && WiFi.begins == 1);
	red::iniciarServicios(red::nombreHost());
	CHECK(udpFalso.puerto == 6060 && ArduinoOTA.iniciado);

	// Arranque sin red: avisa una vez y despues busca.
	relojFalso = 1000;
	WiFi.estado = WL_DISCONNECTED;
	CHECK(red::vigilar() == Enlace::SeCayo);
	CHECK(red::vigilar() == Enlace::Buscando);
	CHECK(!red::conectado());

	// Cada 10 s sin conectar reintenta; al tercer intento reinicia la radio.
	relojFalso += 10001;
	CHECK(red::vigilar() == Enlace::Buscando);
	CHECK(WiFi.begins == 2 && WiFi.disconnects == 1 && WiFi.apagados == 0);
	relojFalso += 10001;
	red::vigilar();
	CHECK(WiFi.begins == 3 && WiFi.apagados == 0);
	relojFalso += 10001;
	red::vigilar();
	CHECK(WiFi.begins == 4 && WiFi.apagados == 1 && WiFi.modo == WIFI_STA);
	// Antes de los 10 s no reintenta.
	relojFalso += 5000;
	red::vigilar();
	CHECK(WiFi.begins == 4);

	// Conecta: avisa la vuelta una sola vez y despues queda Conectado. Quien
	// llama apaga el LED solo con Volvio; con Conectado no lo toca.
	WiFi.estado = WL_CONNECTED;
	CHECK(red::vigilar() == Enlace::Volvio);
	CHECK(red::vigilar() == Enlace::Conectado);
	CHECK(red::vigilar() == Enlace::Conectado);
	CHECK(red::conectado());

	// El bug del 2026-12-10: una caida DESPUES de conectar tiene que avisar de
	// nuevo, para que el robot frene.
	WiFi.estado = WL_CONNECTION_LOST;
	CHECK(red::vigilar() == Enlace::SeCayo);
	CHECK(red::vigilar() == Enlace::Buscando);
	// Y la cuenta de reintentos empieza de cero: el primer timeout no reinicia
	// la radio aunque antes ya hubiera dos fallidos.
	int apagadosAntes = WiFi.apagados;
	relojFalso += 10001;
	red::vigilar();
	CHECK(WiFi.apagados == apagadosAntes);
	WiFi.estado = WL_CONNECTED;
	CHECK(red::vigilar() == Enlace::Volvio);
	CHECK(red::vigilar() == Enlace::Conectado);
	WiFi.estado = WL_DISCONNECTED;
	CHECK(red::vigilar() == Enlace::SeCayo);

	// UDP: enviar y recibir.
	red::enviar(IPAddress(192, 168, 0, 10), "HOLA|1");
	CHECK(udpFalso.enviados.size() == 1 && udpFalso.enviados[0] == "HOLA|1");
	int bytes = -1;
	IPAddress origen;
	CHECK(red::recibir(bytes, origen) == nullptr && bytes == 0);
	udpFalso.entrante = "GET_STATUS";
	udpFalso.origen = IPAddress(192, 168, 0, 10);
	const char *txt = red::recibir(bytes, origen);
	CHECK(txt && std::strcmp(txt, "GET_STATUS") == 0 && bytes == 10);
	CHECK(origen == IPAddress(192, 168, 0, 10));
	CHECK(red::remitente() == IPAddress(192, 168, 0, 10));
	// Un texto mas corto queda bien terminado.
	udpFalso.entrante = "STOP";
	txt = red::recibir(bytes, origen);
	CHECK(std::strcmp(txt, "STOP") == 0);

	red::atenderOTA();
	CHECK(ArduinoOTA.atendidos == 1);

	FIN("red");
}
