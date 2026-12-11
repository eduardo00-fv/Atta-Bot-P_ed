// Red del robot: WiFi, el socket UDP del protocolo con la Base y el OTA.
//
// Lo que el robot HACE cuando se cae la red (frenar, parpadear) no es de este
// modulo: vigilar() solo avisa, y decide quien lo llama. La red y la clave
// salen de secretos.h, que no esta en git (ver secretos.ejemplo.h).

#ifndef RED_H
#define RED_H

#include <Arduino.h>
#include <IPAddress.h>

namespace red {

// Puerto UDP del protocolo, el mismo en la Base y en todos los robots.
const unsigned int puerto = 6060;

//******************************************************************************
// Lo que paso con el enlace en esta vuelta de vigilar().
//******************************************************************************
enum class Enlace {
	Buscando,   // sin red, intentando conectar
	SeCayo,     // primera vuelta sin red (ver la nota de vigilar)
	Volvio,     // primera vuelta con red despues de un SeCayo
	Conectado
};

//******************************************************************************
// @return El nombre de host del robot: "AttaBot-" y la MAC en hexadecimal.
//******************************************************************************
String nombreHost();

//******************************************************************************
// Pone la radio en modo estacion y arranca la conexion. El nombre de host va
// antes de WiFi.begin().
//
// @param host Nombre de host.
//******************************************************************************
void iniciar(const String &host);

//******************************************************************************
// Arranca el OTA y el socket UDP del protocolo.
//
// @param host Nombre de host para el OTA.
//******************************************************************************
void iniciarServicios(const String &host);

//******************************************************************************
// Atiende un pedido de OTA, si hay.
//******************************************************************************
void atenderOTA();

//******************************************************************************
// @return true si hay enlace WiFi.
//******************************************************************************
bool conectado();

//******************************************************************************
// Vigila el enlace WiFi y reconecta cuando se cae.
//
// Reporta por serie solo los CAMBIOS de estado. Cada wifiConnectTimeoutMs sin
// conexion reintenta, y tras wifiMaxRetriesBeforeReset intentos fallidos apaga y
// reinicia la radio completa. Al conectar por primera vez imprime los datos de
// la red.
//
// SeCayo sale en la primera vuelta de cada caida, incluida la del arranque, y
// despues Buscando hasta reconectar. Hasta el 2026-12-10 salia una sola vez en
// toda la sesion: una caida a media corrida no frenaba el robot, que seguia
// con el ultimo PWM porque loop() no llega al control sin red.
//
// Volvio sale una sola vez, en la primera vuelta con red despues de un SeCayo,
// y despues Conectado. Un arranque que conecta durante el setup no pasa por
// SeCayo, asi que tampoco da Volvio.
//
// @return Buscando, SeCayo, Volvio o Conectado.
//******************************************************************************
Enlace vigilar();

//******************************************************************************
// Manda un datagrama UDP al host indicado, en el puerto del protocolo.
//
// @param host Direccion IP de destino.
// @param mensaje Texto a mandar.
//******************************************************************************
void enviar(IPAddress host, const char *mensaje);

//******************************************************************************
// Lee un datagrama UDP, si hay.
//
// El texto queda en un buffer del modulo, terminado en cero, hasta la proxima
// lectura. Si el datagrama llega vacio, el buffer conserva el anterior.
//
// @param bytes Devuelve el tamano del datagrama.
// @param origen Devuelve quien lo mando.
//
// @return El texto, o nullptr si no habia datagrama.
//******************************************************************************
const char *recibir(int &bytes, IPAddress &origen);

//******************************************************************************
// @return Quien mando el ultimo datagrama leido. Si el comando en curso llego
//         por la consola serie, sigue siendo el del ultimo datagrama UDP.
//******************************************************************************
IPAddress remitente();

}  // namespace red

#endif // RED_H
