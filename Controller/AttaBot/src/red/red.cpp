// WiFi, UDP y OTA. Ver red.h.

#include "red.h"

#include <ArduinoOTA.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "../comun/depuracion.h"

#if defined(RED_SECRETOS)
#include RED_SECRETOS
#elif __has_include("../../secretos.h")
#include "../../secretos.h"
#else
#error "Falta Controller/AttaBot/secretos.h: copiar secretos.ejemplo.h y poner la red del lab"
#endif

namespace red {

namespace {

// Reconexion: cuanto se espera a que un intento conecte, cuantos intentos
// fallidos disparan un reinicio completo de la radio, y las pausas que necesita.
const unsigned long wifiConnectTimeoutMs = 10000;
const int wifiMaxRetriesBeforeReset = 3;
const unsigned long wifiRadioOffDelayMs = 500;
const unsigned long wifiDisconnectDelayMs = 100;
// WiFi.status() nunca devuelve wifiStatusUnknown; los codigos conocidos van de 0
// a wifiStatusLastKnown.
const uint8_t wifiStatusUnknown = 255;
const uint8_t wifiStatusLastKnown = 6;

WiFiUDP udp;
char receivedPacket[255];

// Estado de la reconexion. wifiConnecting marca que ya se aviso la caida; se
// baja al reconectar para que la proxima caida vuelva a avisar.
bool wifiConnecting = false;
unsigned long lastWifiAttempt = 0;
int retryCount = 0;

}  // namespace

String nombreHost() {
	return "AttaBot-" + String((uint32_t)ESP.getEfuseMac(), HEX);
}

void iniciar(const String &host) {
	WiFi.mode(WIFI_STA);
	WiFi.setHostname(host.c_str());

	DebugSerialPrintf("Iniciando WiFi con hostname: %s\n", host.c_str());
	WiFi.begin(ssid, password);
}

void iniciarServicios(const String &host) {
	ArduinoOTA.setHostname(host.c_str());
	ArduinoOTA.begin();

	udp.begin(puerto);
	DebugSerialPrintf("El servidor UDP se inició en el puerto: %u\n", puerto);
}

void atenderOTA() {
	ArduinoOTA.handle();
}

bool conectado() {
	return WiFi.status() == WL_CONNECTED;
}

Enlace vigilar() {
	static uint8_t lastStatus = wifiStatusUnknown;
	uint8_t currentStatus = WiFi.status();

	if (currentStatus != lastStatus) {
		const char *statusStr[] = {
		    "WL_IDLE_STATUS",
		    "WL_NO_SSID_AVAIL",
		    "WL_SCAN_COMPLETED",
		    "WL_CONNECTED",
		    "WL_CONNECT_FAILED",
		    "WL_CONNECTION_LOST",
		    "WL_DISCONNECTED"
		};
		if (currentStatus <= wifiStatusLastKnown) {
			DebugSerialPrintf("WiFi Status cambió: %s (%d)\n",
			                  statusStr[currentStatus], currentStatus);
		}
		lastStatus = currentStatus;
	}

	if (WiFi.status() != WL_CONNECTED) {
		Enlace enlace = Enlace::Buscando;

		if (!wifiConnecting) {
			enlace = Enlace::SeCayo;
			DebugSerialPrintln("=== Iniciando conexión WiFi ===");
			DebugSerialPrintf("SSID: %s\n", ssid);
			DebugSerialPrintf("MAC: %s\n", WiFi.macAddress().c_str());
			DebugSerialPrintf("Hostname: %s\n", WiFi.getHostname());
			wifiConnecting = true;
			lastWifiAttempt = millis();
			retryCount = 0;
		}

		if (millis() - lastWifiAttempt > wifiConnectTimeoutMs) {
			retryCount++;
			DebugSerialPrintf("Aviso: Timeout WiFi (intento #%d). Estado: %d\n",
			                  retryCount, WiFi.status());

			if (retryCount >= wifiMaxRetriesBeforeReset) {
				DebugSerialPrintln(
				    "Múltiples fallos. Reiniciando WiFi completamente...");
				WiFi.mode(WIFI_OFF);
				delay(wifiRadioOffDelayMs);
				WiFi.mode(WIFI_STA);
				String hostname = nombreHost();
				WiFi.setHostname(hostname.c_str());
				retryCount = 0;
			}

			WiFi.disconnect();
			delay(wifiDisconnectDelayMs);
			WiFi.begin(ssid, password);
			lastWifiAttempt = millis();
		}

		return enlace;
	}

	bool volvio = wifiConnecting;
	wifiConnecting = false;
	static bool firstConnect = true;
	if (firstConnect) {
		DebugSerialPrintln("=== WiFi CONECTADO ===");
		DebugSerialPrintf("IP: %s\n", WiFi.localIP().toString().c_str());
		DebugSerialPrintf("Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
		DebugSerialPrintf("Subnet: %s\n", WiFi.subnetMask().toString().c_str());
		DebugSerialPrintf("DNS: %s\n", WiFi.dnsIP().toString().c_str());
		DebugSerialPrintf("MAC: %s\n", WiFi.macAddress().c_str());
		DebugSerialPrintf("Hostname: %s\n", WiFi.getHostname());
		DebugSerialPrintf("RSSI: %d dBm\n", WiFi.RSSI());
		DebugSerialPrintln("=======================");
		firstConnect = false;
	}
	return volvio ? Enlace::Volvio : Enlace::Conectado;
}

void enviar(IPAddress host, const char *mensaje) {
	udp.beginPacket(host, puerto);
	udp.write(reinterpret_cast<const uint8_t *>(mensaje), strlen(mensaje));
	udp.endPacket();
}

const char *recibir(int &bytes, IPAddress &origen) {
	bytes = udp.parsePacket();
	if (!bytes) {
		return nullptr;
	}

	int len = udp.read(receivedPacket, sizeof(receivedPacket) - 1);
	if (len > 0) {
		receivedPacket[len] = 0;
	}
	origen = udp.remoteIP();
	return receivedPacket;
}

IPAddress remitente() {
	return udp.remoteIP();
}

}  // namespace red
