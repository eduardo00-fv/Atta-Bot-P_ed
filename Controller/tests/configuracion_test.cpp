// Fija el formato de la NVS: si una clave cambia de nombre, los robots ya
// calibrados pierden su calibracion al reflashear. Esta prueba lo detecta antes.

#include "AttaBot/src/configuracion/configuracion.cpp"
#include "prueba.h"

#include <set>

int main() {
	using namespace configuracion;
	const std::string ns = "attabot-config";

	// Primer arranque: guarda el PPR por defecto y lo demas viene de fabrica.
	Calibracion c = cargar(574, 180, 1.5f);
	CHECK(c.pprNuevo && c.ppr == 574);
	CHECK(nvsFalsa[ns].count("ppr") == 1 && nvsFalsa[ns]["ppr"] == 574);
	CHECK(c.yawScale == 1.0f && c.umbralIRCentral == 180);
	CHECK(c.balanceRuedas == 0.0f);
	CHECK(c.wbR == 0 && c.wbG == 0 && c.wbB == 0);
	CERCA(c.colorK, 1.5, 1e-6);
	CHECK(nvsAbiertas == 0);

	// Segundo arranque: el PPR guardado manda sobre el de fabrica.
	guardarPPR(820);
	c = cargar(574, 180, 1.5f);
	CHECK(!c.pprNuevo && c.ppr == 820);

	// Lo que se guarda se lee igual.
	guardarYawScale(1.0123f);
	guardarBalanceRuedas(0.0098f);
	guardarUmbralIRCentral(200);
	guardarBalanceBlancos(310, 420, 530);
	guardarColorK(2.5f);
	c = cargar(574, 180, 1.5f);
	CERCA(c.yawScale, 1.0123, 1e-6);
	CERCA(c.balanceRuedas, 0.0098, 1e-6);
	CHECK(c.umbralIRCentral == 200);
	CHECK(c.wbR == 310 && c.wbG == 420 && c.wbB == 530);
	CERCA(c.colorK, 2.5, 1e-6);

	// PID: sin nada guardado, con otra resolucion y con la misma.
	float kp, ki, kd;
	int res;
	CHECK(cargarPID(14, kp, ki, kd, res) == EstadoPID::NoHay);
	CHECK(kp == -1.0f && res == -1);
	guardarPID(11, 110, 375, 2);
	CHECK(cargarPID(14, kp, ki, kd, res) == EstadoPID::OtraResolucion);
	CHECK(res == 11 && kp == 110);
	guardarPID(14, 120, 380, 3);
	CHECK(cargarPID(14, kp, ki, kd, res) == EstadoPID::Valido);
	CHECK(kp == 120 && ki == 380 && kd == 3 && res == 14);

	// Sesgos de la IMU: ida y vuelta.
	CHECK(!cargarBiasIMU().IsValid());
	BiasStore b;
	b.biasGyroX = 11;
	b.biasGyroY = -12;
	b.biasGyroZ = 13;
	b.biasAccelX = 21;
	b.biasAccelY = 22;
	b.biasAccelZ = 23;
	b.biasCPassX = 31;
	b.biasCPassY = 32;
	b.biasCPassZ = 33;
	guardarBiasIMU(b);
	BiasStore l = cargarBiasIMU();
	CHECK(l.IsValid());
	CHECK(l.biasGyroX == 11 && l.biasGyroY == -12 && l.biasGyroZ == 13);
	CHECK(l.biasAccelX == 21 && l.biasAccelY == 22 && l.biasAccelZ == 23);
	CHECK(l.biasCPassX == 31 && l.biasCPassY == 32 && l.biasCPassZ == 33);
	CHECK(nvsAbiertas == 0);

	// Todo en un solo espacio y con estas claves exactas: son las que ya tienen
	// los robots calibrados.
	CHECK(nvsFalsa.size() == 1 && nvsFalsa.count(ns) == 1);
	std::set<std::string> esperadas = {
	    "ppr", "yaw_scale", "wheel_bal", "ir_cen_thr", "cwb_r", "cwb_g", "cwb_b", "color_k",
	    "pid_res", "pid_kp", "pid_ki", "pid_kd",
	    "bias_gx", "bias_gy", "bias_gz", "bias_ax", "bias_ay", "bias_az",
	    "bias_cx", "bias_cy", "bias_cz"};
	std::set<std::string> escritas;
	for (auto &kv : nvsFalsa[ns]) {
		escritas.insert(kv.first);
	}
	CHECK(escritas == esperadas);

	FIN("configuracion");
}
