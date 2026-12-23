// Puente entre la FSM y src/movimiento/: el modulo mueve las ruedas y aca se
// mandan las trazas de cada paso a la Base.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

//******************************************************************************
// Prepara el lazo para un tramo nuevo (ver movimiento::reiniciar).
//******************************************************************************
void ResetPID() {
	movimiento::reiniciar();
	debugCounter = 0;
}

//******************************************************************************
// Da un paso de un tramo por distancia y, con debugUdp >= 2, manda a la Base su
// detalle.
//
// @param leftDistance Lo que tiene que recorrer la rueda izquierda, en mm.
// @param rightDistance Lo que tiene que recorrer la rueda derecha, en mm.
//
// @return true cuando el tramo termino: las dos ruedas llegaron o el robot quedo
//         trabado.
//******************************************************************************
bool MoveDistanceByWheel(float leftDistance, float rightDistance) {
	movimiento::Resultado resultado =
	    movimiento::avanzar(leftDistance, rightDistance);

	movimiento::Paso p;
	if (debugUdp >= 2 && movimiento::huboPaso(p)) {
		MessageDebugf(debugMessage, debugCounter, robotID.c_str(), direction,
		              p.pulsosIzq, p.pulsosDer, p.velocidadIzq, p.velocidadDer,
		              p.pwmIzq, p.pwmDer, p.errorIzq, p.errorDer, p.sumaErrorIzq,
		              p.sumaErrorDer, p.distanciaIzq, p.distanciaDer, p.duracionMs);
	}

	return resultado != movimiento::Resultado::EnCurso;
}
