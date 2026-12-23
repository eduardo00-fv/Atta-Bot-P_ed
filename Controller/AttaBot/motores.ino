// Control de motores: PID de velocidad por rueda, puente H y el movimiento
// por distancia que consume la FSM.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE CONTROL DE MOTORES
// ============================================================================

//******************************************************************************
// Reinicia los dos controladores PID y los contadores de pulsos del lazo.
//
// Hay que llamarla entre instrucciones, o el error acumulado de la anterior se
// arrastra a la siguiente. No toca los acumuladores crudos odoLeft/odoRight que
// usa el EKF.
//******************************************************************************
void ResetPID() {
	leftControl.Reset();
	rightControl.Reset();
	debugCounter = 0;
	movement.Reset();
}

//******************************************************************************
// Aplica un PWM con signo a cada rueda a traves del puente H.
//
// El signo elige el par de pines (adelante o atras); con cero en las dos ruedas
// el robot frena. Los valores llegan en la escala logica (pwm_resolution) y aca
// se bajan a la del pin (pwm_out_resolution).
//
// @param leftWheelPWM PWM de la rueda izquierda; negativo es hacia atras.
// @param rightWheelPWM PWM de la rueda derecha; negativo es hacia atras.
//******************************************************************************
void ConfigureHBridge(int leftWheelPWM, int rightWheelPWM) {
	leftWheelPWM  = (leftWheelPWM >= 0) ? (leftWheelPWM >> pwmOutShift)
	                                    : -(-leftWheelPWM >> pwmOutShift);
	rightWheelPWM = (rightWheelPWM >= 0) ? (rightWheelPWM >> pwmOutShift)
	                                     : -(-rightWheelPWM >> pwmOutShift);

	if (leftWheelPWM >= 0) {
		ledcWrite(leftMotorBackward, 0);
		ledcWrite(leftMotorForward, leftWheelPWM);
	} else {
		ledcWrite(leftMotorForward, 0);
		ledcWrite(leftMotorBackward, abs(leftWheelPWM));
	}

	if (rightWheelPWM >= 0) {
		ledcWrite(rightMotorBackward, 0);
		ledcWrite(rightMotorForward, rightWheelPWM);
	} else {
		ledcWrite(rightMotorForward, 0);
		ledcWrite(rightMotorBackward, abs(rightWheelPWM));
	}
}

//******************************************************************************
// Calcula la velocidad objetivo de una rueda para lo que le falta del tramo.
//
// Perfil trapezoidal: sube desde la referencia anterior a razon de speedAccel
// y, cerca del final, baja como la velocidad desde la que se frena con
// speedDecel en lo que falta (sqrt(2·a·d)). Queda entre minSpeed y maxSpeed.
//
// @param distance Distancia total que tiene que recorrer la rueda, en mm.
// @param wheelDistance Distancia que ya recorrio, en mm.
// @param previousSpeed Velocidad objetivo del paso anterior, en mm/s.
//
// @return Velocidad objetivo en mm/s; el signo indica el sentido.
//******************************************************************************
float DesiredSpeed(float distance, float wheelDistance, float previousSpeed) {
	float remainingDistance = distance - wheelDistance;
	float rampSpeed = abs(previousSpeed) + speedAccel * samplingTimeS;
	float brakingSpeed = sqrt(2.0f * speedDecel * abs(remainingDistance));
	float desiredSpeed = constrain(fminf(rampSpeed, brakingSpeed), minSpeed, maxSpeed);

	return (remainingDistance < 0) ? -desiredSpeed : desiredSpeed;
}

//******************************************************************************
// Detecta si el robot quedo trabado: ruedas quietas despues de haberse movido.
//
// Mientras alguna rueda gire reinicia el reloj de quietud; si las dos llevan
// steadyStateTime detenidas y el tramo ya habia avanzado algo, el movimiento se
// da por terminado.
//
// @param currentLeftSpeed Velocidad medida de la rueda izquierda, en mm/s.
// @param currentRightSpeed Velocidad medida de la rueda derecha, en mm/s.
// @param leftWheelDistance Distancia recorrida por la rueda izquierda, en mm.
// @param rightWheelDistance Distancia recorrida por la rueda derecha, en mm.
//
// @return true si el robot esta detenido tras haberse movido.
//******************************************************************************
bool IsStationary(float currentLeftSpeed, float currentRightSpeed,
                  float leftWheelDistance, float rightWheelDistance) {
	bool speedsAtZero =
	    (static_cast<int>(abs(currentLeftSpeed) + abs(currentRightSpeed)) == 0);
	bool wheelsHaveMoved =
	    (static_cast<int>(abs(leftWheelDistance) + abs(rightWheelDistance)) != 0);
	if (!speedsAtZero) {
		movement.steadyStatePreviousMillis = millis();
	} else if ((millis() - movement.steadyStatePreviousMillis >=
	            steadyStateTime) &&
	           wheelsHaveMoved) {
		return true;
	}

	return false;
}

//******************************************************************************
// Si ya paso samplingTime, mide la velocidad de cada rueda con los pulsos desde
// el paso anterior.
//
// @return true si hubo paso de control (y movement tiene velocidades nuevas).
//******************************************************************************
bool UpdateWheelSpeeds() {
	currentMillis = millis();
	millisDifference = currentMillis - movement.previousMillis;
	if (millisDifference < samplingTime) {
		return false;
	}

	movement.previousMillis = currentMillis;

	movement.currentLeftSpeed =
	    ((movement.leftPulseCount - movement.pastLeftPulseCount) *
	     millimetersPerPulseLeft) /
	    samplingTimeS;
	movement.pastLeftPulseCount = movement.leftPulseCount;
	movement.currentRightSpeed =
	    ((movement.rightPulseCount - movement.pastRightPulseCount) *
	     millimetersPerPulseRight) /
	    samplingTimeS;
	movement.pastRightPulseCount = movement.rightPulseCount;
	return true;
}

//******************************************************************************
// Avanza recto a velocidad constante, sin distancia objetivo: un paso del PI de
// cada rueda por llamada. Lo usa SEARCH_APPROACH, que para por proximidad. Hay
// que llamar a ResetPID() antes de empezar.
//
// @param speed Velocidad objetivo de las dos ruedas, en mm/s.
//******************************************************************************
void CreepForward(float speed) {
	if (!UpdateWheelSpeeds()) {
		return;
	}
	ConfigureHBridge(leftControl.Calculate(speed, movement.currentLeftSpeed),
	                 rightControl.Calculate(speed, movement.currentRightSpeed));
}

//******************************************************************************
// Ejecuta un paso del control de movimiento por distancia.
//
// Cada samplingTime mide lo recorrido por cada rueda, corre el PID contra la
// velocidad objetivo y aplica el PWM. Con debugUdp >= 2 manda a la Base el
// detalle del paso.
//
// @param leftDistance Distancia que tiene que recorrer la rueda izquierda, en mm.
// @param rightDistance Distancia que tiene que recorrer la rueda derecha, en mm.
//
// @return true cuando las dos ruedas llegaron o cuando el robot lleva
//         steadyStateTime sin moverse (salida por atasco).
//******************************************************************************
bool MoveDistanceByWheel(float leftDistance, float rightDistance) {
	if (!UpdateWheelSpeeds()) {
		return false;
	}

	float leftWheelDistance = movement.pastLeftPulseCount * millimetersPerPulseLeft;
	float desiredLeftSpeed =
	    DesiredSpeed(leftDistance, leftWheelDistance, movement.leftSpeedRef);
	movement.leftSpeedRef = desiredLeftSpeed;
	int leftWheelPWM =
	    leftControl.Calculate(desiredLeftSpeed, movement.currentLeftSpeed);

	float rightWheelDistance = movement.pastRightPulseCount * millimetersPerPulseRight;
	float desiredRightSpeed =
	    DesiredSpeed(rightDistance, rightWheelDistance, movement.rightSpeedRef);
	movement.rightSpeedRef = desiredRightSpeed;
	int rightWheelPWM =
	    rightControl.Calculate(desiredRightSpeed, movement.currentRightSpeed);

	ConfigureHBridge(leftWheelPWM, rightWheelPWM);
	bool isMoveFinished =
	    ((abs(leftWheelDistance) + distanceOffset) >= abs(leftDistance)) &&
	    ((abs(rightWheelDistance) + distanceOffset) >= abs(rightDistance));
	isMoveFinished =
	    isMoveFinished ||
	    IsStationary(movement.currentLeftSpeed, movement.currentRightSpeed,
	                 leftWheelDistance, rightWheelDistance);

	if (debugUdp >= 2) {
		MessageDebugf(debugMessage, debugCounter, robotID.c_str(), direction,
		              movement.leftPulseCount, movement.rightPulseCount,
		              movement.currentLeftSpeed, movement.currentRightSpeed,
		              leftWheelPWM, rightWheelPWM, leftControl.error,
		              rightControl.error, leftControl.sumError,
		              rightControl.sumError, leftWheelDistance, rightWheelDistance,
		              millisDifference);
	}

	return isMoveFinished;
}
