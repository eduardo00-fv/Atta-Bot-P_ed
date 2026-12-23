// Perifericos de a bordo: LED RGB de estado, IMU ICM-20948 y el EKF que
// fusiona sus lecturas con los encoders.
//
// El EKF reporta su pose a la Base para poder medir cuanto deriva contra el
// ArUco. Con la camara contestando no controla la navegacion, salvo que se
// encienda EKF_NAV; cuando deja de contestar es la pose de respaldo con la que
// el robot sigue navegando (StateRequestPosition).
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE LED
// ============================================================================

//******************************************************************************
// Refresca el LED segun el modo vigente: apagado, color fijo o parpadeo.
//
// El parpadeo se mide con millis() y no con delay(), para no bloquear el ciclo
// principal. En color fijo se reescribe cada ledSolidRefreshMs.
//******************************************************************************
void LedController::Update() {
	unsigned long now = millis();
	switch (currentState) {
	case OFF:
		if (brightness != 0) {
			brightness = 0;
			FastLED.setBrightness(0);
			FastLED.show();
		}
		break;

	case SOLID:
		if (now - lastUpdate > ledSolidRefreshMs) {
			leds[0] = CRGB(red, green, blue);
			FastLED.setBrightness(brightness);
			FastLED.show();
			lastUpdate = now;
		}
		break;

	case BLINKING:
		if (now - lastUpdate >= interval) {
			blinkState = !blinkState;
			if (blinkState) {
				leds[0] = CRGB(red, green, blue);
				FastLED.setBrightness(brightness);
			} else {
				FastLED.setBrightness(0);
			}
			FastLED.show();
			lastUpdate = now;
		}
		break;
	}
}

// ============================================================================
// FUNCIONES IMU
// ============================================================================

//******************************************************************************
// Arranca la ICM-20948 y su DMP, y restaura los sesgos guardados en NVS.
//
// imuAvailable queda en true solo si todo el camino salio bien. Si algo falla,
// el LED parpadea con un color que dice en que paso (rojo: no se detecto la
// IMU; naranja: fallo el DMP; verde: fallo el FIFO) y el robot sigue
// funcionando, con los giros a ciegas por encoders. Los sesgos se leen del
// namespace attabot-config en solo lectura; si no hay una calibracion valida
// la IMU arranca con los valores de fabrica.
//******************************************************************************
void SetupIMU() {
	DebugSerialPrintln("Inicializando IMU ICM-20948...");

	bool imuDetected = false;
	int attempts = 0;

	while (!imuDetected && attempts < imuMaxConnectionAttempts) {
		attempts++;
		DebugSerialPrintf("Intento %d/%d de conexión con IMU...\n", attempts,
		                  imuMaxConnectionAttempts);

		imu.begin(Wire, AD0_VAL);

		if (imu.status == ICM_20948_Stat_Ok) {
			imuDetected = true;
			DebugSerialPrintln("IMU detectada correctamente");
		} else {
			DebugSerialPrintf("Error al conectar con IMU. Status: %d\n", imu.status);
			delay(imuRetryDelayMs);
		}
	}

	if (!imuDetected) {
		DebugSerialPrintln("ERROR CRÍTICO: No se pudo detectar la IMU");
		DebugSerialPrintln("Verifica:");
		DebugSerialPrintln("  1. Conexión física del cable Qwiic");
		DebugSerialPrintln("  2. AD0_VAL debe ser 1 (0x69) o 0 (0x68)");
		DebugSerialPrintln("  3. Que no haya conflictos con otros dispositivos I2C");
		ledCtrl.SetBlink(255, 0, 0, maxBrightness, ledImuMissingBlinkMs);
		return;
	}

	DebugSerialPrintln("Inicializando DMP...");
	bool success = true;

	success &= (imu.initializeDMP() == ICM_20948_Stat_Ok);
	if (!success) {
		DebugSerialPrintln("ERROR: Falló initializeDMP()");
		DebugSerialPrintln("Verifica que ICM_20948_USE_DMP esté definido en ICM_20948_C.h");
		ledCtrl.SetBlink(255, 128, 0, maxBrightness, ledDmpErrorBlinkMs);
		return;
	}

	// Cuaternion de 6 ejes (gyro + acelerometro), sin magnetometro. Con el de 9
	// ejes la brujula arrastraba el yaw segun el rumbo: en la arena hay hierro y
	// motores, y el 13-10 la camara midio giros de 180 que la IMU daba por
	// buenos con 55-80° de error en Atta_3, siempre arrancando hacia ~258°.
	// Todo el firmware usa el yaw en diferencias, asi que no hace falta norte.
	success &= (imu.enableDMPSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR) == ICM_20948_Stat_Ok);
	success &= (imu.enableDMPSensor(INV_ICM20948_SENSOR_ACCELEROMETER)        == ICM_20948_Stat_Ok);
	// Giroscopio crudo (con el sesgo que estima el DMP) para el registro de
	// CONFIG|IMU_LOG. El sin calibrar pone solo Raw_Gyro en el paquete; el
	// calibrado agrega Gyro_Calibr, que la biblioteca da por no soportado. No
	// cambia el Quat6: el yaw sigue saliendo del game rotation vector.
	success &= (imu.enableDMPSensor(INV_ICM20948_SENSOR_GYROSCOPE_UNCALIBRATED) == ICM_20948_Stat_Ok);

	if (!success) {
		DebugSerialPrintln("ERROR: Falló habilitando sensores DMP");
		return;
	}

	success &= (imu.setDMPODRrate(DMP_ODR_Reg_Quat6, 1) == ICM_20948_Stat_Ok);
	success &= (imu.setDMPODRrate(DMP_ODR_Reg_Accel, 1) == ICM_20948_Stat_Ok);
	// Misma tasa que el acelerometro: los dos llegan en el mismo paquete.
	success &= (imu.setDMPODRrate(DMP_ODR_Reg_Gyro, 1) == ICM_20948_Stat_Ok);
	success &= (imu.enableFIFO()  == ICM_20948_Stat_Ok);
	success &= (imu.enableDMP()   == ICM_20948_Stat_Ok);
	success &= (imu.resetDMP()    == ICM_20948_Stat_Ok);
	success &= (imu.resetFIFO()   == ICM_20948_Stat_Ok);

	if (!success) {
		DebugSerialPrintln("ERROR: Falló configurando FIFO/DMP");
		ledCtrl.SetBlink(0, 255, 0, maxBrightness, ledDmpErrorBlinkMs);
		return;
	}

	BiasStore store = configuracion::cargarBiasIMU();

	if (store.IsValid()) {
		DebugSerialPrintln("Calibración válida encontrada en Preferences");
		bool calOk = true;
		calOk &= (imu.setBiasGyroX(store.biasGyroX)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasGyroY(store.biasGyroY)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasGyroZ(store.biasGyroZ)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelX(store.biasAccelX) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelY(store.biasAccelY) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelZ(store.biasAccelZ) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassX(store.biasCPassX) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassY(store.biasCPassY) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassZ(store.biasCPassZ) == ICM_20948_Stat_Ok);

		if (calOk) {
			DebugSerialPrintln("Calibración restaurada correctamente");
		} else {
			DebugSerialPrintln("ADVERTENCIA: Falló al aplicar calibración");
		}
	} else {
		DebugSerialPrintln("ADVERTENCIA: No hay calibración válida en Preferences");
		DebugSerialPrintln("La IMU funcionará con valores por defecto");
	}

	imuAvailable = true;
	DebugSerialPrintln("IMU inicializada exitosamente");
	ledCtrl.SetSolid(0, 255, 0, maxBrightness);
	delay(imuReadyLedMs);
	ledCtrl.SetOff();
}

//******************************************************************************
// Lee el yaw del DMP y actualiza las globales yaw e imuGravity.
//
// Es la unica fuente de orientacion inercial del firmware. El ciclo lee cada
// imuReadInterval, mas lento que el DMP, asi que cada llamada vacia todos los
// paquetes pendientes (hasta imuMaxFifoPacketsPerRead) y se queda con el mas
// reciente. No se usa resetFIFO() con el DMP activo: deja paquetes partidos que
// corrompen las lecturas siguientes y congelan el yaw durante los giros.
//
// La tasa real del DMP esta sin medir: los comentarios viejos decian ~112 Hz,
// pero initializeDMP() de la biblioteca muestrea a 55 Hz y el ODR 1 la divide
// por dos. El registro de CONFIG|IMU_LOG la mide (seq contra t_us).
//
// Con el registro prendido, cada paquete con giroscopio se anota con el
// acelerometro del mismo paquete (o el ultimo) y, al final, los pulsos de los
// encoders. Todas las muestras de un vaciado llevan el mismo micros().
//******************************************************************************
void LeerYaw() {
	if (!imuAvailable) {
		return;
	}

	icm_20948_DMP_data_t data;
	bool gotQuaternion = false;
	double q1 = 0, q2 = 0, q3 = 0;
	const uint32_t vaciadoUs = micros();

	for (int packet = 0; packet < imuMaxFifoPacketsPerRead; packet++) {
		imu.readDMPdataFromFIFO(&data);

		if ((imu.status != ICM_20948_Stat_Ok) &&
		    (imu.status != ICM_20948_Stat_FIFOMoreDataAvail)) {
			if (imu.status != ICM_20948_Stat_FIFONoDataAvail) {
				DebugSerialPrintf("Error leyendo FIFO: %d\n", imu.status);
			}
			break;
		}

		if ((data.header & DMP_header_bitmap_Quat6) > 0) {
			q1 = ((double)data.Quat6.Data.Q1) / dmpQuaternionScale;
			q2 = ((double)data.Quat6.Data.Q2) / dmpQuaternionScale;
			q3 = ((double)data.Quat6.Data.Q3) / dmpQuaternionScale;
			gotQuaternion = true;
		}

		if ((data.header & DMP_header_bitmap_Accel) > 0) {
			float accX = (float)data.Raw_Accel.Data.X / conversionFactor;
			float accY = (float)data.Raw_Accel.Data.Y / conversionFactor;
			float accZ = (float)data.Raw_Accel.Data.Z / conversionFactor;
			imuGravity = sqrt(accX * accX + accY * accY + accZ * accZ);
		}

		if (registroImu.activo) {
			AnotarPaqueteImu(data, vaciadoUs);
		}

		if (imu.status != ICM_20948_Stat_FIFOMoreDataAvail) {
			break;
		}
	}

	if (registroImu.activo) {
		noInterrupts();
		long odoL = movement.odoLeft;
		long odoR = movement.odoRight;
		interrupts();
		if (registroImu.Lleno()) {
			EnviarRegistroImu();
		}
		registroImu.AgregarEncoders(vaciadoUs, odoL, odoR);
	}

	if (gotQuaternion) {
		// El redondeo de Q30 puede dejar la suma apenas sobre 1: sin el max,
		// sqrt devuelve NaN y el yaw queda envenenado hasta el reinicio.
		double q0 = sqrt(max(0.0, 1.0 - ((q1 * q1) + (q2 * q2) + (q3 * q3))));
		double sinYawTerm = +2.0 * (q0 * q3 + q1 * q2);
		double cosYawTerm = +1.0 - 2.0 * (q2 * q2 + q3 * q3);
		yaw = fmod(-atan2(sinYawTerm, cosYawTerm) * RAD_TO_DEG + yawFrameOffsetDeg,
		           360.0);
		DebugSerialPrintf("Yaw actual: %.2f°\n", yaw);
	}
}

//******************************************************************************
// Propaga el EKF un paso con el giro de la IMU y lo recorrido por los encoders.
//
// Se llama en cada lectura de la IMU. El paso de tiempo es el real medido con
// millis(), no el nominal, porque el termino de tiempo de Q tiene que medir
// segundos y no llamadas. El avance sale de los acumuladores CRUDOS de la ISR
// (odoLeft/odoRight), que nadie resetea: los del lazo de control se ponen en
// cero entre instrucciones y no ven el avance por inercia ni el de
// SEARCH_APPROACH. Los encoders son de cuadratura con signo, asi que un
// retroceso da un delta negativo y se respeta tal cual; en un giro las ruedas
// van en sentidos opuestos y el promedio da ~0, por eso no hace falta filtrar
// por estado. La historia de estas decisiones esta en el commit adf3895.
//******************************************************************************
void EkfTick() {
	static bool yawInit = false;
	static float prevYaw = 0;
	static long prevOdoLeft = 0;
	static long prevOdoRight = 0;
	static unsigned long prevTickMs = 0;

	unsigned long nowMs = millis();
	if (!yawInit) {
		prevYaw = yaw;
		prevTickMs = nowMs;
		prevOdoLeft = movement.odoLeft;
		prevOdoRight = movement.odoRight;
		yawInit = true;
		return;
	}

	float dtS = (nowMs - prevTickMs) * secondsPerMillisecond;
	prevTickMs = nowMs;

	float dYaw = yaw - prevYaw;
	if (dYaw > 180.0f) {
		dYaw -= 360.0f;
	}
	if (dYaw < -180.0f) {
		dYaw += 360.0f;
	}
	prevYaw = yaw;

	long currentOdoLeft = movement.odoLeft;
	long currentOdoRight = movement.odoRight;
	float travelledMm = ((currentOdoLeft - prevOdoLeft) * millimetersPerPulseLeft +
	                     (currentOdoRight - prevOdoRight) * millimetersPerPulseRight) * 0.5f;
	prevOdoLeft = currentOdoLeft;
	prevOdoRight = currentOdoRight;

	ekf.Predict(travelledMm, dYaw * yawScale, dtS);
}

//******************************************************************************
// Anota en el registro un paquete del FIFO del DMP (solo con CONFIG|IMU_LOG|1).
//
// Cada paquete con giroscopio es una muestra; el acelerometro va del mismo
// paquete si vino, si no el ultimo (y la muestra lo marca). El sesgo que
// estima el DMP se anota una vez por lote. Si el lote se lleno, lo manda antes.
//
// @param data Paquete recien leido.
// @param vaciadoUs micros() del vaciado del FIFO al que pertenece.
//******************************************************************************
void AnotarPaqueteImu(const icm_20948_DMP_data_t &data, uint32_t vaciadoUs) {
	bool accelNuevo = (data.header & DMP_header_bitmap_Accel) > 0;
	if (accelNuevo) {
		registroAccel[0] = data.Raw_Accel.Data.X;
		registroAccel[1] = data.Raw_Accel.Data.Y;
		registroAccel[2] = data.Raw_Accel.Data.Z;
	}
	if ((data.header & DMP_header_bitmap_Gyro) == 0) {
		return;
	}
	if (registroImu.Lleno()) {
		EnviarRegistroImu();
	}
	const int16_t giro[3] = {data.Raw_Gyro.Data.X, data.Raw_Gyro.Data.Y,
	                         data.Raw_Gyro.Data.Z};
	registroImu.AgregarMuestra(vaciadoUs, registroAccel, giro, accelNuevo);
	if (registroSesgoPendiente) {
		const int16_t sesgo[3] = {data.Raw_Gyro.Data.BiasX,
		                          data.Raw_Gyro.Data.BiasY,
		                          data.Raw_Gyro.Data.BiasZ};
		registroImu.AgregarSesgo(vaciadoUs, sesgo);
		registroSesgoPendiente = false;
	}
}

//******************************************************************************
// Manda a la Base el lote abierto del registro de IMU y encoders.
//
// Sin Base conocida el lote se descarta (no hay a quien mandarlo y el buffer se
// llenaria). Un mensaje por lote, de menos de 1024 bytes.
//******************************************************************************
void EnviarRegistroImu() {
	// static: se llama desde LeerYaw y 1 KB pesa en la pila del loop.
	static char mensaje[1024];
	int n = registroImu.Armar(robotID.c_str(), mensaje, sizeof(mensaje), millis());
	registroSesgoPendiente = true;
	if (n <= 0) {
		return;
	}
	auto base = robots.find("Base");
	if (base == robots.end() || base->second == IPAddress(0, 0, 0, 0)) {
		return;
	}
	SendMessage(base->second, mensaje);
}
