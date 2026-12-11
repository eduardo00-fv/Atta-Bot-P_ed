# Etapa 0, resultados del 2026-12-11 (lab)

Robot: Atta_1 (.101, chip 9C2BB5FC8AD4). Marcadores de 100 mm (la Base con
`marker_size_mm: 100` solo para hoy). Logs de serie en el scratchpad de la sesión.

| # | A (d42f176) | B (modulos-enjambre) |
|---|---|---|
| 1 Arranque | OK: [1]..[11] y SETUP COMPLETO, WiFi .101 RSSI -54. PPR 572.60, yaw 0.9996, IR C 2, k 1.50, WB 0/0/0 (sin calibrar), PID defaults 110/375/2.000, IMU sin calibración en Preferences || OK: arranque idéntico línea por línea a A (diff vacío salvo RSSI) |
| 2 Calibración = | (referencia) || OK: líneas de calibración idénticas a A |
| 3 OTA | A subido por USB. B desde A por OTA: OK al 2.º intento (el 1.º falló porque la laptop se había pasado a wTEC tras desenchufar el router) || OK: B→A y A→B por OTA (12:21-12:23). Si se encadenan dos OTA seguidas, la 2.ª falla con "Address already in use" hasta que el puerto 3233 sale de TIME-WAIT (~60 s): OTA.py usa un puerto local fijo |
| 4 Registro/UDP | OK: CONFIG\|SAVE\|1, STATUS completo en el ConsoleLog (11-12_11-07), Pos (420,501) vs EKF (422,502) | OK: igual, STATUS completo (11-12_11-57), Pos (639,479) = EKF (639,479); misma calibración en Cal |
| 5 Consola serie | serie OK (STATUS con ID -1 antes de registrar); la parte Base se probó solo con B || OK: serie y Base (STATUS en el ConsoleLog 11-12_11-57, t 1428.95). Ojo: GET_STATUS contesta a robots["Base"] (fijado por CONFIG\|START), no a red::remitente(); tras un RESET hay que mandar CONFIG\|START |
| 6 SELFTEST | 40 %: 0/0/0. 70 %: izq 1, der 5, ambas 1/0. 90 % (`SELFTEST\|100` recorta a 90): izq 256 (dyaw 43.8), der 622 (-101.7), ambas 988/1082 (-12.8). Con B comparar a 90 % | 90 %: izq 443 (dyaw 72.7), der 740 (-118.1), ambas 1037/1089 (-4.8). Ambas ≈ A; las ruedas solas más altas (pivote sobre una rueda, depende del piso y la posición) |
| 7 Movimiento | Cámara, desde (734,118,94.8°): MOVE 500 → 506 mm, deriva +7.3°; TURN 91.6/87.0/95.2/89.9 (suma 363.7); MOVE -500 → 506 mm, deriva -6.2°; final (779,125,99.6°). Log 11-12_11-07, t 305-348 s | Desde (579,175,94.5°): MOVE 500 → 508 mm, deriva +7.4°; TURN 87.7/93.6/91.3/89.5 (suma 362.1); MOVE -500 → 507 mm, deriva -5.7°. Igual que A. Log 11-12_11-57 |
| 8 NVS | OK: mismos valores con SAVE, RESET, líneas de calibración idénticas || OK: mismos valores con SAVE, RESET, calibración idéntica a A |
| 9 Sensores | COLOR_READ (patrón blanco, en la mesa): R=562 G=462 B=417 C=1298, 64x, 100 ms, prox=42. IR por GET_STATUS: C1 (prox 110) y L1 vistos; R nunca visto en GET_STATUS (el LED del módulo sí prende; IR der de Atta_1 ya defectuoso el 24-07) || COLOR_READ: R=400 G=330 B=266 C=890, 64x, 100 ms, prox=74 (otra distancia al patrón que con A). IR: C1 (prox 128); L y R no vistos en los 3 GET_STATUS (con A L salió recién al repetir) |
| 10 GT + EKF | GT\|1600\|800 x3 (t 1499, 1529, 1647 s): sin obstáculo llega a 48 mm en 15.5 s (camino 1046 mm); con obstáculo 16 mm en 46.5 s (2143 mm, 5 CHECK_OBSTACLE) y 11 mm en 27.6 s (1484 mm, 2). `--ekf`: corrección viva med 9 / p95 36 mm; deriva ≥1.5 s med 4 / p95 21 mm (n=89). Los máx de ~1.2 m son el robot llevado a mano a la mesa || GT\|1600\|800 x3 (t 355, 408, 445 s): 7 mm en 46.4 s (1831 mm, 4 CHECK_OBSTACLE), 42 mm en 28.6 s (1258 mm, 1), 20 mm en 21.3 s (1231 mm). Igual que A |
| 11 RANDOMW | 1.ª (t 1749): 658 mm en 10 s y quedó encajado en un hueco del borde (2136,612) ~110 s, sin CHECK_OBSTACLE (físico, no firmware). 2.ª (t 1884): 7.2 m en 124 s, 3 CHECK_OBSTACLE, frenazos de 20-30 s (81 mm) y 40-50 s (177 mm, centro) pero sale solo || Por un pegado doble (`1.RANDOMW|1201.RANDOMW|120`) el robot recibió RANDOMW de 1201 s (toInt corta en el punto). Desde t 526 camina evadiendo (13+ CHECK_OBSTACLE en ~285 s) sin trabarse |
| 12 Caída WiFi | 1.ª caída tras el arranque (router desenchufado, ruedas en el aire): FRENA y parpadea cian; al volver la red reconecta y retoma el RANDOMW. Es lo esperado del código de A: el arranque no pasó por "sin red" (conectó durante el setup), así que wifiConnecting estaba en false; el bug sale desde la 2.ª caída. No se repitió en A (lo cubre red_test) || OK: dos cortes seguidos del router durante el RANDOMW de 1201 s, sin reiniciar el robot, ruedas en el aire: FRENA y parpadea cian las DOS veces, y al volver la red reconecta y sigue caminando (observado; la laptop se pasó a wTEC y la Base no registró el intermedio; a t 1207 vuelve a recibir EKF_POSE y CHECK_OBSTACLE) |
| 13 Enjambre | | |

## Notas de hardware

- Solo con USB (batería apagada) Atta_1 entra en un ciclo: el CH340 se desconecta cada ~6 s.
- Con batería: el USB se cae una vez justo en el paso [3] (arranque del PWM de motores); el ESP32 sigue
  y termina el setup. Ruido/pico en el arranque de motores, no del firmware.
- Zona muerta mucho mayor que en julio: el 29-07 (a 1 kHz) la izq daba 482 pulsos al 65 % y 654 al 75 %;
  hoy (a 20 kHz) al 70 % casi nada. Sospecha: el puente H pierde fuerza a 20 kHz (L298/MX1508). Probar
  SELFTEST a 1 kHz en otro momento. A y B tienen los mismos 20 kHz: no afecta la comparación.

## Bugs de la Base vistos hoy (arreglar después, no son de la etapa 0)

- La búsqueda exige ver EXACTAMENTE `numRobots` marcadores (`AttaBot_Base.py:2249`): con 1 pedido y los
  marcadores 2 y 3 a la vista, se queda buscando para siempre y no registra a nadie.
- La respuesta a `GET_STATUS` no se imprime en la consola (solo queda en el ConsoleLog y en BASE.STATUS).

## Después de la etapa 0: arreglos 1 y 3 de la revisión (probados en Atta_1)

- **1, LED:** `red::vigilar()` devuelve `Volvio` una vez al reconectar y `WiFiStatus()` apaga el LED solo
  ahí (antes, en cada vuelta). `red_test` lo cubre. En el robot: `DECIDE|dmvd|rojo|verde|rojo|60` por serie,
  ruedas en el aire → LED rojo tenue fijo los 60 s y se apaga al terminar (antes se apagaba enseguida).
- **3, semilla:** borrado `randomSeed(ESP.getEfuseMac())`. Los 8 arranques del día con A y B esperaron
  1488 ms antes del WiFi; con el arreglo, tres reinicios dieron 508, 1177 y 533 ms.
- **5, tabla de estados del WiFi:** falso positivo de la revisión. La tabla tiene los 7 nombres (0-6) en el
  orden de `WiFiType.h` del core 3.3.11; 254 y 255 no se imprimen. Nada que arreglar.
- Efecto del 1 a decidir: el verde de OBJECT_FOUND ahora queda prendido hasta la próxima reconexión o
  reinicio.
