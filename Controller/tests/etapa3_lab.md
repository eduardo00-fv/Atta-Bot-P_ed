# Etapa 3 (módulo `movimiento`): qué probar en el lab

En la PC ya está comparado todo lo que se puede: el sketch entero, con hardware
falso, manda los mismos mensajes antes y después de los commits que solo
reordenan, y `correr.sh` cubre el arreglo de los comandos que cortan un giro.
Falta el robot: pines, interrupciones reales, LEDC e IMU.

**Orden:** primero validar `modulos-enjambre` (9ec89a3), que tiene su propia
lista pendiente (registro de IMU, cerca por esquinas, SAMPLE y DECIDE). Recién
después subir `etapa3-movimiento`. Si algo falla, así se sabe de cuál viene.

Un robot calibrado, con `CONFIG|DEBUG|1`:

| # | Qué | Cómo | Qué tiene que pasar | ✓ |
|---|---|---|---|---|
| 1 | Arranque | USB, `RESET` | Paso [3]: `Motores PWM: 20000Hz 11-bit ... OK`, frecuencia real cerca de 20000. PPR, balance y PID iguales que antes | |
| 2 | Motores y encoders | `SELFTEST` | Pulsos y sentido como con 9ec89a3 | |
| 3 | Movimiento | `MOVE\|500`, `MOVE\|-200`, `TURN\|90` cuatro veces, `TURN\|-200` | Errores como con 9ec89a3 | |
| 4 | **Cortar un giro** | `TURN\|180` y a mitad `CANCEL_CONGREGATION`; después `TURN\|90`. Repetir con `CLEAR_EVASION` | Frena enseguida, sin CHECK_OBSTACLE, y el segundo giro es de 90° (antes salía mal) | |
| 5 | Buscar viniendo de RANDOMW | `RANDOMW\|60` y a los 20 s `SEARCH_OBJECT\|rojo`; después `ABORT_NAV` | Empieza a patrullar sin un giro raro | |
| 6 | Evasión | `MOVE\|640` con una caja enfrente | Retrocede, rodea y retoma el resto | |
| 7 | Conducta nueva a mitad de una evasión | `MOVE\|640` con caja y, mientras evade, `GT\|x\|y` con otro obstáculo en el camino | Llega y evade el segundo | |
| 8 | Caída del WiFi | ruedas en el aire, `RANDOMW\|120`, apagar el AP 20 s | Frena y reconecta | |

Con `CONFIG|DEBUG|2` el detalle por paso tiene que salir con el formato de siempre.

## Medir el lazo de control (hallazgo 7)

`GET_STATUS` termina en `Lazo:(n=..,min=..,med=..,max=..,tarde=..%)`: cuánto
tardó de verdad cada paso, en ms, contra los 10 nominales (`tarde` = 15 ms o más).
Se cuenta desde `CONFIG|START` o `CONFIG|DEBUG|n`. Pedirlo con el robot quieto.

1. `CONFIG|DEBUG|0`, `MOVE|640`, `GET_STATUS`.
2. `CONFIG|DEBUG|0`, `RANDOMW|60`, `GET_STATUS`.
3. `CONFIG|DEBUG|2`, `MOVE|640`, `GET_STATUS` (el 18-12 dio mediana 14, máximo 28).

Si sin trazas `med` queda en 10-11, el hallazgo 7 no hace falta arreglarlo. Si
pasa de 11, usar el tiempo medido en la velocidad y en el PID, con prueba aparte.

## GT con un obstaculo en el camino

Antes, cada evasion durante un GT dejaba otro plan en la cola y el robot se
perdia. Solo esta visto en la PC y en Webots.

1. Una caja en la recta entre el robot y la meta, a mas de 300 mm de los dos.
2. `CONFIG|DEBUG|1` y `GT|x|y`.
3. Tiene que rodearla y llegar. En las lineas `READ: ... (quedan N)`, N no debe
   crecer con cada evasion: en Webots no paso de 5 (antes, 21 a 28).
