# Control difuso de posición de un motor DC con encoder

Programa de Arduino que lleva el eje de un motorreductor DC a un ángulo pedido y lo deja quieto. El controlador es difuso, de 25 reglas (5 × 5), y calcula el PWM a partir del error de posición y de la velocidad del eje.

La explicación paso a paso, con figuras, está en la guía [Control difuso de posición de un motor DC para un brazo robótico](https://scientiarobotica.com/brazo-robotico).

## Qué hace

- Lee un encoder de cuadratura en los cuatro flancos y calcula posición y velocidad cada 3 ms.
- Calcula el PWM con un controlador difuso Sugeno de orden cero: cada regla entrega un PWM fijo y la salida es el promedio ponderado de las reglas activas.
- Apaga el motor junto al destino con una zona de reposo con histéresis.
- Corrige los últimos pulsos con golpes de par, que son pulsos de PWM cortos (comando `cp`, apagado al arrancar).
- Protege el motor: corta si empuja sin avanzar y corta si el error crece en vez de bajar.

En control, este difuso equivale a un controlador proporcional-derivativo no lineal. La no linealidad es la que resuelve la fricción: empuja a fondo lejos del destino, empuja con un PWM mínimo que vence la fricción cerca de él y se apaga dentro de la zona de reposo.

## Piezas con las que se probó

| Pieza | Detalle |
|---|---|
| Placa | Arduino Mega 2560 |
| Puente H | BTS7960 (IBT-2), con R_EN y L_EN unidos a VCC |
| Motor | Motorreductor de 12 V y 37 mm, reducción 270:1 |
| Encoder | Hall de dos canales en el eje del motor, 64 pulsos por vuelta del motor en cuadratura |

Con esas piezas el eje de salida da 17 280 pulsos por vuelta: 48 pulsos por grado.

## Conexiones

| Señal | Pin del Mega |
|---|---|
| Encoder, canal A | 2 |
| Encoder, canal B | 3 |
| RPWM del BTS7960 (sube la posición) | 12 |
| LPWM del BTS7960 (baja la posición) | 11 |

## Uso

1. Abrir `ControlFuzzy1MotorDC/ControlFuzzy1MotorDC.ino` en el IDE de Arduino, elegir la placa Arduino Mega 2560 y subir el programa.
2. Abrir el monitor serie a 115200 baudios, con salto de línea.
3. Escribir un destino y pulsar ENTER.

| Comando | Acción |
|---|---|
| `90g`, `-45g` | Ir a un ángulo, en grados |
| `1440` | Ir a una posición, en pulsos |
| `r15g`, `r-500` | Avanzar o retroceder desde la posición actual |
| `z`, `p` | Poner el cero en la posición actual; mostrar la posición |
| `cp` | Activar o desactivar los golpes de par |
| `m`, `?` | Tiempo de cálculo del lazo; lista completa de comandos |

## Primera prueba: comprobar el sentido de giro

Si RPWM y LPWM están cruzados, o el encoder cuenta al revés, el lazo realimenta al revés y el motor se aleja del destino en vez de acercarse.

1. Hacer la primera prueba con el eje libre, sin eslabón ni topes.
2. Pedir un movimiento corto, por ejemplo `r200`.
3. Si el eje se aleja, cortar la alimentación del motor y cruzar RPWM con LPWM.

La protección de fuga apaga el motor cuando el error crece 720 pulsos, pero solo vigila durante un movimiento pedido. Por eso la primera prueba se hace con el eje libre.

## Adaptarlo a otro motor

Los conjuntos difusos están en unidades físicas: pulsos, pulsos por segundo y PWM. Con otro motor, otro encoder u otra reducción hay que volver a calcularlos. Todos los valores están en la sección «1. Ajustes» y en la sección «4. Difuso 5x5» del programa.

### Lo que se calcula

| Constante | Valor original | Cómo se obtiene |
|---|---|---|
| `PULSOS_VUELTA` | 17 280 | Pulsos del encoder por vuelta del motor, contando los cuatro flancos, por la reducción |
| `GRADOS_POR_PULSO`, `LIMITE_MAX`, `VEL_MAX_PPS` | usan 17 280 | El número 17 280 está escrito también en estas tres líneas: se cambia en las cuatro |
| `LIMITE_MAX` | ±10 vueltas | Con topes mecánicos, el recorrido real del eje |
| `FRAC_PWM` | 0,30 | Parte del voltaje de la batería que se permite aplicar al motor |

### Lo que se mide en el motor

| Constante | Valor original | Qué representa | Punto de partida |
|---|---|---|---|
| `PWM_PS5` | 170 | El empuje pequeño, cerca del destino | Medir el PWM mínimo que arranca el eje desde quieto en cada sentido y usar de 1,4 a 2 veces el mayor. En el motor original el arranque es de 100 a 120 |
| `D5_X` (±3000, ±800) | p/s | Velocidad «grande» y «pequeña» | La grande, cerca de la velocidad que alcanza el eje con el PWM máximo. La pequeña, la cuarta parte |
| `E5_GRANDE` | 400 pulsos | Distancia a la que el controlador deja de empujar a fondo | La distancia que recorre el eje en unos 0,13 s a su velocidad máxima. Si el eje se pasa del destino, se aumenta |
| `E5_X` (±3, ±4), `TOL_ENTRA` 4, `TOL_SALE` 8 | pulsos | Zona de reposo | Cerca de 1/16 de vuelta del motor. Con menos, el eje oscila alrededor del destino |
| `VEL_QUIETA_PPS` | 200 p/s | Velocidad bajo la cual el eje se considera quieto | En proporción a la velocidad máxima |
| `FUGA_PULSOS` | 720 | Cuánto puede crecer el error antes de apagar | Unos 15° del eje de salida |

Los puntos de partida salen de la relación entre los valores originales y lo medido en el motor original. No son una regla general: después de cambiarlos se prueba con giros cortos y se mira el sobrepaso y el error final.

### Golpes de par

La escalera de golpes (`P44_LA`, `P44_LT` y las demás constantes `P44_`) está medida para el motor original. Con otro motor se deja apagada (`cp`) hasta repetir la medición con el comando `y A t n`, que da golpes de prueba y muestra cuántos pulsos movió cada uno.

### Otra placa u otros pines

El programa está escrito para el Arduino Mega 2560 y usa registros del microcontrolador:

- La interrupción del encoder lee el puerto E (`PINE`, bits `PE4` y `PE5`, que son los pines 2 y 3). Con otros pines u otra placa se cambia esa lectura en `readEncoder()` y en `setup()`.
- El PWM sale del Timer1 por `OCR1A` (pin 11) y `OCR1B` (pin 12), a 4 kHz y con escala de 0 a 2000. Con otros pines hay que configurar otro temporizador en `pwmIniciar()` y `escribirPuente()`.
- La captura del comando `b` reserva 3,6 kB de RAM (`RAF_MAX`). En una placa con menos memoria se reduce.

## Límites

- El pulso se mide en el eje del motor. El juego del reductor no entra en esa medida: el eslabón puede moverse sin que el encoder lo registre.
- Algunos destinos quedan entre dos posiciones de reposo del motor y el eje termina en la más cercana.
- El controlador solo conoce el error y la velocidad. No conoce la carga ni la postura de un brazo. Para sostener un eslabón contra la gravedad el programa tiene el término `K_GRAVEDAD`, apagado: antes de activarlo hay que sacarlo del corte por zumbido, o el corte soltaría el brazo a los 0,3 s.
- El corte por zumbido no se rearma con un destino nuevo.
- El freno en corto solo actúa por encima de 200 p/s.
- La cabecera del programa nombra carpetas y archivos de trabajo que no forman parte de este repositorio.

## Licencia

MIT. El texto está en el archivo `LICENSE`.
