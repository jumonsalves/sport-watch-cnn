# RESWATCH · Reconocimiento de actividad física desde la muñeca

**Informe de Sistemas Embebidos** · Nombre 1, Nombre 2 y Nombre 3

¿Cómo distingue un reloj el reposo del ejercicio sin desplazamiento si en ambos casos el GPS indica **0 km/h**? En los registros de RESWATCH, el pulso medio fue de **69,0 latidos por minuto en reposo** y de **104,8 durante el ejercicio estático**. El reloj combina pulso y velocidad para distinguir reposo, caminata, trote, ciclismo y ejercicio estático.

El microcontrolador (MCU) **ESP32-S3** procesa las señales y reconoce la actividad en una placa de circuito impreso (PCB) propia. La estación basada en microprocesador (MPU), una **Orange Pi Zero 2W**, recibe las mediciones por Wi-Fi, permite controlar la pantalla del reloj y entrena la red neuronal con datos etiquetados por el usuario. Como el reloj ejecuta la inferencia localmente, puede seguir clasificando cuando pierde la conexión.

[Arquitectura](#1-arquitectura) · [Reloj](#2-reloj-y-procesamiento-de-señales) · [Datos e IA](#3-datos-propios-y-clasificación) · [Control inalámbrico](#4-telemetría-y-control-inalámbrico) · [Actualización](#5-reentrenamiento-y-actualización-del-modelo) · [Resultados](#6-resultados-y-alcance) · [Sustentación](#7-demostración-del-sistema)

## 1. Arquitectura

```mermaid
flowchart TB
    PPG["MAX30102<br/>Señal óptica"] -->|I²C 0| MCU["ESP32-S3 · PCB del reloj<br/>Filtrado e inferencia"]
    GPS["L80-R<br/>Velocidad y hora"] -->|UART 0| MCU
    TEMP["DS18B20<br/>Temperatura"] -->|1-Wire| MCU
    BTN["Botón BOOT"] -->|GPIO 0| MCU
    MCU -->|I²C 1| OLED["OLED SSD1306<br/>Lecturas y mensajes"]
    MCU <-->|"Wi-Fi · MQTT<br/>Telemetría y órdenes"| MQ
    API -.->|"Wi-Fi · HTTP<br/>Modelo binario"| MCU
    subgraph base["Orange Pi Zero 2W"]
        MQ["Mosquitto · 1883"] <--> API["FastAPI · 8000"]
        API <--> ML["Entrenador local<br/>Datos y modelos"]
        MQ <--> TERM["Terminal"]
    end
    API <-->|"WebSocket y HTTP"| WEB["Panel web"]
    classDef watch fill:#0f5c62,stroke:#0b4c51,color:#fff
    classDef server fill:#24496a,stroke:#19364f,color:#fff
    classDef peripheral fill:#edf8f7,stroke:#529e97,color:#164d50
    class MCU,OLED watch
    class MQ,API,ML,TERM server
    class PPG,GPS,TEMP,BTN peripheral
    style base fill:#f2f6fc,stroke:#7995b0,color:#19364f
```

**Figura 1.** El reloj envía mediciones y recibe órdenes por MQTT. La línea discontinua representa la transferencia del modelo por HTTP, iniciada por el ESP32-S3. Ambos protocolos usan la misma red Wi-Fi local.

| Etapa del curso | Pregunta de diseño | Evidencia |
| --- | --- | --- |
| Miniproyecto 1 · 30 % | ¿Cómo medir, etiquetar y clasificar con el mismo dispositivo? | [Montaje y pruebas del reloj](docs/infografia_miniproyecto1_reswatch.pdf), [grabador autónomo](firmware/tools/reswatch_dataset_recorder.cpp) y [red en C++](firmware/include/activity_nn.h) |
| Miniproyecto 2 · 30 % | ¿Cómo observar los sensores y actuar sobre la OLED a distancia? | [Arquitectura de comunicación](docs/infografia_miniproyecto2_reswatch.pdf), [panel web y control remoto](#4-telemetría-y-control-inalámbrico) y [monitor de terminal](orangepi/app/tui.py) |
| Proyecto final · 40 % | ¿Cómo entrenar en la Orange Pi y cambiar el modelo que ejecuta el reloj? | [Entrenador local](orangepi/app/trainer.py), [base de datos](orangepi/data/dataset_base.csv) y [ciclo de actualización](#5-reentrenamiento-y-actualización-del-modelo) |

## 2. Reloj y procesamiento de señales

### Montaje en PCB propia

La placa integra el ESP32-S3 soldado a mano, los botones de reinicio y arranque, y la conexión USB nativa para programación y diagnóstico. Una banda elástica mantiene el sensor óptico en contacto con la muñeca. Dos buses I²C independientes a 400 kHz separan la lectura continua del sensor de las transferencias de imagen a la pantalla.

| Componente | Conexión al ESP32-S3 | Función |
| --- | --- | --- |
| MAX30102 | I²C 0 · SDA 6, SCL 5 | Captura la señal óptica infrarroja del pulso. |
| Quectel L80-R | UART 0 · RX 44, TX 43 · 9600 bit/s | Entrega velocidad, hora y datos de calidad de la posición GPS. |
| DS18B20 | 1-Wire · GPIO 4 | Mide la temperatura del montaje a 10 bits. |
| OLED SSD1306 | I²C 1 · SDA 15, SCL 7 · `0x3C` | Muestra lecturas, actividad, confianza y mensajes en 128 × 64 píxeles. |
| Botón BOOT | GPIO 0 | Selecciona etiquetas durante la captura o cambia la vista durante el uso. |
| USB nativo | GPIO 19 y 20 · CDC | Permite programar el reloj, descargar datos y observar el diagnóstico. |

El receptor GPS cuenta con respaldo `V_BCKP` a 3,3 V y conexión para antena externa. El [firmware del reloj](#código-de-referencia) habilita el modo EASY del receptor y ajusta la hora a UTC−5 para Colombia. [PlatformIO](firmware/platformio.ini) configura el entorno Arduino, la memoria flash en modo DIO y el sistema de archivos LittleFS.

### Del reflejo infrarrojo al pulso

El MAX30102 registra las variaciones de luz reflejada asociadas al pulso, una técnica llamada fotopletismografía (PPG). La [utilidad de captura óptica](firmware/tools/max30102_raw_dump.cpp) permite observar la señal sin filtrar por USB. Durante el funcionamiento normal, el reloj la procesa en cuatro pasos.

1. **Adquisición.** El sensor promedia grupos de cuatro lecturas tomadas a 200 Hz. El ESP32-S3 recibe 50 muestras por segundo y procesa hasta 32 pendientes por vuelta del programa.
2. **Contacto y filtrado.** Si la señal infrarroja cae por debajo de 50 000, el firmware reinicia el estimador. Un filtro pasaaltos y dos pasabajos en cascada atenúan la deriva y el ruido fuera de la banda de interés de 0,5 a 2,5 Hz.
3. **Periodo del pulso.** Sobre las últimas 200 muestras (4 s), el programa calcula la autocorrelación para retardos de 17 a 67 muestras. Selecciona el máximo local más alto y exige una correlación de al menos 0,35 para actualizar el pulso.
4. **Conversión.** Una interpolación parabólica afina el retardo. La frecuencia en latidos por minuto se calcula como `60 × 50 / retardo`. Por ejemplo, una repetición cada 50 muestras corresponde a 60 lpm. El reloj admite valores entre 45 y 180 lpm y combina un 75 % de la estimación anterior con un 25 % de la nueva.

### Velocidad y temperatura

El reloj exige posición y velocidad válidas, al menos cinco satélites y una lectura de velocidad de como máximo 2 s de antigüedad. Cuando el receptor informa la dilución horizontal de precisión (HDOP), el límite es 2,8. El firmware asigna **0 km/h** si falla algún control o si la velocidad es inferior a 1,5 km/h. Así reduce la deriva en reposo, aunque una pérdida de señal también puede parecer ausencia de movimiento.

El DS18B20 inicia una conversión cada segundo. El programa atiende las demás tareas y recoge el resultado 200 ms después. Durante las pruebas del montaje se registraron entre 38,7 y 41,3 °C en reposo por el calentamiento de la placa. Por eso la temperatura se presenta como **lectura térmica del montaje** y queda fuera de la red neuronal.

### Ritmo de operación

| Tarea | Frecuencia nominal | Qué se actualiza |
| --- | ---: | --- |
| Lectura óptica | 50 Hz | Señal infrarroja |
| Estimación de pulso y telemetría | 5 Hz | Pulso y último valor disponible de cada variable |
| Refresco de la OLED | 4 Hz | Pantalla activa |
| Clasificación | 2 Hz | Ventana de pulso y velocidad |
| Temperatura y diagnóstico serie | 1 Hz | Lectura térmica y estado del sistema |

Los temporizadores del bucle principal permiten atender cada tarea a su ritmo. Dos mensajes de telemetría consecutivos pueden contener la misma predicción, ya que la transmisión es más frecuente que la inferencia.

## 3. Datos propios y clasificación

### Cómo se construyó la base

Para recoger ejemplos se utilizó un [firmware de grabación](firmware/tools/reswatch_dataset_recorder.cpp) independiente en la misma PCB, con los mismos sensores y sin conexión Wi-Fi. La persona que realizaba la actividad elegía la etiqueta antes de empezar. Este procedimiento permitió registrar recorridos sin llevar la Orange Pi.

1. En pausa, cada toque corto de **BOOT** recorre las cinco etiquetas sin guardar muestras.
2. Una pulsación de al menos 0,8 s inicia una cuenta regresiva de 3 s. Ese tiempo permite acomodar la muñeca antes de registrar la actividad.
3. Con contacto y pulso disponible, el grabador añade una fila cada 500 ms a `/dataset.csv` en LittleFS. Un toque detiene la captura y conserva los registros anteriores.
4. Por USB a 115 200 baudios, `INFO` muestra el número de filas y `DUMP` entrega el CSV. La depuración de las sesiones permitió separar las actividades y retirar transiciones antes de consolidar la base.

Cada fila conserva el tiempo desde el arranque (`t_ms`), el pulso (`hr_bpm`), la autocorrelación (`corr`), la temperatura (`temp_c`), la velocidad (`speed_kmh`), la validez del GPS (`gps_fix`) y la actividad elegida (`label`). Una correlación baja impide actualizar el pulso, pero el grabador puede conservar la última estimación mientras haya contacto.

Los archivos de [reposo y ejercicio estático](ml/datasets/data_rest_static_clean.csv) (1 130 filas), [caminata y ciclismo](ml/datasets/data_walk_bike_clean.csv) (2 024) y [trote](ml/datasets/data_run_clean.csv) (452) componen el [conjunto consolidado](ml/datasets/reswatch_dataset_5clases_clean.csv). Su contenido coincide byte por byte con la [base de la Orange Pi](orangepi/data/dataset_base.csv).

| ID | Etiqueta | Actividad | Filas | Ventanas | Pulso medio (lpm) | Velocidad media (km/h) |
| ---: | --- | --- | ---: | ---: | ---: | ---: |
| 0 | `rest` | Reposo | 612 | 121 | 69,0 | 0,00 |
| 1 | `walk` | Caminata | 737 | 146 | 95,1 | 3,58 |
| 2 | `run` | Trote | 452 | 89 | 102,8 | 9,05 |
| 3 | `bike` | Ciclismo | 1 287 | 256 | 106,3 | 20,64 |
| 4 | `static` | Ejercicio estático | 518 | 102 | 104,8 | 0,00 |
| | **Total** | | **3 606** | **714** | | |

Las medias se calcularon sobre las filas de cada clase. El trote y el ciclismo tienen pulsos medios cercanos, pero sus velocidades medias difieren en más de 11 km/h. En reposo y ejercicio estático ocurre lo contrario. Esta combinación explica por qué se conservaron las dos señales.

### De diez lecturas a cuatro entradas

El entrenamiento agrupa las filas por etiqueta, toma **10 muestras** por ventana y avanza **5 filas** entre ventanas consecutivas. A 2 Hz, cada ventana representa aproximadamente 5 s y comparte la mitad de sus muestras con la siguiente. En el reloj, la ventana avanza una muestra cada 500 ms para responder con mayor frecuencia.

La red recibe la media y la desviación estándar poblacional de cada señal. La media indica el nivel de esfuerzo o desplazamiento y la desviación resume cuánto varió durante la ventana.

| Primera ventana de `walk` en el CSV | Media | Desviación estándar |
| --- | ---: | ---: |
| Pulso (lpm) | 104,05 | 7,99 |
| Velocidad (km/h) | 4,399 | 0,585 |

Con esas diez filas, el vector de entrada es aproximadamente `[104.05, 7.99, 4.399, 0.585]`. El modelo reentrenado en la [prueba de software](#6-resultados-y-alcance) asignó a `walk` una confianza del **82,5 %**. Es el valor de la salida para esa ventana concreta. La exactitud del clasificador se calcula comparando muchas predicciones con sus etiquetas reales.

### Por qué una red de 4 → 16 → 16 → 5

El [cuaderno de entrenamiento inicial](ml/RESWATCH_IA_for_MCUs.ipynb) ajusta la escala de las cuatro entradas con `StandardScaler`. Restar la media del entrenamiento y dividir por su desviación evita que las diferencias de unidades entre pulso y velocidad dominen el cálculo.

| Capa | Operación | Pesos y sesgos |
| --- | --- | ---: |
| Oculta 1 | 4 entradas → 16 neuronas con ReLU | 80 |
| Oculta 2 | 16 entradas → 16 neuronas con ReLU | 272 |
| Salida | 16 entradas → 5 valores con softmax | 85 |
| **Total** | | **437** |

En este perceptrón multicapa (MLP), la función ReLU conserva los valores positivos y lleva los negativos a cero. Así, las capas pueden combinar pulso y velocidad de forma no lineal. Con solo 16 neuronas por capa, cada predicción requiere 400 multiplicaciones para los pesos de las tres capas densas. La salida softmax asigna un valor a cada clase y el firmware elige el mayor. La topología compacta permite ejecutar el cálculo directamente en C++.

El modelo inicial se entrenó con Keras, el optimizador Adam y parada temprana según la pérdida de validación. El cuaderno genera TensorFlow Lite y la cabecera [`activity_nn.h`](firmware/include/activity_nn.h). El reloj emplea la implementación C++ de la red, con los parámetros de normalización y los pesos en el mismo orden que en el entrenamiento.

### Qué ve el usuario

Mientras se forma la primera ventana, el reloj muestra `wait` y el avance de la captura. Al perder el pulso válido, borra la ventana y vuelve a esperar. La primera predicción se muestra inmediatamente. En adelante acepta un cambio si la confianza alcanza el 80 % o si la misma clase gana en dos evaluaciones consecutivas. Esta regla reduce los cambios breves de icono durante una transición.

## 4. Telemetría y control inalámbrico

La Orange Pi Zero 2W ejecuta Ubuntu ARM64 y dos servicios gestionados con [Docker Compose](#código-de-referencia). [Mosquitto](orangepi/mosquitto/config/mosquitto.conf) distribuye los mensajes MQTT por el puerto 1883. El servicio `telemetry-web` utiliza FastAPI para servir el panel y la API por el puerto 8000. También ejecuta el entrenador local y guarda las sesiones, las métricas y los modelos en `orangepi/data/`, que el contenedor monta en `/app/data`.

| Tópico MQTT | Dirección | Contenido |
| --- | --- | --- |
| `esp32/telemetry` | Reloj → estación | Cada 200 ms envía pulso, temperatura, velocidad, clase, confianza, origen y versión del modelo activo (`model_ver`). |
| `esp32/status` | Reloj o broker → clientes | El reloj publica `online` como estado retenido. Si la conexión se pierde, Mosquitto publica `offline` mediante el mecanismo de última voluntad de MQTT. |
| `esp32/cmd/oled` | Estación → reloj | Selección de pantalla, envío de texto o regreso a la vista activa. |
| `esp32/cmd/model` | Estación → reloj | Aviso con versión, ruta y tamaño del modelo aprobado. |

**Lectura de sensores.** FastAPI conserva los últimos 300 mensajes, aproximadamente un minuto a 5 Hz. Al abrir el panel, el navegador recibe ese historial y luego cada actualización por `/ws/dashboard`. Las gráficas muestran las últimas 150 muestras, unos 30 s, con promedios y valores puntuales. Se pueden ampliar, pausar, organizar en cuadrícula o lista y exportar los datos a CSV.

**Control del actuador.** Al elegir la segunda pantalla, el navegador envía `{"cmd":"screen","value":2}` a `POST /api/oled`. FastAPI valida la orden y la publica por MQTT. El ESP32-S3 la interpreta y dibuja el icono, la clase y la confianza en la OLED. La pantalla 1 reúne hora, pulso, actividad, velocidad o estado del GPS y temperatura. La orden `text` muestra un mensaje y `clear` recupera la vista activa. El botón BOOT también permite cambiar de vista o cerrar el mensaje.

Además del navegador, el [monitor de terminal](orangepi/app/tui.py) presenta tres gráficas y la predicción, con teclas para actuar sobre la OLED. El [script de consola](orangepi/oled_cli.sh) publica las mismas órdenes desde la Orange Pi. La confirmación visual en el reloj permite comprobar el recorrido completo de una orden.

## 5. Reentrenamiento y actualización del modelo

La Orange Pi entrena la red con las sesiones etiquetadas y el ESP32-S3 ejecuta el modelo aprobado. **La actualización inalámbrica reemplaza los pesos, los sesgos y los parámetros de normalización.** El código C++ que realiza la inferencia y la estructura de las capas permanecen en el firmware.

```mermaid
sequenceDiagram
    participant W as Panel web
    participant P as Orange Pi
    participant E as ESP32-S3
    W->>P: Iniciar grabación etiquetada
    E-->>P: Telemetría MQTT
    W->>P: Detener y guardar
    Note over P: Entrenar y evaluar<br/>por horario o a petición
    alt Modelo aprobado
        P-->>E: MQTT · versión, ruta y tamaño
        E->>P: HTTP GET /api/model/latest.bin
        P-->>E: Binario de 1 796 bytes
        Note over E: Verificar el binario,<br/>activarlo y guardarlo
        E-->>P: Telemetría con la versión activa
        P-->>W: Mostrar ambas versiones
    else Modelo rechazado
        P-->>W: Mostrar el motivo del rechazo
    end
```

**Figura 2.** La estación compara la versión que aprobó con la que el reloj reporta en la telemetría. Esta última permite comprobar qué modelo está activo después de la descarga.

### Captura supervisada y programación

Desde el panel se elige la actividad real y se inicia una sesión. El servidor toma mensajes con pulso positivo separados al menos 480 ms, con una frecuencia objetivo de 2 Hz. La etiqueta procede del usuario, de modo que una predicción equivocada del reloj no se convierte automáticamente en una etiqueta de entrenamiento.

Al detener la sesión, el servidor añade las filas a `dataset_extra.csv`. También permite descartar la última sesión. La [base original](orangepi/data/dataset_base.csv) permanece intacta y el [entrenador](orangepi/app/trainer.py) combina ambas fuentes en cada entrenamiento.

- **Primer arranque.** Si existe la base y falta `model_latest.bin`, el servidor inicia el entrenamiento.
- **Modo periódico.** El usuario elige 15 minutos, 1 hora, 6 horas o 24 horas. El servidor comprueba cada 20 s si venció el intervalo desde la última aprobación, hay al menos 10 filas nuevas y el entrenador está libre.
- **Modo manual.** El intervalo cero desactiva la programación. El botón **Reentrenar y Enviar a ESP32** permite iniciar una evaluación sin esperar al intervalo ni exigir filas nuevas.

### Entrenamiento y aceptación

El entrenador requiere las cinco clases y un mínimo de 50 ventanas. Reserva el 20 % para prueba mediante una división estratificada y utiliza el 20 % del conjunto restante para la validación interna. Ajusta un `MLPClassifier` de dos capas de 16 neuronas con ReLU, Adam, tasa de aprendizaje inicial de 0,005 y hasta 400 iteraciones. La parada temprana limita el entrenamiento si la validación deja de mejorar.

La base contiene casi tres veces más ventanas de ciclismo que de trote. Para reducir la influencia de las clases más frecuentes, cada ejemplo de la clase `c` recibe el peso `√(N / (5 × n_c))`, donde `N` es el total de ventanas de entrenamiento y `n_c` las de esa clase.

| Criterio de aceptación | Umbral | Finalidad |
| --- | ---: | --- |
| Exactitud global | ≥ 85 % | Exigir un nivel mínimo de aciertos en prueba. |
| F1 de cada clase | ≥ 0,78 | Evitar que los aciertos de las clases frecuentes oculten fallos en otra actividad. |
| Caída de exactitud frente al modelo vigente | ≤ 3 puntos porcentuales | Limitar la pérdida de rendimiento cuando ya existe una versión aprobada. |

El F1 combina la precisión de las predicciones de una clase y la proporción de sus ejemplos reales que se recuperan. Si el candidato falla algún criterio, se conserva el modelo anterior. Si se aprueba, el entrenador incrementa la versión, escribe `model_vN.bin` y `model_latest.bin` y guarda las métricas en `ml_state.json`.

### Transferencia y activación en el reloj

La Orange Pi publica un aviso breve por MQTT. Por ejemplo, `{"ver":2,"url":"/api/model/latest.bin","size":1796}` indica al reloj dónde solicitar el archivo por HTTP. Esta separación permite volver a anunciar una versión ya entrenada mediante **Reenviar último .bin**.

| Contenido del archivo | Cálculo | Bytes |
| --- | --- | ---: |
| Cabecera | Identificador `0x52574D4C`, versión, cantidad de valores y CRC32 | 16 |
| Normalización | 4 medias y 4 escalas en `float32` | 32 |
| Red neuronal | 437 pesos y sesgos en `float32` | 1 748 |
| **Tamaño total** | **16 + 445 × 4** | **1 796** |

El ESP32-S3 verifica el tamaño, el identificador y el número de valores del archivo. Luego calcula el CRC32 sobre la versión, el conteo y los parámetros, y lo compara con el de la cabecera. Solo si las comprobaciones coinciden sustituye el modelo en RAM. Si LittleFS está disponible, guarda `/model.bin` para el siguiente arranque. Si al iniciar no encuentra un archivo válido, carga la red de respaldo de `activity_nn.h`.

La OLED anuncia la actualización y el reloj vuelve a publicar su versión en `model_ver`. El cambio se aplica sin recompilar ni reiniciar el ESP32-S3.

## 6. Resultados y alcance

### Mediciones del prototipo

La [validación del primer miniproyecto](docs/infografia_miniproyecto1_reswatch.pdf) reportó **52 de 52 ventanas válidas** de pulso. Frente a un reloj de referencia que marcaba 60 lpm, RESWATCH obtuvo **63,2 ± 2,75 lpm**, una diferencia media de +3,2 lpm en ese ensayo. El análisis espectral identificó una frecuencia principal de 1,040 Hz, equivalente a 62,4 lpm.

La infografía también registra **21–26 µs por inferencia** en el ESP32-S3. Ese tiempo corresponde al cálculo neuronal. Al ponerse el reloj, primero deben acumularse 4 s de señal óptica y después diez lecturas válidas para clasificar. Una vez completa la ventana, el reloj puede actualizar la decisión cada medio segundo.

### Evaluación de los dos modelos

Para este informe se reprodujo la evaluación en un PC con los 3 606 registros originales, sin sesiones adicionales. Se reconstruyó la división del cuaderno para evaluar los pesos guardados en C++ y se ejecutó `trainer.py` con Python 3.14.3 y scikit-learn 1.10.0. Ambos procedimientos usaron la semilla 42.

| Modelo evaluado | División de las 714 ventanas | Aciertos en prueba | Exactitud | F1 mínimo |
| --- | --- | ---: | ---: | ---: |
| Red inicial de `activity_nn.h` | 428 de entrenamiento, 143 de validación y 143 de prueba | 139/143 | 97,2 % | 0,882 |
| Red generada por `trainer.py` | 571 para ajuste y validación interna, 143 de prueba | 137/143 | 95,8 % | 0,857 |

**Matriz de confusión del modelo reentrenado.** Cada fila representa la etiqueta real y cada columna de actividad, la predicción. La diagonal reúne los aciertos.

| Actividad real | Reposo | Caminata | Trote | Ciclismo | Estático | F1 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Reposo | **24** | 0 | 0 | 0 | 0 | 0,980 |
| Caminata | 0 | **29** | 0 | 0 | 0 | 0,967 |
| Trote | 0 | 2 | **15** | 1 | 0 | 0,857 |
| Ciclismo | 0 | 0 | 2 | **49** | 0 | 0,970 |
| Ejercicio estático | 1 | 0 | 0 | 0 | **20** | 0,976 |

El modelo superó los umbrales de exactitud y F1 en su primer entrenamiento. **Cinco de los seis errores involucraron el trote.** Dos ventanas de trote se clasificaron como caminata y una como ciclismo. Otras dos de ciclismo se clasificaron como trote. En el error restante, una ventana de ejercicio estático con pulso medio de 84,6 lpm y velocidad cero se clasificó como reposo.

<details>
<summary><strong>Cómo reproducir el entrenamiento de la segunda fila</strong></summary>

Este fragmento se ejecuta en Python desde la raíz del repositorio con NumPy y scikit-learn instalados. La copia temporal aísla la prueba de las sesiones y versiones guardadas en la estación. El resultado incluye la exactitud, el F1 por clase y el tamaño del archivo generado.

```python
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
from orangepi.app.trainer import ModelTrainer

with TemporaryDirectory() as carpeta:
    destino = Path(carpeta)
    copyfile("orangepi/data/dataset_base.csv", destino / "dataset_base.csv")
    entrenador = ModelTrainer(destino)
    print(entrenador.train())
```

</details>

### Compatibilidad entre el entrenador y el firmware

En una prueba aislada en PC se compilaron las funciones C++ de lectura e inferencia del reloj. El lector aceptó el archivo de 1 796 bytes que generó el entrenador y reprodujo los 137 aciertos de la prueba. Rechazó tanto una copia truncada como otra con un byte alterado. En ambos casos se conservaron las predicciones del modelo activo.

### Comprobación en las tarjetas

En la Orange Pi se observaron los controles de grabación y entrenamiento en el panel web. La consulta `GET /api/ml/status` respondió con `200 OK`. En el reloj, la OLED mostró `v1` y la telemetría recibida en la Orange Pi incluyó el campo `model_ver`. Estas observaciones confirman que la estación puede consultar el estado del entrenador y recibir la versión del modelo que ejecuta el reloj.

### Cómo interpretar los resultados

Las dos particiones de prueba contienen ejemplos diferentes. Además, el entrenamiento forma las ventanas antes de dividirlas. En la evaluación del entrenador, **135 de las 143 ventanas de prueba** comparten cinco filas con alguna ventana del grupo de ajuste y validación. Al agrupar por clase también se pueden unir registros separados por pausas.

Estas cifras describen el reconocimiento dentro de la base disponible. La diferencia entre 97,2 % y 95,8 % no permite establecer cuál modelo generaliza mejor a personas o sesiones nuevas. La evaluación en PC cubrió el entrenamiento, la lectura del archivo y la inferencia. Para comprobar la transferencia por Wi-Fi y la persistencia del modelo hay que observar un cambio de versión en el reloj y verificar que se conserva tras reiniciarlo.

## 7. Demostración del sistema

La demostración sigue el recorrido de los datos desde la muñeca hasta la Orange Pi y termina con la activación de un modelo nuevo en el reloj.

| Prueba | Acción | Resultado esperado |
| --- | --- | --- |
| Adquisición e inferencia | Colocar el reloj, observar la ventana de la pantalla 2 y retirar el sensor de la muñeca. | Con contacto aparece la actividad. Al perderlo, la ventana se reinicia y vuelve a `wait`. |
| Telemetría | Comparar el pulso y la temperatura de la OLED con el panel web. | El panel recibe las mediciones, muestra su evolución y señala el estado del enlace. |
| Actuación remota | Elegir la pantalla 2, enviar `PRUEBA MPU` y pulsar **Quitar texto**. | La OLED muestra la actividad, después el mensaje y finalmente la vista anterior. |
| Entrenamiento periódico | Registrar al menos diez filas nuevas con la etiqueta real, detener la grabación y seleccionar un intervalo de 15 minutos. | Una vez cumplido el periodo, el panel informa si se aprobó el candidato y muestra las métricas o el motivo del rechazo. |
| Actualización y persistencia | Tras aprobar una versión nueva, observar la OLED, comparar las versiones del panel y reiniciar el reloj. | El ESP32-S3 anuncia la actualización y, si la escritura fue correcta, recupera la misma versión al arrancar. |

**Cómo confirmar el cambio de modelo.** Tanto la red de respaldo como el primer modelo generado en la estación pueden identificarse como `v1`. Conviene registrar la versión inicial y observar una transición, por ejemplo de `v1` a `v2`, junto con el aviso de la OLED y la nueva versión en la telemetría.

<details>
<summary><strong>Comprobación y control desde la terminal de la Orange Pi</strong></summary>

Con los servicios en ejecución, el primer comando consulta el estado del entrenador y el segundo escucha un mensaje de telemetría durante un máximo de diez segundos.

```bash
curl -i http://localhost:8000/api/ml/status
docker exec telemetry-mosquitto mosquitto_sub -t esp32/telemetry -C 1 -W 10
```

En la respuesta de la API, `model_ver` identifica el último modelo aprobado por la Orange Pi y `esp32_model_ver` corresponde al último valor recibido del reloj. En el mensaje MQTT, `model_ver` identifica el modelo activo en el ESP32-S3.

Desde la raíz del proyecto en la Orange Pi se puede abrir el monitor de terminal.

```bash
cd orangepi
docker compose exec telemetry-web python tui.py
```

El panel se abre en `http://<IP_ORANGE_PI>:8000`. En la terminal, `1` y `2` cambian de vista, `t` permite enviar texto, `c` lo retira, `p` pausa las gráficas y `q` cierra el monitor. Desde la misma carpeta también se puede controlar la OLED por consola.

```bash
bash oled_cli.sh screen 2
bash oled_cli.sh text "PRUEBA MPU"
bash oled_cli.sh clear
```

</details>

## Conclusiones

El prototipo permitió estudiar qué aporta cada sensor a la clasificación. La velocidad separa actividades con pulsos similares, mientras que el pulso ayuda a distinguir dos estados sin desplazamiento. El trote fue la clase más difícil de reconocer en la prueba del modelo reentrenado.

La división de tareas permite mantener la clasificación en el reloj y reservar el entrenamiento para la Orange Pi. Al conservar la misma estructura de red en ambas tarjetas, una actualización de **1 796 bytes** basta para cambiar cómo se clasifican las próximas ventanas. La versión que devuelve el reloj permite distinguir entre aprobar un modelo en la estación y activarlo en el dispositivo.

### Código de referencia

El informe documenta RESWATCH en el commit `bd803fb`. Desde la raíz del repositorio se pueden consultar el firmware, el servidor, el panel web y la configuración de los servicios con los siguientes comandos.

```bash
git show bd803fb:firmware/src/main.cpp
git show bd803fb:orangepi/app/main.py
git show bd803fb:orangepi/app/static/index.html
git show bd803fb:orangepi/docker-compose.yml
```
