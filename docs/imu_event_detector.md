# Detección software de eventos del MPU6050

## 1. Objetivo y ubicación

El módulo `imu_event_detector` detecta tres eventos a partir de las muestras del MPU6050:

- **FREE_FALL**: caída libre.
- **MOTION**: movimiento sostenido.
- **IMPACT**: impacto o aceleración elevada.

La implementación está en:

- `src/sensors/imu/imu_event_detector.h`
- `src/sensors/imu/imu_event_detector.c`

El detector no accede directamente al sensor, a la FSM, a los LED ni a los contadores. Procesa muestras que recibe del procesador IMU y devuelve una máscara de bits.

## 2. Interfaz

La cabecera `imu_event_detector.h` define los eventos como bits independientes:

```c
typedef enum {
    IMU_EVENT_NONE      = 0,
    IMU_EVENT_FREE_FALL = 1u << 0,
    IMU_EVENT_MOTION    = 1u << 1,
    IMU_EVENT_IMPACT    = 1u << 2,
} imu_event_t;

typedef uint8_t imu_event_mask_t;

void event_detector_init(void);

imu_event_mask_t event_detector_process(
    const imu_data_t *accel,
    const imu_data_t *corrected_gyro,
    int64_t timestamp_ms);
```

`accel` contiene aceleraciones en m/s²; `corrected_gyro` contiene velocidades angulares corregidas en grados/s; `timestamp_ms` es una marca temporal monotónica en milisegundos. La función devuelve los eventos que se han activado en esa muestra. Como los eventos son bits independientes, se pueden combinar en una misma máscara.

El procesador IMU expone la siguiente interfaz en `src/sensors/imu/imu_processor.h`:

```c
void imu_processor_init(void);

imu_event_mask_t imu_processor_process(
    const imu_data_t *imu,
    const imu_data_t *corrected_imu,
    int64_t now_ms);
```

`imu_processor_process()` llama a `event_detector_process()` y devuelve la máscara al servicio IMU. También distribuye los eventos a los módulos de la rama integrada, como se explica en la sección 5.

## 3. Umbrales de detección

La magnitud de aceleración se calcula como:

```text
|a| = sqrt(ax² + ay² + az²)
```

La magnitud del giroscopio se calcula como:

```text
|gyro| = sqrt(gx² + gy² + gz²)
```

Los umbrales implementados son:

| Evento | Condición | Persistencia |
|---|---|---:|
| FREE_FALL | `|a| < 0,20 g` | 100 ms |
| MOTION | `abs(|a| - 1 g) > 0,30 g` **o** `|gyro| > 25 °/s` | 500 ms |
| IMPACT | `|a| > 3,50 g` | Activación en la muestra que supera el umbral |

Los tiempos se calculan con `timestamp_ms`, no contando un número fijo de muestras. Si el intervalo entre dos muestras consecutivas supera 250 ms, se reinician los temporizadores de persistencia de FREE_FALL y MOTION. Las muestras nulas, no finitas o con marca temporal inválida no generan eventos.

## 4. Rearme y prevención de eventos repetidos

Cada detector evita repetir continuamente el mismo evento durante un único episodio:

- **FREE_FALL:** después de detectarlo, se rearma cuando `|a| >= 0,80 g` se mantiene durante 200 ms.
- **MOTION:** después de detectarlo, se rearma cuando deja de cumplirse la condición de movimiento durante 250 ms.
- **IMPACT:** después de detectarlo, se rearma cuando `|a| < 3,00 g` durante 300 ms y han transcurrido al menos 500 ms desde el impacto anterior.

## 5. Integración con el resto del proyecto

La cadena de procesamiento es:

```text
MPU6050
   ↓
imu_service
   ↓
imu_processor_process()
   ↓
imu_event_detector_process()
   ↓
Máscara de eventos
   ├── advanced_stats (solo en FSM_MODE_ADVANCED)
   │      ├── ADV_EVENT_FREE_FALL
   │      ├── ADV_EVENT_MOTION
   │      └── ADV_EVENT_IMPACT
   │
   └── FLAG_IMPACT → tracker_status_update()
                         ↓
                    TRACKER_PROBLEM
```

### Contadores ADVANCED

En `src/sensors/imu/imu_processor.c`, cuando `fsm_get_mode()` devuelve `FSM_MODE_ADVANCED`, cada bit de la máscara se traduce a su evento correspondiente de `advanced_stats`:

- `IMU_EVENT_FREE_FALL` → `advanced_stats_record_event(ADV_EVENT_FREE_FALL)`.
- `IMU_EVENT_MOTION` → `advanced_stats_record_event(ADV_EVENT_MOTION)`.
- `IMU_EVENT_IMPACT` → `advanced_stats_record_event(ADV_EVENT_IMPACT)`.

Los contadores y el último evento se gestionan mediante la API de `src/processing/advanced_stats.h`. El servicio de salida de ADVANCED presenta esos datos. Los contadores se registran únicamente mientras el modo es ADVANCED.

### Impacto y estado del tracker

Cuando se detecta `IMU_EVENT_IMPACT`, `imu_processor_process()` activa `FLAG_IMPACT` antes de llamar a `tracker_status_update()`. El tracker consume el flag y enclava el estado `TRACKER_PROBLEM`. Después de la llamada, el procesador limpia `FLAG_IMPACT`; el estado permanece enclavado internamente hasta que se cumple la recuperación definida por el tracker (3 segundos de muestras saludables, sin flags de IMU inválida o impacto y sin condición crítica de giro).

FREE_FALL y MOTION se contabilizan en ADVANCED, pero esta integración no les asigna por sí misma una transición especial de estado en el tracker.

## 6. Configuración del MPU6050

Para poder medir impactos por encima de 3,5 g, el acelerómetro se configura a ±8 g:

- `ACCEL_CONFIG = 0x10` (`AFS_SEL = 2`, rango ±8 g).
- Sensibilidad: 4096 LSB/g.
- La conversión del driver entrega aceleración en m/s².

El giroscopio permanece en ±250 °/s, con sensibilidad de 131 LSB/(°/s). Su calibración no cambia por el ajuste del rango del acelerómetro.

El umbral de impacto de 3,5 g equivale aproximadamente a 14336 cuentas del acelerómetro y está dentro del rango de ±8 g.

## 7. Validación realizada

Las siguientes pruebas se han realizado durante la integración:

| Prueba | Resultado observado | Alcance |
|---|---|---|
| Compilación con `imu_event_detector.c` incluido en CMake | Correcta | El módulo forma parte del firmware. |
| Lectura del MPU6050 tras configurar ±8 g | Correcta | Se observaron valores de acelerómetro y giroscopio coherentes en reposo y al mover la placa. |
| Movimiento físico | Se observó `IMU_EVENT_MOTION` (`0x02`) al mover/girar la placa | Validación física del evento MOTION. |
| Movimiento en ADVANCED | El contador de movimiento respondió | Validación de la conexión MOTION con `advanced_stats`. |
| Impacto simulado | Se obtuvo `IMU_EVENT_IMPACT` (`0x04`) con una muestra simulada de 4 g | Valida el umbral y la lógica del detector mediante datos sintéticos. |
| Impacto y tracker en NORMAL | Se observó la entrada en `TRACKER_PROBLEM` y la recuperación tras el intervalo saludable | Validación de la conexión de impacto con el tracker. |
| Caída libre simulada | Se obtuvo `IMU_EVENT_FREE_FALL` (`0x01`) al mantener aceleración simulada nula con muestras cada 20 ms; se observó la activación al cumplirse 100 ms | Valida la lógica temporal del detector mediante datos sintéticos. |

### Validación pendiente

La caída libre **no se ha validado físicamente** con el MPU6050. La prueba realizada introduce muestras sintéticas de aceleración cero directamente en el detector; por tanto, demuestra la lógica de detección, pero no demuestra que el montaje físico produzca y registre una condición real de caída libre.

Tampoco se debe interpretar la prueba directa del detector como una prueba completa del contador `free_fall_count`: para validar esa ruta extremo a extremo habría que inyectar la secuencia simulada a través de `imu_processor_process()` mientras el modo está en ADVANCED y comprobar el contador resultante.

No se recomienda dejar caer ni golpear la placa para realizar estas pruebas. La validación física de caída libre e impacto requeriría un montaje experimental seguro y controlado.
