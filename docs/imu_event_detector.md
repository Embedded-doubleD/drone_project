# Detección software de eventos del MPU6050

`event_detector_process()` consume cada muestra válida en el thread de adquisición, una vez leída y corregida la muestra del giroscopio. No lee el sensor ni accede a la FSM.

## Interfaz para la rama B

En `sensors/imu/event_detector.h` se declaran los bits y la API independiente:

```c
typedef enum {
    IMU_EVENT_NONE      = 0,
    IMU_EVENT_FREE_FALL = 1u << 0,
    IMU_EVENT_MOTION    = 1u << 1,
    IMU_EVENT_IMPACT    = 1u << 2,
} imu_event_t;
typedef uint8_t imu_event_mask_t;

imu_event_mask_t event_detector_process(const imu_data_t *accel,
                                        const imu_data_t *corrected_gyro,
                                        int64_t timestamp_ms);
```

El procesador ofrece el resultado al llamador mediante `imu_processor_process()` (declarada en `sensors/imu/imu_processor.h`):

```c
imu_event_mask_t imu_processor_process(const imu_data_t *imu,
                                       const imu_data_t *corrected_imu,
                                       int64_t now_ms,
                                       uint8_t interrupt_status);
```

La función del procesador devuelve una máscara por muestra: comprobar un evento con `events & IMU_EVENT_FREE_FALL` (o el bit correspondiente). `IMU_EVENT_NONE` es cero; se pueden combinar bits si dos eventos comienzan en la misma muestra. `imu` contiene aceleración en m/s²; `corrected_imu` contiene el giroscopio calibrado en grados/s. `now_ms` es el timestamp monotónico en milisegundos.

El detector emite FREE_FALL tras mantener |a| < 0,20 g durante 100 ms, IMPACT al cruzar |a| > 3,50 g y MOTION tras mantener `fabsf(|a| - 1g) > 0,30g` o |gyro| > 25 grados/s durante 500 ms. Emite cada evento una vez por episodio. FREE_FALL se rearma tras 200 ms con |a| >= 0,80 g; MOTION tras 250 ms inactivos; IMPACT tras 300 ms con |a| < 3,00 g y una espera mínima de 500 ms desde el impacto previo. Intervalos de muestra mayores de 250 ms reinician los temporizadores de duración; muestras inválidas no producen eventos.

## Escala y validación física

El acelerómetro queda configurado con `ACCEL_CONFIG = 0x10` (AFS_SEL=2, ±8g) y sensibilidad 4096 LSB/g. La conversión del driver continúa entregando m/s²; el giroscopio y su calibración no cambian. Con muestras raw con signo de 16 bits, el límite es −8g a +32767/4096 = +7,9998g. El umbral de 3,5g corresponde a 14336 cuentas y queda dentro de ese rango. Tras cambiar de escala hay que volver a comprobar la lectura en reposo y durante movimientos controlados.

