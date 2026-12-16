# Resultados del balancín

## Diagnóstico de la IMU

- **Ensayo 01 · 16 de diciembre de 2026 · captura con filtros de fábrica.**
  [CSV](../datos/2026-12-16_13-45-47_imu_bruta_balancin_blackbox.csv) ·
  [Roll y diagnóstico de Fusion](2026-12-16_13-45-47_imu_fusion.pdf) ·
  [Espectros de los seis ejes](2026-12-16_13-45-47_imu_espectro_0_500hz.pdf) ·
  [Anexo D de la memoria](../../../../../memoria_TFM/capitulos/anexos/AnexoFiltradoGiroscopo.tex).
- **Ensayo 02 · 16 de diciembre de 2026 · acelerómetro filtrado a 15 Hz.**
  [CSV](../datos/2026-12-16_14-20-54-864257_imu_acc_lp15hz_balancin_blackbox.csv) ·
  [Comparación con el ensayo 01](2026-12-16_14-20-54_imu_comparacion_15hz.pdf) ·
  [Efecto del filtrado en acelerómetro y giro](2026-12-16_14-20-54_imu_efecto_filtrado.pdf) ·
  [Espectros de los seis ejes](2026-12-16_14-20-54_imu_espectro_0_500hz.pdf) ·
  [Acelerómetro tras el Butterworth, reconstruido offline](2026-12-16_14-20-54_imu_espectro_acel_15hz.pdf).
- **Comprobación · 16 de diciembre de 2026 · Butterworth del acelerómetro en la placa frente a offline.**
  Firmware temporal que graba $a_x$ filtrado en el canal de $a_z$.
  [CSV](../datos/2026-12-16_15-12-00-764551_imu_acc_lp15hz_balancin_blackbox.csv) ·
  [Placa frente a offline](2026-12-16_15-12-00_validacion_filtro_acel.pdf).

## Identificación y diagnóstico previos

- [Barrido previo y filtrado del giro que alimenta la D](2026-12-16_12-31-19_filtrado_roll.md).
- [Caída libre y comparación con simulación](2026-12-15_cm_bajo.md).
- [Identificación con Blackbox a 1 kHz](2026-12-15_blackbox_validacion.md),
  [validación con una segunda captura](2026-12-15_20-38-00_balancin_blackbox_validacion.md)
  y [ensayo por escalones](2026-12-15_20-45-31_balancin_escalones.md).
- [Espectro bruto de 0 a 500 Hz](2026-12-15_blackbox_espectro_0_500hz.png),
  [pico del giróscopo frente a las RPM](2026-12-15_blackbox_picos_y_rpm.png) y
  [seguimiento de los armónicos](2026-12-15_blackbox_seguimiento_rpm_frecuencia.png).
