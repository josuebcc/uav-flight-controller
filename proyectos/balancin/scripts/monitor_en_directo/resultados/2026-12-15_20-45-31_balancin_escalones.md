# Ensayo por escalones del balancín

[Captura Blackbox](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-45-31_balancin_blackbox.csv) · [Gráfica del ensayo](2026-12-15_20-45-31_balancin_escalones.png) · [Identificación anterior](2026-12-15_blackbox_validacion.md)

La Blackbox registró 39.955 muestras en 39,503 s, a unas 1.011 muestras/s.
El control estuvo armado durante todo el registro. El intervalo mediano entre
muestras fue de 0,989 ms y el máximo de 1,016 ms.

## Seguimiento de los escalones

| Inicio (s) | Referencia (°) | Roll medio del último segundo (°) | Error medio final (°) |
|---:|---:|---:|---:|
| 3,224 | +10 | +9,85 | −0,15 |
| 8,112 | 0 | +0,40 | +0,40 |
| 14,640 | +15 | +15,41 | +0,41 |
| 21,460 | 0 | −0,61 | −0,61 |
| 27,570 | +20 | +19,63 | −0,37 |
| 33,500 | −20 | −13,55 | +6,45 |

Entre los segundos 37 y 38, el roll medio fue de −13,58° y el par pedido
filtrado fue de −46,5 mN·m. En el último segundo el roll medio siguió en −13,55°,
con −71 mN·m pedidos y unos −64 mN·m estimados a partir de las RPM. El par
pedido queda dentro del límite del PID de ±205 mN·m y la diferencia de velocidad
entre motores sigue creciendo. La meseta es compatible con una restricción de
movimiento, como contacto o tensión de un cable. El registro no permite
distinguir la causa.

## Validación del modelo anterior

Se remuestreó a 100 Hz y se filtraron roll y entradas con un Butterworth de
orden 2 a 5 Hz aplicado en ambos sentidos. Para contrastar la dinámica se
derivó dos veces el roll filtrado y se calculó el par que requeriría el
modelo anterior, $I\ddot\varphi+b\dot\varphi+mgd\sin(\varphi-\varphi_0)$,
con $\varphi_0=-15{,}61^\circ$. El par pedido se pasó por el modelo de
motor de 48 ms. Como comprobación, se usó también el par obtenido con la
calibración nominal de empuje a partir de la diferencia de RPM al cuadrado.

Entre 0,50 y 33,50 s, el modelo fijo dio $R^2=0{,}121$ frente al par
pedido. Ajustando solo un sesgo constante de par, dio $R^2=0{,}443$
y un error RMS de 9,6 mN·m. Con la estimación por RPM y un sesgo libre,
$R^2=0{,}352$. Al integrar el modelo con el par pedido y las condiciones
iniciales del roll a 0,50 s, el error RMS del ángulo antes del escalón
negativo fue de 18,8°. La excitación en escalón revela una discrepancia
que ya aparece en el recorrido positivo.

Si se usan los escalones para estimar la inercia, manteniendo los cocientes de
la caída libre y un sesgo de par libre, se obtiene $I=0{,}00681$ kg·m² al
recortar antes de −20° y $I=0{,}01049$ kg·m² al extender el ajuste hasta 0,5 s
antes del final. Esta sensibilidad al tramo desaconseja usar los escalones para
actualizar los parámetros físicos.

## Estimación de referencia con tres ensayos senoidales

La [Blackbox de las 20:38](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-38-00_balancin_blackbox.csv)
y el [CSV Bluetooth de las 20:35](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-35-04_balancin_ident.csv)
son dos registros del mismo ensayo. Las trazas de roll alineadas tienen una
diferencia RMS de 0,011° con un desplazamiento de 2,343 s. Se sustituyó la
telemetría por su Blackbox en el ajuste conjunto, conservando tres ensayos
independientes y las bandas de 1 y 1,5 Hz.

| Magnitud | Valor provisional |
|---|---:|
| Inercia $I$ | 0,00605 kg·m² |
| Amortiguamiento viscoso equivalente $b$ | 0,00278 N·m·s/rad |
| Coeficiente gravitatorio $mgd$ | 0,04665 N·m |
| $R^2$ en las componentes de par de 1 y 1,5 Hz | 0,964 |
| $R$ de esas componentes | 0,982 |

Respecto al ajuste anterior, la escala conjunta cambia un −0,27 %. Si se
expresa $\theta$ en radianes desde el equilibrio libre, el par gravitatorio
es $-0{,}04665\sin\theta$ N·m. El $R^2$ de las senoidales describe esas dos
bandas. Para la serie temporal de los escalones se aplican los errores
indicados en la validación anterior.
