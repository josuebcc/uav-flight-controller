# Validación de la Blackbox de las 20:38

[Captura Blackbox](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-38-00_balancin_blackbox.csv) · [Gráfica](2026-12-15_20-38-00_balancin_blackbox_validacion.png) · [Caída libre](2026-12-15_cm_bajo.md)

La captura tiene 80.000 muestras armadas en 79,10 s, con un intervalo
mediano de 0,989 ms. Contiene las cuatro referencias senoidales del
[ensayo de las 20:35](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-35-04_balancin_ident.csv).
El roll de ambos registros coincide con una diferencia RMS de 0,011°
al alinearlos 2,343 s. Se usaron las marcas de frecuencia del CSV Bluetooth
para delimitar los tramos y las señales de la Blackbox para todos los ajustes.

## Resultados de esta captura

Se mantuvieron $b/I=0{,}4588$ s⁻¹ y $mgd/I=7{,}7072$ s⁻² de la caída libre.
Para cada frecuencia se estimaron los fasores de roll y par pedido por mínimos
cuadrados, con una constante y una deriva lineal libres. Se descartaron
los primeros 2,5 s y los últimos 0,5 s de cada tramo. La escala $I$ se ajustó
en 1 y 1,5 Hz mediante el residuo de par complejo, con la constante de tiempo
de motor de 48 ms y retardo adicional de 0 ms.

| Magnitud | Resultado |
|---|---:|
| Inercia $I$ | 0,006042 kg·m² |
| Amortiguamiento viscoso equivalente $b$ | 0,002772 N·m·s/rad |
| Coeficiente gravitatorio $mgd$ | 0,04657 N·m |
| $R^2$ del par a 1 y 1,5 Hz | 0,9755 |
| $R=\sqrt{R^2}$ del par a 1 y 1,5 Hz | 0,9877 |
| RMS del residuo complejo de par | 2,29 mN·m |

El par gravitatorio estimado es $-0{,}04657\sin\theta$ N·m, con $\theta$ en
radianes desde el equilibrio libre. El mismo ajuste con el par obtenido de
la relación nominal de empuje con las RPM al cuadrado da $I=0{,}005644$
kg·m², un 6,6 % menor. Esta diferencia mide sensibilidad al modelo de par.
La gravedad y el amortiguamiento absolutos heredan esa incertidumbre de escala.

## Validación con los otros dos ensayos

Los dos ensayos senoidales independientes anteriores, de las 19:50 y 20:21,
dan $I=0{,}006062$ kg·m² en un ajuste conjunto a 1 y 1,5 Hz. Esa estimación,
aplicada a la Blackbox de las 20:38, obtiene $R^2=0{,}9754$ en esas dos
frecuencias y $R^2=-0{,}0429$ a 0,3 y 0,5 Hz. El $R^2$ se calcula con el
residuo de par respecto a la energía de las componentes registradas.

| Frecuencia (Hz) | Amplitud roll / referencia | Fase del roll (°) | Par pedido (mN·m) | Par previsto (mN·m) |
|---:|---:|---:|---:|---:|
| 0,3 | 0,476 | −59 | 2,14 | 1,07 |
| 0,5 | 0,342 | −41 | 1,51 | 0,47 |
| 1,0 | 0,383 | −98 | 9,15 | 10,74 |
| 1,5 | 0,191 | −172 | 18,55 | 17,46 |

En la serie temporal, se filtraron las muestras a 5 Hz con fase cero antes de
decimar a 100 Hz y se comparó el par pedido pasado por el polo del motor con el
par requerido por el modelo de los dos ensayos previos. Ajustando solo un sesgo
constante, se obtiene $R^2=0{,}48$ y un RMS de 6,26 mN·m si se deriva el roll
filtrado. Si se usa la velocidad del giróscopo filtrado, salen $R^2=0{,}53$
y 5,97 mN·m. La escala es repetible a 1 y 1,5 Hz y el modelo tiene un error
mayor cuando se evalúa toda la serie temporal.
