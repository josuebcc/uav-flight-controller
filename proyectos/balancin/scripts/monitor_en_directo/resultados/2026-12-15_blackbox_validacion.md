# Validación con la Blackbox a 920 DShot

[Captura a 1 kHz](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-29-21_balancin_blackbox.csv) · [Telemetría simultánea a 100 Hz](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-21-10_balancin_ident.csv) · [Caída libre anterior](2026-12-15_cm_bajo.md) · [Comparación espectral y con simulación](2026-12-15_blackbox_validacion.png)

## Vibración

Se registraron 76.043 muestras armadas en 75,18 s, a unas 1.011 muestras/s.
El pico del giróscopo está en 104 Hz. La banda de 85 a 120 Hz concentra el 87 % de
la potencia espectral del giróscopo por encima de 0,15 Hz y el 0,07 % de la del roll.
Las velocidades medianas de M1 y M3, divididas por 60, son 104,2 y 103,1 Hz.
Al remuestrear la señal cruda a 100 Hz, el pico se reproduce cerca de 4 Hz.
El promedio de diez muestras reduce el pico antes del remuestreo.

Al reproducir sobre el CSV el filtro de la rama D del firmware y añadir un notch a
104 Hz con $Q=5$, la potencia de esa rama entre 85 y 120 Hz cae aproximadamente
un 99 % respecto al filtro actual. El filtro adicional aporta unos 0,17° de desfase
a 1,5 Hz. Esta comparación usa la señal grabada como entrada y mide el filtrado,
sin predecir la respuesta del sistema físico con la modificación.

## Identificación y seguimiento

El ajuste directo con el polo de motor de 48 ms encuentra el mayor $R^2$ en 0,56,
con 35 ms de retardo, $I=0{,}00314$ kg·m², $b=0{,}0119$ N·m·s/rad y
$mgd=-0{,}0701$ N·m. La caída libre dio $mgd/I=+7{,}71$ s⁻². El signo negativo
persiste al variar el corte del filtro y al estimar el par a partir de la diferencia
de RPM al cuadrado. [Residuos del ajuste directo](2026-12-15_20-29-21_balancin_blackbox_ajuste.png)

Para comparar la simulación se anclaron $b/I$ y $mgd/I$ a la caída libre. Se obtuvo
$I \approx 0{,}0064$ kg·m² al ajustar el roll a la respuesta al par pedido en los
tramos de 1 y 1,5 Hz, con 48 ms de constante de motor y el mejor retardo adicional
en el límite de 0 ms. De ahí salen $b \approx 0{,}00294$ N·m·s/rad y
$mgd \approx 0{,}0494$ N·m. Son valores provisionales. La inercia que se deduce de
la amplitud de las bandas de 0,3 y 0,5 Hz con esas mismas hipótesis es de 0,022 y
0,018 kg·m², respectivamente.

Las amplitudes son cocientes entre el roll medido o simulado y la referencia,
evaluados en la frecuencia de cada tramo. En el ensayo se descartaron los primeros
2,5 s y los últimos 0,5 s de cada tramo.

| Frecuencia | Banco | Modelo nominal | Modelo anclado |
| --- | ---: | ---: | ---: |
| 0,3 Hz | 0,360 | 0,523 | 0,463 |
| 0,5 Hz | 0,368 | 0,429 | 0,425 |
| 1,0 Hz | 0,387 | 0,227 | 0,498 |
| 1,5 Hz | 0,185 | 0,102 | 0,214 |

El modelo anclado mejora la predicción de amplitud en las cuatro bandas con las
ganancias de partida. La sobreestimación a 1 Hz y la inconsistencia de la regresión
acotan estos resultados a una comparación provisional. Para identificar la planta
con suficiente confianza para afinar ganancias hace falta contrastar esos valores
con una excitación de par conocida e independiente del movimiento medido.

## Estimación conjunta de los coeficientes

Se mantuvieron los cocientes de la caída libre $b/I=0{,}459$ s⁻¹ y
$mgd/I=7{,}707$ s⁻². Se ajustó la escala del par a las componentes complejas de roll
a 1 y 1,5 Hz en el [primer ensayo con motores](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_19-50-33_balancin_ident.csv),
la captura Blackbox y el [ensayo de las 20:35](https://github.com/josuebcc/uav-flight-controller/blob/ff9f8da5cafcf8347aafcb7945b16e6e44b57d1c/proyectos/balancin/scripts/monitor_en_directo/datos/2026-12-15_20-35-04_balancin_ident.csv).
Para cada tramo se descartaron los primeros 2,5 s y los últimos 0,5 s. Se minimizó
el residuo complejo de par con el polo de motor de 48 ms y el retardo adicional a
0 ms. Esta estimación conjunta usa tres ensayos y pondera el error en par.

| Parámetro | Estimación |
| --- | ---: |
| Inercia $I$ | 0,00607 kg·m² |
| Amortiguamiento viscoso equivalente $b$ | 0,00278 N·m·s/rad |
| Rigidez gravitatoria $mgd$ | 0,0468 N·m |

Ajustados por separado, los tres ensayos dieron inercias de 0,00602, 0,00611 y
0,00608 kg·m². Esta dispersión mide la repetibilidad con las hipótesis del modelo.
Si se estima el par con las RPM al cuadrado y la calibración nominal de empuje,
el ajuste conjunto da 0,00572 kg·m². Las estimaciones por frecuencia por debajo
de 1 Hz siguen siendo incompatibles con esta escala.

Con $\theta$ en radianes desde el equilibrio libre, el par gravitatorio
es $-0{,}0468\sin\theta$ N·m. En el ensayo de caída libre ese equilibrio
correspondía a un roll medido de aproximadamente −15,6°.

## Fiabilidad de la estimación conjunta

En las componentes armónicas de 1 y 1,5 Hz, el ajuste conjunto da $R^2=0{,}965$
($R=0{,}982$) y un error RMS de par de 1,91 mN·m. Aquí $R^2$ se calcula con el
residuo complejo de par y respecto a la energía de las componentes medidas,
una vez separados los offsets y la deriva de cada tramo.

| Ensayo reservado para validar | $R^2$ a 1 y 1,5 Hz | $R^2$ a 0,3 y 0,5 Hz |
| --- | ---: | ---: |
| 19:50, telemetría Bluetooth | 0,954 | 0,546 |
| 20:21, captura Blackbox | 0,963 | 0,346 |
| 20:35, telemetría Bluetooth | 0,978 | −0,034 |

Cada fila ajusta $I$ con los otros dos ensayos en las bandas altas. Con el ajuste
conjunto, la banda baja agrupada da $R^2=0{,}31$. La serie temporal de par de la
Blackbox filtrada a 5 Hz da $R^2=0{,}38$ con los coeficientes conjuntos y ajustando
solo un término constante. Esto mide la capacidad de reproducir la serie temporal
completa, incluidas las componentes fuera de las frecuencias excitadas.

La caída libre da $R^2=0{,}993$ para la sinusoide amortiguada en la ventana elegida.
Al variar la ventana, $mgd/I$ queda entre 7,67 y 7,76 s⁻² y el amortiguamiento
equivalente $b$ queda entre 0,00215 y 0,00378 N·m·s/rad. El cambio de método de
estimación del par, de DShot filtrado a la relación de empuje con RPM al cuadrado,
reduce $I$ aproximadamente un 6 %. Estas variaciones miden la sensibilidad del
resultado a las hipótesis y al tramo de datos.
