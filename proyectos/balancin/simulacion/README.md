# Simulación del balancín

El paquete `balancin_sim` contiene el modelo de la barra y sus dos motores de primer orden.
El modelo recibe las consignas DShot de M1 y M3 y devuelve las derivadas del ángulo,
la velocidad angular y los dos empujes.

## Entorno

Se usa el `.venv` común de la raíz, con `balancin_sim` en modo editable.
Los pasos de instalación están en el [README principal](../../../README.md).

Desde `simulacion/`, activa el entorno en una terminal sin ROS cargado.

```bash
source ../../../.venv/bin/activate
```

Si usas un entorno propio, instala el paquete con `python -m pip install -e .` desde
`simulacion/`.

## Utilidades de simulación

- [`integrators/one_step.py`](src/balancin_sim/integrators/one_step.py) contiene Euler, Heun y RK4.
- [`simulacion.py`](src/balancin_sim/simulacion.py) contiene los bucles en lazo abierto y cerrado.
- [`control/pid.py`](src/balancin_sim/control/pid.py) contiene el PID discreto (`Pid`, con `beta` y `tt` opcionales).
- [`control/filtro.py`](src/balancin_sim/control/filtro.py) contiene la base IIR común (`Filtro`), el paso bajo de 1.er y 2.º orden (`FiltroPasoBajo`) y el notch biquad (`FiltroNotch`).

Para comprobar el estilo, ejecuta `ruff check .` desde `simulacion/`.

## Modelo con el centro de masas debajo del eje

El roll $\phi$ es positivo cuando baja M1 (derecha). La distancia vertical $d$ se toma
positiva hacia abajo, y el modelo supone que el centro de masas está centrado lateralmente.
El par de gravedad se opone al desplazamiento angular. [Ecuación del péndulo amortiguado](https://underactuated.mit.edu/pend.html)

$$
I\ddot\phi = \tau - b\dot\phi - mgd\sin\phi,\qquad
\tau = r(T_3 - T_1),\qquad
\tau_m\dot\tau + \tau = \tau_{\mathrm{ref}}.
$$

La linealización cerca de la horizontal da

$$
G(s) = \frac{\Phi(s)}{\tau_{\mathrm{ref}}(s)}
     = \frac{1}{(1+\tau_m s)(Is^2+bs+mgd)},\qquad
s_{1,2}=\frac{-b\pm\sqrt{b^2-4I\,mgd}}{2I},\qquad
s_m=-\frac{1}{\tau_m}.
$$

Con $I>0$, $b>0$ y $mgd>0$, los polos mecánicos tienen parte real negativa.
Los valores iniciales de la simulación ($I=0{,}00874$, $b=0{,}0283$, $mgd=0{,}0326$
en SI) son provisionales y sirven para ensayar el modelo antes de medir el montaje.
El ajuste histórico con el centro de masas encima del eje corresponde a $mgd<0$
en esta convención.

El brazo mide 0,175 m. Del banco de motor se toman $\tau_m=48$ ms, $u_0=920$ DShot,
$T_0=2{,}49$ N por motor y $K_u=4{,}88$ mN/DShot. Con $\Delta u_{\max}=120$,
el mezclador opera de 800 a 1040 DShot y limita $|\tau_{\mathrm{ref}}|$ a 0,205 N·m.

## Ecuación del lazo cerrado

Para el PID del firmware, la referencia entra por $\beta K_p + K_i/s$ y la medida
por $K_p+K_i/s+K_d s\,H_f(s)$, donde $H_f(s)=1/(1+\sqrt{2}\,T_f s+T_f^2 s^2)$ es el paso bajo
Butterworth de 2.º orden con $T_f=(2\pi\,15\,\mathrm{Hz})^{-1}$ (o $1/(1+T_f s)$ en 1.er orden).
El polinomio característico continuo con el filtro de 2.º orden, sin saturación ni retardo puro, es

$$
s(1+\sqrt{2}\,T_f s+T_f^2 s^2)(1+\tau_m s)(Is^2+bs+mgd)
  +(K_p s+K_i)(1+\sqrt{2}\,T_f s+T_f^2 s^2)+K_d s^2=0.
$$

Al despreciar el motor y el filtro, queda $Is^3+(b+K_d)s^2+(mgd+K_p)s+K_i$.
Si se asignan polos con $(s+\alpha\omega_n)(s^2+2\zeta\omega_n s+\omega_n^2)$,
las ganancias aproximadas son

$$
K_p=I(1+2\zeta\alpha)\omega_n^2-mgd,\qquad
K_i=I\alpha\omega_n^3,\qquad
K_d=I(2\zeta+\alpha)\omega_n-b.
$$

Los dos experimentos usan como punto de partida las ganancias históricas a 920 DShot
$(K_p,K_i,K_d,\beta)=(0{,}1907,0{,}1418,0{,}0333,0{,}354)$.
`02_polos_ceros.py` comprueba la planta y el lazo con motor y filtro.
`01_respuesta_balancin.py` compara las respuestas lineal y no lineal a un escalón de 5°.
Admite `--inercia`, `--b` y `--mgd` para usar los valores que salgan del ensayo.
