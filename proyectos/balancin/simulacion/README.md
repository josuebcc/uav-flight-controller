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
- [`control/pid.py`](src/balancin_sim/control/pid.py) contiene un PID discreto y una variante con anti-windup.

Para comprobar el estilo, ejecuta `ruff check .` desde `simulacion/`.

## Parámetros del modelo

Se usa un brazo de 0,175 m medido desde el eje hasta cada motor. Del Anexo C se toman
τ_m = 48 ms, u₀ = 920 DShot, T₀ = 2,49 N y K_u = 4,88 mN/DShot.

El ajuste del barrido dio I = 0,00574749 kg·m², b = 0,03428894 N·m·s/rad y
m·g·d = 0,03428044 N·m/rad (coeficiente linealizado). El script de ajuste
`bode_balancin.py` se conserva en el historial de Git.
[Barrido del 11 de diciembre de 2026](../scripts/barrido_frecuencias/datos/2026-12-11_16-37-52_barrido.csv).

El ajuste escribe el denominador mecánico como `I·s² + b·s − m·g·d`. La simulación
usa el valor positivo ajustado en el par restaurador `−m·g·d·sin θ`.
