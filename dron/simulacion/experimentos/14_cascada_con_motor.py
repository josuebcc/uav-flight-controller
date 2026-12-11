"""Experimento 14: cascada de velocidad (PI) → actitud (PID) con la dinámica del motor + ESC.

Igual que el 12, pero el dron real ya no tiene empuje instantáneo: cada motor sigue a su
consigna con el modelo del banco (anexo C), un primer orden con τ_m = 50 ms (polo en −20 rad/s)
y el ESC instantáneo. Como los dos motores son iguales, el empuje total T y el par τ reales
siguen a los pedidos con la misma τ_m.

El PID de actitud del 12 ponía sus tres polos en −20 rad/s, justo donde está el motor: con el
motor su margen de fase pasa de 52° a −14° y el lazo es inestable. Aquí se rediseñan los dos
lazos en frecuencia, contando con el motor y con el retardo medio del ZOH (h/2):
    Actitud   : PID con ceros en ω_c/4 y ω_c/15, ω_c = 7 rad/s  → MF ≈ 51°.
    Velocidad : PI sobre el lazo de actitud ya cerrado, ω_c ≈ 1,2 rad/s → MF ≈ 50°.
La altura usa el PID del 09; con el motor su margen baja de 64° a unos 44°.

Se comparan dos formas de pedir la velocidad y la altura:
    Escalón       : v_ref y z_ref saltan a su valor final. El PI da un tirón: sobrepico y
                    cola lenta.
    Feedforward   : v_ref sube suave (forma de coseno) en tiempo_subida y, además, se pide
                    directamente la inclinación que da esa aceleración, θ_ff = −a_ref/g.
                    Al PID de actitud se le da también θ̇_ff, para que su D (que actúa
                    sobre θ̇) no frene el giro que se le pide. La altura igual: z_ref sube
                    suave, se pide el empuje que da z̈_ref, m·(g + z̈_ref)/cos θ, y la D
                    actúa sobre ż − ż_ref. Los PID solo corrigen lo que falte; los lazos,
                    y sus márgenes, no cambian.

Figura 1: Bode de los dos lazos abiertos, con ω_c y el margen de fase.
Figura 2: simulación no lineal con los motores, los dos casos superpuestos.
Otros escenarios: cambia las variables de ESCENARIO y vuelve a ejecutar.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pid import PidAntiwindup
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

# ESCENARIO (valor actual · prueba también)
v_objetivo = 5  # velocidad horizontal final deseada [m/s] · 3: θ llega a casi 18°
tiempo_subida = 3  # s que tardan v_ref y z_ref suaves en llegar a su valor final · 1: más brusco
z_objetivo = 1  # altura final deseada [m]
tau_m = 0.05  # constante de tiempo de los motores [s] (banco de motor) · 0.1: motor más lento
ganancias_del_12 = False  # · True: las del 12, diseñadas sin motor (MF −14°: inestable)
# [x, z, θ, ẋ, ż, θ̇, T_real, τ_real]: los motores empiezan dando el empuje de hover m·g
x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81, 0.0])
theta_max = np.radians(20)  # límite de inclinación [rad]
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 15.0  # [s]

dron = Drone2D(m=1.0, J=0.01, r=0.1)
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]
tau_max = dron.r * T_max / 2  # [N·m] un motor a tope y el otro apagado


def f_con_motores(x, u):
    """Dron con motores de primer orden: T y τ reales siguen a los pedidos u = [T, τ] con τ_m."""
    T_real, tau_real = x[6], x[7]
    derivadas_dron = dron.f(x[:6], [T_real, tau_real])
    derivadas_motores = (u - x[6:]) / tau_m
    return np.concatenate([derivadas_dron, derivadas_motores])


def control(x, z_refs, zp_refs, zpp_refs, v_refs, a_refs, j_refs, paso, pid_z, pid_v, pid_th, m, g):
    """Altura (PID) y cascada velocidad → actitud. Solo usa lo que miden los sensores: x[:6].

    z_refs, zp_refs, zpp_refs : altura de referencia, su velocidad y su aceleración
    v_refs, a_refs, j_refs    : velocidad horizontal de referencia, su aceleración y su
                                derivada (tirón)
                                (todas, una por periodo de control)
    paso                   : contador; el simulador llama una vez por periodo, así k es el
                             periodo actual
    """
    k = next(paso)
    _, z, theta, x_dot, z_dot, theta_dot = x[:6]
    # Altura. Feedforward: m·(g + z̈_ref)/cos θ; la D actúa sobre ż − ż_ref
    T = pid_z.actualizar(
        z_refs[k], z, z_dot - zp_refs[k], u_ff=m * (g + zpp_refs[k]) / np.cos(theta)
    )
    # Lazo exterior (signo − por el −g). Feedforward: a_ref/g es la inclinación que da a_ref
    theta_ref = -pid_v.actualizar(v_refs[k], x_dot, 0.0, u_ff=a_refs[k] / g)
    # Lazo interior. La D actúa sobre θ̇ − θ̇_ff: no se opone al giro que pide el feedforward
    theta_punto_ff = -j_refs[k] / g
    tau = pid_th.actualizar(theta_ref, theta, theta_dot - theta_punto_ff)
    return np.array([T, tau])


# Controladores (con anti-windup). PID: Tt = √(Kd/Ki); PI: Tt = Kp/Ki
pid_z = PidAntiwindup(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max, tt=0.53)
if ganancias_del_12:
    pid_th = PidAntiwindup(
        kp=9.6, ki=80.0, kd=0.48, h=h_control, u_min=-tau_max, u_max=tau_max, tt=0.077
    )
    pid_v = PidAntiwindup(
        kp=0.571, ki=1.631, kd=0.0, h=h_control, u_min=-theta_max, u_max=theta_max, tt=0.35
    )
else:
    # Actitud: ω_c = 7 rad/s, ceros en 1,75 y 0,47 rad/s
    pid_th = PidAntiwindup(
        kp=0.16, ki=0.06, kd=0.072, h=h_control, u_min=-tau_max, u_max=tau_max, tt=1.1
    )
    # Velocidad: ω_c ≈ 1,2 rad/s, cero en 0,15 rad/s
    pid_v = PidAntiwindup(
        kp=0.11, ki=0.017, kd=0.0, h=h_control, u_min=-theta_max, u_max=theta_max, tt=6.5
    )

# DISEÑO EN FRECUENCIA: lazos abiertos con las ganancias de arriba
w = np.logspace(-1, 3, 4000)  # [rad/s]
s = 1j * w
retardo_zoh = w * h_control / 2  # fase que resta el ZOH [rad]
C_th = pid_th.kp + pid_th.ki / s + pid_th.kd * s  # PID de actitud
G_th = np.exp(-s * h_control / 2) / (tau_m * s + 1) / (dron.J * s**2)  # τ pedido → θ
L_th = C_th * G_th
# Fase sumando cada parte, para no arrastrar vueltas de 360°:
fase_th = np.angle(C_th) - np.pi - np.arctan(w * tau_m) - retardo_zoh
fase_th_sin_motor = np.angle(C_th) - np.pi - retardo_zoh
L_th_sin_motor = C_th * np.exp(-s * h_control / 2) / (dron.J * s**2)
# Lazo de actitud cerrado θ_ref → θ (la D actúa sobre la medida, no sobre la referencia)
T_th = (pid_th.kp + pid_th.ki / s) * G_th / (1 + L_th)
C_v = pid_v.kp + pid_v.ki / s  # PI de velocidad
L_v = C_v * dron.g / s * T_th  # error de velocidad → ẋ
fase_v = np.angle(C_v) - np.pi / 2 + np.unwrap(np.angle(T_th))

fig, ejes = plt.subplots(2, 2, figsize=(12, 7), sharex="col", num="Diseño en frecuencia")
curvas = [
    (0, L_th, fase_th, "Actitud (con motor)", "-"),
    (0, L_th_sin_motor, fase_th_sin_motor, "Actitud (sin motor)", "--"),
    (1, L_v, fase_v, "Velocidad (con motor)", "-"),
]
for columna, L, fase, nombre, estilo in curvas:
    k = np.flatnonzero(np.abs(L) < 1)[0]  # cruce de ganancia: |L| = 1
    margen = 180 + np.degrees(fase[k])
    etiqueta = f"{nombre}: ω_c = {w[k]:.1f} rad/s, MF = {margen:.0f}°"
    linea = ejes[0, columna].semilogx(w, 20 * np.log10(np.abs(L)), estilo, label=etiqueta)
    ejes[1, columna].semilogx(w, np.degrees(fase), estilo, color=linea[0].get_color())
    ejes[1, columna].plot(w[k], np.degrees(fase[k]), "o", color=linea[0].get_color())
for columna, titulo in enumerate(("Lazo de actitud", "Lazo de velocidad")):
    ejes[0, columna].axhline(0, color="gray", linewidth=0.8)
    ejes[1, columna].axhline(-180, color="red", linestyle=":", label="−180°")
    ejes[1, columna].axvline(1 / tau_m, color="gray", linestyle="--", label="Polo del motor")
    ejes[0, columna].set_title(titulo)
    ejes[0, columna].set_ylabel("|L| [dB]")
    ejes[1, columna].set_ylabel("Fase de L [°]")
    ejes[1, columna].set_xlabel("ω [rad/s]")
    ejes[0, columna].legend(fontsize=9)
    ejes[1, columna].legend(fontsize=9)
    for eje in ejes[:, columna]:
        eje.grid(True, which="both", alpha=0.3)
ejes[1, 0].set_ylim(-360, 0)
ejes[1, 1].set_ylim(-360, 0)
fig.tight_layout()

# REFERENCIAS (una por periodo de control)
# Forma suave de 0 a 1 en tiempo_subida (coseno): sale y llega con derivada nula
t_control = np.arange(numero_pasos) * h_control
avance = np.clip(t_control / tiempo_subida, 0, 1)  # 0 → 1 durante la subida
forma = (1 - np.cos(np.pi * avance)) / 2
forma_p = np.pi / (2 * tiempo_subida) * np.sin(np.pi * avance)  # su derivada
forma_pp = np.where(  # su segunda derivada; 0 una vez terminada la subida
    avance < 1, np.pi**2 / (2 * tiempo_subida**2) * np.cos(np.pi * avance), 0.0
)
ceros = np.zeros(numero_pasos)
# Escalón: saltan a su valor final
v_escalon = np.full(numero_pasos, v_objetivo)
z_escalon = np.full(numero_pasos, z_objetivo)
# Suaves: velocidad horizontal (y su aceleración y tirón) y altura (y su velocidad y aceleración)
v_suave, a_suave, j_suave = v_objetivo * forma, v_objetivo * forma_p, v_objetivo * forma_pp
salto_z = z_objetivo - x0[1]
z_suave, zp_suave, zpp_suave = x0[1] + salto_z * forma, salto_z * forma_p, salto_z * forma_pp

# SIMULACIÓN NO LINEAL CON LOS MOTORES: escalón sin feedforward
t, x_esc, u_esc = simular_lazo_cerrado(
    rk4_step,
    f_con_motores,
    control,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_refs=z_escalon,
    zp_refs=ceros,
    zpp_refs=ceros,
    v_refs=v_escalon,
    a_refs=ceros,
    j_refs=ceros,
    paso=iter(range(numero_pasos)),
    pid_z=pid_z,
    pid_v=pid_v,
    pid_th=pid_th,
    m=dron.m,
    g=dron.g,
)

# Mismos controladores para el segundo caso: se borra su memoria (las integrales)
pid_z.reiniciar()
pid_v.reiniciar()
pid_th.reiniciar()

# SIMULACIÓN NO LINEAL CON LOS MOTORES: referencia suave con feedforward
t, x_ff, u_ff = simular_lazo_cerrado(
    rk4_step,
    f_con_motores,
    control,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_refs=z_suave,
    zp_refs=zp_suave,
    zpp_refs=zpp_suave,
    v_refs=v_suave,
    a_refs=a_suave,
    j_refs=j_suave,
    paso=iter(range(numero_pasos)),
    pid_z=pid_z,
    pid_v=pid_v,
    pid_th=pid_th,
    m=dron.m,
    g=dron.g,
)

fig, ejes = plt.subplots(2, 2, figsize=(12, 7), sharex=True, num="Simulación con motores")
ejes[0, 0].plot(t, x_esc[:, 3], label="Escalón")
ejes[0, 0].plot(t, x_ff[:, 3], label="Suave + feedforward")
ejes[0, 0].axhline(v_objetivo, color="gray", linestyle=":", label="v_objetivo")
ejes[0, 0].plot(t_control, v_suave, color="C1", linestyle="--", linewidth=1, label="v_ref suave")
ejes[0, 0].set_title("Velocidad horizontal")
ejes[0, 0].set_ylabel("ẋ [m/s]")

ejes[0, 1].plot(t, np.degrees(x_esc[:, 2]), label="Escalón")
ejes[0, 1].plot(t, np.degrees(x_ff[:, 2]), label="Suave + feedforward")
ejes[0, 1].plot(
    t_control,
    -np.degrees(a_suave / dron.g),
    color="C1",
    linestyle="--",
    linewidth=1,
    label="θ_ff = −a_ref/g",
)
ejes[0, 1].set_title("Inclinación")
ejes[0, 1].set_ylabel("θ [°]")

ejes[1, 0].plot(t, x_esc[:, 7], label="Escalón")
ejes[1, 0].plot(t, x_ff[:, 7], label="Suave + feedforward")
ejes[1, 0].set_title(f"Par real de los motores (τ_m = {tau_m * 1000:.0f} ms)")
ejes[1, 0].set_ylabel("τ [N·m]")

ejes[1, 1].plot(t, x_esc[:, 1], label="Escalón")
ejes[1, 1].plot(t, x_ff[:, 1], label="Suave + feedforward")
ejes[1, 1].axhline(z_objetivo, color="gray", linestyle=":", label="z_objetivo")
ejes[1, 1].plot(t_control, z_suave, color="C1", linestyle="--", linewidth=1, label="z_ref suave")
ejes[1, 1].set_title("Altura")
ejes[1, 1].set_ylabel("z [m]")

for eje in ejes.flat:
    eje.grid(True)
    eje.legend(fontsize=9)
for eje in ejes[1]:
    eje.set_xlabel("Tiempo [s]")
fig.tight_layout()
plt.show()
