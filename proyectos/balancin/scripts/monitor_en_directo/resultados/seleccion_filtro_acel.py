import os
os.environ["MPLCONFIGDIR"] = "/tmp/mpl_cfg"

import csv
import math
import numpy as np
import matplotlib.pyplot as plt

try:
    from scipy.signal import lfilter
except ImportError:
    lfilter = None

from pathlib import Path

CARPETA = Path(__file__).resolve().parent
path = CARPETA.parent / "datos" / "2026-12-16_13-45-47_imu_bruta_balancin_blackbox.csv"
with open(path) as fp:
    rows = list(csv.DictReader(fp))

N = len(rows)
arm = np.array([int(r["arm"]) for r in rows], dtype=np.int8)
gx_raw = np.array([float(r["gx_dps"]) for r in rows], dtype=np.float64)
gy_raw = np.array([float(r["gy_dps"]) for r in rows], dtype=np.float64)
gz_raw = np.array([float(r["gz_dps"]) for r in rows], dtype=np.float64)
ax_raw = np.array([float(r["ax_g"]) for r in rows], dtype=np.float64)
ay_raw = np.array([float(r["ay_g"]) for r in rows], dtype=np.float64)
az_raw = np.array([float(r["az_g"]) for r in rows], dtype=np.float64)

pre = arm == 0
bx, by, bz = float(np.mean(gx_raw[pre])), float(np.mean(gy_raw[pre])), float(np.mean(gz_raw[pre]))
gx = gx_raw - bx
gy = gy_raw - by
gz = gz_raw - bz

roll0 = math.radians(float(rows[0]["roll_deg"]))
ax0, ay0, az0 = float(ax_raw[0]), float(ay_raw[0]), float(az_raw[0])
pitch0 = math.asin(max(-1.0, min(1.0, ax0 / math.sqrt(ax0**2 + ay0**2 + az0**2))))
cr, sr = math.cos(roll0 / 2), math.sin(roll0 / 2)
cp, sp = math.cos(pitch0 / 2), math.sin(pitch0 / 2)
q_init = (cr * cp, sr * cp, cr * sp, -sr * sp)


def butter2_coeffs(fc, h=1e-3):
    w0 = 2.0 * math.pi * fc * h
    c = math.cos(w0)
    alpha = math.sin(w0) / math.sqrt(2.0)
    inv_a0 = 1.0 / (1.0 + alpha)
    b0 = 0.5 * (1.0 - c) * inv_a0
    b = np.array([b0, 2.0 * b0, b0], dtype=np.float64)
    a = np.array([1.0, -2.0 * c * inv_a0, (1.0 - alpha) * inv_a0], dtype=np.float64)
    return b, a


def filter_axis(x, b, a):
    z1 = (1.0 - b[0]) * x[0]
    z2 = (b[2] - a[2]) * x[0]
    if lfilter is not None:
        y, _ = lfilter(b, a, x, zi=np.array([z1, z2]))
        return y
    y = np.empty_like(x)
    b0, b1, b2 = b
    _, a1, a2 = a
    for i in range(len(x)):
        xi = x[i]
        yi = b0 * xi + z1
        z1 = b1 * xi - a1 * yi + z2
        z2 = b2 * xi - a2 * yi
        y[i] = yi
    return y


def eval_p95_fusion(axf, ayf, azf):
    qw, qx, qy, qz = q_init
    dt = 1e-3
    gain = 0.5
    acc_rej = (0.5 * math.sin(math.radians(10.0))) ** 2
    rej_timeout = 5000
    rec_trig = 0
    rec_thresh = rej_timeout
    k = math.radians(0.5)

    # Pre-normalize filtered accelerometer in numpy for speed!
    anorm = np.sqrt(axf * axf + ayf * ayf + azf * azf)
    nax = axf / anorm
    nay = ayf / anorm
    naz = azf / anorm

    errs = np.empty(N, dtype=np.float64)
    for i in range(N):
        hgx = qw * qy - qx * qz
        hgy = -(qy * qz + qw * qx)
        hgz = 0.5 - qw * qw - qz * qz

        sx, sy, sz = nax[i], nay[i], naz[i]
        dot = sx * hgx + sy * hgy + sz * hgz
        cx = sy * hgz - sz * hgy
        cy = sz * hgx - sx * hgz
        cz = sx * hgy - sy * hgx
        if dot <= 0.0:
            cn = math.sqrt(cx * cx + cy * cy + cz * cz)
            if cn > 0.0:
                cx /= cn; cy /= cn; cz /= cn
        res_sq = cx * cx + cy * cy + cz * cz
        errs[i] = res_sq

        ignored = True
        if res_sq <= acc_rej:
            ignored = False
            rec_trig -= 9
        else:
            rec_trig += 1
        if rec_trig > rec_thresh:
            rec_thresh = 0
            ignored = False
        else:
            rec_thresh = rej_timeout
        if rec_trig < 0:
            rec_trig = 0
        elif rec_trig > rej_timeout:
            rec_trig = rej_timeout

        if ignored:
            vx = gx[i] * k * dt
            vy = gy[i] * k * dt
            vz = gz[i] * k * dt
        else:
            vx = (gx[i] * k + gain * cx) * dt
            vy = (gy[i] * k + gain * cy) * dt
            vz = (gz[i] * k + gain * cz) * dt

        nqw = qw - qx * vx - qy * vy - qz * vz
        nqx = qx + qw * vx + qy * vz - qz * vy
        nqy = qy + qw * vy - qx * vz + qz * vx
        nqz = qz + qw * vz + qx * vy - qy * vx
        qn = 1.0 / math.sqrt(nqw * nqw + nqx * nqx + nqy * nqy + nqz * nqz)
        qw, qx, qy, qz = nqw * qn, nqx * qn, nqy * qn, nqz * qn

    armed_sq = errs[arm == 1]
    armed_deg = np.degrees(np.arcsin(np.minimum(1.0, 2.0 * np.sqrt(armed_sq))))
    return float(np.percentile(armed_deg, 95))


fcs = np.linspace(5.0, 35.0, 31, dtype=np.float64)
p95_deg = []
delay_ms = []

f_eval = 2.0
w_eval = 2.0 * math.pi * f_eval * 1e-3
ejw = np.exp(-1j * w_eval)
ej2w = np.exp(-2j * w_eval)

for fc in fcs:
    b, a = butter2_coeffs(fc)
    axf = filter_axis(ax_raw, b, a)
    ayf = filter_axis(ay_raw, b, a)
    azf = filter_axis(az_raw, b, a)
    p95_deg.append(eval_p95_fusion(axf, ayf, azf))

    H = (b[0] + b[1] * ejw + b[2] * ej2w) / (1.0 + a[1] * ejw + a[2] * ej2w)
    delay_ms.append((-np.angle(H) / (2.0 * math.pi * f_eval)) * 1000.0)

p95_deg = np.array(p95_deg)
delay_ms = np.array(delay_ms)

# Match exact visual style of 2026-12-16_13-45-47_imu_fusion.pdf
AZUL = "#0b6285"
NARANJA = "#b95328"
VERDE = "#136f5c"
PIZARRA = "#526473"
TEXTO = "#233746"
BORDE = "#7b8a97"
REJILLA = "#dce3ea"

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.size": 10.5,
    "pdf.fonttype": 42,
    "text.color": TEXTO,
    "axes.labelcolor": TEXTO,
    "xtick.color": TEXTO,
    "ytick.color": TEXTO,
})

fig, ax1 = plt.subplots(figsize=(7.6, 3.5), layout="constrained")
ax2 = ax1.twinx()

ax1.grid(True, color=REJILLA, linewidth=0.75, zorder=0)
ax1.set_axisbelow(True)

l_err, = ax1.plot(fcs, p95_deg, color=AZUL, linewidth=1.9, label="Error acc. (p95)")
l_umb = ax1.axhline(10.0, color=PIZARRA, linestyle="--", linewidth=1.1, label="Umbral de 10°")
l_fc = ax1.axvline(15.0, color=VERDE, linestyle=":", linewidth=1.35)
ax1.text(15.45, 12.35, "15 Hz", color=VERDE, fontsize=10, va="center")

l_ret, = ax2.plot(fcs, delay_ms, color=NARANJA, linewidth=1.9, label="Retardo a 2 Hz")

ax1.set_xlim(5, 35)
ax1.set_ylim(0, 15)
ax1.set_yticks([0, 5, 10, 15])
ax2.set_ylim(0, 50)
ax2.set_yticks([0, 10, 20, 30, 40, 50])

ax1.set_xlabel("Frecuencia de corte (Hz)")
ax1.set_ylabel("Error acc. (°)")
ax2.set_ylabel("Retardo a 2 Hz (ms)")

ax1.spines["top"].set_visible(False)
ax2.spines["top"].set_visible(False)
ax1.spines["right"].set_visible(False)
ax2.spines["left"].set_visible(False)
for sp in (ax1.spines["left"], ax1.spines["bottom"], ax2.spines["right"]):
    sp.set_color(BORDE)
    sp.set_linewidth(0.85)
ax1.tick_params(colors=TEXTO, which="both")
ax2.tick_params(colors=TEXTO, which="both")

lines = [l_err, l_ret, l_umb]
labels = [l.get_label() for l in lines]
ax1.legend(lines, labels, loc="upper center", ncol=3, frameon=True,
           facecolor="white", edgecolor="#d5dde5", framealpha=0.95, fontsize=9.5)

out_pdf = CARPETA / "2026-12-16_13-45-47_seleccion_filtro_acel.pdf"
fig.savefig(out_pdf)
print("Saved:", out_pdf)
