# Afinado experimental del PID de roll (balancín)

Protocolo de cada prueba (`prueba.py`): encender, 3 s para soltar la barra, 20 s de hover
(ref 0°), escalón 0° → +5° durante 5 s, vuelta a 0° durante 10 s, apagar.
Métricas (`analisis.py`):
- hover: media, σ y pico a pico de φ; f dom = pico de Welch de φ (> 0,1 Hz);
  σ τ; ruido u y ruido p = σ de lo que queda por encima de 5 Hz; quieta = % del tiempo
  con |p| < 3 °/s (p filtrado a 15 Hz, como la D);
- escalones ↑ (0 → 5°) y ↓ (5 → 0°): OS = overshoot, ts = settling time al 2 %
  (— si no entra en la banda de ±0,1°), ess = error en régimen (último segundo).

| # | Hora | Prueba | Kp | Ki | Kd | β | φ media (°) | φ σ (°) | φ pp (°) | f dom (Hz) | σ τ (mN·m) | ruido u | ruido p (°/s) | quieta (%) | OS ↑ (%) | ts ↑ (s) | ess ↑ (°) | OS ↓ (%) | ts ↓ (s) | ess ↓ (°) | Notas |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 14/12 14:49 | base_u1200 ([csv](../monitor_en_directo/datos/2026-12-14_14-48-47_balancin_base_u1200.csv)) | 0.1907 | 0.1418 | 0.0333 | 0.354 | +0.58 | 4.58 | 24.5 | 0.29 | 19.5 | 1.11 | 28.1 | 14 | 168 | — | -2.60 | 84 | — | +1.56 | diseño, u0=1200 |
| 2 | 14/12 14:58 | pd_ki0 ([csv](../monitor_en_directo/datos/2026-12-14_14-57-46_balancin_pd_ki0.csv)) | 0.1907 | 0.0000 | 0.0333 | 0.354 | — | — | — | — | — | — | — | — | — | — | — | — | — | — | ABORTADA: paro del firmware a +26° en el arranque (M3 coge vueltas antes que M1) |
| 3 | 14/12 14:59 | base_marcha ([csv](../monitor_en_directo/datos/2026-12-14_14-58-49_balancin_base_marcha.csv)) | 0.1907 | 0.1418 | 0.0333 | 0.354 | +0.01 | 5.30 | 24.4 | 0.39 | 19.5 | 1.30 | 33.1 | 16 | — | — | — | — | — | — | en marcha. diseño, encendido por el usuario |
| 4 | 14/12 14:59 | pd_ki0_marcha ([csv](../monitor_en_directo/datos/2026-12-14_14-59-13_balancin_pd_ki0_marcha.csv)) | 0.1907 | 0.0000 | 0.0333 | 0.354 | +1.82 | 4.10 | 20.2 | 0.29 | 16.0 | 1.27 | 32.1 | 14 | — | — | — | — | — | — | en marcha. PD |
| 5 | 14/12 14:59 | kd_0432 ([csv](../monitor_en_directo/datos/2026-12-14_14-59-44_balancin_kd_0432.csv)) | 0.1907 | 0.0000 | 0.0432 | 0.354 | +1.67 | 4.29 | 21.8 | 0.20 | 17.1 | 1.57 | 31.3 | 22 | — | — | — | — | — | — | en marcha. Kd +30% |
| 6 | 14/12 15:00 | kp_0248 ([csv](../monitor_en_directo/datos/2026-12-14_15-00-08_balancin_kp_0248.csv)) | 0.2479 | 0.0000 | 0.0432 | 0.354 | +1.60 | 3.02 | 14.3 | 0.39 | 16.1 | 1.70 | 33.9 | 23 | — | — | — | — | — | — | en marcha. Kp +30% |
| 7 | 14/12 15:00 | kp_0322 ([csv](../monitor_en_directo/datos/2026-12-14_15-00-30_balancin_kp_0322.csv)) | 0.3222 | 0.0000 | 0.0432 | 0.354 | +2.29 | 1.96 | 10.9 | 0.29 | 13.8 | 1.69 | 32.1 | 28 | — | — | — | — | — | — | en marcha. Kp +30% |
| 8 | 14/12 15:01 | kp_0419 ([csv](../monitor_en_directo/datos/2026-12-14_15-00-52_balancin_kp_0419.csv)) | 0.4188 | 0.0000 | 0.0432 | 0.354 | +0.95 | 1.86 | 10.6 | 0.59 | 16.5 | 1.75 | 32.5 | 28 | — | — | — | — | — | — | en marcha. Kp +30% |
| 9 | 14/12 15:01 | kd_0561 ([csv](../monitor_en_directo/datos/2026-12-14_15-01-15_balancin_kd_0561.csv)) | 0.4188 | 0.0000 | 0.0561 | 0.354 | +1.38 | 2.32 | 11.9 | 0.29 | 22.1 | 2.03 | 30.0 | 18 | — | — | — | — | — | — | en marcha. Kd +30% |
| 10 | 14/12 15:01 | kp_05 ([csv](../monitor_en_directo/datos/2026-12-14_15-01-40_balancin_kp_05.csv)) | 0.5000 | 0.0000 | 0.0432 | 0.354 | +1.48 | 2.14 | 10.6 | 1.27 | 22.0 | 1.64 | 30.0 | 19 | — | — | — | — | — | — | en marcha. Kp máx |
| 11 | 14/12 15:02 | ki_005 ([csv](../monitor_en_directo/datos/2026-12-14_15-02-05_balancin_ki_005.csv)) | 0.4188 | 0.0500 | 0.0432 | 0.354 | +0.24 | 2.29 | 11.9 | 0.29 | 19.8 | 1.71 | 31.3 | 19 | — | — | — | — | — | — | en marcha. Ki vuelve, bajo |
| 12 | 14/12 15:02 | escalon_b0354 ([csv](../monitor_en_directo/datos/2026-12-14_15-02-31_balancin_escalon_b0354.csv)) | 0.4188 | 0.0500 | 0.0432 | 0.354 | +0.23 | 2.65 | 13.6 | 0.20 | 22.8 | 1.62 | 29.7 | 15 | 44 | — | +3.26 | 122 | — | -1.81 | en marcha. escalón con β de diseño |
| 13 | 14/12 15:03 | escalon_b046 ([csv](../monitor_en_directo/datos/2026-12-14_15-03-06_balancin_escalon_b046.csv)) | 0.4188 | 0.0500 | 0.0432 | 0.460 | +0.56 | 1.90 | 8.1 | 0.78 | 16.2 | 1.47 | 26.7 | 24 | 38 | — | -0.19 | 112 | — | +1.26 | en marcha. β +30% |
| 14 | 14/12 15:04 | escalon_b060 ([csv](../monitor_en_directo/datos/2026-12-14_15-03-40_balancin_escalon_b060.csv)) | 0.4188 | 0.0500 | 0.0432 | 0.598 | -0.00 | 2.32 | 11.9 | 0.29 | 19.8 | 1.51 | 27.2 | 20 | 90 | 5.19 | +1.64 | 138 | — | -0.89 | en marcha. β +30% |
