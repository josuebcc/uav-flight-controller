/**
 * @file filtro.h
 * @brief Filtros IIR discretos (paso bajo de 1.er/2.º orden y notch biquad), igual que filtro.py
 *
 *   Forma Directa II Transpuesta (orden ≤ 2, ganancia DC unidad):
 *     y_k    = b0·x_k + z1
 *     z1_k+1 = b1·x_k − a1·y_k + z2
 *     z2_k+1 = b2·x_k − a2·y_k
 *
 *   - Paso bajo de 1.er orden:
 *       T_f·ẏ_f = −y_f + x,   T_f = 1/(2π·f_c),   a = h/(T_f + h)
 *       b0 = a,   a1 = a − 1,   b1 = b2 = a2 = 0
 *   - Paso bajo de 2.º orden (Butterworth, Q = 1/√2):
 *       ω_0 = 2π·f_c·h,   α = sin(ω_0)/(2Q)
 *       b0 = b2 = (1 − cos(ω_0))/(2·(1 + α)),   b1 = 2·b0
 *       a1 = −2·cos(ω_0)/(1 + α),               a2 = (1 − α)/(1 + α)
 *   - Notch biquad (frecuencia central f_0 y factor de calidad Q):
 *       ω_0 = 2π·f_0·h,   α = sin(ω_0)/(2Q)
 *       b0 = b2 = 1/(1 + α),   b1 = a1 = −2·cos(ω_0)/(1 + α),   a2 = (1 − α)/(1 + α)
 */

#ifndef FILTRO_H
#define FILTRO_H

/* Común ---------------------------------------------------------------------*/

typedef struct {
    float b0, b1, b2; /* coeficientes de la entrada */
    float a1, a2;     /* coeficientes de la realimentación (a0 = 1) */
    float z1, z2;     /* estados internos */
    float f_0;        /* frecuencia de corte o central actual (Hz) */
    float q;          /* factor de calidad */
    float h;          /* periodo de muestreo (s) */
} filtro_t;

/* Lleva los estados al equilibrio para una señal constante (sin salto al armar). */
void filtro_reiniciar(filtro_t *f, float valor);

/* Un paso: recibe la muestra x y devuelve la salida filtrada. */
float filtro_actualizar(filtro_t *f, float x);

/* Paso bajo -----------------------------------------------------------------*/

/* Configura un paso bajo de orden 1 o 2 (Butterworth) con corte f_c (Hz) y periodo h (s). */
void filtro_paso_bajo_init(filtro_t *f, float f_c, float h, int orden);

/* Notch ---------------------------------------------------------------------*/

#define NOTCH_F0_INICIAL 104.0f /* frecuencia de reposo a 920 DShot (Hz) */

/* Configura un notch en f_0 (Hz) con factor Q y periodo h (s), y estados a 0. */
void filtro_notch_init(filtro_t *f, float f_0, float q, float h);

/* Recalcula los coeficientes para una nueva f_0 (Hz) sin borrar los estados. */
void filtro_notch_set_freq(filtro_t *f, float f_0);

/* Centra el notch en RPM/60 (Hz) suavizado; por debajo del mínimo lo aparca en NOTCH_F0_INICIAL. */
void filtro_notch_actualizar_rpm(filtro_t *n, filtro_t *suavizador, float rpm);

#endif /* FILTRO_H */
