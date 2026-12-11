/**
 * @file estado.h
 * @brief Estimador de estado 
 *
 */

#ifndef ESTADO_H
#define ESTADO_H

/* Ejes de la placa (NWU): X hacia la flecha, Y a la izquierda, Z hacia arriba.
 * Positivos: roll = lado derecho abajo, pitch = morro abajo, yaw = giro a la
 * izquierda (regla de la mano derecha). */
typedef struct {
    /* Mundo: orientación respecto al horizonte (Fusion), en rad.
     * Sin magnetómetro, el yaw deriva poco a poco. */
    float roll;
    float pitch;
    float yaw;
    /* Cuerpo: velocidad de giro alrededor de los ejes X, Y, Z de la placa
     * (giroscopio sin bias), en rad/s. No son las derivadas de los ángulos. */
    float p;
    float q;
    float r;
} estado_t;

/* Inicializa IMU, Fusion y bias y activa la interrupción de dato listo de la
 * IMU (GYRO_INT). Llamar una sola vez, al arrancar.
 * Devuelve el código de error del driver (0 = bien). */
int estado_init(void);

/* Llamar desde la interrupción GYRO_INT: lee la muestra, actualiza Fusion y
 * guarda ángulos y velocidades. */
void estado_actualizar(void);

/* Copia coherente del estado: desactiva las interrupciones, copia y las
 * vuelve a activar. */
void estado_leer(estado_t *s);

#endif /* ESTADO_H */
