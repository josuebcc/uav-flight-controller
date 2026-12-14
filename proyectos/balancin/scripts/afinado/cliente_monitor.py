"""Cliente del puente TCP del monitor del balancín (monitor_en_directo, 127.0.0.1:5005).

Manda órdenes al monitor abierto, que las reenvía a la placa y las refleja en la ventana.
Además de pasar órdenes, aplica las reglas de seguridad del afinado:
  - ganancias dentro de los límites, una sola cada vez y como mucho un 30 % por paso;
  - "1" (encender) solo con confirmado=True (tras el "ok" del usuario);
  - esperar() vigila la telemetría y manda "0" si |τ| ≥ 0,2 N·m, aparece una oscilación
    rápida (> 2 Hz) que crece o el control se apaga (desde la ventana, o el paro del
    firmware a |roll| > 25°, que es el único límite de ángulo).

Uso como módulo:
    from cliente_monitor import ClienteMonitor
    m = ClienteMonitor()
    m.ganancias(0.1907, 0.0, 0.0333, 0.354)
    ruta = m.grabar("base_hover"); m.esperar(20); m.parar_grabacion()

Uso desde la terminal:
    python3 cliente_monitor.py estado
    python3 cliente_monitor.py k 0.1907 0.1418 0.0333 0.354
    python3 cliente_monitor.py esperar 5
    python3 cliente_monitor.py 1 --confirmado
"""
import re
import socket
import sys
import time
from collections import deque
from pathlib import Path

HOST, PUERTO = "127.0.0.1", 5005

# Reglas del afinado ------------------------------------------------------------------
LIMITES = {"Kp": (0.08, 0.5), "Ki": (0.0, 0.5), "Kd": (0.01, 0.08), "β": (0.0, 1.0)}
PASO_MAX = 0.30        # cambio relativo máximo por paso
TAU_SAT = 0.2          # N·m, |τ| a partir de aquí → apagar (la saturación real es 0,233 con u0 = 1200)
OSC_F_MIN = 2.0        # Hz, oscilación "rápida"
OSC_PP_MIN = 1.5       # °, pico a pico de roll (sin tendencia) para tenerla en cuenta
OSC_CRECE = 1.3        # el pico a pico del último segundo es ≥ 1,3 veces el del anterior

# Misma línea TEL que lee el monitor (mantener las dos en sintonía).
N = r"([-\d.]+)"
TEL = re.compile(rf"TEL t=(\d+) arm=([01]) ang=\({N},{N},{N}\) vel=\({N},{N},{N}\) "
                 rf"ref={N} tau={N} u=\({N},{N}\) rpm=\({N},{N},{N},{N}\) "
                 rf"k=\({N},{N},{N},{N}\)")


class Abortado(Exception):
    """La prueba se ha parado (ya se ha mandado "0")."""


class ClienteMonitor:
    def __init__(self, host=HOST, puerto=PUERTO, timeout=2.0):
        self.sock = socket.create_connection((host, puerto), timeout=timeout)
        self.entrada = self.sock.makefile("r", encoding="utf-8", newline="\n")

    # Órdenes básicas ----------------------------------------------------------------
    def orden(self, texto):
        """Manda una línea y devuelve la respuesta sin el "ok". Lanza RuntimeError si es "error"."""
        self.sock.sendall((texto.strip() + "\n").encode())
        respuesta = self.entrada.readline().strip()
        if not respuesta:
            raise ConnectionError("el monitor ha cerrado la conexión")
        estado, _, resto = respuesta.partition(" ")
        if estado != "ok":
            raise RuntimeError(f"{texto!r}: {resto}")
        return resto

    def estado(self):
        """Última telemetría como diccionario (ángulos en °, τ en N·m, edad en s)."""
        resto = self.orden("estado")
        edad, _, linea = resto.partition(" ")
        g = TEL.match(linea).groups()
        f = [float(x) for x in g]
        return dict(edad=float(edad.split("=")[1]), t_ms=int(g[0]), arm=g[1] == "1",
                    roll=f[2], pitch=f[3], yaw=f[4], p=f[5], q=f[6], r=f[7],
                    ref=f[8], tau=f[9], u1=f[10], u3=f[11], rpm=f[12:16], k=tuple(f[16:20]))

    def cerrar(self):
        self.sock.close()

    def apagar(self):
        """Manda "0". Nunca lanza: si falla, queda el botón OFF / Espacio de la ventana."""
        try:
            self.orden("0")
            return True
        except (OSError, RuntimeError) as error:
            print(f"¡No se pudo mandar '0' por el puente ({error})! Usa Espacio en la ventana.",
                  file=sys.stderr)
            return False

    def encender(self, confirmado=False):
        """Manda "1". Exige confirmado=True: el usuario tiene que haber dicho "ok" y sujetar la barra."""
        if not confirmado:
            raise PermissionError("encender exige el 'ok' del usuario (confirmado=True)")
        self.orden("1")

    def referencia(self, grados):
        self.orden(f"r {grados:.1f}")

    def grabar(self, nombre):
        return Path(self.orden(f"grabar {nombre}"))

    def parar_grabacion(self):
        return Path(self.orden("parar_grabacion"))

    # Ganancias con las reglas del afinado ---------------------------------------------
    def ganancias(self, kp, ki, kd, beta, deshacer=False):
        """Comprueba las reglas y manda "k". deshacer=True: volver a las anteriores (sin el 30 %)."""
        nuevas = dict(zip(LIMITES, (kp, ki, kd, beta)))
        for nombre, v in nuevas.items():
            lo, hi = LIMITES[nombre]
            if not lo <= v <= hi:
                raise ValueError(f"{nombre}={v:g} fuera de [{lo:g}, {hi:g}]")
        actuales = dict(zip(LIMITES, self.estado()["k"]))
        cambian = [n for n in LIMITES if abs(nuevas[n] - actuales[n]) > 5e-4]  # redondeo de TEL
        if not deshacer:
            if len(cambian) > 1:
                raise ValueError(f"una ganancia cada vez (cambian {', '.join(cambian)})")
            for n in cambian:
                antes, despues = actuales[n], nuevas[n]
                # Excepción: quitar Ki (Ki = 0) o volver a meterlo desde 0 (el 30 % de 0 es 0).
                if n == "Ki" and (antes == 0 or despues == 0):
                    continue
                if abs(despues - antes) > PASO_MAX * antes + 1e-6:
                    raise ValueError(f"{n}: {antes:g} → {despues:g} es más de un {PASO_MAX:.0%}")
        return self.orden(f"k {kp:.4f} {ki:.4f} {kd:.4f} {beta:.3f}")

    # Espera vigilada ------------------------------------------------------------------
    def esperar(self, segundos, vigilar=True, periodo=0.02):
        """Espera mirando la telemetría cada 20 ms. Si algo va mal manda "0" y lanza Abortado."""
        fin = time.monotonic() + segundos
        historia = deque()  # (t, roll) de los últimos 2 s, para la oscilación rápida
        ultimo_chequeo = 0.0
        estaba_armado = None
        while (ahora := time.monotonic()) < fin:
            e = self.estado()
            if vigilar:
                motivo = None
                if e["edad"] > 0.3:
                    motivo = f"sin telemetría desde hace {e['edad']:.1f} s"
                elif estaba_armado and not e["arm"]:
                    motivo = f"control apagado desde la ventana o por el firmware (roll = {e['roll']:+.1f}°)"
                elif e["arm"] and abs(e["tau"]) >= TAU_SAT:
                    motivo = f"τ saturado ({e['tau'] * 1000:+.0f} mN·m, roll = {e['roll']:+.1f}°)"
                historia.append((ahora, e["roll"]))
                while historia[0][0] < ahora - 2.0:
                    historia.popleft()
                if motivo is None and e["arm"] and ahora - ultimo_chequeo > 0.25:
                    ultimo_chequeo = ahora
                    motivo = oscilacion_rapida(historia, ahora)
                if motivo:
                    self.apagar()
                    raise Abortado(motivo)
                estaba_armado = e["arm"]
            time.sleep(periodo)


def sin_tendencia(muestras):
    """Quita la recta de mínimos cuadrados: deja lo rápido y quita la deriva y casi toda la oscilación lenta."""
    t = [m[0] for m in muestras]
    y = [m[1] for m in muestras]
    n, tm, ym = len(t), sum(t) / len(t), sum(y) / len(y)
    stt = sum((ti - tm) ** 2 for ti in t) or 1e-9
    pendiente = sum((ti - tm) * (yi - ym) for ti, yi in zip(t, y)) / stt
    return [yi - ym - pendiente * (ti - tm) for ti, yi in zip(t, y)]


def oscilacion_rapida(historia, ahora):
    """Devuelve el motivo si en roll hay una oscilación > 2 Hz que crece; si no, None.

    Se usa roll y no p: p trae ruido de ±15 °/s muestra a muestra que parece una
    oscilación rápida. Se miran dos ventanas de 1 s sin su tendencia lineal: frecuencia
    por cruces de cero (con histéresis, para no contar el ruido) y pico a pico.
    Crece si el pico a pico del último segundo es 1,3 veces el del anterior.
    """
    ultima = sin_tendencia([m for m in historia if m[0] >= ahora - 1.0])
    anterior = sin_tendencia([m for m in historia if ahora - 2.0 <= m[0] < ahora - 1.0] or [(0, 0)])
    if len(ultima) < 20 or len(anterior) < 20:
        return None
    pp_ultima = max(ultima) - min(ultima)
    pp_anterior = max(anterior) - min(anterior)
    if pp_ultima < OSC_PP_MIN or pp_ultima < OSC_CRECE * pp_anterior:
        return None
    banda = 0.2 * pp_ultima
    cruces, lado = 0, 0
    for y in ultima:
        nuevo = 1 if y > banda else -1 if y < -banda else lado
        if lado and nuevo != lado:
            cruces += 1
        lado = nuevo
    f = cruces / 2.0  # dos cruces por periodo, en 1 s
    if f > OSC_F_MIN:
        return f"oscilación rápida que crece (~{f:.1f} Hz, roll {pp_anterior:.1f} → {pp_ultima:.1f}° pp)"
    return None


def main(argv):
    if not argv:
        print(__doc__)
        return 1
    m = ClienteMonitor()
    try:
        if argv[0] == "1":
            m.encender(confirmado="--confirmado" in argv)
            print("ok 1")
        elif argv[0] == "k" and len(argv) >= 5:
            print("ok", m.ganancias(*map(float, argv[1:5]), deshacer="--deshacer" in argv))
        elif argv[0] == "esperar":
            m.esperar(float(argv[1]))
            print("ok")
        elif argv[0] == "estado":
            print(m.estado())
        else:
            print("ok", m.orden(" ".join(argv)))
    except Abortado as error:
        print(f"ABORTADO ('0' mandado): {error}", file=sys.stderr)
        return 2
    except (ValueError, PermissionError, RuntimeError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
