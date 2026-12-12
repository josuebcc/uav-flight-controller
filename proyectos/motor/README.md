# Motor

Caracterización del motor en banco: curva de empuje T(u), T(ω) y constante de tiempo.

| Carpeta o archivo | Contenido |
| --- | --- |
| [`caracterizador_de_motor/`](caracterizador_de_motor/) | Firmware de la controladora: DShot300 bidireccional y consola USB CDC. |
| [`scripts/adquisicion_ensayos/`](scripts/adquisicion_ensayos/) | Banco por USB serie, gráficas en directo y nuevas grabaciones en `datos/`. |
| [`scripts/curva_empuje/`](scripts/curva_empuje/) | Ajustes T = c_T·ω² y T(u), con el CSV del barrido DShot. |
| [`scripts/constante_tiempo/`](scripts/constante_tiempo/) | Ajuste de la constante de tiempo y el polo, con los CSV de escalones y las figuras de trabajo. |

Cada script encuentra sus datos junto a él y se puede lanzar desde cualquier carpeta.
Las figuras de la memoria se escriben en `memoria_TFM/capitulos/anexos/figuras/`.

## Entorno

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../README.md)).
`requirements.txt` solo documenta lo que usan estos scripts.

```bash
source ../../.venv/bin/activate
python scripts/adquisicion_ensayos/banco_motor.py
```
