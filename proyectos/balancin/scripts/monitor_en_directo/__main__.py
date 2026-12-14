"""Punto de entrada para ejecutar el paquete como ``python3 monitor_en_directo/``."""
import pathlib
import runpy

runpy.run_path(pathlib.Path(__file__).with_name("monitor_balancin.py"), run_name="__main__")
