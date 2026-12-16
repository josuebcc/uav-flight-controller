"""Expresiones escalares de referencia en función del tiempo en segundos."""

import ast
import math
import operator

CONSTANTES = {"pi": math.pi, "tau": math.tau, "e": math.e}
FUNCIONES = {nombre: getattr(math, nombre) for nombre in (
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh",
    "sqrt", "exp", "log", "log10", "log2", "floor", "ceil", "trunc", "hypot",
)}
FUNCIONES.update(abs=abs, min=min, max=max)
BINARIAS = {
    ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
    ast.Div: operator.truediv, ast.Mod: operator.mod, ast.Pow: operator.pow,
}
UNARIAS = {ast.UAdd: operator.pos, ast.USub: operator.neg, ast.Not: operator.not_}
COMPARACIONES = {
    ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt,
    ast.GtE: operator.ge, ast.Eq: operator.eq, ast.NotEq: operator.ne,
}


def compilar_referencia(texto):
    """Devuelve una función numérica de t a partir de una expresión matemática."""
    if not texto.strip() or len(texto) > 256:
        raise ValueError("Escribe una expresión de hasta 256 caracteres")
    try:
        expresion = ast.parse(texto.strip().replace("^", "**"), mode="eval")
    except SyntaxError as error:
        raise ValueError(f"Sintaxis inválida ({error.msg})") from error
    if sum(1 for _ in ast.walk(expresion)) > 96:
        raise ValueError("La expresión es demasiado larga")

    evaluar = _compilar(expresion.body)

    def referencia(t):
        valor = evaluar(t)
        if not math.isfinite(valor):
            raise ValueError("la función no devuelve un número finito")
        return valor

    return referencia


def _compilar(nodo):
    match nodo:
        case ast.Constant(value=valor) if type(valor) in (int, float):
            numero = float(valor)
            if not math.isfinite(numero):
                raise ValueError("Usa constantes finitas")
            return lambda t: numero
        case ast.Name(id="t"):
            return lambda t: float(t)
        case ast.Name(id=nombre) if nombre in CONSTANTES:
            return lambda t: CONSTANTES[nombre]
        case ast.BinOp(left=a, op=op, right=b) if type(op) in BINARIAS:
            izquierda, derecha = _compilar(a), _compilar(b)
            operacion = BINARIAS[type(op)]
            return lambda t: float(operacion(izquierda(t), derecha(t)))
        case ast.UnaryOp(op=op, operand=a) if type(op) in UNARIAS:
            argumento = _compilar(a)
            operacion = UNARIAS[type(op)]
            return lambda t: float(operacion(argumento(t)))
        case ast.Call(func=ast.Name(id=nombre), args=args, keywords=[]) if nombre in FUNCIONES:
            argumentos = [_compilar(arg) for arg in args]
            funcion = FUNCIONES[nombre]
            return lambda t: float(funcion(*(arg(t) for arg in argumentos)))
        case ast.Compare(left=a, ops=ops, comparators=otros) if all(type(op) in COMPARACIONES for op in ops):
            operandos = [_compilar(arg) for arg in (a, *otros)]
            operaciones = [COMPARACIONES[type(op)] for op in ops]
            return lambda t: _comparar(t, operandos, operaciones)
        case ast.BoolOp(op=ast.And() | ast.Or(), values=valores):
            operandos = [_compilar(valor) for valor in valores]
            combinar = all if isinstance(nodo.op, ast.And) else any
            return lambda t: float(combinar(arg(t) for arg in operandos))
        case ast.IfExp(test=condicion, body=si, orelse=no):
            comprobar, verdadero, falso = (_compilar(arg) for arg in (condicion, si, no))
            return lambda t: verdadero(t) if comprobar(t) else falso(t)
        case _:
            raise ValueError("Usa t, números, operadores y funciones matemáticas como sin, sqrt o abs")


def _comparar(t, operandos, operaciones):
    anterior = operandos[0](t)
    for operacion, operando in zip(operaciones, operandos[1:]):
        siguiente = operando(t)
        if not operacion(anterior, siguiente):
            return 0.0
        anterior = siguiente
    return 1.0
