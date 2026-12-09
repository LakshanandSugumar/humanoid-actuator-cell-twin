"""Scan-cycle runtime for compiled Structured Text.

``SoftPLC`` loads ``.st`` files, compiles them, and runs one PROGRAM per scan
like the cyclic main task of a PLC:

    plc = SoftPLC.from_files(["GVL_IO.st", "Main.st"], program="PRG_Main")
    plc.write("S1_PartAtEntry", True)   # process image of inputs
    plc.scan(10)                        # one 10 ms scan
    plc.read("S1_ConvInfeed")           # process image of outputs

Timers use the runtime's own clock, which only advances in ``scan``, so a
test that runs 1 000 scans of 10 ms sees exactly 10 s of PLC time.
"""

from __future__ import annotations

import math
from pathlib import Path

from .compiler import STError, compile_sources


class _Clock:
    now_ms = 0


CLOCK = _Clock()  # replaced per SoftPLC instance before each scan


def _int(v) -> int:
    if isinstance(v, float):
        return int(math.trunc(v))
    return int(v)


def _div(a, b):
    if isinstance(a, int) and isinstance(b, int) and not isinstance(a, bool):
        if b == 0:
            raise ZeroDivisionError("ST integer division by zero")
        q = abs(a) // abs(b)
        return q if (a >= 0) == (b >= 0) else -q
    return a / b


def _mod(a, b):
    return a - _div(a, b) * b


def _and(a, b):
    if isinstance(a, bool) or isinstance(b, bool):
        return bool(a) and bool(b)
    return a & b


def _or(a, b):
    if isinstance(a, bool) or isinstance(b, bool):
        return bool(a) or bool(b)
    return a | b


class STArray:
    def __init__(self, lo: int, hi: int, factory=None, items=None):
        self.lo, self.hi = lo, hi
        n = hi - lo + 1
        if items is not None:
            items = list(items) + [items[-1] if items else 0] * 0
            if len(items) < n:
                items += [type(items[0])() if items else 0] * (n - len(items))
            self.data = items[:n]
        else:
            self.data = [factory() for _ in range(n)]

    def _i(self, i: int) -> int:
        i = int(i)
        if not self.lo <= i <= self.hi:
            raise IndexError(f"ST array index {i} outside [{self.lo}..{self.hi}]")
        return i - self.lo

    def __getitem__(self, i):
        return self.data[self._i(i)]

    def __setitem__(self, i, v):
        self.data[self._i(i)] = v

    def __len__(self):
        return len(self.data)

    def __iter__(self):
        return iter(self.data)


# ----------------------------- standard FBs -----------------------------

class FB_TON:
    def __init__(self):
        self.IN = False
        self.PT = 0
        self.Q = False
        self.ET = 0
        self._start = None

    def __call__(self, IN=None, PT=None):
        if IN is not None:
            self.IN = bool(IN)
        if PT is not None:
            self.PT = int(PT)
        now = CLOCK.now_ms
        if self.IN:
            if self._start is None:
                self._start = now
            self.ET = min(now - self._start, self.PT)
            self.Q = self.ET >= self.PT
        else:
            self._start = None
            self.ET = 0
            self.Q = False


class FB_TOF:
    def __init__(self):
        self.IN = False
        self.PT = 0
        self.Q = False
        self.ET = 0
        self._fall = None

    def __call__(self, IN=None, PT=None):
        if IN is not None:
            self.IN = bool(IN)
        if PT is not None:
            self.PT = int(PT)
        now = CLOCK.now_ms
        if self.IN:
            self.Q = True
            self.ET = 0
            self._fall = None
        else:
            if self.Q:
                if self._fall is None:
                    self._fall = now
                self.ET = min(now - self._fall, self.PT)
                if self.ET >= self.PT:
                    self.Q = False


class FB_TP:
    def __init__(self):
        self.IN = False
        self.PT = 0
        self.Q = False
        self.ET = 0
        self._start = None
        self._prev = False

    def __call__(self, IN=None, PT=None):
        if IN is not None:
            self.IN = bool(IN)
        if PT is not None:
            self.PT = int(PT)
        now = CLOCK.now_ms
        if self.IN and not self._prev and self._start is None:
            self._start = now
        if self._start is not None:
            self.ET = min(now - self._start, self.PT)
            self.Q = self.ET < self.PT
            if not self.Q and not self.IN:
                self._start = None
                self.ET = 0
        else:
            self.Q = False
        self._prev = self.IN


class FB_R_TRIG:
    def __init__(self):
        self.CLK = False
        self.Q = False
        self._m = False

    def __call__(self, CLK=None):
        if CLK is not None:
            self.CLK = bool(CLK)
        self.Q = self.CLK and not self._m
        self._m = self.CLK


class FB_F_TRIG:
    def __init__(self):
        self.CLK = False
        self.Q = False
        self._m = False

    def __call__(self, CLK=None):
        if CLK is not None:
            self.CLK = bool(CLK)
        self.Q = (not self.CLK) and self._m
        self._m = self.CLK


class FB_CTU:
    def __init__(self):
        self.CU = False
        self.R = False
        self.PV = 0
        self.Q = False
        self.CV = 0
        self._m = False

    def __call__(self, CU=None, R=None, PV=None):
        if CU is not None:
            self.CU = bool(CU)
        if R is not None:
            self.R = bool(R)
        if PV is not None:
            self.PV = int(PV)
        if self.R:
            self.CV = 0
        elif self.CU and not self._m:
            self.CV += 1
        self._m = self.CU
        self.Q = self.CV >= self.PV


class FB_CTD:
    def __init__(self):
        self.CD = False
        self.LD = False
        self.PV = 0
        self.Q = False
        self.CV = 0
        self._m = False

    def __call__(self, CD=None, LD=None, PV=None):
        if CD is not None:
            self.CD = bool(CD)
        if LD is not None:
            self.LD = bool(LD)
        if PV is not None:
            self.PV = int(PV)
        if self.LD:
            self.CV = self.PV
        elif self.CD and not self._m:
            self.CV -= 1
        self._m = self.CD
        self.Q = self.CV <= 0


class FB_SR:
    def __init__(self):
        self.S1 = self.R = self.Q1 = False

    def __call__(self, S1=None, R=None):
        if S1 is not None:
            self.S1 = bool(S1)
        if R is not None:
            self.R = bool(R)
        self.Q1 = self.S1 or (self.Q1 and not self.R)


class FB_RS:
    def __init__(self):
        self.S = self.R1 = self.Q1 = False

    def __call__(self, S=None, R1=None):
        if S is not None:
            self.S = bool(S)
        if R1 is not None:
            self.R1 = bool(R1)
        self.Q1 = (not self.R1) and (self.S or self.Q1)


# ----------------------------- functions -----------------------------

def _limit(mn, v, mx):
    return max(mn, min(v, mx))


FUNCTIONS = {
    "_fn_ABS": abs,
    "_fn_MIN": min,
    "_fn_MAX": max,
    "_fn_LIMIT": _limit,
    "_fn_SEL": lambda g, a, b: b if g else a,
    "_fn_SQRT": math.sqrt,
    "_fn_TRUNC": lambda x: int(math.trunc(x)),
}


def _conv(target: str):
    t = target.upper()
    if t == "BOOL":
        return bool
    if t in ("REAL", "LREAL"):
        return float
    if t == "STRING":
        return str
    return _int


_CONV_TYPES = ["BOOL", "BYTE", "WORD", "DWORD", "SINT", "INT", "DINT", "LINT", "USINT", "UINT",
               "UDINT", "REAL", "LREAL", "TIME", "STRING"]
for _a in _CONV_TYPES:
    for _b in _CONV_TYPES:
        if _a != _b:
            FUNCTIONS[f"_fn_{_a}_TO_{_b}"] = _conv(_b)


class SoftPLC:
    def __init__(self, sources: list[tuple[str, str]], program: str):
        self.py_source, self.global_decls, self.pous = compile_sources(sources)
        ns: dict = {
            "_int": _int, "_div": _div, "_mod": _mod, "_and": _and, "_or": _or, "STArray": STArray,
            "FB_TON": FB_TON, "FB_TOF": FB_TOF, "FB_TP": FB_TP, "FB_R_TRIG": FB_R_TRIG,
            "FB_F_TRIG": FB_F_TRIG, "FB_CTU": FB_CTU, "FB_CTD": FB_CTD, "FB_SR": FB_SR, "FB_RS": FB_RS,
        }
        ns.update(FUNCTIONS)
        code = compile(self.py_source, "<st-generated>", "exec")
        exec(code, ns)  # noqa: S102 - code is generated from our own ST sources
        self.ns = ns
        self.now_ms = 0
        self.scan_count = 0
        CLOCK.now_ms = 0
        ns["G"] = None
        self.G = ns["_Globals"]()
        ns["G"] = self.G
        prg_cls = ns.get(f"POU_{program}")
        if prg_cls is None:
            raise STError(f"PROGRAM {program} not found")
        self.program = prg_cls()
        self.addresses = {d.name: d.address for d in self.global_decls if d.address}

    @classmethod
    def from_files(cls, paths: list[str | Path], program: str) -> "SoftPLC":
        sources = [(Path(p).name, Path(p).read_text(encoding="utf-8")) for p in paths]
        return cls(sources, program)

    # process image access by global variable name
    def write(self, name: str, value) -> None:
        attr = "v_" + name
        if not hasattr(self.G, attr):
            raise KeyError(name)
        setattr(self.G, attr, value)

    def read(self, name: str):
        return getattr(self.G, "v_" + name)

    def read_path(self, path: str):
        """Read ``Instance.Member.Sub`` starting at the globals or the program."""
        parts = path.split(".")
        obj = self.G if hasattr(self.G, "v_" + parts[0]) else self.program
        for p in parts:
            obj = getattr(obj, "v_" + p) if hasattr(obj, "v_" + p) else getattr(obj, p)
        return obj

    def globals_dict(self) -> dict[str, object]:
        return {d.name: getattr(self.G, "v_" + d.name) for d in self.global_decls
                if not hasattr(getattr(self.G, "v_" + d.name), "__dict__")}

    def scan(self, dt_ms: int = 10) -> None:
        self.now_ms += int(dt_ms)
        CLOCK.now_ms = self.now_ms
        self.program._body()
        self.scan_count += 1


def _scan_io(self: SoftPLC, inputs: dict, dt_ms: int = 10, outputs: list[str] | None = None) -> dict:
    """Write inputs by tag name, run one scan, return outputs by tag name.

    ``outputs`` defaults to every global with a %Q address."""
    for k, v in inputs.items():
        self.write(k, v)
    self.scan(dt_ms)
    names = outputs or [n for n, a in self.addresses.items() if a.startswith("%Q")]
    return {n: self.read(n) for n in names}


SoftPLC.scan_io = _scan_io  # type: ignore[attr-defined]
