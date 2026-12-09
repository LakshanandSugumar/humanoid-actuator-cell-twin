"""IEC 61131-3 Structured Text to Python compiler (the subset this cell uses).

Supported:

* ``VAR_GLOBAL`` blocks (with optional ``AT %IX0.0`` / ``AT %QX1.0`` / ``AT %IW10``
  addresses and ``CONSTANT``), ``TYPE`` is not supported.
* ``FUNCTION_BLOCK``, ``PROGRAM`` and ``FUNCTION`` with ``VAR_INPUT``,
  ``VAR_OUTPUT``, ``VAR_IN_OUT`` (by reference is not modelled, treated as
  input), ``VAR``, ``VAR_TEMP`` and ``VAR CONSTANT`` sections.
* Types: BOOL, BYTE, WORD, DWORD, SINT, INT, DINT, LINT, USINT, UINT, UDINT,
  REAL, LREAL, TIME, STRING, function block types, ``ARRAY[a..b] OF <type>``.
* Statements: assignment, IF / ELSIF / ELSE, CASE (single values, lists,
  ranges, ELSE), FOR, WHILE, REPEAT, EXIT, RETURN, FB calls with named inputs.
* Expressions: OR, XOR, AND / &, = <>, < > <= >=, + -, * / MOD, NOT, unary -,
  literals (TRUE/FALSE, integers incl. 16#FF and 2#1010, reals, T#1s500ms,
  strings), member access, array index, function calls.

The generated Python mirrors the source one to one, so a failing test points
at the ST line (each statement carries its source line in a comment and the
compiler errors give file:line).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

# --------------------------------------------------------------------------
# Lexer
# --------------------------------------------------------------------------

KEYWORDS = {
    "VAR_GLOBAL", "VAR_INPUT", "VAR_OUTPUT", "VAR_IN_OUT", "VAR", "VAR_TEMP", "END_VAR",
    "CONSTANT", "RETAIN", "AT",
    "FUNCTION_BLOCK", "END_FUNCTION_BLOCK", "PROGRAM", "END_PROGRAM", "FUNCTION", "END_FUNCTION",
    "IF", "THEN", "ELSIF", "ELSE", "END_IF", "CASE", "OF", "END_CASE",
    "FOR", "TO", "BY", "DO", "END_FOR", "WHILE", "END_WHILE", "REPEAT", "UNTIL", "END_REPEAT",
    "EXIT", "RETURN", "AND", "OR", "XOR", "NOT", "MOD", "TRUE", "FALSE", "ARRAY",
}

TOKEN_RE = re.compile(
    r"""
    (?P<ws>[ \t\r]+)
  | (?P<nl>\n)
  | (?P<bcomment>\(\*.*?\*\))
  | (?P<lcomment>//[^\n]*)
  | (?P<pragma>\{[^}]*\})
  | (?P<time>(?:T|TIME|LT|LTIME)\#[-0-9a-zA-Z_.]+)
  | (?P<based>(?:2|8|16)\#[0-9A-Fa-f_]+)
  | (?P<typed>[A-Za-z]+\#[-+0-9.eE_]+)
  | (?P<real>\d[\d_]*\.\d[\d_]*(?:[eE][-+]?\d+)?)
  | (?P<int>\d[\d_]*)
  | (?P<string>'[^']*')
  | (?P<addr>%[IQM][XBWD]?\d+(?:\.\d+)?)
  | (?P<ident>[A-Za-z_][A-Za-z0-9_]*)
  | (?P<op>:=|=>|<>|<=|>=|\.\.|[-+*/=<>():;,.\[\]&])
    """,
    re.VERBOSE | re.DOTALL,
)


@dataclass
class Tok:
    kind: str  # kw, ident, int, real, time, bool, string, addr, op, eof
    value: object
    line: int
    file: str

    def __repr__(self) -> str:  # pragma: no cover - debug aid
        return f"{self.kind}:{self.value}@{self.line}"


class STError(Exception):
    pass


_TIME_UNITS = {"d": 86400000.0, "h": 3600000.0, "m": 60000.0, "s": 1000.0, "ms": 1.0}


def parse_time_literal(text: str) -> int:
    body = text.split("#", 1)[1].lower().replace("_", "")
    neg = body.startswith("-")
    body = body.lstrip("-")
    total = 0.0
    for num, unit in re.findall(r"(\d+(?:\.\d+)?)(ms|d|h|m|s)", body):
        total += float(num) * _TIME_UNITS[unit]
    if not total and not re.fullmatch(r"0+(ms|s|m|h|d)?", body):
        if not re.search(r"\d", body):
            raise ValueError(text)
    return -int(round(total)) if neg else int(round(total))


def tokenize(src: str, file: str = "<st>") -> list[Tok]:
    toks: list[Tok] = []
    line = 1
    pos = 0
    while pos < len(src):
        m = TOKEN_RE.match(src, pos)
        if not m:
            raise STError(f"{file}:{line}: unexpected character {src[pos]!r}")
        kind = m.lastgroup
        text = m.group()
        pos = m.end()
        if kind == "nl":
            line += 1
            continue
        if kind in ("ws", "lcomment", "pragma"):
            continue
        if kind == "bcomment":
            line += text.count("\n")
            continue
        if kind == "time":
            toks.append(Tok("time", parse_time_literal(text), line, file))
        elif kind == "based":
            base, digits = text.split("#")
            toks.append(Tok("int", int(digits.replace("_", ""), int(base)), line, file))
        elif kind == "typed":
            prefix, val = text.split("#", 1)
            val = val.replace("_", "")
            if prefix.upper() in ("REAL", "LREAL"):
                toks.append(Tok("real", float(val), line, file))
            elif prefix.upper() == "BOOL":
                toks.append(Tok("bool", val not in ("0", "FALSE"), line, file))
            else:
                toks.append(Tok("int", int(float(val)), line, file))
        elif kind == "real":
            toks.append(Tok("real", float(text.replace("_", "")), line, file))
        elif kind == "int":
            toks.append(Tok("int", int(text.replace("_", "")), line, file))
        elif kind == "string":
            toks.append(Tok("string", text[1:-1], line, file))
        elif kind == "addr":
            toks.append(Tok("addr", text, line, file))
        elif kind == "ident":
            up = text.upper()
            if up in ("TRUE", "FALSE"):
                toks.append(Tok("bool", up == "TRUE", line, file))
            elif up in KEYWORDS:
                toks.append(Tok("kw", up, line, file))
            else:
                toks.append(Tok("ident", text, line, file))
        else:
            toks.append(Tok("op", text, line, file))
    toks.append(Tok("eof", None, line, file))
    return toks


# --------------------------------------------------------------------------
# AST
# --------------------------------------------------------------------------

ELEMENTARY = {
    "BOOL": False, "BYTE": 0, "WORD": 0, "DWORD": 0, "LWORD": 0,
    "SINT": 0, "INT": 0, "DINT": 0, "LINT": 0, "USINT": 0, "UINT": 0, "UDINT": 0, "ULINT": 0,
    "REAL": 0.0, "LREAL": 0.0, "TIME": 0, "LTIME": 0, "STRING": "",
}
INT_TYPES = {"BYTE", "WORD", "DWORD", "LWORD", "SINT", "INT", "DINT", "LINT", "USINT", "UINT", "UDINT", "ULINT", "TIME", "LTIME"}


@dataclass
class TypeRef:
    name: str  # upper-case elementary or FB name as written
    array: tuple[int, int] | None = None


@dataclass
class VarDecl:
    name: str
    type: TypeRef
    section: str  # VAR_INPUT, VAR_OUTPUT, VAR, VAR_GLOBAL, ...
    init: object = None  # expression node or None
    address: str | None = None
    constant: bool = False
    line: int = 0


@dataclass
class POU:
    kind: str  # FUNCTION_BLOCK | PROGRAM | FUNCTION
    name: str
    vars: list[VarDecl]
    body: list
    ret_type: TypeRef | None = None
    file: str = ""
    line: int = 0


# Expression nodes are tuples: ("lit", v) ("name", n) ("member", e, n)
# ("index", e, idx) ("un", op, e) ("bin", op, a, b) ("call", name, args, named)
# Statement nodes are tuples whose last element is the source line.


class Parser:
    def __init__(self, toks: list[Tok]):
        self.t = toks
        self.i = 0

    # helpers
    @property
    def cur(self) -> Tok:
        return self.t[self.i]

    def err(self, msg: str) -> STError:
        c = self.cur
        return STError(f"{c.file}:{c.line}: {msg} (got {c.kind} {c.value!r})")

    def is_kw(self, *names: str) -> bool:
        return self.cur.kind == "kw" and self.cur.value in names

    def is_op(self, *ops: str) -> bool:
        return self.cur.kind == "op" and self.cur.value in ops

    def take(self) -> Tok:
        tok = self.cur
        self.i += 1
        return tok

    def expect_kw(self, name: str) -> Tok:
        if not self.is_kw(name):
            raise self.err(f"expected {name}")
        return self.take()

    def expect_op(self, op: str) -> Tok:
        if not self.is_op(op):
            raise self.err(f"expected '{op}'")
        return self.take()

    def expect_ident(self) -> str:
        if self.cur.kind != "ident":
            raise self.err("expected identifier")
        return self.take().value  # type: ignore[return-value]

    def skip_semis(self) -> None:
        while self.is_op(";"):
            self.take()

    # top level
    def parse_unit(self) -> tuple[list[VarDecl], list[POU]]:
        globals_: list[VarDecl] = []
        pous: list[POU] = []
        while self.cur.kind != "eof":
            if self.is_kw("VAR_GLOBAL"):
                globals_.extend(self.parse_var_section())
            elif self.is_kw("FUNCTION_BLOCK", "PROGRAM", "FUNCTION"):
                pous.append(self.parse_pou())
            elif self.is_op(";"):
                self.take()
            else:
                raise self.err("expected VAR_GLOBAL, FUNCTION_BLOCK, PROGRAM or FUNCTION")
        return globals_, pous

    def parse_pou(self) -> POU:
        start = self.take()
        kind = start.value
        name = self.expect_ident()
        ret = None
        if kind == "FUNCTION":
            self.expect_op(":")
            ret = self.parse_type()
        vars_: list[VarDecl] = []
        while self.is_kw("VAR_INPUT", "VAR_OUTPUT", "VAR_IN_OUT", "VAR", "VAR_TEMP"):
            vars_.extend(self.parse_var_section())
        end = "END_" + kind
        body = self.parse_stmts({end})
        self.expect_kw(end)
        return POU(kind, name, vars_, body, ret, start.file, start.line)  # type: ignore[arg-type]

    def parse_var_section(self) -> list[VarDecl]:
        section = self.take().value
        constant = False
        while self.is_kw("CONSTANT", "RETAIN"):
            if self.take().value == "CONSTANT":
                constant = True
        decls: list[VarDecl] = []
        while not self.is_kw("END_VAR"):
            line = self.cur.line
            names = [self.expect_ident()]
            while self.is_op(","):
                self.take()
                names.append(self.expect_ident())
            addr = None
            if self.is_kw("AT"):
                self.take()
                if self.cur.kind != "addr":
                    raise self.err("expected address after AT")
                addr = self.take().value
            self.expect_op(":")
            typ = self.parse_type()
            init = None
            if self.is_op(":="):
                self.take()
                if self.is_op("["):
                    init = self.parse_array_init()
                else:
                    init = self.parse_expr()
            self.expect_op(";")
            for n in names:
                decls.append(VarDecl(n, typ, section, init, addr, constant, line))  # type: ignore[arg-type]
        self.expect_kw("END_VAR")
        return decls

    def parse_array_init(self):
        self.expect_op("[")
        items = [self.parse_expr()]
        while self.is_op(","):
            self.take()
            items.append(self.parse_expr())
        self.expect_op("]")
        return ("arrinit", items)

    def parse_type(self) -> TypeRef:
        if self.is_kw("ARRAY"):
            self.take()
            self.expect_op("[")
            lo = self.parse_const_int()
            self.expect_op("..")
            hi = self.parse_const_int()
            self.expect_op("]")
            self.expect_kw("OF")
            inner = self.parse_type()
            return TypeRef(inner.name, (lo, hi))
        name = self.expect_ident()
        up = name.upper()
        if up == "STRING" and self.is_op("["):
            self.take()
            self.parse_const_int()
            self.expect_op("]")
        return TypeRef(up if up in ELEMENTARY else name)

    def parse_const_int(self) -> int:
        neg = False
        if self.is_op("-"):
            self.take()
            neg = True
        if self.cur.kind != "int":
            raise self.err("expected integer constant")
        v = int(self.take().value)  # type: ignore[arg-type]
        return -v if neg else v

    # statements
    def parse_stmts(self, enders: set[str]) -> list:
        out = []
        while True:
            self.skip_semis()
            c = self.cur
            if c.kind == "eof":
                raise self.err("unexpected end of file")
            if c.kind == "kw" and c.value in enders:
                return out
            out.append(self.parse_stmt())

    def parse_stmt(self):
        c = self.cur
        line = c.line
        if c.kind == "kw":
            k = c.value
            if k == "IF":
                return self.parse_if()
            if k == "CASE":
                return self.parse_case()
            if k == "FOR":
                self.take()
                var = self.expect_ident()
                self.expect_op(":=")
                a = self.parse_expr()
                self.expect_kw("TO")
                b = self.parse_expr()
                step = ("lit", 1)
                if self.is_kw("BY"):
                    self.take()
                    step = self.parse_expr()
                self.expect_kw("DO")
                body = self.parse_stmts({"END_FOR"})
                self.expect_kw("END_FOR")
                return ("for", var, a, b, step, body, line)
            if k == "WHILE":
                self.take()
                cond = self.parse_expr()
                self.expect_kw("DO")
                body = self.parse_stmts({"END_WHILE"})
                self.expect_kw("END_WHILE")
                return ("while", cond, body, line)
            if k == "REPEAT":
                self.take()
                body = self.parse_stmts({"UNTIL"})
                self.expect_kw("UNTIL")
                cond = self.parse_expr()
                self.expect_kw("END_REPEAT")
                return ("repeat", body, cond, line)
            if k == "EXIT":
                self.take()
                return ("exit", line)
            if k == "RETURN":
                self.take()
                return ("return", line)
            raise self.err("unexpected keyword")
        target = self.parse_postfix()
        if self.is_op(":="):
            self.take()
            value = self.parse_expr()
            return ("assign", target, value, line)
        if target[0] == "call":
            return ("callstmt", target, line)
        raise self.err("expected ':=' or a call")

    def parse_if(self):
        line = self.take().line
        branches = []
        cond = self.parse_expr()
        self.expect_kw("THEN")
        body = self.parse_stmts({"ELSIF", "ELSE", "END_IF"})
        branches.append((cond, body))
        orelse: list = []
        while True:
            if self.is_kw("ELSIF"):
                self.take()
                cond = self.parse_expr()
                self.expect_kw("THEN")
                body = self.parse_stmts({"ELSIF", "ELSE", "END_IF"})
                branches.append((cond, body))
            elif self.is_kw("ELSE"):
                self.take()
                orelse = self.parse_stmts({"END_IF"})
            else:
                break
        self.expect_kw("END_IF")
        return ("if", branches, orelse, line)

    def parse_case(self):
        line = self.take().line
        sel = self.parse_expr()
        self.expect_kw("OF")
        cases = []
        orelse: list = []
        while True:
            self.skip_semis()
            if self.is_kw("END_CASE"):
                break
            if self.is_kw("ELSE"):
                self.take()
                orelse = self.parse_stmts({"END_CASE"})
                break
            labels = [self.parse_case_label()]
            while self.is_op(","):
                self.take()
                labels.append(self.parse_case_label())
            self.expect_op(":")
            body = self._parse_case_body()
            cases.append((labels, body))
        self.expect_kw("END_CASE")
        return ("case", sel, cases, orelse, line)

    def parse_case_label(self):
        a = self.parse_expr()
        if self.is_op(".."):
            self.take()
            b = self.parse_expr()
            return ("range", a, b)
        return ("one", a)

    def _looks_like_label(self) -> bool:
        # A case label starts with a constant (or constant name) followed by
        # ':' , ',' or '..'. An assignment target is followed by ':=' or '.'/'['/'('.
        j = self.i
        t = self.t
        if t[j].kind == "op" and t[j].value == "-":
            j += 1
        if t[j].kind not in ("int", "ident"):
            return False
        nxt = t[j + 1]
        return nxt.kind == "op" and nxt.value in (":", ",", "..")

    def _parse_case_body(self) -> list:
        out = []
        while True:
            self.skip_semis()
            if self.is_kw("END_CASE", "ELSE") or self._looks_like_label():
                return out
            out.append(self.parse_stmt())

    # expressions
    def parse_expr(self):
        return self.parse_or()

    def _binary(self, sub, ops: tuple[str, ...], kw: bool):
        left = sub()
        while (self.is_kw(*ops) if kw else self.is_op(*ops)):
            op = self.take().value
            right = sub()
            left = ("bin", op, left, right)
        return left

    def parse_or(self):
        return self._binary(self.parse_xor, ("OR",), True)

    def parse_xor(self):
        return self._binary(self.parse_and, ("XOR",), True)

    def parse_and(self):
        left = self.parse_eq()
        while self.is_kw("AND") or self.is_op("&"):
            self.take()
            left = ("bin", "AND", left, self.parse_eq())
        return left

    def parse_eq(self):
        return self._binary(self.parse_rel, ("=", "<>"), False)

    def parse_rel(self):
        return self._binary(self.parse_add, ("<", ">", "<=", ">="), False)

    def parse_add(self):
        return self._binary(self.parse_mul, ("+", "-"), False)

    def parse_mul(self):
        left = self.parse_unary()
        while self.is_op("*", "/") or self.is_kw("MOD"):
            op = self.take().value
            left = ("bin", op, left, self.parse_unary())
        return left

    def parse_unary(self):
        if self.is_kw("NOT"):
            self.take()
            return ("un", "NOT", self.parse_unary())
        if self.is_op("-"):
            self.take()
            return ("un", "-", self.parse_unary())
        if self.is_op("+"):
            self.take()
            return self.parse_unary()
        return self.parse_postfix()

    def parse_postfix(self):
        c = self.cur
        if c.kind in ("int", "real", "time", "bool", "string"):
            self.take()
            return ("lit", c.value)
        if self.is_op("("):
            self.take()
            e = self.parse_expr()
            self.expect_op(")")
            node = e
        elif c.kind == "ident":
            node = ("name", self.take().value)
        else:
            raise self.err("expected expression")
        while True:
            if self.is_op("."):
                self.take()
                node = ("member", node, self.expect_ident())
            elif self.is_op("["):
                self.take()
                idx = self.parse_expr()
                self.expect_op("]")
                node = ("index", node, idx)
            elif self.is_op("(") and node[0] in ("name",):
                self.take()
                args: list = []
                named: list = []
                if not self.is_op(")"):
                    while True:
                        if (self.cur.kind == "ident" and self.t[self.i + 1].kind == "op"
                                and self.t[self.i + 1].value in (":=", "=>")):
                            pname = self.take().value
                            arrow = self.take().value
                            if arrow == "=>":
                                named.append((pname, ("out", self.parse_postfix())))
                            else:
                                named.append((pname, self.parse_expr()))
                        else:
                            args.append(self.parse_expr())
                        if self.is_op(","):
                            self.take()
                            continue
                        break
                self.expect_op(")")
                node = ("call", node[1], args, named)
            else:
                return node


# --------------------------------------------------------------------------
# Code generation
# --------------------------------------------------------------------------

BUILTIN_FBS = {"TON", "TOF", "TP", "R_TRIG", "F_TRIG", "CTU", "CTD", "SR", "RS"}


def _py_name(n: str) -> str:
    return "v_" + n


@dataclass
class Scope:
    pou: POU | None
    locals: dict[str, VarDecl] = field(default_factory=dict)
    globals: dict[str, VarDecl] = field(default_factory=dict)


class CodeGen:
    def __init__(self, globals_: list[VarDecl], pous: list[POU]):
        self.globals = {g.name.upper(): g for g in globals_}
        self.pous = {p.name.upper(): p for p in pous}
        self.lines: list[str] = []
        self.tmp = 0

    # ---- type helpers ----
    def fb_type(self, name: str) -> str | None:
        up = name.upper()
        if up in BUILTIN_FBS:
            return up
        if up in self.pous and self.pous[up].kind in ("FUNCTION_BLOCK", "PROGRAM"):
            return self.pous[up].name
        return None

    def default_expr(self, t: TypeRef) -> str:
        if t.name in ELEMENTARY:
            base = repr(ELEMENTARY[t.name])
        else:
            fb = self.fb_type(t.name)
            if fb is None:
                raise STError(f"unknown type {t.name}")
            base = f"FB_{fb.upper()}()" if fb.upper() in BUILTIN_FBS else f"POU_{fb}()"
        if t.array:
            lo, hi = t.array
            return f"STArray({lo}, {hi}, lambda: {base})"
        return base

    def init_expr(self, d: VarDecl, scope: Scope) -> str:
        if d.init is None:
            return self.default_expr(d.type)
        if isinstance(d.init, tuple) and d.init[0] == "arrinit":
            lo, hi = d.type.array or (0, len(d.init[1]) - 1)
            items = ", ".join(self.expr(e, scope) for e in d.init[1])
            return f"STArray({lo}, {hi}, None, [{items}])"
        return self.coerce(d.type, self.expr(d.init, scope))

    def coerce(self, t: TypeRef | None, code: str) -> str:
        if t is None or t.array:
            return code
        if t.name == "BOOL":
            return f"bool({code})"
        if t.name in INT_TYPES:
            return f"_int({code})"
        if t.name in ("REAL", "LREAL"):
            return f"float({code})"
        return code

    def type_of(self, node, scope: Scope) -> TypeRef | None:
        if node[0] == "name":
            d = self.lookup(node[1], scope)
            return d.type if d else None
        if node[0] == "index":
            t = self.type_of(node[1], scope)
            return TypeRef(t.name) if t else None
        if node[0] == "member":
            t = self.type_of(node[1], scope)
            if t is None:
                return None
            fb = self.fb_type(t.name)
            if fb and fb.upper() in self.pous:
                for v in self.pous[fb.upper()].vars:
                    if v.name.upper() == node[2].upper():
                        return v.type
            if fb and fb.upper() in BUILTIN_FBS:
                return TypeRef(BUILTIN_MEMBER_TYPES.get(node[2].upper(), "BOOL"))
        return None

    def lookup(self, name: str, scope: Scope) -> VarDecl | None:
        up = name.upper()
        if up in scope.locals:
            return scope.locals[up]
        return self.globals.get(up)

    # ---- expressions ----
    def ref(self, node, scope: Scope) -> str:
        kind = node[0]
        if kind == "name":
            up = node[1].upper()
            if up in scope.locals:
                return f"self.{_py_name(scope.locals[up].name)}"
            if up in self.globals:
                return f"G.{_py_name(self.globals[up].name)}"
            if scope.pou and scope.pou.kind == "FUNCTION" and up == scope.pou.name.upper():
                return "self._ret"
            raise STError(f"{scope.pou.file if scope.pou else ''}: unknown variable {node[1]!r}"
                          + (f" in {scope.pou.name}" if scope.pou else ""))
        if kind == "member":
            base_t = self.type_of(node[1], scope)
            base = self.ref(node[1], scope)
            mname = node[2]
            if base_t is not None:
                fb = self.fb_type(base_t.name)
                if fb and fb.upper() in BUILTIN_FBS:
                    return f"{base}.{mname.upper()}"
                if fb and fb.upper() in self.pous:
                    names = {v.name.upper(): v.name for v in self.pous[fb.upper()].vars}
                    if mname.upper() not in names:
                        raise STError(f"{fb} has no member {mname}")
                    return f"{base}.{_py_name(names[mname.upper()])}"
            return f"{base}.{_py_name(mname)}"
        if kind == "index":
            return f"{self.ref(node[1], scope)}[{self.expr(node[2], scope)}]"
        raise STError(f"not assignable: {node}")

    def expr(self, node, scope: Scope) -> str:
        kind = node[0]
        if kind == "lit":
            return repr(node[1])
        if kind in ("name", "member", "index"):
            if kind == "name":
                up = node[1].upper()
                if up not in scope.locals and up not in self.globals and up in self.pous \
                        and self.pous[up].kind == "FUNCTION":
                    raise STError(f"function {node[1]} used without ()")
            return self.ref(node, scope)
        if kind == "un":
            op, e = node[1], self.expr(node[2], scope)
            return f"(not {e})" if op == "NOT" else f"(-{e})"
        if kind == "bin":
            op = node[1]
            a = self.expr(node[2], scope)
            b = self.expr(node[3], scope)
            if op == "AND":
                return f"_and({a}, {b})"
            if op == "OR":
                return f"_or({a}, {b})"
            if op == "XOR":
                return f"(bool({a}) != bool({b}))"
            if op == "=":
                return f"({a} == {b})"
            if op == "<>":
                return f"({a} != {b})"
            if op == "/":
                return f"_div({a}, {b})"
            if op == "MOD":
                return f"_mod({a}, {b})"
            return f"({a} {op} {b})"
        if kind == "call":
            name = node[1]
            up = name.upper()
            args = [self.expr(a, scope) for a in node[2]]
            if up in self.pous and self.pous[up].kind == "FUNCTION":
                f = self.pous[up]
                inputs = [v for v in f.vars if v.section in ("VAR_INPUT", "VAR_IN_OUT")]
                kv = []
                for v, a in zip(inputs, args):
                    kv.append(f"{_py_name(v.name)}={a}")
                names = {v.name.upper(): v.name for v in inputs}
                for pname, pexpr in node[3]:
                    kv.append(f"{_py_name(names[pname.upper()])}={self.expr(pexpr, scope)}")
                return f"POU_{f.name}()._call({', '.join(kv)})"
            return f"_fn_{up}({', '.join(args)})"
        raise STError(f"cannot compile expression {node}")

    # ---- statements ----
    def emit(self, indent: int, text: str) -> None:
        self.lines.append("    " * indent + text)

    def stmts(self, body: list, scope: Scope, indent: int) -> None:
        if not body:
            self.emit(indent, "pass")
            return
        for s in body:
            self.stmt(s, scope, indent)

    def stmt(self, s, scope: Scope, indent: int) -> None:
        kind = s[0]
        line = s[-1]
        if kind == "assign":
            t = self.type_of(s[1], scope)
            self.emit(indent, f"{self.ref(s[1], scope)} = {self.coerce(t, self.expr(s[2], scope))}  # L{line}")
        elif kind == "callstmt":
            self.call_stmt(s[1], scope, indent, line)
        elif kind == "if":
            for i, (cond, body) in enumerate(s[1]):
                kw = "if" if i == 0 else "elif"
                self.emit(indent, f"{kw} {self.expr(cond, scope)}:  # L{line}")
                self.stmts(body, scope, indent + 1)
            if s[2]:
                self.emit(indent, "else:")
                self.stmts(s[2], scope, indent + 1)
        elif kind == "case":
            self.tmp += 1
            sel = f"_sel{self.tmp}"
            self.emit(indent, f"{sel} = {self.expr(s[1], scope)}  # L{line}")
            first = True
            for labels, body in s[2]:
                conds = []
                for lab in labels:
                    if lab[0] == "one":
                        conds.append(f"{sel} == {self.expr(lab[1], scope)}")
                    else:
                        conds.append(f"{self.expr(lab[1], scope)} <= {sel} <= {self.expr(lab[2], scope)}")
                self.emit(indent, f"{'if' if first else 'elif'} {' or '.join(conds)}:")
                self.stmts(body, scope, indent + 1)
                first = False
            if s[3]:
                if first:
                    self.stmts(s[3], scope, indent)
                else:
                    self.emit(indent, "else:")
                    self.stmts(s[3], scope, indent + 1)
        elif kind == "for":
            var = self.ref(("name", s[1]), scope)
            a, b, step = (self.expr(x, scope) for x in s[2:5])
            self.tmp += 1
            n = self.tmp
            self.emit(indent, f"{var} = {a}; _end{n} = {b}; _step{n} = {step}  # L{line}")
            self.emit(indent, f"while ({var} <= _end{n}) if _step{n} > 0 else ({var} >= _end{n}):")
            self.stmts(s[5], scope, indent + 1)
            self.emit(indent + 1, f"{var} += _step{n}")
        elif kind == "while":
            self.emit(indent, f"while {self.expr(s[1], scope)}:  # L{line}")
            self.stmts(s[2], scope, indent + 1)
        elif kind == "repeat":
            self.emit(indent, f"while True:  # L{line}")
            self.stmts(s[1], scope, indent + 1)
            self.emit(indent + 1, f"if {self.expr(s[2], scope)}: break")
        elif kind == "exit":
            self.emit(indent, "break")
        elif kind == "return":
            self.emit(indent, "return self._ret" if scope.pou and scope.pou.kind == "FUNCTION" else "return")
        else:
            raise STError(f"cannot compile statement {kind}")

    def call_stmt(self, call, scope: Scope, indent: int, line: int) -> None:
        name = call[1]
        target = ("name", name)
        d = self.lookup(name, scope)
        if d is None:
            if name.upper() in self.pous and self.pous[name.upper()].kind == "FUNCTION":
                self.emit(indent, f"{self.expr(call, scope)}  # L{line}")
                return
            raise STError(f"L{line}: call of unknown instance {name!r}")
        fb = self.fb_type(d.type.name)
        if fb is None:
            raise STError(f"L{line}: {name} is not a function block instance")
        inst = self.ref(target, scope)
        outs = []
        if fb.upper() in BUILTIN_FBS:
            kv = [f"{p.upper()}={self.expr(e, scope)}" for p, e in call[3] if not (isinstance(e, tuple) and e[0] == "out")]
            outs = [(p.upper(), e[1]) for p, e in call[3] if isinstance(e, tuple) and e[0] == "out"]
            self.emit(indent, f"{inst}({', '.join(kv)})  # L{line}")
            for p, tgt in outs:
                self.emit(indent, f"{self.ref(tgt, scope)} = {inst}.{p}")
            return
        pou = self.pous[fb.upper()]
        names = {v.name.upper(): v for v in pou.vars}
        for p, e in call[3]:
            v = names.get(p.upper())
            if v is None:
                raise STError(f"L{line}: {fb} has no parameter {p}")
            if isinstance(e, tuple) and e[0] == "out":
                outs.append((v, e[1]))
                continue
            self.emit(indent, f"{inst}.{_py_name(v.name)} = {self.coerce(v.type, self.expr(e, scope))}  # L{line}")
        self.emit(indent, f"{inst}._body()  # L{line}")
        for v, tgt in outs:
            self.emit(indent, f"{self.ref(tgt, scope)} = {inst}.{_py_name(v.name)}")

    # ---- POUs ----
    def gen(self) -> str:
        self.emit(0, "# generated from Structured Text, do not edit")
        self.emit(0, "class _Globals:")
        self.emit(1, "def __init__(self):")
        gscope = Scope(None, {}, self.globals)
        if not self.globals:
            self.emit(2, "pass")
        for d in self.globals.values():
            self.emit(2, f"self.{_py_name(d.name)} = {self.init_expr(d, gscope)}")
        # classes for POUs; defaults are created lazily so order does not matter
        for p in self.pous.values():
            self.gen_pou(p)
        return "\n".join(self.lines) + "\n"

    def gen_pou(self, p: POU) -> None:
        locals_ = {v.name.upper(): v for v in p.vars}
        scope = Scope(p, locals_, self.globals)
        self.emit(0, "")
        self.emit(0, f"class POU_{p.name}:")
        self.emit(1, f"_st_kind = {p.kind!r}")
        self.emit(1, f"_st_file = {p.file!r}")
        self.emit(1, f"_st_vars = {[(v.name, v.section, v.type.name) for v in p.vars]!r}")
        self.emit(1, "def __init__(self):")
        if p.kind == "FUNCTION":
            self.emit(2, f"self._ret = {self.default_expr(p.ret_type)}")  # type: ignore[arg-type]
        for v in p.vars:
            self.emit(2, f"self.{_py_name(v.name)} = {self.init_expr(v, scope)}")
        self.emit(2, "pass")
        if p.kind == "FUNCTION":
            self.emit(1, "def _call(self, **kw):")
            self.emit(2, "for k, v in kw.items(): setattr(self, k, v)")
            self.emit(2, "self._body()")
            self.emit(2, "return self._ret")
        self.emit(1, "def _body(self):")
        temps = [v for v in p.vars if v.section == "VAR_TEMP"]
        for v in temps:  # VAR_TEMP is re-initialised every call
            self.emit(2, f"self.{_py_name(v.name)} = {self.init_expr(v, scope)}")
        self.stmts(p.body, scope, 2)
        if p.kind == "FUNCTION":
            self.emit(2, "return self._ret")


BUILTIN_MEMBER_TYPES = {"Q": "BOOL", "ET": "TIME", "CV": "INT", "Q1": "BOOL", "QU": "BOOL", "QD": "BOOL"}


def compile_sources(sources: list[tuple[str, str]]) -> tuple[str, list[VarDecl], list[POU]]:
    """Compile (filename, text) pairs into Python source."""
    globals_: list[VarDecl] = []
    pous: list[POU] = []
    for fname, text in sources:
        g, p = Parser(tokenize(text, fname)).parse_unit()
        globals_ += g
        pous += p
    seen: set[str] = set()
    for p in pous:
        if p.name.upper() in seen:
            raise STError(f"{p.file}:{p.line}: duplicate POU {p.name}")
        seen.add(p.name.upper())
    return CodeGen(globals_, pous).gen(), globals_, pous
