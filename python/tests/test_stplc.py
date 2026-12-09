"""The Structured Text compiler and runtime."""

import pytest

from stplc import SoftPLC, STError
from stplc.compiler import parse_time_literal


def run(src: str, program: str = "Main", scans: int = 1, dt: int = 10) -> SoftPLC:
    plc = SoftPLC([("t.st", src)], program)
    for _ in range(scans):
        plc.scan(dt)
    return plc


def test_time_literals():
    assert parse_time_literal("T#1s500ms") == 1500
    assert parse_time_literal("TIME#2m") == 120000
    assert parse_time_literal("T#0.5s") == 500
    assert parse_time_literal("t#100ms") == 100


def test_arith_and_integer_division_truncates_toward_zero():
    plc = run("""
    VAR_GLOBAL a : INT; b : INT; c : REAL; d : INT; e : BOOL; END_VAR
    PROGRAM Main
        a := -7 / 2;
        b := -7 MOD 2;
        c := 7.0 / 2.0;
        d := 16#FF + 2#101;
        e := (3 > 2) AND NOT (1 = 2) XOR FALSE;
    END_PROGRAM""")
    assert plc.read("a") == -3
    assert plc.read("b") == -1
    assert plc.read("c") == 3.5
    assert plc.read("d") == 260
    assert plc.read("e") is True


def test_case_lists_ranges_else_and_for_loop():
    plc = run("""
    VAR_GLOBAL out : ARRAY[0..5] OF INT; END_VAR
    PROGRAM Main
    VAR i : INT; END_VAR
        FOR i := 0 TO 5 DO
            CASE i OF
            0, 1: out[i] := 10;
            2..3: out[i] := 20;
            ELSE
                out[i] := -1;
            END_CASE
        END_FOR
    END_PROGRAM""")
    assert plc.read("out").data == [10, 10, 20, 20, -1, -1]


def test_ton_tof_and_edges_follow_plc_time():
    src = """
    VAR_GLOBAL x : BOOL; on_q : BOOL; off_q : BOOL; rises : INT; END_VAR
    PROGRAM Main
    VAR t1 : TON; t2 : TOF; r : R_TRIG; END_VAR
        t1(IN := x, PT := T#100ms);
        t2(IN := x, PT := T#50ms);
        r(CLK := x);
        IF r.Q THEN rises := rises + 1; END_IF
        on_q := t1.Q;
        off_q := t2.Q;
    END_PROGRAM"""
    plc = SoftPLC([("t.st", src)], "Main")
    plc.write("x", True)
    for _ in range(10):
        plc.scan(10)
    assert not plc.read("on_q")          # 90 ms since the first scan with x
    plc.scan(10)
    assert plc.read("on_q") and plc.read("off_q")
    plc.write("x", False)
    for _ in range(5):
        plc.scan(10)
    assert plc.read("off_q")
    plc.scan(10)
    assert not plc.read("off_q") and not plc.read("on_q")
    assert plc.read("rises") == 1


def test_user_fb_and_function_calls():
    plc = run("""
    VAR_GLOBAL y : INT; z : INT; END_VAR
    FUNCTION Sq : INT
    VAR_INPUT v : INT; END_VAR
        Sq := v * v;
    END_FUNCTION
    FUNCTION_BLOCK Acc
    VAR_INPUT add : INT; END_VAR
    VAR_OUTPUT sum : INT; END_VAR
        sum := sum + add;
    END_FUNCTION_BLOCK
    PROGRAM Main
    VAR a : Acc; END_VAR
        a(add := Sq(v := 3));
        y := a.sum;
        z := LIMIT(0, y, 20);
    END_PROGRAM""", scans=3)
    assert plc.read("y") == 27
    assert plc.read("z") == 20


def test_errors_point_at_the_file_and_line():
    with pytest.raises(STError, match="t.st:3"):
        run("""PROGRAM Main
        VAR a : INT; END_VAR
        a := ;
        END_PROGRAM""")
    with pytest.raises(STError, match="unknown variable"):
        run("PROGRAM Main nope := 1; END_PROGRAM")
    with pytest.raises(IndexError):
        run("""VAR_GLOBAL arr : ARRAY[1..2] OF INT; END_VAR
        PROGRAM Main arr[3] := 1; END_PROGRAM""")


def test_whole_cell_program_compiles():
    from cell.virtual_cell import load_plc
    plc = load_plc()
    plc.scan(10)
    assert plc.read("StateText") == "ABORTED"   # no safety inputs yet: safety stop until reset
    assert plc.addresses["K1K2_On"] == "%QX0.0"
