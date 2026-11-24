"""Equations of the midterm report, written against the C++ implementation.

Every symbol below is one that the code actually uses:
  * Hybrid A*: hybrid_a_star.cpp / hybrid_a_star.hpp / types.hpp
  * Optimization: trajectory_optimizer.cpp (objective, infeasibility,
    corridor growth, initial guess, outer loop)
"""

from __future__ import annotations

from omml_math import delim, eqarr, frac, func, nary, radicand, r, sub, subsup, sup, u

# ---------------------------------------------------------------- shorthands


def var(name: str) -> str:
    return r(name)


def idx(base: str, lower: str) -> str:
    return sub(base, lower)


def par(content: str) -> str:
    return r("(") + content + r(")")


def brk(content: str) -> str:
    return r("[") + content + r("]")


def absval(content: str) -> str:
    return delim("|", "|", content)


def norm(content: str) -> str:
    return delim("\u2016", "\u2016", content)


def e(k: str) -> str:
    return sub(var("e"), u(k))


X, Y, TH = var("x"), var("y"), var("θ")
THETA = var("θ")


# ------------------------------------------------------------------ section 2


def eq1() -> str:
    """Discrete key used by the closed set / hash map."""
    def key(num):
        return func("floor", brk(num))

    key_x = key(frac(var("x") + var("−") + idx(var("x"), u("0")), var("ρ")))
    key_y = key(frac(var("y") + var("−") + idx(var("y"), u("0")), var("ρ")))
    key_t = key(frac(THETA + var("+") + var("π"), var("Δ") + THETA))
    return (
        var("i") + var("=") + key_x + var(",") +
        var("j") + var("=") + key_y + var(",") +
        var("k") + var("=") + key_t
    )


def eq2() -> str:
    return var("κ") + var("=") + frac(func("tan", var("δ")), idx(var("L"), u("W")))


def eq3() -> str:
    ds = var("Δ") + var("s")
    kappa = var("κ")
    next_theta = THETA + var("+") + kappa + ds
    rows = [
        idx(var("x"), var("i") + var("+") + var("1")) + var("=") + idx(var("x"), var("i")) + var("+")
        + frac(func("sin", par(next_theta)) + var("−") + func("sin", idx(THETA, var("i"))), kappa),
        idx(var("y"), var("i") + var("+") + var("1")) + var("=") + idx(var("y"), var("i")) + var("+")
        + frac(func("cos", idx(THETA, var("i"))) + var("−") + func("cos", par(next_theta)), kappa),
        idx(THETA, var("i") + var("+") + var("1")) + var("=") + next_theta,
    ]
    return eqarr(rows)


def eq4() -> str:
    ds_m = idx(var("Δs"), var("m"))
    c_sigma = idx(var("c"), var("σ"))
    c_delta = idx(var("c"), var("δ"))
    c_change = idx(var("c"), var("Δδ"))
    c_gear = idx(var("c"), u("g"))
    term = (
        c_sigma + ds_m
        + var("+") + c_delta + absval(idx(var("δ"), var("m")))
        + var("+") + c_change + absval(idx(var("δ"), var("m")) + var("−") + idx(var("δ"), var("m") + var("−") + var("1")))
        + var("+") + c_gear + brk(idx(var("σ"), var("m")) + var("≠") + idx(var("σ"), var("m") + var("−") + var("1")))
    )
    return (
        var("g") + par(var("n")) + var("=")
        + nary("∑", var("m") + var("∈") + var("P") + par(var("n")), "", term)
    )


def eq5() -> str:
    return (
        var("h") + par(var("n")) + var("=") + func("max", delim("{", "}", (
            idx(var("h"), u("2D")) + par(var("n")) + var(",") + idx(var("L"), u("RS")) + par(var("n"))
        )))
    )


def eq6() -> str:
    lw, lf, lr, lb = idx(var("L"), u("W")), idx(var("L"), u("F")), idx(var("L"), u("R")), idx(var("L"), u("B"))
    length = lf + var("+") + lw + var("+") + lr
    rows = [
        idx(var("d"), u("f")) + var("=") + frac(var("3") + lw + var("+") + var("3") + lf + var("−") + lr, var("4")),
        idx(var("d"), u("r")) + var("=") + frac(lw + var("+") + lf + var("−") + var("3") + lr, var("4")),
        idx(var("r"), u("D")) + var("=") + frac(var("1"), var("4"))
        + radicand(sup(par(length), var("2")) + var("+") + var("4") + sup(lb, var("2"))),
    ]
    return eqarr(rows)


def eq7() -> str:
    dx = idx(var("x"), var("i")) + var("−") + idx(var("o"), var("x"))
    dy = idx(var("y"), var("i")) + var("−") + idx(var("o"), var("y"))
    return (
        sup(par(dx), var("2")) + var("+") + sup(par(dy), var("2")) + var("≤") + sup(idx(var("r"), u("D")), var("2"))
        + var(",") + var("i") + var("∈") + delim("{", "}", var("f") + var(",") + var("r"))
        + var(",") + var("∀") + var("o") + var("∈") + var("O")
    )


# ------------------------------------------------------------------ section 3


def eq8() -> str:
    rows = [
        frac(var("d") + var("x"), var("d") + var("t")) + var("=") + var("v") + func("cos", THETA),
        frac(var("d") + var("y"), var("d") + var("t")) + var("=") + var("v") + func("sin", THETA),
        frac(var("d") + THETA, var("d") + var("t")) + var("=")
        + frac(var("v") + func("tan", var("φ")), idx(var("L"), u("W"))),
        frac(var("d") + var("v"), var("d") + var("t")) + var("=") + var("a"),
        frac(var("d") + var("φ"), var("d") + var("t")) + var("=") + var("ω"),
    ]
    return eqarr(rows)


def eq9() -> str:
    rows = []
    for control, bound in ((var("a"), idx(var("a"), u("max"))), (var("v"), idx(var("v"), u("max"))),
                           (var("φ"), idx(var("φ"), u("max"))), (var("ω"), idx(var("ω"), u("max")))):
        rows.append(var("−") + bound + var("≤") + idx(control, var("k")) + var("≤") + bound)
    return eqarr(rows)


def eq10() -> str:
    def row(tsym):
        items = [var("x"), var("y"), THETA, var("v"), var("φ"), var("a"), var("ω")]
        return var("[") + var(",").join(var(name) + par(tsym) for name in items) + var("]")
    initial = (
        var("[") + var("x") + par(var("0")) + var(",") + var("y") + par(var("0")) + var(",")
        + THETA + par(var("0")) + var(",") + var("v") + par(var("0")) + var(",")
        + var("φ") + par(var("0")) + var(",") + var("a") + par(var("0")) + var(",")
        + var("ω") + par(var("0")) + var("]")
    )
    start_values = (
        var("[") + idx(var("x"), u("0")) + var(",") + idx(var("y"), u("0")) + var(",")
        + idx(THETA, u("0")) + var(",") + idx(var("v"), u("0")) + var(",")
        + idx(var("φ"), u("0")) + var(",") + idx(var("a"), u("0")) + var(",")
        + idx(var("ω"), u("0")) + var("]")
    )
    rows = [
        initial + var("=") + start_values,
        func("sin", THETA + par(var("T"))) + var("=") + func("sin", idx(THETA, u("F")))
        + var(",") + func("cos", THETA + par(var("T"))) + var("=") + func("cos", idx(THETA, u("F"))),
    ]
    return eqarr(rows)


def eq11() -> str:
    rows = [
        subsup(var("x"), var("k"), u("f")) + var("=") + idx(var("x"), var("k")) + var("+")
        + idx(var("d"), u("f")) + func("cos", idx(THETA, var("k"))) + var(",")
        + subsup(var("y"), var("k"), u("f")) + var("=") + idx(var("y"), var("k")) + var("+")
        + idx(var("d"), u("f")) + func("sin", idx(THETA, var("k"))),
        subsup(var("x"), var("k"), u("r")) + var("=") + idx(var("x"), var("k")) + var("+")
        + idx(var("d"), u("r")) + func("cos", idx(THETA, var("k"))) + var(",")
        + subsup(var("y"), var("k"), u("r")) + var("=") + idx(var("y"), var("k")) + var("+")
        + idx(var("d"), u("r")) + func("sin", idx(THETA, var("k"))),
    ]
    return eqarr(rows)


def eq12() -> str:
    def pt(axis, disc):
        return par(subsup(var(axis), var("k"), u(disc)))

    def interval(axis, disc):
        return brk(subsup(var(axis), var("k"), u(disc + ",min")) + var(",")
                   + subsup(var(axis), var("k"), u(disc + ",max")))

    rows = [
        pt("x", "f") + var("∈") + interval("x", "f") + var(",")
        + pt("y", "f") + var("∈") + interval("y", "f"),
        pt("x", "r") + var("∈") + interval("x", "r") + var(",")
        + pt("y", "r") + var("∈") + interval("y", "r") + var(",")
        + var("k") + var("=") + var("1") + var(",") + var("…") + var(",") + idx(var("N"), u("FE")),
    ]
    return eqarr(rows)


def eq13() -> str:
    d_i = func("min", delim("{", "}", (
        idx(var("s"), var("i")) + var("−") + idx(var("s"), u("b")) + var(",")
        + idx(var("s"), u("e")) + var("−") + idx(var("s"), var("i"))
    )))
    return (
        idx(var("v"), var("i")) + var("=") + idx(var("σ"), var("i"))
        + func("min", delim("{", "}", (
            idx(var("v"), u("max")) + var(",") + radicand(var("2") + idx(var("a"), u("max")) + idx(var("d"), var("i")))
        )))
        + var(",") + idx(var("d"), var("i")) + var("=") + d_i
    )


def eq14() -> str:
    ds = idx(var("Δs"), var("i"))
    return (
        idx(var("Δt"), var("i")) + var("=") + frac(var("2") + ds, absval(idx(var("v"), var("i"))) + var("+") + absval(idx(var("v"), var("i") + var("−") + var("1")))),
    )


def eq15() -> str:
    body = (
        sup(idx(var("a"), var("k")), var("2")) + var("+")
        + sup(idx(var("v"), var("k")), var("2")) + sup(idx(var("ω"), var("k")), var("2"))
    )
    return (
        var("J") + var("=") + var("T") + var("+") + var("w")
        + nary("∑", var("k") + var("=") + var("0"), var("N") + var("−") + var("1"), var("Δt") + par(body))
    )


def eq16() -> str:
    dt = var("Δt")
    rows = [
        idx(var("r"), var("x") + var(",") + var("k")) + var("=")
        + frac(idx(var("x"), var("k") + var("+") + var("1")) + var("−") + idx(var("x"), var("k")), dt)
        + var("−") + idx(var("v"), var("k")) + func("cos", idx(THETA, var("k"))),
        idx(var("r"), var("y") + var(",") + var("k")) + var("=")
        + frac(idx(var("y"), var("k") + var("+") + var("1")) + var("−") + idx(var("y"), var("k")), dt)
        + var("−") + idx(var("v"), var("k")) + func("sin", idx(THETA, var("k"))),
        idx(var("r"), var("θ") + var(",") + var("k")) + var("=")
        + frac(idx(THETA, var("k") + var("+") + var("1")) + var("−") + idx(THETA, var("k")), dt)
        + var("−") + frac(idx(var("v"), var("k")) + func("tan", idx(var("φ"), var("k"))), idx(var("L"), u("W"))),
        idx(var("r"), var("v") + var(",") + var("k")) + var("=")
        + frac(idx(var("v"), var("k") + var("+") + var("1")) + var("−") + idx(var("v"), var("k")), dt)
        + var("−") + idx(var("a"), var("k")),
        idx(var("r"), var("φ") + var(",") + var("k")) + var("=")
        + frac(idx(var("φ"), var("k") + var("+") + var("1")) + var("−") + idx(var("φ"), var("k")), dt)
        + var("−") + idx(var("ω"), var("k")),
    ]
    return eqarr(rows)


def eq17() -> str:
    def gap(axis, disc):
        return (subsup(var(axis), var("k"), u(disc)) + var("−") + idx(var(axis), var("k"))
                + var("−") + idx(var("d"), u(disc)) + func("cos" if axis == "x" else "sin", idx(THETA, var("k"))))

    rows = [
        idx(var("g"), var("k")) + var("=") + par(gap("x", "f")) + var(",") + par(gap("y", "f")),
        idx(var("g"), var("k")) + var("′") + var("=") + par(gap("x", "r")) + var(",") + par(gap("y", "r")),
    ]
    return eqarr(rows)


def eq18() -> str:
    dyn = nary("∑", var("k") + var("=") + var("0"), var("N") + var("−") + var("1"),
               var("Δt") + par(
                   sup(idx(var("r"), var("x") + var(",") + var("k")), var("2"))
                   + var("+") + sup(idx(var("r"), var("y") + var(",") + var("k")), var("2"))
                   + var("+") + sup(idx(var("r"), var("θ") + var(",") + var("k")), var("2"))
                   + var("+") + sup(idx(var("r"), var("v") + var(",") + var("k")), var("2"))
                   + var("+") + sup(idx(var("r"), var("φ") + var(",") + var("k")), var("2"))))
    geo = nary("∑", var("k") + var("=") + var("0"), var("N"),
               idx(var("β"), var("k")) + brk(
                   sup(norm(idx(var("g"), var("k"))), var("2")) + var("+")
                   + sup(norm(idx(var("g"), var("k")) + var("′")), var("2"))))
    term = (sup(par(func("sin", idx(THETA, var("N"))) + var("−") + func("sin", idx(THETA, u("F")))), var("2"))
            + var("+") + sup(par(func("cos", idx(THETA, var("N"))) + var("−") + func("cos", idx(THETA, u("F")))), var("2")))
    rows = [
        idx(var("ψ"), u("dyn")) + var("=") + dyn,
        idx(var("ψ"), u("geo")) + var("=") + geo,
        idx(var("ψ"), u("term")) + var("=") + term,
    ]
    return eqarr(rows)


def eq19() -> str:
    return (idx(var("ψ"), u("dyn")) if False else
            var("ψ") + var("=") + idx(var("ψ"), u("dyn")) + var("+")
            + idx(var("ψ"), u("geo")) + var("+") + idx(var("ψ"), u("term")))


def eq20() -> str:
    return (
        idx(var("J"), u("tot")) + var("=") + var("J") + var("+") + idx(var("w"), u("pen")) + var("ψ")
    )


def eq21() -> str:
    objective = u("min") + var(" ") + idx(var("J"), u("tot")) + par(var("z") + var(",") + var("T"))
    subject = u("s.t.") + var(" ") + par(var("9")) + var(",") + par(var("10")) + var(",") + par(var("12"))
    return eqarr([objective, subject])


def eq22() -> str:
    return (
        sup(var("ψ"), par(var("j"))) + var("<") + idx(var("ε"), u("tol"))
        + var("  ") + var("∨") + var("  ") + var("j") + var("≥") + idx(var("j"), u("max"))
    )


def all_equations() -> list[tuple[int, str]]:
    return [
        (1, eq1()), (2, eq2()), (3, eq3()), (4, eq4()), (5, eq5()),
        (6, eq6()), (7, eq7()),
        (8, eq8()), (9, eq9()), (10, eq10()), (11, eq11()), (12, eq12()),
        (13, eq13()), (14, eq14()), (15, eq15()), (16, eq16()), (17, eq17()),
        (18, eq18()), (19, eq19()), (20, eq20()), (21, eq21()), (22, eq22()),
    ]
