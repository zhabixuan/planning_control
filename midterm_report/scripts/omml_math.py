"""Minimal OMML (Office Math Markup) builder.

The midterm report is a Word form; equations must be native Word equations
(OMML) rather than images so that they stay editable and scale with the text.
Only the constructs used by this report are implemented.
"""

from __future__ import annotations

from lxml import etree

M_NS = "http://schemas.openxmlformats.org/officeDocument/2006/math"
W_NS = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"
NSMAP = {"m": M_NS, "w": W_NS}


def _wrap(fragment: str) -> str:
    return (
        f'<m:oMath xmlns:m="{M_NS}" xmlns:w="{W_NS}">{fragment}</m:oMath>'
    )


def r(text: str, upright: bool = False) -> str:
    """A math run. Variables stay italic; set upright for operators/functions."""
    escaped = text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    style = '<m:rPr><m:sty m:val="p"/></m:rPr>' if upright else ""
    return f'<m:r>{style}<m:t xml:space="preserve">{escaped}</m:t></m:r>'


def sp(width: str = " ") -> str:
    return r(width, upright=True)


def sub(base: str, lower: str) -> str:
    return f"<m:sSub><m:e>{base}</m:e><m:sub>{lower}</m:sub></m:sSub>"


def sup(base: str, upper: str) -> str:
    return f"<m:sSup><m:e>{base}</m:e><m:sup>{upper}</m:sup></m:sSup>"


def subsup(base: str, lower: str, upper: str) -> str:
    return (
        f"<m:sSubSup><m:e>{base}</m:e><m:sub>{lower}</m:sub>"
        f"<m:sup>{upper}</m:sup></m:sSubSup>"
    )


def frac(numerator: str, denominator: str) -> str:
    return f"<m:f><m:num>{numerator}</m:num><m:den>{denominator}</m:den></m:f>"


def delim(begin: str, end: str, content: str) -> str:
    return (
        f'<m:d><m:dPr><m:begChr m:val="{begin}"/><m:endChr m:val="{end}"/>'
        f"</m:dPr><m:e>{content}</m:e></m:d>"
    )


def nary(char: str, lower: str, upper: str, body: str, limloc: str = "undOvr") -> str:
    hide_low = "0" if lower else "1"
    hide_up = "0" if upper else "1"
    return (
        f'<m:nary><m:naryPr><m:chr m:val="{char}"/><m:limLoc m:val="{limloc}"/>'
        f'<m:subHide m:val="{hide_low}"/><m:supHide m:val="{hide_up}"/></m:naryPr>'
        f"<m:sub>{lower}</m:sub><m:sup>{upper}</m:sup><m:e>{body}</m:e></m:nary>"
    )


def func(name: str, argument: str) -> str:
    return (
        f"<m:func><m:fName>{r(name, upright=True)}</m:fName>"
        f"<m:e>{argument}</m:e></m:func>"
    )


def matrix(rows: list[list[str]], align: str = "left") -> str:
    """Bracketed matrix / column vector."""
    body = "".join(
        "<m:mr>" + "".join(f"<m:e>{cell}</m:e>" for cell in row) + "</m:mr>"
        for row in rows
    )
    return (
        "<m:m>"
        f'<m:mPr><m:mcs><m:mc><m:mcPr><m:count m:val="{len(rows[0])}"/>'
        f'<m:mcJc m:val="{align}"/></m:mcPr></m:mc></m:mcs></m:mPr>'
        f"{body}</m:m>"
    )


def omath(fragment: str) -> etree._Element:
    return etree.fromstring(_wrap(fragment).encode("utf-8"))


def radicand(content: str) -> str:
    """Square root without the degree symbol."""
    return (
        '<m:rad><m:radPr><m:degHide m:val="1"/></m:radPr><m:deg/>'
        f"<m:e>{content}</m:e></m:rad>"
    )


def eqarr(rows: list[str]) -> str:
    return "<m:eqArr>" + "".join(f"<m:e>{row}</m:e>" for row in rows) + "</m:eqArr>"


def u(text: str) -> str:
    return r(text, upright=True)
