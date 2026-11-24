"""Insert native Word equations (OMML) with right-aligned numbers."""

from __future__ import annotations

from docx.enum.text import WD_TAB_ALIGNMENT
from docx.shared import Cm, Pt

from omml_math import omath

TEXT_WIDTH_CM = 14.65


def add_equation(container, fragment: str, number: int, *, font_size: float = 10.5) -> None:
    paragraph = container.add_paragraph()
    fmt = paragraph.paragraph_format
    fmt.first_line_indent = Pt(0)
    fmt.space_before = Pt(3)
    fmt.space_after = Pt(3)
    fmt.line_spacing = 1.0
    fmt.tab_stops.add_tab_stop(Cm(TEXT_WIDTH_CM / 2), WD_TAB_ALIGNMENT.CENTER)
    fmt.tab_stops.add_tab_stop(Cm(TEXT_WIDTH_CM), WD_TAB_ALIGNMENT.RIGHT)

    lead = paragraph.add_run()
    lead.add_tab()
    paragraph._p.append(omath(fragment))
    tail = paragraph.add_run()
    tail.add_tab()
    tail.add_text(f"({number})")
    tail.font.size = Pt(font_size)
    for run in (lead, tail):
        run.font.name = "Times New Roman"
