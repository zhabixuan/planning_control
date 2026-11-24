#!/usr/bin/env python3
"""Fill the converted Northeastern University midterm-report template."""

from __future__ import annotations

from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from docx import Document
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt
from lxml import etree

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from docx_equations import add_equation  # noqa: E402
from report_equations import (  # noqa: E402
    eq1, eq2, eq3, eq4, eq5, eq6, eq7, eq8, eq9, eq10, eq11,
    eq12, eq13, eq14, eq15, eq16, eq17, eq18, eq19, eq20, eq21, eq22,
)


ROOT = Path(__file__).resolve().parents[2]
INPUT = ROOT / "midterm_report" / "work" / "中期报告.docx"
OUTPUT = ROOT / "中期报告_已补充.docx"
FIGURES = ROOT / "midterm_report" / "figures" / "generated"

BODY_FONT = "宋体"
WESTERN_FONT = "Times New Roman"


def remove_paragraph(paragraph) -> None:
    element = paragraph._element
    element.getparent().remove(element)


def set_run_font(run, size: float = 10.5, *, bold: bool = False, font: str = BODY_FONT) -> None:
    run.bold = bold
    run.font.size = Pt(size)
    run.font.name = WESTERN_FONT
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), WESTERN_FONT)
    rfonts.set(qn("w:hAnsi"), WESTERN_FONT)
    rfonts.set(qn("w:eastAsia"), font)
    rfonts.set(qn("w:cs"), WESTERN_FONT)


def set_paragraph_layout(paragraph, *, first_line: bool = True, after: float = 4, line: float = 1.35) -> None:
    paragraph.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    fmt = paragraph.paragraph_format
    fmt.space_before = Pt(0)
    fmt.space_after = Pt(after)
    fmt.line_spacing = line
    if first_line:
        fmt.first_line_indent = Pt(21)
    else:
        fmt.first_line_indent = Pt(0)
    fmt.keep_together = False
    fmt.widow_control = True


def clear_cell(cell) -> None:
    tc = cell._tc
    for child in list(tc):
        if child.tag != qn("w:tcPr"):
            tc.remove(child)
    tc.append(OxmlElement("w:p"))
    cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.TOP
    tc_pr = tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for side, value in (("top", 120), ("left", 140), ("bottom", 120), ("right", 140)):
        node = tc_mar.find(qn(f"w:{side}"))
        if node is None:
            node = OxmlElement(f"w:{side}")
            tc_mar.append(node)
        node.set(qn("w:w"), str(value))
        node.set(qn("w:type"), "dxa")


def add_heading(cell, text: str, *, level: int = 1) -> None:
    p = cell.paragraphs[0] if len(cell.paragraphs) == 1 and not cell.paragraphs[0].text else cell.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    fmt = p.paragraph_format
    fmt.first_line_indent = Pt(0)
    fmt.space_before = Pt(2 if level == 1 else 5)
    fmt.space_after = Pt(6 if level == 1 else 3)
    fmt.keep_with_next = True
    run = p.add_run(text)
    set_run_font(run, 12 if level == 1 else 11, bold=True, font="黑体")


def add_body(cell, text: str, *, bold_prefix: str | None = None) -> None:
    p = cell.add_paragraph()
    set_paragraph_layout(p)
    if bold_prefix and text.startswith(bold_prefix):
        lead = p.add_run(bold_prefix)
        set_run_font(lead, bold=True, font="黑体")
        rest = p.add_run(text[len(bold_prefix):])
        set_run_font(rest)
    else:
        run = p.add_run(text)
        set_run_font(run)


def add_list_item(cell, text: str, *, number: str | None = None) -> None:
    p = cell.add_paragraph()
    set_paragraph_layout(p, first_line=False, after=3, line=1.3)
    p.paragraph_format.left_indent = Pt(21)
    p.paragraph_format.first_line_indent = Pt(-21)
    prefix = f"{number} " if number else "• "
    r1 = p.add_run(prefix)
    set_run_font(r1, bold=bool(number))
    r2 = p.add_run(text)
    set_run_font(r2)


def add_figure(cell, filename: str, caption: str, alt_text: str) -> None:
    p = cell.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(5)
    p.paragraph_format.space_after = Pt(2)
    run = p.add_run()
    shape = run.add_picture(str(FIGURES / filename), width=Inches(5.45))
    shape._inline.docPr.set("descr", alt_text)
    cp = cell.add_paragraph()
    cp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    cp.paragraph_format.space_after = Pt(6)
    cr = cp.add_run(caption)
    set_run_font(cr, 9, font="宋体")


def add_reference(cell, index: int, text: str) -> None:
    p = cell.add_paragraph()
    set_paragraph_layout(p, first_line=False, after=2, line=1.15)
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    p.paragraph_format.left_indent = Pt(18)
    p.paragraph_format.first_line_indent = Pt(-18)
    run = p.add_run(f"[{index}] {text}")
    set_run_font(run, 8.5)


def add_academic_table(cell, headers: list[str], rows: list[list[str]], widths: list[float]) -> None:
    """Add a compact, publication-style table inside the legacy report cell."""
    table = cell.add_table(rows=1, cols=len(headers))
    table.autofit = False
    table.alignment = 1
    header_properties = table.rows[0]._tr.get_or_add_trPr()
    header_marker = OxmlElement("w:tblHeader")
    header_marker.set(qn("w:val"), "true")
    header_properties.append(header_marker)
    for index, (heading, width) in enumerate(zip(headers, widths)):
        table.columns[index].width = Inches(width)
        target = table.rows[0].cells[index]
        target.width = Inches(width)
        target.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        shading = OxmlElement("w:shd")
        shading.set(qn("w:fill"), "DCE6F1")
        target._tc.get_or_add_tcPr().append(shading)
        p = target.paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(0)
        run = p.add_run(heading)
        set_run_font(run, 9, bold=True, font="黑体")
    for row_index, values in enumerate(rows):
        cells = table.add_row().cells
        for index, (value, width) in enumerate(zip(values, widths)):
            cells[index].width = Inches(width)
            cells[index].vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if row_index % 2 == 1:
                shading = OxmlElement("w:shd")
                shading.set(qn("w:fill"), "F5F8FC")
                cells[index]._tc.get_or_add_tcPr().append(shading)
            p = cells[index].paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if index == 0 else WD_ALIGN_PARAGRAPH.LEFT
            p.paragraph_format.space_before = Pt(1.5)
            p.paragraph_format.space_after = Pt(1.5)
            p.paragraph_format.line_spacing = 1.15
            run = p.add_run(value)
            set_run_font(run, 8.5)
    for row in table.rows:
        for target in row.cells:
            tc_pr = target._tc.get_or_add_tcPr()
            borders = tc_pr.first_child_found_in("w:tcBorders")
            if borders is None:
                borders = OxmlElement("w:tcBorders")
                tc_pr.append(borders)
            for edge in ("top", "left", "bottom", "right", "insideH", "insideV"):
                element = borders.find(qn(f"w:{edge}"))
                if element is None:
                    element = OxmlElement(f"w:{edge}")
                    borders.append(element)
                element.set(qn("w:val"), "single")
                element.set(qn("w:sz"), "4")
                element.set(qn("w:color"), "D9D9D9")
    spacer = cell.add_paragraph()
    spacer.paragraph_format.space_after = Pt(4)


def add_signature_block(cell) -> None:
    p = cell.add_paragraph()
    p.paragraph_format.space_before = Pt(12)
    p.paragraph_format.space_after = Pt(10)
    p.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    run = p.add_run("本人签名：________________")
    set_run_font(run, 10.5)
    p2 = cell.add_paragraph()
    p2.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    run2 = p2.add_run("年      月      日")
    set_run_font(run2, 10.5)


def patch_ooxml_accessibility(path: Path) -> None:
    """Add alt text to retained template graphics and remove duplicate ZIP entries."""
    temporary = path.with_suffix(".tmp.docx")
    with ZipFile(path, "r") as source:
        order: list[str] = []
        entries = {}
        for info in source.infolist():
            if info.filename not in entries:
                order.append(info.filename)
            entries[info.filename] = (info, source.read(info.filename))

    descriptions = {
        "word/document.xml": "东北大学校名标识",
        "word/footer1.xml": "页码",
        "word/footer3.xml": "页码",
    }
    namespace = {"wp": "http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing"}
    vml = {"v": "urn:schemas-microsoft-com:vml"}
    for part, description in descriptions.items():
        if part not in entries:
            continue
        info, data = entries[part]
        root = etree.fromstring(data)
        changed = False
        for node in root.xpath(".//wp:docPr", namespaces=namespace):
            if not node.get("descr"):
                node.set("descr", description)
                changed = True
        if part in ("word/footer1.xml", "word/footer3.xml"):
            # The legacy DOC conversion fixes the page-number frame at 4.65 pt,
            # so two-digit page numbers wrap onto a second line.
            for extent in root.xpath(".//wp:extent", namespaces=namespace):
                if extent.get("cx") == "59055":
                    extent.set("cx", "254000")
                    changed = True
            for rect in root.xpath(".//v:rect", namespaces=vml):
                style = rect.get("style", "")
                if "width:4.65pt" in style:
                    rect.set("style", style.replace("width:4.65pt", "width:20pt"))
                    changed = True
        if changed:
            entries[part] = (info, etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True))

    with ZipFile(temporary, "w", ZIP_DEFLATED) as target:
        for name in order:
            info, data = entries[name]
            target.writestr(info, data)
    temporary.replace(path)


def compact_front_matter(doc: Document) -> None:
    # The legacy DOC conversion leaves two blank paragraphs that push the cover
    # date to a separate page and eleven blanks before the body page break.
    for index in sorted([18, 19, *range(28, 39)], reverse=True):
        remove_paragraph(doc.paragraphs[index])
    # The legacy template places an instruction line between a forced page
    # break and the full-width table. LibreOffice consequently moves the table
    # to the following page. Remove that line and its trailing empty paragraph;
    # the body table then starts at the top of the intended report page.
    for paragraph in list(doc.paragraphs):
        if paragraph.text.startswith("请按照以下要求填报"):
            body = paragraph._element.getparent()
            following = paragraph._element.getnext()
            body.remove(paragraph._element)
            if following is not None and following.tag == qn("w:p") and not "".join(following.itertext()).strip():
                body.remove(following)
            break


def fill_progress(cell) -> None:
    clear_cell(cell)
    add_heading(cell, "一、目前研究工作主要进展、所占全部工作的比例和已取得的结果")
    add_body(
        cell,
        "本课题面向非结构化场景中的自动泊车规划与控制问题。研究对象是在缺少固定车道中心线、道路拓扑或标准泊车通道的自由空间内，根据环境占据栅格、车辆初始位姿和目标泊车位姿，生成一条无碰撞、满足非完整运动学约束且可由车辆低速执行的轨迹。当前已经建立“普通 Hybrid A* 粗路径规划—轻量迭代轨迹优化—批量基准验证”的完整计算链路。中期阶段的核心结论是：所实现的两级规划方法能够在现有 115 组非结构化泊车案例上稳定地产生粗路径和可用优化轨迹，但搜索耗时长尾、个别走廊边界案例以及尚未完成的闭环跟踪仍构成后续工作的主要边界。",
    )

    add_heading(cell, "1. 研究问题、总体目标与技术路线", level=2)
    add_body(
        cell,
        "本课题研究问题可表述为：给定二维占据栅格、车辆几何及运动学参数、无碰撞的起始位姿和目标泊车位姿，如何在非结构化自由空间中生成一条满足车辆边界与控制约束的时间参数化轨迹，并为闭环跟踪提供连续参考。现阶段将环境视为静态，车辆采用低速运动学模型，不考虑轮胎侧偏、悬架动力学和动态障碍预测。这一边界使研究重点集中在受约束搜索、碰撞建模、数值优化及其接口。",
    )
    add_body(
        cell,
        "总体技术路线分为四层。第一层建立环境和车辆统一表示，将障碍物编码为占据栅格，将车辆外形用于碰撞检查。第二层由普通 Hybrid A* 在位置—航向混合状态空间中搜索可达路径，解决障碍物绕行、非完整约束和换向选择。第三层根据粗路径构造时间初值与安全走廊，通过轻量迭代最优控制求解得到连续状态和控制序列。第四层将优化轨迹作为参考，后续建立低速跟踪控制与闭环仿真，并在必要时触发重新规划。",
    )
    add_academic_table(
        cell,
        ["研究层次", "输入与任务", "中期状态"],
        [
            ["环境与车辆建模", "占据栅格、车身几何、运动学及控制边界", "已完成"],
            ["粗路径规划", "搜索无碰撞且满足最小转弯半径的位姿序列", "已完成普通 Hybrid A* 基线"],
            ["轨迹优化", "构造安全走廊并优化时间、平滑性与可行性", "已完成轻量迭代基线"],
            ["轨迹跟踪", "将参考轨迹转化为转向和纵向控制指令", "待完成"],
            ["系统评价", "批量案例、困难场景、闭环误差及计算开销", "已完成开环基准，待补闭环"],
        ],
        [1.25, 2.75, 1.45],
    )

    add_heading(cell, "2. 普通 Hybrid A* 粗路径规划方法", level=2)
    add_heading(cell, "2.1 状态空间与车辆运动学", level=2)
    add_body(
        cell,
        "搜索状态由车辆参考点的平面位置和航向角构成。位置按照固定栅格分辨率离散，航向角按照固定角度间隔划分为有限方向区间；每个离散索引保存当前发现的最低到达代价，同时保留连续位姿用于扩展和碰撞检测。该混合表示兼具离散搜索的可管理规模与连续车辆运动的几何真实性，避免了纯二维栅格路径中大量不可跟踪的直角转折。",
    )
    add_body(
        cell,
        "节点以位置—航向三元组入表，键值按式(1)计算，其中 ρ = 0.4 m、Δθ = 5°。",
    )
    add_equation(cell, eq1(), 1)
    add_body(
        cell,
        "车辆低速运动采用前轮转向自行车模型。对给定行驶方向和恒定前轮转角，车辆沿恒定曲率圆弧推进；当曲率接近零时按直线更新，否则利用圆弧的解析积分更新位置与航向。每个运动原语长度为 0.8 m，内部以 0.10 m 步长离散检查，位置搜索分辨率为 0.4 m，航向分辨率为 5°。每个方向采样 5 个转角，覆盖左右极限转角和零转角，并同时生成前进、倒车两类原语。",
    )
    add_body(
        cell,
        "记运动原语长度为 Δs、前轮转角为 δ，则曲率与圆弧积分由式(2)和式(3)给出；当 κ 趋近于零时按直线更新。",
    )
    add_equation(cell, eq2(), 2)
    add_equation(cell, eq3(), 3)
    add_heading(cell, "2.2 搜索代价与启发式函数", level=2)
    add_body(
        cell,
        "累计代价由行驶距离、倒车惩罚、换向惩罚、转向幅值惩罚和相邻原语转角变化惩罚共同构成。当前前进行驶单位代价为 1.0，倒车系数为 1.5，换向附加代价为 8.0，转向幅值和转角变化的权重分别为 0.4 与 0.8。其作用不是禁止倒车或大转角，而是在多条可行路径之间优先选择换向较少、操纵更平顺的方案。代价权重仍属于需要通过消融实验进一步验证的工程参数。",
    )
    add_body(
        cell,
        "沿父链累加的代价按式(4)计算：行驶方向系数按前进 1.0、倒车 1.5 取值，转角幅值与转角变化权重分别为 0.4 和 0.8，换向附加代价为 8.0，方括号为指示函数。",
    )
    add_equation(cell, eq4(), 4)
    add_body(
        cell,
        "启发式估计同时考虑障碍物拓扑和车辆最小转弯半径。首先以目标位置为源点在二维栅格上反向计算障碍感知距离，使搜索能够避开被障碍物分隔的区域；其次计算忽略障碍物时的 Reeds–Shepp 距离，为允许前进和倒车的曲率受限车辆提供非完整运动下界。实际启发值取两者中的较大者，从而在不低估主要约束代价的前提下增强方向性。当前启发权重为 1.0，保持标准 A* 的评价结构。",
    )
    add_body(
        cell,
        "启发值取二维障碍感知距离与 Reeds–Shepp 距离中的较大者，如式(5)所示。",
    )
    add_equation(cell, eq5(), 5)
    add_heading(cell, "2.3 解析扩展与碰撞检测", level=2)
    add_body(
        cell,
        "为减少靠近目标时在离散状态空间中的细碎搜索，算法周期性尝试使用 Reeds–Shepp 曲线直接连接当前状态和目标状态。当当前节点距目标小于 8 m，或累计扩展节点数达到 20 的整数倍时，生成候选解析曲线；只有候选曲线上的全部采样位姿均通过碰撞检查，解析连接才被接受。这一机制不改变搜索主体，主要用于改善末端姿态对齐效率。",
    )
    add_body(
        cell,
        "碰撞检查贯穿整段运动原语，而不是只检查原语终点。车辆外形采用前、后两个覆盖圆近似，圆心沿车辆纵轴布置，半径由车辆长宽参数确定。双圆模型比单点模型更能反映车身扫掠空间，又比逐边多边形相交计算更简洁，适合在大量搜索扩展中重复调用。只有所有内部采样点均无碰撞，后继状态才进入开放集合；起点和终点若发生碰撞，规划直接判定不可行。",
    )
    add_body(
        cell,
        "车辆外形用前、后两个覆盖圆近似。圆心偏置与覆盖半径按式(6)由实车尺寸确定，碰撞判据为式(7)，几何关系如图1所示。",
    )
    add_equation(cell, eq6(), 6)
    add_equation(cell, eq7(), 7)
    add_figure(
        cell,
        "fig_twodisc_model.png",
        "图1  双圆车辆覆盖模型（按本课题车辆参数绘制）",
        "矩形为车身，两个虚线圆为覆盖圆，圆心位于车身纵轴的四分点。",
    )
    add_heading(cell, "2.4 搜索终止与粗路径重建", level=2)
    add_body(
        cell,
        "搜索按照累计代价与启发式代价之和选择优先扩展节点。对落入同一位置—航向离散索引的候选状态，只保留累计代价更小的状态；已关闭状态不再重复扩展。搜索预算上限为 250000 个节点，以限制极端场景中的计算资源。当解析连接成功后，算法沿父节点关系回溯得到离散节点链，再重新仿真各运动原语，恢复内部采样点，最后拼接解析曲线，并根据相邻位姿的运动方向标注前进或倒车。",
    )
    add_body(
        cell,
        "粗路径的输出是按空间顺序排列的车辆位姿和方向序列，其主要任务是确定绕障拓扑与换向结构，而不是直接保证速度和控制连续。该输出随后被重新赋时并转化为轨迹优化初值。由此，普通 Hybrid A* 的成功判据是生成连续无碰撞位姿序列；最终轨迹是否满足速度、加速度、转角及终端姿态约束，则由下一阶段进一步评价。",
    )
    add_academic_table(
        cell,
        ["参数类别", "当前设置", "作用"],
        [
            ["搜索分辨率", "位置 0.4 m，航向 5°", "控制状态规模与姿态辨识精度"],
            ["运动原语", "长度 0.8 m，积分步长 0.10 m", "决定扩展尺度和碰撞采样密度"],
            ["控制采样", "每个行驶方向 5 个转角", "覆盖直行及左右转向"],
            ["解析扩展", "每 20 个节点或距目标小于 8 m", "加快末端姿态连接"],
            ["搜索预算", "最多扩展 250000 个节点", "限制极端计算开销"],
        ],
        [1.20, 2.05, 2.20],
    )

    add_heading(cell, "3. 轻量迭代轨迹优化方法", level=2)
    add_heading(cell, "3.1 优化状态、控制量与边界条件", level=2)
    add_body(
        cell,
        "轨迹优化将车辆平面位置、航向角、纵向速度和前轮转角作为状态，将纵向加速度和前轮转角速度作为控制量，并把总行驶时间作为待优化变量。车辆低速运动仍采用自行车模型：位置变化由速度和航向决定，航向变化由速度、轴距与转角共同决定，速度和转角分别由加速度与转角速度积分得到。该状态—控制定义能够把搜索路径扩展为控制层可用的时间序列。",
    )
    add_body(
        cell,
        "低速停车过程按式(8)的自行车模型描述：状态为平面位置、航向、速度与前轮转角，控制量为纵向加速度与转角速度，总行驶时间作为待优化变量。",
    )
    add_equation(cell, eq8(), 8)
    add_body(
        cell,
        "起点约束固定车辆初始位置、航向、速度、转角及控制状态；终点约束固定目标位置、速度、转角及控制状态，并通过正弦和余弦误差约束目标航向，以避免角度跨越正负π时产生不连续。状态和控制还受到车辆物理边界限制：最大纵向速度为 2.5 m/s，最大纵向加速度为 0.4 m/s²，最大前轮转角为 0.7 rad，最大转角速度为 0.5 rad/s。上述参数与主要参考文献的车辆设置保持一致[3]。",
    )
    add_body(
        cell,
        "状态与控制量的物理边界见式(9)，起终点的边界条件见式(10)；终点航向用正弦和余弦约束，避免角度跨越 ±π 时产生不连续。",
    )
    add_equation(cell, eq9(), 9)
    add_equation(cell, eq10(), 10)
    add_heading(cell, "3.2 双圆车辆几何近似", level=2)
    add_body(
        cell,
        "矩形车辆与任意障碍物的精确非穿透约束通常包含大量非线性几何关系。为降低复杂度，本研究使用两个等半径圆覆盖车身主体，前、后圆心固定在车辆纵向轴线上，并随车辆位姿同步变化。车辆前悬、轴距、后悬和宽度分别为 0.96 m、2.80 m、0.929 m 和 1.942 m，据此计算双圆圆心偏置与覆盖半径。优化过程中只需保证两个圆心位于各自安全走廊内，即可用保守方式近似保证车身与障碍物分离。",
    )
    add_body(
        cell,
        "前、后圆心由位姿按式(11)确定，其偏置与半径沿用式(6)。",
    )
    add_equation(cell, eq11(), 11)
    add_body(
        cell,
        "双圆模型的保守性意味着车辆矩形外形之外可能存在少量额外占据区域，因此它可能排除部分理论上可通过的极窄路径；但这种保守裕度也能吸收栅格分辨率、轨迹离散和后续跟踪误差。现阶段选择双圆模型的原因是计算结构简单、与安全走廊天然兼容，适合建立可靠基线。后续若在窄通道中出现明显过度保守，可比较多圆近似或有向矩形约束，但这属于模型精度与求解效率之间的新权衡。",
    )
    add_heading(cell, "3.3 安全走廊构造", level=2)
    add_body(
        cell,
        "对初始轨迹的每个离散时刻，先计算前、后覆盖圆的圆心位置，再分别从圆心种子出发构造轴对齐矩形安全区域。矩形按照上、左、下、右的顺序以 0.1 m 步长逐方向扩张；若试探扩张后的矩形与按覆盖圆半径膨胀的障碍物发生碰撞，则停止该方向的扩张，否则接受新边界。每个方向最大扩张距离为 10 m。最终得到的成对走廊以简单上下界形式限制两个圆心坐标。",
    )
    add_body(
        cell,
        "由此得到的走廊约束可写成式(12)的盒约束形式，其规模只与离散节点数有关，与障碍物数量无关。",
    )
    add_equation(cell, eq12(), 12)
    add_body(
        cell,
        "安全走廊把复杂的障碍物几何预处理为优化变量的盒约束，使内部数值优化不必反复计算车辆与每个障碍物的非线性距离。然而，走廊质量依赖参考轨迹。如果参考点本身落入膨胀障碍区域，或粗路径与障碍物间隙不足，走廊可能退化或无法生成。因此，走廊构造不仅是碰撞约束转换步骤，也是连接搜索结果与连续优化的关键接口；当前唯一未达到严格收敛阈值的边界案例正与该接口有关。",
    )
    add_heading(cell, "3.4 初始轨迹构造", level=2)
    add_body(
        cell,
        "粗路径首先按累计弧长和行驶方向划分为若干前进或倒车段。每个方向段的起点和终点速度设为零，段内速度根据距相邻停车点的距离和最大加速度构造对称速度包络，从而在换向处自然形成停车。随后依据相邻点距离和平均速度估计时间；低速退化时使用恒加速度关系估计时间，避免除零。完成赋时后，将整条轨迹均匀重采样为 50 个有限元，即 51 个离散节点。",
    )
    add_body(
        cell,
        "各方向段内的速度包络按式(13)构造，节点时间按式(14)沿弧长累加，换向点处速度为零，如图2所示。",
    )
    add_equation(cell, eq13(), 13)
    add_equation(cell, eq14(), 14)
    add_figure(
        cell,
        "fig_speed_envelope.png",
        "图2  由粗路径重建的初始速度包络（Case 44）",
        "横轴为弧长，纵轴为带符号的初始速度，竖直虚线为换向点。",
    )
    add_body(
        cell,
        "在均匀时间网格上，位置、连续化航向和速度由相邻粗路径点插值得到。再根据相邻航向变化、当前速度和轴距反推前轮转角，根据速度差和转角差计算加速度与转角速度，并把结果截断到车辆边界内。该过程不是最终求解，而是为非线性优化提供物理上较合理的初值。初值越接近可行轨迹，后续走廊和数值迭代越稳定；反之，换向附近的稀疏点、航向跳变或障碍间隙不足都可能放大求解难度。",
    )
    add_heading(cell, "3.5 目标函数、直接转录与不可行度", level=2)
    add_body(
        cell,
        "优化目标由总行驶时间、舒适性项和不可行度惩罚组成。舒适性项对纵向加速度平方以及速度与转角速度乘积的平方进行时间积分，兼顾加减速平缓和转向运动平滑；当前舒适性权重为 0.01。总时间作为主目标促使车辆避免不必要停滞，但所有状态与控制仍受边界约束，因此不会通过无限增大速度缩短时间。",
    )
    add_body(
        cell,
        "时间—舒适性目标写作式(15)，舒适性权重取 0.01。",
    )
    add_equation(cell, eq15(), 15)
    add_body(
        cell,
        "连续最优控制问题采用直接转录离散化。相邻节点间使用一阶显式积分关系衡量位置、航向、速度和转角的动力学残差；双圆圆心变量与车辆位姿的解析几何关系也形成残差；终端航向误差用正弦和余弦差表示。所有残差的加权平方和定义为不可行度。优化器在盒约束内最小化“时间—舒适性—不可行度惩罚”目标，当前惩罚权重为 10⁹，以强烈推动解满足动力学和几何一致性。",
    )
    add_body(
        cell,
        "一阶显式转录后的动力学残差为式(16)，双圆几何残差为式(17)。",
    )
    add_equation(cell, eq16(), 16)
    add_equation(cell, eq17(), 17)
    add_body(
        cell,
        "三类残差按式(18)加权后合成不可行度，见式(19)；首末节点取梯形权重 β = Δt/2，内部节点取 Δt。",
    )
    add_equation(cell, eq18(), 18)
    add_equation(cell, eq19(), 19)
    add_body(
        cell,
        "优化器实际最小化的复合目标为式(20)，惩罚权重取 10⁹ 量级。",
    )
    add_equation(cell, eq20(), 20)
    add_heading(cell, "3.6 外层迭代求解", level=2)
    add_body(
        cell,
        "每次外层迭代先围绕当前参考轨迹重新构造安全走廊，再求解对应的盒约束中间问题；求得的新轨迹成为下一次迭代的参考。内部数值求解最多迭代 300 次，外层最多进行 10 次。当不可行度低于 10⁻⁶ 时，判定达到严格收敛；若达到外层迭代上限但仍得到满足基本边界的轨迹，则将其标记为可用输出而不宣称严格收敛。这样的双重判据能够区分“数值求解器返回轨迹”和“轨迹达到预定一致性精度”。",
    )
    add_body(
        cell,
        "每轮求解的箱式子问题为式(21)，收敛判据为式(22)：不可行度低于 10⁻⁶ 即返回，达到外层迭代上限仍不满足时按可用输出处理。",
    )
    add_equation(cell, eq21(), 21)
    add_equation(cell, eq22(), 22)
    add_body(
        cell,
        "内部问题采用边界约束非线性优化，并以自动微分计算目标梯度，以有限内存拟牛顿方法近似二阶信息。该实现避免显式构造大规模 Hessian，适合中等规模离散轨迹。由于每轮走廊由上一轮轨迹决定，整个方法仍属于迭代近似，而非对原始非凸碰撞最优控制问题的一次全局求解。现有结果支持其在当前案例集上的高可用性，但不支持全局最优或对任意场景必然收敛的结论。",
    )
    add_academic_table(
        cell,
        ["优化要素", "当前设置", "评价含义"],
        [
            ["离散规模", "50 个有限元，51 个节点", "平衡轨迹分辨率与问题规模"],
            ["走廊扩张", "步长 0.1 m，单方向上限 10 m", "将碰撞关系转化为盒约束"],
            ["目标权重", "舒适性 0.01，不可行度 10⁹", "时间优先并强化一致性"],
            ["迭代上限", "内层 300 次，外层 10 次", "限制数值求解成本"],
            ["严格阈值", "不可行度小于 10⁻⁶", "区分可用输出与严格收敛"],
        ],
        [1.20, 2.10, 2.15],
    )

    add_heading(cell, "4. 软件实现与实验设计", level=2)
    add_body(
        cell,
        "目前已完成环境表示、普通 Hybrid A*、轨迹初值生成、安全走廊构造、轻量迭代优化、批量案例运行和结果可视化等环节。实现采用模块化接口，使粗路径、方向信息、时间化状态和控制序列能够逐级传递。中期报告只评价普通 Hybrid A* 与轨迹优化构成的现行基线，不混入其他历史算法版本，从而保证算法口径与当前技术路线一致。",
    )
    add_body(
        cell,
        "实验集包含 115 组非结构化泊车案例，覆盖不同起终位姿、障碍物布局、前进倒车组合和狭窄空间。批量程序对每个案例记录粗路径成功、优化器可用输出、严格收敛、两阶段耗时、总耗时、外层迭代次数和最终不可行度。所有案例均采用同一组车辆参数和算法参数。当前结果用于验证实现完整性和发现边界案例，不将固定案例集上的表现外推为对所有停车环境的普遍性能。",
    )
    add_body(
        cell,
        "成功口径分为三级。第一级是粗路径成功，即搜索器生成无碰撞位姿与方向序列；第二级是优化器输出可用，即数值求解器返回满足基本边界的时间化轨迹；第三级是严格收敛，即最终不可行度低于 10⁻⁶。分级统计能够避免把前端搜索失败、数值求解失败和精度未达标混为同一种失败，也便于在后续改进中定位收益来自哪个环节。",
    )
    add_body(
        cell,
        "耗时评价同时报告平均值、中位数、P95 和最大值。平均值反映总体计算负担，但容易受到少数慢案例影响；中位数描述典型案例；P95 和最大值用于暴露工程系统更关心的尾部延迟。由于当前尚未完成统一硬件上的重复多轮统计，也未建立实时控制周期要求，报告只陈述观测耗时，不把现有轨迹优化结果表述为实时算法。",
    )

    add_heading(cell, "5. 实验结果与分析", level=2)
    add_body(
        cell,
        "在 115 组案例中，普通 Hybrid A* 均生成了粗路径，粗路径成功率为 100%；轨迹优化器对全部案例给出可用输出，可用输出率同样为 100%；其中 114 组最终不可行度低于 10⁻⁶，严格收敛率约为 99.13%。这一结果表明当前两级方法已经形成稳定的端到端离线链路，同时也说明仅报告“生成轨迹”会掩盖一个未达到严格阈值的边界案例。",
    )
    add_body(
        cell,
        "Hybrid A* 耗时中位数为 63.4 ms、平均值为 432.5 ms、P95 为 2.56 s、最大值为 7.86 s。平均值显著高于中位数，且最大值远高于 P95，说明搜索时间呈明显右偏长尾。多数场景能够较快获得粗路径，但障碍物布局、目标姿态和换向结构复杂时，离散搜索可能扩展大量节点。后续优化应优先分析慢案例的扩展节点数、解析连接成功时机及重复状态，而不能只追求平均耗时下降。",
    )
    add_body(
        cell,
        "轨迹优化耗时中位数为 2.30 s、平均值为 2.02 s、P95 为 3.40 s、最大值为 4.12 s；总耗时中位数为 2.41 s、平均值为 2.46 s、P95 为 5.04 s、最大值为 10.38 s。轨迹优化耗时相对集中，并在典型案例中占据主要计算量；在极端慢案例中，Hybrid A* 搜索长尾会进一步推高总耗时。外层迭代次数中位数为 3 次、平均值约为 2.49 次、最大值为 5 次，说明多数案例在少量参考更新后即可达到当前终止条件。",
    )
    add_body(
        cell,
        "最终不可行度中位数约为 1.05×10⁻⁹，说明严格收敛案例通常远低于阈值。Case 113 的最终不可行度为 5.20×10⁻⁵，并出现安全走廊种子与膨胀障碍区域冲突的诊断，因此被保留为边界案例。当前证据只能确定问题与走廊构造及其参考初值有关，不能在缺少逐项对照实验时归结为单一参数。该案例为后续比较走廊回退、种子投影、路径重采样和安全裕度调整提供了明确对象。",
    )

    add_figure(
        cell,
        "fig_01_benchmark_overview.png",
        "图3  当前基线在115组非结构化泊车案例上的总体表现",
        "四面板图，展示三种成功口径、运行时间分布、外层迭代次数和逐案例耗时。",
    )
    add_figure(
        cell,
        "fig_02_representative_trajectories.png",
        "图4  中位耗时、最长耗时和边界案例中的粗路径与优化轨迹",
        "三个代表性泊车案例，灰色为障碍物，蓝色虚线为Hybrid A*路径，绿色实线为优化轨迹。",
    )
    add_figure(
        cell,
        "fig_03_convergence_profiles.png",
        "图5  轻量迭代轨迹优化的不可行度收敛特征",
        "两面板图，展示逐案例外层迭代历史和最终不可行度经验分布。",
    )
    add_body(
        cell,
        "图6 进一步给出两个代表性案例的四类控制量时间历程。Case 85 的最大速度为 1.54 m/s、最大加速度为 0.27 m/s²；Case 113 的最大加速度为 0.40 m/s²、最大转角速度为 0.49 rad/s，均未越过式(9)给出的边界，说明箱式约束在求解结果中确实生效。",
    )
    add_figure(
        cell,
        "fig_bound_profiles.png",
        "图6  优化轨迹的速度、加速度、前轮转角与转角速度及其边界",
        "2×2面板，实线为Case 85，虚线为Case 113，灰虚线为式(9)的边界。",
    )

    add_heading(cell, "6. 阶段性讨论与方法边界", level=2)
    add_body(
        cell,
        "现有结果首先证明了方法链路的完整性：普通 Hybrid A* 能为全部测试场景提供绕障拓扑和换向结构，轻量迭代优化能够把这些离散路径转化为包含速度和控制量的时间轨迹。两级结构将全局搜索和连续约束分开处理，使各阶段的成功标准、误差来源和改进方向保持清晰。代表性轨迹图也显示，优化结果相对于粗路径更加连续，并保持在障碍物自由空间内。",
    )
    add_body(
        cell,
        "其次，当前结果并不等价于完整自动泊车系统已经实现。实验尚未加入闭环车辆跟踪、定位噪声、执行器滞后和动态障碍；双圆碰撞模型与安全走廊具有保守性；固定有限元数量可能在长距离或急剧换向场景中降低局部解析度；耗时统计也尚未通过多次重复实验分离操作系统抖动。因而，中期阶段能够支持的结论是“开环规划与轨迹优化基线有效”，而不是“车辆可以在任意环境中实时安全泊车”。",
    )
    add_body(
        cell,
        "从算法耦合看，粗路径质量决定安全走廊和初值质量。若搜索仅以较低累计代价到达目标，却在障碍物边缘形成狭小间隙或频繁换向，轨迹优化的可行域将受到限制。因此，后续对 Hybrid A* 的评价不能只看成功率和搜索时间，还应统计最小障碍间距、路径长度、换向次数、曲率变化及其对优化迭代的影响。相应地，优化器的改进也应报告是否减少对前端路径质量的敏感性。",
    )
    add_body(
        cell,
        "从结果解释看，115 组案例全部得到可用轨迹但仍有 1 组未严格收敛，说明“可用性”和“精确可行性”之间存在实际差别。保留这一差别有助于避免过度陈述，也为后续研究提供可检验问题：走廊种子修复是否能够把边界案例降到阈值以下；该修复是否会降低其他案例的安全裕度；更密的时间离散是否改善动力学残差，以及代价是否可接受。后续实验将以这些问题为核心开展配对比较。",
    )

    add_heading(cell, "7. 阶段性完成比例与已取得成果", level=2)
    add_body(
        cell,
        "按“问题与文献调研、普通 Hybrid A* 基线、轨迹优化基线、批量验证、算法改进、轨迹跟踪、系统集成与论文写作”等工作包估算，当前总体完成度约为 60%。已完成部分包括：明确非结构化场景下的研究问题和技术边界；完成普通 Hybrid A* 粗路径规划；完成双圆模型、安全走廊、初值生成和轻量迭代轨迹优化；建立 115 组案例的批量评价与结果可视化；识别搜索长尾和走廊边界案例。未完成部分主要是两级算法的系统优化、统一对照与消融实验、轨迹跟踪闭环、噪声和扰动测试以及最终论文整理。",
    )
    add_body(
        cell,
        "当前已经形成可独立运行的规划与优化程序、成套案例数据、六组实验图和可复现的指标汇总。方法层面已能够用论文式结构解释问题建模、普通 Hybrid A* 搜索、初始轨迹构造、安全走廊和惩罚迭代的因果关系；实验层面已建立粗路径成功、可用输出和严格收敛三种统计口径。现阶段尚无已发表论文或授权专利，因此报告不作相关成果声明。完成度比例仍应结合开题报告任务权重和导师意见最终确认。",
    )


def fill_adjustments(cell) -> None:
    clear_cell(cell)
    add_heading(cell, "二、根据国内外研究进展及项目情况作出的调整和变动")
    add_body(
        cell,
        "本课题的选题背景是停车场、地下车库、园区空地等非结构化场景中的自动泊车规划与控制。与结构化道路不同，这些区域通常没有连续车道线和稳定拓扑先验，车辆必须直接在二维自由空间中选择行驶方向、前轮转角与换向位置，因而规划既要应对不规则障碍布局，又要保证曲率、速度和控制连续。开题阶段确定采用搜索与优化相结合的分层结构实现该目标，但未限定前端搜索器的具体形式。",
    )
    add_body(
        cell,
        "从已有研究看，泊车运动规划大致沿两条线索展开。搜索类方法中，Dolgov 等[1]在离散栅格中保存连续车辆状态，并以满足车辆运动学的扩展方式处理未知或半结构化环境，能够绕开障碍并处理换向，但受离散分辨率与搜索时间限制；采样类方法如双向快速扩展随机树[9]探索更快，轨迹质量却依赖采样策略。优化类方法把运动学、边界与碰撞约束写入最优控制问题，已有工作分别研究两阶段轨迹优化[4]、优化型碰撞规避[5]、安全通行走廊约束[6]、直接轨迹规划[7]和时间最优机动[11]，共同困难是非凸碰撞约束、初值敏感性与计算负担；Li 等[3]以双圆近似、轴对齐走廊和不可行度惩罚构成的轻量迭代框架，在这三者之间提供了较适合低速泊车的折中。Paden 等的综述[2]亦指出，各类方法在完备性、最优性、计算效率与动力学一致性上各有取舍。",
    )
    add_body(
        cell,
        "在规划—控制一体化方面，可重规划泊车系统[8]、双向快速扩展随机树与模型预测控制的结合[9]、面向代客泊车的规划与跟踪[10]都表明，规划结果须经闭环跟踪、控制饱和和重新规划检验，才能构成完整系统。据此，本课题以普通 Hybrid A* 为搜索基线、以轻量迭代轨迹优化为连续化环节：搜索给出绕障拓扑与换向序列，优化把离散位姿转化为时间参数化轨迹，安全走廊是两者的接口。中期阶段因此把重心放在打通这一链路并建立可复现基线上，而不是同时铺开多个算法变体。",
    )
    add_body(
        cell,
        "在上述问题边界内，研究目标仍为非结构化场景下的自动泊车规划与控制；结合当前源码基础、可复现性要求和中期阶段的时间安排，对技术路线作了以下调整。",
    )
    add_list_item(
        cell,
        "规划前端明确采用项目现有的普通 Hybrid A*，不再把增强混合 A* 作为系统依赖。后续优化集中在启发式函数、解析扩展触发、运动原语和代价权重等普通 Hybrid A* 内部环节，以保证方法边界清楚、基线可复现。",
        number="（1）",
    )
    add_list_item(
        cell,
        "轨迹优化以 Li 等的轻量迭代框架[3]为主要依据，优先保证双圆模型、安全走廊、动力学约束和不可行度迭代等核心环节正确实现，再开展求解效率与边界鲁棒性改进。",
        number="（2）",
    )
    add_list_item(
        cell,
        "评价方式由少量案例可视化扩展为 115 组案例的批量测试，并分别统计粗路径成功、优化器可用输出和严格收敛三种口径。该调整避免把求解器返回结果直接等同于严格收敛，也使后续算法改进能够采用同一批案例进行配对比较。",
        number="（3）",
    )
    add_list_item(
        cell,
        "轨迹跟踪由前期的概念性任务调整为分阶段实现：先建立低速泊车的基础跟踪控制器和统一误差指标，再根据基线结果评估是否引入模型预测控制。这样可以先验证规划—优化—控制接口，再增加控制器复杂度。",
        number="（4）",
    )
    add_heading(cell, "调整依据与对研究结论的影响", level=2)
    add_body(
        cell,
        "取消对增强混合 A* 的依赖并不意味着放弃规划性能改进，而是把研究对象限定为定义明确的普通 Hybrid A*。这一调整使搜索状态、运动原语、启发式函数、解析扩展和代价项均能够逐项说明，实验中的性能变化也可归因于普通算法内部设置。后续若改进启发式或碰撞检测，将作为基线上的单因素改动进行报告，不再以另一个整体算法名称替代机制说明。",
    )
    add_body(
        cell,
        "轨迹优化路线保持不变，但中期阶段强调“复现核心框架并验证边界”，而不是在缺少统一基准时直接宣称优于已有方法。主要参考文献提供双圆模型、安全走廊、时间—舒适性目标和不可行度迭代的总体思想[3]；本课题依据现有环境表示和普通 Hybrid A* 输出完成工程化衔接，并通过 115 组案例验证接口。由此，当前贡献边界是完整实现与系统验证，进一步的方法创新需要由后续对照和消融实验证明。",
    )
    add_body(
        cell,
        "评价口径的调整提高了结果透明度。粗路径成功反映搜索可达性，可用优化输出反映求解器是否返回轨迹，严格收敛则反映动力学和几何残差是否达到预设阈值。三种口径同时保留后，Case 113 不会被简单归类为完全成功或完全失败，而是被准确描述为“有可用轨迹但未达到严格收敛”。这一分类将沿用到后续算法比较。",
    )
    add_body(
        cell,
        "工作顺序也由并行增加多个复杂模块调整为先完成证据闭环。普通 Hybrid A* 的改进必须在固定案例集上证明对成功率、节点数和尾部耗时的影响；轨迹优化改进必须同时检查收敛、控制边界和障碍裕度；跟踪控制必须在无扰动与有扰动条件下报告误差及计算开销。只有当前一阶段输出满足下一阶段输入要求时，才继续增加算法复杂度。",
    )
    add_body(
        cell,
        "上述调整使课题从“算法数量驱动”转向“问题链路与证据驱动”。其预期收益是方法边界更清楚、实验可复现、失败案例可追踪，也便于在学位论文中形成从问题建模、算法实现到系统验证的连续论证。相应代价是中期阶段不把尚未完成的增强策略和闭环控制列为既有成果，而将其作为有明确验收指标的后续任务。",
    )
    add_body(
        cell,
        "上述调整没有改变课题面向非结构化场景完成自动泊车规划与控制的总体目标，主要影响是减少了对额外规划算法的依赖，并将剩余工作转化为可通过同一数据集和统一指标验证的任务。由于尚未取得开题报告原文，本节未对开题报告中的具体表述作逐句引用；在终稿前应根据开题报告补充“原计划—调整内容—调整原因”的对应关系。",
    )


def fill_plan(cell) -> None:
    clear_cell(cell)
    add_heading(cell, "三、下一步工作进度安排和预期成果")
    add_body(
        cell,
        "下一阶段将保持普通 Hybrid A* + 轻量迭代轨迹优化的基线结构，按四个阶段推进。每个阶段均以代码、测试、CSV 数据和图表为验收产物，先更新实验数据，再更新图表和报告文字。",
    )
    add_heading(cell, "第1阶段  普通 Hybrid A* 性能优化", level=2)
    add_body(
        cell,
        "计划在中期考核后第1—2个月完成。重点分析启发式权重、解析扩展周期、位置与航向分辨率、运动原语长度、换向与转向代价以及碰撞检测开销。改进前后在同一硬件、同一构建模式和同一115组案例上进行配对实验，统计成功率、扩展节点数、耗时中位数、P95、最大值、路径长度和换向次数。预期形成优化后的 Hybrid A* 代码、参数消融结果和搜索长尾案例分析。",
    )
    add_heading(cell, "第2阶段  轨迹优化鲁棒性与效率改进", level=2)
    add_body(
        cell,
        "计划在第2—3个月完成。以 Case 113 为首要诊断对象，依次验证走廊种子修复、走廊构造回退、粗路径重采样、初值调整、惩罚权重调度和热启动。评价指标包括严格收敛率、外层迭代次数、最终不可行度、优化时间以及速度、转角、加速度和转角速度约束。预期消除当前可复现的走廊边界问题，形成困难案例集和改进前后对照图。若 Case 113 仍无法收敛，将保留失败并说明适用边界，不删除样本。",
    )
    add_heading(cell, "第3阶段  轨迹跟踪与闭环仿真", level=2)
    add_body(
        cell,
        "计划在第3—4个月完成。首先实现低速横向 Stanley 或 LQR 与纵向 PID 的基础控制器，打通优化轨迹到控制指令的接口；随后根据基线误差和计算开销评估是否增加运动学模型预测控制。测试覆盖前进、倒车、换向、弯道和窄通道，统计横向误差、航向误差、终点位姿误差、控制平滑性、约束违反和单周期计算时间。预期形成可重复的闭环仿真、控制器对照表和跟踪效果图。",
    )
    add_heading(cell, "3.1 轨迹跟踪问题建模", level=2)
    add_body(
        cell,
        "轨迹跟踪模块将接收带时间戳的位置、航向、速度、前轮转角、加速度和转角速度参考序列，并输出纵向与横向控制指令。跟踪误差至少包括车辆参考点到目标轨迹的横向偏差、车辆航向与参考航向的角度偏差、纵向速度偏差以及终点位姿偏差。对低速泊车而言，误差定义还必须正确处理倒车：倒车时车辆运动方向与车身朝向相反，若沿用前进工况的符号约定，控制作用可能出现方向性错误。",
    )
    add_body(
        cell,
        "闭环仿真仍以运动学自行车模型作为被控对象，首先验证规划—优化—控制之间的接口和符号一致性。仿真步长将小于轨迹优化的节点间隔，参考状态通过时间插值得到；换向点附近设置低速或停车逻辑，避免车辆在速度符号切换时跨越参考节点。终点判断同时考虑位置、航向和速度，而不是仅以到达目标附近作为完成条件。",
    )
    add_heading(cell, "3.2 基础控制器与模型预测控制候选方案", level=2)
    add_body(
        cell,
        "基础方案采用纵横向分离控制。纵向控制根据参考速度与实际速度误差生成加速度指令，并加入加速度饱和与低速防积分饱和；横向控制可先使用 Stanley 方法或基于误差状态线性化的 LQR，根据横向偏差、航向偏差和参考曲率生成转向指令。基础控制器结构简单、计算开销低、误差来源易于诊断，适合检查倒车符号、换向逻辑和轨迹插值是否正确。",
    )
    add_body(
        cell,
        "若基础控制器在急弯、窄通道或控制饱和场景中出现明显误差，再引入运动学模型预测控制作为候选方案。模型预测控制在有限预测时域内同时优化状态误差和控制变化，可显式加入转角、转角速度、速度及加速度边界，并利用优化轨迹提供的前馈控制。其代价是每个控制周期都需要求解优化问题，因此必须同时报告误差改善和单周期计算时间，不能只比较轨迹曲线是否更接近参考。",
    )
    add_heading(cell, "3.3 闭环评价指标与扰动试验", level=2)
    add_body(
        cell,
        "闭环评价将按前进、倒车、换向、连续弯道和窄通道进行分层。核心指标包括横向误差均方根与最大值、航向误差均方根与最大值、速度误差、终点位置误差、终点航向误差、控制指令总变差、约束违反次数和单周期计算时间。对于同一条参考轨迹，各控制器使用相同初始偏差、采样周期和执行器边界，保证比较条件一致。",
    )
    add_body(
        cell,
        "在无扰动基线通过后，将逐步加入初始位姿偏差、定位噪声、速度测量噪声、转向执行延迟和车辆参数偏差。扰动幅值采用分级设置，用于回答控制器在哪个误差范围内仍能保持稳定跟踪，以及跟踪误差是否侵蚀规划阶段保留的障碍物安全裕度。若最大横向误差接近最小障碍间距，应返回规划与优化阶段增大安全裕度，而不是仅通过提高控制增益掩盖问题。",
    )
    add_heading(cell, "3.4 规划与控制接口的闭环检查", level=2)
    add_body(
        cell,
        "轨迹优化输出的速度符号、换向时刻、航向连续性和控制边界必须与跟踪器使用的车辆坐标系保持一致。接口检查将逐项验证时间戳单调性、状态单位、角度归一化、前进倒车标志、换向点零速条件以及终点停车条件。对接口异常单独设置测试案例，使轨迹跟踪失败能够区分为控制器设计问题、参考轨迹问题或数据约定问题。",
    )
    add_body(
        cell,
        "闭环结果将反向约束前端规划评价。若某些粗路径虽然能够优化收敛，却因换向过多、曲率变化集中或障碍间距过小而难以稳定跟踪，则在 Hybrid A* 代价中增加相应惩罚或在轨迹优化中加强平滑性与安全裕度。这样形成“搜索生成拓扑—优化提高可执行性—跟踪检验闭环性能—误差反馈规划”的迭代闭环。",
    )

    add_heading(cell, "第4阶段  对照实验、消融分析与系统集成", level=2)
    add_heading(cell, "4.1 普通 Hybrid A* 对照与消融", level=2)
    add_body(
        cell,
        "规划算法改进采用配对实验：固定案例、车辆参数、硬件和构建模式，只改变一个因素。首先比较二维障碍感知启发式、Reeds–Shepp 启发式以及两者组合对扩展节点数和尾部耗时的影响；其次改变位置与航向分辨率、运动原语长度和解析扩展周期，观察成功率、路径长度、换向次数与计算时间之间的关系；最后分析换向、倒车、转向和转角变化权重，判断路径质量改善是否会把计算负担转移到轨迹优化阶段。",
    )
    add_body(
        cell,
        "每项消融至少保留粗路径成功率、扩展节点数、中位耗时、P95、最大耗时、路径长度、换向次数和最小障碍间距。由于搜索耗时分布明显偏斜，主要比较中位数和分位数，不只使用平均值。若某项改进降低典型耗时却增加失败数或恶化最大耗时，将如实报告其适用条件，不用单一汇总指标掩盖权衡。",
    )
    add_heading(cell, "4.2 轨迹优化对照与消融", level=2)
    add_body(
        cell,
        "轨迹优化重点比较有限元数量、走廊扩张步长、初值重采样、舒适性权重、不可行度权重和外层迭代上限。评价包括严格收敛率、最终不可行度、外层迭代次数、求解时间、总行驶时间、控制平滑性和最小障碍间距。对 Case 113 等边界案例，依次启用种子投影、走廊回退和局部加密策略，确定哪一环节真正改变收敛结果。",
    )
    add_body(
        cell,
        "优化器改进还需检查是否损害可解释性。例如，增大惩罚权重可能降低残差，但也可能造成数值病态；增加有限元数量可能改善局部动力学一致性，却增加变量规模；扩大走廊可能增加优化自由度，但不能越过真实障碍边界。每项改进都要同时报告收益、计算代价和失败类型，最终选择能够在全案例集上稳定复现的参数组合。",
    )
    add_heading(cell, "4.3 系统级验证与论文材料整理", level=2)
    add_body(
        cell,
        "计划在第5个月及以后完成。统一规划、优化与跟踪模块的输入输出，补充场景分层、参数记录、运行环境和异常案例日志；完成主要算法对照、消融实验和图表复核；在证据表基础上撰写论文相关章节。预期成果包括完整的规划—优化—跟踪软件、可复现实验数据、论文图表、阶段性技术报告及学位论文初稿。论文或专利等成果仅在实际投稿、录用或授权后据实填写。",
    )
    add_heading(cell, "4.4 可复现性与证据管理", level=2)
    add_body(
        cell,
        "后续每轮实验均固定案例版本、车辆参数、算法参数、硬件环境和构建方式，并为每个案例保存输入摘要、阶段状态、耗时和关键指标。结果汇总时保留原始逐案例记录，不只保存平均值。若算法修改改变成功口径或异常处理规则，须重新运行全部案例，避免把不同版本的局部结果拼接为一个不可复核的结论。",
    )
    add_body(
        cell,
        "图表由结构化实验记录自动生成，图中样本数、单位、阈值和统计口径与正文保持一致。代表性案例的选择采用预先定义的规则，例如中位总耗时、最大总耗时和最高最终不可行度，而不是只挑选视觉效果最好的案例。困难案例即使在改进后仍失败，也保留在数据集中并说明失败阶段。",
    )
    add_body(
        cell,
        "论文写作按照“主张—证据—边界”组织。每个主要结论至少对应一个量化指标或可复核案例；没有对照实验支持的内容表述为实现选择或研究计划，不写成性能优势；未来工作从已观察到的长尾、走廊冲突或跟踪误差中导出，避免形成与当前证据无关的任务清单。参考文献只用于支持方法来源、领域背景和比较框架，不替代本项目自身实验。",
    )
    add_body(
        cell,
        "最终验收时将形成三层材料：正文保留研究问题、核心方法、主要结果与结论边界；图表和附录保留参数消融、失败案例及补充统计；实验记录保留逐案例输入与输出。通过这种分层，报告既能保持论文叙事的连贯性，也能保证关键数值具有可追溯来源。",
    )


def fill_issues(cell) -> None:
    clear_cell(cell)
    add_heading(cell, "四、存在问题、建议及需要说明的情况")
    add_list_item(
        cell,
        "搜索耗时存在长尾。Hybrid A* 中位耗时较低，但最复杂案例明显偏慢。建议先按扩展节点数、解析扩展次数、换向次数和障碍密度对慢案例分层，再进行参数与实现优化，避免只比较平均耗时。",
        number="（1）",
    )
    add_list_item(
        cell,
        "轨迹优化仍有边界案例。Case 113 的走廊种子与膨胀障碍物发生冲突，最终不可行度高于严格阈值。当前只能确认问题出现在走廊构造阶段，尚不能把原因归结为单一参数。建议采用逐项对照实验验证走廊、离散化和初值的影响。",
        number="（2）",
    )
    add_list_item(
        cell,
        "轨迹跟踪尚未实现，当前结果只能说明规划与优化链路已建立，不能说明车辆能够稳定闭环执行优化轨迹。建议先完成结构简单、易诊断的跟踪基线，再比较 MPC 等复杂控制方法。",
        number="（3）",
    )
    add_list_item(
        cell,
        "现有实验主要来自固定的115组案例，尚缺场景难度分层、不同参数扰动、控制噪声和真实感知误差测试。后续应记录处理器、操作系统、编译类型及依赖版本，并在同一环境下重复运行，保证时间指标可复核。",
        number="（4）",
    )
    add_list_item(
        cell,
        "本稿的总体完成度按当前工作包估算为约60%，课题正式名称、开题报告对应关系、个人信息和具体考核日期仍需由本人及导师确认后填写。",
        number="（5）",
    )

    add_heading(cell, "主要参考文献", level=2)
    add_reference(cell, 1, "DOLGOV D, THRUN S, MONTEMERLO M, et al. Path planning for autonomous vehicles in unknown semi-structured environments[J]. The International Journal of Robotics Research, 2010, 29(5): 485-501. DOI: 10.1177/0278364909359210.")
    add_reference(cell, 2, "PADEN B, ČÁP M, YONG S Z, et al. A survey of motion planning and control techniques for self-driving urban vehicles[J]. IEEE Transactions on Intelligent Vehicles, 2016, 1(1): 33-55. DOI: 10.1109/TIV.2016.2578706.")
    add_reference(cell, 3, "LI B, ACARMAN T, ZHANG Y, et al. Optimization-based trajectory planning for autonomous parking with irregularly placed obstacles: A lightweight iterative framework[J]. IEEE Transactions on Intelligent Transportation Systems, 2022, 23(8): 11970-11984. DOI: 10.1109/TITS.2021.3109011.")
    add_reference(cell, 4, "CHAI R, TSOURDOS A, SAVVARIS A, et al. Two-stage trajectory optimization for autonomous ground vehicles parking maneuver[J]. IEEE Transactions on Industrial Informatics, 2019, 15(7): 3899-3909. DOI: 10.1109/TII.2018.2883545.")
    add_reference(cell, 5, "ZHANG X, LINIGER A, SAKAI A, et al. Autonomous parking using optimization-based collision avoidance[C]//2018 IEEE Conference on Decision and Control. 2018: 4327-4332.")
    add_reference(cell, 6, "LI B, ACARMAN T, PENG X, et al. Maneuver planning for automatic parking with safe travel corridors: A numerical optimal control approach[C]//2020 European Control Conference. 2020.")
    add_reference(cell, 7, "LIU W, LI Z, LI L, et al. Parking like a human: A direct trajectory planning solution[J]. IEEE Transactions on Intelligent Transportation Systems, 2017, 18(12): 3388-3397. DOI: 10.1109/TITS.2017.2687047.")
    add_reference(cell, 8, "JANG C, KIM C, LEE S, et al. Re-plannable automated parking system with a standalone around view monitor for narrow parking lots[J]. IEEE Transactions on Intelligent Transportation Systems, 2020, 21(2): 777-790. DOI: 10.1109/TITS.2019.2891665.")
    add_reference(cell, 9, "JHANG J H, LIAN F L. An autonomous parking system of optimally integrating bidirectional rapidly-exploring random trees and parking-oriented model predictive control[J]. IEEE Access, 2020, 8: 163502-163523. DOI: 10.1109/ACCESS.2020.3020859.")
    add_reference(cell, 10, "SHI Y, WANG P, WANG X. An autonomous valet parking algorithm for path planning and tracking[C]//2022 IEEE 96th Vehicular Technology Conference. 2022. DOI: 10.1109/VTC2022-Fall57202.2022.10012883.")
    add_reference(cell, 11, "LI B, WANG K, SHAO Z. Time-optimal maneuver planning in automatic parallel parking using a simultaneous dynamic optimization approach[J]. IEEE Transactions on Intelligent Transportation Systems, 2016, 17(11): 3263-3274. DOI: 10.1109/TITS.2016.2546386.")
    add_signature_block(cell)


def main() -> None:
    doc = Document(INPUT)
    compact_front_matter(doc)
    table = doc.tables[0]
    # Remove legacy full-page minimum row heights so the first section can
    # begin directly below the template instruction line without a blank page.
    for row in table.rows:
        tr_pr = row._tr.get_or_add_trPr()
        for tr_height in list(tr_pr.findall(qn("w:trHeight"))):
            tr_pr.remove(tr_height)
        for cant_split in list(tr_pr.findall(qn("w:cantSplit"))):
            tr_pr.remove(cant_split)
    fill_progress(table.rows[0].cells[0])
    fill_adjustments(table.rows[1].cells[0])
    fill_plan(table.rows[2].cells[0])
    fill_issues(table.rows[3].cells[0])

    # Keep template page dimensions and footer fields. Set document metadata only.
    doc.core_properties.title = "硕士学位论文或实践成果中期考核报告"
    doc.core_properties.subject = "非结构化场景自动泊车规划与控制中期进展"
    doc.core_properties.comments = "根据项目源码、115组基准数据和已下载参考文献补充"
    doc.save(OUTPUT)
    patch_ooxml_accessibility(OUTPUT)
    print(OUTPUT)


if __name__ == "__main__":
    main()
