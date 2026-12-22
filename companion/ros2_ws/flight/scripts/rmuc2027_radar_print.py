#!/usr/bin/env python3
"""输出雷达防护板的原尺寸 PDF、SVG 和 A3 安装图。需要 ReportLab、PyMuPDF 和微软雅黑。"""
import argparse
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import fitz
import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

from perception.rmuc2027_radar_board import CORNER, DESIGN, DOTS, PANELS, RADIUS, SIZE, loadBoard


WIDTH, HEIGHT = (round(s * 1000, 6) for s in SIZE)
ROUND = round(CORNER * 1000, 6)
R = round(RADIUS * 1000, 6)
PITCH = round(float(PANELS[1] - PANELS[0]) * 1000, 6)
SPAN = PITCH + WIDTH
GAP = PITCH - WIDTH
FACE = '#f4f4f4'
INK = '#112b3b'
ACCENT = '#00695f'
MUTED = '#445c69'
RULE = '#b4c6c8'
PAPER = '#edf4f3'


def panelDots(center):
    """返回相对各自板心的毫米坐标。"""
    return [(round(float(x - center) * 1000, 6), round(float(y) * 1000, 6))
            for x, y in DOTS if abs(x - center) <= SIZE[0] / 2]


def printHeight():
    cfg = Path(__file__).resolve().parents[1]/'assets/rmuc2027_radar_sim.json'
    boards = [loadBoard(cfg, team) for team in ('blue', 'red')]
    heights = {round(float(b.center[2] - b.deckZ) * 1000, 6) for b in boards}
    if len(heights) != 1:
        raise ValueError('different mounting heights require separate drawings')
    return heights.pop()


def svgPanel(path, dots):
    root = ET.Element('svg', xmlns='http://www.w3.org/2000/svg', width=f'{WIDTH:g}mm',
                      height=f'{HEIGHT:g}mm', viewBox=f'0 0 {WIDTH:g} {HEIGHT:g}')
    ET.SubElement(root, 'rect', width=f'{WIDTH:g}', height=f'{HEIGHT:g}', rx=f'{ROUND:g}', fill=FACE)
    for x, y in dots:
        ET.SubElement(root, 'circle', cx=f'{WIDTH / 2 + x:g}', cy=f'{HEIGHT / 2 - y:g}',
                      r=f'{R:g}', fill='#000000')
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def pdfPanel(c, dots, x=0., y=0., scale=1., outline=False):
    c.saveState()
    c.translate(x, y)
    c.scale(scale, scale)
    c.setFillColor(HexColor(FACE))
    c.setStrokeColor(HexColor(MUTED))
    c.setLineWidth(.27 / scale)
    c.roundRect(0, 0, WIDTH, HEIGHT, ROUND, stroke=int(outline), fill=1)
    c.setFillGray(0.)
    for dx, dy in dots:
        c.circle(WIDTH / 2 + dx, HEIGHT / 2 + dy, R, stroke=0, fill=1)
    c.restoreState()


class Installation:
    """A3 横向。左下角为绘图原点，尺寸用 mm。"""
    def __init__(self, c):
        self.c = c

    def label(self, x, y, text, size=3.45, color=INK, bold=False, align='left', limit=None):
        font = 'YH-B' if bold else 'YH'
        width = pdfmetrics.stringWidth(text, font, size)
        if limit is not None and width > limit:
            raise ValueError(f'oversize label {width:.1f} mm > {limit} mm: {text}')
        x -= width * {'left': 0., 'center': .5, 'right': 1.}[align]
        self.c.setFillColor(HexColor(color))
        self.c.setFont(font, size)
        self.c.drawString(x, y, text)

    def line(self, x0, y0, x1, y1, color=RULE, width=.2):
        self.c.setStrokeColor(HexColor(color))
        self.c.setLineWidth(width)
        self.c.line(x0, y0, x1, y1)

    def block(self, x, y, w, h, color):
        self.c.setFillColor(HexColor(color))
        self.c.rect(x, y, w, h, stroke=0, fill=1)

    def arrow(self, x0, y0, x1, y1):
        self.line(x0, y0, x1, y1, ACCENT, .25)
        self.c.saveState()
        self.c.translate(x1, y1)
        self.c.rotate(math.degrees(math.atan2(y1 - y0, x1 - x0)))
        tip = self.c.beginPath()
        tip.moveTo(0, 0)
        tip.lineTo(-2.8, .67)
        tip.lineTo(-2.8, -.67)
        tip.close()
        self.c.setFillColor(HexColor(ACCENT))
        self.c.drawPath(tip, stroke=0, fill=1)
        self.c.restoreState()

    def dim(self, left, right, y, text):
        mid = (left + right) / 2
        self.arrow(mid, y, left, y)
        self.arrow(mid, y, right, y)
        self.label(mid, y + 1.8, text, 3.6, ACCENT, True, 'center')

    def front(self, pair):
        x0, x1 = 210 - SPAN / 20, 210 + SPAN / 20
        midL, midR = 210 - PITCH / 20, 210 + PITCH / 20
        innerL, innerR = 210 - GAP / 20, 210 + GAP / 20
        y0, y1 = 204 - HEIGHT / 20, 204 + HEIGHT / 20
        for x in (x0, x1, innerL, innerR):
            self.line(x, y1 + 1, x, 247 if x in (x0, x1) else 235)
        self.dim(x0, x1, 245, f'总宽  {SPAN:g}')
        self.dim(x0, innerL, 232, f'{WIDTH:g}')
        self.dim(innerL, innerR, 232, f'净空  {GAP:g}')
        self.dim(innerR, x1, 232, f'{WIDTH:g}')
        for y in (y0, y1):
            self.line(x0 - 13, y, x0 - 1, y)
        self.arrow(x0 - 11, 204, x0 - 11, y0)
        self.arrow(x0 - 11, 204, x0 - 11, y1)
        self.label(x0 - 14, 202.6, f'{HEIGHT:g}', 3.6, ACCENT, True, 'right')
        for pos, dots in zip((x0, innerR), pair):
            pdfPanel(self.c, dots, pos, y0, .1, True)
        self.line(x1 + 1, y1, x1 + 7, y1 + 4, MUTED)
        self.label(x1 + 8, y1 + 3, f'R{ROUND:g}', 3.45, MUTED, True)
        self.label(210, 209, '场内正视', 4.2, INK, True, 'center')
        self.label(210, 201.6, '两板共面、等高，图案朝向场内', 3.45, MUTED, align='center')
        self.label(210, 194, f'7 个实心圆   /   直径 {2 * R:g}', 3.45, MUTED, align='center')
        for x in (midL, midR):
            self.line(x, y0 - 1, x, 172)
        self.dim(midL, midR, 174, f'板中心距  {PITCH:g}')
        self.label(x0, 178, '01   左板  /  四点', 4., INK, True, limit=50)
        self.label(x1, 178, '02   右板  /  三点', 4., INK, True, 'right', 50)

    def coordinates(self, pair):
        self.block(15, 137, 390, 25, PAPER)
        self.label(20, 153, '圆心坐标', 4.2, INK, True)
        self.label(20, 143, '各板中心为原点，向右为 +X，向上为 +Y', 3.45, MUTED, limit=81)
        for i, (dx, dy) in enumerate(pair[0] + pair[1]):
            x = 116 + i * 44 + (8 if i >= 4 else 0)
            self.label(x, 153, 'L' + str(i + 1) if i < 4 else 'R' + str(i - 3),
                       3.65, ACCENT, True, 'center')
            self.label(x, 143, f'({dx:+g}, {dy:+g})', 3.6, INK, True, 'center', 39)
        self.line(274, 141, 274, 158)

    def elevation(self, pair, h):
        self.label(15, 124, '安装标高', 4.7, INK, True)
        self.label(195, 124, '平台面为零点   /   1:25', 3.5, MUTED, align='right')
        self.line(15, 120, 195, 120)
        base, left = 41., 21.
        rail, middle = base + 1100 / 25, base + h / 25
        bottom, top = middle - HEIGHT / 50, middle + HEIGHT / 50
        center = left + 3400 / 50
        for sign, dots in zip((-1, 1), pair):
            x = center + sign * PITCH / 50
            self.block(x - 1.2, base, 2.4, bottom - base, RULE)
            self.block(x - 7, base, 14, 1.1, MUTED)
            pdfPanel(self.c, dots, x - WIDTH / 50, bottom, .04, True)
        self.block(left, base - 1.8, 136, 1.8, INK)
        self.c.setDash(2, 1)
        self.line(left, rail, left + 136, rail, MUTED)
        self.c.setDash()
        self.label(center, rail - 6, '护栏顶  1100', 3.45, MUTED, align='center')
        self.label(center, base + 3, '传感器放置平台', 3.45, MUTED, align='center')
        for y, label in ((top, f'板顶  {h + HEIGHT / 2:g}'), (middle, f'板心  {h:g}'),
                         (bottom, f'板底  {h - HEIGHT / 2:g}'), (base, '平台  0')):
            self.line(left + 137, y, 166, y, ACCENT)
            self.label(168, y - 1.35, label, 3.4, ACCENT, True, limit=27)
        self.line(left, base - 3, left, base - 13)
        self.line(left + 136, base - 3, left + 136, base - 13)
        self.dim(left, left + 136, base - 11, '平台宽  3400')
        self.label(15, 108, f'图示居中安装，两侧各余 {(3400 - SPAN) / 2:g}，板底高于护栏 {h - HEIGHT / 2 - 1100:g}。'
                   '支架仅示意。', 3.6, MUTED, limit=180)

    def notes(self):
        self.label(210, 124, '制作与安装复核', 4.7, INK, True)
        self.label(405, 124, '设计值，装机后实测标定', 3.5, ACCENT, True, 'right')
        self.line(210, 120, 405, 120)
        rows = [
            ('输出', '第 1、2 页按实际尺寸（100%）印制，关闭“适合纸张”、镜像与自动缩放。',
             '从场内看，左四点、右三点，勿倒置。印后复测板宽、圆径和圆心坐标。'),
            ('表面', '灰白不透光哑光膜配纯黑实心圆，实测光泽度不超过 30 Gs。',
             '不用反光膜、白色泡沫板和发光件，不仿官方图案。四角倒圆，边缘去毛刺。'),
            ('固定', '贴于己方雷达传感器支架防护板，勿贴官方设施。避开镜头与线缆。',
             '在远离楼梯的一端为官方发射源预留安装空间，现场确认发射面无遮挡。'),
            ('包络', '传感器端含支架、板和紧固件均须落在 3400 × 1160 平台内，总高不超过 1500。',
             '实测两板中心、朝向、间距及共面度。按己方实测值标定，禁用仿真坐标。'),
        ]
        for i, (name, a, b) in enumerate(rows):
            y = 110 - i * 23
            self.label(210, y, name, 3.95, ACCENT, True)
            self.label(230, y, a, 3.65, INK, limit=175)
            self.label(230, y - 7, b, 3.65, INK, limit=175)
            if i < len(rows) - 1:
                self.line(230, y - 14, 405, y - 14)

    def draw(self, pair, h):
        self.block(15, 266, 2, 17, ACCENT)
        self.label(22, 276, '己方雷达架双板定位标识', 7.2, INK, True)
        self.label(22, 266, 'RMUC 2027     /     前视单目定位     /     双板装配图', 3.8, MUTED)
        self.label(405, 276, DESIGN, 5.2, ACCENT, True, 'right')
        self.label(405, 266, 'A3     /     主视图 1:10     /     单位 mm     /     03', 3.8, MUTED, align='right')
        self.line(15, 260, 405, 260, INK, .45)
        self.front(pair)
        self.coordinates(pair)
        self.elevation(pair, h)
        self.notes()
        self.line(15, 21, 405, 21, INK, .4)
        self.label(15, 12, 'RMUC 2027  V1.0.0     制作规范 S25、S29、S30、S32、S34、S36、S37、S98、'
                   'S101、S103、S104     /     比赛规则 4.2.5  图 4-18、4-19', 3.25, MUTED, limit=310)
        self.label(405, 12, '安装参考图，勿作印刷面', 3.45, ACCENT, True, 'right')


def verifyAndPreview(path, pair):
    with fitz.open(path) as doc:
        if len(doc) != 3:
            raise ValueError('unexpected sheet count')
        for i, (w, h) in enumerate([(WIDTH, HEIGHT), (WIDTH, HEIGHT), (420, 297)]):
            page = doc[i]
            if not np.allclose([page.rect.width / mm, page.rect.height / mm], [w, h], atol=.001, rtol=0):
                raise ValueError('sheet size mismatch')
            if i == 2:
                page.get_pixmap(matrix=fitz.Matrix(1.6, 1.6)).save(path.with_suffix('.png'))
                continue
            marks = page.get_drawings()
            if page.get_text().strip() or page.get_images() or len(marks) != len(pair[i]) + 1:
                raise ValueError('unexpected print layer')
            for mark, (x, y) in zip(marks[1:], pair[i]):
                actual = np.array(mark['rect']) / mm
                u, v = WIDTH / 2 + x, HEIGHT / 2 - y
                expected = [u - R, v - R, u + R, v + R]
                if not np.allclose(actual, expected, atol=.001, rtol=0) or any(mark['fill']):
                    raise ValueError('printed dot mismatch')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path, help='新的输出目录')
    parser.add_argument('--fonts', type=Path, default=Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts')
    args = parser.parse_args()
    for name, file in [('YH', 'msyh.ttc'), ('YH-B', 'msyhbd.ttc')]:
        pdfmetrics.registerFont(TTFont(name, str(args.fonts / file), subfontIndex=0))
    pair = [panelDots(center) for center in PANELS]
    if [len(dots) for dots in pair] != [4, 3]:
        raise ValueError('this sheet requires four left and three right dots')
    h = printHeight()
    args.out.mkdir(parents=True, exist_ok=False)
    path = args.out / f'{DESIGN}.pdf'
    c = Canvas(str(path), pagesize=(WIDTH * mm, HEIGHT * mm), invariant=1, pageCompression=1)
    c.setTitle(DESIGN)
    c.setAuthor('Boom Birds')
    c.setViewerPreference('PrintScaling', 'None')
    for side, dots in zip(('left', 'right'), pair):
        svgPanel(args.out / f'{DESIGN}-{side}.svg', dots)
        c.scale(mm, mm)
        pdfPanel(c, dots)
        c.showPage()
    c.setPageSize((420 * mm, 297 * mm))
    c.scale(mm, mm)
    Installation(c).draw(pair, h)
    c.showPage()
    c.save()
    verifyAndPreview(path, pair)
    print(path)


if __name__ == '__main__':
    main()
