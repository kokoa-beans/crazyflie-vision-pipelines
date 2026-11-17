"""Render the existing 80 mm marker as a single-marker A4 PDF; no hardware."""
from pathlib import Path
import xml.etree.ElementTree as ET

from matplotlib.backends.backend_pdf import FigureCanvasPdf
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle


def main():
    assets = Path(__file__).resolve().parents[1] / 'assets/webcam_marker_v1'
    source = assets / 'aruco_id1_80mm.svg'
    root = ET.parse(source).getroot()
    if (root.get('width'), root.get('height'), root.get('viewBox')) != (
        '100mm', '100mm', '0 0 600 600'
    ):
        raise ValueError('Unexpected source dimensions; review before printing.')
    fig = Figure(figsize=(210 / 25.4, 297 / 25.4), facecolor='white')
    FigureCanvasPdf(fig)

    def text(y_mm, value, size=11, weight='normal'):
        fig.text(20 / 210, y_mm / 297, value, fontsize=size,
                 fontfamily='DejaVu Sans', fontweight=weight)

    text(274, 'ArUco marker - ID 1', 19, 'bold')
    text(263, 'DICT_4X4_50 | black square: 80 x 80 mm')
    text(250, 'Print at 100% / Actual size. Disable Fit to page.')
    text(242, 'Cut along the dotted outline. Keep the full white border inside it.')

    # SVG top-left (0, 0) maps to page (55 mm, 220 mm).
    # The 600-unit SVG is 100 mm wide; its black square spans 480 units = 80 mm.
    for rect in root.findall('{http://www.w3.org/2000/svg}rect'):
        x = float(rect.get('x', '0')) / 6
        y = float(rect.get('y', '0')) / 6
        width = float(rect.attrib['width']) / 6
        height = float(rect.attrib['height']) / 6
        fig.add_artist(Rectangle(
            ((55 + x) / 210, (220 - y - height) / 297),
            width / 210, height / 297, transform=fig.transFigure,
            facecolor=rect.attrib['fill'], edgecolor='none', linewidth=0,
        ))
    # Cut guide lies on the outer white edge, 10 mm from the black square.
    fig.add_artist(Rectangle(
        (55 / 210, 120 / 297), 100 / 210, 100 / 297,
        transform=fig.transFigure, fill=False, edgecolor='0.55',
        linewidth=0.6, linestyle=(0, (1, 3)),
    ))
    text(102, 'Dotted cut outline: 100 x 100 mm. Black square: 80 x 80 mm.')
    text(94, 'Show only one ID 1 marker. Keep flat; do not fold or resize.')
    text(78, 'Printer scaling can change physical size. This file specifies 80 mm.')
    text(70, 'A reprint does not verify airborne mounting or position accuracy.')
    output = assets / 'aruco_id1_80mm_print.pdf'
    # No tight bounding box: preserve exact A4 page and physical dimensions.
    fig.savefig(output, format='pdf', metadata={
        'Title': 'ArUco DICT_4X4_50 ID 1 - 80 mm black square',
        'CreationDate': None, 'ModDate': None,
    })
    print(output)


if __name__ == '__main__':
    main()
