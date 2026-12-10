"""Regenerate four illustrative SVGs; standard library only, no experiment data.

Run from any directory: python3 path/to/Record/examples/generate_figures.py
All geometric paths and profiles below are illustrative. The ellipse examples
are analytic images of the unit disk under normalized diagonal linear maps.
"""
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIRST = 'Frist comparision_TOTG and TCP speed retiming'
SECOND = 'Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin'
THIRD = 'Third Multi-start IK + Singularity-aware Trajectory Selection'
INK, MUTED = '#142d40', '#526776'
BLUE, TEAL, ORANGE = '#2364a0', '#087f8c', '#c56a19'


class SVG:
    def __init__(self, width, height, title, description):
        self.parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" role="img" aria-labelledby="title desc">',
            f'<title id="title">{escape(title)}</title>',
            f'<desc id="desc">{escape(description)}</desc>',
            '<defs><marker id="arrow" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto-start-reverse"><path d="M0,0 L8,4 L0,8 Z" fill="#526776"/></marker></defs>',
            f'<rect width="{width}" height="{height}" fill="white"/>',
            '<g font-family="DejaVu Sans, Arial, sans-serif">',
        ]

    def text(self, x, y, value, size=18, color=INK, weight='normal', anchor='start'):
        self.parts.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" font-weight="{weight}" text-anchor="{anchor}">{escape(value)}</text>')

    def lines(self, x, y, values, size=18, color=MUTED, step=28):
        for i, value in enumerate(values):
            self.text(x, y + i * step, value, size, color)

    def rect(self, x, y, w, h, fill='#f5f8fb', stroke='#cbd7df', radius=14):
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')

    def path(self, d, color=MUTED, width=2, arrow=False, dashed=False):
        attrs = ' marker-end="url(#arrow)"' if arrow else ''
        attrs += ' stroke-dasharray="7 5"' if dashed else ''
        self.parts.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linecap="round" stroke-linejoin="round"{attrs}/>')

    def circle(self, x, y, r=5, color=BLUE):
        self.parts.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}"/>')

    def save(self, path):
        target = ROOT / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text('\n'.join(self.parts + ['</g>', '</svg>']) + '\n', encoding='utf-8')


def evidence_pipeline():
    s = SVG(1240, 500, 'Reference, planned diagnostics and measured evidence',
            'Cartesian poses feed planning and retiming. The final process path is scored into a planned summary. Separate execution feedback and logging provide measured time series. The two evidence streams must be identified separately.')
    s.text(30, 42, 'One reference, two evidence streams', 28, weight='bold')
    s.text(30, 72, 'Planned summary metrics and execution feedback answer different questions.', 18, MUTED)
    panels = [(30, 110, 250, 120), (355, 110, 340, 120), (845, 110, 365, 120),
              (355, 290, 340, 110), (845, 290, 365, 110)]
    for panel in panels:
        s.rect(*panel)
    s.text(50, 146, 'Cartesian reference', 21, BLUE, 'bold')
    s.lines(50, 177, ['Position + orientation', 'Frame + TCP definition'])
    s.text(375, 146, 'Plan + retime', 21, BLUE, 'bold')
    s.lines(375, 177, ['Model, scene, joint limits', 'Final timed process path'])
    s.text(865, 146, 'Planned diagnostics', 21, TEAL, 'bold')
    s.lines(865, 177, ['scoreProcess() → cost CSV', 'Summary row; planned states'])
    s.text(375, 326, 'Simulation execution', 21, BLUE, 'bold')
    s.lines(375, 358, ['Controller follows trajectory', 'Actual feedback can differ'])
    s.text(865, 326, 'Measured evidence', 21, TEAL, 'bold')
    s.lines(865, 358, ['Joint / TCP feedback + logger', 'Time series + execution log'])
    for d in ['M280,170 H355', 'M695,170 H845', 'M525,230 V290', 'M695,345 H845']:
        s.path(d, arrow=True)
    s.text(770, 152, 'score', 16, MUTED, anchor='middle')
    s.text(770, 327, 'record', 16, MUTED, anchor='middle')
    s.rect(30, 430, 1180, 46, '#edf7f6', '#bddbd8', 8)
    s.text(620, 459, 'Compare the same working region · save run IDs, code revision, parameters and failed trials', 18, TEAL, anchor='middle')
    s.save('figures/experiment_pipeline.svg')


def retiming():
    s = SVG(1200, 550, 'Geometry does not determine time',
            'Five equally spaced illustrative cruise poses are the common geometric input. TOTG assigns timing under joint limits; nominal TCP cruise timing spaces these poses by 0.5 seconds for a 5 millimeter step at 10 millimeters per second. Ramps and corners require additional checks.')
    s.text(30, 42, 'Same geometry, different timing objectives', 28, weight='bold')
    s.text(30, 73, 'Illustrative cruise samples; no measured speed trace is drawn.', 18, MUTED)
    s.rect(30, 105, 1140, 105)
    s.text(50, 140, 'Geometric reference', 21, BLUE, 'bold')
    s.text(50, 172, '5 mm between samples', 18, MUTED)
    s.path('M430,151 H1080', BLUE, 3, arrow=True)
    for i, x in enumerate([430, 590, 750, 910, 1070]):
        s.circle(x, 151, 6)
        s.text(x, 190, f'p{i}', 18, anchor='middle')
    s.text(50, 269, 'A · TOTG', 22, BLUE, 'bold')
    s.lines(50, 301, ['Joint velocity / acceleration limits', 'Schematic timing; no time values'])
    s.path('M410,297 H1110', arrow=True)
    for i, x in enumerate([430, 535, 735, 960, 1070]):
        s.path(f'M{x},283 V311', BLUE, 3)
        s.text(x, 270, f'p{i}', 17, BLUE, anchor='middle')
    s.text(1117, 322, 't', 18, MUTED)
    s.text(50, 396, 'B · TCP-speed target', 22, TEAL, 'bold')
    s.lines(50, 428, ['Nominal equal-distance cruise', 'Entry / exit ramps are separate'])
    s.path('M410,423 H1110', arrow=True)
    for i, x in enumerate([430, 590, 750, 910, 1070]):
        s.path(f'M{x},409 V437', TEAL, 3)
        s.text(x, 396, f'p{i}', 17, TEAL, anchor='middle')
        s.text(x, 466, f'{i * 0.5:g} s', 17, MUTED, anchor='middle')
    s.text(1117, 448, 't', 18, MUTED)
    s.rect(30, 493, 1140, 38, '#edf7f6', '#bddbd8', 8)
    s.text(600, 518, 'Nominal Δt = 5 mm / (10 mm/s) = 0.5 s · validate geometry, interpolation, ramps and joint limits', 17, TEAL, anchor='middle')
    s.save(f'{FIRST}/figures/retiming_principle.svg')


def candidate_selection():
    s = SVG(1200, 590, 'Multi-start search and whole-path minimum margin',
            'Different first-pose IK solutions generate alternative joint paths. Synthetic margin profiles show that the best initial margin need not give the best minimum over the whole path. Candidate P2 wins the illustrated margin ranking only if approach, path and retiming are feasible.')
    s.text(30, 42, 'Search starting postures; select the full feasible path', 27, weight='bold')
    s.text(30, 72, 'All candidates target the same Cartesian task. The drawings are illustrative.', 18, MUTED)
    s.rect(30, 100, 525, 330)
    s.rect(585, 100, 585, 330)
    s.text(50, 136, 'Alternate joint paths', 22, BLUE, 'bold')
    s.text(605, 136, 'Minimum margin can occur anywhere', 22, BLUE, 'bold')
    s.path('M95,363 H510', arrow=True)
    s.path('M95,363 V170', arrow=True)
    s.text(500, 390, 'qₐ', 18, MUTED)
    s.text(73, 179, 'qᵦ', 18, MUTED)
    curves = [
        ('M135,324 C240,330 225,191 470,205', BLUE, 135, 324, 'P1'),
        ('M175,267 C290,300 315,175 470,170', TEAL, 175, 267, 'P2'),
        ('M215,205 C330,190 370,332 470,304', ORANGE, 215, 205, 'P3'),
    ]
    for d, color, x, y, name in curves:
        s.path(d, color, 4)
        s.circle(x, y, 6, color)
        s.text(x - 12, y - 16, name, 18, color)
    s.text(50, 411, 'Projection only; FK and transitions need validation.', 16, MUTED)
    s.path('M660,362 H1130', arrow=True)
    s.path('M660,362 V158', arrow=True)
    s.text(676, 176, 'Margin (arbitrary scale)', 16, MUTED)
    s.text(965, 393, 'Process progress', 17, MUTED)
    profiles = [
        ('M690,325 L790,235 L900,265 L1000,210 L1105,240', BLUE, 690, 325),
        ('M690,208 L790,218 L900,230 L1000,201 L1105,216', TEAL, 900, 230),
        ('M690,184 L790,202 L900,300 L1000,265 L1105,190', ORANGE, 900, 300),
    ]
    for d, color, x, y in profiles:
        s.path(d, color, 3)
        s.circle(x, y, 5, color)
    s.path('M690,230 H1110', TEAL, 1.5, dashed=True)
    s.text(975, 342, 'P2: largest minimum', 17, TEAL, anchor='middle')
    for i, (name, color) in enumerate([('P1', BLUE), ('P2', TEAL), ('P3', ORANGE)]):
        x = 680 + i * 115
        s.path(f'M{x},411 h25', color, 3)
        s.text(x + 34, 417, name, 17, color)
    boxes = [(30, 235, 'Distinct IK starts'), (300, 270, 'Full path + approach'),
             (605, 275, 'Validate + retime'), (915, 255, 'Rank whole-path M')]
    for x, width, label in boxes:
        s.rect(x, 465, width, 59, '#edf7f6', '#bddbd8', 10)
        s.text(x + width / 2, 501, label, 18, TEAL, 'bold', 'middle')
    for left, right in [(265, 300), (570, 605), (880, 915)]:
        s.path(f'M{left},494 H{right}', arrow=True)
    s.text(600, 563, 'AI-AUTHORED SCHEMATIC · synthetic paths and profiles · include the first process point', 16, MUTED, anchor='middle')
    s.save(f'{SECOND}/figures/candidate_selection.svg')


def conditioning():
    s = SVG(1200, 515, 'Condition number and weakest-direction capability',
            'At a common scale, unit joint-rate disks map through normalized two-dimensional diagonal Jacobians to three ellipses. Singular values (1,0.5), (1,0.05) and (0.1,0.05) yield condition numbers 2,20,2. Equal condition numbers do not imply equal absolute capability.')
    s.text(30, 42, 'Axis ratio and weakest-axis size are different metrics', 26, weight='bold')
    s.text(30, 73, 'Analytic 2D examples · unit input disk · normalized output velocities · common scale', 18, MUTED)
    specs = [
        (30, 'Balanced', 1.0, 0.5, BLUE),
        (420, 'Narrow direction', 1.0, 0.05, ORANGE),
        (810, 'Small but balanced', 0.1, 0.05, TEAL),
    ]
    for x, title, a, b, color in specs:
        s.rect(x, 101, 360, 326)
        cx, cy, scale = x + 180, 255, 130
        s.text(cx, 137, title, 21, color, 'bold', 'middle')
        s.text(cx, 166, f'J = diag({a:g}, {b:g})', 18, MUTED, anchor='middle')
        s.path(f'M{cx-148},{cy} H{cx+148}', '#a6b6c0', 1)
        s.path(f'M{cx},{cy+80} V{cy-80}', '#a6b6c0', 1)
        s.parts.append(f'<ellipse cx="{cx}" cy="{cy}" rx="{a*scale}" ry="{b*scale}" fill="{color}" fill-opacity="0.14" stroke="{color}" stroke-width="3"/>')
        s.text(cx + 143, cy - 10, 'u₁', 15, MUTED)
        s.text(cx + 8, cy - 70, 'u₂', 15, MUTED)
        s.text(cx, 365, f'σmax = {a:g}    σmin = {b:g}', 18, INK, anchor='middle')
        s.text(cx, 399, f'κ = {a/b:g}    1/σmin = {1/b:g}', 20, color, 'bold', 'middle')
    s.rect(30, 448, 1140, 45, '#edf7f6', '#bddbd8', 8)
    s.text(600, 477, 'Same κ can hide smaller absolute capability. Report σmin together with κ.', 19, TEAL, anchor='middle')
    s.save(f'{THIRD}/figures/jacobian_conditioning.svg')


if __name__ == '__main__':
    evidence_pipeline()
    retiming()
    candidate_selection()
    conditioning()
    print('Generated four illustrative SVGs; no experiment data were used.')
