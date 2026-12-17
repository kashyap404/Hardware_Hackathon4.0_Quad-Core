import sys, json, os
from reportlab.lib.pagesizes import A4
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, PageBreak, KeepTogether
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib import colors
from reportlab.lib.units import mm
D = sys.argv[1]; IMG = sys.argv[2]; OUTPDF = sys.argv[3]
ss = getSampleStyleSheet()
H1 = ParagraphStyle('h1', parent=ss['Heading1'], fontSize=17, spaceAfter=6)
H2 = ParagraphStyle('h2', parent=ss['Heading2'], fontSize=12.5, spaceBefore=8, spaceAfter=4)
B = ParagraphStyle('b', parent=ss['BodyText'], fontSize=10, leading=13.5)
S = ParagraphStyle('s', parent=B, fontSize=9, leading=12, textColor=colors.HexColor('#444444'))
TC = ParagraphStyle('tc', parent=ss['BodyText'], fontSize=8.6, leading=10.5)
TH = ParagraphStyle('th', parent=TC, fontName='Helvetica-Bold')
def tbl(rows, widths):
    rows = [[Paragraph(str(c), TH if i == 0 else TC) for c in r] for i, r in enumerate(rows)]
    t = Table(rows, colWidths=widths, repeatRows=1)
    t.setStyle(TableStyle([('FONT', (0, 0), (-1, 0), 'Helvetica-Bold', 9), ('FONT', (0, 1), (-1, -1), 'Helvetica', 9),
                           ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#e8ecf2')), ('GRID', (0, 0), (-1, -1), 0.4, colors.HexColor('#b8c0cc')),
                           ('VALIGN', (0, 0), (-1, -1), 'TOP'), ('TOPPADDING', (0, 0), (-1, -1), 3), ('BOTTOMPADDING', (0, 0), (-1, -1), 3)]))
    return t
def P(t, st=B): return Paragraph(t, st)
st = []
st += [P('Zero-Gap 3-Jaw Gripper v11 - Assembly Guide', H1),
       P('MG995 servo turns one laser-cut scroll cam; three spiral slots drive three jaw carriers radially in V-ways. '
         'Aperture 76 mm open to 0 mm closed over 115 deg of servo travel (19 mm of jaw travel per radian). '
         'Every screw is M3, 25 mm or shorter. No heat-set inserts, no nut traps: M3 screws thread straight into 2.8 mm printed pilot holes.'),
       Spacer(1, 4), Image(f'{IMG}/step8_top.png', 68*mm, 68*mm)]
st += [P('Zip contents', H2),
       tbl([['Folder', 'What it is'],
            ['1_LASER_DXF', 'ONE dxf, mm, layer CUT: scroll cam + top/arm plate. Cut once from 3 mm acrylic (289 x 156 mm).'],
            ['2_PRINT_GROUP_A_under_3h', 'PLATE_A = servo deck with pillars + 3 jaw carriers, pre-arranged on a 220 x 220 bed. Single-part STLs too.'],
            ['3_PRINT_GROUP_B', 'PLATE_B = bottom guide plate + 3 claw tips, pre-arranged on a 220 x 220 bed. Single-part STLs too.'],
            ['4_SIM_XML', 'MuJoCo model gripper_v11.xml + meshes (STL, mm) + run_sim.py (python3 run_sim.py --test).'],
            ['_extras', 'CAD source (Python), assembly-pose STLs, check report.']],
           [52*mm, 123*mm]),
       P('1. Parts to make', H2),
       tbl([['Group', 'Part', 'Qty', 'Orientation (already set in the STL)', 'Estimated time'],
            ['A', 'P4 servo deck with pillars', '1', 'plate down, pillars up', 'whole plate A:'],
            ['A', 'P2 jaw carrier', '3', 'stem end down', '~1-1.5 h fast printer'],
            ['', '', '', '', '~3.5 h Ender-class*'],
            ['B', 'P1 bottom guide plate', '1', 'flat face down, legs up', 'whole plate B:'],
            ['B', 'P3 claw tip', '3', 'flat top face down', '~1.7-2 h fast printer'],
            ['', '', '', '', '~6 h Ender-class'],
            ['Laser', 'L1 scroll cam + L2 top/arm plate', '1 + 1', '3 mm acrylic, one sheet', 'minutes']],
           [14*mm, 52*mm, 13*mm, 55*mm, 41*mm]),
       Spacer(1, 3),
       P('Settings for both plates: PETG or PLA+, 0.4 mm nozzle, 0.2 mm layers, 3 walls, 15% gyroid infill (carriers 100%: set a per-object modifier or print them '
         'separately), brim off, <b>no supports</b>. The two big round plates are in different groups, so the two print jobs can run on two printers at once.', S),
       P('*Times are estimates from layer-by-layer slicing of the parts, not from a real slicer; check the number your slicer shows. '
         'On a stock Ender-class printer plate A runs past 3 h: use 0.28 mm layers and 10% infill there.', S)]
st += [KeepTogether([P('2. Hardware', H2),
       tbl([['Item', 'Qty', 'Where'],
            ['M3x25 socket head + M3 hex nut', '6 + 6', 'claw tip to carrier'],
            ['M3x12 socket head', '6', '3x deck to legs, 3x top plate to pillars'],
            ['M3x10 socket head', '2', 'servo tabs to deck'],
            ['M3x6 pan head (comes with horn)', '4', 'cam to horn, from below'],
            ['M3 horn centre screw (comes with servo/horn)', '1', 'horn to servo spline'],
            ['25T aluminium disc horn (dia 20, 4x M3 tapped on dia 14)', '1', 'servo output'],
            ['MG995 servo + its horn centre screw', '1', 'drive'],
            ['70x50 perfboard, G-Sense board, small zip ties', '1, 1, 8', 'electronics on the deck']],
           [88*mm, 18*mm, 69*mm])]),
       Spacer(1, 3), P('ALL screws are M3; longest is M3x25. Total: 6x M3x25, 6x M3x12, 2x M3x10, 4x M3x6 + 6 M3 nuts. Tools: 2.5 mm hex key, Phillips #1, 5.5 mm spanner or pliers, small file / 3 mm drill bit to clean holes.', S)]
st += [PageBreak(), P('3. Before you assemble', H2),
       P('<b>Clean the holes.</b> Run a 3 mm drill bit through the 3.4 mm clearance holes by hand. Do <b>not</b> drill the 2.8 mm pilot holes '
         '(leg tops, pillar tops, servo tab holes): the M3 screw cuts its own thread there. Drive each screw in once, back it out, then assemble.'),
       P('<b>Test-fit the carriers.</b> Each carrier must slide freely along its V-way by gravity when the plate is tilted. If tight, sand the V faces lightly.'),
       P('<b>Zero the servo.</b> Power the MG995 and command the angle you will use as "open" (cam angle 0). Close = open + 115 deg. '
         'Do this <b>before</b> fitting the horn so the horn goes on in the open position.')]
STEPS = [('step1_guide', 'Guide plate', 'Lay P1 flat, legs up. The round pocket in the centre is where the horn screw heads spin; the small centre hole is screwdriver access.'),
         ('step2_carriers', 'Carriers', 'Drop the three P2 carriers into the V-ways, pins up, and push them fully outward (open).'),
         ('step3_tips', 'Claw tips', 'From underneath, push a P3 tip onto each carrier stem until the stem end bottoms in the pocket. '
          'Two M3x25 through tip and stem, nut on the far face. Snug, do not crush.'),
         ('step4_servo_deck', 'Servo into the deck', 'Drop the MG995 into the P4 deck window, shaft down, tabs on the deck. Two M3x10 through the tabs into the deck pilot holes.'),
         ('step5_horn_cam', 'Horn and cam', 'With the servo at the zeroed open angle, press the disc horn onto the spline and fit the horn centre screw. '
          'Hold the cam under the horn and drive 4x M3x6 up through the cam into the horn. The cam now turns only with the servo.'),
         ('step6_drop_in', 'Drop the deck in', 'Lower the deck so each carrier pin enters the outer end of its spiral slot (all three line up only in the open position), '
          'and the three leg tops sit in the round seats under the deck. Three M3x12 down through the deck into the legs.'),
         ('step7_boards', 'Electronics', 'Perfboard and G-Sense board lie flat on the deck, two zip ties each side. Electrode wires pass through the three 5 mm holes near the rim.'),
         ('step8_top', 'Top plate', 'L2 on the three pillar tops, three M3x12 into the pillars. The 40 x 40 mm M3 pattern is your arm mount; the 14 mm hole is for cables. '
          'Servo cable goes up through the 14 mm hole.')]
for i, (f, t, txt) in enumerate(STEPS):
    st.append(KeepTogether([P(f'Step {i+1}: {t}', H2),
                            Table([[Image(f'{IMG}/{f}.png', 62*mm, 62*mm), P(txt)]], colWidths=[66*mm, 109*mm],
                                  style=[('VALIGN', (0, 0), (-1, -1), 'MIDDLE')])]))
st += [PageBreak(), P('4. Function check', H2),
       Table([[Image(f'{IMG}/bottom_open.png', 70*mm, 70*mm), Image(f'{IMG}/bottom_closed.png', 70*mm, 70*mm)]]),
       P('Sweep the servo slowly from open to closed by hand-commanded steps. All three jaws must move together and meet at the centre with no gap. '
         'If one jaw lags, the deck is not fully seated or a carrier is tight in its V-way. '
         'In the MuJoCo model (4_SIM_XML/run_sim.py --test) the gripper closes on a 40 mm, 60 g cylinder at ~17 N per jaw and lifts it 55 mm.'),
       P('Do not command past the closed angle: with the jaws touching, the servo will stall and heat up.', S),
       P('5. Measure these on your parts', H2),
       tbl([['Value', 'Model', 'If yours differs'],
            ['Acrylic sheet thickness', '3.0 mm', 'set SHEET in gen_v11.py, rebuild'],
            ['Horn underside to servo case face', '6.0 mm', 'set HORN_STACK'],
            ['Servo case face to underside of tabs', '10.0 mm', 'set SERVO_TAB_DROP'],
            ['Horn hole circle', 'dia 14 mm', 'set HORN_BOLT_R']],
           [70*mm, 30*mm, 75*mm]),
       Spacer(1, 3), P('Rebuild / checks: _extras/cad_source (build_v11.py, check_v11.py, audit_v11.py). Full check output: _extras/CHECK_REPORT.txt', S)]
doc = SimpleDocTemplate(OUTPDF, pagesize=A4, leftMargin=17*mm, rightMargin=17*mm, topMargin=15*mm, bottomMargin=15*mm,
                        title='Gripper v11 Assembly Guide')
doc.build(st); print('ok')
