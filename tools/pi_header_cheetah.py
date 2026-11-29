# Generates docs/pi_header_cheetah.svg: python3 tools/pi_header_cheetah.py > docs/pi_header_cheetah.svg
# The Raspberry Pi header P1 ("PI PWR") of the FYSETC Cheetah V3.0 and the MMU2S/MMU3 wiring.
# Source: FYSETC Cheetah_V3.0 repository, Hardware/CHEETAH V3.0_SCH.pdf (sheet 5, Others.SchDoc,
# P1 Header 5X2) and Hardware/CHEETAH V3.0 Position.pdf (square pad = pin 1).
W, H = 1600, 940
out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       'font-family="Inter, \'Segoe UI\', Helvetica, Arial, sans-serif">']
C = dict(bg='#0d1117', panel='#161b22', line='#30363d', text='#e6edf3', dim='#8b949e', faint='#484f58',
         v5='#f85149', gnd='#8b949e', tx='#39c5cf', rx='#d29922', nc='#30363d', pcb='#0f1a14', silk='#c9d1d9')


def text(x, y, s, size=16, fill=C['text'], weight=400, anchor='start', extra=''):
    s = s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" font-weight="{weight}" '
               f'text-anchor="{anchor}" {extra}>{s}</text>')


def rect(x, y, w, h, fill='none', stroke='none', sw=1, r=0, extra=''):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" '
               f'stroke-width="{sw}" {extra}/>')


def line(pts, color, sw=4):
    d = ' '.join(f'{x},{y}' for x, y in pts)
    out.append(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="{sw}" '
               'stroke-linejoin="round" stroke-linecap="round"/>')


rect(0, 0, W, H, C['bg'])
text(56, 70, 'Cheetah V3.0: Raspberry Pi header (P1, "PI PWR") for the MMU', 32, weight=700)
text(56, 104, 'Seen from above, the board turned as in the wiring guide: motor connectors at the top, '
     'FAN0 … T2 at the bottom.', 16, C['dim'])
out.append(f'<line x1="56" y1="128" x2="{W - 56}" y2="128" stroke="{C["line"]}"/>')

# --- board section -------------------------------------------------------------------------
bx, by, bw, bh = 56, 160, 900, 720
rect(bx, by, bw, bh, C['pcb'], C['line'], 1.5, 14)
text(bx + bw / 2, by + 34, '▲  toward the motor connectors (X  Y  Z  Z  E)', 15, C['dim'], anchor='middle')
text(bx + bw / 2, by + bh - 20, '▼  toward FAN0 … T2 and the power terminals', 15, C['dim'], anchor='middle')

# header geometry
pitch = 92
x0, y_even, y_odd = 250, 330, 422
pins = {}
for i in range(5):
    pins[2 * i + 2] = (x0 + i * pitch, y_even)   # top row: 2 4 6 8 10
    pins[2 * i + 1] = (x0 + i * pitch, y_odd)    # bottom row: 1 3 5 7 9
func = {1: ('DC5V', C['v5']), 3: ('DC5V', C['v5']), 5: ('GND', C['gnd']), 7: ('TXD', C['tx']),
        9: ('RXD', C['rx']), 10: ('GND', C['gnd']), 2: ('', C['nc']), 4: ('', C['nc']),
        6: ('', C['nc']), 8: ('', C['nc'])}

# silkscreen landmarks
text(x0 + 2 * pitch, y_even - 92, 'PI PWR', 34, C['silk'], 700, 'middle', 'letter-spacing="2"')
rect(x0 - 175, y_even - 120, 120, 44, 'none', C['faint'], 1.5, 6)
text(x0 - 115, y_even - 92, 'DC5V | USB5V', 13, C['dim'], anchor='middle')
text(x0 - 115, y_even - 60, 'jumper', 13, C['faint'], anchor='middle')
rect(x0 + 4 * pitch + 120, y_even - 20, 54, 54, '#21262d', C['faint'], 1.5, 8)
text(x0 + 4 * pitch + 147, y_even + 60, 'RST', 18, C['silk'], 700, 'middle')
text(x0 + 4 * pitch + 70, y_odd + 8, 'R34', 13, C['dim'])
text(x0 + 4 * pitch + 70, y_odd + 28, 'R41', 13, C['dim'])

# header body
rect(x0 - 46, y_even - 46, 4 * pitch + 92, (y_odd - y_even) + 92, '#11161d', C['faint'], 2, 10)
for n, (x, y) in pins.items():
    lab, col = func[n]
    if n == 1:
        rect(x - 26, y - 26, 52, 52, col, '#ffffff', 2.5, 6)
    else:
        out.append(f'<circle cx="{x}" cy="{y}" r="26" fill="{col if lab else "#1c2128"}" '
                   f'stroke="{"#ffffff" if lab else C["faint"]}" stroke-width="{2 if lab else 1.5}"/>')
    text(x, y + 6, str(n), 18, '#0d1117' if lab else C['faint'], 700, 'middle')
    if y == y_even:
        text(x, y - 58, lab or 'n.c.', 13 if lab else 12, col if lab else C['faint'], 700 if lab else 400, 'middle')
    else:  # bottom row: name to the right of the wire that leaves the pin
        text(x + 9, y + 66, lab, 13, col, 700)
text(x0 - 64, y_odd + 6, 'pin 1 ▸', 14, C['silk'], 700, 'end')

# wires to the MMU cable
wx = 760
wires = [(9, 520, 'MMU RX · white', C['rx'], 'board TX (PA9)'),
         (7, 580, 'MMU TX · black', C['tx'], 'board RX (PA10)'),
         (1, 640, '+5 V · blue', C['v5'], 'logic supply')]
for n, wy, name, col, note in wires:
    x, y = pins[n]
    line([(x, y + 26), (x, wy), (wx, wy)], col, 5)
    rect(wx, wy - 19, 170, 38, col, 'none', 0, 8)
    text(wx + 85, wy + 6, name, 15, '#0d1117', 700, 'middle')
    text(wx - 12, wy - 9, note, 12, C['dim'], anchor='end')
rect(wx, 700 - 19, 170, 38, 'none', C['faint'], 1.5, 8, 'stroke-dasharray="6 5"')
text(wx + 85, 706, 'RESET · brown', 15, C['dim'], 700, 'middle')
text(wx - 12, 691, 'not used: insulate', 12, C['dim'], anchor='end')
text(wx + 85, 752, 'Prusa MMU signal cable', 14, C['dim'], anchor='middle')
text(wx + 85, 772, '(4 wires, no GND)', 12, C['faint'], anchor='middle')

# --- right panel: table and notes -------------------------------------------------------------
px, pw = 990, W - 56 - 990
rect(px, 160, pw, 720, C['panel'], C['line'], 1, 14)
text(px + 28, 204, 'MMU2S / MMU3 WIRING', 15, C['tx'], 700, extra='letter-spacing="2"')
rows = [('Pin 9', 'RXD', 'PA9, board TX', '→ MMU RX', C['rx']),
        ('Pin 7', 'TXD', 'PA10, board RX', '← MMU TX', C['tx']),
        ('Pin 1 or 3', 'DC5V', 'board 5 V supply', '→ MMU +5 V', C['v5']),
        ('—', 'RESET', 'MMU reset wire', 'not connected', C['gnd'])]
y = 250
for pin, silk, mcu, mmu, col in rows:
    out.append(f'<circle cx="{px + 36}" cy="{y - 6}" r="7" fill="{col}"/>')
    text(px + 54, y, pin, 17, weight=700)
    text(px + 190, y, silk, 15, col, 700)
    text(px + 262, y, mmu, 17, weight=700)
    text(px + 54, y + 22, mcu, 13, C['dim'])
    y += 62
notes = [
    ('Careful with TXD / RXD', C['rx'],
     ['The schematic names these two pins for a Raspberry Pi.', 'Pin 7 "TXD" is the board\'s input:',
      'it takes the MMU\'s TX. Go by the pin numbers.']),
    ('5 V and ground', C['v5'],
     ['The MMU board has no regulator: its logic runs only', 'from the 5 V wire. The signal cable has no GND:',
      'ground comes with the 24 V from the same PSU.']),
    ('No divider, reset wire unused', C['dim'],
     ['PA10 is 5 V tolerant. The firmware resets the MMU', 'over its protocol: insulate the reset wire',
      '(no free pin on the Cheetah).']),
    ('Switch it on', C['tx'],
     ['LCD: Settings > MMU > On. 115200 Bd.', 'Under development: not tested on a printer yet.']),
]
y += 6
for title, col, lines_ in notes:
    text(px + 28, y, title, 16, col, 700)
    y += 24
    for l in lines_:
        text(px + 28, y, l, 14, C['silk'])
        y += 21
    y += 12
text(56, 912, 'Sources: FYSETC Cheetah_V3.0 schematic (sheet 5, P1) and placement drawing; Prusa MM-control rev.03 netlist (P1).', 12, C['faint'])
out.append('</svg>')
print('\n'.join(out))
