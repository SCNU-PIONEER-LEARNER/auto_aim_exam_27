"""渲染 ESKF / IESKF 公式卡片（按列对齐）"""

from PIL import Image, ImageDraw, ImageFont

F_CJK = r"C:\Windows\Fonts\simsun.ttc"
F_SYM = r"C:\Windows\Fonts\seguisym.ttf"
F_MONO = r"C:\Windows\Fonts\consola.ttf"
OUT = r"C:\Users\29793\Documents\deepseek-harness\default-workspace\kf_learn\eskf_card.png"

SIZE = 21
f_cjk = ImageFont.truetype(F_CJK, SIZE)
f_sym = ImageFont.truetype(F_SYM, SIZE)
f_mono = ImageFont.truetype(F_MONO, SIZE)

SYM_CHARS = set("⊕⊖⊖⊗")
CJK_RANGES = [(0x3000, 0x303F), (0x4E00, 0x9FFF), (0xFF00, 0xFFEF)]


def is_cjk(ch):
    o = ord(ch)
    return any(a <= o <= b for a, b in CJK_RANGES)


def font_of(ch):
    if ch in SYM_CHARS:
        return f_sym
    if is_cjk(ch):
        return f_cjk
    return f_mono


def measure(text):
    return sum(font_of(c).getlength(c) for c in text)


def draw_line(d, x, y, text, color=(25, 25, 25)):
    for c in text:
        f = font_of(c)
        d.text((x, y), c, font=f, fill=color)
        x += f.getlength(c)


# (label, col1, col2)
eskf_rows = [
    ("状态", "x_nom = θ（名义）      δx（误差≈0）   ", "x_true = x_nom ⊕ δx"),
    ("预测", "x_nom⁻ = wrap(x_nom + ω·dt)         ", "P⁻ = F P Fᵀ + Q   (F = 1)"),
    ("观测", "z = wrap(x_nom ⊕ δx) + 噪声         ", "H = ∂h/∂δx = 1"),
    ("更新", "r = z ⊖ h(x_nom)                    ", "S = H P⁻ Hᵀ + R"),
    ("", "K = P⁻ Hᵀ S⁻¹                       ", "δx = K r"),
    ("", "P = (I − K H) P⁻                    ", ""),
    ("注入", "x_nom ← x_nom ⊕ δx                  ", "δx ← 0"),
]

ieskf_rows = [
    ("更新", "δx₀ = 0", ""),
    ("", "for i = 0 … N:", ""),
    ("", "    x_i      = x⁻ ⊕ δx_i", ""),
    ("", "    r_i      = z ⊖ h(x_i) + H_i δx_i", ""),
    ("", "    S_i      = H_i P⁻ H_iᵀ + R", ""),
    ("", "    K_i      = P⁻ H_iᵀ S_i⁻¹", ""),
    ("", "    δx_{i+1} = K_i r_i", ""),
    ("", "    if ‖δx_{i+1} − δx_i‖ < ε : break", ""),
    ("注入", "x ← x⁻ ⊕ δx_N                       ", "P ← (I − K_N H_N) P⁻"),
]

LABEL_W = max(measure(r[0]) for r in eskf_rows + ieskf_rows) + 24
C1_W = max(measure(r[1]) for r in eskf_rows + ieskf_rows) + 24

PAD = 32
LINE_H = 36
GAP = 30

width = PAD * 2 + LABEL_W + C1_W + max(measure(r[2]) for r in eskf_rows + ieskf_rows) + 20
height = PAD * 2 + 42 + len(eskf_rows) * LINE_H + GAP + 42 + len(ieskf_rows) * LINE_H + 46

img = Image.new("RGB", (int(width), int(height)), "white")
d = ImageDraw.Draw(img)

y = PAD
draw_line(d, PAD, y, "ESKF（误差状态卡尔曼滤波）", color=(10, 10, 10))
y += 42
for label, c1, c2 in eskf_rows:
    if label:
        draw_line(d, PAD, y, label, color=(90, 90, 90))
    draw_line(d, PAD + LABEL_W, y, c1)
    if c2:
        draw_line(d, PAD + LABEL_W + C1_W, y, c2)
    y += LINE_H

y += GAP
draw_line(d, PAD, y, "IESKF（迭代误差状态卡尔曼滤波）", color=(10, 10, 10))
y += 42
for label, c1, c2 in ieskf_rows:
    if label:
        draw_line(d, PAD, y, label, color=(90, 90, 90))
    draw_line(d, PAD + LABEL_W, y, c1)
    if c2:
        draw_line(d, PAD + LABEL_W + C1_W, y, c2)
    y += LINE_H

y += 10
draw_line(d, PAD, y, "注：⊕ = boxplus（流形加法），⊖ = boxminus（流形减法）；δx 每次注入后归零", color=(110, 110, 110))

img.save(OUT)
print(OUT, img.size)

