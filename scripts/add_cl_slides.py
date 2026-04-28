"""
Add 3 new CL-analysis slides to the PPTX and fix the Damping Interpretation slide.
New slides added:
  - After slide 8 (Root Locus): rl_cl_annotated.png
  - After slide 9 (Bode Analysis): bode_cl_mag_phase.png
  - After CL Bode slide:         bode_resonance_annotated.png
Fixed:
  - Damping Interpretation slide: replace debug text with accurate values
"""
from pathlib import Path
from pptx import Presentation
from pptx.util import Pt, Emu
from pptx.enum.text import PP_ALIGN
from pptx.dml.color import RGBColor

BASE   = Path(__file__).parent.parent
PLOTS  = BASE / "outputs" / "plots"
PRES   = BASE / "presentation"
PPTX_IN  = PRES / "TEVEL_Drone_Control_Presentation_UPDATED.pptx"
PPTX_OUT = PRES / "TEVEL_Drone_Control_Presentation_FINAL_v2.pptx"


def add_slide_blank(prs, ref_slide_idx):
    """Add a blank slide using the same layout as ref_slide_idx, clear all shapes."""
    layout = prs.slides[ref_slide_idx].slide_layout
    new_slide = prs.slides.add_slide(layout)
    sp_tree = new_slide.shapes._spTree
    for sp in list(sp_tree):
        sp_tree.remove(sp)
    return new_slide


def move_slide(prs, old_index, new_index):
    """Move a slide from old_index to new_index in the presentation."""
    lst = prs.slides._sldIdLst
    items = list(lst)
    elem = items[old_index]
    lst.remove(elem)
    lst.insert(new_index, elem)


def add_title(slide, text, font_size=26):
    txBox = slide.shapes.add_textbox(Emu(457200), Emu(274638), Emu(11277295), Emu(914400))
    tf = txBox.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.LEFT
    run = p.add_run()
    run.text = text
    run.font.bold = True
    run.font.size = Pt(font_size)
    run.font.color.rgb = RGBColor(0x1F, 0x39, 0x64)
    return txBox


def add_subtitle(slide, text, font_size=13):
    txBox = slide.shapes.add_textbox(Emu(457200), Emu(1005840), Emu(11277295), Emu(640080))
    tf = txBox.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    run = p.add_run()
    run.text = text
    run.font.size = Pt(font_size)
    run.font.color.rgb = RGBColor(0x40, 0x40, 0x40)
    return txBox


def add_image_full(slide, img_path):
    """Add image filling the lower ~72% of the slide."""
    slide.shapes.add_picture(
        str(img_path),
        Emu(457200), Emu(1737600),
        Emu(11277295), Emu(4937400),
    )


prs = Presentation(str(PPTX_IN))

# ── Slide A: Combined Root Locus annotated ─────────────────────────────────
sl_a = add_slide_blank(prs, 7)
add_title(sl_a, "Root Locus: Inner & Outer Loops — CL Poles Annotated")
add_subtitle(sl_a,
    "Inner: real poles at s=\u22125, \u221220 (\u03b6=1.25, overdamped)  |  "
    "Outer: complex poles at \u22126.14 \u00b1 j7.39 (\u03b6=0.64)  |  "
    "\u03b6 contours and \u03c9n circles confirm design point sits on locus")
add_image_full(sl_a, PLOTS / "rl_cl_annotated.png")

# ── Slide B: CL Bode — magnitude & phase ───────────────────────────────────
sl_b = add_slide_blank(prs, 7)
add_title(sl_b, "Closed-Loop Bode: Magnitude & Phase (Inner & Outer)")
add_subtitle(sl_b,
    "Purpose: performance analysis — not stability  |  "
    "Inner CL: flat magnitude (\u03b6=1.25, no resonance)  |  "
    "Outer CL: Mr=1.017 (0.14 dB), BW=4.7 rad/s  |  "
    "Phase crosses \u221290\u00b0 exactly at \u03c9n (2nd-order property)")
add_image_full(sl_b, PLOTS / "bode_cl_mag_phase.png")

# ── Slide C: Resonance peak annotated ──────────────────────────────────────
sl_c = add_slide_blank(prs, 7)
add_title(sl_c, "Resonance Peak Analysis — Mr = 1.016 (0.14 dB)")
add_subtitle(sl_c,
    "Green dot: \u03c9r=4.08 rad/s, Mr=1.016 (outer loop, \u03b6=0.64)  |  "
    "Purple dashed: dangerous reference \u03b6=0.2 \u2192 Mr=2.55 (8.1 dB)  |  "
    "Inner (\u03b6=1.25): flat \u2014 no resonance frequency exists")
add_image_full(sl_c, PLOTS / "bode_resonance_annotated.png")

# slides added at end as indices 17, 18, 19 (original was 0-16)
# Original:  7=Root Locus Analysis, 8=Bode Analysis, 9=Motor-Lag
# Target order:
#   7  Root Locus Analysis (original)
#   8  A: rl_cl_annotated      ← right after RL
#   9  Bode Analysis (original, OL)
#  10  B: bode_cl_mag_phase    ← right after OL Bode
#  11  C: bode_resonance       ← right after CL Bode
#  12  Motor-Lag (shifts down)
move_slide(prs, 17, 8)   # A → index 8 (after RL Analysis at 7)
move_slide(prs, 18, 10)  # B → index 10 (after OL Bode now at 9)
move_slide(prs, 19, 11)  # C → index 11 (right after B)

# ── Fix Damping Interpretation slide ───────────────────────────────────────
for i, sl in enumerate(prs.slides):
    titles = [sh.text_frame.text for sh in sl.shapes if sh.has_text_frame]
    if any("Damping Interpretation" in t for t in titles):
        damp_idx = i
        break

damp_sl = prs.slides[damp_idx]
for sh in damp_sl.shapes:
    if sh.has_text_frame and "Outer CL dominant" in sh.text_frame.text:
        tf = sh.text_frame
        tf.clear()
        lines = [
            "Inner loop:   \u03b6 = 1.25  (poles at \u22125, \u221220)  \u2192  overdamped, zero overshoot",
            "Outer loop:   \u03b6 = 0.64  (poles at \u22126.14 \u00b1 j7.39)  \u2192  7.3% OS on \u03b8_ref",
            "",
            "Key: inner absorbs outer OS \u2192 actual tip overshoot \u2248 2\u20133%  (budget: 4.5%)",
            "",
            "Mr (outer):  1.016  (0.14 dB) \u2014 negligible resonance peak",
            "\u03c9r:              4.08 rad/s",
            "Bandwidth:   4.7 rad/s",
        ]
        for j, line in enumerate(lines):
            p = tf.paragraphs[0] if j == 0 else tf.add_paragraph()
            run = p.add_run()
            run.text = line
            run.font.size = Pt(13)
        break

print(f"Damping slide fixed at index {damp_idx}")

# ── Save ────────────────────────────────────────────────────────────────────
prs.save(str(PPTX_OUT))
print(f"Saved: {PPTX_OUT}")

# Print final slide order
print("\nFinal slide order:")
for i, sl in enumerate(prs.slides):
    for sh in sl.shapes:
        if sh.has_text_frame and sh.text_frame.text.strip():
            print(f"  {i+1:2d}. {sh.text_frame.text.strip()[:70]}")
            break
