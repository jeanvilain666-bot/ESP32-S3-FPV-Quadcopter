"""
Complete Engineering, Assembly & Operations Manual PDF Generator
for the DIY ESP32-S3 3.5" FPV Quadcopter & 6-DoF Digital Twin.

Features:
  - Cover page with Cycles hero render & master specs
  - Chapter 1: Complete 37-part visual BOM catalog (D-01..D-37) with an individual
    3D PBR studio thumbnail embedded for EVERY part
  - Chapter 2: FreeCAD 26.3 Parametric CAD Screenshots, Exploded Assembly & Studio Views
  - Chapter 3: Wiring Pinout, CNC/3D-Printing Fabrication Guide & Assembly Safety
  - Chapter 4: Automated Flight Certification (CERT-1..CERT-6), Telemetry, FFT & UPBGE 0.50 Sim

Output:
  ESP32_S3_FPV_Drone_Complete_Manual.pdf (in repository root)
"""

import os
import matplotlib
from PIL import Image as PILImage

from reportlab.lib import colors
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import inch
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase.pdfmetrics import registerFontFamily
from reportlab.pdfgen import canvas
from reportlab.platypus import (
    BaseDocTemplate, PageTemplate, Frame, NextPageTemplate,
    Paragraph, Spacer, Table, TableStyle, Image, PageBreak,
    KeepTogether, HRFlowable,
)

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMG_DIR = os.path.join(ROOT_DIR, "renders", "images")
FC_IMG_DIR = os.path.join(ROOT_DIR, "hardware", "freecad", "renders")
THUMB_DIR = os.path.join(ROOT_DIR, "hardware", "part_thumbnails")
OUT_PDF = os.path.join(ROOT_DIR, "ESP32_S3_FPV_Drone_Complete_Manual.pdf")

TTF_DIR = os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf")
pdfmetrics.registerFont(TTFont("DV", os.path.join(TTF_DIR, "DejaVuSans.ttf")))
pdfmetrics.registerFont(TTFont("DVB", os.path.join(TTF_DIR, "DejaVuSans-Bold.ttf")))
pdfmetrics.registerFont(TTFont("DVI", os.path.join(TTF_DIR, "DejaVuSans-Oblique.ttf")))
pdfmetrics.registerFont(TTFont("DVBI", os.path.join(TTF_DIR, "DejaVuSans-BoldOblique.ttf")))
pdfmetrics.registerFont(TTFont("DVM", os.path.join(TTF_DIR, "DejaVuSansMono.ttf")))
registerFontFamily("DV", normal="DV", bold="DVB", italic="DVI", boldItalic="DVBI")

C_NAVY = colors.HexColor("#0F172A")
C_BLUE = colors.HexColor("#0369A1")
C_CYAN = colors.HexColor("#0891B2")
C_SLATE = colors.HexColor("#334155")
C_MUTED = colors.HexColor("#64748B")
C_LIGHT = colors.HexColor("#F1F5F9")
C_PALE_RED = colors.HexColor("#FEE2E2")
C_RED = colors.HexColor("#B91C1C")
C_BORDER = colors.HexColor("#CBD5E1")

PAGE_W, PAGE_H = letter
MARGIN = 0.55 * inch
CONTENT_W = PAGE_W - 2 * MARGIN


class NumberedCanvas(canvas.Canvas):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._saved_page_states = []

    def showPage(self):
        self._saved_page_states.append(dict(self.__dict__))
        self._startPage()

    def save(self):
        num_pages = len(self._saved_page_states)
        for state in self._saved_page_states:
            self.__dict__.update(state)
            self._draw_page_chrome(num_pages)
            super().showPage()
        super().save()

    def _draw_page_chrome(self, page_count):
        pnum = self._pageNumber
        if pnum == 1:
            return
        self.saveState()
        self.setStrokeColor(C_BLUE)
        self.setLineWidth(1.0)
        self.line(MARGIN, PAGE_H - 0.44 * inch, PAGE_W - MARGIN, PAGE_H - 0.44 * inch)
        self.setFont("DVB", 7.3)
        self.setFillColor(C_NAVY)
        self.drawString(MARGIN, PAGE_H - 0.36 * inch, "DIY ESP32-S3 3.5\" FPV QUADCOPTER — DIGITAL TWIN")
        self.setFont("DV", 7.2)
        self.setFillColor(C_MUTED)
        self.drawRightString(PAGE_W - MARGIN, PAGE_H - 0.36 * inch, "ENGINEERING, ASSEMBLY & OPERATIONS MANUAL | REV 1.1")

        self.setStrokeColor(C_BORDER)
        self.setLineWidth(0.7)
        self.line(MARGIN, 0.44 * inch, PAGE_W - MARGIN, 0.44 * inch)
        self.setFont("DV", 7.4)
        self.setFillColor(C_MUTED)
        self.drawString(MARGIN, 0.28 * inch, "3.5\" True-X Sub-250g FPV  |  FreeCAD 26.3 + C++17 Zero-Heap Flight Core  |  CERT-1..CERT-6 PASS")
        self.setFont("DVB", 7.6)
        self.setFillColor(C_NAVY)
        self.drawRightString(PAGE_W - MARGIN, 0.28 * inch, f"Page {pnum} of {page_count}")
        self.restoreState()


def draw_cover_bg(canvas_obj, doc):
    canvas_obj.saveState()
    canvas_obj.setFillColor(C_NAVY)
    canvas_obj.rect(0, PAGE_H - 3.35 * inch, PAGE_W, 3.35 * inch, stroke=0, fill=1)
    canvas_obj.setFillColor(C_CYAN)
    canvas_obj.rect(0, PAGE_H - 3.43 * inch, PAGE_W, 0.08 * inch, stroke=0, fill=1)
    canvas_obj.setFillColor(C_LIGHT)
    canvas_obj.rect(0, 0, PAGE_W, 0.80 * inch, stroke=0, fill=1)
    canvas_obj.setStrokeColor(C_BORDER)
    canvas_obj.line(0, 0.80 * inch, PAGE_W, 0.80 * inch)
    canvas_obj.setFont("DV", 8.0)
    canvas_obj.setFillColor(C_SLATE)
    canvas_obj.drawString(MARGIN, 0.46 * inch, "Open-Source Hardware & Firmware  |  FreeCAD 26.3 CAD + ESP32-S3 + 6-DoF Digital Twin + UPBGE 0.50")
    canvas_obj.drawString(MARGIN, 0.26 * inch, "License: MIT (Code/Firmware) & CC BY 4.0 (3D CAD, STEP, STLs, Blender Scenes & Renders)")
    canvas_obj.restoreState()


def build_styles():
    return {
        "CoverKicker": ParagraphStyle("CoverKicker", fontName="DVB", fontSize=10, textColor=colors.HexColor("#38BDF8"), leading=14, spaceAfter=6),
        "CoverTitle": ParagraphStyle("CoverTitle", fontName="DVB", fontSize=22, textColor=colors.white, leading=27, spaceAfter=8),
        "CoverSub": ParagraphStyle("CoverSub", fontName="DV", fontSize=10.0, textColor=colors.HexColor("#CBD5E1"), leading=14.2, spaceAfter=4),
        "ChapterNum": ParagraphStyle("ChapterNum", fontName="DVB", fontSize=9.0, textColor=C_BLUE, leading=11, spaceBefore=2, spaceAfter=2),
        "H1": ParagraphStyle("H1", fontName="DVB", fontSize=15.0, textColor=C_NAVY, leading=19.5, spaceBefore=1, spaceAfter=6),
        "H2": ParagraphStyle("H2", fontName="DVB", fontSize=11.2, textColor=C_BLUE, leading=14.5, spaceBefore=9, spaceAfter=4, keepWithNext=True),
        "Body": ParagraphStyle("Body", fontName="DV", fontSize=8.7, textColor=C_SLATE, leading=12.8, spaceAfter=5, alignment=TA_JUSTIFY),
        "Bullet": ParagraphStyle("Bullet", fontName="DV", fontSize=8.5, textColor=C_SLATE, leading=12.4, leftIndent=14, firstLineIndent=-10, spaceAfter=3),
        "Cell": ParagraphStyle("Cell", fontName="DV", fontSize=7.4, textColor=C_SLATE, leading=10.0),
        "CellBold": ParagraphStyle("CellBold", fontName="DVB", fontSize=7.5, textColor=C_NAVY, leading=10.0),
        "CellMono": ParagraphStyle("CellMono", fontName="DVM", fontSize=7.2, textColor=C_NAVY, leading=9.8),
        "TH": ParagraphStyle("TH", fontName="DVB", fontSize=7.3, textColor=colors.white, leading=9.6),
        "Caption": ParagraphStyle("Caption", fontName="DVI", fontSize=7.6, textColor=C_MUTED, leading=10.2, alignment=TA_CENTER, spaceBefore=3, spaceAfter=5),
        "GridCap": ParagraphStyle("GridCap", fontName="DVB", fontSize=7.4, textColor=C_NAVY, leading=9.8, alignment=TA_CENTER),
        "Warn": ParagraphStyle("Warn", fontName="DV", fontSize=8.4, textColor=C_RED, leading=12.0),
    }


def p(txt, style):
    return Paragraph(txt, style)


def bullet(txt, st):
    return Paragraph(f"&bull;&nbsp;&nbsp;{txt}", st["Bullet"])


def chapter_banner(num, title, st):
    return [
        p(num, st["ChapterNum"]),
        p(title, st["H1"]),
        HRFlowable(width="100%", thickness=1.2, color=C_CYAN, spaceBefore=0, spaceAfter=7),
    ]


def fit_image(img_path, max_w, max_h):
    with PILImage.open(img_path) as im:
        w, h = im.size
    aspect = w / float(h)
    disp_w = min(max_w, max_h * aspect)
    disp_h = disp_w / aspect
    if disp_h > max_h:
        disp_h = max_h
        disp_w = disp_h * aspect
    img = Image(img_path, width=disp_w, height=disp_h)
    img.hAlign = "CENTER"
    return img


def figure_block(img_path, caption, st, max_w=CONTENT_W, max_h=3.1 * inch):
    if not os.path.exists(img_path):
        return Spacer(1, 4)
    return KeepTogether([fit_image(img_path, max_w, max_h), p(caption, st["Caption"])])


def make_table(headers, rows, col_widths, st, mono_cols=None, bold_cols=None):
    mono_cols = mono_cols or set()
    bold_cols = bold_cols or {0}
    data = [[p(h, st["TH"]) for h in headers]]
    for row in rows:
        r_cells = []
        for idx, val in enumerate(row):
            if idx in mono_cols:
                r_cells.append(p(str(val), st["CellMono"]))
            elif idx in bold_cols:
                r_cells.append(p(str(val), st["CellBold"]))
            else:
                r_cells.append(p(str(val), st["Cell"]))
        data.append(r_cells)
    t = Table(data, colWidths=col_widths, repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), C_NAVY),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, C_LIGHT]),
        ("GRID", (0, 0), (-1, -1), 0.4, C_BORDER),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("LEFTPADDING", (0, 0), (-1, -1), 5),
        ("RIGHTPADDING", (0, 0), (-1, -1), 5),
    ]))
    return t


def make_visual_bom_table(rows, st):
    """Part catalog table with an embedded 3D thumbnail image for EVERY part (D-01..D-37)."""
    headers = ["ID", "PART IMAGE", "PART NAME", "QTY", "DIMENSIONS & MATERIAL", "ENGINEERING PURPOSE"]
    # Total width = CONTENT_W = 7.40 in
    col_widths = [0.44 * inch, 0.86 * inch, 1.48 * inch, 0.48 * inch, 1.44 * inch, 2.70 * inch]
    data = [[p(h, st["TH"]) for h in headers]]
    for pid, name, qty, spec, desc in rows:
        thumb_path = os.path.join(THUMB_DIR, f"{pid}.png")
        if os.path.exists(thumb_path):
            thumb_cell = fit_image(thumb_path, 0.78 * inch, 0.58 * inch)
        else:
            thumb_cell = p("N/A", st["Cell"])
        data.append([
            p(pid, st["CellMono"]),
            thumb_cell,
            p(name, st["CellBold"]),
            p(qty, st["Cell"]),
            p(spec, st["Cell"]),
            p(desc, st["Cell"]),
        ])
    t = Table(data, colWidths=col_widths, repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), C_NAVY),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, C_LIGHT]),
        ("GRID", (0, 0), (-1, -1), 0.4, C_BORDER),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("ALIGN", (1, 1), (1, -1), "CENTER"),
        ("TOPPADDING", (0, 0), (-1, -1), 3),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
        ("LEFTPADDING", (0, 0), (-1, -1), 4),
        ("RIGHTPADDING", (0, 0), (-1, -1), 4),
    ]))
    return t


def make_image_grid(items, cols, cell_h, st):
    """Build a crisp bordered multi-panel CAD screenshot grid."""
    cell_w = CONTENT_W / float(cols)
    rows = []
    for i in range(0, len(items), cols):
        chunk = items[i:i + cols]
        img_row = []
        cap_row = []
        for path, cap in chunk:
            if os.path.exists(path):
                img_row.append(fit_image(path, cell_w - 0.14 * inch, cell_h))
            else:
                img_row.append(p("Missing image", st["Cell"]))
            cap_row.append(p(cap, st["GridCap"]))
        while len(img_row) < cols:
            img_row.append(Spacer(1, 1))
            cap_row.append(Spacer(1, 1))
        rows.append(img_row)
        rows.append(cap_row)
    t = Table(rows, colWidths=[cell_w] * cols)
    style_cmds = [
        ("GRID", (0, 0), (-1, -1), 0.4, C_BORDER),
        ("ALIGN", (0, 0), (-1, -1), "CENTER"),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 4),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
        ("LEFTPADDING", (0, 0), (-1, -1), 4),
        ("RIGHTPADDING", (0, 0), (-1, -1), 4),
    ]
    for r_idx in range(1, len(rows), 2):
        style_cmds.append(("BACKGROUND", (0, r_idx), (-1, r_idx), C_LIGHT))
    t.setStyle(TableStyle(style_cmds))
    return t


def build_pdf():
    st = build_styles()
    doc = BaseDocTemplate(
        OUT_PDF, pagesize=letter,
        leftMargin=MARGIN, rightMargin=MARGIN,
        topMargin=0.58 * inch, bottomMargin=0.56 * inch,
        title="DIY ESP32-S3 3.5-inch FPV Quadcopter Complete Engineering Manual",
        author="jeanvilain666-bot",
    )
    frame_cover = Frame(MARGIN, 0.88 * inch, CONTENT_W, PAGE_H - 1.15 * inch, id="cover")
    frame_body = Frame(MARGIN, 0.52 * inch, CONTENT_W, PAGE_H - 1.08 * inch, id="body")
    doc.addPageTemplates([
        PageTemplate(id="Cover", frames=[frame_cover], onPage=draw_cover_bg),
        PageTemplate(id="Body", frames=[frame_body]),
    ])

    story = []

    # ---- COVER PAGE ----
    story.append(Spacer(1, 0.10 * inch))
    story.append(p("OPEN-SOURCE HARDWARE, FIRMWARE &amp; DIGITAL TWIN MANUAL", st["CoverKicker"]))
    story.append(p("DIY ESP32-S3 3.5\" FPV Quadcopter", st["CoverTitle"]))
    story.append(p(
        "Complete Visual Piece-by-Piece Component Catalog (All 37 Parts D-01 to D-37 with 3D Thumbnails), "
        "FreeCAD 26.3 Parametric CAD &amp; Exploded Views, CNC/TPU Fabrication Guide, GPIO Pinout, "
        "Zero-Heap C++17 Flight Core, CERT-1..CERT-6 Verification &amp; UPBGE 0.50 Simulator Operations",
        st["CoverSub"],
    ))
    story.append(Spacer(1, 0.50 * inch))
    story.append(figure_block(
        os.path.join(IMG_DIR, "render_hero_closeup_freecad.png"),
        "<b>Figure 1.1</b> — Path-traced Cycles golden-hour flight render of the FreeCAD 26.3 parametric CAD model "
        "(<font face='DVM'>Drone.FCStd</font>: 165 mm True-X 3K carbon frame, 1404 3800 KV motors, 3.5\" tri-blade props, 4S 850 mAh LiPo).",
        st, max_w=CONTENT_W, max_h=3.45 * inch,
    ))

    spec_rows = [
        ["Airframe / Wheelbase", "3.5\" True-X 3K Carbon Fiber (165 mm diag; 3.6 mm arms, 2.8 mm bottom, 2.0 mm top)", "AUW ~235–248 g (Sub-250g)"],
        ["Parametric CAD", "FreeCAD 26.3 (Drone.FCStd) · STEP AP214 (Drone.step) · A3 Blueprints · 4 STLs · GLB", "37 Visual BOM Part Groups"],
        ["Flight Controller", "ESP32-S3 Dual-Core 240 MHz · 1,000 Hz Zero-Heap C++17 Core · ICM-42688-P / MPU6050", "NVS Flash + 250 Hz .bbl"],
        ["Control & Safety", "128-pt Dynamic FFT Notch (110–380 Hz) · 3-Motor Loss Recovery (77 ms) · CRSF Failsafe", "CERT-1 through CERT-6: 6/6 PASS"],
    ]
    story.append(make_table(["SUBSYSTEM", "SPECIFICATION", "VERIFIED TARGET"], spec_rows, [1.35 * inch, 4.15 * inch, 1.90 * inch], st))
    story.append(NextPageTemplate("Body"))
    story.append(PageBreak())

    # ---- CHAPTER 1: VISUAL PIECE-BY-PIECE COMPONENT CATALOG ----
    story.extend(chapter_banner("CHAPTER 1", "Visual Piece-by-Piece Drone Component Catalog (D-01 – D-37)", st))
    story.append(p(
        "Every single physical piece modeled in the FreeCAD CAD (<font face='DVM'>hardware/freecad/Drone.FCStd</font>) and "
        "Blender/Sketchfab digital twin (<font face='DVM'>hardware/ESP32_S3_FPV_Quadcopter.glb</font>) is itemized below with "
        "its own orthographic 3D studio thumbnail (<font face='DVM'>hardware/part_thumbnails/D-01.png .. D-37.png</font>), "
        "exact dimensions, material, quantity, and engineering role.",
        st["Body"],
    ))

    cat_1 = [
        ("D-01", "Main Bottom Chassis Plate (BottomPlate)", "1", "104×44×2.8 mm · 3K Carbon", "Primary structural backbone anchoring arms, stack grommets, lower camera cage, and rear antenna block."),
        ("D-02", "Lower Center Brace Plate (CenterBracePlate)", "1", "36×30×2.0 mm · 3K Carbon", "Clamps arm roots beneath BottomPlate, doubling center torsional stiffness to keep arm flex out of IMU."),
        ("D-03", "Top Deck Plate (TopPlate)", "1", "96×38×2.0 mm · 3K Carbon", "Upper truss deck (+24.5 mm) supporting the 4S LiPo pack, strap, VTX tab, and protecting FC electronics."),
        ("D-04", "Anti-Slip Battery Grip Pad (BatteryGripPad)", "1", "62×26×1.6 mm · Silicone", "High-friction rubber pad preventing battery ejection during high-G freestyle snap rolls and dives."),
        ("D-05", "Knurled Aluminum Standoffs (Standoff_*)", "6", "Ø4.8×22.5 mm · Red 7075 Al", "Six female-threaded M3 spacers establishing the 24.5 mm electronics bay and sharing crash loads."),
        ("D-06", "Frame Socket-Head Bolts (BoltTop/Bot_*)", "12", "M3 · Stainless / Grade-5 Ti", "Clamps top & bottom plates to the 6 standoffs; assemble with medium blue threadlocker (Loctite 243)."),
        ("D-07", "Tapered Quad-X Motor Arms (Arm_M1..M4)", "4", "R=82.7 mm × 3.6 mm · Carbon", "Diagonal cantilevered beams (±45°/±135°) with flared 20.4 mm motor-guard tips; keeps resonance >180 Hz."),
        ("D-08", "TPU Arm Skid Bumpers (Skid_M1..M4)", "4", "Ø20×8.2 mm · 95A TPU", "Flexible landing feet shielding carbon arm tips from delamination and raising motor screws off tarmac."),
        ("D-09", "Motor-Wire Retention Zip-Ties (ZipTie_*)", "8", "2.6×13.2 mm · Nylon", "Locks the 3 silicone motor leads flat along each arm (42% & 68% span) clear of spinning prop tips."),
    ]
    story.append(p("1.1 Airframe &amp; Structural Chassis (D-01 – D-09)", st["H2"]))
    story.append(make_visual_bom_table(cat_1, st))

    cat_2 = [
        ("D-10", "1404 Motor Base & M2 Bolts (M*_Base/Bolt)", "4+16", "Ø17.6×2.2 mm · 7075 Al/Steel", "Mounts each brushless motor to its carbon arm tip; verify M2 screw length clears stator coils by ≥1 mm."),
        ("D-11", "12-Slot Copper Stator Coils (M*_Coil_0..11)", "48", "Ø3.2×4.6 mm · Copper 3800KV", "Stationary 3-phase electromagnetic windings energized by the ESC for high-torque sub-30 ms corrections."),
        ("D-12", "CNC Slotted Rotor Bell (M*_Bell*/Spoke_*)", "4", "Ø19.4×7.5 mm · Red Al/Steel", "Rotating N52H magnet bell with open cooling spokes minimizing inertia while pumping air across windings."),
        ("D-13", "Hardened Motor Shaft (M*_Shaft)", "4", "Ø3.6 mm boss · Alloy Steel", "Concentric drive shaft coupling rotor bell to propeller hub through precision sealed bearings."),
        ("D-14", "3.5\" Tri-Blade Airfoil Props (M*_Prop_Blades)", "4", "Ø89 mm · Emerald Polycarb", "7-station twisted airfoil (30°→11°). M1/M4 spin CCW; M2/M3 spin CW (Quad-X props-in torque balance)."),
        ("D-15", "Propeller Center Hub (M*_Prop_Hub)", "4", "Ø11.2×5.2 mm · Polycarb", "Joins all three swept blades symmetrically to transmit burst punchout torque without slipping."),
        ("D-16", "Propeller Hex Locknut (M*_SpinnerNut)", "4", "M5 / T-Mount · Stainless", "Clamps propeller hub firmly onto motor bell crown to eliminate slip during rapid braking."),
    ]
    story.append(p("1.2 Propulsion &amp; Aerodynamics (D-10 – D-16)", st["H2"]))
    story.append(make_visual_bom_table(cat_2, st))

    cat_3 = [
        ("D-17", "Stack Isolation Grommets & Nuts", "4+4", "Ø4.4×16 mm · 95A TPU / M2", "Soft-mounts the 20×20 mm ESC/FC stack to mechanically attenuate high-frequency carbon vibration."),
        ("D-18", "4-in-1 20–35A ESC PCB (ESC_4in1_PCB)", "1", "30×30×2.0 mm · Black PCB", "Four integrated 3-phase BLDC speed controllers driven by ESP32-S3 GPIOs 4–7 (DShot300 / OneShot125)."),
        ("D-19", "Power MOSFET Arrays & Solder Pads", "48+12", "3.0×2.6 mm DFN · Silicon", "Low-Rds(on) half-bridge switching arrays handling up to 35 A burst per motor channel."),
        ("D-20", "3-Phase Silicone Motor Leads", "12", "20–22 AWG · Silicone Cu", "Flexible phase wiring along arms from ESC pads to motors; swap any 2 leads to reverse spin direction."),
        ("D-21", "Low-ESR Input Capacitor (ESC_Cap*)", "1", "Ø8.4×12.5 mm · 1000µF 35V", "Absorbs inductive back-EMF spikes across VBAT+/GND, protecting the 5V BEC and cleaning FPV video."),
        ("D-22", "ESP32-S3 FC PCB & Headers (FC_ESP32S3)", "1", "38×26×1.8 mm · Blue FR-4", "Upper stack board running the 1,000 Hz C++17 flight loop, FFT notch, NVS config, and LittleFS blackbox."),
        ("D-23", "ESP32-S3 MCU & RF Shield Can", "1", "16×14×2.6 mm · Dual 240MHz", "Core 1 runs deterministic zero-heap flight control; Core 0 runs 2.4 GHz Wi-Fi SoftAP tuner & 50 Hz UDP HIL."),
        ("D-24", "6-Axis MEMS IMU (IMU_ICM42688)", "1", "4.2×4.2×1.0 mm · SPI/I2C", "ICM-42688-P (or MPU6050) measuring 3-axis gyro & accel in FRD axes for spin-safe attitude estimation."),
        ("D-25", "USB-C Port & Status LEDs (FC_USB_C)", "1+2", "USB-C + Green/Cyan SMD", "Firmware flashing, 115200 baud CLI calibration, blackbox download, and live arming/fault indicators."),
    ]
    story.append(p("1.3 Power &amp; Electronics Stack (D-17 – D-25)", st["H2"]))
    story.append(make_visual_bom_table(cat_3, st))

    cat_4 = [
        ("D-26", "Carbon Camera Side Plates (CamSidePlate)", "2", "26×23×1.8 mm · 3K Carbon", "Flanks the nose bay (±12.5 mm) to lock camera uptilt (20° nominal) and protect lens from impacts."),
        ("D-27", "TPU Camera Cage Bumpers (CamMount_TPU)", "2", "18×28×4.2 mm · 95A TPU", "Upper and lower nose impact cushions isolating camera vibration and shielding frontal hits."),
        ("D-28", "Caddx Ratel 2 FPV Camera & Lens", "1", "19×19 mm + Ø15.4 mm Glass", "Low-latency (<10 ms) analog camera pitched +20° upward with anodized focus-lock ring."),
        ("D-29", "Rear TPU Antenna Mount", "1", "14×26×18 mm · 95A TPU", "Clamps onto rear standoffs to retain VTX SMA bulkhead & ELRS dipole clear of rear propellers."),
        ("D-30", "5.8 GHz VTX Lollipop Antenna & SMA", "1", "Ø13.6 mm RHCP · 36 mm Coax", "Omnidirectional circularly polarized video antenna angled 20° aft above carbon/LiPo RF shadow."),
        ("D-31", "ELRS 2.4 GHz Immortal-T Dipole", "1", "64 mm Span · Coated Dipole", "Horizontal ExpressLRS CRSF (420k baud) RC link antenna maximizing range in pitched-forward flight."),
        ("D-32", "Rear Orientation LED Bar (RearLED_Bar)", "1 (4)", "3×22×3.2 mm · Crimson LEDs", "Tail visibility bar for line-of-sight tracking, chase pilots, and arming/fault status signaling."),
    ]
    story.append(p("1.4 FPV Vision, RF Telemetry &amp; Lighting (D-26 – D-32)", st["H2"]))
    story.append(make_visual_bom_table(cat_4, st))

    cat_5 = [
        ("D-33", "4S 850 mAh LiPo Battery (LiPo_4S_850)", "1", "64×28×21.5 mm · 14.8V 80C+", "Primary high-discharge pack (~95 g) delivering 4–6 min freestyle flight; monitored via GPIO 1 ADC."),
        ("D-34", "Kevlar Battery Strap & Buckle", "1", "15.5 mm Kevlar + Steel", "Secures LiPo tightly onto BatteryGripPad beneath TopPlate so CG never shifts during maneuvers."),
        ("D-35", "XT30 High-Current Connector (XT30_Plug)", "1 pr", "11.5×5.6×10.5 mm · Yellow", "Polarity-keyed 30 A cont / 60 A burst quick-disconnect coupling between battery and 4-in-1 ESC."),
        ("D-36", "16 AWG Silicone Power Leads & Pigtail", "4", "Ø3.4 mm (16 AWG) · Red/Blk", "Short high-current battery & ESC leads routed cleanly clear of M1/M3 rear propellers."),
        ("D-37", "JST-XH 5-Pin Balance Lead", "1", "12×6×5 mm · White Nylon", "Individual 4-cell voltage tap for balance charging; ALWAYS tuck beneath strap before arming."),
    ]
    story.append(p("1.5 Battery &amp; High-Current Power Harness (D-33 – D-37)", st["H2"]))
    story.append(make_visual_bom_table(cat_5, st))

    # ---- CHAPTER 2: FREECAD 26.3 CAD SCREENSHOTS & EXPLODED ASSEMBLY ----
    story.append(PageBreak())
    story.extend(chapter_banner("CHAPTER 2", "FreeCAD 26.3 Parametric CAD Views &amp; Exploded Assembly", st))
    story.append(p(
        "The full parametric B-Rep solid assembly is provided in <font face='DVM'>hardware/freecad/Drone.FCStd</font> alongside "
        "an industry-standard AP214 solid STEP file (<font face='DVM'>hardware/freecad/Drone.step</font>), multi-sheet A3 "
        "TechDraw HLR blueprints (<font face='DVM'>hardware/freecad/Drone_Blueprints.pdf</font>), and a 360° turntable video "
        "(<font face='DVM'>hardware/freecad/renders/drone_turntable_360.mp4</font>).",
        st["Body"],
    ))

    story.append(figure_block(
        os.path.join(FC_IMG_DIR, "drone_exploded.png"),
        "<b>Figure 2.1</b> — Exploded 3D CAD separation view showing vertical stack-up from carbon arms &amp; TPU skids "
        "through 4-in-1 ESC, ESP32-S3 FC, FPV camera cage, rear antenna block, 1404 motors, tri-blade props, and 4S LiPo.",
        st, max_w=CONTENT_W, max_h=3.65 * inch,
    ))
    story.append(Spacer(1, 8))
    story.append(p("2.1 FreeCAD 26.3 CAD &amp; Manufacturing Deliverables", st["H2"]))
    cad_rows = [
        ["hardware/freecad/Drone.FCStd", "FreeCAD 26.3 Native", "Full parametric B-Rep assembly with named solids for all 37 part groups."],
        ["hardware/freecad/Drone.step", "ISO 10303 AP214 STEP", "Vendor-neutral solid CAD export for CNC shops, Fusion, SolidWorks &amp; Onshape."],
        ["hardware/freecad/Drone_Blueprints.pdf", "A3 TechDraw HLR PDF", "Multi-sheet engineering drawings with orthographic dimensions &amp; hole callouts."],
        ["hardware/freecad/build_drone_freecad.py", "Parametric Python", "Reproducible FreeCAD 26.3 generator script; edit any plate thickness or arm length."],
        ["hardware/freecad/Apply_Drone_Colors.FCMacro", "FreeCAD GUI Macro", "Applies realistic carbon, red 7075 aluminum, PCB blue &amp; emerald prop shading."],
        ["hardware/freecad/renders/drone_turntable_360.mp4", "360° Turntable Video", "Orbit inspection animation of the shaded CAD assembly."],
    ]
    story.append(make_table(
        ["FILE PATH", "FORMAT", "ENGINEERING PURPOSE"],
        cad_rows,
        [2.55 * inch, 1.40 * inch, 3.45 * inch],
        st, mono_cols={0}, bold_cols={1},
    ))

    story.append(PageBreak())
    story.append(p("2.2 FreeCAD 26.3 Viewport Captures (Isometric, Top, Front &amp; Side)", st["H2"]))
    fc_grid = [
        (os.path.join(FC_IMG_DIR, "freecad_iso.png"), "FreeCAD 26.3 — Isometric Assembly View"),
        (os.path.join(FC_IMG_DIR, "freecad_top.png"), "FreeCAD 26.3 — Top Plan View (165 mm True-X)"),
        (os.path.join(FC_IMG_DIR, "freecad_front.png"), "FreeCAD 26.3 — Front Elevation (Caddx Ratel 2)"),
        (os.path.join(FC_IMG_DIR, "freecad_side.png"), "FreeCAD 26.3 — Side Elevation (+20° Cam &amp; VTX Rake)"),
    ]
    story.append(make_image_grid(fc_grid, 2, 2.45 * inch, st))

    story.append(PageBreak())
    story.append(p("2.3 Studio Shaded CAD Orthographic &amp; Hero Views", st["H2"]))
    story.append(figure_block(
        os.path.join(FC_IMG_DIR, "drone_iso_hero.png"),
        "<b>Figure 2.2</b> — Studio isometric CAD hero render generated from the FreeCAD B-Rep geometry.",
        st, max_w=CONTENT_W, max_h=3.20 * inch,
    ))
    story.append(Spacer(1, 6))
    studio_grid = [
        (os.path.join(FC_IMG_DIR, "drone_top.png"), "Studio Top View — Prop Clearance & Arm Symmetry"),
        (os.path.join(FC_IMG_DIR, "drone_side.png"), "Studio Side Profile — Stack Height & Ground Clearance"),
    ]
    story.append(make_image_grid(studio_grid, 2, 2.25 * inch, st))
    story.append(Spacer(1, 6))
    story.append(p(
        "<b>Blueprint &amp; CAD File Reference:</b> For CNC water-bath cutting tolerances (±0.10 mm) and TPU print clearances (±0.20 mm), "
        "open <font face='DVM'>hardware/freecad/Drone_Blueprints.pdf</font> (A3 multi-sheet vector HLR drawings) or inspect/modify "
        "any dimension parametrically in <font face='DVM'>hardware/freecad/build_drone_freecad.py</font>.",
        st["Body"],
    ))

    # ---- CHAPTER 3: WIRING, STL FABRICATION & ASSEMBLY ----
    story.append(PageBreak())
    story.extend(chapter_banner("CHAPTER 3", "Wiring Pinout, 3D-Printing / CNC Guide &amp; Assembly", st))

    story.append(p("3.1 ESP32-S3 GPIO Pinout (<font face='DVM'>src/config.hpp</font>)", st["H2"]))
    pin_rows = [
        ["Motors M1 / M2 / M3 / M4", "GPIO 4 / 5 / 6 / 7", "4-in-1 ESC S1–S4 + GND", "M1(RR,CCW) M2(FR,CW) M3(RL,CW) M4(FL,CCW) · DShot300/OneShot125"],
        ["IMU SPI (ICM-42688-P)", "GPIO 12/13/11/10", "SCK / MISO / MOSI / CS", "3.3 V logic only; primary low-noise sensor (#define USE_ICM42688)"],
        ["IMU I2C (MPU6050)", "GPIO 8 / GPIO 9", "SDA / SCL (3.3 V)", "Bench/prototype fallback (#define USE_MPU6050)"],
        ["ELRS CRSF Receiver", "GPIO 18 (RX) / 17 (TX)", "ELRS RX TX / RX (crossed)", "420,000 baud CRSF UART; 250 ms link-loss motor-cut failsafe"],
        ["Battery Voltage ADC", "GPIO 1 (ADC)", "100 kΩ / 10 kΩ Divider", "Scale = 11.0 (16.8 V full → 1.53 V safe at 3.3 V ADC pin)"],
        ["Regulated 5V Power", "5V + GND", "ESC 5V BEC (≥2 A)", "Never connect raw 4S battery voltage directly to ESP32-S3!"],
    ]
    story.append(make_table(["SIGNAL", "ESP32-S3 GPIO", "TARGET", "NOTES"], pin_rows, [1.50 * inch, 1.35 * inch, 1.55 * inch, 3.00 * inch], st, mono_cols={1}))

    story.append(p("3.2 Printable STLs &amp; CNC Frame Files (<font face='DVM'>hardware/stl/</font>)", st["H2"]))
    stl_rows = [
        ["carbon_frame_35inch_plates.stl", "3-Axis CNC Router", "3K Matte Carbon Sheet (3.6/2.8/2.0/1.8 mm); wet-sand edges with 400-grit."],
        ["tpu_arm_skid_bumper.stl (×4)", "FDM 3D Print", "95A TPU · 0.20 mm layers · 3 walls · 35–40% gyroid infill · no supports."],
        ["tpu_camera_cage_mount.stl", "FDM 3D Print", "95A TPU · 0.16 mm layers · 3 walls · 30% infill."],
        ["tpu_antenna_mount.stl", "FDM 3D Print", "95A TPU · 0.16 mm layers · 4 walls · 50% infill for rigid SMA retention."],
    ]
    story.append(make_table(["STL FILE", "PROCESS", "RECOMMENDED MATERIAL & SETTINGS"], stl_rows, [2.15 * inch, 1.25 * inch, 4.00 * inch], st, mono_cols={0}))

    story.append(p("3.3 Step-by-Step Assembly &amp; Mandatory Bench Safety", st["H2"]))
    for step_txt in [
        "<b>1. Dry-Fit Frame:</b> Sandwich arms (D-07) between BottomPlate (D-01) and CenterBracePlate (D-02); install M2 stack bolts + TPU grommets (D-17).",
        "<b>2. Motors &amp; ESC Soldering:</b> Mount skids (D-08) and 1404 motors (D-10..13) with blue Loctite (confirm bolts clear windings). Solder 12 phase wires, XT30 pigtail, and 470–1000 µF low-ESR cap (D-21). Verify zero short across XT30 with multimeter.",
        "<b>3. FC Stack &amp; Smoke-Stopper Test (PROPS OFF):</b> Wire GPIOs 4–7, IMU, ELRS RX, VBAT divider, and 5V BEC. Power up through a smoke stopper or 1 A current-limited PSU before plugging straight into a 4S LiPo.",
        "<b>4. Optics, RF &amp; Top Deck:</b> Mount Caddx Ratel 2 at 20° uptilt, rear VTX lollipop + ELRS dipole, tail LED bar, 6 red standoffs, TopPlate, anti-slip pad, and Kevlar strap.",
        "<b>5. Commissioning (PROPS OFF):</b> Flash via PlatformIO (<font face='DVM'>pio run -e esp32s3_hil -t upload</font>), verify <font face='DVM'>imu</font> (+Roll right-wing down, +Pitch nose up), <font face='DVM'>rc</font> (AETR), <font face='DVM'>motor_test 1..4 8</font> (M1/M4 CCW, M2/M3 CW), and 250 ms radio-off failsafe.",
    ]:
        story.append(bullet(step_txt, st))

    warn_tbl = Table([[p(
        "<b>MANDATORY SAFETY WARNING:</b> Remove ALL FOUR PROPELLERS during USB testing, firmware flashing, CLI motor tests, "
        "and Wi-Fi HIL bench mirroring. Always tuck the JST-XH balance lead under the battery strap before arming.",
        st["Warn"],
    )]], colWidths=[CONTENT_W])
    warn_tbl.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), C_PALE_RED),
        ("BOX", (0, 0), (-1, -1), 1.0, C_RED),
        ("TOPPADDING", (0, 0), (-1, -1), 6),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
        ("LEFTPADDING", (0, 0), (-1, -1), 8),
        ("RIGHTPADDING", (0, 0), (-1, -1), 8),
    ]))
    story.append(Spacer(1, 5))
    story.append(warn_tbl)

    # ---- CHAPTER 4: DIGITAL TWIN, CERTIFICATION & UPBGE SIMULATOR ----
    story.append(PageBreak())
    story.extend(chapter_banner("CHAPTER 4", "Automated Flight Certification, HIL &amp; Playable Simulator", st))

    cert_rows = [
        ["CERT-1", "Takeoff Overshoot & Hover Settle", "overshoot=9.2%, settle=2.07s, drift=0.18m", "PASS"],
        ["CERT-2", "Vib + Sweeping Resonance + 4 m/s Wind + Sag", "max_alt=2.30m, min_vbat=15.02V, att err ≤2.17°", "PASS"],
        ["CERT-3", "10 m/s Crosswind Gust Rejection", "peak_tilt=1.07°, min_alt=2.66m, recov=0.57°", "PASS"],
        ["CERT-4", "Propwash Descent & Ground Effect", "max_alt=3.68m, final_alt=0.12m, tilt=0.11°", "PASS"],
        ["CERT-5", "CRSF Link-Loss Failsafe Cut", "failsafe_latency=251 ms, post_cut_motor=0.0000", "PASS"],
        ["CERT-6", "Mid-Air M2 Motor Loss 3-Motor Recovery", "detect=77 ms, max_tilt=36.9°, landed vz=0.33 m/s", "PASS"],
    ]
    story.append(make_table(["CHECK", "TEST CASE", "MEASURED TELEMETRY", "STATUS"], cert_rows, [0.75 * inch, 2.35 * inch, 3.55 * inch, 0.75 * inch], st, mono_cols={0}))
    story.append(Spacer(1, 8))

    story.append(figure_block(
        os.path.join(IMG_DIR, "render_telemetry_osd.png"),
        "<b>Figure 4.1</b> — Synchronized ChaseCam + Onboard 12mm FPV PiP with live Betaflight-style OSD, motor thrust cones, and dynamic FFT notch telemetry.",
        st, max_w=CONTENT_W, max_h=2.75 * inch,
    ))
    story.append(figure_block(
        os.path.join(IMG_DIR, "render_failure_midair.png"),
        "<b>Figure 4.2</b> — CERT-6 Mid-Air M2 propeller detachment &amp; 3-motor relaxed-hover fault recovery (77 ms detection, controlled 0.33 m/s upright landing).",
        st, max_w=CONTENT_W, max_h=2.75 * inch,
    ))

    story.append(PageBreak())
    story.append(p("4.1 Spectral Filtering, Sim-to-Real Validation &amp; Playable UPBGE 0.50 Simulator", st["H2"]))
    story.append(figure_block(
        os.path.join(IMG_DIR, "fft_notch_waterfall.png"),
        "<b>Figure 4.3</b> — 128-point real-time Dynamic FFT Notch filter tracking sweeping frame/motor resonance (110–380 Hz) before and after filtering.",
        st, max_w=CONTENT_W, max_h=2.85 * inch,
    ))
    story.append(figure_block(
        os.path.join(IMG_DIR, "upbge_live_sim_screenshot.png"),
        "<b>Figure 4.4</b> — Playable 60 FPS UPBGE 0.50 FPV simulator (<font face='DVM'>Play_FPV_Sim.bat</font>) running the compiled C++17 <font face='DVM'>flight_core_sim.dll</font> with live GPU/BLF OSD, RadioMaster USB-HID / Xbox / WASD control, on-demand M2 failure (M), and online Relay Auto-Tune (U).",
        st, max_w=CONTENT_W, max_h=2.85 * inch,
    ))

    doc.build(story, canvasmaker=NumberedCanvas)
    print(f"Generated PDF manual: {OUT_PDF} ({os.path.getsize(OUT_PDF):,} bytes)")


if __name__ == "__main__":
    build_pdf()
