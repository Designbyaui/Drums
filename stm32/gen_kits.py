"""Emit the Kit_t table for drumpad.c.

Hand-typing 14 rows of 30 floats is how you get a kit that sounds wrong for
reasons nobody can find, so the table is generated from named overrides on a
single base kit.
"""
import io

FIELDS = [
    "k_f0", "k_sweep", "k_pdec", "k_adec", "k_click", "k_fmr", "k_fmi",
    "s_t1", "s_t2", "s_ndec", "s_tdec", "s_nmix",
    "h_hp", "h_cdec", "h_odec", "h_lvl",
    "t_f0", "t_f1", "t_f2", "t_adec", "t_bend", "t_fmr", "t_fmi",
    "c_dec", "c_hp", "r_dec", "r_p1", "r_p2",
    "drive", "level",
]

BASE = dict(
    k_f0=45, k_sweep=95, k_pdec=38, k_adec=9.0, k_click=0.50, k_fmr=0, k_fmi=0,
    s_t1=185, s_t2=331, s_ndec=19, s_tdec=26, s_nmix=0.75,
    h_hp=0.80, h_cdec=95, h_odec=13, h_lvl=16000,
    t_f0=220, t_f1=160, t_f2=110, t_adec=7.5, t_bend=0.35, t_fmr=0, t_fmi=0,
    c_dec=3.9, c_hp=0.72, r_dec=2.6, r_p1=523, r_p2=787,
    drive=0.0, level=1.00,
)

KITS = [
    ("STANDARD", {}),

    ("ROOM", dict(k_adec=7.0, s_ndec=15, s_tdec=21, h_odec=10, t_adec=6.0,
                  c_dec=2.9, r_dec=2.1, level=1.05)),

    ("POWER", dict(k_f0=42, k_sweep=110, k_pdec=30, k_adec=6.5, s_ndec=13,
                   s_nmix=0.80, t_f0=200, t_f1=145, t_f2=100, t_adec=5.6,
                   c_dec=2.6, r_dec=2.0, drive=0.15, level=1.12)),

    ("JAZZ", dict(k_f0=55, k_sweep=80, k_adec=13, s_t1=210, s_t2=360,
                  s_ndec=26, s_nmix=0.80, h_cdec=120, h_odec=16, h_lvl=13000,
                  t_f0=250, t_f1=185, t_f2=135, t_adec=10, c_dec=4.4,
                  r_dec=3.0, level=0.85)),

    ("BRUSH", dict(k_f0=52, k_sweep=70, k_adec=14, k_click=0.20, s_nmix=0.95,
                   s_ndec=12, s_tdec=40, h_lvl=10000, h_cdec=80, t_adec=11,
                   level=0.75)),

    ("VINTAGE", dict(k_adec=10, k_click=0.35, s_ndec=17, h_hp=0.62,
                     h_lvl=14000, c_hp=0.60, drive=0.25, level=0.95)),

    ("ELECTRO", dict(k_f0=50, k_sweep=85, k_pdec=46, k_adec=11, k_click=0.15,
                     s_t1=220, s_t2=440, s_ndec=26, s_tdec=30, s_nmix=0.45,
                     h_hp=0.88, h_cdec=130, h_odec=17, t_f0=240, t_f1=180,
                     t_f2=130, t_adec=9.0, t_bend=0.60, c_dec=4.5, c_hp=0.80,
                     r_dec=3.4, level=0.95)),

    ("TR-808", dict(k_f0=38, k_sweep=60, k_pdec=55, k_adec=4.5, k_click=0.25,
                    s_nmix=0.60, s_ndec=24, s_tdec=34, h_hp=0.90, h_cdec=150,
                    h_odec=18, h_lvl=14000, t_f0=190, t_f1=140, t_f2=95,
                    t_adec=5.5, t_bend=0.50, c_dec=3.2, c_hp=0.82, r_dec=2.4)),

    ("TR-909", dict(k_f0=46, k_sweep=120, k_pdec=60, k_adec=8.0, k_click=0.55,
                    s_t1=190, s_t2=340, s_ndec=20, s_nmix=0.85, h_hp=0.90,
                    h_cdec=110, h_odec=15, h_lvl=16500, t_f0=210, t_f1=155,
                    t_f2=105, t_adec=7.0, c_dec=3.5, c_hp=0.84, r_dec=2.6,
                    drive=0.20)),

    ("LINN 80s", dict(k_f0=48, k_adec=10, k_click=0.40, s_ndec=22, s_nmix=0.70,
                      h_cdec=115, h_odec=14, t_adec=8.5, c_dec=3.0,
                      drive=0.10)),

    ("FM BELL", dict(k_fmr=2.5, k_fmi=0.90, k_adec=7.0, t_fmr=3.5, t_fmi=1.10,
                     t_adec=6.0, s_nmix=0.30, s_t1=300, s_t2=520, h_hp=0.90,
                     r_p1=700, r_p2=1100, r_dec=2.2, level=0.90)),

    ("INDUSTRY", dict(drive=0.75, k_adec=6.0, k_click=0.80, k_fmr=1.5,
                      k_fmi=0.45, s_nmix=0.90, s_ndec=10, s_tdec=14,
                      h_hp=0.86, h_cdec=70, h_odec=8.0, t_adec=5.0,
                      t_fmr=2.0, t_fmi=0.6, c_dec=2.2, r_dec=1.8)),

    ("SUB HSE", dict(k_f0=32, k_sweep=45, k_pdec=70, k_adec=5.5, k_click=0.60,
                     s_nmix=0.70, s_ndec=28, h_cdec=160, h_odec=20, t_f0=180,
                     t_f1=130, t_f2=90, t_adec=8.0, c_dec=3.6, level=1.05)),

    ("METAL", dict(k_f0=48, k_sweep=100, k_pdec=50, k_adec=9.0, k_click=0.90,
                   s_t1=230, s_t2=420, s_ndec=22, s_nmix=0.88, h_hp=0.92,
                   h_cdec=105, h_odec=12, h_lvl=17000, t_f0=230, t_f1=170,
                   t_f2=120, t_adec=8.0, c_dec=3.4, c_hp=0.86, r_dec=2.3,
                   drive=0.35, level=1.05)),
]

for _, ov in KITS:
    bad = set(ov) - set(BASE)
    assert not bad, "unknown field(s): %s" % bad

out = ["#define NUM_KITS %uU" % len(KITS), "",
       "static const Kit_t kits[NUM_KITS] = {"]

for name, ov in KITS:
    k = dict(BASE); k.update(ov)
    out.append('  { "%s",' % name)
    # four tidy rows, grouped the way the struct is
    groups = [FIELDS[0:7], FIELDS[7:12], FIELDS[12:16], FIELDS[16:23], FIELDS[23:28], FIELDS[28:30]]
    for g in groups:
        out.append("    " + " ".join("%sf," % repr(float(k[f])) for f in g))
    out.append("  },")

out.append("};")
io.open(r"C:\Users\LAURI~1.LEE\AppData\Local\Temp\claude\ae3f436b0110a316\46aabb9d-5254-49cf-85fb-411bcd649773\scratchpad\kits.inc",
         "w", encoding="utf-8", newline="\n").write("\n".join(out) + "\n")
print("%d kits, %d fields each" % (len(KITS), len(FIELDS)))
print("names:", ", ".join(n for n, _ in KITS))
