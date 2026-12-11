#!/usr/bin/env python3
"""Host-side simulation of DUMMYLOAD_V2 LCD layouts + encoder acceleration.

Validates fixed-width formatting and status/alert behaviour without hardware.
Writes PNG mockups for review evidence.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("PIL required", file=sys.stderr)
    sys.exit(1)


CURRENT_STEP = 10.0
CURRENT_STEP_FAST = 50.0
MAX_CURRENT = 400.0
ENCODER_FAST_WINDOW_MS = 140


def status_char(pwm_enabled: bool, over_temp: bool, safety: bool) -> str:
    if pwm_enabled:
        return "E"
    if over_temp:
        return "T"
    if safety:
        return "S"
    return "D"


def format_power_field(power_mw: float) -> str:
    if power_mw < 1000.0:
        return f"{int(power_mw):3d}mW"
    watts = power_mw / 1000.0
    if watts < 100.0:
        tenths = int(round(watts * 10.0))
        return f"{tenths // 10:2d}.{tenths % 10}W"
    return f"{int(round(watts)):3d}W"


def format_main(desired_ma: int, voltage_v: int, measured_ma: int, power_mw: float,
                pwm_enabled: bool, over_temp: bool, safety: bool, show_power: bool) -> tuple[str, str]:
    st = status_char(pwm_enabled, over_temp, safety)
    line0 = f"Set:{desired_ma:3d}mA{voltage_v:4d}V {st}"
    power_field = format_power_field(power_mw) if show_power else ""
    line1 = f"I:{measured_ma:3d}mA {power_field:5s}"
    return pad16(line0), pad16(line1)


def pad16(s: str) -> str:
    if len(s) > 16:
        return s[:16]
    return s + " " * (16 - len(s))


def apply_encoder(desired: float, steps: int, dt_ms: int, last_dt_ms: int) -> float:
    fast = last_dt_ms < ENCODER_FAST_WINDOW_MS
    step = CURRENT_STEP_FAST if (fast or abs(steps) >= 3) else CURRENT_STEP
    desired += steps * step
    desired = max(0.0, min(MAX_CURRENT, desired))
    desired = round(desired / CURRENT_STEP) * CURRENT_STEP
    return desired


def old_format(desired: int, voltage: int, measured: int, power_mw: float,
               pwm_enabled: bool, show_power: bool) -> tuple[str, str]:
    """Pre-change String concatenation layout (approximate)."""
    line0 = f"Set:{desired}mA {voltage}V"
    while len(line0) < 15:
        line0 += " "
    line0 += "E" if pwm_enabled else "D"
    line1 = f"I:{measured}mA"
    if show_power:
        while len(line1) < len(f"Set:{desired}mA "):
            line1 += " "
        if power_mw < 1000:
            line1 += f"{int(power_mw)}mW"
        else:
            line1 += f"{int(power_mw / 1000)}W"
    return pad16(line0[:16]), pad16(line1[:16])


def draw_lcd(path: str, title: str, line0: str, line1: str, note: str = "") -> None:
    w, h = 640, 280
    img = Image.new("RGB", (w, h), (24, 28, 32))
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", 28)
        font_sm = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
        font_lcd = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", 36)
    except OSError:
        font = ImageFont.load_default()
        font_sm = font
        font_lcd = font

    draw.text((24, 16), title, fill=(220, 230, 240), font=font)
    # LCD bezel
    draw.rounded_rectangle((40, 70, 600, 200), radius=12, fill=(10, 40, 20), outline=(60, 80, 70), width=3)
    draw.rounded_rectangle((55, 85, 585, 185), radius=6, fill=(40, 120, 70))
    draw.text((80, 95), line0, fill=(10, 30, 10), font=font_lcd)
    draw.text((80, 140), line1, fill=(10, 30, 10), font=font_lcd)
    if note:
        draw.text((24, 220), note, fill=(160, 170, 180), font=font_sm)
    # length badge
    draw.text((24, 248), f"len L0={len(line0.rstrip())} L1={len(line1.rstrip())} (padded 16)",
              fill=(120, 130, 140), font=font_sm)
    img.save(path)
    print(f"wrote {path}")


def run_tests() -> None:
    failures = 0

    def check(name: str, cond: bool, detail: str = "") -> None:
        nonlocal failures
        if cond:
            print(f"PASS  {name}")
        else:
            failures += 1
            print(f"FAIL  {name} {detail}")

    # Layout length + status
    l0, l1 = format_main(100, 250, 98, 24500, True, False, False, True)
    check("enabled layout len", len(l0) == 16 and len(l1) == 16, f"{l0!r} {l1!r}")
    check("enabled status E", l0.endswith("E") or l0[15] == "E", repr(l0))
    check("power tenths", "24.5W" in l1, repr(l1))

    l0, l1 = format_main(0, 12, 0, 0, False, False, True, False)
    check("safety status S", l0[15] == "S", repr(l0))

    l0, l1 = format_main(50, 0, 0, 0, False, True, False, False)
    check("thermal status T", l0[15] == "T", repr(l0))

    l0, l1 = format_main(400, 450, 400, 180000, True, False, False, True)
    check("max values fit", len(l0) == 16 and len(l1) == 16, f"{l0!r}|{l1!r}")
    check("high power W", "180W" in l1, repr(l1))

    l0, l1 = format_main(10, 5, 10, 50, True, False, False, True)
    check("low power mW", "50mW" in l1 or " 50mW" in l1, repr(l1))

    # Alignment: fixed columns across digit widths
    a0, _ = format_main(5, 9, 5, 0, False, False, False, False)
    b0, _ = format_main(400, 450, 400, 0, False, False, False, False)
    check("V column aligned", a0[9:13] == b0[9:13] or (a0.index("V") == b0.index("V")),
          f"{a0!r} vs {b0!r}")

    # Encoder acceleration
    d = 0.0
    d = apply_encoder(d, 1, 0, 999)  # slow single step
    check("slow step +10", d == 10.0, str(d))
    d = apply_encoder(d, 1, 0, 50)   # fast follow-up
    check("fast step +50", d == 60.0, str(d))
    d = apply_encoder(d, 3, 0, 999)  # burst of 3 → fast even if gap large
    check("burst step *50", d == 210.0, str(d))
    d = apply_encoder(d, 20, 0, 50)
    check("clamp max", d == 400.0, str(d))
    d = apply_encoder(d, -30, 0, 50)
    check("clamp min path", d >= 0.0, str(d))

    # Old vs new: digit shift problem
    old_a, _ = old_format(5, 250, 5, 0, False, False)
    old_b, _ = old_format(400, 250, 400, 0, False, False)
    new_a, _ = format_main(5, 250, 5, 0, False, False, False, False)
    new_b, _ = format_main(400, 250, 400, 0, False, False, False, False)
    check("old layout shifts", old_a.index("V") != old_b.index("V"), f"{old_a} / {old_b}")
    check("new layout stable V col", new_a.index("V") == new_b.index("V"), f"{new_a} / {new_b}")

    if failures:
        print(f"\n{failures} failure(s)")
        sys.exit(1)
    print("\nAll checks passed")


def make_mockups(out_dir: str) -> None:
    os.makedirs(out_dir, exist_ok=True)

    cases = [
        ("01-idle-ready.png", "Po: gotowy (status D)",
         *format_main(100, 0, 0, 0, False, False, False, False),
         "Enkoder ustawił 100 mA, obciążenie wyłączone"),
        ("02-running.png", "Po: praca (status E + moc)",
         *format_main(100, 250, 98, 24500, True, False, False, True),
         "Stałe kolumny + moc z dokładnością 0.1 W"),
        ("03-safety-lock.png", "Po: blokada HV (status S)",
         *format_main(100, 85, 0, 0, False, False, True, False),
         "Napięcie >10 V przy wyłączonym load → S"),
        ("04-alert-safety.png", "Po: alert po Enable (HV)",
         pad16("HV SAFETY LOCK"), pad16("U>10V: rozladuj"),
         "Wcześniej Enable milczało — teraz komunikat 1.5 s"),
        ("05-alert-overtemp.png", "Po: OVERTEMP wyłącza load",
         pad16("OVERTEMP!"), pad16("obciazenie OFF"),
         "Thermal shutdown z jasnym komunikatem na LCD"),
        ("06-before-shift.png", "Przed: layout „pływa”",
         *old_format(5, 250, 5, 0, False, False),
         "Pozycja V zależy od liczby cyfr Set"),
        ("07-after-aligned.png", "Po: wyrównane kolumny",
         *format_main(5, 250, 5, 0, False, False, False, False),
         "Set i V w stałych polach szerokości"),
    ]

    for item in cases:
        path = os.path.join(out_dir, item[0])
        draw_lcd(path, item[1], item[2], item[3], item[4])


def main() -> None:
    out = sys.argv[1] if len(sys.argv) > 1 else "/cursor/stores/self/media/dummy-load-improvements"
    run_tests()
    make_mockups(out)


if __name__ == "__main__":
    main()
