# controller.py -- หน้าต่างควบคุม SPIKE Prime (รันบนคอม)
#
# โหมดขับเอง : W/A/S/D = ขับ | R/F = แขน A ขึ้น/ลง | T/G = แขน B ขึ้น/ลง | Space = หยุดฉุกเฉิน
# โหมดบันทึกละเอียด : ใส่ตัวเลข (ระยะ/องศา) แล้วกดปุ่ม หุ่นทำทันทีและบันทึกเป็นขั้นตอน
#                      เลือกขั้นแล้วแก้ค่าได้ ถ้าเป็นขั้นสุดท้ายหุ่นจะขยับปรับตามส่วนต่างให้ทันที
import asyncio
import ast
import operator
import json
import math
import queue
import re
import tempfile
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

from bleak import BleakScanner
from pybricksdev.connections.pybricks import PybricksHubBLE

VERSION = "2.10.0"   # ต้องตรงกับ VERSION ใน hub_program.py

# UUID ของ service ที่ฮับ Pybricks ประกาศตอนรอเชื่อมต่อ (ใช้กรองเฉพาะฮับ Pybricks)
PYBRICKS_UUID = "c5f50001-8280-46da-89f4-6d8051e4aeef"

HUB_FILE = Path(__file__).with_name("hub_program.py")
DEFAULT_SAVE = Path(__file__).with_name("path.json")
PROJECT_DIR = Path(__file__).with_name("projects")           # โปรเจกต์ที่เซฟอัตโนมัติ
LAST_FILE = PROJECT_DIR / "_last.txt"
ROBOT_FILE = Path(__file__).with_name("robot_config.json")   # จำค่าหุ่นยนต์ที่กรอกไว้
CONFIG_RE = re.compile(r"# ===== CONFIG START.*?# ===== CONFIG END =====", re.S)
DEFAULT_ROBOT = {"left_port": "C", "right_port": "D", "a_port": "A", "b_port": "B",
                 "left_rev": True, "right_rev": False, "wheel": "62.5", "axle": "147.1"}
RELEASE_DEBOUNCE_MS = 100  # กันคีย์บอร์ดส่ง "ปล่อย+กด" ปลอมตอนกดค้าง (ทำให้หุ่นกระตุก)

KEYS = set("wasdrftg")
# เผื่อคีย์บอร์ดเป็นภาษาไทย (Kedmanee): ปุ่ม W A S D R F T G
THAI = {"ไ": "w", "ฟ": "a", "ห": "s", "ก": "d", "พ": "r", "ด": "f", "ะ": "t", "เ": "g"}
NUDGE = {"S": 10, "TH": 5, "MA": 10, "MV": 10}   # ปุ่ม +/- ปรับทีละเท่าไร (มม. / องศา / องศา)


# ---------------------------------------------------------------- เส้นทาง
# รูปแบบขั้นตอน
#   ["S", ระยะมม. (ลบ=ถอยหลัง), ทิศรวม]            เดินตรง
#   ["TH", ทิศปลายทาง 0-359, มุมหมุนทางสั้นที่สุด]      หันไปทิศที่ gyro วัด
#   ["C", v, w, ระยะมม., องศา]                     ขับโค้ง (ไฟล์เก่าจากเวอร์ชัน 1.3)
#   ["MA", แขน, ความเร็ว, มุมปลายทาง, มุมที่เปลี่ยน]  แขนไปตำแหน่ง
#   ["AR", X มม., Y มม., รัศมี, มุมโค้ง, ทิศที่เปลี่ยน]  เลี้ยวโค้งไปจุด (X ขวาของหุ่น+, Y หน้าหุ่น+) = robot.arc/curve
#   ["MV", ระยะมม., ทิศเดิน, ทิศเดิมที่หันกลับ, มุมหันไป, มุมหันกลับ]  ย้ายตำแหน่งไปทิศนั้น แล้วหันกลับทิศเดิม
# ค่าที่ผู้ใช้กรอก/แก้คือ s[1] (S), s[2] (TH), s[4] (MA) ส่วนทิศรวม/มุมปลายทางคำนวณให้อัตโนมัติ
def shortest_turn(current, target):
    """มุมหมุนที่สั้นที่สุดจากทิศปัจจุบันไปทิศเป้าหมาย (ขวาเป็นบวก)"""
    return (int(target) - int(current) + 180) % 360 - 180


def arc_params(x, y, h):
    """คำนวณโค้งวงกลมที่เริ่มสัมผัสกับทิศหน้าหุ่น แล้วไปจบที่จุด (x ขวาของหุ่น+, y หน้าหุ่น+)
    คืน (รัศมี มม. ขวา+/ซ้าย−, มุมโค้ง องศา หน้า+/ถอย−, ทิศที่เปลี่ยน) ถ้าตรงอยู่แล้วคืน (0, ระยะตรง, 0)"""
    xr, yr = x, y                                    # X ขวาของหุ่น, Y หน้าหุ่น (นับตามทิศที่หุ่นหันอยู่)
    if abs(xr) < 1:
        return 0, round(yr), 0
    r = (xr * xr + yr * yr) / (2 * abs(xr))
    phi = math.degrees(math.atan2(abs(yr), r - abs(xr)))
    sx = 1 if xr > 0 else -1
    sy = -1 if yr < 0 else 1
    return sx * round(r), sy * round(phi), sx * sy * round(phi)


def recompute(steps):
    """คำนวณทิศปลายทางและมุมแขนสะสมใหม่"""
    h = 0
    arm = {"A": 0, "B": 0}
    for s in steps:
        if s[0] == "S":
            if len(base_of(s)) < 3:
                s.insert(2, h)
            s[2] = h
        elif s[0] == "TH":
            target = int(s[1]) % 360
            s[1] = target
            s[2] = shortest_turn(h, target)
            h = target
        elif s[0] == "C":
            h = (h + s[4]) % 360
        elif s[0] == "AR":
            pf = get_pf(s)
            s[:] = (base_of(s) + [0] * 6)[:6] + ([pf] if pf else [])
            s[3], s[4], s[5] = arc_params(s[1], s[2], h)
            h = (h + s[5]) % 360
        elif s[0] == "MV":
            pf = get_pf(s)
            s[:] = (base_of(s) + [0] * 6)[:6] + ([pf] if pf else [])
            s[2] = int(s[2]) % 360
            s[3] = h                                   # ทิศที่หันกลับ = ทิศก่อนสั่ง (ทิศไม่เปลี่ยน)
            s[4] = shortest_turn(h, s[2])
            s[5] = shortest_turn(s[2], h)
        elif s[0] == "MA":
            arm[s[1]] += s[4]
            s[3] = arm[s[1]]
    return h, arm


PF_KEYS = ("v", "s", "p0", "p1", "v0", "a0", "v1", "a1")
# v = ความเร็วปกติ (ช่วงกลาง)  s = ช่วงเบาเหลือกี่ % ของความเร็วปกติ (ค่าเริ่มต้น 40)
# p0 / p1 = ช่วงเบาต้น / ท้าย เป็น % ของระยะทั้งหมด (0–50)   v0 a0 v1 a1 = แบบเก่า (ค่าสัมบูรณ์ ยังอ่านได้)
LAST_CFG = {"v": 200, "w": 90}


def step_total(s):
    """ระยะ/มุมทั้งหมดของขั้น (มม. หรือองศา) ที่ใช้คิดช่วงเบาเป็น %"""
    if s[0] in ("S", "MV"):
        return abs(s[1])
    if s[0] == "TH":
        return abs(s[2])
    if s[0] == "AR" and s[3] == 0:
        return abs(s[4])
    return 0


def resolve_pf(s, cfg=None):
    """แปลงโปรไฟล์ที่เก็บไว้ (เป็น %) เป็นค่าจริงที่ส่งให้ฮับ: (กลาง, เร็วต้น, ยาวต้น, เร็วท้าย, ยาวท้าย)"""
    pf = get_pf(s)
    if not pf:
        return (0, 0, 0, 0, 0)
    cfg = cfg or LAST_CFG
    cruise = pf.get("v") or (cfg["w"] if s[0] == "TH" else cfg["v"])
    tot = step_total(s)
    soft = max(5, round(cruise * (pf.get("s") or 40) / 100))
    a0, v0, a1, v1 = pf.get("a0", 0), pf.get("v0", 0), pf.get("a1", 0), pf.get("v1", 0)
    if pf.get("p0"):
        a0, v0 = round(tot * pf["p0"] / 100), v0 or soft
    if pf.get("p1"):
        a1, v1 = round(tot * pf["p1"] / 100), v1 or soft
    if s[0] == "AR" and s[3] != 0:
        a0 = a1 = v0 = v1 = 0
    return (pf.get("v", 0), v0, a0, v1, a1)


def get_pf(s):
    """โปรไฟล์ความเร็วของขั้น (dict ที่ท้ายลิสต์) ถ้าไม่มีคืน {}"""
    return s[-1] if s and isinstance(s[-1], dict) else {}


def set_pf(s, pf):
    if s and isinstance(s[-1], dict):
        s.pop()
    pf = {k: int(pf[k]) for k in PF_KEYS if pf.get(k)}
    if pf:
        s.append(pf)


def base_of(s):
    return [x for x in s if not isinstance(x, dict)]


def pf_suffix(s):
    r = resolve_pf(s)
    if not any(r):
        return ""
    return " P " + " ".join(str(int(x)) for x in r)


def step_line(s):
    """บรรทัดคำสั่งที่ส่งให้ฮับ (รวมโปรไฟล์ความเร็วถ้ามี)"""
    return " ".join(str(x) for x in base_of(s)) + pf_suffix(s)


def pf_text(s):
    pf = get_pf(s)
    if not pf:
        return ""
    parts = []
    if pf.get("v"):
        parts.append(f"ปกติ {pf['v']}")
    if pf.get("p0") or pf.get("a0"):
        parts.append(f"เบาต้น {pf['p0']}%" if pf.get("p0") else f"ต้น {pf.get('v0') or 'ปกติ'}×{pf['a0']}")
    if pf.get("p1") or pf.get("a1"):
        parts.append(f"เบาท้าย {pf['p1']}%" if pf.get("p1") else f"ท้าย {pf.get('v1') or 'ปกติ'}×{pf['a1']}")
    if (pf.get("p0") or pf.get("p1")) and pf.get("s"):
        parts.append(f"เหลือ {pf['s']}%")
    return ("   ⚡" + " | ".join(parts)) if parts else ""


def step_value(s):
    if s[0] in ("S", "MV"):
        return s[1]
    if s[0] == "TH":
        return s[1]
    if s[0] == "MA":
        return s[4]
    return None


def set_step_value(s, v):
    if s[0] in ("S", "MV"):
        s[1] = v
    elif s[0] == "TH":
        s[1] = v % 360
    elif s[0] == "MA":
        s[4] = v


def describe(s):
    return _describe(s) + pf_text(s)


def _describe(s):
    if s[0] == "S":
        return f"{'เดินหน้า' if s[1] >= 0 else 'ถอยหลัง'} {abs(s[1])} มม."
    if s[0] == "TH":
        side = "ขวา" if s[2] > 0 else ("ซ้าย" if s[2] < 0 else "ตรงอยู่แล้ว")
        return f"หันไปทิศ {s[1]}° ({side} {abs(s[2])}°)"
    if s[0] == "AR":
        if s[3] == 0:
            return f"เดินตรงไป X {s[1]} Y {s[2]} มม."
        side = "ขวา" if s[3] > 0 else "ซ้าย"
        way = "เดินหน้า" if s[4] > 0 else "ถอยหลัง"
        return (f"โค้งไป X {s[1]} Y {s[2]} มม. ({way} เลี้ยว{side} รัศมี {abs(s[3])} มม. "
                f"{abs(s[4])}° ทิศเปลี่ยน {s[5]:+d}°)")
    if s[0] == "MV":
        side = "ขวา" if s[4] > 0 else ("ซ้าย" if s[4] < 0 else "ไม่ต้องหัน")
        mv = "เดินหน้า" if s[1] >= 0 else "ถอยหลัง"
        return (f"ย้ายไปทิศ {s[2]}° {mv} {abs(s[1])} มม. "
                f"(หัน{side} {abs(s[4])}° → เดิน → หันกลับทิศ {s[3]}°)")
    if s[0] == "C":
        return f"ขับโค้ง {s[3]} มม. เลี้ยว {s[4]:+d}°"
    if s[0] == "MA":
        return f"แขน {s[1]} หมุน {s[4]:+d}°  (ตำแหน่ง {s[3]}°)"
    return str(s)


def calculate_expression(expression):
    """คำนวณนิพจน์เลขอย่างปลอดภัย โดยอนุญาตเฉพาะตัวเลขและเครื่องหมายพื้นฐาน"""
    operators = {ast.Add: operator.add, ast.Sub: operator.sub,
                 ast.Mult: operator.mul, ast.Div: operator.truediv,
                 ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod,
                 ast.Pow: operator.pow, ast.UAdd: operator.pos, ast.USub: operator.neg}
    def visit(node):
        if isinstance(node, ast.Expression): return visit(node.body)
        if isinstance(node, ast.Constant) and type(node.value) in (int, float): return node.value
        if isinstance(node, ast.BinOp) and type(node.op) in operators:
            left, right = visit(node.left), visit(node.right)
            if isinstance(node.op, ast.Pow) and abs(right) > 10:
                raise ValueError("เลขชี้กำลังต้องอยู่ระหว่าง -10 ถึง 10")
            result = operators[type(node.op)](left, right)
            if isinstance(result, (int, float)) and abs(result) > 1e100:
                raise ValueError("ผลลัพธ์มีค่ามากเกินไป")
            return result
        if isinstance(node, ast.UnaryOp) and type(node.op) in operators:
            return operators[type(node.op)](visit(node.operand))
        raise ValueError("ใช้ได้เฉพาะตัวเลข วงเล็บ และเครื่องหมายคำนวณ")
    return visit(ast.parse(expression, mode="eval"))


def timeout_for(s, cfg):
    """เวลาสูงสุดที่รอฮับตอบ OK ต่อขั้น (เผื่อไว้เยอะ ไม่ได้ใช้เป็นเวลารอจริง)"""
    v, w = max(cfg["v"], 1), max(cfg["w"], 1)
    r = resolve_pf(s, cfg)
    lows = [x for x in (r[0], r[1], r[3]) if x]
    if s[0] == "TH":
        w = min([w] + lows)
    elif s[0] in ("S", "MV", "AR"):
        v = min([v] + lows)
    if s[0] == "S":
        return abs(s[1]) / v * 2 + 8
    if s[0] == "TH":
        return abs(s[2]) / w * 2 + 8
    if s[0] == "C":
        return abs(s[3]) / v * 2 + abs(s[4]) / w * 2 + 8
    if s[0] == "MV":
        return abs(s[1]) / v * 2 + 360 / w * 2 + 8
    if s[0] == "AR":
        length = abs(s[4]) if s[3] == 0 else abs(s[3]) * math.radians(abs(s[4]))
        return length / v * 2 + 8
    return abs(s[4]) / max(abs(s[2]), 1) * 2 + 8


# ---------------------------------------------------------------- ค่าหุ่นยนต์ / โค้ด Python
def validate_robot(rb):
    """ตรวจค่าหุ่นยนต์ คืนข้อความ error หรือ None ถ้าถูกต้อง"""
    ports = [rb["left_port"], rb["right_port"], rb["a_port"], rb["b_port"]]
    if any(p not in list("ABCDEF") for p in ports):
        return "พอร์ตต้องเป็น A-F"
    if len(set(ports)) != 4:
        return "พอร์ตซ้ำกัน (ล้อซ้าย ล้อขวา แขน A แขน B ต้องคนละพอร์ต)"
    if not (10 <= rb["wheel"] <= 300):
        return "เส้นผ่านศูนย์กลางล้อควรอยู่ระหว่าง 10-300 มม."
    if not (10 <= rb["axle"] <= 400):
        return "ระยะห่างล้อ (axle track) ควรอยู่ระหว่าง 10-400 มม."
    return None


def config_block(rb):
    return (
        "# ===== CONFIG START (controller.py แทนค่าในบล็อกนี้ตามที่กรอกในหน้าต่าง \"ค่าหุ่นยนต์\") =====\n"
        f'LEFT_PORT = "{rb["left_port"]}"\n'
        f'RIGHT_PORT = "{rb["right_port"]}"\n'
        f'LEFT_REVERSE = {bool(rb["left_rev"])}\n'
        f'RIGHT_REVERSE = {bool(rb["right_rev"])}\n'
        f'ARM_A_PORT = "{rb["a_port"]}"\n'
        f'ARM_B_PORT = "{rb["b_port"]}"\n'
        f'WHEEL_DIAMETER = {rb["wheel"]!r}\n'
        f'AXLE_TRACK = {rb["axle"]!r}\n'
        "# ===== CONFIG END ====="
    )


def make_hub_file(rb):
    """สร้างสำเนา hub_program.py ที่ใส่ค่าหุ่นยนต์ตามที่กรอก แล้วคืน path ของไฟล์"""
    text = HUB_FILE.read_text(encoding="utf-8")
    new, n = CONFIG_RE.subn(lambda m: config_block(rb), text, count=1)
    if n != 1:
        raise RuntimeError("hub_program.py ไม่มีบล็อก CONFIG (ใช้ไฟล์เวอร์ชันเก่าอยู่หรือเปล่า?)")
    out = Path(tempfile.gettempdir()) / "spike_hub_program.py"
    out.write_text(new, encoding="utf-8")
    return out


def generate_code(steps, rb, cfg, relative_turn=False):
    """สร้างโค้ด Pybricks Python จากรายการขั้นตอน (ใช้ค่าหุ่นยนต์ที่กรอก)"""
    v, w = cfg["v"], cfg["w"]
    ldir = ", Direction.COUNTERCLOCKWISE" if rb["left_rev"] else ""
    rdir = ", Direction.COUNTERCLOCKWISE" if rb["right_rev"] else ""
    L = [
        "from pybricks.hubs import PrimeHub",
        "from pybricks.pupdevices import Motor",
        "from pybricks.parameters import Port, Direction",
        "from pybricks.robotics import DriveBase",
        "from pybricks.tools import wait",
        "",
        "hub = PrimeHub()",
        "",
        "# ---- ค่าของหุ่นยนต์ ----",
        f"left_motor = Motor(Port.{rb['left_port']}{ldir})",
        f"right_motor = Motor(Port.{rb['right_port']}{rdir})",
        f"motor_a = Motor(Port.{rb['a_port']})",
        f"motor_b = Motor(Port.{rb['b_port']})",
        f"robot = DriveBase(left_motor, right_motor, wheel_diameter={rb['wheel']!r}, "
        f"axle_track={rb['axle']!r})",
        "robot.use_gyro(True)",
        "hub.imu.reset_heading(0)",
        f"robot.settings({v}, {max(300, 3 * v)}, {w}, {max(200, 3 * w)})"
        "  # ความเร็วเดิน, ความเร่ง, ความเร็วเลี้ยว, ความเร่งเลี้ยว",
        "",
        "start_heading = robot.angle()",
        "arm_a_start = motor_a.angle()",
        "arm_b_start = motor_b.angle()",
        "",
        "def shortest_turn(current, target):",
        "    return (target - current + 180) % 360 - 180",
    ]
    if not relative_turn:
        L += [
            "",
            "def turn_to(heading):",
            '    """หันไปยังทิศปลายทาง โดยเลือกหมุนทางที่ใกล้ที่สุด"""',
            "    current = round(robot.angle() - start_heading) % 360",
            "    robot.turn(shortest_turn(current, heading % 360))",
        ]
    if any(get_pf(s) and s[0] in ("S", "TH", "MV", "AR") for s in steps):
        L += ["",
              "def _speeds(v, w):",
              "    robot.settings(v, max(300, 3 * v), w, max(200, 3 * w))",
              "",
              "def _profile(total_signed, cruise, s0, a0, s1, a1, linear):",
              '    """เคลื่อนที่โดยกำหนดความเร็วช่วงต้น (ยาว a0) / กลาง / ท้าย (ยาว a1) ค่า 0 = ใช้ความเร็วปกติ"""',
              f"    cruise = cruise or ({v} if linear else {w})",
              "    s0 = s0 or cruise",
              "    s1 = s1 or cruise",
              "    total = abs(total_signed)",
              "    sign = 1 if total_signed > 0 else -1",
              "    pos = robot.distance if linear else robot.angle",
              "    start = pos()",
              "    handoff = max(min(a0, total), total - max(a1, 50 if linear else 20))",
              "    cur = 0",
              "    while abs(pos() - start) < handoff:",
              "        sp = s0 if abs(pos() - start) < a0 else cruise",
              "        if sp != cur:",
              "            robot.drive(sign * sp, 0) if linear else robot.drive(0, sign * sp)",
              "            cur = sp",
              "        wait(10)",
              "    rem = total - abs(pos() - start)",
              "    if rem <= 0:",
              "        robot.stop()",
              "        return",
              f"    _speeds(s1, {w}) if linear else _speeds({v}, s1)",
              "    robot.straight(sign * rem) if linear else robot.turn(sign * rem)",
              f"    _speeds({v}, {w})"]
    if any(s[0] == "AR" for s in steps):
        L += ["", "def arc(radius, angle):",
              "    # เฟิร์มแวร์ใหม่ใช้ robot.arc  เก่าใช้ robot.curve",
              "    if hasattr(robot, 'arc'):",
              "        robot.arc(radius, angle)",
              "    else:",
              "        robot.curve(radius, angle)"]
    L += ["", "# ---- เส้นทาง ----"]
    if not steps:
        L.append("# (ยังไม่มีขั้นตอน)")
    def rp(s):
        return resolve_pf(s, {"v": v, "w": w})

    def pfa(s, mm):
        return f"{mm}, " + ", ".join(str(x) for x in rp(s)) + ", "

    def straight_line(s):
        r = rp(s)
        if r[2] or r[4]:
            return f"_profile({pfa(s, s[1])}True)"
        if r[0]:
            return f"_speeds({r[0]}, {w}); robot.straight({s[1]}); _speeds({v}, {w})"
        return f"robot.straight({s[1]})"

    for i, s in enumerate(steps, 1):
        k = s[0]
        pf = get_pf(s)
        if k == "S":
            L.append(f"{straight_line(s)}  # {i}. {describe(s)}")
        elif k == "TH" and any(rp(s)):
            cur = "round(robot.angle() - start_heading) % 360"
            L.append(f"_profile(shortest_turn({cur}, {s[1]}), {', '.join(str(x) for x in rp(s))}, False)"
                     f"  # {i}. {describe(s)}")
        elif k == "TH":
            if relative_turn:
                L.append(f"robot.turn(shortest_turn(round(robot.angle() - start_heading) % 360, {s[1]}))  # {i}. {describe(s)}")
            else:
                L.append(f"turn_to({s[1]})  # {i}. {describe(s)}")
        elif k == "AR":
            body = (f"robot.straight({s[4]})" if s[3] == 0 else f"arc({s[3]}, {s[4]})")
            if pf.get("v"):
                body = f"_speeds({pf['v']}, {w}); {body}; _speeds({v}, {w})"
            L.append(f"{body}  # {i}. {describe(s)}")
        elif k == "MV":
            def tt(x):
                return (f"robot.turn(shortest_turn(round(robot.angle() - start_heading) % 360, {x}))"
                        if relative_turn else f"turn_to({x})")
            L += [f"# {i}. {describe(s)}", tt(s[2]), straight_line(s), tt(s[3])]
        elif k == "MA":
            m = "motor_a" if s[1] == "A" else "motor_b"
            L.append(f"{m}.run_target({abs(s[2])}, arm_{s[1].lower()}_start + {s[3]})"
                     f"  # {i}. {describe(s)}")
        elif k == "C":
            L += [f"# {i}. {describe(s)}",
                  "_d0 = robot.distance()",
                  f"robot.drive({s[1]}, {s[2]})",
                  f"while abs(robot.distance() - _d0) < {abs(s[3])}:",
                  "    wait(10)",
                  "robot.stop()"]
    return "\n".join(L) + "\n"


# ---------------------------------------------------------------- จำลองการเดิน
SIM_DT = 0.03          # วินาทีต่อเฟรม


def sim_frames(steps, cfg, dt=SIM_DT, start=(0.0, 0.0, 0.0)):
    """จำลองเส้นทางจริง (รายการขั้นตอนเดียวกับที่ส่งให้ฮับ) ตามความเร็ว/ความเร่ง/โปรไฟล์ความเร็วของแต่ละขั้น
    ทิศ 0 = หน้า (แกน +Y), 90 = ขวา (แกน +X)  คืนลิสต์ของ (เวลา, x, y, ทิศ, ลำดับขั้น, แขนA, แขนB)"""
    v_cfg, w_cfg = max(cfg["v"], 1), max(cfg["w"], 1)
    acc_v, acc_w = max(300, 3 * v_cfg), max(200, 3 * w_cfg)
    st = {"t": 0.0, "x": float(start[0]), "y": float(start[1]), "h": float(start[2]), "A": 0.0, "B": 0.0}
    frames = []

    def push(i):
        frames.append((st["t"], st["x"], st["y"], st["h"], i, st["A"], st["B"]))

    def profile(i, total, cruise, s0, a0, s1, a1, accel, apply):
        total = abs(total)
        prog, v, guard = 0.0, 0.0, 0
        while prog < total - 1e-9 and guard < 60000:
            guard += 1
            rem = total - prog
            tgt = s0 if prog < a0 else (s1 if prog > total - a1 else cruise)
            if v * v / (2 * accel) >= rem:
                tgt = 0
            v = min(tgt, v + accel * dt) if v < tgt else max(tgt, v - accel * dt)
            step = min(max(v, 8) * dt, rem)
            prog += step
            apply(step)
            st["t"] += dt
            push(i)

    def speeds(s, default):
        r = resolve_pf(s, cfg)
        c = r[0] or default
        return c, r[1] or c, r[2], r[3] or c, r[4]

    def go(i, s, mm):                                    # เดินตรง mm (มีเครื่องหมาย)
        sign = 1 if mm >= 0 else -1

        def ap(d):
            r = math.radians(st["h"])
            st["x"] += sign * d * math.sin(r)
            st["y"] += sign * d * math.cos(r)
        profile(i, mm, *speeds(s, v_cfg), acc_v, ap)

    def turn(i, s, deg, use_pf=True):
        sign = 1 if deg >= 0 else -1

        def ap(d):
            st["h"] += sign * d
        c = speeds(s, w_cfg) if use_pf else (w_cfg, w_cfg, 0, w_cfg, 0)
        profile(i, deg, *c, acc_w, ap)

    def curve(i, length, dh, cruise):                    # เคลื่อนไปตามความยาว length พร้อมเปลี่ยนทิศรวม dh
        sign = 1 if length >= 0 else -1
        L = abs(length)

        def ap(d):
            r = math.radians(st["h"] + dh * d / L / 2)          # ใช้ทิศกึ่งกลางช่วง ลดความคลาดเคลื่อน
            st["x"] += sign * d * math.sin(r)
            st["y"] += sign * d * math.cos(r)
            st["h"] += dh * d / L
        profile(i, L, cruise, cruise, 0, cruise, 0, acc_v, ap)

    push(-1)
    for i, s in enumerate(steps):
        k = s[0]
        if k == "S":
            go(i, s, s[1])
        elif k == "TH":
            turn(i, s, shortest_turn(round(st["h"]) % 360, s[1]))
        elif k == "MV":
            turn(i, s, shortest_turn(round(st["h"]) % 360, s[2]), False)
            go(i, s, s[1])
            turn(i, s, shortest_turn(round(st["h"]) % 360, s[3]), False)
        elif k == "AR":
            c = get_pf(s).get("v") or v_cfg
            if s[3] == 0:
                go(i, s, s[4])
            else:
                curve(i, abs(s[3]) * math.radians(abs(s[4])) * (1 if s[4] >= 0 else -1), s[5], c)
        elif k == "C":
            if abs(s[3]) >= 10:
                curve(i, s[3], s[4], max(abs(s[1]), 1))
            elif s[4]:
                turn(i, s, s[4], False)
        elif k == "MA":
            key, delta = s[1], s[4]
            n = max(1, int(abs(delta) / max(abs(s[2]), 1) / dt))
            for _ in range(n):
                st[key] += delta / n
                st["t"] += dt
                push(i)
    return frames


# ---------------------------------------------------------------- Bluetooth
class Ble:
    """รัน asyncio + pybricksdev ใน thread แยก เพื่อไม่ให้หน้าต่างค้าง"""

    def __init__(self, log):
        self.log = log
        self.on_lost = None     # เรียกเมื่อฮับหลุด
        self.on_status = None   # เรียกเมื่อฮับส่งค่ามอเตอร์ (ST ...)
        self.hub = None
        self.connected = False
        self.reader = None
        self.live = False       # โปรแกรมควบคุมสดกำลังรันบนฮับ
        self.on_rx = None
        self.on_tx = None       # เรียกทุกครั้งที่ส่งคำสั่งไปฮับ (โชว์ใน mini terminal)
        self._last_err = 0.0
        self.loop = asyncio.new_event_loop()
        self.outq = None
        self.ack_q = None
        self.ready_evt = None
        self.ready = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        asyncio.set_event_loop(self.loop)
        self.outq = asyncio.Queue()
        self.ack_q = asyncio.Queue()
        self.ready_evt = asyncio.Event()
        self.loop.create_task(self._writer())
        self.ready.set()
        self.loop.run_forever()

    async def _write_line(self, line):
        """ส่งหนึ่งบรรทัดไปฮับ ถ้าฮับตอบ 'busy' (0x81) ให้รอแล้วลองใหม่"""
        data = (line + "\n").encode()
        for attempt in range(6):
            try:
                await self.hub.write(data)
                return
            except Exception as e:
                busy = "0x81" in str(e) or "[129]" in str(e)
                if busy and attempt < 5:
                    await asyncio.sleep(0.1)
                    continue
                raise

    async def _writer(self):
        while True:
            line = await self.outq.get()
            try:
                if self.hub and self.connected and self.live:
                    await self._write_line(line)
            except Exception as e:
                now = time.monotonic()
                if now - self._last_err > 3:          # กัน log ซ้ำถี่ๆ
                    self._last_err = now
                    if "0x81" in str(e) or "[129]" in str(e):
                        self.log("ฮับไม่รับคำสั่ง (0x81): โปรแกรมบนฮับอาจหยุดทำงาน "
                                 "ให้กด 'ตัดการเชื่อมต่อ' แล้วเชื่อมต่อใหม่ "
                                 "(ดูบรรทัด 'ฮับ:' ด้านบนใน log ว่ามี error จากฮับไหม)")
                    else:
                        self.log(f"ส่งคำสั่งไม่สำเร็จ: {e}")

    async def _reader(self, hub):
        try:
            while True:
                line = (await hub.read_line()).strip()
                if line.startswith("READY"):
                    hub_ver = line[5:].strip() or "ไม่ทราบ"
                    if hub_ver != VERSION:
                        self.log(f"⚠ เวอร์ชันไม่ตรงกัน: controller {VERSION} / hub_program {hub_ver} "
                                 "(เปลี่ยนไฟล์ให้เป็นเวอร์ชันเดียวกัน)")
                    else:
                        self.log(f"เวอร์ชัน {VERSION} (controller และ hub_program ตรงกัน)")
                    self.ready_evt.set()
                elif line.startswith("ST "):
                    if self.on_status:
                        self.on_status(line)
                elif line in ("OK", "ABORT"):
                    self.ack_q.put_nowait(line)
                elif line:
                    self.log("ฮับ: " + line)
        except asyncio.CancelledError:
            raise
        except Exception:
            if self.connected:
                self.connected = False
                self.log("ฮับหลุดการเชื่อมต่อ")
                if self.on_lost:
                    self.on_lost()

    async def _scan(self, timeout):
        found = await BleakScanner.discover(timeout=timeout, return_adv=True)
        hubs = []
        for dev, adv in found.values():
            uuids = [u.lower() for u in (adv.service_uuids or [])]
            if PYBRICKS_UUID in uuids:
                name = adv.local_name or dev.name or "Pybricks Hub"
                hubs.append((name, dev, adv.rssi))
        hubs.sort(key=lambda h: -(h[2] or -999))
        return hubs

    def slot_info(self):
        """(ช่องที่เลือกอยู่บนฮับ นับจาก 1 หรือ None ถ้าไม่ทราบ, จำนวนช่อง)"""
        h = self.hub
        sel = getattr(h, "_selected_slot", None)
        return (sel + 1 if isinstance(sel, int) else None), getattr(h, "_num_of_slots", 5)

    async def _start_live(self, hub_file):
        self.ready_evt.clear()
        await self.hub.run(str(hub_file), wait=False, print_output=False)
        self.live = True
        self.reader = self.loop.create_task(self._reader(self.hub))
        try:
            await asyncio.wait_for(self.ready_evt.wait(), 20)
        except asyncio.TimeoutError:
            self.log("ไม่ได้รับสัญญาณ READY จากฮับ (ลองใช้งานต่อ)")
        self.connected = True

    async def _connect(self, device, hub_file):
        self.log("กำลังเชื่อมต่อ...")
        hub = PybricksHubBLE(device)
        await hub.connect()
        self.hub = hub
        sel, _n = self.slot_info()
        if sel is not None:
            self.log(f"โปรแกรมควบคุมสดจะถูกลงในช่อง {sel} ของฮับ (ทับโปรแกรมเดิมในช่องนั้น)")
        self.log("เชื่อมต่อแล้ว กำลังส่งโปรแกรมไปรันบนฮับ...")
        await self._start_live(hub_file)

    async def _pause(self):
        """หยุดโปรแกรมควบคุมสดบนฮับ (ยังเชื่อมต่อบลูทูธอยู่) เพื่อดาวน์โหลดโปรแกรมลงช่อง"""
        self.live = False
        if self.reader:
            self.reader.cancel()
            self.reader = None
        try:
            await self.hub.write(b"Q\n")
            await asyncio.sleep(0.5)
        except Exception:
            pass
        try:
            await self.hub.stop_user_program()
        except Exception:
            pass

    async def _download(self, path):
        await self.hub.download(str(path))

    async def _disconnect(self):
        self.connected = False
        self.live = False
        if self.reader:
            self.reader.cancel()
            self.reader = None
        if self.hub:
            try:
                await self.hub.write(b"Q\n")
                await asyncio.sleep(0.3)
                await self.hub.disconnect()
            except Exception:
                pass
        self.hub = None

    async def _call(self, line, timeout):
        while not self.ack_q.empty():
            self.ack_q.get_nowait()
        await self.outq.put(line)          # เข้าคิวเดียวกับ send() เพื่อให้ลำดับคำสั่งถูกต้อง
        return await asyncio.wait_for(self.ack_q.get(), timeout)

    def _finish(self, coro, done):
        self.ready.wait()
        fut = asyncio.run_coroutine_threadsafe(coro, self.loop)
        if done:
            fut.add_done_callback(lambda f: done(f.exception()))

    def scan(self, done, timeout=5):
        self.ready.wait()
        fut = asyncio.run_coroutine_threadsafe(self._scan(timeout), self.loop)

        def cb(f):
            err = f.exception()
            done(err, None if err else f.result())

        fut.add_done_callback(cb)

    def connect(self, device, hub_file, done):
        self._finish(self._connect(device, hub_file), done)

    def pause(self, done):
        self._finish(self._pause(), done)

    def download(self, path, done):
        self._finish(self._download(path), done)

    def resume(self, hub_file, done):
        self._finish(self._start_live(hub_file), done)

    def disconnect(self, done=None):
        self._finish(self._disconnect(), done)

    def send(self, line):
        if self.on_tx and line != "ST":
            self.on_tx(line)
        self.ready.wait()
        self.loop.call_soon_threadsafe(self.outq.put_nowait, line)

    def call(self, line, timeout, cancel):
        """เหมือนเดิม แต่จับเวลาแต่ละคำสั่ง แล้วแจ้งผลใน mini terminal (ไว้หาว่าตรงไหนช้า)"""
        t0 = time.time()
        r = self._call_raw(line, timeout, cancel)
        if self.on_rx:
            self.on_rx(f"< {r} {time.time() - t0:.2f}s  ({line})")
        return r

    def _call_raw(self, line, timeout, cancel):
        """ส่งคำสั่งแล้วรอฮับตอบ OK (เรียกจาก thread ธรรมดา) คืน 'OK' / 'ABORT' / 'CANCEL' / 'TIMEOUT'"""
        if self.on_tx:
            self.on_tx(line)
        self.ready.wait()
        fut = asyncio.run_coroutine_threadsafe(self._call(line, timeout), self.loop)
        while not fut.done():
            if cancel.is_set():
                fut.cancel()
                return "CANCEL"
            time.sleep(0.02)
        try:
            return fut.result()
        except Exception:
            return "TIMEOUT"


# ---------------------------------------------------------------- หน้าต่าง
# ---------------------------------------------------------------- ธีมมืดแบบแดชบอร์ด
BG, PANEL, PANEL2, FG, MUTED = "#14161d", "#14161d", "#232736", "#cfd3e0", "#7d8498"
MILK, MILK_HI, DARK = "#232736", "#303650", "#cfd3e0"   # สีปุ่ม = สีพื้นหลังช่องโค้ด
SKY, VIOLET, TEAL, ROSE = "#74a7d8", "#a58bd3", "#6fbfc8", "#cc8aa8"
ACCENT, GREEN, RED, AMBER = "#7a86c9", "#72c7aa", "#c9707b", "#cfae78"


def apply_theme(root):
    root.configure(bg=BG)
    s = ttk.Style(root)
    try:
        s.theme_use("clam")
    except Exception:
        pass
    s.configure(".", background=BG, foreground=FG, fieldbackground=PANEL2, bordercolor=PANEL2,
                lightcolor=PANEL, darkcolor=PANEL, troughcolor=PANEL2, focuscolor=BG,
                font=("Segoe UI", 11))
    s.configure("TFrame", background=BG)
    s.configure("TLabel", background=BG, foreground=FG)
    s.configure("TLabelframe", background=BG, bordercolor=PANEL2, relief="solid", borderwidth=2)
    s.configure("TLabelframe.Label", background=BG, foreground=ACCENT, font=("Segoe UI", 11, "bold"))
    s.configure("TButton", background=PANEL2, foreground=FG, bordercolor=ACCENT, padding=8, relief="flat")
    s.map("TButton", background=[("active", ACCENT), ("disabled", PANEL)],
          foreground=[("disabled", MUTED), ("active", "#ffffff")])
    s.configure("TEntry", fieldbackground=PANEL2, foreground=FG, insertcolor=FG, bordercolor=PANEL2)
    s.configure("TSpinbox", fieldbackground=PANEL2, foreground=FG, arrowcolor=FG, bordercolor=PANEL2)
    s.configure("TCombobox", fieldbackground=PANEL2, foreground=FG, arrowcolor=FG, background=PANEL2,
                bordercolor=PANEL2)
    s.map("TCombobox", fieldbackground=[("readonly", PANEL2)], foreground=[("readonly", FG)])
    s.configure("TCheckbutton", background=BG, foreground=FG)
    s.map("TCheckbutton", background=[("active", BG)])
    s.configure("TCheckbutton", indicatorbackground=PANEL2, indicatorforeground=GREEN)
    root.option_add("*Scale.background", BG)
    root.option_add("*Scale.foreground", FG)
    root.option_add("*Scale.troughColor", PANEL2)
    root.option_add("*Scale.activeBackground", ACCENT)
    root.option_add("*Scale.highlightThickness", 0)
    root.option_add("*Scale.borderWidth", 0)
    root.option_add("*Scale.sliderRelief", "flat")
    root.option_add("*Scale.width", 16)
    root.option_add("*Scale.font", ("Segoe UI", 10, "bold"))
    s.layout("TNotebook.Tab", [])          # ซ่อนแท็บเดิม ใช้แถบปุ่มโค้งแทน
    s.configure("TNotebook", background=BG, bordercolor=PANEL2, tabmargins=(2, 4, 2, 0))
    s.configure("TNotebook.Tab", background=PANEL2, foreground=MUTED, padding=(12, 4), borderwidth=0,
                font=("Segoe UI", 11, "bold"))
    s.map("TNotebook.Tab", background=[("selected", "#2d3247")], foreground=[("selected", GREEN)])
    for o in ("Vertical", "Horizontal"):
        s.configure(f"{o}.TScrollbar", background="#3a4160", troughcolor=PANEL2, bordercolor=PANEL2,
                    lightcolor="#3a4160", darkcolor="#3a4160", arrowcolor=FG, gripcount=0,
                    arrowsize=16, relief="flat")
        s.map(f"{o}.TScrollbar", background=[("active", ACCENT), ("pressed", GREEN)])
    s.configure("Fat.Horizontal.TScale", background=SKY, troughcolor="#2f3548", bordercolor=SKY,
                lightcolor=SKY, darkcolor=SKY, sliderlength=30, sliderthickness=22)
    s.map("Fat.Horizontal.TScale", background=[("active", GREEN)])
    root.option_add("*Listbox.background", PANEL2)
    root.option_add("*Listbox.foreground", FG)
    root.option_add("*Listbox.selectBackground", ACCENT)
    root.option_add("*Listbox.selectForeground", "#ffffff")
    root.option_add("*Listbox.highlightThickness", 0)
    root.option_add("*Listbox.borderWidth", 0)
    root.option_add("*Listbox.font", ("Segoe UI", 11))
    root.option_add("*Text.background", PANEL2)
    root.option_add("*Text.foreground", "#b5d8cc")
    root.option_add("*Text.insertBackground", FG)
    root.option_add("*Text.highlightThickness", 0)
    root.option_add("*Text.borderWidth", 0)
    root.option_add("*TCombobox*Listbox.background", PANEL2)
    root.option_add("*TCombobox*Listbox.foreground", FG)
    root.option_add("*TCombobox*Listbox.selectBackground", ACCENT)


def _parent_bg(w):
    try:
        v = ttk.Style(w).lookup(w.winfo_class(), "background")
        if v:
            return v
    except Exception:
        pass
    try:
        return w.cget("bg")
    except Exception:
        return BG


def _round_rect(c, x1, y1, x2, y2, r, **kw):
    pts = [x1 + r, y1, x2 - r, y1, x2, y1, x2, y1 + r, x2, y2 - r, x2, y2, x2 - r, y2,
           x1 + r, y2, x1, y2, x1, y2 - r, x1, y1 + r, x1, y1]
    return c.create_polygon(pts, smooth=True, **kw)


class RButton(tk.Canvas):
    """ปุ่มมุมโค้ง (ใช้แทน Button ได้: text, command, state, bg, fg)"""

    def __init__(self, parent, text="", command=None, width=None, height=None, bg=None, fg=None,
                 font=None, edge=None, **_ignored):
        self.edge = edge or ACCENT
        self.fill = bg or MILK
        self.fg = fg or DARK
        self.text = text
        self.command = command
        self.disabled = False
        self.hover = False
        self.font = font or ("Segoe UI", 11, "bold")
        w = (width * 8 + 14) if width else max(56, len(text) * 8 + 20)
        h = 46 if height and height >= 2 else 32
        super().__init__(parent, width=w, height=h, bg=_parent_bg(parent), highlightthickness=0, bd=0)
        self.bind("<Configure>", lambda e: self.draw())
        self.bind("<Enter>", lambda e: self._hv(True))
        self.bind("<Leave>", lambda e: self._hv(False))
        self.bind("<ButtonRelease-1>", self._release, add="+")
        self.draw()

    def _hv(self, v):
        self.hover = v
        self.draw()

    def _release(self, e):
        if (not self.disabled and self.command and 0 <= e.x <= self.winfo_width()
                and 0 <= e.y <= self.winfo_height()):
            self.command()

    def draw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 4:
            w, h = int(self["width"]), int(self["height"])
        fill = PANEL2 if self.disabled else (MILK_HI if self.hover and self.fill == MILK else self.fill)
        _round_rect(self, 2, 2, w - 2, h - 2, min(14, h // 2 - 1), fill=fill,
                    outline=fill, width=2)
        self.create_text(w // 2, h // 2, text=self.text, font=self.font,
                         fill=MUTED if self.disabled else self.fg)

    def config(self, **kw):
        if "state" in kw:
            self.disabled = kw.pop("state") == "disabled"
        for k, attr in (("text", "text"), ("command", "command"), ("fg", "fg"), ("bg", "fill"), ("edge", "edge")):
            if k in kw:
                setattr(self, attr, kw.pop(k))
        kw.pop("relief", None)
        if kw:
            try:
                super().config(**kw)
            except Exception:
                pass
        self.draw()

    configure = config

    def cget(self, key):
        return {"bg": self.fill, "text": self.text, "fg": self.fg}.get(key) or super().cget(key)

    def state(self, spec):
        for s in spec:
            if s == "disabled":
                self.disabled = True
            elif s == "!disabled":
                self.disabled = False
        self.draw()


class Gauge(tk.Canvas):
    """วงกลมแสดงองศา มีขอบวงแหวน (ตามค่าใน StringVar) ใต้วงกลมมีชื่อกำกับ"""

    def __init__(self, parent, var, label, size=92):
        super().__init__(parent, width=size, height=size + 18, bg=_parent_bg(parent),
                         highlightthickness=0, bd=0)
        self.var, self.label, self.size = var, label, size
        import random
        self._rnd = random.Random(hash(label) & 0xFFFF)
        self._st = {"a": self._rnd.uniform(0, 360), "b": self._rnd.uniform(0, 360), "v": 0.0, "vt": 3.0,
                    "n": self._rnd.randint(1, 20), "t": self._rnd.randint(0, 60), "ph": self._rnd.uniform(0, 6.28),
                    "dir": self._rnd.choice((1, 1, -1)),
                    "c1": self._rnd.choice((SKY, TEAL, GREEN)), "c2": self._rnd.choice((VIOLET, ROSE, AMBER))}
        var.trace_add("write", lambda *a: self.draw())
        self.draw()

    def draw(self):
        raw = self.var.get()
        num = re.match(r"-?\d+", raw.strip())
        if num:
            self.spin = None
            self._ring(int(num.group()), raw)
        elif getattr(self, "spin", None) is None:
            self.spin = 0
            self._spin()

    def _spin(self):
        """อ่านค่าไม่ได้ (ยังไม่เชื่อมต่อ): เหมือนมอเตอร์กำลังควานหา วงหมุนไม่พร้อมกัน
        แต่ละวงมีนิสัยของตัวเอง บางทีเร็ว บางทีช้า สะดุดหยุดแล้วพุ่ง หรือกลับทิศ"""
        if self.spin is None:
            return
        rnd = self._rnd
        st = self._st
        st["n"] -= 1
        if st["n"] <= 0:                                  # เลือกความเร็วเป้าหมายใหม่
            r = rnd.random()
            if r < 0.15:
                st["vt"], st["n"] = 0.0, rnd.randint(4, 14)                    # สะดุดค้าง
            elif r < 0.25:
                st["vt"], st["n"] = -rnd.choice((3.0, 6.0, 10.0)), rnd.randint(6, 20)   # กลับทิศ
            else:
                st["vt"] = rnd.choice((1.0, 2.0, 3.5, 6.0, 9.0, 14.0, 20.0)) * st["dir"]
                st["n"] = rnd.randint(8, 45)
        st["v"] += (st["vt"] - st["v"]) * (0.22 if abs(st["vt"]) > abs(st["v"]) else 0.1)
        st["a"] = (st["a"] + st["v"]) % 360
        st["b"] = (st["b"] + st["v"] * 0.55 + 1.2) % 360
        st["t"] += 1
        self.delete("all")
        s_, pad = self.size, 10
        self.create_oval(pad, pad, s_ - pad, s_ - pad, outline=PANEL2, width=11)
        for k in range(12):                              # ขีดบอกองศาจางๆ
            ang = math.radians(k * 30)
            r1, r2 = s_ / 2 - 3, s_ / 2 - 8
            c0 = s_ / 2
            self.create_line(c0 + r1 * math.sin(ang), c0 - r1 * math.cos(ang),
                             c0 + r2 * math.sin(ang), c0 - r2 * math.cos(ang), fill="#3a4160")
        ext1 = 45 + 35 * math.sin(st["t"] / 9.0 + st["ph"])
        ext2 = 25 + 20 * math.sin(st["t"] / 6.0 + 2 * st["ph"])
        self.create_arc(pad, pad, s_ - pad, s_ - pad, start=-st["a"], extent=ext1, style="arc",
                        outline=st["c1"], width=11)
        self.create_arc(pad, pad, s_ - pad, s_ - pad, start=-st["b"] + 180, extent=ext2, style="arc",
                        outline=st["c2"], width=11)
        dots = "·" * (1 + (st["t"] // 8) % 3)
        self.create_text(s_ // 2, s_ // 2, text=dots, fill=MUTED, font=("Segoe UI", 14, "bold"))
        self.create_text(s_ // 2, s_ + 8, text=self.label, fill=MUTED, font=("Segoe UI", 9))
        self.spin = 1
        self.after(40, self._spin)

    def _ring(self, val, raw):
        self.delete("all")
        s, pad = self.size, 10
        self.create_oval(pad, pad, s - pad, s - pad, outline=PANEL2, width=11)
        ext = -((val % 360) or (360 if val else 0))
        if ext:
            self.create_arc(pad, pad, s - pad, s - pad, start=90, extent=ext, style="arc",
                            outline=GREEN if val >= 0 else AMBER, width=11)
        self.create_text(s // 2, s // 2, text=raw, fill=FG, font=("Segoe UI", 11, "bold"))
        self.create_text(s // 2, s + 8, text=self.label, fill=MUTED, font=("Segoe UI", 9))


def add_scroll(w, h=False):
    """เพิ่มแถบเลื่อน (เหมือนเลื่อนดูรูปใน Google) ให้ Text/Listbox ที่ pack ไว้แล้ว"""
    sb = ttk.Scrollbar(w.master, orient="vertical", command=w.yview)
    w.configure(yscrollcommand=sb.set)
    sb.pack(side="right", fill="y", before=w)
    if h:
        hb = ttk.Scrollbar(w.master, orient="horizontal", command=w.xview)
        w.configure(xscrollcommand=hb.set)
        hb.pack(side="bottom", fill="x", before=w)


class Compass(tk.Canvas):
    """เข็มทิศ: 0 บน, 90 ขวา, 180 ล่าง, -90 ซ้าย  หุ่นยนต์ = สี่เหลี่ยมหมุนตามทิศปัจจุบัน"""

    def __init__(self, parent, size=150):
        super().__init__(parent, width=size, height=size, bg=PANEL2, highlightthickness=0, bd=0)
        self.size = size
        self.show(0, None)

    def show(self, h, target):
        import math
        self.delete("all")
        s = self.size
        c = s / 2
        self.create_rectangle(3, 3, s - 3, s - 3, outline=MUTED, width=2)
        f = ("Segoe UI", 10, "bold")
        self.create_text(c, 13, text="0", fill=FG, font=f)
        self.create_text(c, s - 13, text="180", fill=FG, font=f)
        self.create_text(16, c, text="-90", fill=FG, font=f)
        self.create_text(s - 16, c, text="90", fill=FG, font=f)

        def vec(deg, r):
            a = math.radians(deg)
            return c + r * math.sin(a), c - r * math.cos(a)

        pts = []
        for dx, dy in ((-15, -15), (15, -15), (15, 15), (-15, 15)):
            a = math.radians(h)
            pts += [c + dx * math.cos(a) - dy * math.sin(a), c + dx * math.sin(a) + dy * math.cos(a)]
        self.create_polygon(pts, fill="#4a5170", outline=FG)
        x, y = vec(h, 46)
        self.create_line(*vec(h, 15), x, y, fill=GREEN, width=3, arrow="last", arrowshape=(10, 12, 5))
        if target is not None:
            x, y = vec(target, 58)
            self.create_line(*vec(target, 22), x, y, fill=AMBER, width=3, arrow="last",
                             arrowshape=(10, 12, 5))


# ---------------------------------------------------------------- ลายวงจร (ตกแต่งหัวข้อคำสั่ง)
TRACE = "#27504f"
_PULSES = []
_PHASE = [0]


def add_pulse(cv, pts, color, speed=4.0, off=0.0, gap=70.0):
    """จุดแสงวิ่งไปตามเส้นลายวงจร pts = [(x, y), ...]"""
    cum = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    glow = cv.create_oval(-9, -9, -9, -9, outline=color, width=1)
    head = cv.create_oval(-9, -9, -9, -9, fill=color, outline="")
    _PULSES.append({"cv": cv, "pts": pts, "cum": cum, "g": glow, "h": head, "sp": speed, "off": off, "gap": gap})


def clear_pulses(cv):
    _PULSES[:] = [p for p in _PULSES if p["cv"] is not cv]


def circuit_tick(root):
    _PHASE[0] += 1
    dead = []
    for p in _PULSES:
        total = p["cum"][-1]
        t = (_PHASE[0] * p["sp"] + p["off"]) % (total + p["gap"])
        try:
            if t > total or total <= 0:
                p["cv"].coords(p["g"], -9, -9, -9, -9)
                p["cv"].coords(p["h"], -9, -9, -9, -9)
                continue
            k = 1
            while k < len(p["cum"]) - 1 and p["cum"][k] < t:
                k += 1
            (x0, y0), (x1, y1) = p["pts"][k - 1], p["pts"][k]
            seg = p["cum"][k] - p["cum"][k - 1] or 1.0
            f = (t - p["cum"][k - 1]) / seg
            x, y = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
            p["cv"].coords(p["h"], x - 2.5, y - 2.5, x + 2.5, y + 2.5)
            p["cv"].coords(p["g"], x - 5, y - 5, x + 5, y + 5)
        except tk.TclError:
            dead.append(p)
    for p in dead:
        if p in _PULSES:
            _PULSES.remove(p)
    root.after(50, circuit_tick, root)


class Section(ttk.Frame):
    """หัวข้อคำสั่ง: ชื่อสีเด่น + เส้นใต้บางๆ แล้วตามด้วยเนื้อหา (ใส่ใน .inner)"""

    def __init__(self, parent, title, color=ACCENT, last=False):
        super().__init__(parent)
        head = ttk.Frame(self)
        head.pack(fill="x", pady=(6, 2))
        tk.Frame(head, bg=color, width=4, height=16).pack(side="left", padx=(0, 6))
        ttk.Label(head, text=title, foreground=color, font=("Segoe UI", 11, "bold")).pack(side="left")
        tk.Frame(head, bg=PANEL2, height=1).pack(side="left", fill="x", expand=True, padx=(8, 0), pady=(8, 0))
        self.inner = ttk.Frame(self, padding=(10, 0, 2, 4))
        self.inner.pack(fill="x")


class HeadingStrip(tk.Canvas):
    """แสดงทิศหุ่นแบบ 2 มิติมองจากด้านบน: ตัวหุ่นหมุนตามทิศตอนนี้ (เขียว) และเงาเส้นประตามทิศที่จะหัน (ส้ม)
    ด้านบนของกรอบ = หน้า (ทิศ 0)"""

    def __init__(self, parent):
        super().__init__(parent, height=100, bg=PANEL2, highlightthickness=0, bd=0)
        self.cur, self.tgt = 0, None
        self.bind("<Configure>", lambda e: self.draw())

    def show(self, h, target):
        """h=None → คงทิศตอนนี้ไว้ (หุ่นจำลองเป็นคนอัปเดตทิศตอนเคลื่อนที่) เปลี่ยนแค่ทิศเป้าหมาย"""
        if h is not None:
            self.cur = h
        self.tgt = target
        self.draw()

    def set_cur(self, h):
        h = round(h) % 360
        if h != self.cur:
            self.cur = h
            self.draw()

    def _bot(self, cx, cy, h, color, dashed):
        r = math.radians(h)
        sn, cs = math.sin(r), math.cos(r)

        def P(lx, ly):
            return (cx + lx * cs + ly * sn, cy + lx * sn - ly * cs)
        kw = dict(dash=(4, 3)) if dashed else {}

        def poly(pts, fill, outline):
            self.create_polygon(*[v for p in pts for v in p], fill=fill, outline=outline, width=2, **kw)
        poly([P(-20, -24), P(20, -24), P(20, 24), P(-20, 24)], "" if dashed else "#2c3350", color)
        for sx in (-1, 1):
            poly([P(sx * 20, -12), P(sx * 26, -12), P(sx * 26, 12), P(sx * 20, 12)], "" if dashed else "#e8ebf5", color)
        poly([P(-9, 24), P(9, 24), P(0, 40)], "" if dashed else color, color)

    def draw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 80:
            return
        self.delete("all")
        cx, cy = 62, h / 2
        self.create_oval(cx - 46, cy - 46, cx + 46, cy + 46, outline="#3a4160")          # วงอ้างอิงจางๆ
        self.create_text(cx, 7, text="หน้า", fill=MUTED, font=("Segoe UI", 8))
        if self.tgt is not None:
            self._bot(cx, cy, self.tgt, AMBER, True)
        self._bot(cx, cy, self.cur, GREEN, False)
        a = (self.cur + 180) % 360 - 180
        side = "หน้า" if a == 0 else ("ขวา" if 0 < a < 180 else ("ซ้าย" if -180 < a < 0 else "หลัง"))
        self.create_text(135, cy - 14, text=f"ทิศ {self.cur % 360}°", fill=GREEN, anchor="w",
                         font=("Segoe UI", 14, "bold"))
        self.create_text(135, cy + 8, text=f"หันไปทาง{side}", fill=FG, anchor="w", font=("Segoe UI", 10))
        if self.tgt is not None:
            self.create_text(135, cy + 28, text=f"→ ทิศ {self.tgt % 360}°", fill=AMBER, anchor="w",
                             font=("Segoe UI", 10, "bold"))


class RampSlider(tk.Canvas):
    """ตัวเลื่อนโค้งสองอัน: อันแรกกำหนดช่วงเบาตอนเริ่ม (% ของระยะทั้งหมด) อันที่สองกำหนดช่วงเบาตอนจบ
    ช่วงกลางเป็นความเร็วปกติ ลากจุดจับบนเส้นโค้งได้"""
    ALPHA = math.radians(27)
    TILT = math.radians(3)

    def __init__(self, parent, v0, v1, on_release=None):
        super().__init__(parent, height=138, bg=PANEL2, highlightthickness=0, bd=0)
        self.v0, self.v1, self.on_release = v0, v1, on_release
        self.drag = None
        self.d = [self._val(v0) / 100, 1 - self._val(v1) / 100]       # ตำแหน่งที่แสดงจริง (สปริงเด้งตามเป้าหมาย)
        self.vel = [0.0, 0.0]
        self._run = False
        for v in (v0, v1):
            v.trace_add("write", lambda *a: self._kick())
        self.bind("<Configure>", lambda e: self.draw())
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._move)
        self.bind("<ButtonRelease-1>", self._release)

    def _val(self, v):
        try:
            return max(0, min(50, int(float(v.get()))))
        except (ValueError, tk.TclError):
            return 0

    def _targets(self):
        return [self._val(self.v0) / 100, 1 - self._val(self.v1) / 100]

    def _kick(self):
        if not self._run:
            self._run = True
            self.after(25, self._tick)

    def _tick(self):
        """สปริงจริง: จุดจับวิ่งตามเป้าหมายด้วยแรงดึง + แรงหน่วง จึงเด้งเลยแล้วแกว่งกลับ"""
        tg = self._targets()
        moving = False
        for i in (0, 1):
            self.vel[i] += 0.16 * (tg[i] - self.d[i]) - 0.15 * self.vel[i]
            self.d[i] += self.vel[i]
            if abs(tg[i] - self.d[i]) > 0.0006 or abs(self.vel[i]) > 0.0006:
                moving = True
            else:
                self.d[i], self.vel[i] = tg[i], 0.0
        self.draw()
        if moving:
            self.after(25, self._tick)
        else:
            self._run = False

    def _geom(self):
        w, h = self.winfo_width(), self.winfo_height()
        R = (w - 110) / (2 * math.sin(self.ALPHA))
        cx, cy = w / 2, 40 + R
        return w, h, R, cx, cy

    def pt(self, t, off=0.0):
        """จุดบนเส้นโค้งที่ตำแหน่ง t (0–1) เยื้องออกไปตามแนวตั้งฉากเส้นโค้ง off พิกเซล"""
        w, h, R, cx, cy = self._geom()
        phi = -self.ALPHA + self.TILT + t * 2 * self.ALPHA
        r = R + off
        return cx + r * math.sin(phi), cy - r * math.cos(phi)

    def draw(self):
        if self.winfo_width() < 120:
            return
        self.delete("all")
        w, h, R, cx, cy = self._geom()
        p0, p1 = self._val(self.v0), self._val(self.v1)
        t0, t1 = max(0.0, min(0.62, self.d[0])), max(0.38, min(1.0, self.d[1]))   # ตำแหน่งที่แสดง (มีเด้ง)
        track = [c for i in range(61) for c in self.pt(i / 60)]
        self.create_line(*track, fill="#2a3050", width=12, capstyle="round")
        self.create_line(*track, fill="#3a4160", width=1)
        for i in range(1, 20):                                       # ขีดช่วงปกติ ทุก 5%
            t = i / 20
            if t0 < t < t1:
                a, b = self.pt(t, -9), self.pt(t, 9)
                self.create_line(*a, *b, fill="#3f8f6f", width=1)
        mid = [c for i in range(int(t0 * 60) + 1, int(t1 * 60) + 1) for c in self.pt(i / 60)]
        if len(mid) >= 4:
            self.create_line(*mid, fill=GREEN, width=3)               # ช่วงปกติ
        for lo, hi, col in ((0, t0, AMBER), (t1, 1, ROSE)):           # ช่วงเบา = ลายซิกแซกไล่ระดับ
            if hi - lo < 0.01:
                continue
            n = 22                                                     # จำนวนขดสปริงคงที่ ยืด/หดตามความยาว
            sq = max(0.6, min(1.9, (0.14 / max(hi - lo, 0.02)) ** 0.45))   # หดแล้วขดป่อง ยืดแล้วขดเรียว
            pts = []
            for i in range(n + 1):
                t = lo + (hi - lo) * i / n
                ramp = (t / hi) if lo == 0 else ((1 - t) / (1 - lo))      # ยิ่งใกล้ปกติยิ่งสูง
                amp = (3 + 8 * max(0.0, min(1.0, ramp))) * sq
                pts += list(self.pt(t, amp if i % 2 else -amp) if 0 < i < n else self.pt(t))

            self.create_line(*pts, fill=col, width=1)
        for t, name in ((0, "เริ่ม"), (1, "จบ")):                      # ปลายเส้น
            x, y = self.pt(t)
            self.create_oval(x - 9, y - 9, x + 9, y + 9, fill=SKY, outline="")
            ox, oy = self.pt(t, 24)
            self.create_text(ox, oy, text=name, fill=MUTED, font=("Segoe UI", 9))
        for t, col, p, name in ((t0, AMBER, p0, "ต้น"), (t1, ROSE, p1, "ท้าย")):
            t = max(0.0, min(1.0, t))
            a, b = self.pt(t, -15), self.pt(t, 15)
            self.create_line(*a, *b, fill=col, width=5, capstyle="round")
            x, y = self.pt(t)
            self.create_oval(x - 8, y - 8, x + 8, y + 8, fill=BG, outline=col, width=3)
            lx, ly = self.pt(t, 30)
            self.create_text(lx, ly, text=f"{p}%", fill=col, font=("Segoe UI", 10, "bold"))
        mx, my = self.pt(0.5, -26)
        self.create_text(mx, my, text=f"เบา {p0}% · ปกติ {100 - p0 - p1}% · เบา {p1}%", fill=FG,
                         font=("Segoe UI", 10))

    def _hit(self, x, y):
        best, which = 22, None
        p0, p1 = self._val(self.v0), self._val(self.v1)
        for t, k in ((self.d[0], 0), (self.d[1], 1)):
            px, py = self.pt(max(0.0, min(1.0, t)))
            d = math.hypot(px - x, py - y)
            if d < best:
                best, which = d, k
        return which

    def _press(self, e):
        self.drag = self._hit(e.x, e.y)
        if self.drag is not None:
            self._move(e)

    def _move(self, e):
        if self.drag is None:
            return
        w, h, R, cx, cy = self._geom()
        phi = math.atan2(e.x - cx, cy - e.y)
        t = (phi - (-self.ALPHA + self.TILT)) / (2 * self.ALPHA)
        t = max(0.0, min(1.0, t))
        if self.drag == 0:
            self.v0.set(str(max(0, min(50, round(t * 100)))))
        else:
            self.v1.set(str(max(0, min(50, round((1 - t) * 100)))))

    def _release(self, _e):
        if self.drag is not None and self.on_release:
            self.on_release()
        self.drag = None


class BatteryMeter(tk.Canvas):
    """ไอคอนแบตเตอรี่ฮับ: แท่งเติมสีตามเปอร์เซ็นต์ (เขียว/เหลือง/แดง) + ตัวเลข % และโวลต์"""
    VMIN, VMAX = 6.2, 8.3        # ช่วงแรงดันโดยประมาณของแบต SPIKE Prime (ว่าง → เต็ม)

    def __init__(self, parent):
        super().__init__(parent, width=170, height=28, bg=_parent_bg(parent), highlightthickness=0, bd=0)
        self.mv = None
        self.ma = 0
        self.warned = False
        self.draw()

    @classmethod
    def percent(cls, mv):
        return max(0, min(100, round((mv / 1000 - cls.VMIN) / (cls.VMAX - cls.VMIN) * 100)))

    def set(self, mv, ma=0):
        self.mv, self.ma = (mv if mv and mv > 1000 else None), ma
        self.draw()

    def draw(self):
        self.delete("all")
        self.create_rectangle(2, 5, 44, 23, outline=MUTED, width=2)
        self.create_rectangle(44, 10, 48, 18, fill=MUTED, outline="")
        if self.mv is None:
            self.create_text(56, 14, text="แบต —", fill=MUTED, anchor="w", font=("Segoe UI", 10))
            return
        p = self.percent(self.mv)
        col = GREEN if p > 50 else (AMBER if p > 20 else RED)
        w = max(2, round(38 * p / 100))
        self.create_rectangle(4, 7, 4 + w, 21, fill=col, outline="")
        self.create_text(56, 14, text=f"{p}%  {self.mv / 1000:.2f}V", fill=col, anchor="w",
                         font=("Segoe UI", 10, "bold"))


class ScrollFrame(ttk.Frame):
    """กรอบที่มีแถบเลื่อนแนวตั้งของตัวเอง (ใส่เนื้อหาใน .inner) ใช้ล้อเมาส์เลื่อนได้"""

    def __init__(self, parent):
        super().__init__(parent)
        self.cv = tk.Canvas(self, bg=BG, highlightthickness=0, bd=0, height=80, width=330)
        self.sb = ttk.Scrollbar(self, orient="vertical", command=self.cv.yview)
        self.cv.configure(yscrollcommand=self.sb.set)
        self.sb.pack(side="right", fill="y")
        self.cv.pack(side="left", fill="both", expand=True)
        self.inner = ttk.Frame(self.cv, padding=4)
        self.win = self.cv.create_window(0, 0, window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", self._fit)
        self.cv.bind("<Configure>", self._fit)
        for w in (self.cv, self.inner):
            w.bind("<Enter>", self._enter)
            w.bind("<Leave>", self._leave)

    def _fit(self, _e=None):
        w = self.cv.winfo_width()
        h = self.inner.winfo_reqheight()
        self.cv.itemconfigure(self.win, width=max(w, 1))
        self.cv.configure(scrollregion=(0, 0, w, max(h, self.cv.winfo_height())))

    def _enter(self, _e=None):
        for ev in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
            self.cv.bind_all(ev, self._wheel)

    def _leave(self, e=None):
        # ออกจากกรอบจริงๆ เท่านั้น (ไม่ใช่แค่เข้าไปอยู่บนลูก)
        try:
            x, y = self.winfo_pointerxy()
            if self.winfo_containing(x, y) is not None and str(self.winfo_containing(x, y)).startswith(str(self)):
                return
        except Exception:
            pass
        for ev in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
            self.cv.unbind_all(ev)

    def _wheel(self, e):
        if e.widget.winfo_class() in ("Text", "Listbox", "TCombobox"):
            return
        up = e.num == 4 or getattr(e, "delta", 0) > 0
        self.cv.yview_scroll(-3 if up else 3, "units")


class Simulator(ttk.LabelFrame):
    """หุ่นยนต์จำลอง: แสดงตลอดเวลาบนพื้นที่ตาราง (มม.) ทำตามคำสั่งใหม่ทันทีเหมือนหุ่นจริง
    (เพิ่มขั้น = เดินต่อ, แก้/ลบขั้นสุดท้าย = ย้อนของเดิมก่อนแล้วเดินใหม่) ใช้เส้นทางและความเร็วจริงเดียวกับที่ส่งให้ฮับ"""
    SPEEDS = ["0.5", "1", "2", "5", "10"]

    def __init__(self, parent, app):
        super().__init__(parent, text="จำลองหุ่นยนต์ (ทำตามคำสั่งทันที)", padding=4)
        self.app = app
        self.frames, self.steps = [], []
        self.src, self.src_steps, self.pos = [], [], 0.0
        self.queue = []                                  # ช่วงที่กำลังจะเล่น [(เฟรม, ขั้น, จาก, ถึง)]
        self.paused = False
        self._ticking = False
        self.cfgvw = None
        self.snap = None
        self.manual = False                              # ผู้ใช้ซูม/เลื่อนเอง → ไม่จัดพอดีจอให้อัตโนมัติ
        self.sc, self.ox, self.oy = 0.3, 40.0, 300.0
        self._scrubbing = False
        bar = ttk.Frame(self)
        bar.pack(fill="x")
        RButton(bar, text="⟲ เล่นเส้นทางทั้งหมด", command=self.replay, takefocus=0).pack(side="left", padx=2)
        self.b_pause = RButton(bar, text="⏸ หยุด", command=self.toggle_pause, takefocus=0)
        self.b_pause.pack(side="left", padx=2)
        RButton(bar, text="⛶ พอดีจอ", command=lambda: self.fit(True), takefocus=0).pack(side="left", padx=2)
        ttk.Label(bar, text="เร็ว ×").pack(side="left", padx=(8, 2))
        self.spd = tk.StringVar(value="1")
        ttk.Combobox(bar, textvariable=self.spd, values=self.SPEEDS, width=4, state="readonly"
                     ).pack(side="left")
        self.cv = tk.Canvas(self, width=380, height=420, bg="#12141c", highlightthickness=0)
        self.cv.pack(fill="both", expand=True, pady=3)
        self.slider = ttk.Scale(self, from_=0, to=1, orient="horizontal", command=self._scrub, takefocus=0)
        self.slider.pack(fill="x")
        self.info = tk.StringVar(value="")
        ttk.Label(self, textvariable=self.info, foreground=AMBER, wraplength=380, justify="left").pack(anchor="w")
        ttk.Label(self, text="ล้อเมาส์ซูม · ลากเลื่อน",
                  foreground=MUTED, wraplength=380, justify="left").pack(anchor="w")
        self.cv.bind("<Configure>", self._on_size)
        self.cv.bind("<MouseWheel>", self._wheel)
        self.cv.bind("<Button-4>", lambda e: self._zoom(e, 1.15))
        self.cv.bind("<Button-5>", lambda e: self._zoom(e, 1 / 1.15))
        self.cv.bind("<ButtonPress-1>", self._pan0)
        self.cv.bind("<B1-Motion>", self._pan1)

    def _on_size(self, _e=None):
        if not self.fitted_once and not self.manual and self.cv.winfo_width() > 50:
            self.fit(False)
        else:
            self.draw_all()

    # ---- ซิงก์กับรายการขั้นตอน
    @staticmethod
    def _common(a, b):
        n = 0
        for x, y in zip(a, b):
            if base_of(x) != base_of(y):
                break
            n += 1
        return n

    @staticmethod
    def _boundary(frames, p):
        """เฟรมสุดท้ายที่ทำครบ p ขั้นแรก"""
        idx = 0
        for i, f in enumerate(frames):
            if f[4] < p:
                idx = i
            else:
                break
        return idx

    def sync(self, animate=True, force=False):
        """เรียกทุกครั้งที่รายการขั้นตอนเปลี่ยน: ถ้าเปลี่ยนแค่ท้ายรายการ หุ่นจำลองจะเดินให้ดูทันที"""
        steps = [list(x) for x in self.app.steps]
        recompute(steps)
        try:
            cfg = self.app.cfg()
        except (AttributeError, tk.TclError):            # ยังสร้างหน้าต่างไม่เสร็จ
            return
        self._apply(steps, cfg, force, animate)

    def preview(self, step):
        """เริ่มจำลองขั้นใหม่ทันทีที่สั่งฮับ (ไม่ต้องรอฮับทำเสร็จ)"""
        steps = [list(x) for x in self.app.steps] + [list(step)]
        recompute(steps)
        self._apply(steps, self.app.cfg(), False, True)

    def _apply(self, steps, cfg, force, animate):
        key = json.dumps([steps, cfg["v"], cfg["w"]], default=str)
        if key == self.snap and not force:
            return
        old_f, old_s, old_cfg = self.frames, self.steps, self.cfgvw
        self.snap = key
        self.cfgvw = (cfg["v"], cfg["w"])
        self.steps = steps
        self.frames = sim_frames(steps, cfg)
        p = self._common(old_s, steps)
        tail_old, tail_new = len(old_s) - p, len(steps) - p
        same_poses = tail_old == 0 and tail_new == 0
        can_anim = (animate and not force and old_f and old_cfg == self.cfgvw and not same_poses
                    and tail_old <= 1 and tail_new <= 1)
        self.queue = []
        self.src, self.src_steps = self.frames, self.steps
        self.pos = float(len(self.frames) - 1)
        if can_anim:
            if tail_old:
                bo = self._boundary(old_f, p)
                self.queue.append((old_f, old_s, len(old_f) - 1, bo))
            if tail_new:
                bn = self._boundary(self.frames, p)
                self.queue.append((self.frames, self.steps, bn, len(self.frames) - 1))
            self.src, self.src_steps, self.pos = self.queue[0][0], self.queue[0][1], float(self.queue[0][2])
            self.paused = False
            self.b_pause.config(text="⏸ หยุด")
        self._view()
        self.draw_all()
        if self.queue:
            self._kick()

    def _view(self):
        """จัดมุมมองพอดีจอ ถ้าหุ่นจะเดินออกนอกจอ (และผู้ใช้ไม่ได้ซูม/เลื่อนเอง)"""
        if self.manual or self.cv.winfo_width() < 50:
            return
        w, h = self.cv.winfo_width(), self.cv.winfo_height()
        pts = [(f[1], f[2]) for f in self.frames] + [(0, 0)]
        ok = all(20 < self.sx(x) < w - 20 and 20 < self.sy(y) < h - 20 for x, y in pts)
        if not ok or not self.fitted_once:
            self.fit(False)

    fitted_once = False

    def fit(self, manual_reset=False):
        if manual_reset:
            self.manual = False
        w, h = max(self.cv.winfo_width(), 100), max(self.cv.winfo_height(), 100)
        src = self.frames + self.src
        xs = [f[1] for f in src] + [0]
        ys = [f[2] for f in src] + [0]
        x0, x1, y0, y1 = min(xs) - 200, max(xs) + 200, min(ys) - 200, max(ys) + 300
        self.sc = max(0.02, min(w / (x1 - x0), h / (y1 - y0), 1.5))
        self.ox = w / 2 - (x0 + x1) / 2 * self.sc
        self.oy = h / 2 + (y0 + y1) / 2 * self.sc
        self.fitted_once = True
        self.draw_all()

    # ---- เล่น
    def replay(self):
        self.sync()
        if len(self.frames) < 2:
            self.info.set("ยังไม่มีเส้นทาง")
            return
        self.queue = [(self.frames, self.steps, 0, len(self.frames) - 1)]
        self.src, self.src_steps, self.pos = self.frames, self.steps, 0.0
        self.paused = False
        self.b_pause.config(text="⏸ หยุด")
        self.draw_dyn()
        self._kick()

    def toggle_pause(self):
        self.paused = not self.paused
        self.b_pause.config(text="▶ เล่นต่อ" if self.paused else "⏸ หยุด")
        if not self.paused:
            self._kick()

    def _kick(self):
        if not self._ticking:
            self._ticking = True
            self.after(int(SIM_DT * 1000), self._tick)

    def _tick(self):
        self._ticking = False
        if self.paused or not self.queue:
            return
        try:
            spd = float(self.spd.get())
        except ValueError:
            spd = 1.0
        src, stp, a, b = self.queue[0]
        self.pos += spd if b >= a else -spd
        if (b >= a and self.pos >= b) or (b < a and self.pos <= b):
            self.pos = float(b)
            self.queue.pop(0)
            if self.queue:
                self.src, self.src_steps, self.pos = self.queue[0][0], self.queue[0][1], float(self.queue[0][2])
            else:
                self.src, self.src_steps = self.frames, self.steps
                self.pos = float(len(self.frames) - 1)
        self.draw_dyn()
        if self.queue:
            self._kick()

    def _scrub(self, v):
        if self._scrubbing or not self.frames:
            return
        self.queue = []
        self.src, self.src_steps = self.frames, self.steps
        self.pos = float(v) * (len(self.frames) - 1)
        self.draw_dyn()

    # ---- เมาส์
    def _wheel(self, e):
        self._zoom(e, 1.15 if e.delta > 0 else 1 / 1.15)

    def _zoom(self, e, k):
        ns = max(0.02, min(8.0, self.sc * k))
        k = ns / self.sc
        self.ox = e.x - (e.x - self.ox) * k
        self.oy = e.y - (e.y - self.oy) * k
        self.sc = ns
        self.manual = True
        self.draw_all()

    def _pan0(self, e):
        self._p = (e.x, e.y)

    def _pan1(self, e):
        self.ox += e.x - self._p[0]
        self.oy += e.y - self._p[1]
        self._p = (e.x, e.y)
        self.manual = True
        self.draw_all()

    # ---- วาด
    def sx(self, x):
        return self.ox + x * self.sc

    def sy(self, y):
        return self.oy - y * self.sc

    def draw_all(self):
        c = self.cv
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 20:
            return
        minor = next((m for m in (10, 20, 50, 100, 200, 500, 1000, 2000) if m * self.sc >= 9), 5000)
        major = minor * 5
        xa, xb = (0 - self.ox) / self.sc, (w - self.ox) / self.sc
        yb, ya = (self.oy - h) / self.sc, self.oy / self.sc
        k = math.floor(xa / minor)
        while k * minor <= xb:
            x = k * minor
            big = x % major == 0
            c.create_line(self.sx(x), 0, self.sx(x), h, fill="#3a4160" if big else "#232838",
                          width=1)
            if big and x != 0:
                c.create_text(self.sx(x) + 2, h - 2, text=str(int(x)), anchor="sw", fill=MUTED,
                              font=("Segoe UI", 7))
            k += 1
        k = math.floor(yb / minor)
        while k * minor <= ya:
            y = k * minor
            big = y % major == 0
            c.create_line(0, self.sy(y), w, self.sy(y), fill="#3a4160" if big else "#232838", width=1)
            if big and y != 0:
                c.create_text(2, self.sy(y) - 1, text=str(int(y)), anchor="sw", fill=MUTED, font=("Segoe UI", 7))
            k += 1
        c.create_line(self.sx(0), 0, self.sx(0), h, fill=GREEN, width=1)       # แกน Y
        c.create_line(0, self.sy(0), w, self.sy(0), fill=SKY, width=1)          # แกน X
        c.create_text(w - 4, 4, text=f"ช่องเล็ก {minor} มม. / เส้นหนา {major} มม.", anchor="ne",
                      fill=MUTED, font=("Segoe UI", 8))
        if self.frames:
            pts = []
            stp = max(1, len(self.frames) // 1500)
            for f in self.frames[::stp]:
                pts += [self.sx(f[1]), self.sy(f[2])]
            if len(pts) >= 4:
                c.create_line(*pts, fill="#5b6385", width=1, dash=(3, 3))            # เส้นทางที่วางแผนไว้
        self.draw_dyn()

    def set_ghost(self, step):
        """เงาลางๆ ของคำสั่งที่ยังไม่ได้กด (เริ่มนับจากจุดที่หุ่นจำลองอยู่ตอนนี้)"""
        self.ghost = None
        if step is not None and self.frames:
            f = self.frames[-1]
            try:
                self.ghost = sim_frames([step], self.app.cfg(), start=(f[1], f[2], f[3]))
            except Exception:
                self.ghost = None
        self.draw_dyn()

    ghost = None

    def _robot(self, f, ghost):
        c = self.cv
        try:
            rb, _ = self.app.read_robot()
            axle = rb["axle"] if rb else 147.0
        except Exception:
            axle = 147.0
        half_w, back, front = axle / 2 + 18, 70.0, 110.0
        r = math.radians(f[3])
        sn, cs = math.sin(r), math.cos(r)

        def tp(lx, ly):                                  # ตำแหน่งในกรอบหุ่น (ขวา+, หน้า+) → จอ
            return (self.sx(f[1] + lx * cs + ly * sn), self.sy(f[2] - lx * sn + ly * cs))

        def poly(pts, fill, outline, width=1):
            kw = dict(dash=(4, 3)) if ghost else {}
            c.create_polygon(*[v for p in pts for v in p], fill=fill, outline=outline, width=width,
                             tags="dyn", **kw)
        body = [tp(-half_w, -back), tp(half_w, -back), tp(half_w, front), tp(-half_w, front)]
        poly(body, "" if ghost else "#2c3350", VIOLET if ghost else SKY, 2)
        for sx_ in (-1, 1):
            wl = [tp(sx_ * half_w, -22), tp(sx_ * (half_w + 8), -22), tp(sx_ * (half_w + 8), 22), tp(sx_ * half_w, 22)]
            poly(wl, "" if ghost else "#e8ebf5", VIOLET if ghost else "")
        nose = [tp(-25, front), tp(25, front), tp(0, front + 35)]
        poly(nose, "" if ghost else GREEN, VIOLET if ghost else "")
        if not ghost:
            c.create_oval(self.sx(f[1]) - 3, self.sy(f[2]) - 3, self.sx(f[1]) + 3, self.sy(f[2]) + 3,
                          fill=RED, outline="", tags="dyn")

    def draw_dyn(self):
        c = self.cv
        c.delete("dyn")
        g = self.ghost
        if g:
            stp = max(1, len(g) // 300)
            pts = []
            for q in g[::stp] + [g[-1]]:
                pts += [self.sx(q[1]), self.sy(q[2])]
            if len(pts) >= 4:
                c.create_line(*pts, fill=VIOLET, width=3, dash=(6, 4), tags="dyn")
            self._robot(g[-1], True)
        src = self.src
        if not src:
            return
        i = max(0, min(int(self.pos), len(src) - 1))
        f = src[i]
        cp = getattr(self.app, "compass", None)
        if cp is not None:
            cp.set_cur(f[3])                             # รูปหุ่น 2 มิติหมุนตามหุ่นจำลองตลอดตอนเคลื่อนที่
        stp = max(1, i // 1200)
        pts = []
        for g in src[:i + 1:stp]:
            pts += [self.sx(g[1]), self.sy(g[2])]
        pts += [self.sx(f[1]), self.sy(f[2])]
        if len(pts) >= 4:
            c.create_line(*pts, fill=AMBER, width=2, tags="dyn")                    # ร่องรอยที่เดินแล้ว
        self._robot(f, False)
        n = len(self.src_steps)
        what = describe(self.src_steps[f[4]]) if 0 <= f[4] < n else "ก่อนเริ่ม"
        self.info.set(f"เวลา {f[0]:.1f} วิ   X {f[1]:.0f}  Y {f[2]:.0f} มม.   ทิศ {f[3] % 360:.0f}°   "
                      f"แขน A {f[5]:.0f}° B {f[6]:.0f}°\nขั้น {max(f[4] + 1, 0)}/{n}: {what}")
        self._scrubbing = True
        self.slider.set(i / max(len(src) - 1, 1))
        self._scrubbing = False


class App:
    def __init__(self, root):
        self.root = root
        apply_theme(root)
        root.title(f"SPIKE Prime Controller v{VERSION}")
        self.uiq = queue.Queue()
        self.ble = Ble(self.log)
        self.ble.on_lost = lambda: self.ui(self.on_disconnected)
        self.ble.on_status = lambda line: self.ui(lambda: self.on_status(line))
        self.active_rb = None        # ค่าหุ่นยนต์ที่ส่งไปใช้กับฮับตอนเชื่อมต่อล่าสุด
        self.st_pending = False
        self.st_sent = 0.0
        self.connected = False
        self.held = set()
        self.state = (0, 0, 0, 0)
        self.playing = False
        self.busy = False            # กำลังทำขั้นตอนในโหมดบันทึกละเอียด
        self.synced = False          # ตำแหน่งหุ่นตรงกับรายการขั้นตอน (นับจากจุดเริ่มต้น)
        self.cancel = threading.Event()
        self.steps = []
        self.rel = {}
        self.code2key = {}
        self.btns = {}
        self.live_widgets = []
        self.proj_name = None       # ชื่อโปรเจกต์ปัจจุบัน (เซฟอัตโนมัติ)
        self.proj_snap = None       # ข้อมูลที่เซฟล่าสุด (ไว้เช็กว่ามีการเปลี่ยน)
        self.hub_file = None
        self.last_saved = None
        self.scanning = False
        self.devices = []
        self.hover_kind = None
        self._gjob = None
        self._build()
        self._tabbars()
        self._relayout()
        self.fade_in()
        self._mini_build()
        self.root.after(300, self.proj_restore)
        self.root.after(15000, self.proj_tick)
        self.root.after(300, self.root.focus_force)      # ให้หน้าต่างหลักได้โฟกัส (ไม่ใช่มินิเทอร์มินัล) เพื่อให้ WASD ทำงาน
        self.root.bind("<Button-1>", self._click_focus, add="+")
        self.ble.on_rx = lambda s: self.ui(lambda: self.mini_write(s, "tx"))
        self.ble.on_tx = lambda l: self.ui(lambda: self.mini_write("> " + l, "tx"))
        root.bind_all("<KeyPress>", self.on_key_press)
        root.bind_all("<KeyRelease>", self.on_key_release)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll()
        root.after(800, self.scan)  # สแกนอัตโนมัติตอนเปิดโปรแกรม
        root.after(500, self.status_loop)

    # ---- ช่วยเหลือ thread
    def ui(self, fn):
        self.uiq.put(fn)

    def poll(self):
        try:
            while True:
                self.uiq.get_nowait()()
        except queue.Empty:
            pass
        self.root.after(50, self.poll)

    def log(self, msg):
        def f():
            self.logbox.config(state="normal")
            self.logbox.insert("end", msg + "\n")
            self.logbox.see("end")
            self.logbox.config(state="disabled")
            self.mini_write(msg, "err" if ("ไม่" in msg or "⚠" in msg) else "log")
        self.ui(f)

    # ---- มินิเทอร์มินัล: หน้าต่างเล็กลอยอยู่ตลอด โชว์สถานะสด + log + คำสั่งที่ส่ง + พิมพ์สั่งฮับได้
    def _mini_build(self):
        w = self.mini
        self.mini_status = tk.StringVar(value="spike@hub:~$ offline")
        tk.Label(w, textvariable=self.mini_status, bg="#10131a", fg=GREEN, anchor="w",
                 font=("Courier", 10, "bold"), padx=8, pady=4).pack(fill="x")
        self.mini_txt = tk.Text(w, bg="#0a0c10", fg="#7ee2b8", font=("Courier", 10), height=7,
                                state="disabled", wrap="word", bd=0, highlightthickness=0, padx=8)
        self.mini_txt.pack(fill="both", expand=True)
        add_scroll(self.mini_txt)
        self.mini_txt.tag_config("tx", foreground=SKY)
        self.mini_txt.tag_config("err", foreground=AMBER)
        self.mini_txt.tag_config("in", foreground=VIOLET)
        self.mini_txt.tag_config("fx", foreground="#4d7a6a")
        self.fx_n = 0
        self.root.after(600, self.mini_fx)
        row = tk.Frame(w, bg="#10131a")
        row.pack(fill="x")
        tk.Label(row, text="$", bg="#10131a", fg=VIOLET, font=("Courier", 11, "bold")).pack(side="left", padx=(8, 2))
        self.mini_in = tk.Entry(row, bg="#10131a", fg="#e8eaf0", insertbackground="#e8eaf0",
                                font=("Courier", 10), bd=0, highlightthickness=0)
        self.mini_in.pack(side="left", fill="x", expand=True, pady=5)
        self.mini_in.bind("<Return>", self.mini_enter)
        self.mini_in.bind("<Escape>", lambda e: self.root.focus_force())
        self.mini_write("SPIKE Prime mini terminal v" + VERSION, "log")
        self.mini_write("พิมพ์คำสั่งฮับได้ เช่น  S 300 0 | TH 90 | MA A 250 90 | ST   (clear = ล้างจอ)", "log")

    FX_PKGS = ("pybricks-core", "bleak", "pybricksdev", "gyro-filter", "drivebase", "motor-pid",
               "hub-bridge", "ble-gatt", "imu-calib", "route-planner", "heading-lock", "arm-servo",
               "usb-hid", "mpy-cross", "nus-uart", "step-recorder")

    def mini_fx(self):
        """เอฟเฟกต์ข้อความวิ่งไม่หยุดแบบตอนติดตั้ง/บูต (ของตกแต่ง สีจาง ไม่ใช่ข้อมูลจริง)"""
        import random
        if self.mini_on and not (self.busy or self.playing or self.held):
            r = random.random()
            pkg = random.choice(self.FX_PKGS)
            self.fx_n += 1
            ver = f"{random.randint(1, 4)}.{random.randint(0, 9)}.{random.randint(0, 20)}"
            if r < 0.3:
                pct = random.randint(5, 100)
                bar = "#" * (pct // 5) + "." * (20 - pct // 5)
                line = f"Downloading {pkg}-{ver}  [{bar}] {pct}%"
            elif r < 0.55:
                line = f"[ OK ] Started {pkg}.service"
            elif r < 0.75:
                line = f"({self.fx_n % 99 + 1}/99) installing {pkg} {ver}"
            elif r < 0.9:
                line = f"resolving {pkg}... {random.randint(1, 40)} deps, {random.randint(10, 900)} KiB"
            else:
                line = f":: loading {pkg} @ 0x{random.randint(0, 0xFFFFFF):06x}"
            self.mini_write(line, "fx")
        self.root.after(random.randint(60, 220) if self.mini_on else 500, self.mini_fx)

    def mini_toggle(self):
        self.mini_on = not self.mini_on
        if self.mini_on:
            self.mini.pack(side="bottom", fill="x", pady=(6, 0), before=self.sim)
        else:
            self.mini.pack_forget()

    def mini_write(self, msg, tag="log"):
        tx = getattr(self, "mini_txt", None)
        if tx is None:
            return
        tx.config(state="normal")
        tx.insert("end", time.strftime("%H:%M:%S ") + msg + "\n", tag)
        if int(tx.index("end-1c").split(".")[0]) > 500:
            tx.delete("1.0", "50.0")
        tx.see("end")
        tx.config(state="disabled")

    def mini_enter(self, _e=None):
        cmd = self.mini_in.get().strip()
        self.mini_in.delete(0, "end")
        if not cmd:
            return
        if cmd == "clear":
            self.mini_txt.config(state="normal")
            self.mini_txt.delete("1.0", "end")
            self.mini_txt.config(state="disabled")
            return
        if not self.connected:
            self.mini_write("ยังไม่ได้เชื่อมต่อฮับ", "err")
            return
        self.ble.send(cmd.upper())

    # ---- แถบแท็บโค้งหลายสี + เอฟเฟกต์ค่อยๆ โผล่ขึ้น
    def _relayout(self):
        """จัดลำดับ pack ใหม่: ส่วนล่าง (ปุ่มหยุด, ตั้งค่า, ค่าจากหุ่น, log) จองที่ก่อน
        เมื่อหน้าต่างเล็กลง ส่วนที่ยืดหยุ่น (แท็บ/รายการ) จะหดแทน ไม่ไปทับหรือจมของสำคัญ"""
        self.estop_w.pack_forget()
        self.estop_w.pack(side="bottom", fill="x", pady=4, before=self.nb)
        self.setf.pack_forget()
        self.setf.pack(side="bottom", fill="x", pady=(4, 0), before=self.nb)
        self.nb.pack_forget()
        self.nb.pack(side="top", fill="both", expand=True)
        self.mf.pack_forget()
        self.logf.pack(side="bottom", fill="x", pady=(4, 0), before=self.rnb)
        self.mf.pack(side="bottom", fill="x", pady=(4, 0), before=self.rnb)
        self.rnb.pack_forget()
        self.rnb.pack(side="top", fill="both", expand=True)
        self.root.minsize(1000, 560)

    def _tabbars(self):
        for nb, colors in ((self.nb, (SKY, GREEN)), (self.rnb, (AMBER, VIOLET, TEAL, ROSE))):
            bar = ttk.Frame(nb.master)
            bar.pack(fill="x", before=nb, pady=(0, 2))
            btns = []

            def sync(_e=None, nb=nb, btns=btns, colors=colors):
                cur = nb.index(nb.select())
                for k, b in enumerate(btns):
                    if k == cur:
                        b.config(bg=colors[k], fg="#14161d", edge=MILK)
                    else:
                        b.config(bg=MILK, fg=colors[k], edge=colors[k])

            for k, tab in enumerate(nb.tabs()):
                b = RButton(bar, text=nb.tab(tab, "text"), command=lambda k=k, nb=nb: nb.select(k))
                b.pack(side="left", padx=3)
                btns.append(b)
            nb.bind("<<NotebookTabChanged>>", lambda e, nb=nb: self.reveal(nb), add="+")
            nb.bind("<<NotebookTabChanged>>", sync, add="+")
            sync()

    def reveal(self, nb, steps=14):
        """ม่านสีพื้นหลังค่อยๆ เลื่อนลง เหมือนข้อความไล่ขึ้นทีละบรรทัดใน terminal"""
        try:
            cover = tk.Frame(nb, bg=BG)
            cover.place(x=0, y=0, relwidth=1, relheight=1)
            cover.lift()
        except Exception:
            return

        def step(i=1):
            if i > steps:
                cover.destroy()
                return
            f = i / steps
            cover.place(x=0, rely=f, relwidth=1, relheight=1 - f)
            self.root.after(18, lambda: step(i + 1))

        step()

    def fade_in(self, steps=12):
        try:
            self.root.attributes("-alpha", 0.0)
        except Exception:
            return

        def step(i=1):
            try:
                self.root.attributes("-alpha", min(1.0, i / steps))
            except Exception:
                return
            if i < steps:
                self.root.after(25, lambda: step(i + 1))

        self.root.after(30, step)
        self.reveal(self.nb)
        self.reveal(self.rnb)

    # ---- สร้างหน้าต่าง
    def _build(self):
        r = self.root
        top = ttk.Frame(r, padding=8)
        top.pack(fill="x")
        self.status = ttk.Label(top, text="● ยังไม่เชื่อมต่อ", foreground=RED)
        self.status.pack(side="left")
        self.battery = BatteryMeter(top)
        self.battery.pack(side="left", padx=(14, 0))
        self.btn_conn = RButton(top, text="เชื่อมต่อฮับ", command=self.toggle_connect, fg=GREEN)
        self.btn_conn.pack(side="right")
        self.btn_scan = RButton(top, text="สแกนหาฮับ", command=self.scan, fg=SKY)
        self.btn_scan.pack(side="right", padx=4)
        RButton(top, text="▣ มินิเทอร์มินัล", command=self.mini_toggle, fg=VIOLET).pack(side="right", padx=4)
        self.hub_var = tk.StringVar()
        self.combo = ttk.Combobox(top, textvariable=self.hub_var, state="readonly",
                                  width=32, values=[])
        self.combo.pack(side="right", padx=4)
        ttk.Label(top, text="ฮับ:").pack(side="right")

        body = self.pw = ttk.PanedWindow(r, orient="horizontal")      # ลากเส้นแบ่งเพื่อปรับความกว้างแต่ละส่วนได้
        body.pack(fill="both", expand=True, padx=4, pady=4)
        left = ttk.Frame(body)
        right = ttk.Frame(body)
        mid = ttk.Frame(body)                            # ตรงกลาง: หุ่นจำลอง (บน) + มินิเทอร์มินัล (ล่าง)
        body.add(left, weight=0)
        body.add(mid, weight=1)
        body.add(right, weight=0)
        self.mini = tk.Frame(mid, bg="#0a0c10")
        self.mini.pack(side="bottom", fill="x", pady=(6, 0))
        self.mini_on = True
        self.sim = Simulator(mid, self)                  # หุ่นจำลองขึ้นตลอดเวลา
        self.sim.pack(side="top", fill="both", expand=True)

        # ---- ซ้าย: แท็บโหมด
        self.nb = ttk.Notebook(left)
        self.nb.pack(fill="x")
        sf1, sf2 = ScrollFrame(self.nb), ScrollFrame(self.nb)
        t1, t2 = sf1.inner, sf2.inner
        self.nb.add(sf1, text="ขับเอง (WASD)")
        self.nb.add(sf2, text="บันทึกละเอียด")
        self.nb.bind("<<NotebookTabChanged>>", self.on_tab)

        def mkbtn(parent, text, key, row, col):
            b = RButton(parent, text=text, width=7, height=2, takefocus=0, bg=MILK, fg=DARK,
                          activebackground=ACCENT, activeforeground="#fff", bd=0,
                          highlightthickness=0, font=("Segoe UI", 12, "bold"))
            b.grid(row=row, column=col, padx=3, pady=3)
            b.bind("<ButtonPress-1>", lambda e, k=key: self.press(k))
            b.bind("<ButtonRelease-1>", lambda e, k=key: self.release_now(k))
            self.btns[key] = b
            self.defbg = b.cget("bg")

        pad = ttk.LabelFrame(t1, text="ขับ (W A S D)", padding=3)
        pad.pack(fill="x")
        mkbtn(pad, "▲ W", "w", 0, 1)
        mkbtn(pad, "◀ A", "a", 1, 0)
        mkbtn(pad, "▼ S", "s", 1, 1)
        mkbtn(pad, "D ▶", "d", 1, 2)

        armf = ttk.LabelFrame(t1, text="แขน", padding=3)
        armf.pack(fill="x", pady=3)
        ttk.Label(armf, text="แขน A").grid(row=0, column=0, columnspan=2)
        mkbtn(armf, "▲ R", "r", 1, 0)
        mkbtn(armf, "▼ F", "f", 1, 1)
        ttk.Label(armf, text="แขน B").grid(row=2, column=0, columnspan=2)
        mkbtn(armf, "▲ T", "t", 3, 0)
        mkbtn(armf, "▼ G", "g", 3, 1)

        # ---- โหมดบันทึกละเอียด (หัวข้อต่อกันด้วยเส้นลายวงจร)
        self.var_dist = tk.StringVar(value="300")
        self.var_turn = tk.StringVar(value="90")
        self.var_arm = tk.StringVar(value="90")
        self.var_xx, self.var_xy = tk.StringVar(value="100"), tk.StringVar(value="200")
        self.var_ax, self.var_ay = tk.StringVar(value="150"), tk.StringVar(value="300")
        self.act = ("turn", self.var_turn)         # ช่องที่แก้ล่าสุด (ไว้โชว์คำอธิบาย/แถบทิศ)

        def ent(parent, var, row, col, w=6):
            e = ttk.Entry(parent, textvariable=var, width=w)
            e.grid(row=row, column=col, padx=2, pady=2)
            self.live_widgets.append(e)

        def lbtn(parent, text, cmd, row, col, w=None):
            b = RButton(parent, text=text, command=cmd, width=w, takefocus=0)
            b.grid(row=row, column=col, padx=2, pady=2)
            self.live_widgets.append(b)

        hs = Section(t2, "ทิศหุ่น", SKY)
        hs.pack(fill="x")
        self.compass = HeadingStrip(hs.inner)
        self.compass.pack(fill="x", pady=(0, 3))
        self.mv_hint = tk.StringVar(value="")
        ttk.Label(hs.inner, textvariable=self.mv_hint, foreground=AMBER, wraplength=270, justify="left"
                  ).pack(anchor="w")

        mv = Section(t2, "เดิน / หัน", GREEN)
        mv.pack(fill="x")
        m = mv.inner
        ent(m, self.var_dist, 0, 0)
        ttk.Label(m, text="มม.", foreground=MUTED).grid(row=0, column=1)
        lbtn(m, "▲ เดิน", lambda: self.live_move(+1), 0, 2)
        lbtn(m, "▼ ถอย", lambda: self.live_move(-1), 0, 3)
        ent(m, self.var_turn, 1, 0)
        ttk.Label(m, text="°", foreground=MUTED).grid(row=1, column=1)
        lbtn(m, "↻ หัน", self.live_turn_to, 1, 2)

        dg = Section(t2, "เฉียง (แล้วหันกลับ)", AMBER)
        dg.pack(fill="x")
        d = dg.inner
        ttk.Label(d, text="X").grid(row=0, column=0)
        ent(d, self.var_xx, 0, 1, 5)
        ttk.Label(d, text="Y").grid(row=0, column=2)
        ent(d, self.var_xy, 0, 3, 5)
        lbtn(d, "ไป ⇢", lambda: self.live_displace(3), 0, 4)
        ttk.Label(d, text="X ขวา+  Y หน้า+ (ตามหุ่น)", foreground=MUTED).grid(row=1, column=0, columnspan=5, sticky="w")

        ap = Section(t2, "โค้ง", VIOLET)
        ap.pack(fill="x")
        q = ap.inner
        ttk.Label(q, text="X").grid(row=0, column=0)
        ent(q, self.var_ax, 0, 1, 5)
        ttk.Label(q, text="Y").grid(row=0, column=2)
        ent(q, self.var_ay, 0, 3, 5)
        lbtn(q, "โค้ง ⤴", self.live_arc, 0, 4)

        for v in (self.var_dist, self.var_turn, self.var_xx, self.var_xy, self.var_ax, self.var_ay):
            v.trace_add("write", lambda *a, v=v: self._touch(v))
        self.update_hint()
        for ch in m.winfo_children():                    # เงาหุ่นตามช่องที่เมาส์อยู่
            gi = ch.grid_info()
            kind = "turn" if gi["row"] == 1 else ("back" if gi["column"] == 3 else "fwd")
            self.hover_bind(ch, kind)
        for ch in d.winfo_children():
            self.hover_bind(ch, "xy")
        for ch in q.winfo_children():
            self.hover_bind(ch, "arc")

        af = Section(t2, "แขน", TEAL)
        af.pack(fill="x")
        r_ = af.inner
        ttk.Label(r_, text="A").grid(row=0, column=0)
        lbtn(r_, "▲ ยก", lambda: self.live_arm("A", +1), 0, 1)
        lbtn(r_, "▼ ลด", lambda: self.live_arm("A", -1), 0, 2)
        ttk.Label(r_, text="B").grid(row=1, column=0)
        lbtn(r_, "▲ ยก", lambda: self.live_arm("B", +1), 1, 1)
        lbtn(r_, "▼ ลด", lambda: self.live_arm("B", -1), 1, 2)
        e = ttk.Entry(r_, textvariable=self.var_arm, width=6)
        e.grid(row=0, column=3, rowspan=2, padx=(8, 2))
        self.live_widgets.append(e)
        ttk.Label(r_, text="°", foreground=MUTED).grid(row=0, column=4, rowspan=2)

        sv = Section(t2, "บันทึกลงหุ่น", ROSE, last=True)
        sv.pack(fill="x")
        z = sv.inner
        ttk.Label(z, text="ช่อง").grid(row=0, column=0)
        self.slot_var = tk.StringVar(value="2")
        ttk.Combobox(z, textvariable=self.slot_var, values=["1", "2", "3", "4", "5"], width=3,
                     state="readonly").grid(row=0, column=1, padx=4)
        lbtn(z, "บันทึก", self.save_to_robot, 0, 2)
        self.b_resume = RButton(z, text="กลับไปควบคุมสด", command=self.resume_live)
        self.b_resume.grid(row=1, column=0, columnspan=3, pady=(3, 0), sticky="w")
        self.b_resume.state(["disabled"])

        # ---- ซ้าย (ใช้ร่วมกัน): ตั้งค่า
        setf = self.setf = ttk.LabelFrame(left, text="ตั้งค่า", padding=3)
        setf.pack(fill="x", pady=(4, 0))
        self.v_drive = tk.IntVar(value=200)
        self.v_turn = tk.IntVar(value=90)
        self.v_arm = tk.IntVar(value=250)
        self.inv_a = tk.BooleanVar(value=False)
        self.inv_b = tk.BooleanVar(value=False)
        for label, var, lo, hi in (("ความเร็วเดิน (มม./วิ)", self.v_drive, 50, 500),
                                   ("ความเร็วเลี้ยว (องศา/วิ)", self.v_turn, 30, 200),
                                   ("ความเร็วแขน (องศา/วิ)", self.v_arm, 50, 600)):
            row = ttk.Frame(setf)
            row.pack(fill="x", pady=(2, 0))
            ttk.Label(row, text=label).pack(side="left")
            vl = tk.StringVar(value=str(var.get()))
            var.trace_add("write", lambda *a, v=var, o=vl: o.set(str(int(round(float(v.get()))))))
            ttk.Label(row, textvariable=vl, foreground=GREEN,
                      font=("Segoe UI", 12, "bold")).pack(side="right")
            s = ttk.Scale(setf, variable=var, from_=lo, to=hi, orient="horizontal",
                          length=220, takefocus=0, style="Fat.Horizontal.TScale")
            s.pack(fill="x", pady=(0, 4))
            s.bind("<ButtonRelease-1>", lambda e: self.send_cfg())
        ttk.Checkbutton(setf, text="กลับทิศแขน A", variable=self.inv_a,
                        takefocus=0).pack(anchor="w")
        ttk.Checkbutton(setf, text="กลับทิศแขน B", variable=self.inv_b,
                        takefocus=0).pack(anchor="w")

        estop = self.estop_w = RButton(left, text="หยุดฉุกเฉิน (Space)", bg="#a8525d", fg="white", bd=0, pady=8,
                          activebackground="#ff8591", font=("Segoe UI", 11, "bold"), takefocus=0, command=self.estop)
        estop.pack(fill="x", pady=4)

        # ---- ขวา: รายการขั้นตอน
        self.rnb = ttk.Notebook(right)
        self.rnb.pack(fill="both", expand=True)
        tp = ttk.Frame(self.rnb, padding=4)
        tc = ttk.Frame(self.rnb, padding=4)
        tr = ttk.Frame(self.rnb, padding=4)
        tcalc = ttk.Frame(self.rnb, padding=8)
        self.rnb.add(tp, text="เส้นทาง")
        self.rnb.add(tc, text="โค้ด Python")
        self.rnb.add(tr, text="ค่าหุ่นยนต์")
        self.rnb.add(tcalc, text="เครื่องคิดเลข")

        self.build_calculator(tcalc)
        rec = tp
        row = ttk.Frame(rec)
        row.pack(fill="x")
        self.b_play = RButton(row, text="▶ เล่น", command=self.play)
        self.b_stop = RButton(row, text="■ หยุดเล่น", command=self.estop)
        for b in (self.b_play, self.b_stop):
            b.pack(side="left", padx=2)
        ttk.Label(row, text="กี่รอบ:").pack(side="left", padx=(8, 2))
        self.loops = tk.IntVar(value=1)
        ttk.Spinbox(row, from_=1, to=50, width=4, textvariable=self.loops).pack(side="left")

        row2 = ttk.Frame(rec)                       # ปุ่มโปรเจกต์/ไฟล์ อยู่ใต้ปุ่มเล่น เห็นตลอด
        row2.pack(fill="x", pady=(4, 0))
        RButton(row2, text="＋ โปรเจกต์ใหม่", command=self.proj_new, fg=GREEN).pack(side="left", padx=2)
        RButton(row2, text="โปรเจกต์...", command=self.proj_window, fg=SKY).pack(side="left", padx=2)
        RButton(row2, text="เซฟ...", command=self.save).pack(side="left", padx=2)
        RButton(row2, text="ลบขั้น", command=self.del_step).pack(side="left", padx=2)
        RButton(row2, text="ล้าง", command=self.clear).pack(side="left", padx=2)

        self.lb = tk.Listbox(rec, height=4, exportselection=False, selectmode="extended")
        self.lb.pack(fill="both", expand=True, pady=3)
        add_scroll(self.lb)
        self.lb.bind("<<ListboxSelect>>", self.on_select)
        self.lb.bind("<Control-a>", self.select_all)
        self.drag = None
        self.lb.bind("<ButtonPress-1>", self.drag_start, add="+")
        self.lb.bind("<B1-Motion>", self.drag_move)
        self.lb.bind("<ButtonRelease-1>", self.drag_end, add="+")

        edsec = Section(rec, "แก้ขั้นที่เลือก", AMBER)
        edsec.pack(fill="x", pady=(4, 0))
        ed = edsec.inner
        self.edit_var = tk.StringVar()
        e = ttk.Entry(ed, textvariable=self.edit_var, width=8)
        e.pack(side="left", padx=2)
        b1 = RButton(ed, text="ปรับค่า", command=self.apply_edit, takefocus=0)
        b2 = RButton(ed, text="− น้อยลง", command=lambda: self.nudge(-1), takefocus=0)
        b3 = RButton(ed, text="+ มากขึ้น", command=lambda: self.nudge(+1), takefocus=0)
        for b in (b1, b2, b3):
            b.pack(side="left", padx=2)
        self.live_widgets.extend([e, b1, b2, b3])

        spsec = Section(rec, "ความเร็ว (Ctrl/Shift+คลิก เลือกหลายขั้น)", SKY)
        spsec.pack(fill="x", pady=(4, 0))
        spf = spsec.inner
        self.pv = {k: tk.StringVar() for k in ("v", "s", "p0", "p1")}
        self.pv["p0"].set("0")
        self.pv["p1"].set("0")
        self.ramp = RampSlider(spf, self.pv["p0"], self.pv["p1"],
                               on_release=lambda: self.apply_speed(only=("p0", "p1"), quiet=True))
        self.ramp.grid(row=2, column=0, columnspan=6, sticky="ew")
        spf.columnconfigure(5, weight=1)
        ttk.Label(spf, text="ความเร็วปกติ").grid(row=1, column=0, sticky="w", pady=(0, 4))
        ee = ttk.Entry(spf, textvariable=self.pv["v"], width=6)
        ee.grid(row=1, column=1, padx=2, pady=(0, 4))
        self.live_widgets.append(ee)
        ttk.Label(spf, text="ช่วงเบาเหลือ").grid(row=1, column=2, sticky="e", padx=(8, 0), pady=(0, 4))
        ee = ttk.Entry(spf, textvariable=self.pv["s"], width=5)
        ee.grid(row=1, column=3, padx=2, pady=(0, 4))
        self.live_widgets.append(ee)
        ttk.Label(spf, text="%", foreground=MUTED).grid(row=1, column=4, sticky="w", pady=(0, 4))
        bs = ttk.Frame(spf)
        bs.grid(row=0, column=0, columnspan=6, sticky="w", pady=(0, 4))
        for text, cmd in (("✔ บันทึกความเร็ว", self.apply_speed), ("ล้างความเร็ว", lambda: self.apply_speed(True)),
                          ("เลือกทั้งหมด", self.select_all)):
            bb = RButton(bs, text=text, command=cmd, takefocus=0)
            bb.pack(side="left", padx=2)
            self.live_widgets.append(bb)
        self.sp_state = tk.StringVar()
        ttk.Label(bs, textvariable=self.sp_state, foreground=GREEN).pack(side="left", padx=6)
        ttk.Label(spf, text="ลากจุดบนเส้นโค้ง (บันทึกอัตโนมัติตอนปล่อย) หรือกดปุ่มบันทึก", foreground=MUTED
                  ).grid(row=3, column=0, columnspan=6, sticky="w")


        # ---- แท็บโค้ด Python
        self.code_str = ""
        self.code_text = tk.Text(tc, height=9, width=46, wrap="none", font=("Courier", 10))
        self.code_text.pack(fill="both", expand=True)
        add_scroll(self.code_text, h=True)
        crow = ttk.Frame(tc)
        crow.pack(fill="x", pady=(6, 0))
        RButton(crow, text="คัดลอกโค้ด", command=self.copy_code, takefocus=0).pack(side="left", padx=2)
        RButton(crow, text="เซฟเป็น .py...", command=self.save_code, takefocus=0).pack(side="left", padx=2)
        self.rel_turn = tk.BooleanVar(value=False)
        ttk.Checkbutton(crow, text="หันแบบ robot.turn(องศา) (อ่านง่าย แต่คลาดเคลื่อนสะสม)",
                        variable=self.rel_turn, command=self.refresh_code,
                        takefocus=0).pack(side="left", padx=8)

        # ---- แท็บค่าหุ่นยนต์
        rv = {k: (tk.BooleanVar(value=v) if isinstance(v, bool) else tk.StringVar(value=v))
              for k, v in DEFAULT_ROBOT.items()}
        self.rb_vars = rv
        self.load_robot_config()
        form = ttk.Frame(tr)
        form.pack(fill="x")
        rows = (("ล้อซ้าย: พอร์ต", "left_port", "left_rev", "กลับทิศมอเตอร์"),
                ("ล้อขวา: พอร์ต", "right_port", "right_rev", "กลับทิศมอเตอร์"),
                ("แขน A: พอร์ต", "a_port", None, None),
                ("แขน B: พอร์ต", "b_port", None, None))
        for i, (label, pk, rk, rlabel) in enumerate(rows):
            ttk.Label(form, text=label).grid(row=i, column=0, sticky="w", pady=3)
            ttk.Combobox(form, textvariable=rv[pk], values=list("ABCDEF"), width=4,
                         state="readonly").grid(row=i, column=1, padx=6)
            if rk:
                ttk.Checkbutton(form, text=rlabel, variable=rv[rk],
                                takefocus=0).grid(row=i, column=2, sticky="w")
        for j, (label, key) in enumerate((("เส้นผ่านศูนย์กลางล้อ (มม.)", "wheel"),
                                          ("ระยะห่างล้อซ้าย-ขวา axle track (มม.)", "axle"))):
            ttk.Label(form, text=label).grid(row=4 + j, column=0, sticky="w", pady=3)
            ttk.Entry(form, textvariable=rv[key], width=8).grid(row=4 + j, column=1, padx=6)
        RButton(tr, text="คืนค่าเริ่มต้น", command=self.reset_robot, takefocus=0).pack(
            anchor="w", pady=(8, 2))
        ttk.Label(tr, justify="left",
                  text="• ค่าเหล่านี้ใช้สร้างโค้ด Python ในแท็บ 'โค้ด Python' ทันที\n"
                       "• และส่งไปใช้กับหุ่นตอนกด 'เชื่อมต่อฮับ'\n"
                       "  (ถ้าเปลี่ยนตอนเชื่อมต่ออยู่ ต้องตัดการเชื่อมต่อแล้วเชื่อมต่อใหม่)\n"
                       "• ความเร็วเดิน/เลี้ยว/แขน ใช้ค่าจากแถบเลื่อนด้านซ้าย"
                  ).pack(anchor="w", pady=4)
        self.rb_note = tk.StringVar(value="")
        ttk.Label(tr, textvariable=self.rb_note, foreground=AMBER).pack(anchor="w")

        # ---- ค่าจากหุ่น (องศามอเตอร์)
        mf = ttk.LabelFrame(right, text="ค่าจากหุ่น (อัปเดตสดขณะเชื่อมต่อ)", padding=4)
        mf.pack(fill="x", pady=(4, 0))
        self.mvars = {}
        for i, (key, label, unit) in enumerate((("hd", "ทิศหุ่น (Gyro)", "°"),
                                                ("lw", "มอเตอร์ล้อซ้าย", "°"),
                                                ("rw", "มอเตอร์ล้อขวา", "°"),
                                                ("aa", "มอเตอร์แขน A", "°"),
                                                ("ab", "มอเตอร์แขน B", "°"),
                                                ("ds", "ระยะรวม", " มม."))):
            var = tk.StringVar(value="-")
            self.mvars[key] = (var, unit)
            Gauge(mf, var, label).grid(row=0, column=i, padx=4, pady=2)
        ttk.Label(mf, text="ทิศหุ่นวัดจากจุดอ้างอิง Gyro; องศามอเตอร์เป็นค่าที่เพลามอเตอร์รายงาน",
                  foreground=MUTED).grid(row=1, column=0, columnspan=6, sticky="w", padx=6, pady=(2, 0))

        # โค้ด Python อัปเดตเองเมื่อค่าเปลี่ยน
        for var in list(rv.values()) + [self.v_drive, self.v_turn, self.v_arm]:
            var.trace_add("write", self.on_robot_change)

        self.logf = ttk.Frame(right)
        self.logbox = tk.Text(self.logf, height=3, state="disabled")
        self.logbox.pack(fill="both", expand=True)
        add_scroll(self.logbox)
        self.mf = mf
        self.log(f"SPIKE Prime Controller เวอร์ชัน {VERSION}")
        self.log("เปิดฮับ (ไฟ Bluetooth กะพริบ) แล้วเลือกฮับจากรายการ ถ้าไม่เจอกด 'สแกนหาฮับ'")
        self.refresh_code()

    # ---- ค่าหุ่นยนต์ / โค้ด Python / ค่ามอเตอร์
    def build_calculator(self, parent):
        """สร้างเครื่องคิดเลขพื้นฐานในแท็บแยก"""
        self.calc_expr = tk.StringVar(value="")
        display = ttk.Entry(parent, textvariable=self.calc_expr, font=("Courier", 20), justify="right")
        display.pack(fill="x", pady=(4, 10), ipady=4)
        grid = ttk.Frame(parent); grid.pack(fill="both", expand=True)
        keys = [("7", "8", "9", "÷"), ("4", "5", "6", "×"),
                ("1", "2", "3", "−"), ("0", ".", "(", "+"),
                (")", "%", "⌫", "C"), ("=", "//", "**", "/")]
        for r, row in enumerate(keys):
            for col, key in enumerate(row):
                RButton(grid, text=key, command=lambda k=key: self.calc_press(k)).grid(
                    row=r, column=col, sticky="nsew", padx=3, pady=3, ipadx=4, ipady=4)
        for col in range(4): grid.columnconfigure(col, weight=1)
        for row in range(len(keys)): grid.rowconfigure(row, weight=1)
        ttk.Label(parent, text="รองรับ +  −  ×  ÷  %  //  **  และวงเล็บ").pack(anchor="w", pady=3)

    def calc_press(self, key):
        expr = self.calc_expr.get()
        if key == "C": self.calc_expr.set("")
        elif key == "⌫": self.calc_expr.set(expr[:-1])
        elif key == "=":
            try:
                normalized = expr.replace("×", "*").replace("÷", "/").replace("−", "-")
                self.calc_expr.set(str(calculate_expression(normalized)))
            except ZeroDivisionError: self.calc_expr.set("หารด้วยศูนย์ไม่ได้")
            except Exception: self.calc_expr.set("นิพจน์ไม่ถูกต้อง")
        else:
            if expr in ("หารด้วยศูนย์ไม่ได้", "นิพจน์ไม่ถูกต้อง"): expr = ""
            self.calc_expr.set(expr + key)

    def load_robot_config(self):
        try:
            saved = json.loads(ROBOT_FILE.read_text(encoding="utf-8"))
        except Exception:
            return
        for k, var in self.rb_vars.items():
            if k in saved:
                try:
                    var.set(saved[k])
                except Exception:
                    pass

    def save_robot_config(self):
        try:
            data = {k: v.get() for k, v in self.rb_vars.items()}
            ROBOT_FILE.write_text(json.dumps(data), encoding="utf-8")
        except Exception:
            pass

    def reset_robot(self):
        for k, v in DEFAULT_ROBOT.items():
            self.rb_vars[k].set(v)

    def read_robot(self):
        """อ่านค่าหุ่นยนต์จากฟอร์ม คืน (dict, None) หรือ (None, ข้อความ error)"""
        rv = self.rb_vars
        try:
            rb = {"left_port": rv["left_port"].get().strip().upper(),
                  "right_port": rv["right_port"].get().strip().upper(),
                  "a_port": rv["a_port"].get().strip().upper(),
                  "b_port": rv["b_port"].get().strip().upper(),
                  "left_rev": bool(rv["left_rev"].get()),
                  "right_rev": bool(rv["right_rev"].get()),
                  "wheel": float(str(rv["wheel"].get()).strip()),
                  "axle": float(str(rv["axle"].get()).strip())}
        except ValueError:
            return None, "เส้นผ่านศูนย์กลางล้อ / ระยะห่างล้อ ต้องเป็นตัวเลข"
        err = validate_robot(rb)
        return (None, err) if err else (rb, None)

    def on_robot_change(self, *_):
        self.refresh_code()
        rb, _err = self.read_robot()
        if self.connected and self.active_rb is not None and rb != self.active_rb:
            self.rb_note.set("⚠ เปลี่ยนค่าแล้ว: ตัดการเชื่อมต่อแล้วเชื่อมต่อใหม่ จึงจะมีผลกับหุ่น")
        else:
            self.rb_note.set("")

    def refresh_code(self, *_):
        rb, err = self.read_robot()
        if err:
            code = f"# ⚠ {err}\n# แก้ค่าในแท็บ 'ค่าหุ่นยนต์' แล้วโค้ดจะอัปเดตให้เอง\n"
        else:
            code = generate_code(self.steps, rb, self.cfg(), self.rel_turn.get())
        self.code_str = code
        y = self.code_text.yview()[0]
        self.code_text.config(state="normal")
        self.code_text.delete("1.0", "end")
        self.code_text.insert("1.0", code)
        self.code_text.config(state="disabled")
        self.code_text.yview_moveto(y)

    def copy_code(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.code_str)
        self.log("คัดลอกโค้ดแล้ว (วางในโปรแกรมที่ต้องการได้เลย)")

    def save_code(self):
        f = filedialog.asksaveasfilename(defaultextension=".py", initialfile="my_robot.py",
                                         initialdir=str(DEFAULT_SAVE.parent))
        if f:
            Path(f).write_text(self.code_str, encoding="utf-8")
            self.log(f"เซฟโค้ดแล้ว: {f}")

    def on_status(self, line):
        """ST ล้อซ้าย ล้อขวา แขนA แขนB ทิศ ระยะรวม"""
        try:
            allv = [int(float(x)) for x in line.split()[1:9]]
        except ValueError:
            return
        vals = allv[:6]
        if len(allv) >= 8:                               # ฮับรุ่นใหม่ส่งแรงดัน/กระแสแบตมาด้วย
            self.battery.set(allv[6], allv[7])
            p = BatteryMeter.percent(allv[6]) if allv[6] > 1000 else 100
            if p <= 15 and not self.battery.warned:
                self.battery.warned = True
                self.log(f"⚠ แบตฮับเหลือประมาณ {p}% ควรชาร์จ")
            elif p > 25:
                self.battery.warned = False
        if len(vals) == 6:
            for (var, unit), v in zip(self.mvars.values(), vals):
                var.set(f"{v}{unit}")
            lw, rw, aa, ab, hd, ds = vals
            bat = f" | batt {BatteryMeter.percent(allv[6])}%" if len(allv) >= 8 and allv[6] > 1000 else ""
            self.mini_status.set(f"spike@hub:~$ ● online | heading {hd}° | L {lw}° R {rw}° | "
                                 f"A {aa}° B {ab}° | dist {ds}mm{bat}")
        self.st_pending = False

    def status_loop(self):
        """อ่านค่าทิศหุ่นและองศามอเตอร์สดทุกประมาณครึ่งวินาที"""
        now = time.monotonic()
        if self.connected and (not self.st_pending or now - self.st_sent > 1.5):
            self.st_pending = True
            self.st_sent = now
            self.ble.send("ST")
        self.root.after(500, self.status_loop)

    def mode(self):
        """0 = ขับเอง (WASD), 1 = บันทึกละเอียด"""
        try:
            return self.nb.index(self.nb.select())
        except Exception:
            return 0

    def on_tab(self, _e=None):
        self.held.clear()
        self.refresh_keys()
        if self.connected:
            self.apply_state((0, 0, 0, 0))

    # ---- สแกน / เชื่อมต่อ
    def scan(self):
        if self.scanning or self.connected:
            return
        self.scanning = True
        self.btn_scan.config(state="disabled", text="กำลังสแกน...")
        self.btn_conn.config(state="disabled")
        self.log("กำลังสแกนหาฮับ Pybricks (5 วินาที)...")
        self.ble.scan(lambda err, res: self.ui(lambda: self.on_scanned(err, res)))

    def on_scanned(self, err, res):
        self.scanning = False
        self.btn_scan.config(state="normal", text="สแกนหาฮับ")
        self.btn_conn.config(state="normal")
        if err:
            self.log(f"สแกนไม่สำเร็จ: {err}")
            self.log("ถ้าขึ้น InProgress/Failed ให้รัน: sudo systemctl restart bluetooth")
            return
        self.devices = res
        names = [f"{n}  ({d.address}, {rssi} dBm)" for n, d, rssi in res]
        self.combo["values"] = names
        if names:
            self.combo.current(0)
            self.log(f"เจอฮับ {len(names)} ตัว เลือกจากรายการแล้วกด 'เชื่อมต่อฮับ'")
        else:
            self.hub_var.set("")
            self.log("ไม่เจอฮับ: เช็กว่าเปิดฮับ ไฟ Bluetooth กะพริบ และไม่ได้ต่อกับแอปอื่นอยู่ แล้วสแกนใหม่")

    def toggle_connect(self):
        if not self.connected:
            i = self.combo.current()
            if i < 0 or i >= len(self.devices):
                self.log("ยังไม่ได้เลือกฮับ: กด 'สแกนหาฮับ' ก่อน")
                return
            device = self.devices[i][1]
            rb, err = self.read_robot()
            if err:
                self.log(f"ค่าหุ่นยนต์ไม่ถูกต้อง: {err} (แก้ในแท็บ 'ค่าหุ่นยนต์')")
                return
            try:
                hub_file = make_hub_file(rb)
            except Exception as e:
                self.log(f"เตรียมโปรแกรมฮับไม่สำเร็จ: {e}")
                return
            self.active_rb = dict(rb)
            self.hub_file = hub_file
            self.save_robot_config()
            self.btn_conn.config(state="disabled", text="กำลังเชื่อมต่อ...")
            self.btn_scan.config(state="disabled")
            self.ble.connect(device, hub_file,
                             lambda err: self.ui(lambda: self.on_connected(err)))
        else:
            self.estop()
            self.ble.disconnect(lambda err: self.ui(self.on_disconnected))

    def on_connected(self, err):
        if err:
            self.log(f"เชื่อมต่อไม่สำเร็จ: {err}")
            self.btn_conn.config(state="normal", text="เชื่อมต่อฮับ")
            self.btn_scan.config(state="normal")
            return
        self.connected = True
        self.synced = False
        self.status.config(text="● เชื่อมต่อแล้ว", foreground=GREEN)
        self.btn_conn.config(state="normal", text="ตัดการเชื่อมต่อ")
        self.send_cfg()
        self.log("พร้อมใช้งาน (วางหุ่นนิ่งๆ ตอนเริ่ม เพื่อให้ gyro แม่น)")

    # ---- บันทึกโปรแกรมลงช่องของฮับ
    def save_to_robot(self):
        if not self.can_act():
            return
        if not self.steps:
            self.log("ยังไม่มีขั้นตอนให้บันทึก")
            return
        rb, err = self.read_robot()
        if err:
            self.log(f"ค่าหุ่นยนต์ไม่ถูกต้อง: {err}")
            return
        n = int(self.slot_var.get())
        if not messagebox.askokcancel(
                "บันทึกลงหุ่นยนต์",
                f"จะบันทึกโปรแกรม {len(self.steps)} ขั้นตอนลงช่อง {n} ของฮับ (ทับของเดิมในช่องนั้น)\n\n"
                "โปรแกรมควบคุมสดจะหยุดชั่วคราว หลังบันทึกเสร็จกด 'กลับไปควบคุมสด'"):
            return
        code = generate_code(self.steps, rb, self.cfg(), False)
        path = Path(tempfile.gettempdir()) / f"spike_slot{n}.py"
        path.write_text(code, encoding="utf-8")
        self.estop()
        self.busy = True
        self.set_live_state(False)
        self.log("กำลังหยุดโปรแกรมควบคุมสดบนฮับ...")
        self.ble.pause(lambda e: self.ui(lambda: self._slot_select(n, path, e)))

    def _slot_select(self, n, path, err):
        if err:
            self.log(f"หยุดโปรแกรมบนฮับไม่สำเร็จ: {err}")
        self.b_resume.state(["!disabled"])
        sel, _tot = self.ble.slot_info()
        if sel != n:
            if not messagebox.askokcancel(
                    f"เลือกช่อง {n} บนฮับ",
                    f"กดปุ่มซ้าย/ขวาบนฮับ ให้ไฟแสดงเลข {n}\n(ตอนนี้ฮับอยู่ช่อง {sel if sel else '?'})\nแล้วกด OK"):
                self.log("ยกเลิกการบันทึก (กด 'กลับไปควบคุมสด' เพื่อกลับ)")
                self.busy = False
                return
            sel, _tot = self.ble.slot_info()
            if sel is not None and sel != n and not messagebox.askyesno(
                    "ช่องไม่ตรง",
                    f"ระบบยังเห็นว่าฮับอยู่ช่อง {sel} แต่ต้องการลงช่อง {n}\n"
                    f"ยืนยันว่าฮับแสดงเลข {n} แล้วจริงๆ ใช่ไหม?"):
                self.log("ยกเลิกการบันทึก (กด 'กลับไปควบคุมสด' เพื่อกลับ)")
                self.busy = False
                return
        self.log(f"กำลังดาวน์โหลดลงช่อง {n}...")
        self.ble.download(path, lambda e: self.ui(lambda: self._slot_done(n, e)))

    def _slot_done(self, n, err):
        self.busy = False
        if err:
            self.log(f"บันทึกไม่สำเร็จ: {err}")
            return
        self.last_saved = n
        self.log(f"บันทึกลงช่อง {n} แล้ว: เลือกช่อง {n} บนฮับ แล้วกดปุ่มกลางบนฮับเพื่อรันโปรแกรม")

    def resume_live(self):
        if self.busy or self.playing:
            return
        sel, _tot = self.ble.slot_info()
        if self.last_saved is not None and sel in (None, self.last_saved):
            if not messagebox.askokcancel(
                    "เลือกช่องสำหรับควบคุมสด",
                    f"ช่อง {self.last_saved} เพิ่งบันทึกโปรแกรมไว้ ถ้าควบคุมสดในช่องนี้จะทับโปรแกรมนั้น\n"
                    "กดปุ่มซ้าย/ขวาบนฮับไปช่องอื่นก่อน แล้วกด OK (หรือกด Cancel เพื่อยกเลิก)"):
                return
            sel, _tot = self.ble.slot_info()
            if sel == self.last_saved and not messagebox.askyesno(
                    "ยืนยันทับ", f"ฮับยังอยู่ช่อง {sel} ต้องการทับโปรแกรมที่บันทึกไว้ในช่องนี้จริงๆ ใช่ไหม?"):
                return
        self.busy = True
        self.log("กำลังส่งโปรแกรมควบคุมสดกลับไปที่ฮับ...")
        self.ble.resume(self.hub_file, lambda e: self.ui(lambda: self._resumed(e)))

    def _resumed(self, err):
        self.busy = False
        if err:
            self.log(f"กลับไปควบคุมสดไม่สำเร็จ: {err}")
            return
        self.b_resume.state(["disabled"])
        self.synced = False
        self.set_live_state(True)
        self.send_cfg()
        self.log("กลับมาควบคุมสดแล้ว")

    def on_disconnected(self):
        self.connected = False
        self.synced = False
        self.cancel.set()
        self.st_pending = False
        for var, _unit in self.mvars.values():
            var.set("-")
        self.rb_note.set("")
        self.status.config(text="● ยังไม่เชื่อมต่อ", foreground=RED)
        self.mini_status.set("spike@hub:~$ offline")
        self.battery.set(None)
        self.btn_conn.config(state="normal", text="เชื่อมต่อฮับ")
        self.btn_scan.config(state="normal")
        self.log("ตัดการเชื่อมต่อแล้ว (สแกนใหม่เพื่อเชื่อมต่ออีกครั้ง)")
        self.root.after(1500, self.scan)

    def cfg(self):
        LAST_CFG.update(v=self.v_drive.get(), w=self.v_turn.get())
        return {"v": self.v_drive.get(), "w": self.v_turn.get(), "arm": self.v_arm.get(),
                "inv_a": self.inv_a.get(), "inv_b": self.inv_b.get()}

    def send_cfg(self):
        if self.connected:
            c = self.cfg()
            self.ble.send(f"CFG {c['v']} {c['w']}")

    # ---- โหมดขับเอง: ปุ่ม
    def resolve(self, e):
        k = (e.keysym or "").lower()
        if k in KEYS or k == "space":
            return k
        return THAI.get(e.char)

    def _click_focus(self, e):
        """คลิกที่ว่างในหน้าต่างหลัก = คืนโฟกัสให้หน้าต่าง เพื่อให้ปุ่ม WASD ทำงาน"""
        if e.widget.winfo_class() not in ("Entry", "TEntry", "Spinbox", "TSpinbox", "TCombobox", "Text"):
            self.root.focus_set()

    def on_key_press(self, e):
        if e.widget.winfo_class() in ("Entry", "TEntry", "Spinbox", "TSpinbox", "TCombobox", "Text"):
            return
        k = self.resolve(e)
        if not k:
            return
        self.code2key[e.keycode] = k
        if k == "space":
            self.estop()
            return
        if k in self.rel:                      # auto-repeat
            self.root.after_cancel(self.rel.pop(k))
        self.press(k)

    def on_key_release(self, e):
        k = self.code2key.get(e.keycode) or self.resolve(e)
        if k in KEYS:
            if k in self.rel:
                self.root.after_cancel(self.rel[k])
            self.rel[k] = self.root.after(RELEASE_DEBOUNCE_MS, lambda k=k: self._do_release(k))

    def _do_release(self, k):
        self.rel.pop(k, None)
        self.release_now(k)

    def press(self, k):
        if self.mode() != 0 or self.playing or self.busy or k in self.held:
            return
        if not self.connected:
            self.log("ยังไม่ได้เชื่อมต่อฮับ")
            return
        self.held.add(k)
        self.refresh_keys()
        self.apply_state(self.target_state())

    def release_now(self, k):
        if k in self.held:
            self.held.discard(k)
            self.refresh_keys()
            if not self.playing:
                self.apply_state(self.target_state())

    def refresh_keys(self):
        for k, b in self.btns.items():
            b.config(bg=GREEN if k in self.held else MILK, fg="#14161d" if k in self.held else DARK,
                     relief="flat")

    def target_state(self):
        h, c = self.held, self.cfg()
        v = c["v"] * (("w" in h) - ("s" in h))
        w = c["w"] * (("d" in h) - ("a" in h))
        a = c["arm"] * (-1 if c["inv_a"] else 1) * (("r" in h) - ("f" in h))
        b = c["arm"] * (-1 if c["inv_b"] else 1) * (("t" in h) - ("g" in h))
        return (v, w, a, b)

    def apply_state(self, new):
        old = self.state
        if new == old:
            return
        if new != (0, 0, 0, 0):
            self.synced = False                # ขับเองแล้ว ตำแหน่งหุ่นไม่ตรงกับรายการอีกต่อไป
        if new[:2] != old[:2]:
            self.ble.send(f"V {new[0]} {new[1]}")
        if new[2] != old[2]:
            self.ble.send(f"ARM A {new[2]}")
        if new[3] != old[3]:
            self.ble.send(f"ARM B {new[3]}")
        self.state = new

    # ---- โหมดบันทึกละเอียด
    def set_live_state(self, enabled):
        st = "normal" if enabled else "disabled"
        for w in self.live_widgets:
            try:
                w.config(state=st)
            except Exception:
                pass

    def read_int(self, var, name):
        try:
            v = int(float(var.get().strip()))
        except (ValueError, AttributeError):
            self.log(f"ใส่ตัวเลข{name}ให้ถูกต้อง")
            return None
        if v <= 0:
            self.log(f"{name}ต้องมากกว่า 0")
            return None
        return v

    def can_act(self):
        if not self.connected:                 # ออฟไลน์: บันทึกขั้นตอนได้ ไว้ดูในแท็บจำลอง
            return not (self.busy or self.playing)
        if self.busy or self.playing:
            return False
        return True

    # ---- ลากสลับลำดับขั้นตอน (เหมือนลากเลเยอร์ใน Canva)
    def drag_start(self, e):
        if self.busy or self.playing or not self.steps:
            self.drag = None
            return
        i = self.lb.nearest(e.y)
        self.drag = {"from": i, "to": i, "moved": False}

    def drag_move(self, e):
        d = self.drag
        if not d:
            return
        n = len(self.steps)
        j = max(0, min(n - 1, self.lb.nearest(e.y)))
        if not d["moved"] and j == d["from"]:
            return "break"
        d["moved"] = True
        self.lb.configure(cursor="fleur")
        if j != d["to"]:
            self._drag_clear()
            d["to"] = j
        self.lb.itemconfig(d["from"], fg=MUTED)                 # แถวที่ถูกลาก = จาง
        self.lb.itemconfig(j, bg=SKY, fg="#14161d")             # แถวปลายทาง = ไฮไลต์
        h = self.lb.winfo_height()                              # ลากชิดขอบ = เลื่อนรายการอัตโนมัติ
        if e.y < 14:
            self.lb.yview_scroll(-1, "units")
        elif e.y > h - 14:
            self.lb.yview_scroll(1, "units")
        return "break"

    def _drag_clear(self):
        for k in range(self.lb.size()):
            self.lb.itemconfig(k, bg="", fg="")

    def drag_end(self, e):
        d, self.drag = self.drag, None
        self.lb.configure(cursor="")
        if not d:
            return
        self._drag_clear()
        if not d["moved"] or d["from"] == d["to"]:
            return
        if self.busy or self.playing:
            return
        s = self.steps.pop(d["from"])
        self.steps.insert(d["to"], s)
        recompute(self.steps)
        self.synced = False
        self.refresh_list(select=d["to"])
        self.on_select()
        self.log(f"ย้ายขั้นที่ {d['from'] + 1} ไปขั้นที่ {d['to'] + 1} แล้ว: หุ่นไม่ขยับ (ตำแหน่งหุ่นไม่ตรงกับรายการ)")

    def refresh_list(self, select=None):
        if hasattr(self, "mv_hint"):
            self.update_hint()
        self.lb.delete(0, "end")
        for i, s in enumerate(self.steps, 1):
            self.lb.insert("end", f"{i}. {describe(s)}")
        if select is not None:
            for k in ([select] if isinstance(select, int) else list(select)):
                if 0 <= k < len(self.steps):
                    self.lb.selection_set(k)
                    self.lb.see(k)
        self.refresh_code()
        if hasattr(self, "sim"):
            self.sim.sync()

    def exec_cmd(self, line, step_for_timeout, on_ok):
        """สั่งฮับทำ 1 คำสั่งแล้วรอ OK (ล็อกปุ่มไว้ระหว่างนั้น) สำเร็จแล้วค่อยเรียก on_ok"""
        self.exec_cmds([(line, step_for_timeout)], on_ok)

    def exec_cmds(self, cmds, on_ok):
        """สั่งฮับทำหลายคำสั่งต่อกัน (เช่น ย้อนของเดิมก่อน แล้วค่อยไปของใหม่) หยุดทันทีถ้าคำสั่งใดไม่สำเร็จ"""
        if not self.connected:                 # ออฟไลน์ (โหมดจำลอง): ไม่ต้องสั่งฮับ แค่บันทึก/แก้รายการ
            on_ok()
            return
        self.busy = True
        self.set_live_state(False)
        self.cancel.clear()
        self.send_cfg()
        cfg = self.cfg()

        def work():
            r = "OK"
            for line, st in cmds:
                r = self.ble.call(line, timeout_for(st, cfg), self.cancel)
                if r != "OK":
                    break
            self.ui(lambda: self._exec_done(r, on_ok))

        threading.Thread(target=work, daemon=True).start()

    def _exec_done(self, r, on_ok):
        self.busy = False
        self.set_live_state(True)
        if r == "OK":
            on_ok()
            return
        self.synced = False
        if hasattr(self, "sim"):
            self.sim.sync(animate=False, force=True)       # ไม่สำเร็จ: ให้หุ่นจำลองกลับไปตรงกับรายการ
        if r == "TIMEOUT":
            self.ble.send("X")
            self.log("ฮับไม่ตอบกลับ: หยุดแล้ว (ตำแหน่งหุ่นอาจไม่ตรงกับรายการ)")
        else:
            self.log("ยกเลิกแล้ว (ตำแหน่งหุ่นอาจไม่ตรงกับรายการ)")

    def prepare_add(self):
        """ตรวจก่อนเพิ่มขั้นใหม่ คืน True ถ้าทำได้"""
        if not self.can_act():
            return False
        if not self.connected:
            return True
        if not self.steps:
            self.ble.send("RST")               # ตำแหน่ง/ทิศปัจจุบัน = จุดเริ่มต้น
            self.synced = True
        elif not self.synced:
            self.log("ตำแหน่งหุ่นไม่ตรงกับรายการแล้ว (เพราะขับเอง/แก้ขั้นกลาง/ยกเลิก): "
                     "กด 'ล้างทั้งหมด' เพื่อเริ่มใหม่ หรือวางหุ่นที่จุดเริ่มต้นแล้วกด ▶ เล่น")
            return False
        return True

    def add_step(self, step, line):
        if not self.prepare_add():
            return

        def ok():
            self.steps.append(step)
            recompute(self.steps)
            self.refresh_list(select=len(self.steps) - 1)
            self.on_select()

        if self.connected:
            self.sim.preview(step)             # หุ่นจำลองเริ่มเดินพร้อมหุ่นจริง
        self.exec_cmd(line, step, ok)

    def live_move(self, sign):
        d = self.read_int(self.var_dist, "ระยะ")
        if d is None:
            return
        d *= sign
        self.add_step(["S", d, 0], f"S {d}")

    def _touch(self, var):
        modes = {self.var_turn: ("turn", self.var_turn),
                 self.var_xx: ("xy", self.var_xx, self.var_xy), self.var_xy: ("xy", self.var_xx, self.var_xy),
                 self.var_ax: ("arc", self.var_ax, self.var_ay), self.var_ay: ("arc", self.var_ax, self.var_ay)}
        if var in modes:
            self.act = modes[var]
        self.update_hint()
        if self.hover_kind:
            self.show_ghost(self.hover_kind)

    @staticmethod
    def _num(var):
        try:
            return int(float(var.get().strip()))
        except (ValueError, AttributeError):
            return None

    @staticmethod
    def xy_to_polar(x, y):
        """จากแกน X (ขวา+) Y (หน้า+) เป็น (ระยะ, ทิศ 0-359) ทิศ 0 = หน้า, 90 = ขวา"""
        return round(math.hypot(x, y)), round(math.degrees(math.atan2(x, y))) % 360

    def xy_to_move(self, h, x, y):
        """X Y (นับตามหุ่น) → (ระยะ มีเครื่องหมาย, ทิศจริงที่หันไป) โดยหันไม่เกิน 90° ทั้งซ้ายและขวา
        ถ้าจุดอยู่ด้านหลัง จะหันน้อยๆ แล้ว 'ถอยหลัง' ไปแทนการหันเกือบกลับหลังไปทางขวา"""
        d, rel = self.xy_to_polar(x, y)
        rel = (rel + 180) % 360 - 180                    # −180..180
        if rel > 90:
            rel, d = rel - 180, -d
        elif rel < -90:
            rel, d = rel + 180, -d
        return d, (h + rel) % 360

    # ---- เงาลางๆ ของคำสั่ง (เอาเมาส์ไปวางบนกรอบ/ปุ่มแล้วเห็นว่าหุ่นจะไปไหน โดยยังไม่ต้องกด)
    def ghost_step(self, kind):
        steps = [list(x) for x in self.steps]
        h, _ = recompute(steps)
        if kind in ("fwd", "back"):
            d = self._num(self.var_dist)
            if not d:
                return None
            return ["S", abs(d) * (1 if kind == "fwd" else -1), h]
        if kind == "turn":
            t = self._num(self.var_turn)
            if t is None:
                return None
            t %= 360
            return ["TH", t, shortest_turn(h, t)]
        x, y = (self._num(self.var_xx), self._num(self.var_xy)) if kind == "xy" else \
               (self._num(self.var_ax), self._num(self.var_ay))
        if x is None or y is None or (x == 0 and y == 0):
            return None
        if kind == "xy":
            d, tg = self.xy_to_move(h, x, y)
            return ["MV", d, tg, h, shortest_turn(h, tg), shortest_turn(tg, h)]
        r, ang, dh = arc_params(x, y, h)
        return ["AR", x, y, r, ang, dh]

    def show_ghost(self, kind):
        self.hover_kind = kind
        if hasattr(self, "sim"):
            self.sim.set_ghost(self.ghost_step(kind) if kind else None)

    def hover_bind(self, widget, kind):
        def enter(_e=None):
            if self._gjob:
                self.root.after_cancel(self._gjob)
                self._gjob = None
            self.show_ghost(kind)

        def leave(_e=None):
            if self._gjob:
                self.root.after_cancel(self._gjob)
            self._gjob = self.root.after(70, lambda: self.show_ghost(None))
        widget.bind("<Enter>", enter, add="+")
        widget.bind("<Leave>", leave, add="+")

    def update_hint(self):
        """บอกก่อนกดว่าหุ่นจะหันไปทิศไหน/ไปแกน X Y เท่าไร + ขยับเข็มทิศ"""
        if not hasattr(self, "compass"):
            return
        h, _ = recompute([list(x) for x in self.steps])
        kind = self.act[0]
        a = self._num(self.act[1])
        b = self._num(self.act[2]) if len(self.act) > 2 else 0
        if a is None or b is None:
            self.mv_hint.set("ใส่ตัวเลขให้ครบ")
            self.compass.show(None, None)
            return
        if kind == "turn":
            tg = a % 360
            turn = shortest_turn(h, tg)
            side = "ขวา" if turn > 0 else ("ซ้าย" if turn < 0 else "ไม่ต้องหัน")
            self.mv_hint.set(f"หัน{side} {abs(turn)}° → ทิศ {tg}°")
            self.compass.show(None, tg)
            return
        if kind == "xy":
            d, tg = self.xy_to_move(h, a, b)             # X Y นับตามหุ่น → ทิศจริง (หันไม่เกิน 90°)
        else:                                            # arc
            r, ang, dh = arc_params(a, b, h)
            fin = (h + dh) % 360
            if r == 0:
                self.mv_hint.set(f"เดินตรง {abs(ang)} มม.")
            else:
                side = "ขวา" if r > 0 else "ซ้าย"
                way = "เดินหน้า" if ang > 0 else "ถอยหลัง"
                self.mv_hint.set(f"{way}โค้ง{side} R{abs(r)} {abs(ang)}° → ทิศ {fin}°")
            self.compass.show(None, fin)
            return
        turn = shortest_turn(h, tg)
        side = "ขวา" if turn > 0 else ("ซ้าย" if turn < 0 else "ไม่ต้องหัน")
        go = "เดินหน้า" if d >= 0 else "ถอยหลัง"
        rel = shortest_turn(h, tg)
        x = round(d * math.sin(math.radians(rel)))
        y = round(d * math.cos(math.radians(rel)))
        self.mv_hint.set(f"หัน{side} {abs(turn)}° → {go} {abs(d)} มม. → หันกลับ")
        self.compass.show(None, tg)

    def live_displace(self, which=3):
        x, y = self._num(self.var_xx), self._num(self.var_xy)
        if x is None or y is None or (x == 0 and y == 0):
            self.log("ใส่ X และ Y เป็นตัวเลข (ไม่เป็น 0 ทั้งคู่)")
            return
        h, _ = recompute([list(s) for s in self.steps])
        d, target = self.xy_to_move(h, x, y)
        step = ["MV", d, target, h, shortest_turn(h, target), shortest_turn(target, h)]
        self.add_step(step, f"MV {d} {target} {h}")

    def live_arc(self):
        x, y = self._num(self.var_ax), self._num(self.var_ay)
        if x is None or y is None or (x == 0 and y == 0):
            self.log("ใส่ X และ Y เป็นตัวเลข (ไม่เป็น 0 ทั้งคู่)")
            return
        h, _ = recompute([list(s) for s in self.steps])
        r, ang, dh = arc_params(x, y, h)
        self.add_step(["AR", x, y, r, ang, dh], f"AR {x} {y} {r} {ang} {dh}")

    def live_turn_to(self):
        try:
            target = int(float(self.var_turn.get().strip())) % 360
        except (ValueError, AttributeError):
            self.log("ใส่ทิศปลายทางเป็นตัวเลข 0–359")
            return
        h, _ = recompute(self.steps)
        delta = shortest_turn(h, target)
        self.add_step(["TH", target, delta], f"TH {target}")

    def live_arm(self, name, sign):
        a = self.read_int(self.var_arm, "มุมแขน")
        if a is None:
            return
        inv = self.inv_a.get() if name == "A" else self.inv_b.get()
        delta = a * sign * (-1 if inv else 1)
        spd = self.cfg()["arm"]
        _, arm = recompute(self.steps)
        target = arm[name] + delta
        self.add_step(["MA", name, spd, target, delta], f"MA {name} {spd} {target}")

    # ---- แก้ / ลบ ขั้นที่เลือก
    def selected(self):
        sel = self.lb.curselection()
        return sel[0] if sel else None

    def mv_xy(self, idx, s=None):
        """X Y (นับตามหุ่น ณ ตอนเริ่มขั้นนี้) ของขั้น MV"""
        s = s or self.steps[idx]
        h0 = recompute([list(x) for x in self.steps[:idx]])[0]
        rel = math.radians(shortest_turn(h0, s[2]))
        return round(s[1] * math.sin(rel)), round(s[1] * math.cos(rel))

    def on_select(self, _e=None):
        sel = list(self.lb.curselection())
        i = sel[0] if sel else (len(self.steps) - 1 if self.steps else None)
        if i is not None and 0 <= i < len(self.steps):
            s = self.steps[i]
            if s[0] == "AR":
                self.edit_var.set(f"{s[1]} {s[2]}")                 # X Y
            elif s[0] == "MV":
                x, y = self.mv_xy(i)
                self.edit_var.set(f"{x} {y}")                       # X Y
            else:
                v = step_value(s)
                self.edit_var.set("" if v is None else str(v))
        if hasattr(self, "pv"):
            rows = [self.steps[k] for k in (sel or ([i] if i is not None else [])) if k < len(self.steps)]
            for k in ("v", "s", "p0", "p1"):
                vals = {(get_pf(r).get(k, 0) if not (k == "v" and r[0] == "MA") else abs(r[2])) for r in rows}
                one = vals.pop() if len(vals) == 1 else 0
                self.pv[k].set(str(one) if (one or k in ("p0", "p1")) else "")

    def select_all(self, _e=None):
        self.lb.selection_set(0, "end")
        self.on_select()
        return "break"

    def apply_speed(self, clear=False, only=None, quiet=False):
        """ตั้ง/ล้างความเร็วให้ทุกขั้นที่เลือก (ช่องว่าง = ไม่เปลี่ยน, 0 = ใช้ค่าตั้งค่าปกติ)"""
        if self.busy or self.playing:
            return
        sel = list(self.lb.curselection())
        if not sel:
            if not quiet:
                self.log("เลือกขั้นก่อน (Ctrl/Shift+คลิกเพื่อเลือกหลายขั้น หรือกด 'เลือกทั้งหมด')")
            return
        new = {}
        if not clear:
            for k in (only or ("v", "s", "p0", "p1")):
                t = self.pv[k].get().strip()
                if t == "":
                    continue
                try:
                    n = int(float(t))
                except ValueError:
                    self.log("ความเร็ว/ความยาวต้องเป็นตัวเลข")
                    return
                if n < 0:
                    self.log("ใส่ค่าติดลบไม่ได้")
                    return
                new[k] = min(n, 50) if k in ("p0", "p1") else (min(max(n, 1), 100) if k == "s" else n)
            if not new:
                self.log("ยังไม่ได้กรอกค่า (ช่องว่าง = ไม่เปลี่ยน, 0 = ใช้ค่าปกติ)")
                return
        done = 0
        for i in sel:
            st = self.steps[i]
            if st[0] == "MA":
                if clear:
                    st[2] = self.cfg()["arm"]
                elif new.get("v"):
                    st[2] = new["v"]
                else:
                    continue
            elif st[0] in ("S", "TH", "MV", "AR"):
                if clear:
                    set_pf(st, {})
                else:
                    pf = dict(get_pf(st))
                    upd = new if st[0] != "AR" else ({"v": new["v"]} if "v" in new else {})
                    if "p0" in upd:
                        pf.pop("a0", None), pf.pop("v0", None)
                    if "p1" in upd:
                        pf.pop("a1", None), pf.pop("v1", None)
                    pf.update(upd)
                    set_pf(st, pf)
            else:
                continue
            done += 1
        self.synced = self.synced           # ความเร็วไม่ทำให้ตำแหน่งหุ่นเปลี่ยน
        self.refresh_list(select=sel)
        self.sp_state.set(f"{'ล้างแล้ว' if clear else 'บันทึกแล้ว'} ✓ {done} ขั้น")
        self.root.after(2500, lambda: self.sp_state.set(""))
        if not quiet:
            self.log(f"{'ล้าง' if clear else 'ตั้ง'}ความเร็วให้ {done} ขั้นแล้ว (มีผลตอนเล่นเส้นทาง / ตอนปรับค่าขั้นนั้นครั้งถัดไป)")

    def apply_edit(self):
        i = self.selected()
        if i is None:
            self.log("เลือกขั้นที่ต้องการแก้จากรายการก่อน")
            return
        if self.steps[i][0] in ("MV", "AR"):
            try:
                nums = [int(float(x)) for x in self.edit_var.get().replace(",", " ").split()]
            except ValueError:
                nums = []
            need = "X Y"
            if len(nums) != 2:
                self.log(f"ขั้นนี้ใส่ค่าเป็น: {need} (เว้นวรรคคั่น)")
                return
            self.edit_compound(i, nums)
            return
        try:
            v = int(float(self.edit_var.get().strip()))
        except ValueError:
            self.log("ใส่ตัวเลขให้ถูกต้อง")
            return
        self.edit_step(i, v)

    def nudge(self, direction):
        i = self.selected()
        if i is None:
            i = len(self.steps) - 1
        if i < 0 or i >= len(self.steps):
            self.log("ยังไม่มีขั้นให้ปรับ")
            return
        s = self.steps[i]
        if s[0] == "MV":                                   # ปรับระยะ
            d = s[1] + direction * NUDGE["MV"] * (1 if s[1] >= 0 else -1)
            self.edit_compound(i, [d, s[2]], polar=True)
            return
        if s[0] == "AR":                                   # ปรับ Y (หน้า/หลัง)
            self.edit_compound(i, [s[1], s[2] + direction * NUDGE["MV"]])
            return
        v = step_value(s)
        if v is None:
            self.log("ขั้นประเภทนี้แก้ค่าไม่ได้")
            return
        mag = abs(v) + direction * NUDGE[s[0]]
        if mag < 1:
            return
        self.edit_step(i, mag if v > 0 else -mag)

    def edit_compound(self, idx, nums, polar=False):
        """แก้ขั้นย้ายเฉียง (MV: ระยะ [ทิศ]) หรือเลี้ยวโค้ง (AR: X Y)
        ถ้าเป็นขั้นสุดท้ายและหุ่นตรงกับรายการ: หุ่นทำคำสั่งย้อนของเดิมกลับมาก่อน แล้วค่อยไปตามค่าใหม่"""
        if self.busy or self.playing:
            return
        old = self.steps[idx]
        tmp = [list(x) for x in self.steps]
        n = tmp[idx]
        if n[0] == "MV":
            if polar:                                    # (ระยะ, ทิศจริง)
                n[1], n[2] = nums[0], nums[1] % 360
            else:                                        # (X, Y) นับตามหุ่น ณ ตอนเริ่มขั้นนี้
                if nums[0] == 0 and nums[1] == 0:
                    self.log("X และ Y เป็น 0 ทั้งคู่ไม่ได้")
                    return
                h0 = recompute([list(x) for x in tmp[:idx]])[0]
                n[1], n[2] = self.xy_to_move(h0, nums[0], nums[1])
            if n[1] == 0:
                self.log("ระยะ 0 ไม่ได้ ถ้าไม่ต้องการขั้นนี้ให้กด 'ลบขั้นที่เลือก'")
                return
        else:
            n[1], n[2] = nums
            if n[1] == 0 and n[2] == 0:
                self.log("X และ Y เป็น 0 ทั้งคู่ไม่ได้")
                return
        recompute(tmp)
        new = tmp[idx]
        if new == old:
            return
        last = idx == len(tmp) - 1
        if not (last and self.synced and self.connected):
            self.steps = tmp
            self.refresh_list(select=idx)
            self.synced = False if not last else self.synced
            self.log("แก้ค่าในรายการแล้ว (หุ่นไม่ขยับ เพราะตำแหน่งหุ่นไม่ตรงกับรายการ หรือไม่ใช่ขั้นสุดท้าย)")
            return

        def undo_line(s):
            u = list(s)
            if s[0] == "MV":
                u[1] = -s[1]
            else:
                u[4], u[5] = -s[4], -s[5]
            return step_line(u), u

        def do_line(s):
            return step_line(s), list(s)

        def ok():
            self.steps = tmp
            self.refresh_list(select=idx)
            self.on_select()
            self.log(f"ย้อนของเดิมแล้วไปตามค่าใหม่: {describe(tmp[idx])}")

        self.log("กำลังย้อนคำสั่งเดิมกลับมา แล้วจะเดินใหม่...")
        self.exec_cmds([undo_line(old), do_line(new)], ok)

    def edit_step(self, idx, newv):
        s = self.steps[idx]
        old = step_value(s)
        if old is None:
            self.log("ขั้นประเภทนี้แก้ค่าไม่ได้ (ลบแล้วสร้างใหม่แทน)")
            return
        if newv == old:
            return
        if newv == 0:
            self.log("ค่า 0 ไม่ได้ ถ้าไม่ต้องการขั้นนี้ให้กด 'ลบขั้นที่เลือก'")
            return
        if self.busy or self.playing:
            return
        tmp = [list(x) for x in self.steps]
        set_step_value(tmp[idx], newv)
        recompute(tmp)
        last = idx == len(tmp) - 1
        if not (last and self.synced and self.connected):
            self.steps = tmp
            self.refresh_list(select=idx)
            if not last:
                self.synced = False
                self.log("แก้ขั้นกลางแล้ว: หุ่นยังไม่ขยับ จะมีผลเมื่อเล่นใหม่ตั้งแต่ต้น "
                         "(ตำแหน่งหุ่นตอนนี้ไม่ตรงกับรายการ)")
            else:
                self.log("แก้ค่าในรายการแล้ว (หุ่นไม่ขยับ เพราะตำแหน่งหุ่นไม่ตรงกับรายการ)")
            return
        t = tmp[idx]
        o = self.steps[idx]
        prev_h = recompute([list(x) for x in tmp[:idx]])[0]
        if t[0] == "S":
            u = list(o)
            u[1] = -o[1]
        elif t[0] == "MV":
            u = list(o)
            u[1] = -o[1]
        elif t[0] == "TH":
            u = list(o)
            u[1], u[2] = prev_h, -o[2]                   # กลับไปทิศก่อนขั้นนี้
        else:                                            # MA: กลับไปตำแหน่งแขนก่อนขั้นนี้
            u = list(o)
            u[3], u[4] = o[3] - o[4], -o[4]
        cmds = [(step_line(u), u), (step_line(t), list(t))]

        def ok():
            self.steps = tmp
            self.refresh_list(select=idx)
            self.on_select()
            self.log(f"แก้เป็น {describe(tmp[idx])} และปรับหุ่นแล้ว")

        self.log("ย้อนของเดิมกลับมาทั้งหมดก่อน แล้วค่อยทำตามค่าใหม่...")
        self.exec_cmds(cmds, ok)

    def del_step(self):
        i = self.selected()
        if i is None or self.busy or self.playing:
            return
        last = i == len(self.steps) - 1
        if not (last and self.synced and self.connected):
            del self.steps[i]
            recompute(self.steps)
            self.refresh_list()
            if not last:
                self.synced = False
                self.log("ลบขั้นกลางแล้ว: หุ่นไม่ขยับ (ตำแหน่งหุ่นไม่ตรงกับรายการ)")
            return
        # ขั้นสุดท้าย: ย้อนหุ่นกลับไปก่อนลบ
        t = self.steps[i]
        h_prev, arm_prev = recompute([list(x) for x in self.steps[:i]])
        pfx = pf_suffix(t)
        if t[0] == "S":
            line, tstep = f"S {-t[1]}{pfx}", ["S", -t[1], 0]
        elif t[0] == "AR":
            line, tstep = f"AR {t[1]} {t[2]} {t[3]} {-t[4]} {-t[5]}{pfx}", ["AR", t[1], t[2], t[3], -t[4], -t[5]]
        elif t[0] == "MV":
            line, tstep = f"MV {-t[1]} {t[2]} {t[3]}{pfx}", ["MV", -t[1], t[2], t[3], t[4], t[5]]
        elif t[0] == "TH":
            delta = shortest_turn(t[1], h_prev)
            line, tstep = f"TH {h_prev}{pfx}", ["TH", h_prev, delta]
        elif t[0] == "MA":
            line = f"MA {t[1]} {t[2]} {arm_prev[t[1]]}"
            tstep = ["MA", t[1], t[2], arm_prev[t[1]], -t[4]]
        else:
            del self.steps[i]
            self.synced = False
            self.refresh_list()
            self.log("ลบแล้ว (ขั้นประเภทนี้ย้อนหุ่นกลับให้ไม่ได้)")
            return

        def ok():
            del self.steps[i]
            recompute(self.steps)
            self.refresh_list()
            self.log("ลบขั้นสุดท้ายและย้อนหุ่นกลับแล้ว")

        self.exec_cmd(line, tstep, ok)

    def clear(self):
        if self.playing or self.busy:
            return
        self.steps = []
        self.synced = False
        self.lb.delete(0, "end")
        self.edit_var.set("")
        self.log("ล้างรายการแล้ว (ขั้นแรกที่สั่งต่อไป = จุดเริ่มต้นใหม่)")

    def save(self):
        f = filedialog.asksaveasfilename(defaultextension=".json", initialfile="path.json",
                                         initialdir=str(DEFAULT_SAVE.parent))
        if f:
            Path(f).write_text(json.dumps(self.steps))
            self.log(f"เซฟแล้ว: {f}")

    def load(self):
        f = filedialog.askopenfilename(filetypes=[("JSON", "*.json")],
                                       initialdir=str(DEFAULT_SAVE.parent))
        if f and not self.playing and not self.busy:
            try:
                steps = json.loads(Path(f).read_text())
                if not all(isinstance(s, list) and s and s[0] in ("S", "TH", "C", "MA", "MV", "AR")
                           for s in steps):
                    raise ValueError("รูปแบบไฟล์ไม่ตรงกับเวอร์ชันนี้")
                recompute(steps)
            except Exception as e:
                self.log(f"โหลดไม่ได้: {e}")
                return
            self.steps = steps
            self.synced = False
            self.refresh_list()
            self.log(f"โหลด {len(self.steps)} ขั้นตอน")

    # ---- โปรเจกต์ที่เซฟอัตโนมัติ (เหมือนหน้าเลือกโปรเจกต์ในแอป SPIKE)
    @staticmethod
    def _pfile(name):
        safe = re.sub(r'[\\/:*?"<>|]', "_", name).strip() or "project"
        return PROJECT_DIR / f"{safe}.json"

    def proj_list(self):
        out = []
        if PROJECT_DIR.exists():
            for f in PROJECT_DIR.glob("*.json"):
                try:
                    d = json.loads(f.read_text(encoding="utf-8"))
                    out.append((d.get("name", f.stem), len(d.get("steps", [])), d.get("saved", ""), f))
                except Exception:
                    continue
        return sorted(out, key=lambda x: x[2], reverse=True)

    def proj_new_name(self):
        names = {n for n, *_ in self.proj_list()}
        k = 1
        while f"โปรเจกต์ {k}" in names:
            k += 1
        return f"โปรเจกต์ {k}"

    def proj_save(self, quiet=True):
        """เซฟโปรเจกต์ปัจจุบันอัตโนมัติ (ถ้าไม่มีขั้นตอนและยังไม่มีโปรเจกต์ จะไม่สร้างไฟล์เปล่า)"""
        try:
            snap = json.dumps(self.steps)
            if self.proj_name is None:
                if not self.steps:
                    return
                self.proj_name = self.proj_new_name()
            if snap == self.proj_snap:
                return
            PROJECT_DIR.mkdir(exist_ok=True)
            data = {"name": self.proj_name, "steps": self.steps, "saved": time.strftime("%Y-%m-%d %H:%M:%S")}
            self._pfile(self.proj_name).write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
            LAST_FILE.write_text(self.proj_name, encoding="utf-8")
            self.proj_snap = snap
            if not quiet:
                self.log(f"เซฟโปรเจกต์ '{self.proj_name}' แล้ว")
        except Exception as e:
            self.log(f"เซฟอัตโนมัติไม่สำเร็จ: {e}")

    def proj_tick(self):
        if not self.busy and not self.playing:
            self.proj_save()
        self.root.after(15000, self.proj_tick)

    def proj_open_file(self, f):
        if self.playing or self.busy:
            self.log("รอให้หุ่นทำงานเสร็จก่อนค่อยเปิดโปรเจกต์")
            return False
        try:
            d = json.loads(Path(f).read_text(encoding="utf-8"))
            steps = d["steps"]
            if not all(isinstance(s, list) and s and s[0] in ("S", "TH", "C", "MA", "MV", "AR") for s in steps):
                raise ValueError("รูปแบบไฟล์ไม่ตรงกับเวอร์ชันนี้")
            recompute(steps)
        except Exception as e:
            self.log(f"เปิดโปรเจกต์ไม่ได้: {e}")
            return False
        self.proj_save()                      # เซฟอันเดิมก่อนสลับ
        self.steps = steps
        self.proj_name = d.get("name", Path(f).stem)
        self.proj_snap = json.dumps(self.steps)
        self.synced = False
        self.refresh_list()
        try:
            LAST_FILE.write_text(self.proj_name, encoding="utf-8")
        except Exception:
            pass
        self.log(f"เปิดโปรเจกต์ '{self.proj_name}' ({len(steps)} ขั้นตอน)")
        return True

    def proj_restore(self):
        """เปิดโปรแกรมครั้งต่อไป = กลับมาที่โปรเจกต์ล่าสุดอัตโนมัติ"""
        try:
            name = LAST_FILE.read_text(encoding="utf-8").strip()
            f = self._pfile(name)
            if f.exists():
                self.proj_open_file(f)
        except Exception:
            pass

    def proj_new(self):
        """เริ่มโปรเจกต์ใหม่ (เซฟอันเก่าให้ก่อนอัตโนมัติ)"""
        if self.playing or self.busy:
            self.log("รอให้หุ่นทำงานเสร็จก่อนค่อยสร้างโปรเจกต์ใหม่")
            return False
        self.proj_save()
        self.steps = []
        self.proj_name = self.proj_new_name()
        self.proj_snap = None
        self.synced = False
        self.refresh_list()
        self.proj_save()
        PROJECT_DIR.mkdir(exist_ok=True)
        data = {"name": self.proj_name, "steps": [], "saved": time.strftime("%Y-%m-%d %H:%M:%S")}
        self._pfile(self.proj_name).write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
        LAST_FILE.write_text(self.proj_name, encoding="utf-8")
        self.proj_snap = json.dumps(self.steps)
        self.log(f"สร้างโปรเจกต์ใหม่ '{self.proj_name}' แล้ว")
        return True

    def proj_window(self):
        self.proj_save()
        w = tk.Toplevel(self.root)
        w.title("โปรเจกต์ของฉัน")
        w.configure(bg=BG)
        w.geometry("520x380")
        ttk.Label(w, text="โปรเจกต์ (เซฟอัตโนมัติทุกครั้งที่ปิดโปรแกรม)", foreground=ACCENT,
                  font=("Segoe UI", 11, "bold")).pack(anchor="w", padx=10, pady=(10, 4))
        fr = ttk.Frame(w)
        fr.pack(fill="both", expand=True, padx=10)
        lb = tk.Listbox(fr, font=("Segoe UI", 11), activestyle="none")
        lb.pack(fill="both", expand=True)
        add_scroll(lb)
        items = []

        def fill():
            items[:] = self.proj_list()
            lb.delete(0, "end")
            for n, c, s, _f in items:
                mark = "▶ " if n == self.proj_name else "   "
                lb.insert("end", f"{mark}{n}   —   {c} ขั้นตอน   —   {s}")

        def cur():
            sel = lb.curselection()
            return items[sel[0]] if sel else None

        def do_open(_e=None):
            it = cur()
            if it and self.proj_open_file(it[3]):
                fill()

        def do_new():
            if self.proj_new():
                fill()

        def do_rename():
            it = cur()
            if not it:
                return
            new = simpledialog.askstring("เปลี่ยนชื่อ", "ชื่อใหม่:", initialvalue=it[0], parent=w)
            if not new or not new.strip() or new.strip() == it[0]:
                return
            new = new.strip()
            if self._pfile(new).exists():
                messagebox.showinfo("ชื่อซ้ำ", "มีโปรเจกต์ชื่อนี้อยู่แล้ว", parent=w)
                return
            try:
                d = json.loads(it[3].read_text(encoding="utf-8"))
                d["name"] = new
                self._pfile(new).write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
                it[3].unlink()
                if self.proj_name == it[0]:
                    self.proj_name = new
                    LAST_FILE.write_text(new, encoding="utf-8")
            except Exception as e:
                self.log(f"เปลี่ยนชื่อไม่ได้: {e}")
            fill()

        def do_delete():
            it = cur()
            if not it or not messagebox.askyesno("ลบโปรเจกต์", f"ลบ '{it[0]}' ใช่ไหม?", parent=w):
                return
            try:
                it[3].unlink()
                if self.proj_name == it[0]:
                    self.proj_name = None
                    self.proj_snap = None
            except Exception as e:
                self.log(f"ลบไม่ได้: {e}")
            fill()

        lb.bind("<Double-Button-1>", do_open)
        row = ttk.Frame(w)
        row.pack(fill="x", padx=10, pady=10)
        for text, cmd, col in (("เปิด", do_open, GREEN), ("สร้างใหม่", do_new, SKY),
                               ("เปลี่ยนชื่อ", do_rename, AMBER), ("ลบ", do_delete, ROSE),
                               ("ปิด", w.destroy, FG)):
            RButton(row, text=text, command=cmd, fg=col).pack(side="left", padx=3)
        fill()

    # ---- เล่นซ้ำ
    def play(self):
        if self.playing or self.busy:
            return
        if not self.steps:
            self.log("ยังไม่มีเส้นทาง")
            return
        if not self.connected:                 # ไม่ได้ต่อฮับ: เล่นในโปรแกรมจำลองแทน
            self.sim.replay()
            self.log("ยังไม่ได้ต่อฮับ: เล่นในโปรแกรมจำลองแทน")
            return
        self.sim.replay()                      # ต่อฮับ: หุ่นจำลองเล่นคู่กับหุ่นจริง
        self.held.clear()
        self.refresh_keys()
        self.apply_state((0, 0, 0, 0))
        self.send_cfg()
        self.ble.send("RST")                      # จุดที่หุ่นอยู่ตอนนี้ = จุดเริ่มต้น
        self.synced = False
        self.cancel.clear()
        self.playing = True
        self.b_play.config(state="disabled")
        self.set_live_state(False)
        try:
            n = max(1, int(self.loops.get()))
        except (ValueError, tk.TclError):
            n = 1
        threading.Thread(target=self._play_worker,
                         args=([list(s) for s in self.steps], self.cfg(), n), daemon=True).start()
        self.log("เล่นเส้นทาง: ต้องวางหุ่นที่จุดเริ่มต้นเดียวกับตอนบันทึก")

    def _mark(self, i):
        self.lb.selection_clear(0, "end")
        self.lb.selection_set(i)
        self.lb.see(i)

    def _play_worker(self, steps, cfg, n):
        result = "OK"
        for rnd in range(n):
            if rnd > 0:
                self.ble.send("RSTH")             # รอบถัดไป: นับทิศใหม่จากจุดที่หุ่นอยู่
            for i, s in enumerate(steps):
                self.ui(lambda i=i: self._mark(i))
                self.log(f"รอบ {rnd + 1}/{n}: {describe(s)}")
                line = step_line(s)
                result = self.ble.call(line, timeout_for(s, cfg), self.cancel)
                if result != "OK":
                    break
            if result != "OK":
                break
        if result == "TIMEOUT":
            self.ble.send("X")
            self.log("ฮับไม่ตอบกลับ: หยุดเล่น")
        elif result in ("CANCEL", "ABORT"):
            self.log("ยกเลิกการเล่น")
        else:
            self.log("เล่นจบแล้ว")
        self.ui(lambda: self._play_done(result == "OK" and n == 1))

    def _play_done(self, in_sync):
        self.playing = False
        self.synced = in_sync                     # เล่นรอบเดียวจบ = หุ่นอยู่ท้ายเส้นทางพอดี
        self.b_play.config(state="normal")
        self.set_live_state(True)
        self.lb.selection_clear(0, "end")

    def estop(self):
        self.cancel.set()
        self.held.clear()
        self.refresh_keys()
        if self.connected:
            self.ble.send("X")                    # สั่งฮับยกเลิกท่าที่กำลังทำอยู่ทันที
            self.apply_state((0, 0, 0, 0))
            self.ble.send("V 0 0")
            self.ble.send("ARM A 0")
            self.ble.send("ARM B 0")
        self.state = (0, 0, 0, 0)

    def on_close(self):
        self.proj_save()
        if self.connected:
            self.ble.disconnect(lambda err: self.ui(self.root.destroy))
            self.root.after(2500, self.root.destroy)
        else:
            self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    root.app = App(root)
    root.update_idletasks()
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    ww = max(root.winfo_reqwidth(), min(1800, int(sw * 0.96)))      # เปิดมาแล้วกว้างเกือบเต็มจอ
    hh = max(root.winfo_reqheight(), min(1000, int(sh * 0.92)))
    root.geometry(f"{min(ww, sw)}x{min(hh, sh - 60)}+{max((sw - ww) // 2, 0)}+10")

    def place_sashes():                      # ซ้าย 520 / ขวา 430 ที่เหลือให้หุ่นจำลองเต็มๆ
        try:
            tot = root.app.pw.winfo_width()
            if tot > 900:
                root.app.pw.sashpos(0, 360)
                root.app.pw.sashpos(1, tot - max(430, int(tot * 0.38)))
        except Exception:
            pass
    root.after(250, place_sashes)
    root.mainloop()
