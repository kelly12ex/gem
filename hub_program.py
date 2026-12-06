# hub_program.py -- รันบนฮับ SPIKE Prime (เฟิร์มแวร์ Pybricks)
# รับคำสั่งแบบข้อความจากคอมผ่าน Bluetooth แล้วสั่งมอเตอร์
# คำสั่งแบบทีละขั้น (S / TH / C / MA) ฮับทำตามระยะ/องศา (ใช้ gyro) แล้วตอบ OK เมื่อเสร็จ
# ค่าพอร์ต/ขนาดล้อ ตั้งได้ในบล็อก CONFIG ด้านล่าง (หรือกรอกในหน้าต่างโปรแกรม แล้วโปรแกรมจะแทนให้เอง)

from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor
from pybricks.parameters import Port, Direction
from pybricks.robotics import DriveBase
from pybricks.tools import wait
from usys import stdin
from uselect import poll

VERSION = "2.10.0"   # ต้องตรงกับ VERSION ใน controller.py

# ===== CONFIG START (controller.py แทนค่าในบล็อกนี้ตามที่กรอกในหน้าต่าง "ค่าหุ่นยนต์") =====
LEFT_PORT = "C"
RIGHT_PORT = "D"
LEFT_REVERSE = True
RIGHT_REVERSE = False
ARM_A_PORT = "A"
ARM_B_PORT = "B"
WHEEL_DIAMETER = 62.5
AXLE_TRACK = 147.1
# ===== CONFIG END =====

PORTS = {"A": Port.A, "B": Port.B, "C": Port.C, "D": Port.D, "E": Port.E, "F": Port.F}

hub = PrimeHub()

left_motor = Motor(PORTS[LEFT_PORT],
                   Direction.COUNTERCLOCKWISE if LEFT_REVERSE else Direction.CLOCKWISE)
right_motor = Motor(PORTS[RIGHT_PORT],
                    Direction.COUNTERCLOCKWISE if RIGHT_REVERSE else Direction.CLOCKWISE)


def make_arm(name, port):
    """แขนไม่ได้เสียบก็ไม่เป็นไร (ข้ามแขนนั้น แทนที่จะให้โปรแกรมพังทั้งหมด)"""
    try:
        return Motor(PORTS[port])
    except OSError:
        print("WARN ไม่พบมอเตอร์แขน", name, "ที่พอร์ต", port, "(ข้ามแขนนี้)")
        return None


arms = {"A": make_arm("A", ARM_A_PORT), "B": make_arm("B", ARM_B_PORT)}


def arm_angle(n):
    return arms[n].angle() if arms[n] else 0


robot = DriveBase(left_motor, right_motor, wheel_diameter=WHEEL_DIAMETER, axle_track=AXLE_TRACK)
robot.use_gyro(True)
hub.imu.reset_heading(0)

kb = poll()
kb.register(stdin)
buf = ""
pending = []        # คำสั่งที่รับมาระหว่างหุ่นกำลังเคลื่อนที่
aborted = False     # คอมสั่งยกเลิก (X)

h0 = 0              # ทิศเริ่มต้นของเส้นทาง (ทิศ 0)
arm0 = {"A": 0, "B": 0}
cur_v = 0           # คำสั่งขับต่อเนื่องที่กำลังทำอยู่
cur_w = 0
_st = robot.settings()
cfg_v = _st[0]      # ความเร็วเดิน/เลี้ยวปกติ (ตั้งจาก CFG)
cfg_w = _st[2]


def apply_speed(v, w):
    robot.settings(v, max(300, 3 * v), w, max(200, 3 * w))


def pump():
    """อ่านข้อมูลที่เข้ามา เก็บเป็นบรรทัด (X = ยกเลิกทันที)"""
    global buf, aborted
    while kb.poll(0):
        ch = stdin.read(1)
        if not ch:
            break
        if ch == "\n":
            if buf == "X":
                aborted = True
                del pending[:]
            elif buf == "ST":
                status()
            elif buf:
                pending.append(buf)
            buf = ""
        elif ch != "\r":
            buf += ch


def heading():
    return robot.angle() - h0


def shortest_turn(current, target):
    """คำนวณมุมหมุนทางที่สั้นที่สุด"""
    return (int(target) - int(current) + 180) % 360 - 180


def status():
    """ตอบทันทีแม้กำลังเคลื่อนที่: ST ล้อซ้าย ล้อขวา แขนA แขนB ทิศ ระยะรวม แบต(mV) กระแส(mA)"""
    try:
        mv, ma = hub.battery.voltage(), hub.battery.current()    # แบตเตอรี่: มิลลิโวลต์, มิลลิแอมป์
    except Exception:
        mv, ma = 0, 0
    print("ST", left_motor.angle(), right_motor.angle(), arm_angle("A"),
          arm_angle("B"), round(heading()), round(robot.distance()), mv, ma)


def reset_origin(with_arms):
    global h0
    h0 = robot.angle()
    if with_arms:
        for n in arms:
            arm0[n] = arm_angle(n)


def settle():
    """รอให้หุ่นหยุดนิ่งจริงก่อนอ่านค่าระยะ"""
    t = 0
    while t < 1500:
        s = robot.state()
        if abs(s[1]) < 5 and abs(s[3]) < 5:
            break
        wait(10)
        t += 10


def set_drive(v, w):
    """ขับต่อเนื่องตามปุ่มที่กด (โหมดขับเอง)"""
    global cur_v, cur_w
    if v == cur_v and w == cur_w:
        return
    if v == 0 and w == 0:
        robot.drive(0, 0)       # ชะลอแบบนุ่ม ไม่กระชาก
        settle()
        robot.stop()
    else:
        robot.drive(v, w)
    cur_v = v
    cur_w = w


def set_arm(n, s):
    a = arms[n]
    if a is None:
        return
    if s == 0:
        a.hold()
    else:
        a.run(s)


def finish(ok):
    print("OK" if ok else "ABORT")


def wait_drive_done(limit_ms=60000):
    """รอจนเคลื่อนที่เสร็จ ถ้านานเกินกำหนด (เช่น หุ่นสั่น/วนค้างตอนหมุน) ให้หยุดเองแล้วไปต่อ"""
    t = 0
    while not robot.done():
        pump()
        if aborted:
            robot.stop()
            return False
        wait(10)
        t += 10
        if t > limit_ms:
            robot.stop()
            print("WARN หมดเวลารอ", limit_ms, "มิลลิวินาที: หยุดเอง")
            break
    return True


def profile_move(total_signed, cruise, s0, a0, s1, a1, linear):
    """เคลื่อนที่แบบกำหนดความเร็วช่วงต้น (ยาว a0) / ช่วงกลาง / ช่วงท้าย (ยาว a1)
    ช่วงต้นกับกลางใช้ robot.drive (ใช้ gyro รักษาทิศ) ส่วนช่วงท้ายใช้ straight/turn เพื่อให้หยุดตรงระยะเป๊ะ"""
    total = abs(total_signed)
    sign = 1 if total_signed > 0 else -1
    pos = robot.distance if linear else robot.angle
    start = pos()
    a0 = min(a0, total)
    handoff = max(a0, total - max(a1, 50 if linear else 20))
    limit = total * 1000 // max(min(cruise, s0, s1), 1) * 2 + 3000
    t = 0
    cur = 0
    while abs(pos() - start) < handoff:
        pump()
        if aborted:
            robot.stop()
            return False
        sp = s0 if abs(pos() - start) < a0 else cruise
        if sp != cur:
            if linear:
                robot.drive(sign * sp, 0)
            else:
                robot.drive(0, sign * sp)
            cur = sp
        wait(10)
        t += 10
        if t > limit:
            print("WARN หมดเวลารอ", limit, "มิลลิวินาที: หยุดเอง")
            break
    rem = total - abs(pos() - start)
    if rem <= 0 or t > limit:
        robot.drive(0, 0)
        settle()
        robot.stop()
        return True
    if linear:
        apply_speed(s1, cfg_w)
        robot.straight(sign * rem, wait=False)
    else:
        apply_speed(cfg_v, s1)
        robot.turn(sign * rem, wait=False)
    ok = wait_drive_done(rem * 1000 // max(s1, 1) * 2 + 2000)
    apply_speed(cfg_v, cfg_w)
    return ok


def motion_straight(mm, pf=(0, 0, 0, 0, 0)):
    v, v0, a0, v1, a1 = pf
    if mm == 0:
        return True
    cruise = v or cfg_v
    s0 = v0 or cruise
    s1 = v1 or cruise
    if (a0 == 0 or s0 == cruise) and (a1 == 0 or s1 == cruise):      # ไม่มีช่วงต้น/ท้ายพิเศษ
        if v:
            apply_speed(v, cfg_w)
        robot.straight(mm, wait=False)
        ok = wait_drive_done(abs(mm) * 1000 // max(cruise, 1) * 2 + 2000)
        if v:
            apply_speed(cfg_v, cfg_w)
        return ok
    return profile_move(mm, cruise, s0, a0, s1, a1, True)


def motion_turn(deg, pf=(0, 0, 0, 0, 0)):
    v, v0, a0, v1, a1 = pf
    if deg == 0:
        return True
    cruise = v or cfg_w
    s0 = v0 or cruise
    s1 = v1 or cruise
    if (a0 == 0 or s0 == cruise) and (a1 == 0 or s1 == cruise):
        if v:
            apply_speed(cfg_v, v)
        robot.turn(deg, wait=False)
        ok = wait_drive_done(abs(deg) * 1000 // max(cruise, 1) * 2 + 2000)
        if v:
            apply_speed(cfg_v, cfg_w)
        return ok
    return profile_move(deg, cruise, s0, a0, s1, a1, False)


def motion_arc(radius, angle, pf=(0, 0, 0, 0, 0)):
    """เลี้ยวโค้งตามวงกลม (robot.arc ในเฟิร์มแวร์ใหม่ / robot.curve ในเฟิร์มแวร์เก่า)
    radius + = วงกลมอยู่ทางขวา, - = ซ้าย  angle + = เดินหน้า, - = ถอยหลัง  (ใช้แค่ความเร็วกลาง)"""
    fn = getattr(robot, "arc", None) or robot.curve
    v = pf[0]
    if v:
        apply_speed(v, cfg_w)
    fn(radius, angle, wait=False)
    length = abs(radius) * abs(angle) * 314 // 18000
    ok = wait_drive_done(length * 1000 // max(v or cfg_v, 1) * 2 + 3000)
    if v:
        apply_speed(cfg_v, cfg_w)
    return ok


def run_curve(v, w, dd, dh):
    """ขับโค้งด้วย v,w จนได้ระยะ (หรือองศา) ตามที่บันทึก โดยหักระยะเบรกไว้ก่อน"""
    st = robot.settings()
    sd = robot.distance()
    sh = robot.angle()
    use_d = abs(dd) >= 10
    if use_d:
        tgt = max(abs(dd) - v * v / (2 * st[1]), 0)
    else:
        tgt = max(abs(dh) - w * w / (2 * st[3]), 0)
    robot.drive(v, w)
    ok = True
    while True:
        pump()
        if aborted:
            ok = False
            break
        if use_d:
            prog = abs(robot.distance() - sd)
        else:
            prog = abs(robot.angle() - sh)
        if prog >= tgt:
            break
        wait(10)
    robot.drive(0, 0)
    if ok:
        settle()
    robot.stop()
    return ok


def run_arm(n, spd, target):
    a = arms[n]
    if a is None:
        return True
    a.run_target(spd, arm0[n] + target, wait=False)
    while not a.done():
        pump()
        if aborted:
            a.hold()
            return False
        wait(10)
    return True


def handle(p):
    global cfg_v, cfg_w
    pf = (0, 0, 0, 0, 0)        # ... P <กลาง> <เร็วต้น> <ยาวต้น> <เร็วท้าย> <ยาวท้าย> (ต่อท้ายได้ทุกคำสั่งเคลื่อนที่)
    if "P" in p:
        i = p.index("P")
        pf = tuple(int(x) for x in p[i + 1:i + 6])
        p = p[:i]
    cmd = p[0]
    if cmd == "CFG":            # CFG <ความเร็วเดิน mm/s> <ความเร็วเลี้ยว deg/s>
        cfg_v, cfg_w = int(p[1]), int(p[2])
        apply_speed(cfg_v, cfg_w)
    elif cmd == "V":            # V <speed> <turn_rate>  ขับต่อเนื่อง (กดปุ่มค้าง)
        set_drive(int(p[1]), int(p[2]))
    elif cmd == "ARM":          # ARM <A|B> <speed>  (0 = หยุดและล็อกตำแหน่ง)
        set_arm(p[1], int(p[2]))
    elif cmd == "RST":          # ตั้งจุดเริ่มต้น (ทิศ + ตำแหน่งแขน)
        reset_origin(True)
    elif cmd == "RSTH":         # ตั้งทิศเริ่มต้นใหม่ (ใช้ตอนเล่นหลายรอบ)
        reset_origin(False)
    elif cmd == "S":            # S <mm>  เดินตรงตามระยะที่วัดได้
        finish(motion_straight(int(p[1]), pf))
    elif cmd == "TH":           # TH <ทิศปลายทาง 0-359> : เลือกหมุนทางสั้นที่สุด
        target = int(p[1]) % 360
        delta = shortest_turn(round(heading()) % 360, target)
        finish(motion_turn(delta, pf))
    elif cmd == "MV":           # MV <mm> <ทิศเดิน> <ทิศหันกลับ> : ย้ายตำแหน่งไปทิศนั้น แล้วหันกลับทิศเดิม
        ok = motion_turn(shortest_turn(round(heading()) % 360, int(p[2]) % 360))
        if ok:
            ok = motion_straight(int(p[1]), pf)
        if ok:
            ok = motion_turn(shortest_turn(round(heading()) % 360, int(p[3]) % 360))
        finish(ok)
    elif cmd == "AR":           # AR <x> <y> <รัศมี> <มุม> : รัศมี 0 = เดินตรง <มุม> มม.
        if int(p[3]) == 0:
            finish(motion_straight(int(p[4]), pf))
        else:
            finish(motion_arc(int(p[3]), int(p[4]), pf))
    elif cmd == "C":            # C <v> <w> <ระยะ> <องศา>  ขับโค้ง
        finish(run_curve(int(p[1]), int(p[2]), int(p[3]), int(p[4])))
    elif cmd == "MA":           # MA <A|B> <speed> <มุมปลายทาง>  แขนไปตำแหน่งนั้น
        finish(run_arm(p[1], abs(int(p[2])), int(p[3])))
    elif cmd == "Q":
        robot.stop()
        for a in arms.values():
            if a:
                a.stop()
        raise SystemExit


print("READY", VERSION)
while True:
    pump()
    if aborted:
        aborted = False
    if pending:
        line = pending.pop(0)
        try:
            handle(line.split())
        except SystemExit:
            break
        except Exception as e:
            print("ERR", line, e)
    else:
        wait(5)
