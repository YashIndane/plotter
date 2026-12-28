#!/usr/bin/env python3
"""
plot_gcode.py  (runs on Raspberry Pi Zero 2 W)

Plots G-code from image_to_gcode.py using pigpio DMA waveforms, with
acceleration and corner-speed look-ahead.

Before every run: put the pen at the BOTTOM-LEFT origin, lifted a few mm.
There are no end stops, so this position is taken as (0,0).

Commands (start the daemon first: sudo pigpiod):
    python3 plot_gcode.py --test-sensor        check the IR sensor
    python3 plot_gcode.py --test-z             check pen down / up
    python3 plot_gcode.py --move 50 0          jog X +50 mm (pen not touched)
    python3 plot_gcode.py --square 100         calibration square
    python3 plot_gcode.py art.gcode --dry-run  validate only, no hardware
    python3 plot_gcode.py art.gcode --frame    trace the outline, pen up
    python3 plot_gcode.py art.gcode            plot

Ctrl+C once : finish the current stroke, lift, return home.
Ctrl+C twice: stop immediately (position is lost).
"""
import argparse
import math
import re
import signal
import sys
import time

# ---------------- wiring (BCM) ----------------
X_STEP, X_DIR, X_EN = 19, 13, 12
Y_STEP, Y_DIR, Y_EN = 18, 24, 4
Z_A, Z_B = 5, 6          # L293D inputs
IR_PIN = 17              # LOW = pen touching paper
ENABLE_LEVEL = 1         # this HAT: enable is active high

# ---------------- machine ----------------
MAX_X, MAX_Y = 380.0, 330.0
STEPS_PER_MM = 200 * 8 / (20 * 2.0)     # = 40
X_INVERT = True          # flip if X runs the wrong way
Y_INVERT = True          # flip if Y runs the wrong way

# ---------------- motion (mm, seconds) ----------------
DRAW_SPEED = 30.0        # default if the file has no F
MAX_SPEED = 80.0
TRAVEL_SPEED = 60.0
MIN_SPEED = 5.0
ACCEL = 400.0
JUNCTION_DEV = 0.05
SMOOTH_MM = 0.25         # removes pixel stair-steps; 0 = off

# ---------------- Z axis ----------------
Z_DOWN_A, Z_DOWN_B = 0, 1     # pin 5 low, pin 6 high = down
Z_UP_A, Z_UP_B = 1, 0         # pin 5 high, pin 6 low = up
Z_DOWN_DUTY = 200             # 0-255, lower = gentler approach
Z_UP_DUTY = 255
Z_UP_TIME = 0.50              # seconds; tune with --test-z
Z_DOWN_TIMEOUT = 5.0          # safety stop if the sensor never triggers
Z_SETTLE = 0.10

STEP_PULSE_US = 5
DIR_SETUP_US = 5
PULSES_PER_WAVE = 1500


class PlotError(Exception):
    pass


# =============== G-code parsing ===============
def parse_gcode(path):
    """Return a list of ops: ('move', points, speed, drawing), ('down',),
    ('up',), ('dwell', seconds). Everything is validated before moving."""
    ops, pos, pen, feed = [], (0.0, 0.0), False, DRAW_SPEED

    def move(target, speed, drawing):
        nonlocal pos
        x, y = target
        if not (-0.001 <= x <= MAX_X + 0.001 and -0.001 <= y <= MAX_Y + 0.001):
            raise PlotError(f"X{x} Y{y} is outside {MAX_X} x {MAX_Y} mm")
        last = ops[-1] if ops else None
        if last and last[0] == "move" and last[2] == speed and last[3] == drawing:
            last[1].append(target)
        else:
            ops.append(("move", [pos, target], speed, drawing))
        pos = target

    def set_pen(down):
        nonlocal pen
        if down != pen:
            ops.append(("down",) if down else ("up",))
            pen = down

    with open(path, encoding="utf-8", errors="replace") as fh:
        for num, raw in enumerate(fh, 1):
            text = re.sub(r"\(.*?\)", "", raw.split(";")[0]).upper().strip()
            if not text:
                continue
            try:
                words = re.findall(r"([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))", text)
                if not words:
                    raise PlotError("cannot read line")
                args = {k: float(v) for k, v in words}
                letter, code = words[0][0], int(float(words[0][1]))
                if "F" in args:
                    if args["F"] <= 0:
                        raise PlotError("F must be positive")
                    feed = min(args["F"] / 60.0, MAX_SPEED)
                if letter == "G" and code in (0, 1):
                    if code == 0:
                        set_pen(False)     # never drag the pen on a rapid
                    if "X" in args or "Y" in args:
                        target = (args.get("X", pos[0]), args.get("Y", pos[1]))
                        move(target, TRAVEL_SPEED if code == 0 else feed, pen)
                elif letter == "G" and code == 4:
                    ops.append(("dwell", args.get("S", args.get("P", 0) / 1000)))
                elif letter == "G" and code == 28:
                    set_pen(False)
                    move((0.0, 0.0), TRAVEL_SPEED, False)
                elif letter == "M" and code == 3:
                    set_pen(True)
                elif letter == "M" and code == 5:
                    set_pen(False)
                elif letter == "M" and code in (2, 30):
                    break
                elif (letter, code) in (("G", 21), ("G", 90), ("M", 17), ("M", 18)):
                    pass
                elif letter != "F":
                    raise PlotError(f"unsupported command {letter}{code}")
            except PlotError as err:
                raise PlotError(f"line {num}: {err} -> {raw.strip()}")
    set_pen(False)
    return ops


# =============== motion planning ===============
def smooth(points, tol):
    """Douglas-Peucker: drop points that lie within tol steps of a straight line."""
    if tol <= 0 or len(points) < 3:
        return points
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        a, b = stack.pop()
        (ax, ay), (bx, by) = points[a], points[b]
        dx, dy = bx - ax, by - ay
        len2 = dx * dx + dy * dy
        worst, index = tol, None
        for i in range(a + 1, b):
            px, py = points[i][0] - ax, points[i][1] - ay
            # distance to the segment (also works for closed loops, a == b)
            t = max(0.0, min(1.0, (px * dx + py * dy) / len2)) if len2 else 0.0
            d = math.hypot(px - t * dx, py - t * dy)
            if d > worst:
                worst, index = d, i
        if index is not None:
            keep[index] = True
            stack += [(a, index), (index, b)]
    return [p for p, k in zip(points, keep) if k]


def plan(points, speed):
    """points: integer step coordinates. Returns segments with entry/exit speed."""
    segs = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        dx, dy = x1 - x0, y1 - y0
        if dx or dy:
            dist = math.hypot(dx, dy)
            segs.append((dx, dy, dist / STEPS_PER_MM, dx / dist, dy / dist))
    if not segs:
        return []
    v = [MIN_SPEED] * (len(segs) + 1)
    for i in range(1, len(segs)):
        a, b = segs[i - 1], segs[i]
        cos_t = -(a[3] * b[3] + a[4] * b[4])
        if cos_t < -0.999999:                      # straight on
            v[i] = speed
        elif cos_t < 0.999999:
            s = math.sqrt(0.5 * (1 - cos_t))
            radius = JUNCTION_DEV * s / (1 - s)
            v[i] = max(MIN_SPEED, min(speed, math.sqrt(ACCEL * radius)))
    for i in range(len(segs) - 1, 0, -1):          # must be able to brake
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * ACCEL * segs[i][2]))
    for i in range(1, len(segs)):                  # must be able to reach
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * ACCEL * segs[i - 1][2]))
    return [(s[0], s[1], s[2], v[i], v[i + 1]) for i, s in enumerate(segs)]


def pulse_stream(segments, speed):
    """Yield (gpio_on_mask, gpio_off_mask, microseconds)."""
    dirs = None
    carry = 0.0
    for dx, dy, dist, v0, v1 in segments:
        want = ((dx >= 0) != X_INVERT, (dy >= 0) != Y_INVERT)
        if dirs is None:
            want_x, want_y = want
        else:
            # keep an idle axis' direction unchanged
            want_x = want[0] if dx else dirs[0]
            want_y = want[1] if dy else dirs[1]
        if (want_x, want_y) != dirs:
            dirs = (want_x, want_y)
            on = (want_x << X_DIR) | (want_y << Y_DIR)
            off = ((not want_x) << X_DIR) | ((not want_y) << Y_DIR)
            yield on, off, DIR_SETUP_US

        ax, ay = abs(dx), abs(dy)
        n = max(ax, ay)
        ds = dist / n
        ex = ey = n // 2
        for i in range(n):                         # Bresenham
            mask = 0
            ex += ax
            if ex >= n:
                ex -= n
                mask |= 1 << X_STEP
            ey += ay
            if ey >= n:
                ey -= n
                mask |= 1 << Y_STEP
            s = (i + 0.5) * ds
            v = min(speed, math.sqrt(v0 * v0 + 2 * ACCEL * s),
                    math.sqrt(v1 * v1 + 2 * ACCEL * (dist - s)))
            exact = ds / max(v, MIN_SPEED) * 1e6 + carry
            us = int(exact)
            carry = exact - us
            yield mask, 0, STEP_PULSE_US
            yield 0, mask, max(STEP_PULSE_US, us - STEP_PULSE_US)


# =============== hardware ===============
class Plotter:
    def __init__(self):
        import pigpio
        self.pigpio = pigpio
        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise PlotError("pigpio daemon not running: sudo pigpiod")
        self.pos = (0, 0)            # in steps
        self.pen_is_down = False
        self.abort_requested = False

        for pin in (X_STEP, X_DIR, Y_STEP, Y_DIR, Z_A, Z_B):
            self.pi.set_mode(pin, pigpio.OUTPUT)
            self.pi.write(pin, 0)
        for pin in (X_EN, Y_EN):
            self.pi.set_mode(pin, pigpio.OUTPUT)
            self.pi.write(pin, 1 - ENABLE_LEVEL)
        self.pi.set_mode(IR_PIN, pigpio.INPUT)
        self.pi.set_pull_up_down(IR_PIN, pigpio.PUD_UP)
        self.pi.set_glitch_filter(IR_PIN, 500)
        self.pi.wave_clear()

    def enable(self, on):
        for pin in (X_EN, Y_EN):
            self.pi.write(pin, ENABLE_LEVEL if on else 1 - ENABLE_LEVEL)
        time.sleep(0.05)

    def touching(self):
        return self.pi.read(IR_PIN) == 0

    # ---- Z ----
    def z_stop(self):
        self.pi.write(Z_A, 0)
        self.pi.write(Z_B, 0)

    def z_drive(self, a, b, duty):
        self.pi.set_PWM_dutycycle(Z_A, duty * a)
        self.pi.set_PWM_dutycycle(Z_B, duty * b)

    def pen_down(self):
        self.pen_is_down = True      # set first so cleanup will lift
        if not self.touching():
            cb = self.pi.callback(IR_PIN, self.pigpio.FALLING_EDGE,
                                  lambda *_: self.z_stop())
            try:
                start = time.monotonic()
                self.z_drive(Z_DOWN_A, Z_DOWN_B, Z_DOWN_DUTY)
                while not self.touching():
                    if time.monotonic() - start > Z_DOWN_TIMEOUT:
                        raise PlotError("Pen never reached the paper. Check the "
                                        "IR sensor and Z motor direction.")
                    time.sleep(0.001)
            finally:
                self.z_stop()
                cb.cancel()
        time.sleep(Z_SETTLE)

    def pen_up(self):
        if not (self.pen_is_down or self.touching()):
            return
        try:
            self.z_drive(Z_UP_A, Z_UP_B, Z_UP_DUTY)
            time.sleep(Z_UP_TIME)
        finally:
            self.z_stop()
        time.sleep(Z_SETTLE)
        self.pen_is_down = False
        if self.touching():
            raise PlotError("Sensor still reads 'touching' after lifting. "
                            "Increase Z_UP_TIME or check the Z wiring.")

    # ---- XY ----
    def move(self, points_mm, speed):
        """Run a continuous polyline. points_mm[0] is the current position."""
        steps = [self.pos] + [(round(x * STEPS_PER_MM), round(y * STEPS_PER_MM))
                              for x, y in points_mm[1:]]
        segments = plan(smooth(steps, SMOOTH_MM * STEPS_PER_MM), speed)
        if not segments:
            return
        buf, previous, total_us = [], None, 0
        start = time.monotonic()
        for item in pulse_stream(segments, speed):
            buf.append(self.pigpio.pulse(*item))
            total_us += item[2]
            if len(buf) >= PULSES_PER_WAVE:
                previous = self._send(buf, previous)
                buf = []
        if buf:
            previous = self._send(buf, previous)
        limit = start + total_us / 1e6 + 3.0       # watchdog
        while self.pi.wave_tx_busy():
            if time.monotonic() > limit:
                self.pi.wave_tx_stop()
                raise PlotError("Move ran longer than planned, motors stopped.")
            time.sleep(0.002)
        self.pi.wave_delete(previous)
        self.pos = steps[-1]

    def _send(self, pulses, previous):
        """Queue a wave behind the one playing, so there is no gap."""
        self.pi.wave_add_new()
        self.pi.wave_add_generic(pulses)
        wave = self.pi.wave_create_and_pad(30)
        # SYNC only if a wave of this move is still playing. Using it on an
        # idle DMA can make a short wave repeat for ever.
        if previous is not None and self.pi.wave_tx_busy():
            mode = self.pigpio.WAVE_MODE_ONE_SHOT_SYNC
        else:
            mode = self.pigpio.WAVE_MODE_ONE_SHOT
        self.pi.wave_send_using_mode(wave, mode)
        if previous is not None:
            deadline = time.monotonic() + 10
            while self.pi.wave_tx_at() == previous:
                if time.monotonic() > deadline:
                    self.pi.wave_tx_stop()
                    raise PlotError("Wave did not advance, motors stopped.")
                time.sleep(0.002)
            self.pi.wave_delete(previous)
        return wave

    def goto(self, x, y, speed=TRAVEL_SPEED):
        here = (self.pos[0] / STEPS_PER_MM, self.pos[1] / STEPS_PER_MM)
        self.move([here, (x, y)], speed)

    # ---- jobs ----
    def run(self, ops):
        total = sum(1 for o in ops if o[0] == "down")
        done, last_report = 0, 0.0
        for op in ops:
            # stop only between strokes, i.e. when the pen is up
            if self.abort_requested and not self.pen_is_down:
                print("\nStopping as requested.")
                break
            if op[0] == "move":
                self.move(op[1], op[2])
            elif op[0] == "down":
                self.pen_down()
            elif op[0] == "up":
                self.pen_up()
                done += 1
                if time.monotonic() - last_report > 2 or done == total:
                    print(f"\rStroke {done}/{total}", end="", flush=True)
                    last_report = time.monotonic()
            else:
                time.sleep(op[1])
        print()

    def close(self, emergency=False):
        try:
            self.pi.wave_tx_stop()
            self.z_stop()
            if not emergency:
                self.pen_up()
            elif self.pen_is_down or self.touching():
                self.z_drive(Z_UP_A, Z_UP_B, Z_UP_DUTY)
                time.sleep(Z_UP_TIME)
        finally:
            self.z_stop()
            self.enable(False)
            self.pi.write(X_STEP, 0)
            self.pi.write(Y_STEP, 0)
            self.pi.wave_clear()
            self.pi.stop()


# =============== main ===============
def square_ops(size):
    pts = [(0, 0), (size, 0), (size, size), (0, size), (0, 0), (size, size)]
    return [("down",), ("move", pts, DRAW_SPEED, True), ("up",)]


def frame_points(ops):
    drawn = [p for o in ops if o[0] == "move" and o[3] for p in o[1]]
    if not drawn:
        raise PlotError("File has nothing to draw.")
    xs, ys = zip(*drawn)
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    print(f"Drawing occupies X {x0:.1f}..{x1:.1f}  Y {y0:.1f}..{y1:.1f} mm")
    return [(0, 0), (x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0), (0, 0)]


def main():
    ap = argparse.ArgumentParser(description="Pi pen plotter")
    ap.add_argument("file", nargs="?")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--frame", action="store_true")
    ap.add_argument("--square", type=float, metavar="MM")
    ap.add_argument("--move", type=float, nargs=2, metavar=("DX", "DY"))
    ap.add_argument("--test-z", action="store_true")
    ap.add_argument("--test-sensor", action="store_true")
    args = ap.parse_args()

    ops = None
    if args.file:
        ops = parse_gcode(args.file)
        strokes = sum(1 for o in ops if o[0] == "down")
        print(f"File OK: {strokes} strokes, all inside the bed.")
    elif args.square is not None:
        if not 0 < args.square <= min(MAX_X, MAX_Y):
            raise PlotError("Square size is out of range.")
        ops = square_ops(args.square)
    elif not (args.move or args.test_z or args.test_sensor):
        ap.error("give a G-code file or a test option")
    if args.dry_run:
        return
    if args.move and (abs(args.move[0]) > MAX_X or abs(args.move[1]) > MAX_Y):
        raise PlotError("Jog is longer than the axis.")

    plotter = Plotter()

    def on_signal(*_):
        if plotter.abort_requested:
            raise KeyboardInterrupt
        plotter.abort_requested = True
        print("\nWill stop after this stroke (Ctrl+C again to stop NOW).")

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    emergency = False
    try:
        if args.test_sensor:
            print("Block / unblock the sensor (15 s)...")
            for _ in range(75):
                print("TOUCHING (LOW)" if plotter.touching() else "clear (HIGH)")
                time.sleep(0.2)
        elif args.test_z:
            plotter.pen_down()
            print("Pen down. Lifting in 3 s...")
            time.sleep(3)
            plotter.pen_up()
        else:
            plotter.pen_up()
            plotter.enable(True)
            if args.move:
                # manual jog: relative, no soft limits, watch the carriage
                plotter.goto(*args.move, speed=30)
            else:
                if args.frame:
                    plotter.move(frame_points(ops), TRAVEL_SPEED)
                else:
                    plotter.run(ops)
                    plotter.pen_up()
                    plotter.goto(0, 0)
                print("Done.")
    except (KeyboardInterrupt, Exception):
        emergency = True
        print("\nStopped. Push the carriage back to the origin by hand "
              "before the next run.")
        raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        plotter.close(emergency)


if __name__ == "__main__":
    try:
        main()
    except PlotError as err:
        sys.exit(f"ERROR: {err}")
    except KeyboardInterrupt:
        sys.exit(1)
