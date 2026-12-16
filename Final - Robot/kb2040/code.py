import sys
import time
import board
import analogio
import supervisor

WINDOW_NS = 50_000_000
SETTLE_READS = 10
HISTORY_LEN = 10

CLIP_LOW_V = 0.05
CLIP_HIGH_V = 2.75
TARGET_ZERO_LOW_V = 0.2
TARGET_ZERO_HIGH_V = 0.5
MIN_POINT_DELTA_V = 0.005
QUAD_IMPROVEMENT = 0.7

STABLE_BAND_G = 3.0
REPORT_CHANGE_G = 2.0
ZERO_TRACK_G = 2.0
ZERO_TRACK_RATE = 0.1

SAVED_CAL = (0.0, 0.0)

sensor = analogio.AnalogIn(board.A1)
volts_per_count = sensor.reference_voltage / 65535

tare_volts = 0.0
cal = SAVED_CAL
cal_points = []
history = []
last_volts = 0.0
stable_reported = None
line_buffer = ""


def read_volts():
    total = 0
    count = 0
    end = time.monotonic_ns() + WINDOW_NS
    while time.monotonic_ns() < end:
        total += sensor.value
        count += 1
    return (total / count) * volts_per_count


def read_settled():
    return sum(read_volts() for _ in range(SETTLE_READS)) / SETTLE_READS


def is_clipped(v):
    return v <= CLIP_LOW_V or v >= CLIP_HIGH_V


def is_calibrated():
    return cal[0] != 0.0


def model(coeffs, x):
    return coeffs[0] * x + coeffs[1] * x * x


def to_grams(v):
    return model(cal, v - tare_volts)


def fit_linear(points):
    sxx = sum(x * x for x, _ in points)
    sxg = sum(x * g for x, g in points)
    return (sxg / sxx, 0.0)


def fit_quadratic(points):
    s2 = sum(x ** 2 for x, _ in points)
    s3 = sum(x ** 3 for x, _ in points)
    s4 = sum(x ** 4 for x, _ in points)
    t1 = sum(x * g for x, g in points)
    t2 = sum(x * x * g for x, g in points)
    det = s2 * s4 - s3 * s3
    if det <= 1e-6 * s2 * s4:
        return None
    return ((t1 * s4 - t2 * s3) / det, (s2 * t2 - s3 * t1) / det)


def rms_error(coeffs, points):
    return (sum((model(coeffs, x) - g) ** 2 for x, g in points) / len(points)) ** 0.5


def tare():
    global tare_volts, stable_reported
    tare_volts = read_settled()
    history.clear()
    stable_reported = None
    print(f"# tare = {tare_volts:.4f} V")
    if tare_volts <= CLIP_LOW_V:
        print("# zero is at the floor: turn the pot to raise Vref")
    elif not TARGET_ZERO_LOW_V <= tare_volts <= TARGET_ZERO_HIGH_V:
        print(f"# adjust pot for a zero between {TARGET_ZERO_LOW_V} and {TARGET_ZERO_HIGH_V} V, then send t")


def settled_delta(known_grams):
    if known_grams <= 0:
        print("# give the weight in grams, e.g. a 200")
        return None
    v = read_settled()
    if is_clipped(v):
        print(f"# reading {v:.4f} V is clipped: use a lighter weight or lower Rbig")
        return None
    delta = v - tare_volts
    if delta < MIN_POINT_DELTA_V:
        print(f"# change of {delta * 1000:.1f} mV is too small or negative: check load direction")
        return None
    return delta


def add_point(known_grams):
    delta = settled_delta(known_grams)
    if delta is None:
        return
    cal_points.append((delta, known_grams))
    print(f"# point {len(cal_points)}: {known_grams:.1f} g at {delta * 1000:.1f} mV")


def quick_calibrate(known_grams):
    global cal
    delta = settled_delta(known_grams)
    if delta is None:
        return
    cal = (known_grams / delta, 0.0)
    print(f"# single-point calibration: {1000 / cal[0]:.3f} mV/g")
    print(f"# SAVED_CAL = ({cal[0]:.4f}, 0.0)")
    print_status()


def fit():
    global cal
    if not cal_points:
        print("# no points: add some with a <grams>")
        return
    linear = fit_linear(cal_points)
    linear_rms = rms_error(linear, cal_points)
    chosen, name = linear, "linear"
    if len(cal_points) >= 3:
        quad = fit_quadratic(cal_points)
        if quad is not None:
            quad_rms = rms_error(quad, cal_points)
            print(f"# rms error: linear {linear_rms:.2f} g, quadratic {quad_rms:.2f} g")
            if quad_rms < QUAD_IMPROVEMENT * linear_rms:
                chosen, name = quad, "quadratic"
    else:
        print(f"# rms error: linear {linear_rms:.2f} g (add 3+ points to test a curve)")
    cal = chosen
    print(f"# using {name} fit")
    print("#    load   predicted   error")
    for x, g in sorted(cal_points, key=lambda p: p[1]):
        p = model(cal, x)
        print(f"# {g:7.1f} {p:10.1f} {p - g:8.1f}")
    print(f"# SAVED_CAL = ({cal[0]:.4f}, {cal[1]:.4f})")
    print_status()


def list_points():
    if not cal_points:
        print("# no points")
    for i, (x, g) in enumerate(cal_points, 1):
        print(f"# {i}: {g:.1f} g at {x * 1000:.1f} mV")


def print_status():
    # one machine-readable line so a listener (the Pi) knows the plot units
    units = "g" if is_calibrated() else "mV"
    print(f"# status: units={units} tare={tare_volts:.4f} cal={cal[0]:.4f},{cal[1]:.4f}")


def print_help():
    print("# t = tare | a <g> = add cal point | f = fit | l = list points | x = clear points")
    print("# c <g> = quick one-point cal | v = show volts | s = status | h = help")
    print("# plot: (raw, filtered) in grams once calibrated, mV before")


def handle_command(line):
    cmd = line[0].lower()
    arg = line[1:].strip()
    try:
        value = float(arg) if arg else 0.0
    except ValueError:
        value = 0.0
    if cmd == "t":
        tare()
    elif cmd == "a":
        add_point(value)
    elif cmd == "f":
        fit()
    elif cmd == "l":
        list_points()
    elif cmd == "x":
        cal_points.clear()
        print("# points cleared")
    elif cmd == "c":
        quick_calibrate(value)
    elif cmd == "v":
        print(f"# Vout = {last_volts:.4f} V, tare = {tare_volts:.4f} V")
    elif cmd == "s":
        print_status()
    elif cmd == "h":
        print_help()
    else:
        print("# unknown command")
        print_help()


def poll_serial():
    global line_buffer
    while supervisor.runtime.serial_bytes_available:
        ch = sys.stdin.read(1)
        if ch in "\r\n":
            line = line_buffer.strip()
            line_buffer = ""
            if line:
                handle_command(line)
        else:
            line_buffer += ch


def track_stability(mean_v):
    global tare_volts, stable_reported
    if not is_calibrated() or len(history) < HISTORY_LEN:
        return
    spread = abs(to_grams(max(history)) - to_grams(min(history)))
    if spread > STABLE_BAND_G:
        return
    grams = to_grams(mean_v)
    if abs(grams) < ZERO_TRACK_G:
        tare_volts += ZERO_TRACK_RATE * (mean_v - tare_volts)
        grams = to_grams(mean_v)
    if stable_reported is None or abs(grams - stable_reported) > REPORT_CHANGE_G:
        print(f"# stable: {grams:.1f} g")
        stable_reported = grams


print_help()
print("# taring: keep the load cell unloaded")
tare()
print_status()
was_clipped = False

while True:
    poll_serial()
    v = read_volts()
    last_volts = v
    clipped = is_clipped(v)
    if clipped and not was_clipped:
        print(f"# clipped at {v:.3f} V: reading is out of range")
    elif was_clipped and not clipped:
        print("# back in range")
    was_clipped = clipped

    history.append(v)
    if len(history) > HISTORY_LEN:
        history.pop(0)
    mean_v = sum(history) / len(history)
    track_stability(mean_v)

    if is_calibrated():
        print(f"({to_grams(v):.1f}, {to_grams(mean_v):.1f})")
    else:
        print(f"({(v - tare_volts) * 1000:.1f}, {(mean_v - tare_volts) * 1000:.1f})")
