import re

NAME = "IMU data"
SHORT = "IMU"
DESCRIPTION = "Parses [SIMU----] lines (quaternion, linear accel, temperature; acc/mag/gyr/euler/grav only when extended data is present)"
WINDOW = 60
CARDS = False

NUM = r"([+-]?\d+)"
META_RE = re.compile(r"\[SIMU-+\]\s+MetadataIMU\s*\([^)]*\):\s*\[([^\]]*)\]\s*\[([^\]]*)\]\s*\(\s*" + NUM + r"\s*\)")
EXT_RE = re.compile(r"\[SIMU-+\]\s+IMU_EXTENDED\s+(.*)")
GROUP_RE = re.compile(r"(\w+):\s*" + NUM + r",\s*" + NUM + r",\s*" + NUM)

QUAT = ["w", "x", "y", "z"]
AXES = ["x", "y", "z"]
EXT_NAMES = {"acc": "Acceleration", "mag": "Magnetometer", "gyr": "Gyroscope", "eulr": "Euler", "grav": "Gravity"}


def _ints(text):
    return [int(v) for v in re.findall(r"[+-]?\d+", text)]


def extract(line):
    m = META_RE.search(line)
    if m:
        quat, lin, temp = _ints(m.group(1)), _ints(m.group(2)), int(m.group(3))
        out = [{"series": "Quaternion", "trace": n, "value": v} for n, v in zip(QUAT, quat)]
        out += [{"series": "Linear acceleration", "trace": n, "value": v} for n, v in zip(AXES, lin)]
        out.append({"series": "Temperature", "value": temp})
        return out
    m = EXT_RE.search(line)
    if m:
        out = []
        for key, a, b, c in GROUP_RE.findall(m.group(1)):
            name = EXT_NAMES.get(key, key)
            out += [{"series": name, "trace": n, "value": int(v)} for n, v in zip(AXES, (a, b, c))]
        return out or None
    return None
