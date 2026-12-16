import re

NAME = "Telemetry"
SHORT = "Telemetry"
DESCRIPTION = "Parses [TELEMTRY] text lines: battery, boat relative velocity/accel, and boat global attitude (dials). MainSail/Wind are ignored"
WINDOW = 60
CARDS = False
YRANGES = {"Battery total (V)": (14, 18), "Battery cells (V)": (3, 5)}
DIALS = ["roll", "pitch", "heading"]  # series drawn as spinning dials instead of graphs

NUM = r"([+-]?\d+)"
BATT_RE = re.compile(r"TelemetryBattery:\s*" + NUM + r"\s*mV\s*\[\s*" + NUM + r"\s*\|\s*" + NUM + r"\s*\|\s*" + NUM + r"\s*\|\s*" + NUM + r"\s*\]")
REL_RE = re.compile(r"TelemetryBoatRelative:\s*linV\[([^\]]*)\],\s*linA\[([^\]]*)\]")
GLOB_RE = re.compile(r"TelemetryBoatGlobal:\s*angP\[\s*" + NUM + r"\s*\|\s*" + NUM + r"\s*\]\s*head\[\s*" + NUM + r"\s*\]")

AXES = ["x", "y", "z"]


def _ints(text):
    return [int(v) for v in re.findall(r"[+-]?\d+", text)]


def extract(line):
    m = BATT_RE.search(line)
    if m:
        total, cells = int(m.group(1)), [int(m.group(i)) for i in range(2, 6)]
        out = [{"series": "Battery total (V)", "value": total / 1000}]
        out += [{"series": "Battery cells (V)", "trace": f"c{i + 1}", "value": v / 1000} for i, v in enumerate(cells)]
        return out
    m = REL_RE.search(line)
    if m:
        out = [{"series": "Linear velocity", "trace": n, "value": v} for n, v in zip(AXES, _ints(m.group(1)))]
        out += [{"series": "Linear acceleration", "trace": n, "value": v} for n, v in zip(AXES, _ints(m.group(2)))]
        return out
    m = GLOB_RE.search(line)
    if m:
        return [{"series": "roll", "value": int(m.group(1))},
                {"series": "pitch", "value": int(m.group(2))},
                {"series": "heading", "value": int(m.group(3))}]
    return None
