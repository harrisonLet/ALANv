import re

NAME = "GPS graphs"
SHORT = "GPS graphs"
DESCRIPTION = "GPS velocity/altitude/ground speed (MetadataGPS2), telemetry velocity, and a heading dial comparing GPS and telemetry"
WINDOW = 120
CARDS = False
DIALS = ["heading"]

NUM = r"([+-]?\d+)"
RAW_RE = re.compile(r"MetadataGPS2:.*?\}\[[0-9A-Fa-f]+\],\s*" + NUM + r"\s+" + NUM + r"\s+" + NUM
                    + r"\s*\{[^}]*\}\[[0-9A-Fa-f]+\],\s*" + NUM + r"\s+" + NUM + r"\s+" + NUM + r"\s+" + NUM
                    + r"\s*\{\d+\},\s*" + NUM)
REL_RE = re.compile(r"TelemetryBoatRelative:\s*linV\[([^\]]*)\]")
GLOB_RE = re.compile(r"TelemetryBoatGlobal:.*?head\[\s*" + NUM + r"\s*\]")


def extract(line):
    m = RAW_RE.search(line)
    if m:
        alt, vn, ve, vd, vg, head = (int(m.group(i)) for i in (3, 4, 5, 6, 7, 8))
        # u-blox units: altitude mm, velocity mm/s, heading 1e-5 degrees
        out = [{"series": "GPS velocity (m/s)", "trace": n, "value": v / 1000} for n, v in (("north", vn), ("east", ve), ("down", vd))]
        out += [{"series": "GPS ground speed (m/s)", "value": vg / 1000},
                {"series": "GPS altitude (m)", "value": alt / 1000},
                {"series": "heading", "trace": "gps", "value": round(head / 1e5, 1)}]
        return out
    m = REL_RE.search(line)
    if m:
        vals = [int(v) for v in re.findall(r"[+-]?\d+", m.group(1))]
        return [{"series": "Telemetry velocity", "trace": n, "value": v} for n, v in zip(("heave", "surge", "sway"), vals)]
    m = GLOB_RE.search(line)
    if m:
        return [{"series": "heading", "trace": "telemetry", "value": int(m.group(1))}]
    return None
