import re

NAME = "GPS map"
SHORT = "GPS map"
DESCRIPTION = "Map of the raw GPS (MetadataGPS2) path and the smoothed telemetry (TelemetryBoatGlobal) path"
DISPLAY = "map"
CARDS = False

NUM = r"([+-]?\d+)"
RAW_RE = re.compile(r"MetadataGPS2:.*?\}\[[0-9A-Fa-f]+\],\s*" + NUM + r"\s+" + NUM + r"\s+" + NUM)
TEL_RE = re.compile(r"TelemetryBoatGlobal:.*?GPS\[\s*" + NUM + r"\.(\d+)\s*\|\s*" + NUM + r"\.(\d+)\s*\]")


def _deg(whole, frac):
    v = abs(int(whole)) + int(frac) / 10 ** len(frac)
    return -v if whole.startswith("-") else v


def extract(line):
    m = RAW_RE.search(line)
    if m:
        lon, lat = int(m.group(1)) / 1e7, int(m.group(2)) / 1e7  # 1e-7 degree units
        if lat or lon:
            return [{"series": "raw GPS lat", "value": lat}, {"series": "raw GPS lon", "value": lon}]
        return None
    m = TEL_RE.search(line)
    if m:
        lat, lon = _deg(m.group(1), m.group(2)), _deg(m.group(3), m.group(4))
        if lat or lon:
            return [{"series": "telemetry lat", "value": lat}, {"series": "telemetry lon", "value": lon}]
    return None
