"""T03 adapter. The layout is fixed, independent of robustness condition."""

from pathlib import Path


class Extraction:
    task = "T03-out"
    config = Path(__file__).parent / "configs/t03.json"
    assets = ("robot/sr5_rg75/usd", "instruments/ct-g165r")

    def run(self, app, c, key, folder, mode, gui, noise):
        from .episode51 import episode

        if c["t03_slot"] != 4 or c["instrument_yaw_deg"] != -90:
            raise ValueError("SR5 trajectory requires S04 at -90 degrees")
        if c.get("layout", "both") not in {"both", "empty", "left", "right"}:
            raise ValueError("unknown fixed layout")
        if c["control_hz"] <= 0 or c["hz"] < 60 or c["hz"] % c["control_hz"]:
            raise ValueError("invalid clock")
        geometry = c["tools"][key[1]].get("geometry", {})
        allowed = {
            "tool_handle",
            "fork_depth",
            "tine_width",
            "tine_length",
            "tine_radius",
            "shaft_offset",
            "keeper_offset",
            "bridge_to_cap",
        }
        if set(geometry) - allowed:
            raise ValueError("tool cannot override protocol")
        c = c | geometry
        return episode(app, c, key, folder, mode, gui, noise)
