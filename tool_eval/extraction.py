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
        return episode(app, c, key, folder, mode, gui, noise)
