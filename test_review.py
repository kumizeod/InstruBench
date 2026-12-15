from tempfile import TemporaryDirectory
from unittest.mock import patch
from review import review, write, Path
from pipeline import unpack, prepare
import zipfile


def main():
    with TemporaryDirectory() as tmp:
        s = Path(tmp)
        (s / "lab.usda").touch()
        cfg = dict(source="scan", claude="auto", tolerance_mm=1)
        write(
            s / "report.json",
            dict(
                assets_resolved=True,
                instruments={
                    "Unit": dict(
                        depth_holdout={"v": dict(p95_abs_mm=0.4, paired_coverage=0.98)}
                    )
                },
            ),
        )
        good = dict(verdict="proceed", reason="GPT-only marker", next_check="test")
        with (
            patch("models.gpt", return_value=good),
            patch("models.claude", return_value=good) as independent,
        ):
            assert review(s, cfg)["decision"] == "candidate" and not independent.called
            result = review(s, cfg, dict(score=42, pass_at=80, direction="higher"))
            assert result["decision"] == "needs_review" and independent.call_count == 1
            assert "GPT-only marker" not in independent.call_args.args[0]
            independent.side_effect = RuntimeError("No credentials")
            assert review(s, dict(cfg, claude="manual"))["decision"] == "needs_review"
            assert review(s, dict(cfg, claude="off"))["claude"] is None
        for source in ["vendor", "open"]:
            z = s / (source + ".zip")
            with zipfile.ZipFile(z, "w") as w:
                w.writestr(
                    "pipeline.json",
                    '{"source":"'
                    + source
                    + '","scale":0.001,"xyz_mm":[50,0,0],"yaw_deg":0}',
                )
                w.writestr("cell.json", '{"rgbd":true}')
                w.writestr("asset/instrument.stl", b"solid")
                w.writestr("../unwanted", "ignored")
            dest = s / source
            item = prepare(dest, unpack(z, dest))["objects"][0]
            assert item["xyz"][0] == 0.05 and not (s / "unwanted").exists()
    print("PASS")


if __name__ == "__main__":
    main()
