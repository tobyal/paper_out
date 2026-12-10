"""Encode actual Isaac viewport captures with the verified command identity."""

import argparse
import json
import subprocess

from v5_common import ROOT, read, sha, write
from v54_geometry import OUT
from v54_replay_assets import REPRESENTATIVES


def encode(scenario, t, folder):
    frames = sorted((folder / "frames").glob("frame_*.png"))
    if not frames:
        return None
    assert len(frames) > 1
    result = read(folder / "validation.json")
    video = OUT / "videos" / f"{scenario}__{t}.mp4"
    video.parent.mkdir(parents=True, exist_ok=True)
    if not video.exists():
        tmp = video.with_suffix(".tmp.mp4")
        subprocess.run(
            [
                "ffmpeg",
                "-nostdin",
                "-hide_banner",
                "-loglevel",
                "error",
                "-y",
                "-framerate",
                "12",
                "-pattern_type",
                "glob",
                "-i",
                str(folder / "frames/frame_*.png"),
                "-c:v",
                "libx264",
                "-preset",
                "fast",
                "-crf",
                "19",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(tmp),
            ],
            check=True,
        )
        tmp.replace(video)
    info = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=nb_frames,width,height:format=duration",
                "-of",
                "json",
                str(video),
            ]
        )
    )
    stream = info["streams"][0]
    assert int(stream["nb_frames"]) == len(frames)
    return dict(
        task=t,
        campaign=scenario,
        video=video.relative_to(ROOT).as_posix(),
        sha256=sha(video),
        frames=len(frames),
        width=stream["width"],
        height=stream["height"],
        seconds=float(info["format"]["duration"]),
        command_sha256=result["reference_sha256"],
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--baseline", action="store_true")
    args = p.parse_args()
    evidence = [encode("v53_rechecked", t, OUT / "isaac/baseline" / t) for t in sorted(REPRESENTATIVES)]
    if not args.baseline:
        all_rows = read(OUT / "selections.json")
        for scenario in ("nominal_process", "expanded_process"):
            label = scenario.split("_")[0]
            for t in sorted(REPRESENTATIVES):
                row = all_rows[scenario][t]
                if row.get("reused_arm") or not row.get("body_pass"):
                    continue
                folder = OUT / "isaac" / label / t / row["key"]
                evidence.append(encode(scenario, t, folder))
    rows = [e for e in evidence if e]
    write(OUT / "videos" / ("baseline.json" if args.baseline else "manifest.json"), dict(videos=rows))
    print(len(rows), "encoded", flush=True)


if __name__ == "__main__":
    main()
