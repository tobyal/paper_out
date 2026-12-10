"""Encode the historical and final hard-window playback from Isaac viewport frames."""

import v54_videos
from v5_common import read, write
from v55_model import HARD, OUT


def main():
    selection = read(OUT / "final_selection.json")["rows"]
    v54_videos.OUT = OUT
    records = []
    for t in HARD:
        prior = v54_videos.encode("v54_baseline", t, OUT / "isaac/baseline" / t)
        assert prior
        records.append(prior)
        row = selection[t]
        if row["mode"] != "v54":
            video = v54_videos.encode("v55_final", t, OUT / "isaac/candidate" / t / row["key"])
            assert video and video["command_sha256"] == row["command_sha256"]
            records.append(video)
    write(OUT / "videos/manifest.json", dict(videos=records))
    print("Encoded", len(records), flush=True)


if __name__ == "__main__":
    main()
