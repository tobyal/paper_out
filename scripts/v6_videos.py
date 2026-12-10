"""Encode the V6 viewport samples using the existing Isaac video exporter."""
import v54_videos
from v5_common import read,write
from v6_common import OUT
from v6_replay import PROCESS_VIDEO,STRICT_VIDEO


def main():
    v54_videos.OUT=OUT
    selection=read(OUT/"final_selection.json")["rows"]
    videos=[]
    for task in sorted(PROCESS_VIDEO|STRICT_VIDEO):
        row=selection[task]
        v=v54_videos.encode(row["origin"],task,OUT/"isaac"/row["role"]/task)
        assert v is not None and v["command_sha256"]==row["command_sha256"],task
        videos.append(v)
    write(OUT/"videos/manifest.json",dict(videos=videos))
    print("Encoded V6 viewport recordings",len(videos),flush=True)


if __name__=="__main__":
    main()
