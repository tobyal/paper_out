"""Map actual intersecting triangle pairs onto the active nozzle and nominal closure."""

import numpy as np
from v5_common import ROOT, load, read, write
from v55_clearance import SearchMeshes, rigid
from v55_model import HARD, OUT, V54, Process, row_data


def main():
    processes = {t: Process(t, row_data(t)[1]) for t in HARD}
    query = SearchMeshes(list(processes.values()), parts=("doors",))
    old = read(V54 / "selections.json")
    rows = []
    for t, p in processes.items():
        for mode in ("expanded_strict", "expanded_process"):
            key = old[mode][t]
            q = load(ROOT / key["command"])
            S = q["process_parameters"]
            rel = np.linalg.inv(p.tool_tip) @ query.rig
            for j, x0 in enumerate(S):
                x = np.r_[180.0, x0]
                dist, tf, w = query.query(p, j, x, details=True, doors_only=True)
                witnesses = []
                for detail, part, point, car_point, g, c in w:
                    z = rigid(rel, point[None])[0] * 1000.0
                    witnesses.append(
                        dict(
                            part=part,
                            mesh=detail,
                            axial_from_tip_mm=float(z[2]),
                            radial_from_axis_mm=float(np.linalg.norm(z[:2])),
                            gun_triangle_C_m=rigid(tf, g).tolist(),
                            door_triangle_C_m=c.tolist(),
                            car_witness_C_m=car_point.tolist(),
                        )
                    )
                rows.append(
                    dict(
                        task=t,
                        mode=mode,
                        node=j,
                        raw_node=j in p.data["original_sample_indices"],
                        source_door_distance_mm=dist * 1000.0,
                        proxy_plane_count=len(query.active_planes(tf, w)),
                        triangle_witnesses=witnesses,
                    )
                )
            print(
                t,
                mode,
                sum(
                    r["source_door_distance_mm"] == 0.0
                    for r in rows
                    if r["task"] == t and r["mode"] == mode
                ),
                flush=True,
            )
    write(OUT / "historical_contacts.json", dict(rows=rows))


if __name__ == "__main__":
    main()
