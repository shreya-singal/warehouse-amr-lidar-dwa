"""Robustness experiment: same mission, 9 different person scenarios, LiDAR on vs. off.
Run:  python experiments.py      -> results/experiment_results.json + results/experiment_table.md
"""
import itertools
import json
import os
from multiprocessing import Pool

from main import simulate, HERE

SPAWN_TIMES = [8.0, 10.0, 12.0]       # when the person appears [s]
PERSON_Y = [1.5, 2.0, 2.5]            # lane the person walks in (robot lane is y ~ 2.1)
HELDOUT_Y = [1.0, 1.35, 2.15, 2.4]    # NOT used while tuning DWA weights (spawn 9 s, seed 1)


def run_one(args):
    mode, spawn, y, seed = args
    if mode == "no_person":
        m, _, _ = simulate(with_person=False, seed=seed)
    else:
        m, _, _ = simulate(sense_person=mode.startswith("lidar_dwa"), spawn_time=spawn, person_y=y, seed=seed)
    return dict(mode=mode, spawn=spawn, person_y=y, seed=seed, **m.summary())


if __name__ == "__main__":
    jobs = [("no_person", 0, 0, 0)]
    for mode in ("lidar_dwa", "blind_control"):
        jobs += [(mode, s, y, 0) for s, y in itertools.product(SPAWN_TIMES, PERSON_Y)]
        jobs += [(mode + "_heldout", 9.0, y, 1) for y in HELDOUT_Y]
    with Pool(2) as p:
        rows = p.map(run_one, jobs)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    json.dump(rows, open(os.path.join(HERE, "results", "experiment_results.json"), "w"), indent=1)

    def agg(mode):
        r = [x for x in rows if x["mode"] == mode]
        n = len(r)
        ok = sum(x["success"] for x in r)
        comp = sum(int(x["goal_completion"].split("/")[0]) for x in r)
        tot = sum(int(x["goal_completion"].split("/")[1]) for x in r)
        return (f"| {mode} | {n} | {ok}/{n} | {comp}/{tot} | {sum(x['collisions'] for x in r)} | "
                f"{sum(x['nav_time_s'] for x in r) / n:.1f} | {sum(x['path_length_m'] for x in r) / n:.1f} | "
                f"{sum(x['mean_dwa_ms'] for x in r) / n:.1f} |")
    hdr = ("| mode | episodes | fully successful | legs completed | total collisions | "
           "mean time [s] | mean path [m] | mean DWA [ms] |\n|---|---|---|---|---|---|---|---|")
    table = "\n".join([hdr] + [agg(m) for m in ("no_person", "lidar_dwa", "blind_control", "lidar_dwa_heldout", "blind_control_heldout")])
    open(os.path.join(HERE, "results", "experiment_table.md"), "w").write(table + "\n")
    print(table)
