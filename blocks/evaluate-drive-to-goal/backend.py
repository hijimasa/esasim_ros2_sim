import json
import math
import os

NUMBERS = ("passed", "final_distance_m", "closest_m", "path_length_m", "start_distance_m", "max_tilt_deg", "duration_s",
           "start_delay_s", "time_to_goal_s")


def judge(rows, goal, tolerance, time_limit, max_tilt):
    """Of one recorded drive: its numbers, its checks ({name: met}) and its path (t, x, y, yaw, distance, tilt)."""
    t0 = rows[0]["t"]
    distance = [math.hypot(goal[0] - r["base:x"], goal[1] - r["base:y"]) for r in rows]
    # Tilt: the angle between the robot's up and the world's, from pitch and roll.
    tilt = [math.degrees(math.acos(max(-1.0, min(1.0, math.cos(r.get("base:pitch", 0.0)) * math.cos(r.get("base:roll", 0.0))))))
            for r in rows]
    length = sum(math.hypot(b["base:x"] - a["base:x"], b["base:y"] - a["base:y"]) for a, b in zip(rows, rows[1:]))

    # The drive starts when the robot first moves: the recording begins before the nodes are up,
    # and how long they take to start is not the controller's doing.
    moved_at = 0.0
    for r in rows:
        if (math.hypot(r["base:x"] - rows[0]["base:x"], r["base:y"] - rows[0]["base:y"]) > 0.002
                or abs(r.get("base:yaw", 0.0) - rows[0].get("base:yaw", 0.0)) > 0.005):
            moved_at = r["t"] - t0
            break
    # Arrived: within the tolerance and still there at the end. The time is from the start of
    # the drive to when it came in for good.
    arrived_at = None
    for i in range(len(rows) - 1, -1, -1):
        if distance[i] > tolerance:
            break
        arrived_at = max(0.0, rows[i]["t"] - t0 - moved_at)
    checks = {"arrived": arrived_at is not None}
    if time_limit > 0:
        checks["in_time"] = arrived_at is not None and arrived_at <= time_limit
    if max_tilt > 0:
        checks["upright"] = max(tilt) <= max_tilt

    numbers = {
        "passed": int(all(checks.values())),
        "final_distance_m": round(distance[-1], 4),
        "closest_m": round(min(distance), 4),
        "path_length_m": round(length, 3),
        "start_distance_m": round(distance[0], 3),
        "max_tilt_deg": round(max(tilt), 2),
        "duration_s": round(rows[-1]["t"] - t0, 2),
        "start_delay_s": round(moved_at, 2),
    }
    if arrived_at is not None:
        numbers["time_to_goal_s"] = round(arrived_at, 2)
    for name, ok in checks.items():
        numbers["check_" + name] = int(ok)
    path = [(r["t"] - t0, r["base:x"], r["base:y"], r.get("base:yaw", 0.0), d, a) for r, d, a in zip(rows, distance, tilt)]
    return numbers, checks, path


def stem(f):
    return os.path.splitext(os.path.basename(f.name))[0]


def run(ctx):
    files = sorted((f for f in ctx.inputs.get("states", []) if f.name.lower().endswith(".jsonl")), key=lambda f: f.name)
    if not files:
        raise RuntimeError("No .jsonl file in the Joint states input")
    tolerance = float(ctx.params.get("tolerance") or 0.1)
    time_limit = float(ctx.params.get("time_limit") or 0)
    max_tilt = float(ctx.params.get("max_tilt") or 0)
    # What each recording was run with (scenarios.json of the ROS 2 simulation block): the Goal
    # setting may name those values, as in "{goal_x} {goal_y}". The scenarios keep their order.
    values_of, order = {}, []
    for f in ctx.inputs.get("states", []):
        if os.path.basename(f.name) == "scenarios.json":
            for scenario in f.read_json().get("scenarios", []):
                values_of[scenario["name"]] = scenario.get("values", {})
                order.append(scenario["name"])
    files.sort(key=lambda f: order.index(stem(f)) if stem(f) in order else len(order))

    results, failures = [], []
    with open(str(ctx.output("path", "path.csv")), "w") as out:
        out.write("scenario,t,x,y,yaw,distance_to_goal,tilt_deg\n")
        for f in files:
            name, values = stem(f), values_of.get(stem(f), {})
            try:
                goal = [float(v) for v in str(ctx.params.get("goal") or "").format(**values).replace(",", " ").split()]
            except (KeyError, IndexError, ValueError) as error:
                raise RuntimeError("Goal: %s has no value for %s in the scenario %s" % (ctx.params.get("goal"), error, name))
            if len(goal) != 2:
                raise RuntimeError("Goal: two numbers, x y")
            rows = [row for row in (json.loads(line) for line in f.read_text().splitlines() if line.strip()) if "base:x" in row]
            if len(rows) < 2:
                raise RuntimeError(f.name + ": no lines with base:x and base:y (a robot that moves over the floor has them)")
            numbers, checks, path = judge(rows, goal, tolerance, time_limit, max_tilt)
            for row in path:
                out.write(name + ",%.4f,%.5f,%.5f,%.5f,%.5f,%.3f\n" % row)
            failed = [check for check, ok in checks.items() if not ok]
            if failed:
                failures.append("%s (%s)" % (name, ", ".join(failed)))
            ctx.log("%s: %s: %.3f m from the goal (%g, %g) at the end (tolerance %g)%s; path %.2f m; tilt up to %.1f deg%s"
                    % (name, "FAILED" if failed else "PASSED", numbers["final_distance_m"], goal[0], goal[1], tolerance,
                       ", there %.2f s after it started to move" % numbers["time_to_goal_s"] if "time_to_goal_s" in numbers else "",
                       numbers["path_length_m"], numbers["max_tilt_deg"], "; not met: " + ", ".join(failed) if failed else ""))
            results.append({"scenario": name, **values, "goal_x": goal[0], "goal_y": goal[1], **numbers})

    # One row per recording; the columns are the scenarios' values, then the numbers.
    columns = ["scenario"]
    for values in values_of.values():
        columns += [key for key in values if key not in columns]
    for result in results:
        columns += [key for key in result if key not in columns]
    with open(str(ctx.output("results", "results.csv")), "w") as out:
        out.write(",".join(columns) + "\n")
        for result in results:
            out.write(",".join(str(result.get(key, "")) for key in columns) + "\n")

    if len(results) == 1:
        metrics = {key: value for key, value in results[0].items() if key in NUMBERS or key.startswith("check_")}
    else:
        times = [r["time_to_goal_s"] for r in results if "time_to_goal_s" in r]
        metrics = {
            "passed": int(not failures),
            "scenarios": len(results),
            "scenarios_passed": len(results) - len(failures),
            "worst_final_distance_m": max(r["final_distance_m"] for r in results),
            "max_tilt_deg": max(r["max_tilt_deg"] for r in results),
        }
        if times:
            metrics["mean_time_to_goal_s"] = round(sum(times) / len(times), 2)
            metrics["longest_time_to_goal_s"] = max(times)
        ctx.log("%d of %d scenarios passed" % (len(results) - len(failures), len(results)))
    ctx.write_json("metrics", "metrics.json", metrics)
    if failures and ctx.params.get("fail_run"):
        raise RuntimeError("Not met: " + "; ".join(failures))
    return metrics
