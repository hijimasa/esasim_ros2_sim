import json
import math


def run(ctx):
    files = [f for f in ctx.inputs.get("states", []) if f.name.lower().endswith(".jsonl")]
    if not files:
        raise RuntimeError("No .jsonl file in the Joint states input")
    goal = [float(v) for v in str(ctx.params.get("goal") or "").replace(",", " ").split()]
    if len(goal) != 2:
        raise RuntimeError("Goal: two numbers, x y")
    tolerance = float(ctx.params.get("tolerance") or 0.1)
    time_limit = float(ctx.params.get("time_limit") or 0)
    max_tilt = float(ctx.params.get("max_tilt") or 0)

    rows = []
    for line in files[0].read_text().splitlines():
        if line.strip():
            row = json.loads(line)
            if "base:x" in row:
                rows.append(row)
    if len(rows) < 2:
        raise RuntimeError(files[0].name + ": no lines with base:x and base:y (a robot that moves over the floor has them)")

    distance = [math.hypot(goal[0] - r["base:x"], goal[1] - r["base:y"]) for r in rows]
    # Tilt: the angle between the robot's up and the world's, from pitch and roll.
    tilt = [math.degrees(math.acos(max(-1.0, min(1.0, math.cos(r.get("base:pitch", 0.0)) * math.cos(r.get("base:roll", 0.0))))))
            for r in rows]
    path = sum(math.hypot(b["base:x"] - a["base:x"], b["base:y"] - a["base:y"]) for a, b in zip(rows, rows[1:]))
    duration = rows[-1]["t"] - rows[0]["t"]

    # The drive starts when the robot first moves: the recording begins before the nodes are up,
    # and how long they take to start is not the controller's doing.
    moved_at = 0.0
    for r in rows:
        if (math.hypot(r["base:x"] - rows[0]["base:x"], r["base:y"] - rows[0]["base:y"]) > 0.002
                or abs(r.get("base:yaw", 0.0) - rows[0].get("base:yaw", 0.0)) > 0.005):
            moved_at = r["t"] - rows[0]["t"]
            break
    # Arrived: within the tolerance and still there at the end. The time is from the start of
    # the drive to when it came in for good.
    arrived_at = None
    for i in range(len(rows) - 1, -1, -1):
        if distance[i] > tolerance:
            break
        arrived_at = max(0.0, rows[i]["t"] - rows[0]["t"] - moved_at)
    checks = {"arrived": arrived_at is not None}
    if time_limit > 0:
        checks["in_time"] = arrived_at is not None and arrived_at <= time_limit
    if max_tilt > 0:
        checks["upright"] = max(tilt) <= max_tilt
    passed = all(checks.values())

    metrics = {
        "passed": int(passed),
        "final_distance_m": round(distance[-1], 4),
        "closest_m": round(min(distance), 4),
        "path_length_m": round(path, 3),
        "start_distance_m": round(distance[0], 3),
        "max_tilt_deg": round(max(tilt), 2),
        "duration_s": round(duration, 2),
        "start_delay_s": round(moved_at, 2),
    }
    if arrived_at is not None:
        metrics["time_to_goal_s"] = round(arrived_at, 2)
    for name, ok in checks.items():
        metrics["check_" + name] = int(ok)
    ctx.write_json("metrics", "metrics.json", metrics)

    with open(str(ctx.output("path", "path.csv")), "w") as out:
        out.write("t,x,y,yaw,distance_to_goal,tilt_deg\n")
        for r, d, a in zip(rows, distance, tilt):
            out.write("%.4f,%.5f,%.5f,%.5f,%.5f,%.3f\n" % (r["t"] - rows[0]["t"], r["base:x"], r["base:y"], r.get("base:yaw", 0.0), d, a))

    failed = [name for name, ok in checks.items() if not ok]
    ctx.log("%s: %.3f m from the goal at the end (tolerance %g)%s; path %.2f m; tilt up to %.1f deg%s"
            % ("PASSED" if passed else "FAILED", distance[-1], tolerance,
               "" if arrived_at is None else ", there %.2f s after it started to move" % arrived_at, path, max(tilt),
               "" if passed else "; not met: " + ", ".join(failed)))
    if not passed and ctx.params.get("fail_run"):
        raise RuntimeError("Not met: " + ", ".join(failed))
    return metrics
