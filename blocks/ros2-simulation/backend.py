import ctypes
import json
import os
import queue
import shlex
import shutil
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET


def ros_command(ctx, command):
    """A bash command line that runs `command` in the ROS 2 workspace of the Setup file setting."""
    setup = os.path.expanduser(str(ctx.params.get("setup") or "~/ros2_ws/install/setup.bash"))
    if not os.path.isfile(setup):
        raise RuntimeError("Setup file not found on this worker: " + setup)
    return ["bash", "-c", "source %s && exec %s" % (shlex.quote(setup), command)]


def ros_env(ctx):
    # The worker's own Python settings would reach ROS 2's Python and hide its packages.
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}
    env["ROS_DOMAIN_ID"] = str(int(ctx.params.get("domain_id") or 0))
    return env


def own_group():
    # Its own process group, to stop it with everything it started; and stopped by the
    # kernel if this task dies without doing so (PR_SET_PDEATHSIG).
    os.setsid()
    ctypes.CDLL("libc.so.6").prctl(1, signal.SIGTERM)


def stop(process):
    if process is None or process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            continue
        except ProcessLookupError:
            return


def topics_of(urdf_path):
    """Of the URDF: joint_states_topic and joint_commands_topic of its <ros2_control>, each joint's command interface, and its root link."""
    robot = ET.parse(urdf_path).getroot()
    params = {p.get("name"): (p.text or "").strip() for p in robot.iterfind("ros2_control/hardware/param")}
    interfaces = {}
    for joint in robot.iterfind("ros2_control/joint"):
        command = joint.find("command_interface")
        if command is not None:
            interfaces[joint.get("name")] = command.get("name")
    children = {j.find("child").get("link") for j in robot.iterfind("joint") if j.find("child") is not None}
    roots = [link.get("name") for link in robot.iterfind("link") if link.get("name") not in children]
    return params.get("joint_states_topic", ""), params.get("joint_commands_topic", ""), interfaces, (roots[0] if len(roots) == 1 else "")


def commands_of(text, interfaces):
    """The Commands setting ("joint value" per line) as {joint: {interface: value}}."""
    commands = {}
    for line in str(text or "").splitlines():
        words = line.replace("=", " ").replace(",", " ").split()
        if not words:
            continue
        if len(words) != 2:
            raise RuntimeError("Commands: a line is a joint and a value, not: " + line.strip())
        joint, value = words[0], float(words[1])
        if joint not in interfaces:
            raise RuntimeError("Commands: %s has no command interface in the URDF's <ros2_control> (those that have: %s)"
                               % (joint, ", ".join(sorted(interfaces)) or "none"))
        commands[joint] = {interfaces[joint]: value}
    return commands


def log_tail(ctx, path, lines=40):
    try:
        with open(path, errors="replace") as file:
            for line in file.read().splitlines()[-lines:]:
                ctx.log(line)
    except OSError:
        pass


def bag_command(text, folder):
    """The Record setting as a `ros2 bag record` command: "all", or topic names; empty: no recording."""
    words = str(text or "").replace(",", " ").split()
    if not words:
        return ""
    # The bag's times are the simulation's, like the recorded states.
    command = "ros2 bag record --use-sim-time -o " + shlex.quote(folder)
    if [w.lower() for w in words] == ["all"]:
        return command + " --all-topics"
    for word in words:
        if not word.startswith("/"):
            raise RuntimeError("Record: topic names start with / (or write all), not: " + word)
    return command + " --topics " + " ".join(shlex.quote(w) for w in words)


def bag_folder(ctx, name):
    """Where a recording goes in the Bags output; `ros2 bag record` makes the folder itself."""
    folder = os.path.join(os.path.dirname(str(ctx.output("bags", "x"))), name)
    shutil.rmtree(folder, ignore_errors=True)
    return folder


RECORDED_TOPIC = "/esasim_ros2_sim/recorded"  # the joint states bridge says here that a state is dealt with
SCENARIO_SETTINGS = ("seconds", "pose", "realtime_factor", "world", "commands", "launch")


def scenarios_of(text):
    """The Scenarios setting, "name key=value key=value" per line, as [(name, {key: value})]."""
    scenarios = []
    for line in str(text or "").splitlines():
        words = shlex.split(line, comments=True)
        if not words:
            continue
        name, values = words[0].rstrip(":"), {}
        if "=" in name or not name.replace("-", "").replace("_", "").replace(".", "").isalnum():
            raise RuntimeError("Scenarios: a line starts with the scenario's name (letters, digits, - _ .), not: " + line.strip())
        if name in [n for n, _ in scenarios] or name == "scenarios":
            raise RuntimeError("Scenarios: the name %s is used twice or is not allowed" % name)
        for word in words[1:]:
            key, eq, value = word.partition("=")
            if not eq or not key:
                raise RuntimeError("Scenarios: %s: key=value expected, not: %s" % (name, word))
            values[key] = value
        scenarios.append((name, values))
    return scenarios


def filled(text, values, what):
    """`text` with each {key} replaced by the scenario's value."""
    try:
        return str(text or "").format(**values)
    except (KeyError, IndexError, ValueError) as error:
        raise RuntimeError("%s: %s has no value for %s (the scenario gives: %s)"
                           % (what, text, error, ", ".join(sorted(values)) or "nothing"))


def run(ctx):
    urdfs = [f for f in ctx.inputs.get("urdf", []) if f.name.lower().endswith(".urdf")]
    if not urdfs:
        raise RuntimeError("No .urdf file in the URDF input")
    urdf = urdfs[0]
    scenarios = scenarios_of(ctx.params.get("scenarios"))
    if not scenarios:
        return run_scenario(ctx, dict(ctx.params), urdf, str(ctx.output("log", "simulator.log")),
                            str(ctx.output("states", "joint_states.jsonl")), lambda part, note: ctx.progress(100 * part, note),
                            bag_folder(ctx, "rosbag"))
    # Each scenario is a run of its own, in a simulator started for it: the values of a line
    # replace the block's settings of the same name, and fill the {key}s of Launch and Commands.
    plans = []
    for name, values in scenarios:
        params = dict(ctx.params)
        params.update({key: value for key, value in values.items() if key in SCENARIO_SETTINGS})
        for key in ("launch", "commands"):
            params[key] = filled(params.get(key), values, "Scenario %s, %s" % (name, key))
        plans.append((name, values, params))
    results = []
    for i, (name, values, params) in enumerate(plans):
        ctx.log("scenario %s (%d of %d): %s" % (name, i + 1, len(plans), " ".join("%s=%s" % kv for kv in values.items())))
        result = run_scenario(ctx, params, urdf, str(ctx.output("log", name + ".log")), str(ctx.output("states", name + ".jsonl")),
                              lambda part, note, i=i, name=name: ctx.progress(100 * (i + part) / len(plans), "%s: %s" % (name, note)),
                              bag_folder(ctx, name))
        results.append({"scenario": name, **values, **result})
    # For the block that judges the recordings: what each one was run with.
    ctx.write_json("states", "scenarios.json", {"scenarios": [{"name": name, "values": values} for name, values, _ in plans]})
    return {"scenarios": results}


def run_scenario(ctx, params, urdf, log_path, states_path, progress, bag_path):
    states_topic, commands_topic, interfaces, root_link = topics_of(str(urdf.path))
    if not states_topic:
        raise RuntimeError(urdf.name + ": its <ros2_control><hardware> has no joint_states_topic param")
    commands = commands_of(params.get("commands"), interfaces)
    if commands and not commands_topic:
        raise RuntimeError(urdf.name + ": its <ros2_control><hardware> has no joint_commands_topic param")
    seconds = float(params.get("seconds") or 30)
    factor = float(params.get("realtime_factor") or 1.0)
    live_period = 1.0 / max(0.1, float(params.get("live_rate") or 5))
    nodes_command = str(params.get("launch") or "").strip()
    name = str(params.get("name") or "robot")
    pose = [float(v) for v in str(params.get("pose") or "0 0 0 0").replace(",", " ").split()]
    if len(pose) != 4:
        raise RuntimeError("Pose: four numbers, x y z yaw")
    env = ros_env(ctx)
    record = bag_command(params.get("record"), bag_path)
    # Lockstep: the simulator takes a step, then waits for the nodes' answer on these topics.
    sync = str(params.get("sync") or "").replace(",", " ").split()
    for topic in sync:
        if not topic.startswith("/"):
            raise RuntimeError("Lockstep: topic names start with /, not: " + topic)

    # The simulator starts paused and plays once the nodes and the recorder are ready, so that every
    # run starts the same way: nothing of it is missed, whatever the time the nodes take to start.
    settle = float(params.get("settle") if params.get("settle") not in (None, "") else 2.0)
    launch = "ros2 launch esasim_ros2_sim_bringup sim.launch.py start_paused:=true realtime_factor:=%g" % factor
    if params.get("world"):
        launch += " world:=" + shlex.quote(os.path.expanduser(str(params["world"])))
    simulator = reader = commander = nodes = recorder = player = stepper = None
    try:
        with open(log_path, "w") as log:
            progress(0, "starting the simulator")
            simulator = subprocess.Popen(ros_command(ctx, launch), stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                         env=env, preexec_fn=own_group)
            if record:
                # Started before the robot is there, so that it is listening when the topics appear.
                recorder = subprocess.Popen(ros_command(ctx, record), stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                            env=env, preexec_fn=own_group)
            spawned = subprocess.run(
                ros_command(ctx, "ros2 run esasim_ros2_sim_bridge spawn_urdf %s %s %s --timeout 30"
                            % (shlex.quote(str(urdf.path)), shlex.quote(name), " ".join(repr(v) for v in pose))),
                capture_output=True, text=True, env=env, timeout=90)
            if spawned.returncode != 0:
                log_tail(ctx, log_path)
                raise RuntimeError((spawned.stderr.strip().splitlines() or ["spawn_urdf failed"])[0])
            ctx.log("%s; ROS_DOMAIN_ID=%s; joint states on %s" % (spawned.stdout.strip(), env["ROS_DOMAIN_ID"], states_topic))

            reader = subprocess.Popen(
                ros_command(ctx, "ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args -p topic:=%s -p rate:=%r%s%s"
                            % (shlex.quote(states_topic), float(params.get("rate") or 30),
                               # In lockstep, a step also waits until its state is recorded.
                               " -p ack_topic:=" + RECORDED_TOPIC if sync else "",
                               # A root link named "world" is fixed; any other moves, and the view is told where it is.
                               "" if root_link == "world" else " -p entity:=" + shlex.quote(name))),
                stdout=subprocess.PIPE, stderr=log, stdin=subprocess.DEVNULL, text=True, env=env, preexec_fn=own_group)
            lines = queue.Queue()
            threading.Thread(target=lambda: [lines.put(line) for line in reader.stdout], daemon=True).start()
            if commands:
                commander = subprocess.Popen(
                    ros_command(ctx, "ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=" + shlex.quote(commands_topic)),
                    stdin=subprocess.PIPE, stdout=log, stderr=log, text=True, env=env, preexec_fn=own_group)
                commander.stdin.write(json.dumps(commands) + "\n")
                commander.stdin.flush()
                ctx.log("commands on %s: %s" % (commands_topic, json.dumps(commands)))

            # Watches the ROS graph from before the nodes start until it is quiet, then sets the simulator playing.
            recorded = " --recorded " + " ".join(shlex.quote(w) for w in str(params.get("record")).replace(",", " ").split()) if record else ""
            player = subprocess.Popen(
                ros_command(ctx, "ros2 run esasim_ros2_sim_bridge play_when_ready --settle %r --timeout %r%s%s%s"
                            % (settle, settle + 30.0, " --expect-change" if nodes_command else "", recorded,
                               " --no-play" if sync else "")),
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, stdin=subprocess.DEVNULL, text=True, env=env, preexec_fn=own_group)
            if player.stdout.readline().strip() != "watching":
                raise RuntimeError((player.stderr.read().strip().splitlines() or ["play_when_ready failed"])[-1])
            if nodes_command:
                # The nodes under test: they start once the robot is there, and stop with the run.
                ctx.log("nodes: " + nodes_command)
                nodes = subprocess.Popen(ros_command(ctx, nodes_command), stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, env=env, preexec_fn=own_group)
            progress(0, "waiting for the nodes")
            played, problems = player.communicate(timeout=settle + 90)
            for line in problems.strip().splitlines():
                ctx.log(line)
            if player.returncode != 0:
                log_tail(ctx, log_path)
                raise RuntimeError((problems.strip().splitlines() or ["play_when_ready failed"])[-1])
            ctx.log(played.strip())
            if sync:
                stepper = subprocess.Popen(
                    ros_command(ctx, "ros2 run esasim_ros2_sim_bridge step_sync --steps %d --timeout %r --wait %s"
                                % (max(1, int(float(params.get("sync_steps") or 1))), float(params.get("sync_timeout") or 1.0),
                                   " ".join(shlex.quote(topic) for topic in sync + [RECORDED_TOPIC]))),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, stdin=subprocess.DEVNULL, text=True, env=env, preexec_fn=own_group)
                ctx.log("lockstep with " + " ".join(sync))

            # The run is `seconds` long in the simulation's time (the stamps of the joint states);
            # on the wall clock it may take a fraction of that, or more when the worker is slow.
            start, recorded, sent, last_progress, last_live = time.monotonic(), 0, 0, 0.0, None
            wall_limit = seconds * 10 + 60 if sync else seconds / factor * 3 + 60
            first_stamp, elapsed = None, 0.0
            with open(states_path, "w") as states:
                while elapsed < seconds:
                    wall = time.monotonic() - start
                    if wall > wall_limit:
                        log_tail(ctx, log_path)
                        raise RuntimeError("The simulation reached %.1f s of %g in %d s: it is not advancing" % (elapsed, seconds, wall))
                    if nodes is not None and nodes.poll() is not None:
                        log_tail(ctx, log_path)
                        raise RuntimeError("The nodes of the Launch setting stopped (exit code %s)" % nodes.returncode)
                    if stepper is not None and stepper.poll() is not None:
                        log_tail(ctx, log_path)
                        raise RuntimeError((stepper.stderr.read().strip().splitlines() or ["step_sync stopped"])[-1])
                    if simulator.poll() is not None:
                        log_tail(ctx, log_path)
                        raise RuntimeError("The simulator stopped by itself (exit code %s)" % simulator.returncode)
                    if reader.poll() is not None and lines.empty():
                        log_tail(ctx, log_path)
                        raise RuntimeError("The joint states bridge stopped (exit code %s)" % reader.returncode)
                    try:
                        line = lines.get(timeout=0.2)
                    except queue.Empty:
                        continue
                    try:
                        item = json.loads(line)
                        channel, data, stamp = item["channel"], item["data"], float(item["stamp"])
                    except (ValueError, TypeError, KeyError):
                        ctx.log(line.rstrip())  # not one of the bridge's lines: something ROS printed
                        continue
                    if first_stamp is None:
                        first_stamp = stamp
                    elapsed = stamp - first_stamp
                    states.write(json.dumps({"t": round(elapsed, 4), **data["joints"]}) + "\n")
                    recorded += 1
                    # Every state is recorded; the views get a few a second, which is all a live
                    # view is good for (they reach the browser late and in batches).
                    if last_live is None or elapsed - last_live >= live_period - 1e-6:
                        last_live = elapsed
                        ctx.telemetry(channel, data)
                        sent += 1
                    if wall - last_progress >= 2.0:
                        last_progress = wall
                        progress(elapsed / seconds, "%d s of %g" % (elapsed, seconds))
                        for message in ctx.messages("diagnostics"):  # what a view measured: into the log
                            ctx.log("view: " + json.dumps(message.get("data")))
            if recorded == 0:
                log_tail(ctx, log_path)
                raise RuntimeError("No joint states came on " + states_topic)
            wall = time.monotonic() - start
            ctx.log("%d joint states recorded over %.1f s of simulation in %.1f s (%.2f times real time); %d sent live"
                    % (recorded, elapsed, wall, elapsed / wall if wall else 0, sent))
            result = {"seconds": round(elapsed, 3), "wall_seconds": round(wall, 1), "states": recorded}
            if stepper is not None:
                # How the lockstep went: a step the nodes did not answer in time was not in step.
                stop(stepper)
                try:
                    steps = json.loads(stepper.stdout.read().strip().splitlines()[-1])
                    result.update(sync_cycles=steps["cycles"], sync_unanswered=steps["unanswered"])
                    ctx.log("lockstep: %d cycles, %d without an answer in time" % (steps["cycles"], steps["unanswered"]))
                except (ValueError, IndexError, KeyError):
                    ctx.log("lockstep: no summary from step_sync")
            return result
    finally:
        # The recorder stops first (on SIGINT it closes the bag and writes its metadata), the simulator last.
        stop(player)
        stop(stepper)
        stop(recorder)
        if recorder is not None:
            files = [os.path.join(bag_path, f) for f in os.listdir(bag_path)] if os.path.isdir(bag_path) else []
            if any(f.endswith("metadata.yaml") for f in files):
                ctx.log("rosbag: %s, %.1f MB" % (os.path.basename(bag_path), sum(os.path.getsize(f) for f in files) / 1e6))
            else:
                ctx.log("rosbag: the recording in %s is not complete (see the log)" % os.path.basename(bag_path))
        for process in (nodes, commander, reader, simulator):
            stop(process)
