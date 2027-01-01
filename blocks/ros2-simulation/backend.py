import ctypes
import json
import os
import queue
import shlex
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


def run(ctx):
    urdfs = [f for f in ctx.inputs.get("urdf", []) if f.name.lower().endswith(".urdf")]
    if not urdfs:
        raise RuntimeError("No .urdf file in the URDF input")
    urdf = urdfs[0]
    states_topic, commands_topic, interfaces, root_link = topics_of(str(urdf.path))
    if not states_topic:
        raise RuntimeError(urdf.name + ": its <ros2_control><hardware> has no joint_states_topic param")
    commands = commands_of(ctx.params.get("commands"), interfaces)
    if commands and not commands_topic:
        raise RuntimeError(urdf.name + ": its <ros2_control><hardware> has no joint_commands_topic param")
    seconds = float(ctx.params.get("seconds") or 30)
    name = str(ctx.params.get("name") or "robot")
    pose = [float(v) for v in str(ctx.params.get("pose") or "0 0 0 0").replace(",", " ").split()]
    if len(pose) != 4:
        raise RuntimeError("Pose: four numbers, x y z yaw")
    env = ros_env(ctx)
    log_path = str(ctx.output("log", "simulator.log"))
    states_path = str(ctx.output("states", "joint_states.jsonl"))

    launch = "ros2 launch esasim_ros2_sim_bringup sim.launch.py realtime_factor:=%g" % float(ctx.params.get("realtime_factor") or 1.0)
    if ctx.params.get("world"):
        launch += " world:=" + shlex.quote(os.path.expanduser(str(ctx.params["world"])))
    simulator = reader = commander = None
    try:
        with open(log_path, "w") as log:
            ctx.progress(0, "starting the simulator")
            simulator = subprocess.Popen(ros_command(ctx, launch), stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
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
                ros_command(ctx, "ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args -p topic:=%s -p rate:=%r%s"
                            % (shlex.quote(states_topic), float(ctx.params.get("rate") or 30),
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

            start, sent, last_progress = time.monotonic(), 0, 0.0
            with open(states_path, "w") as states:
                while True:
                    elapsed = time.monotonic() - start
                    if elapsed >= seconds:
                        break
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
                        channel, data = item["channel"], item["data"]
                    except (ValueError, TypeError, KeyError):
                        ctx.log(line.rstrip())  # not one of the bridge's lines: something ROS printed
                        continue
                    ctx.telemetry(channel, data)
                    states.write(json.dumps({"t": round(elapsed, 3), "time": round(time.time(), 3), **data["joints"]}) + "\n")
                    sent += 1
                    if elapsed - last_progress >= 1.0:
                        last_progress = elapsed
                        ctx.progress(100 * elapsed / seconds, "%d s of %g" % (elapsed, seconds))
                        for message in ctx.messages("diagnostics"):  # what a view measured: into the log
                            ctx.log("view: " + json.dumps(message.get("data")))
            if sent == 0:
                log_tail(ctx, log_path)
                raise RuntimeError("No joint states came on " + states_topic)
            ctx.log("%d joint states sent in %g s" % (sent, seconds))
    finally:
        for process in (commander, reader, simulator):
            stop(process)
