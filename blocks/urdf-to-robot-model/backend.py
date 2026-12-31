import os
import shlex
import subprocess


def ros_command(ctx, command):
    """A bash command line that runs `command` in the ROS 2 workspace of the Setup file setting."""
    setup = os.path.expanduser(str(ctx.params.get("setup") or "~/ros2_ws/install/setup.bash"))
    if not os.path.isfile(setup):
        raise RuntimeError("Setup file not found on this worker: " + setup)
    return ["bash", "-c", "source %s && exec %s" % (shlex.quote(setup), command)]


def ros_env():
    # The worker's own Python settings would reach ROS 2's Python and hide its packages.
    return {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}


def run(ctx):
    urdfs = [f for f in ctx.inputs.get("urdf", []) if f.name.lower().endswith(".urdf")]
    if not urdfs:
        raise RuntimeError("No .urdf file in the URDF input")
    for i, f in enumerate(urdfs):
        name = os.path.splitext(os.path.basename(f.name))[0] + ".robot.json"
        out = ctx.output("model", name)
        done = subprocess.run(
            ros_command(ctx, "ros2 run esasim_ros2_sim_bridge urdf_to_robot_json %s %s" % (shlex.quote(str(f.path)), shlex.quote(str(out)))),
            capture_output=True, text=True, env=ros_env())
        for line in done.stderr.splitlines():
            ctx.log(line)
        if done.returncode != 0:
            raise RuntimeError("%s: %s" % (f.name, done.stderr.strip() or "urdf_to_robot_json failed"))
        ctx.log("%s -> %s (%d bytes)" % (f.name, name, os.path.getsize(out)))
        ctx.progress(100 * (i + 1) / len(urdfs), name)
