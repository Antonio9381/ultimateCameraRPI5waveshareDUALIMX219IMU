#!/usr/bin/env python3
"""Start the camera and the features that are turned on in config.yaml.

  python3 run.py                        start everything that is on
  python3 run.py --dry-run              print the commands without starting them
  python3 run.py --check                check that this machine is ready, then stop
  python3 run.py --list                 show the features and their params
  python3 run.py --camera-only          start the camera with every feature off
  python3 run.py --packages             print the ROS 2 packages the config needs
  python3 run.py --enable slam --disable depth
  python3 run.py --set depth.disparity_range=96 --set camera.fps=10

--enable, --disable and --set change one run only. They do not edit the config file.

Another program, such as the dashboard, can change settings while this runs. See LiveControl.
"""
import argparse
import copy
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
MOUNT_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")
CONFIG_KEYS = {"camera", "camera_params", "mount", "features"}
STOP_SECONDS = 8


class ConfigError(Exception):
    pass


def load_yaml(path):
    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise ConfigError(f"File not found: {path}")
    except yaml.YAMLError as err:
        raise ConfigError(f"{path} is not valid YAML: {err}")
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path} must contain 'name: value' settings")
    return data


def load_folder(folder):
    return {p.stem: load_yaml(p) for p in sorted((ROOT / folder).glob("*.yaml"))}


def section(parent, key, where):
    """Return parent[key] as a dict, treating a missing or empty section as {}."""
    value = parent.get(key)
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise ConfigError(f"'{where}' must contain 'name: value' settings")
    return value


def merge_params(defaults, overrides, where):
    """Apply overrides to the defaults, rejecting unknown names and wrong types."""
    merged = dict(defaults or {})
    for name, value in overrides.items():
        if name not in merged:
            known = ", ".join(merged) or "none"
            raise ConfigError(f"Unknown param '{where}.{name}'. Known params: {known}")
        default = merged[name]
        if type(default) is float and type(value) is int:
            value = float(value)
        if type(value) is not type(default):
            raise ConfigError(
                f"'{where}.{name}' must be {type(default).__name__}, got {value!r}")
        merged[name] = value
    return merged


def apply_cli(config, args):
    """Apply --enable, --disable and --set on top of the config file."""
    unknown = set(config) - CONFIG_KEYS
    if unknown:
        raise ConfigError(f"Unknown setting in config: {', '.join(sorted(map(str, unknown)))}")
    features = {}
    for name in section(config, "features", "features"):
        entry = dict(section(config["features"], name, f"features.{name}"))
        bad = set(entry) - {"enabled", "params"}
        if bad:
            raise ConfigError(f"Unknown setting in features.{name}: {', '.join(map(str, bad))}. "
                              "Put feature settings under 'params'.")
        if not isinstance(entry.get("enabled", False), bool):
            raise ConfigError(f"features.{name}.enabled must be true or false")
        entry["params"] = dict(section(entry, "params", f"features.{name}.params"))
        features[name] = entry
    camera_params = dict(section(config, "camera_params", "camera_params"))

    for names, state in ((args.enable, True), (args.disable, False)):
        for name in names:
            features.setdefault(name, {"params": {}})["enabled"] = state
    for item in args.set:
        target, equals, raw = item.partition("=")
        name, dot, param = target.partition(".")
        if not (equals and dot and name and param):
            raise ConfigError(f"--set needs feature.param=value, got '{item}'")
        try:
            value = yaml.safe_load(raw)
        except yaml.YAMLError:
            raise ConfigError(f"--set could not read the value in '{item}'")
        if name == "camera":
            camera_params[param] = value
        else:
            features.setdefault(name, {"params": {}})["params"][param] = value
    return dict(config, features=features, camera_params=camera_params)


def resolve_features(config, manifests):
    """Return the enabled features, each one after the features it needs."""
    for name in config["features"]:
        if name not in manifests:
            raise ConfigError(f"Unknown feature '{name}'. Known features: {', '.join(manifests)}")
    order = []

    def add(name, chain=()):
        if name in chain:
            raise ConfigError("Features need each other in a loop: " + " > ".join(chain + (name,)))
        if name in order:
            return
        if name not in manifests:
            raise ConfigError(f"'{chain[-1]}' needs '{name}', which has no file in features/")
        if manifests[name].get("planned"):
            raise ConfigError(f"'{name}' is not built yet. Set it to 'enabled: false'.")
        for needed in manifests[name].get("needs") or []:
            add(needed, chain + (name,))
        order.append(name)

    for name, entry in config["features"].items():
        if entry.get("enabled", False):
            add(name)
    return order


def to_text(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, str) and value.startswith("~"):
        return os.path.expanduser(value)
    return str(value)


def build_commands(source, values, where):
    """Fill in the {params}. Splitting first keeps values with spaces in one piece."""
    text = {key: to_text(value) for key, value in values.items()}
    commands = {}
    for name, template in (source.get("commands") or {}).items():
        try:
            commands[name] = [part.format_map(text) for part in shlex.split(template)]
        except KeyError as err:
            raise ConfigError(f"{where}: command '{name}' uses {err}, which is not a param")
    return commands


def make_plan(config, cameras, manifests, control):
    """Turn the settings into commands, needed packages and needed calibration files."""
    camera_name = config.get("camera")
    if camera_name not in cameras:
        raise ConfigError(f"Unknown camera '{camera_name}'. Known cameras: {', '.join(cameras)}")
    camera = cameras[camera_name]
    order = resolve_features(config, manifests)

    values = merge_params(camera.get("params"), config["camera_params"], "camera")
    if values.get("fps", 1) <= 0:
        raise ConfigError("'camera.fps' must be above 0")
    camera_params = dict(values)
    if "fps" in values:
        values["frame_us"] = round(1_000_000 / values["fps"])
    mount = merge_params(dict.fromkeys(MOUNT_KEYS, 0.0), section(config, "mount", "mount"), "mount")
    values.update({f"mount_{key}": value for key, value in mount.items()})
    calibration = {side: ROOT / path for side, path in (camera.get("calibration") or {}).items()}
    values.update({f"calibration_{side}": path for side, path in calibration.items()})
    values["repo"] = ROOT

    commands = build_commands(camera, values, f"cameras/{camera_name}.yaml")
    owners = dict.fromkeys(commands, "camera")
    packages = list(camera.get("packages") or [])
    needs_calibration = False
    # Params are checked for features that are off too, so typos show up early.
    params = {name: merge_params(manifest.get("params"),
                                 config["features"].get(name, {}).get("params", {}), name)
              for name, manifest in manifests.items()}
    for name in order:
        manifest = manifests[name]
        feature_values = {**params[name], "repo": ROOT, "control": control}
        for key, command in build_commands(
                manifest, feature_values, f"features/{name}.yaml").items():
            if key in commands:
                raise ConfigError(f"Two commands are both named '{key}'")
            commands[key] = command
            owners[key] = name
        packages += manifest.get("packages") or []
        needs_calibration |= bool(manifest.get("needs_calibration"))
    return {
        "camera": camera_name,
        "camera_params": camera_params,
        "features": order,
        "params": params,
        "commands": commands,
        "owners": owners,
        "packages": list(dict.fromkeys(packages)),
        "calibration": list(calibration.values()) if needs_calibration else [],
    }


def find_problems(plan):
    """List what is missing on this machine."""
    if not shutil.which("ros2"):
        return ["ROS 2 was not found. Install it, or run: source /opt/ros/<version>/setup.bash"]
    problems = []
    for package in plan["packages"]:
        found = subprocess.run(["ros2", "pkg", "prefix", package], capture_output=True)
        if found.returncode:
            problems.append(f"ROS 2 package '{package}' is not installed. In Docker, run "
                            "./docker.sh build again with the same options.")
    for path in plan["calibration"]:
        if not path.is_file():
            problems.append(f"Calibration file is missing: {path}. "
                            "To make it, run ./docker.sh calibrate --square 25")
    return problems


def signal_group(process, sig):
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        pass


def group_alive(process):
    process.poll()  # collect the exit status so a finished process is not counted
    try:
        os.killpg(process.pid, 0)
        return True
    except ProcessLookupError:
        return False


def stop_all(processes):
    """Ask every command to stop, and force the ones that do not."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        alive = [p for p in processes.values() if group_alive(p)]
        if not alive:
            return
        for process in alive:
            signal_group(process, sig)
        deadline = time.monotonic() + STOP_SECONDS
        while time.monotonic() < deadline and any(group_alive(p) for p in alive):
            time.sleep(0.1)


class LiveControl:
    """Lets another program see and change the settings through two files in a folder.

    A command gets the folder's path as {control}.

    state.json (we write it): the camera, features, process ids and the last request's result.
    request.json (they write it, under another name first and then renamed):
        {"id": "a1", "set": {"depth": {"enabled": true, "params": {"disparity_range": 96}},
                             "camera": {"params": {"fps": 10}}}}
    A request is applied completely or not at all. It does not edit the config file.
    """

    def __init__(self, folder, config, cameras, manifests):
        self.folder = folder
        self.config = config
        self.cameras = cameras
        self.manifests = manifests
        self.last_request = None

    def read_request(self):
        path = self.folder / "request.json"
        try:
            text = path.read_text(encoding="utf-8")
            path.unlink()
        except FileNotFoundError:
            return None
        try:
            request = json.loads(text)
        except ValueError:
            request = None
        return request if isinstance(request, dict) else {}

    def make_change(self, request, old_plan):
        """Return the new config, the new plan and the names that were changed."""
        changes = request.get("set")
        if not isinstance(changes, dict) or not changes:
            raise ConfigError("The request needs a 'set' section")
        config = copy.deepcopy(self.config)
        for name in changes:
            change = section(changes, name, name)
            params = section(change, "params", f"{name}.params")
            allowed = {"params"} if name == "camera" else {"params", "enabled"}
            if set(change) - allowed:
                raise ConfigError(f"'{name}' accepts only: {', '.join(sorted(allowed))}")
            if name == "camera":
                config["camera_params"].update(params)
                continue
            entry = config["features"].setdefault(name, {"params": {}})
            entry["params"].update(params)
            if "enabled" in change:
                if not isinstance(change["enabled"], bool):
                    raise ConfigError(f"'{name}.enabled' must be true or false")
                entry["enabled"] = change["enabled"]
        plan = make_plan(config, self.cameras, self.manifests, self.folder)
        new_packages = [p for p in plan["packages"] if p not in old_plan["packages"]]
        problems = find_problems({**plan, "packages": new_packages})
        if problems:
            raise ConfigError(". ".join(problems))
        return config, plan, set(changes)

    def write_state(self, plan, processes, errors):
        alive = {name for name, process in processes.items() if process.poll() is None}
        features = []
        for name, manifest in self.manifests.items():
            commands = [key for key, owner in plan["owners"].items() if owner == name]
            features.append({
                "name": name,
                "description": manifest.get("description", ""),
                "enabled": self.config["features"].get(name, {}).get("enabled", False),
                "running": name in plan["features"] and alive.issuperset(commands),
                "planned": bool(manifest.get("planned")),
                "params": plan["params"][name],
                "needed_by": [other for other in plan["features"]
                              if name in (self.manifests[other].get("needs") or [])],
                "error": errors.get(name),
            })
        state = {
            "camera": {"name": plan["camera"], "params": plan["camera_params"],
                       "error": errors.get("camera")},
            "features": features,
            "commands": {name: {"feature": plan["owners"][name], "pid": processes[name].pid}
                         for name in plan["commands"] if name in alive},
            "last_request": self.last_request,
        }
        temporary = self.folder / "state.json.tmp"
        temporary.write_text(json.dumps(state), encoding="utf-8")
        temporary.replace(self.folder / "state.json")


def run(plan, live=None):
    """Run every command until Ctrl+C.

    Without live control, one command stopping by itself stops everything. With it, only that
    feature stops, so the other features and the dashboard stay up to show what happened.
    """
    stopping = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.append(True))
    processes = {}
    errors = {}  # feature (or "camera") -> why it stopped

    def start_missing():
        for name, command in plan["commands"].items():
            if stopping:
                return
            if name not in processes and plan["owners"][name] not in errors:
                print(f"[run] starting {name}", flush=True)
                # A separate session lets us stop a command with everything it started.
                processes[name] = subprocess.Popen(command, start_new_session=True)

    def stop(names):
        stop_all({name: processes[name] for name in names})
        for name in names:
            del processes[name]

    try:
        start_missing()
        if live:
            live.write_state(plan, processes, errors)
        while not stopping:
            changed = False
            for name in [n for n, p in processes.items() if p.poll() is not None]:
                if name not in processes:
                    continue  # already stopped together with another command of its feature
                message = f"'{name}' stopped by itself (exit code {processes[name].returncode})"
                if not live:
                    print(f"[run] {message}. Stopping everything.", file=sys.stderr)
                    return 1
                owner = plan["owners"][name]
                print(f"[run] {message}. Stopping {owner}.", file=sys.stderr)
                errors[owner] = message
                stop([n for n in processes if plan["owners"][n] == owner])
                changed = True

            request = live.read_request() if live else None
            if request is not None:
                live.last_request = {"id": request.get("id"), "ok": True, "error": None}
                try:
                    live.config, new_plan, names = live.make_change(request, plan)
                except ConfigError as err:
                    live.last_request.update(ok=False, error=str(err))
                else:
                    stop([n for n in processes
                          if new_plan["commands"].get(n) != plan["commands"][n]])
                    plan = new_plan
                    # A feature that crashed is tried again only when the request names it.
                    errors = {n: e for n, e in errors.items()
                              if n not in names and (n == "camera" or n in plan["features"])}
                    start_missing()
                changed = True
            if changed:
                live.write_state(plan, processes, errors)
            if not processes:
                print("[run] nothing is left running", file=sys.stderr)
                return 1
            time.sleep(0.2)
        return 0
    finally:
        print("[run] stopping", flush=True)
        stop_all(processes)


def print_list(cameras, manifests):
    print("Cameras:")
    for name, camera in cameras.items():
        print(f"  {name}: {camera.get('description', '')}")
        for param, default in (camera.get("params") or {}).items():
            print(f"      {param} = {to_text(default)}")
    print("\nFeatures:")
    for name, manifest in manifests.items():
        note = " (not built yet)" if manifest.get("planned") else ""
        print(f"  {name}: {manifest.get('description', '')}{note}")
        for param, default in (manifest.get("params") or {}).items():
            print(f"      {param} = {to_text(default)}")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=ROOT / "config.yaml", help="config file to use")
    parser.add_argument("--enable", action="append", default=[], metavar="FEATURE")
    parser.add_argument("--disable", action="append", default=[], metavar="FEATURE")
    parser.add_argument("--camera-only", action="store_true", help="turn every feature off")
    parser.add_argument("--set", action="append", default=[], metavar="FEATURE.PARAM=VALUE")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="print the commands only")
    mode.add_argument("--check", action="store_true", help="check this machine only")
    mode.add_argument("--packages", action="store_true", help="print the needed ROS 2 packages")
    mode.add_argument("--list", action="store_true", help="show features and params")
    args = parser.parse_args(argv)

    control = Path(tempfile.gettempdir(), f"drone_camera_{os.getpid()}")
    try:
        cameras, manifests = load_folder("cameras"), load_folder("features")
        if args.list:
            print_list(cameras, manifests)
            return 0
        config = apply_cli(load_yaml(args.config), args)
        if args.camera_only:
            for entry in config["features"].values():
                entry["enabled"] = False
        plan = make_plan(config, cameras, manifests, control)
    except ConfigError as err:
        print(f"Config error: {err}", file=sys.stderr)
        return 2

    if args.packages:
        print("\n".join(plan["packages"]))
        return 0
    print(f"Camera: {plan['camera']}")
    print(f"Features: {', '.join(plan['features']) or 'none (camera only)'}", flush=True)
    if args.dry_run:
        for name, command in plan["commands"].items():
            print(f"\n# {name}\n{shlex.join(command)}")
        return 0
    problems = find_problems(plan)
    if problems:
        print("Not ready to start:", file=sys.stderr)
        for problem in problems:
            print(f"  - {problem}", file=sys.stderr)
        return 1
    if args.check:
        print("Ready to start.")
        return 0
    if not any(str(control) in part for command in plan["commands"].values() for part in command):
        return run(plan)
    control.mkdir(mode=0o700)
    try:
        return run(plan, LiveControl(control, config, cameras, manifests))
    finally:
        shutil.rmtree(control, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
