#!/usr/bin/env python3
"""Sets up this repository's colcon workspace, as setup.yaml says. The companion (UP Core, Ubuntu 22.04, ROS 2 Humble)
has no internet as a rule, so the sources are prepared on the laptop and copied over:

  sources   (laptop) initialises the submodules (OpenVINS at its pinned commit) and applies this repository's patches;
            a patched submodule is left as it is
  sync      (laptop) copies the repository to the companion with rsync over ssh (no .git, none of OpenVINS's data,
            evaluation or docs); the companion's build, install, log and data stay
  check     (companion) lists the missing apt packages (with the apt command; runs no sudo), Python modules and
            RealSense udev rules
  build     (companion) colcon build of holybro_vio and what it needs (OpenVINS), a few compile jobs at a time

  laptop:     ./setup_workspace.py --config setup.yaml [--dry-run] sources sync
  companion:  ./setup_workspace.py --config setup.yaml [--dry-run] check build

--dry-run prints what it would do and changes nothing (check still looks). Python 3, PyYAML.
"""
import argparse
import hashlib
import os
import shlex
import subprocess
import sys

import yaml

STEPS = ("sources", "sync", "check", "build")
STAMP = ".holybro_vio_patched"  # in a patched submodule: the patches applied, with their sha256


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def log(msg):
    print("\033[1;36m[setup]\033[0m " + msg, flush=True)


def fail(msg):
    print("\033[1;31m[setup] " + msg + "\033[0m", file=sys.stderr, flush=True)
    sys.exit(1)


class Setup(object):
    def __init__(self, config, dry_run):
        self.config = os.path.abspath(config)
        self.root = os.path.dirname(self.config)
        self.cfg = yaml.safe_load(open(self.config))
        self.dry = dry_run

    def need(self, path):
        node = self.cfg
        for key in path.split("."):
            if not isinstance(node, dict) or key not in node:
                fail("%s: %s missing" % (self.config, path))
            node = node[key]
        return node

    def path(self, rel):
        return os.path.join(self.root, rel)

    def run(self, cmd, env=None):
        print("\033[2m+ %s\033[0m" % " ".join(shlex.quote(c) for c in cmd), flush=True)
        if not self.dry:
            if subprocess.run(cmd, env=env).returncode != 0:
                fail("failed: %s" % " ".join(cmd))

    def ros_bash(self, script):
        """bash -c with ROS sourced"""
        setup = os.path.join(self.need("ros"), "setup.bash")
        if not os.path.isfile(setup):
            (log if self.dry else fail)("no ROS at %s (setup.yaml ros): this runs on the companion, with ROS 2 Humble"
                                        % self.need("ros"))
        return ["bash", "-c", "source %s && %s" % (shlex.quote(setup), script)]

    def applied(self, source):
        """What .holybro_vio_patched holds once `source`'s patches are applied"""
        for key in ("path", "patches"):
            if key not in source:
                fail("%s: a source has no %s" % (self.config, key))
        return "".join("%s %s\n" % (p, sha256(self.path(p))) for p in source["patches"])

    def check_patched(self, then):
        """Stops unless every source is there and patched as setup.yaml says (a dry run only says so)"""
        stop = log if self.dry else fail
        for s in self.need("sources"):
            dest = self.path(s["path"])
            stamp = os.path.join(dest, STAMP)
            empty = not os.path.isdir(dest) or not os.listdir(dest)  # an uninitialised submodule is an empty folder
            if empty or (s["patches"] and not os.path.isfile(stamp)):
                stop("%s is missing or not patched: on the laptop, sources (then sync) before %s" % (s["path"], then))
            elif s["patches"] and open(stamp).read() != self.applied(s):
                stop("%s was patched with other patches or other versions of them: sources again on the laptop "
                     "(see its message), then sync" % s["path"])

    # -------------------------------------------------------------------------------------------------- sources
    def sources(self):
        if not os.path.exists(os.path.join(self.root, ".git")):
            fail("%s is not a git clone (sources runs on the laptop's clone; the companion gets the result by sync)"
                 % self.root)
        for s in self.need("sources"):
            applied = self.applied(s)
            dest = self.path(s["path"])
            self.run(["git", "-C", self.root, "submodule", "update", "--init", s["path"]])
            if not s["patches"]:
                continue
            stamp = os.path.join(dest, STAMP)
            reset = "git -C %s reset --hard && git -C %s clean -fdx" % (s["path"], s["path"])
            if os.path.isfile(stamp):
                if open(stamp).read() == applied:
                    log("%s: patched already" % s["path"])
                    continue
                fail("%s was patched with other patches or other versions of them (%s): reset it (%s), then run "
                     "sources again" % (s["path"], STAMP, reset))
            if not self.dry:
                dirty = subprocess.run(["git", "-C", dest, "status", "--porcelain"], stdout=subprocess.PIPE,
                                       universal_newlines=True).stdout.strip()
                if dirty:
                    fail("%s has local changes and no %s: reset it (%s), then run sources again" % (s["path"], STAMP,
                                                                                                    reset))
            for patch in s["patches"]:
                self.run(["git", "-C", dest, "apply", "--whitespace=nowarn", self.path(patch)])
            if not self.dry:
                with open(stamp, "w") as f:
                    f.write(applied)
            log("%s: %d patch(es) applied" % (s["path"], len(s["patches"])))

    # ----------------------------------------------------------------------------------------------------- sync
    def sync(self):
        self.check_patched("sync")
        target = "%s:%s/" % (self.need("companion.ssh"), self.need("companion.path").rstrip("/"))
        # -rlp, not -a: no -t, so a file that changed gets the companion's time when it arrives. With the laptop's
        # time (-a), a file edited before the companion's last build looks older than that build, and the build
        # skips it. --checksum: changed = different content (the times always differ now)
        cmd = ["rsync", "-rlp", "--checksum", "--delete", "--info=stats1"]
        cmd += ["--exclude=" + e for e in self.need("companion.exclude")]
        self.run(cmd + [self.root + "/", target])
        if not self.dry:
            log("synced to %s; on the companion: cd ~/%s && ./setup_workspace.py --config setup.yaml check build"
                % (target, self.need("companion.path")))

    # ---------------------------------------------------------------------------------------------------- check
    def check(self):
        if not os.path.isfile(os.path.join(self.need("ros"), "setup.bash")):
            fail("no ROS at %s (setup.yaml ros): check runs on the companion, with ROS 2 Humble" % self.need("ros"))
        missing = []
        for pkg in self.need("apt"):
            out = subprocess.run(["dpkg-query", "-W", "-f=${Status}", pkg], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, universal_newlines=True).stdout
            if out.strip() != "install ok installed":
                missing.append(pkg)
        modules = self.need("python_modules")
        probe = ("import importlib.util, sys; "
                 "print(' '.join(m for m in sys.argv[1:] if importlib.util.find_spec(m) is None))")
        out = subprocess.run(self.ros_bash("python3 -c %s %s" % (shlex.quote(probe), " ".join(modules))),
                             stdout=subprocess.PIPE, universal_newlines=True).stdout.split()
        if missing:
            log("missing apt packages: sudo apt install " + " ".join(missing))
        else:
            log("apt: all %d packages installed" % len(self.need("apt")))
        if out:
            log("missing Python modules: %s (apt: python3-<name>, ROS ones ros-humble-<name>)" % " ".join(out))
        else:
            log("Python: all %d modules found" % len(modules))
        rules = [r for r in self.need("udev_rules") if os.path.isfile(r)]
        if rules:
            log("RealSense udev rules: %s" % rules[0])
        else:
            log("WARNING: no RealSense udev rules (%s): the IMU will fail with 'Permission denied'. Copy the laptop's "
                "/lib/udev/rules.d/60-librealsense2-udev-rules.rules to /etc/udev/rules.d/ here, then "
                "sudo udevadm control --reload-rules && sudo udevadm trigger, and replug the camera"
                % ", ".join(self.need("udev_rules")))
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                key, value = line.split(":", 1)
                mem[key] = int(value.split()[0]) / 1048576.0
        log("memory %.1f GB, swap %.1f GB, %d cores: colcon.jobs %d (setup.yaml)"
            % (mem.get("MemTotal", 0), mem.get("SwapTotal", 0), os.cpu_count(), self.need("colcon.jobs")))
        if (missing or out) and not self.dry:
            fail("install the missing packages, then run this again")

    # ---------------------------------------------------------------------------------------------------- build
    def build(self):
        self.check_patched("build")
        ws = self.path(self.need("workspace"))
        jobs = self.need("colcon.jobs")
        if not isinstance(jobs, int) or isinstance(jobs, bool) or jobs < 1:
            fail("%s: colcon.jobs %r: a number of jobs, 1 or more" % (self.config, jobs))
        env = dict(os.environ, MAKEFLAGS="-j%d" % jobs)
        script = ("cd %s && colcon build --symlink-install --executor sequential --packages-up-to %s --cmake-args %s"
                  % (shlex.quote(ws), " ".join(shlex.quote(p) for p in self.need("colcon.packages_up_to")),
                     " ".join(shlex.quote(c) for c in self.need("colcon.cmake_args"))))
        log("MAKEFLAGS=-j%d" % jobs)
        self.run(self.ros_bash(script), env=env)
        if not self.dry:
            log("built; in each terminal: source %s" % os.path.join(ws, "install", "setup.bash"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--config", required=True, help="setup.yaml")
    ap.add_argument("--dry-run", action="store_true", help="print what it would do, change nothing")
    ap.add_argument("steps", nargs="+", metavar="STEP", help="sources, sync (laptop); check, build (companion)")
    a = ap.parse_args()
    for step in a.steps:
        if step not in STEPS:
            ap.error("unknown step %s: %s" % (step, ", ".join(STEPS)))
    setup = Setup(a.config, a.dry_run)
    for step in [s for s in STEPS if s in a.steps]:
        log("--- %s" % step)
        getattr(setup, step)()


if __name__ == "__main__":
    main()
