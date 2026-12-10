#!/usr/bin/env python3
"""Sets up this repository's colcon workspace, as setup.yaml says. Branch jetson_x650: the companion is the X650's
Jetson Orin Nano (JetPack 6.2 = Ubuntu 22.04, ROS 2 Humble). The sources are prepared on the laptop and copied over:

  sources      (laptop) initialises the submodules (OpenVINS, LET-NET2, px4_msgs, the uXRCE-DDS agent, at their pinned
               commits), applies this repository's patches and copies its files (LET-NET2's ONNX model) into them; a
               patched submodule is left as it is
  sync         (laptop) copies the repository to the Jetson with rsync over ssh (no .git, none of OpenVINS's data,
               evaluation or docs, nor LET-NET2's unbuilt parts); the Jetson's build, install, log and data stay
  check        (Jetson) lists the missing apt packages (with the apt command; runs no sudo), Python modules, RealSense
               udev rules, the OpenCV and CUDA the build needs, and whether ONNX Runtime is installed
  onnxruntime  (Jetson, once, hours) builds ONNX Runtime with CUDA from source into onnxruntime.root; skipped when it
               is there already
  agent        (Jetson, once) builds PX4's uXRCE-DDS agent (third_party/Micro-XRCE-DDS-Agent, with its own Fast-DDS)
               into agent.root, outside the workspace; skipped when it is there already
  build        (Jetson) colcon build of holybro_vio, let_vins, px4_offboard_tests and what they need, a few compile
               jobs at a time

  laptop:  ./setup_workspace.py --config setup.yaml [--dry-run] sources sync
  Jetson:  ./setup_workspace.py --config setup.yaml [--dry-run] check onnxruntime agent build

--dry-run prints what it would do and changes nothing (check still looks). Python 3, PyYAML.
"""
import argparse
import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys

import yaml

STEPS = ("sources", "sync", "check", "onnxruntime", "agent", "build")
STAMP = ".holybro_vio_patched"  # in a patched submodule: the patches applied and files copied, with their sha256
# ONNX Runtime as let_vins needs it: the C++ API header (either layout) and the library with its CUDA provider
ORT_HEADERS = ("include/onnxruntime_cxx_api.h", "include/onnxruntime/onnxruntime_cxx_api.h")
ORT_LIBS = ("lib/libonnxruntime.so", "lib/libonnxruntime_providers_shared.so", "lib/libonnxruntime_providers_cuda.so")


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
            (log if self.dry else fail)("no ROS at %s (setup.yaml ros): this runs on the Jetson, with ROS 2 Humble"
                                        % self.need("ros"))
        return ["bash", "-c", "source %s && %s" % (shlex.quote(setup), script)]

    def expand(self, key):
        """A path from the YAML with ~ expanded"""
        return os.path.expanduser(self.need(key))

    def applied(self, source):
        """What .holybro_vio_patched holds once `source`'s patches are applied and its files copied"""
        for key in ("path", "patches", "files"):
            if key not in source:
                fail("%s: a source has no %s" % (self.config, key))
        return "".join("%s %s\n" % (p, sha256(self.path(p))) for p in source["patches"]) + \
            "".join("%s -> %s %s\n" % (f, d, sha256(self.path(f))) for f, d in sorted(source["files"].items()))

    def ort_missing(self):
        """What of ONNX Runtime isn't in onnxruntime.root (empty: all there)"""
        root = self.expand("onnxruntime.root")
        missing = [] if any(os.path.isfile(os.path.join(root, h)) for h in ORT_HEADERS) else [ORT_HEADERS[0]]
        return missing + [lib for lib in ORT_LIBS if not os.path.isfile(os.path.join(root, lib))]

    def check_patched(self, then):
        """Stops unless every source is there and patched as setup.yaml says (a dry run only says so)"""
        stop = log if self.dry else fail
        for s in self.need("sources"):
            dest = self.path(s["path"])
            stamp = os.path.join(dest, STAMP)
            empty = not os.path.isdir(dest) or not os.listdir(dest)  # an uninitialised submodule is an empty folder
            changed = s["patches"] or s["files"]
            if empty or (changed and not os.path.isfile(stamp)):
                stop("%s is missing or not patched: on the laptop, sources (then sync) before %s" % (s["path"], then))
            elif changed and open(stamp).read() != self.applied(s):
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
            if not s["patches"] and not s["files"]:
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
            for src, rel in sorted(s["files"].items()):
                print("\033[2m+ cp %s %s\033[0m" % (src, os.path.join(s["path"], rel)), flush=True)
                if not self.dry:
                    os.makedirs(os.path.dirname(os.path.join(dest, rel)), exist_ok=True)
                    shutil.copyfile(self.path(src), os.path.join(dest, rel))
            if not self.dry:
                with open(stamp, "w") as f:
                    f.write(applied)
            log("%s: %d patch(es) applied, %d file(s) copied" % (s["path"], len(s["patches"]), len(s["files"])))

    # ----------------------------------------------------------------------------------------------------- sync
    def sync(self):
        self.check_patched("sync")
        if "SET-ME" in self.need("companion.ssh"):
            (log if self.dry else fail)("%s: companion.ssh is %s: set the Jetson's user@address first"
                                        % (self.config, self.need("companion.ssh")))
        target = "%s:%s/" % (self.need("companion.ssh"), self.need("companion.path").rstrip("/"))
        # -rlp, not -a: no -t, so a file that changed gets the companion's time when it arrives. With the laptop's
        # time (-a), a file edited before the companion's last build looks older than that build, and the build
        # skips it. --checksum: changed = different content (the times always differ now)
        cmd = ["rsync", "-rlp", "--checksum", "--delete", "--info=stats1"]
        cmd += ["--exclude=" + e for e in self.need("companion.exclude")]
        self.run(cmd + [self.root + "/", target])
        if not self.dry:
            log("synced to %s; on the Jetson: cd ~/%s && ./setup_workspace.py --config setup.yaml check onnxruntime "
                "agent build" % (target, self.need("companion.path")))

    # ---------------------------------------------------------------------------------------------------- check
    def check(self):
        if not os.path.isfile(os.path.join(self.need("ros"), "setup.bash")):
            fail("no ROS at %s (setup.yaml ros): check runs on the Jetson, with ROS 2 Humble" % self.need("ros"))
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
        # OpenCV: ros-humble-cv-bridge is built against Ubuntu's 4.5; JetPack's 4.8 (nvidia "opencv" packages) installs
        # under the same name libopencv-dev, and let_vins would then mix the two
        version = subprocess.run(["dpkg-query", "-W", "-f=${Version}", "libopencv-dev"], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, universal_newlines=True).stdout.strip()
        if version and not version.startswith("4.5"):
            log("WARNING: libopencv-dev %s is installed, not Ubuntu 22.04's 4.5 that ros-humble-cv-bridge is built "
                "against (JetPack's OpenCV?). Replace it with Ubuntu's: sudo apt purge 'libopencv*' 'opencv-*' "
                "nvidia-opencv; sudo apt install libopencv-dev python3-opencv ros-humble-cv-bridge (README)" % version)
        elif version:
            log("OpenCV: libopencv-dev %s" % version)
        nvcc = "/usr/local/cuda/bin/nvcc"
        cudnn = [h for h in ("/usr/include/cudnn_version.h", "/usr/include/aarch64-linux-gnu/cudnn_version.h")
                 if os.path.isfile(h)]
        log("CUDA %s, cuDNN headers %s (both needed by the onnxruntime step: sudo apt install nvidia-jetpack)"
            % ("found" if os.access(nvcc, os.X_OK) else "NOT found (%s)" % nvcc, cudnn[0] if cudnn else "NOT found"))
        ort = self.ort_missing()
        log("ONNX Runtime in %s: %s" % (self.need("onnxruntime.root"), "installed" if not ort else
                                         "missing %s (the onnxruntime step)" % ", ".join(ort)))
        log("uXRCE-DDS agent: %s" % (self.agent_exe() if os.access(self.agent_exe(), os.X_OK) else
                                     "missing %s (the agent step)" % self.agent_exe()))
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                key, value = line.split(":", 1)
                mem[key] = int(value.split()[0]) / 1048576.0
        log("memory %.1f GB, swap %.1f GB, %d cores: colcon.jobs %d (setup.yaml)"
            % (mem.get("MemTotal", 0), mem.get("SwapTotal", 0), os.cpu_count(), self.need("colcon.jobs")))
        if (missing or out) and not self.dry:
            fail("install the missing packages, then run this again")

    # ---------------------------------------------------------------------------------------------- onnxruntime
    def onnxruntime(self):
        root, src = self.expand("onnxruntime.root"), self.expand("onnxruntime.source")
        if not self.ort_missing():
            log("ONNX Runtime is installed in %s already: nothing to do (delete it to build again)" % root)
            return
        cmake = self.expand("onnxruntime.cmake")
        out = subprocess.run([cmake, "--version"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             universal_newlines=True).stdout if os.access(cmake, os.X_OK) else ""
        found = re.search(r"version (\d+)\.(\d+)", out)
        if not found or (int(found.group(1)), int(found.group(2))) < (3, 28):
            (log if self.dry else fail)("onnxruntime.cmake %s is %s: ONNX Runtime needs CMake 3.28 or newer. "
                                        "pip3 install --user \"cmake>=3.28,<4\"" % (cmake, "missing" if not found else
                                                                                       found.group(0)))
        for path in ("/usr/local/cuda/bin/nvcc",):
            if not os.access(path, os.X_OK):
                (log if self.dry else fail)("%s not found: the CUDA toolkit (sudo apt install nvidia-jetpack)" % path)
        if not os.path.isdir(os.path.join(src, ".git")):
            self.run(["git", "clone", "--recursive", "--depth", "1", "--branch", self.need("onnxruntime.tag"),
                      self.need("onnxruntime.repository"), src])
        else:
            log("%s exists: building it as it is (delete it for a fresh clone of %s)" % (src,
                                                                                       self.need("onnxruntime.tag")))
        args = [str(a) for a in self.need("onnxruntime.build_args")]
        build_dir = os.path.join(src, "build", "Linux", "Release")
        self.run(["bash", "-c", "cd %s && ./build.sh %s --cmake_path %s --update --build"
                  % (shlex.quote(src), " ".join(shlex.quote(a) for a in args), shlex.quote(cmake))])
        self.run([cmake, "--install", build_dir, "--prefix", root])
        # The provider libraries, if the install left them out: they are loaded from libonnxruntime.so's folder
        for lib in ORT_LIBS[1:]:
            built, dest = os.path.join(build_dir, os.path.basename(lib)), os.path.join(root, lib)
            if not self.dry and not os.path.isfile(dest) and os.path.isfile(built):
                print("\033[2m+ cp %s %s\033[0m" % (built, dest), flush=True)
                shutil.copyfile(built, dest)
        if not self.dry:
            missing = self.ort_missing()
            if missing:
                fail("ONNX Runtime built, but %s has no %s" % (root, ", ".join(missing)))
            log("ONNX Runtime installed in %s; %s can go (~10 GB)" % (root, src))

    # ---------------------------------------------------------------------------------------------------- agent
    def agent_exe(self):
        return os.path.join(self.expand("agent.root"), "bin", "MicroXRCEAgent")

    def agent(self):
        exe, build, root = self.agent_exe(), self.expand("agent.build"), self.expand("agent.root")
        if os.access(exe, os.X_OK):
            log("the agent is installed in %s already: nothing to do (delete it to build again)" % root)
            return
        src = self.path(self.need("agent.source"))
        if not os.path.isfile(os.path.join(src, "CMakeLists.txt")):
            (log if self.dry else fail)("%s is empty: on the laptop, sources (then sync) first" % src)
        jobs = self.need("agent.jobs")
        if not isinstance(jobs, int) or isinstance(jobs, bool) or jobs < 1:
            fail("%s: agent.jobs %r: a number of jobs, 1 or more" % (self.config, jobs))
        # Without ROS's environment: the superbuild must not pick ROS's Fast-DDS / Fast-CDR / foonathan_memory
        env = {k: v for k, v in os.environ.items()
               if k not in ("CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH")}
        # The superbuild builds the dependencies, then reconfigures its build folder as the agent itself, so the
        # install that follows is the agent's (PX4's docs: cmake ..; make; make install)
        self.run(["cmake", "-S", src, "-B", build, "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_INSTALL_PREFIX=" + root],
                 env=env)
        self.run(["cmake", "--build", build, "--parallel", str(jobs)], env=env)
        self.run(["cmake", "--build", build, "--target", "install", "--parallel", str(jobs)], env=env)
        if not self.dry:
            if not os.access(exe, os.X_OK):
                fail("the agent built, but %s isn't there" % exe)
            log("the agent is installed in %s; %s can go. Run it with ros2 launch px4_offboard_tests agent.launch.py"
                % (root, build))

    # ---------------------------------------------------------------------------------------------------- build
    def build(self):
        self.check_patched("build")
        ws = self.path(self.need("workspace"))
        jobs = self.need("colcon.jobs")
        if not isinstance(jobs, int) or isinstance(jobs, bool) or jobs < 1:
            fail("%s: colcon.jobs %r: a number of jobs, 1 or more" % (self.config, jobs))
        if "let_vins" in self.need("colcon.packages_up_to") and self.ort_missing():
            (log if self.dry else fail)("let_vins needs ONNX Runtime in %s (missing %s): the onnxruntime step first"
                                        % (self.need("onnxruntime.root"), ", ".join(self.ort_missing())))
        env = dict(os.environ, MAKEFLAGS="-j%d" % jobs)
        cmake_args = list(self.need("colcon.cmake_args")) + ["-DONNXRUNTIME_ROOTDIR=" + self.expand("onnxruntime.root")]
        script = ("cd %s && colcon build --symlink-install --executor sequential --packages-up-to %s --cmake-args %s"
                  % (shlex.quote(ws), " ".join(shlex.quote(p) for p in self.need("colcon.packages_up_to")),
                     " ".join(shlex.quote(c) for c in cmake_args)))
        log("MAKEFLAGS=-j%d" % jobs)
        self.run(self.ros_bash(script), env=env)
        if not self.dry:
            log("built; in each terminal: source %s" % os.path.join(ws, "install", "setup.bash"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--config", required=True, help="setup.yaml")
    ap.add_argument("--dry-run", action="store_true", help="print what it would do, change nothing")
    ap.add_argument("steps", nargs="+", metavar="STEP", help="sources, sync (laptop); check, onnxruntime, agent, "
                                                             "build (Jetson)")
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
