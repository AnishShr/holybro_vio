#!/usr/bin/env python3
"""Sets up this repository's colcon workspace, as setup.yaml says. Branch jetson_humble: the companion is a Jetson Orin
NX on JetPack 7.2.2 (Ubuntu 24.04, CUDA 13.2, TensorRT 11.4), and the steps marked Jetson run in its ROS 2 Humble
container (docker/jetson: this repository is ~/holybro_vio there and on the Jetson). The x86 Docker image (docker/) runs it on
Humble too, and a native Jazzy works as well. The ROS 2 in use is the one of setup.yaml's `ros` that is installed. The
sources are prepared on the laptop and copied over, or on the Jetson itself:

  sources      (laptop) initialises the submodules (OpenVINS, LET-NET2, px4_msgs, the uXRCE-DDS agent, at their pinned
               commits), applies this repository's patches and copies its files (LET-NET2's ONNX model) into them; a
               patched submodule is left as it is
  sync         (laptop) copies the repository to the Jetson with rsync over ssh (no .git, none of OpenVINS's data,
               evaluation or docs, nor LET-NET2's unbuilt parts); the Jetson's build, install, log and data stay
  check        (Jetson) lists the missing apt packages (with the apt command; runs no sudo; a ROS package built from
               source counts), Python modules, RealSense udev rules, the OpenCV, CUDA, cuDNN and TensorRT the build
               needs, and whether Ceres, ONNX Runtime and the agent are installed
  ceres        (Jetson, once) builds Ceres Solver 2.1 from source into ceres.root (Ubuntu 24.04's 2.2 lacks what
               OpenVINS and VINS-Fusion use); skipped when it is there already
  onnxruntime  (Jetson, once, hours) builds ONNX Runtime with CUDA and TensorRT from source into onnxruntime.root,
               with onnxruntime.patches applied to its checkout; skipped when it is there already
  agent        (Jetson, once) builds PX4's uXRCE-DDS agent (third_party/Micro-XRCE-DDS-Agent, with its own Fast-DDS)
               into agent.root, outside the workspace; skipped when it is there already
  build        (Jetson) colcon build of holybro_vio, let_vins, px4_offboard_tests and what they need, a few compile
               jobs at a time

  laptop:  ./setup_workspace.py --config setup.yaml [--dry-run] sources sync
  Jetson, in the container:  ./setup_workspace.py --config setup.yaml [--dry-run] check ceres onnxruntime agent build

--dry-run prints what it would do and changes nothing (check still looks). Python 3, PyYAML.
"""
import argparse
import glob
import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys

import yaml

STEPS = ("sources", "sync", "check", "ceres", "onnxruntime", "agent", "build")
STAMP = ".holybro_vio_patched"  # in a patched submodule: the patches applied and files copied, with their sha256
# ONNX Runtime as let_vins needs it: the C++ API header (either layout) and the library with its CUDA and TensorRT
# providers (letvins.let_device cuda | tensorrt)
ORT_HEADERS = ("include/onnxruntime_cxx_api.h", "include/onnxruntime/onnxruntime_cxx_api.h")
ORT_LIBS = ("lib/libonnxruntime.so", "lib/libonnxruntime_providers_shared.so", "lib/libonnxruntime_providers_cuda.so",
            "lib/libonnxruntime_providers_tensorrt.so")
# What the onnxruntime step compiles and links against, and the JetPack package each comes from: headers in the
# system include folders (/usr/include or its arch folder), libraries in --cudnn_home / --tensorrt_home. ONNX Runtime's
# TensorRT provider includes NvInferPlugin.h, whose package libnvinfer-dev doesn't pull in
ORT_PREREQ_HEADERS = (("cudnn_version.h", "libcudnn9-headers-cuda-13"), ("NvInferVersion.h", "libnvinfer-headers-dev"),
                      ("NvInfer.h", "libnvinfer-headers-dev"), ("NvInferPlugin.h", "libnvinfer-headers-plugin-dev"),
                      ("NvOnnxParser.h", "libnvonnxparsers-dev"))
ORT_PREREQ_LIBS = (("--cudnn_home", "libcudnn.so", "libcudnn9-dev-cuda-13"),
                   ("--tensorrt_home", "libnvinfer.so", "libnvinfer-dev"),
                   ("--tensorrt_home", "libnvonnxparser.so", "libnvonnxparsers-dev"))
# Ceres as the build needs it (ceres.root): its CMake package (-DCeres_DIR) and library
CERES_CONFIG = "lib/cmake/Ceres"
CERES_FILES = (CERES_CONFIG + "/CeresConfig.cmake", CERES_CONFIG + "/CeresConfigVersion.cmake", "lib/libceres.so")


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def log(msg):
    print("\033[1;36m[setup]\033[0m " + msg, flush=True)


def fail(msg):
    print("\033[1;31m[setup] " + msg + "\033[0m", file=sys.stderr, flush=True)
    sys.exit(1)


def header_version(candidates, names):
    """The version a header's #defines give (names: the major, minor, patch macros; any one of the lists in names),
    from the first header of candidates (glob patterns) that exists: (path, "x.y.z"), or (None, None)"""
    for pattern in candidates:
        for path in sorted(glob.glob(pattern)):
            text = open(path, errors="replace").read()
            for macros in names:
                found = [re.search(r"#define\s+%s\s+(\d+)" % m, text) for m in macros]
                if all(found):
                    return path, ".".join(f.group(1) for f in found)
            return path, "?"
    return None, None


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

    def distro(self):
        """The ROS 2 in use: the one of setup.yaml's ros (name: folder) that is installed; with more than one
        installed, the one ROS_DISTRO names. (name, folder)"""
        ros = self.need("ros")
        if not isinstance(ros, dict) or not ros:
            fail("%s: ros: the ROS 2 distributions, name: folder" % self.config)
        there = [d for d in ros if os.path.isfile(os.path.join(os.path.expanduser(ros[d]), "setup.bash"))]
        if len(there) > 1 and os.environ.get("ROS_DISTRO") in there:
            there = [os.environ["ROS_DISTRO"]]
        if len(there) != 1:
            fail("%s: ROS 2 %s installed (setup.yaml ros: %s)%s" % (
                self.config, "isn't" if not there else "%s are all" % " and ".join(there),
                ", ".join("%s %s" % (d, p) for d, p in ros.items()),
                "" if not there else ": source the one to use (ROS_DISTRO names it)"))
        return there[0], os.path.expanduser(ros[there[0]])

    def ros_bash(self, script):
        """bash -c with ROS sourced"""
        setup = os.path.join(self.distro()[1], "setup.bash")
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

    def ceres_missing(self):
        """What of Ceres isn't in ceres.root, or its version if it isn't ceres.tag's: empty when it is installed"""
        root = self.expand("ceres.root")
        missing = [f for f in CERES_FILES if not os.path.isfile(os.path.join(root, f))]
        if missing:
            return missing
        found = re.search(r'PACKAGE_VERSION\s+"([^"]+)"', open(os.path.join(root, CERES_FILES[1])).read())
        version = found.group(1) if found else "?"
        return [] if version == str(self.need("ceres.tag")) else ["version %s, not %s" % (version, self.need("ceres.tag"))]

    def ort_prereqs_missing(self):
        """What of CUDA, cuDNN and TensorRT the onnxruntime step needs isn't there: ["what (package)", ...]"""
        missing = []
        nvcc = os.path.join(self.build_arg("--cuda_home") or "/usr/local/cuda", "bin", "nvcc")
        if not os.access(nvcc, os.X_OK):
            missing.append("%s (cuda-toolkit)" % nvcc)
        for header, package in ORT_PREREQ_HEADERS:
            if not glob.glob("/usr/include/" + header) + glob.glob("/usr/include/*/" + header):
                missing.append("%s (%s)" % (header, package))
        for flag, lib, package in ORT_PREREQ_LIBS:
            folder = self.build_arg(flag)
            if not folder or not os.path.exists(os.path.join(folder, lib)):
                missing.append("%s in %s (%s)" % (lib, folder, package))
        return missing

    def build_arg(self, flag):
        """The value after flag in onnxruntime.build_args (None if flag isn't there)"""
        args = [str(a) for a in self.need("onnxruntime.build_args")]
        return args[args.index(flag) + 1] if flag in args[:-1] else None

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
            log("synced to %s; on the Jetson, in its container (the repository is ~/holybro_vio there): "
                "./setup_workspace.py --config setup.yaml check ceres onnxruntime agent build" % target)

    # ---------------------------------------------------------------------------------------------------- check
    def check(self):
        distro = self.distro()[0]
        log("ROS 2 %s (%s)" % (distro, self.distro()[1]))
        missing = []
        for pkg in [p.replace("{distro}", distro) for p in self.need("apt")]:
            out = subprocess.run(["dpkg-query", "-W", "-f=${Status}", pkg], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, universal_newlines=True).stdout
            if out.strip() != "install ok installed":
                missing.append(pkg)
        # A ROS package built from source counts for its ros-<distro>-<name> entry (the Jetson's container builds
        # realsense2_camera against an RSUSB librealsense): asked of ROS's package index, with ROS sourced
        prefix = "ros-%s-" % distro
        source_names = [p[len(prefix):].replace("-", "_") for p in missing if p.startswith(prefix)]
        if source_names:
            probe = ("import sys\n"
                     "from ament_index_python.packages import get_package_prefix, PackageNotFoundError\n"
                     "for n in sys.argv[1:]:\n"
                     "    try:\n"
                     "        print(n, get_package_prefix(n))\n"
                     "    except PackageNotFoundError:\n"
                     "        pass\n")
            found = subprocess.run(self.ros_bash("python3 -c %s %s" % (shlex.quote(probe), " ".join(source_names))),
                                   stdout=subprocess.PIPE, universal_newlines=True).stdout.split("\n")
            for line in [f for f in found if f.strip()]:
                name, where = line.split(" ", 1)
                missing.remove(prefix + name.replace("_", "-"))
                log("%s: built from source (%s)" % (name, where))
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
            log("missing Python modules: %s (apt: python3-<name>, ROS ones ros-%s-<name>)" % (" ".join(out), distro))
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
        # OpenCV: ros-<distro>-cv-bridge is built against Ubuntu's (versions "+dfsg"); NVIDIA's OpenCV (JetPack's
        # nvidia-opencv) installs under the same name libopencv-dev, and let_vins would then mix the two
        version = subprocess.run(["dpkg-query", "-W", "-f=${Version}", "libopencv-dev"], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, universal_newlines=True).stdout.strip()
        if version and "+dfsg" not in version:
            log("WARNING: libopencv-dev %s is installed, not Ubuntu's that ros-%s-cv-bridge is built against "
                "(JetPack's OpenCV?). Replace it with Ubuntu's: sudo apt purge 'libopencv*' 'opencv-*' nvidia-opencv; "
                "sudo apt install libopencv-dev python3-opencv ros-%s-cv-bridge (README)" % (version, distro, distro))
        elif version:
            log("OpenCV: libopencv-dev %s" % version)
        # What the onnxruntime step builds against (JetPack's; informative: the step itself stops if one is missing)
        nvcc = os.path.join(self.build_arg("--cuda_home") or "/usr/local/cuda", "bin", "nvcc")
        cuda = subprocess.run([nvcc, "--version"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              universal_newlines=True).stdout if os.access(nvcc, os.X_OK) else ""
        cuda = re.search(r"release ([\d.]+)", cuda)
        cudnn = header_version(["/usr/include/cudnn_version.h", "/usr/include/*/cudnn_version.h"],
                               [("CUDNN_MAJOR", "CUDNN_MINOR", "CUDNN_PATCHLEVEL")])
        trt = header_version(["/usr/include/NvInferVersion.h", "/usr/include/*/NvInferVersion.h"],
                             [("NV_TENSORRT_MAJOR", "NV_TENSORRT_MINOR", "NV_TENSORRT_PATCH"),
                              ("TRT_MAJOR_ENTERPRISE", "TRT_MINOR_ENTERPRISE", "TRT_PATCH_ENTERPRISE")])
        parser = glob.glob("/usr/include/NvOnnxParser.h") + glob.glob("/usr/include/*/NvOnnxParser.h")
        log("CUDA %s, cuDNN %s, TensorRT %s, its ONNX parser %s (the onnxruntime step; JetPack's: sudo apt install "
            "nvidia-jetpack on the Jetson; in its container they are mounted from the Jetson: docker/jetson/"
            "jetson_humble.py mounts)" % (cuda.group(1) if cuda else "NOT found (%s)" % nvcc,
                                 "%s (%s)" % (cudnn[1], cudnn[0]) if cudnn[0] else "NOT found",
                                 "%s (%s)" % (trt[1], trt[0]) if trt[0] else "NOT found",
                                 parser[0] if parser else "NOT found"))
        prereqs = self.ort_prereqs_missing()
        if prereqs and self.ort_missing():
            log("WARNING: the onnxruntime step needs %s: on the Jetson's host sudo apt install nvidia-jetpack (or the "
                "packages named); in its container, then docker/jetson/jetson_humble.py mounts again and a new "
                "container" % ", ".join(prereqs))
        ceres = self.ceres_missing()
        log("Ceres %s in %s: %s" % (self.need("ceres.tag"), self.need("ceres.root"), "installed" if not ceres else
                                     "missing %s (the ceres step)" % ", ".join(ceres)))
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

    # ---------------------------------------------------------------------------------------------------- ceres
    def ceres(self):
        root, src, build = self.expand("ceres.root"), self.expand("ceres.source"), self.expand("ceres.build")
        missing = self.ceres_missing()
        if not missing:
            log("Ceres %s is installed in %s already: nothing to do (delete it to build again)"
                % (self.need("ceres.tag"), root))
            return
        if os.path.isfile(os.path.join(root, CERES_FILES[1])):
            (log if self.dry else fail)("%s holds another Ceres (%s): delete it (and %s), then run ceres again"
                                        % (root, ", ".join(missing), build))
        jobs = self.need("ceres.jobs")
        if not isinstance(jobs, int) or isinstance(jobs, bool) or jobs < 1:
            fail("%s: ceres.jobs %r: a number of jobs, 1 or more" % (self.config, jobs))
        if not os.path.isdir(os.path.join(src, ".git")):
            self.run(["git", "clone", "--depth", "1", "--branch", str(self.need("ceres.tag")),
                      self.need("ceres.repository"), src])
        else:
            log("%s exists: building it as it is (delete it for a fresh clone of %s)" % (src, self.need("ceres.tag")))
        args = [str(a) for a in self.need("ceres.cmake_args")]
        # Without ROS's environment: nothing of ROS's belongs in Ceres
        env = {k: v for k, v in os.environ.items()
               if k not in ("CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH")}
        self.run(["cmake", "-S", src, "-B", build, "-DCMAKE_INSTALL_PREFIX=" + root] + args, env=env)
        self.run(["cmake", "--build", build, "--parallel", str(jobs)], env=env)
        self.run(["cmake", "--install", build], env=env)
        if not self.dry:
            missing = self.ceres_missing()
            if missing:
                fail("Ceres built, but %s: %s" % (root, ", ".join(missing)))
            log("Ceres %s installed in %s; %s and %s can go" % (self.need("ceres.tag"), root, src, build))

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
            (log if self.dry else fail)("onnxruntime.cmake %s is %s: ONNX Runtime needs CMake 3.28 or newer (the "
                                        "jetson_humble image's /opt/cmake; Ubuntu 24.04's apt cmake)"
                                        % (cmake, "missing" if not found else found.group(0)))
        # Before hours of building: every header and library it needs (the first missing one stops it only then)
        prereqs = self.ort_prereqs_missing()
        if prereqs:
            (log if self.dry else fail)("ONNX Runtime's build needs %s: on the Jetson's host sudo apt install "
                                        "nvidia-jetpack (or the packages named); in its container, then "
                                        "docker/jetson/jetson_humble.py mounts again and a new container"
                                        % ", ".join(prereqs))
        if not os.path.isdir(os.path.join(src, ".git")):
            self.run(["git", "clone", "--recursive", "--depth", "1", "--branch", self.need("onnxruntime.tag"),
                      self.need("onnxruntime.repository"), src])
        else:
            log("%s exists: building it as it is (delete it for a fresh clone of %s)" % (src,
                                                                                       self.need("onnxruntime.tag")))
        # This repository's changes to ONNX Runtime (onnxruntime.patches), each once: one that is in already is left
        for patch in self.need("onnxruntime.patches"):
            patch = self.path(patch)
            if not os.path.isfile(patch):
                fail("onnxruntime.patches: no %s" % patch)
            if self.dry and not os.path.isdir(os.path.join(src, ".git")):
                self.run(["git", "-C", src, "apply", "--whitespace=nowarn", patch])
                continue
            check = lambda *flags: subprocess.run(["git", "-C", src, "apply", "--check"] + list(flags) + [patch],
                                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
            if check("--reverse"):
                log("%s: in %s already" % (os.path.basename(patch), src))
            elif check():
                self.run(["git", "-C", src, "apply", "--whitespace=nowarn", patch])
            else:
                fail("%s doesn't apply to %s (another tag than %s, or changed there): delete %s for a fresh clone"
                     % (os.path.basename(patch), src, self.need("onnxruntime.tag"), src))
        args = [str(a) for a in self.need("onnxruntime.build_args")]
        build_dir = os.path.join(src, "build", "Linux", "Release")
        # Without ROS's environment: ONNX Runtime's dependencies are its own (the container's shells have ROS sourced)
        env = {k: v for k, v in os.environ.items()
               if k not in ("CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH",
                            "PYTHONPATH")}
        self.run(["bash", "-c", "cd %s && ./build.sh %s --cmake_path %s --update --build"
                  % (shlex.quote(src), " ".join(shlex.quote(a) for a in args), shlex.quote(cmake))], env=env)
        self.run([cmake, "--install", build_dir, "--prefix", root], env=env)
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
        if self.ceres_missing():
            (log if self.dry else fail)("OpenVINS and let_vins need Ceres %s in %s (%s): the ceres step first"
                                        % (self.need("ceres.tag"), self.need("ceres.root"),
                                           ", ".join(self.ceres_missing())))
        env = dict(os.environ, MAKEFLAGS="-j%d" % jobs)
        cmake_args = list(self.need("colcon.cmake_args")) + [
            "-DONNXRUNTIME_ROOTDIR=" + self.expand("onnxruntime.root"),
            "-DCeres_DIR=" + os.path.join(self.expand("ceres.root"), CERES_CONFIG)]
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
    ap.add_argument("steps", nargs="+", metavar="STEP", help="sources, sync (laptop); check, ceres, onnxruntime, "
                                                             "agent, build (Jetson)")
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
