#!/usr/bin/env python3
"""jetson_humble.py: sets up and checks holybro_vio's ROS 2 Humble container (docker/jetson: Dockerfile, compose.yaml)
on a Jetson Orin with JetPack 7.2.2. The container uses the Jetson's own CUDA, cuDNN and TensorRT, mounted from
JetPack. The repository's README.md, "The Jetson (once)", has the order.

Steps (every setting is in the YAML, jetson_humble.yaml):
  mounts     on the Jetson: finds JetPack's CUDA toolkit and the files of its cuDNN and TensorRT packages, checks they
             load on Ubuntu 22.04 (the glibc and libstdc++ versions they need), and writes compose.override.yaml,
             which mounts them read only at their own paths
  host       on the Jetson: JetPack, the driver's CUDA vs the toolkit's, Docker with the nvidia runtime, Docker's free
             disk, the RealSense udev rules
  smoke      on the Jetson, before the build: the build's base image (Ubuntu 22.04, ROS, a compiler) with those mounts
             (docker run --rm, the repository mounted read only): checks/gpu_check.cu with JetPack's nvcc, and one
             TensorRT engine of the model
  deps       in the container: ROS 2 Humble, Ceres, OpenCV, realsense2_camera and the rest of the image's libraries,
             ROS packages and Python modules
  gpu        in the container: checks/gpu_check.cu built with JetPack's nvcc (a kernel, cuBLAS, cuDNN)
  tensorrt   in the container: JetPack's trtexec builds and times an engine of the model, once per precision
  ros        in the container: `ros2 topic echo`, another process, has to receive what this script publishes
  realsense  in the container: the D435i's driver with holybro_vio's camera settings, the rates of its topics

  ./jetson_humble.py --config jetson_humble.yaml [--dry-run] mounts host smoke                    (on the Jetson)
  ./jetson_humble.py --config jetson_humble.yaml [--dry-run] deps gpu tensorrt ros realsense      (in the container)

Each step ends PASS, WARN (works, read the note) or FAIL, then a summary; the exit status is 1 if a step failed. The
full output of what the steps run goes to the YAML's log_dir. --dry-run writes nothing and starts nothing (no compiler,
trtexec, ROS node, camera driver or container; no pull); the steps still read what they check.
"""
import argparse
import ctypes
import datetime
import importlib
import json
import os
import re
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

import yaml

IN_CONTAINER = os.path.exists("/.dockerenv")

# The YAML's keys each step reads (all required): checked before any step runs
KEYS = {
    "mounts": {"mounts": ["output", "service", "cuda", "packages", "prefixes", "driver_libs", "container_max"]},
    "host": {"host": ["packages", "min_free_gb", "udev_rules"], "mounts": ["output", "cuda"]},
    "smoke": {"smoke": ["dockerfile", "root", "precision", "duration", "timeout"], "mounts": ["output", "service"],
              "gpu": ["nvcc", "source", "arch"], "tensorrt": ["trtexec", "model", "shapes"]},
    "deps": {"deps": ["packages", "ros_packages", "python_modules"]},
    "gpu": {"gpu": ["nvcc", "source", "arch", "binary", "timeout"]},
    "tensorrt": {"tensorrt": ["trtexec", "model", "shapes", "precisions", "duration", "timeout"]},
    "ros": {"ros": ["topic", "timeout", "hold"]},
    "realsense": {"realsense": ["node", "namespace", "parameters", "startup_timeout", "duration", "topics"]},
}


class Fail(Exception):
    """a check failed: the message says which and why"""


def tail(text, lines=15):
    return "\n".join("    " + s for s in text.strip().splitlines()[-lines:])


def query(cmd, timeout=60):
    """runs a command that only reads (also with --dry-run): (exit status, stdout, stderr); exit status None if the
    program isn't there"""
    try:
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=timeout)
    except FileNotFoundError:
        return None, "", ""
    return r.returncode, r.stdout, r.stderr


def packages(patterns):
    """installed packages matching dpkg patterns: {name: version}"""
    _, out, _ = query(["dpkg-query", "-W", "-f", "${db:Status-Abbrev} ${Package} ${Version}\\n"] + list(patterns))
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[0] == "ii":
            found[parts[1]] = parts[2]
    return found


def version_tuple(text):
    return tuple(int(x) for x in text.split("."))


class Context:
    """the settings, --dry-run, the log folder and the current step's warnings"""

    def __init__(self, cfg, base, dry):
        self.cfg, self.base, self.dry = cfg, base, dry
        self.log_dir = self.path(cfg["log_dir"])
        self.warnings = []

    def path(self, p):
        return p if os.path.isabs(p) else os.path.join(self.base, p)

    def warn(self, msg):
        print("  WARN: " + msg)
        self.warnings.append(msg)

    def save(self, log, text):
        os.makedirs(self.log_dir, exist_ok=True)
        with open(os.path.join(self.log_dir, log), "w") as f:
            f.write(text)

    def run(self, cmd, log, timeout, shown=None):
        """runs cmd (a list), printed first (shown instead, if given: the full command is then the log's first line),
        and returns (exit status, stdout + stderr), also written to log_dir/log. --dry-run: prints it only, returns
        (0, "")"""
        full = " ".join(shlex.quote(c) for c in cmd)
        print("  $ " + (shown or full), flush=True)
        if self.dry:
            return 0, ""
        try:
            r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout)
        except FileNotFoundError:
            raise Fail("%s: not found" % cmd[0])
        except subprocess.TimeoutExpired as e:
            out = e.output.decode(errors="replace") if isinstance(e.output, bytes) else (e.output or "")
            self.save(log, out)
            raise Fail("%s: still running after %d s, stopped" % (cmd[0], timeout))
        self.save(log, ("$ %s\n" % full if shown else "") + r.stdout)
        return r.returncode, r.stdout

    def need_container(self, inside):
        if inside and not IN_CONTAINER:
            raise Fail("this step runs in the container (README.md, 'The Jetson (once)'): docker compose run ...")
        if not inside and IN_CONTAINER:
            raise Fail("this step runs on the Jetson itself, not in the container")

    def need_ros(self):
        if os.environ.get("ROS_DISTRO") != "humble":
            raise Fail("ROS 2 Humble isn't sourced here: source /opt/ros/humble/setup.bash")


def gpu_check_result(rc, out):
    """prints gpu_check's lines; Fail unless it passed"""
    lines = [s for s in out.splitlines() if re.match(r"(CUDA|device|kernel|cuBLAS|cuDNN|gpu_check):?", s)]
    print("\n".join("    " + s for s in lines))
    if rc != 0 or "gpu_check: PASS" not in out:
        last = [s for s in lines if s.startswith("gpu_check: FAIL")]
        raise Fail(last[-1][len("gpu_check: "):] if last else "gpu_check didn't run (exit %d):\n%s" % (rc, tail(out)))


def trtexec_summary(prec, out):
    """prints trtexec's version, engine build time and timings"""
    version = re.search(r"TensorRT version: ([\d.]+)", out)
    built = re.search(r"Engine built in ([\d.]+) sec", out)
    gpu = re.search(r"GPU Compute Time: min = ([\d.]+) ms, max = ([\d.]+) ms, mean = ([\d.]+) ms", out)
    qps = re.search(r"Throughput: ([\d.]+) qps", out)
    print("    TensorRT %s, %s: engine built in %s s; GPU time per image mean %s ms (min %s, max %s); %s images/s"
          % (version.group(1) if version else "?", prec, built.group(1) if built else "?",
             gpu.group(3) if gpu else "?", gpu.group(1) if gpu else "?", gpu.group(2) if gpu else "?",
             qps.group(1) if qps else "?"))


def ros_node(name):
    import rclpy
    if not rclpy.ok():
        rclpy.init()
    return rclpy.create_node(name)


def stop(proc, grace=10.0):
    """SIGINT to proc's process group (ros2 run and the node it starts), SIGKILL after grace seconds"""
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


# -------------------------------------------------------------------------------------------------------------- mounts

def elf_needs(path):
    """the symbol versions a 64-bit little-endian ELF file needs from other libraries (GLIBC_2.34, GLIBCXX_3.4.30, ...),
    from its .gnu.version_r section; None if it isn't such a file"""
    try:
        with open(path, "rb") as f:
            head = f.read(64)
            if len(head) < 64 or head[:4] != b"\x7fELF" or head[4] != 2 or head[5] != 1:
                return None
            shoff, = struct.unpack_from("<Q", head, 0x28)
            shentsize, shnum = struct.unpack_from("<HH", head, 0x3A)
            if not shoff or not shnum or shentsize < 64:
                return set()
            f.seek(shoff)
            table = f.read(shentsize * shnum)
            if len(table) < shentsize * shnum:
                return None
            # (name, type, flags, addr, offset, size, link, info, addralign, entsize)
            sections = [struct.unpack_from("<IIQQQQIIQQ", table, i * shentsize) for i in range(shnum)]
            needs = set()
            for s in sections:
                if s[1] != 0x6FFFFFFE or s[6] >= shnum:          # SHT_GNU_verneed, its string table
                    continue
                f.seek(s[4])
                data = f.read(s[5])
                strtab = sections[s[6]]
                f.seek(strtab[4])
                strings = f.read(strtab[5])
                off = 0
                for _ in range(s[7]):                            # sh_info: the number of Verneed entries
                    _, count, _, aux, nxt = struct.unpack_from("<HHIII", data, off)
                    a = off + aux
                    for _ in range(count):
                        _, _, _, name, anext = struct.unpack_from("<IHHII", data, a)
                        needs.add(strings[name:strings.index(b"\0", name)].decode(errors="replace"))
                        if not anext:
                            break
                        a += anext
                    if not nxt:
                        break
                    off += nxt
            return needs
    except (OSError, struct.error, ValueError):
        return None


def step_mounts(ctx):
    m = ctx.cfg["mounts"]
    ctx.need_container(inside=False)
    limits = {k: version_tuple(str(v)) for k, v in m["container_max"].items()}

    # The CUDA toolkit: the whole folder, at its own path and at the link's
    if not os.path.isdir(m["cuda"]):
        raise Fail("no CUDA toolkit at %s (JetPack's cuda-toolkit packages)" % m["cuda"])
    cuda = os.path.realpath(m["cuda"])
    version = "?"
    if os.path.exists(os.path.join(cuda, "version.json")):
        with open(os.path.join(cuda, "version.json")) as f:
            version = json.load(f).get("cuda", {}).get("version", "?")
    print("  CUDA %s: %s%s" % (version, cuda, "" if cuda == m["cuda"] else " (%s)" % m["cuda"]))
    mounts = [(cuda, cuda)] + ([] if cuda == m["cuda"] else [(cuda, m["cuda"])])

    # cuDNN and TensorRT: their packages' files in the prefixes (links mount as the files they point to)
    found = packages(m["packages"])
    if not found:
        raise Fail("none of %s is installed (JetPack's cuDNN and TensorRT)" % ", ".join(m["packages"]))
    files = set()
    for pkg in sorted(found):
        _, out, _ = query(["dpkg", "-L", pkg])
        mine = [p for p in out.splitlines() if any(p.startswith(x) for x in m["prefixes"])
                and os.path.exists(p) and not os.path.isdir(p)]
        files.update(mine)
        print("    %-32s %-28s %3d files" % (pkg, found[pkg], len(mine)))
    # update-alternatives' links (libcudnn.so, cudnn.h, ...) aren't in dpkg -L: the links at the top of the prefixes
    # that end at one of those files
    targets = {os.path.realpath(p) for p in files}
    links = set()
    for prefix in m["prefixes"]:
        if os.path.isdir(prefix):
            links.update(e.path for e in os.scandir(prefix)
                         if e.is_symlink() and e.path not in files and os.path.realpath(e.path) in targets)
    if links:
        print("    %d links to them (update-alternatives): %s" % (len(links), ", ".join(sorted(links))))
    files.update(links)
    mounts += [(p, p) for p in sorted(files)]

    # What loads them: every ELF file mounted, and the driver's libraries the NVIDIA runtime brings in
    scan = set(files)
    for root, _, names in os.walk(cuda):
        scan.update(os.path.join(root, n) for n in names if not os.path.islink(os.path.join(root, n)))
    _, ldcache, _ = query(["ldconfig", "-p"])
    for lib in m["driver_libs"]:
        paths = [s.split("=> ", 1)[1].strip() for s in ldcache.splitlines()
                 if s.strip().startswith(lib + " ") and "=> " in s]
        if not paths:
            ctx.warn("%s isn't in the loader's cache: not checked" % lib)
        scan.update(paths)
    highest, too_new, elves = {}, [], 0
    for path in sorted(scan):
        needs = elf_needs(path)
        if needs is None:
            continue
        elves += 1
        for need in needs:
            name, _, ver = need.partition("_")
            if name not in limits or not re.fullmatch(r"[\d.]+", ver):
                continue
            v = version_tuple(ver)
            if v > highest.get(name, ((), ""))[0]:
                highest[name] = (v, path)
            if v > limits[name]:
                too_new.append("%s needs %s" % (path, need))
    print("  %d ELF files checked; the newest versions they need (Ubuntu 22.04 has):" % elves)
    for name in limits:
        if name in highest:
            v, path = highest[name]
            print("    %s_%s (%s)  %s" % (name, ".".join(map(str, v)), ".".join(map(str, limits[name])), path))
    if too_new:
        print("\n".join("    " + s for s in too_new[:20]))
        raise Fail("%d files need a newer glibc or libstdc++ than Ubuntu 22.04's: JetPack's own libraries won't load "
                   "in a Humble container" % len(too_new))

    # The override compose reads with compose.yaml
    output = ctx.path(m["output"])
    body = yaml.safe_dump({"services": {m["service"]: {"volumes": ["%s:%s:ro" % sd for sd in mounts]}}},
                          sort_keys=False, default_flow_style=False)
    text = ("# Written by jetson_humble.py mounts on %s, %s: JetPack's CUDA %s, cuDNN and TensorRT, read only, at\n"
            "# their own paths (docker compose reads this file with compose.yaml). Don't edit: run mounts again after\n"
            "# a JetPack update.\n" % (socket.gethostname(), datetime.date.today().isoformat(), version)) + body
    if ctx.dry:
        print("  would write %s: %d mounts" % (output, len(mounts)))
        return
    with open(output, "w") as f:
        f.write(text)
    print("  wrote %s: %d mounts" % (output, len(mounts)))


# ---------------------------------------------------------------------------------------------------------------- host

def driver_cuda():
    """the CUDA version the GPU driver supports, (major, minor), or None without a driver"""
    try:
        lib = ctypes.CDLL("libcuda.so.1")
    except OSError:
        return None
    v = ctypes.c_int(0)
    if lib.cuDriverGetVersion(ctypes.byref(v)) != 0:
        return None
    return v.value // 1000, (v.value % 1000) // 10


def step_host(ctx):
    c, m = ctx.cfg["host"], ctx.cfg["mounts"]
    ctx.need_container(inside=False)

    # The Jetson
    try:
        with open("/etc/nv_tegra_release") as f:
            print("  L4T: " + f.readline().strip().lstrip("# "))
    except OSError:
        ctx.warn("no /etc/nv_tegra_release: not a Jetson?")
    with open("/etc/os-release") as f:
        pretty = [s.split("=", 1)[1].strip().strip('"') for s in f if s.startswith("PRETTY_NAME=")]
    print("  OS: " + (pretty[0] if pretty else "?"))
    for name, version in sorted(packages(c["packages"]).items()):
        print("    %-32s %s" % (name, version))

    # The driver's CUDA vs JetPack's toolkit (the container's, once mounted)
    have = driver_cuda()
    if have is None:
        raise Fail("no GPU driver here (libcuda.so.1 doesn't load or answer)")
    toolkit = os.path.join(os.path.realpath(m["cuda"]), "version.json")
    if not os.path.exists(toolkit):
        raise Fail("no CUDA toolkit at %s (JetPack's cuda-toolkit packages)" % m["cuda"])
    with open(toolkit) as f:
        tk = json.load(f).get("cuda", {}).get("version", "0.0")
    want = version_tuple(tk)[:2]
    print("  driver's CUDA %d.%d, toolkit's %s" % (have + (tk,)))
    if have[0] != want[0] or have < want:
        raise Fail("the toolkit's CUDA %s is newer than the driver's %d.%d" % ((tk,) + have))
    rc, out, _ = query(["nvidia-smi"])
    for s in out.splitlines() if rc == 0 else []:
        if "CUDA Version" in s:
            print("    " + s.strip(" |"))

    # Docker: the nvidia runtime, compose, the free disk where the images go
    rc, out, err = query(["docker", "info", "--format", "{{json .}}"])
    if rc != 0:
        raise Fail("docker info failed: is Docker installed and running, are you in the docker group (sudo usermod "
                   "-aG docker $USER, then log in again)?\n%s" % tail(err, 5))
    info = json.loads(out)
    runtimes = sorted((info.get("Runtimes") or {}).keys())
    print("  Docker %s, runtimes %s" % (info.get("ServerVersion", "?"), ", ".join(runtimes)))
    if "nvidia" not in runtimes:
        raise Fail("Docker has no nvidia runtime: README.md, 'The Jetson (once)'")
    root = info.get("DockerRootDir", "/var/lib/docker")
    free = shutil.disk_usage(root).free / 1e9
    print("  free disk at %s: %.0f GB (needs %d)" % (root, free, c["min_free_gb"]))
    if free < c["min_free_gb"]:
        raise Fail("%.0f GB free at %s, the build needs about %d" % (free, root, c["min_free_gb"]))
    rc, out, _ = query(["docker", "compose", "version"])
    if rc != 0:
        raise Fail("no docker compose: sudo apt install docker-compose-v2 (or Docker's docker-compose-plugin)")
    print("  " + out.strip())

    # The camera's udev rules; the mounts file
    if not any(os.path.exists(p) for p in c["udev_rules"]):
        ctx.warn("no RealSense udev rules (%s): the D435i opens only as root; README.md, 'The Jetson (once)'"
                 % ", ".join(c["udev_rules"]))
    if not os.path.exists(ctx.path(m["output"])):
        ctx.warn("no %s yet: the container would have no CUDA; run the mounts step" % m["output"])


# --------------------------------------------------------------------------------------------------------------- smoke

def step_smoke(ctx):
    s, m, g, t = ctx.cfg["smoke"], ctx.cfg["mounts"], ctx.cfg["gpu"], ctx.cfg["tensorrt"]
    ctx.need_container(inside=False)
    override = ctx.path(m["output"])
    if not os.path.exists(override):
        raise Fail("no %s: run the mounts step first" % m["output"])
    with open(override) as f:
        volumes = yaml.safe_load(f)["services"][m["service"]]["volumes"]
    with open(ctx.path(s["dockerfile"])) as f:
        bases = [line.split()[1] for line in f if line.upper().startswith("FROM ")]
    if not bases:
        raise Fail("%s has no FROM line" % s["dockerfile"])
    image = bases[0]

    root = os.path.realpath(ctx.path(s["root"]))   # mounted at /w: the repository (the model is the package's)

    def inside(p):                    # a path under smoke.root, as /w sees it
        rel = os.path.relpath(os.path.realpath(ctx.path(p)), root)
        if rel.startswith(".."):
            raise Fail("%s is outside smoke.root %s: the smoke container only sees that folder" % (p, s["root"]))
        return "/w/" + rel

    # The image the build starts from, with the mounts the container gets and the environment the Dockerfile sets
    docker = ["docker", "run", "--rm", "--runtime", "nvidia", "--user", "%d:%d" % (os.getuid(), os.getgid()),
              "--group-add", "video", "-e", "NVIDIA_VISIBLE_DEVICES=all",
              "-e", "NVIDIA_DRIVER_CAPABILITIES=compute,utility", "-e", "LD_LIBRARY_PATH=/usr/local/cuda/lib64",
              "-e", "HOME=/tmp", "-v", root + ":/w:ro"]
    for v in volumes:
        docker += ["-v", v]
    short = " ".join(shlex.quote(c) for c in docker[:docker.index("-v") + 2]) + \
        " <%d mounts of %s> %s " % (len(volumes), m["output"], image)
    print("  %s (the build's base) with %d mounts from %s" % (image, len(volumes), m["output"]))
    rc, out = ctx.run(["docker", "pull", image], "smoke_pull.log", s["timeout"])
    if rc != 0:
        raise Fail("docker pull %s failed:\n%s" % (image, tail(out, 5)))

    script = "%s -O2 -arch=%s -o /tmp/gpu_check %s -lcublas -lcudnn && /tmp/gpu_check" % (
        g["nvcc"], g["arch"], inside(g["source"]))
    rc, out = ctx.run(docker + [image, "bash", "-c", script], "smoke_gpu_check.log", s["timeout"],
                      shown=short + "bash -c " + shlex.quote(script))
    if not ctx.dry:
        gpu_check_result(rc, out)

    if not os.path.exists(t["trtexec"]):
        raise Fail("no %s on the Jetson: where is it (dpkg -L libnvinfer-bin)? Set tensorrt.trtexec, and its folder "
                   "in mounts.prefixes, then the mounts step again" % t["trtexec"])
    cmd = [t["trtexec"], "--onnx=" + inside(t["model"]), "--shapes=" + t["shapes"], "--duration=%d" % s["duration"]]
    if s["precision"] == "fp16":
        cmd.append("--fp16")
    rc, out = ctx.run(docker + [image] + cmd, "smoke_tensorrt.log", s["timeout"],
                      shown=short + " ".join(shlex.quote(c) for c in cmd))
    if ctx.dry:
        return
    if rc != 0 or "&&&& PASSED" not in out:
        raise Fail("trtexec failed (exit %d), %s/smoke_tensorrt.log:\n%s" % (rc, ctx.log_dir, tail(out)))
    trtexec_summary(s["precision"], out)


# ------------------------------------------------------------------------------------------------------- container

def step_deps(ctx):
    d = ctx.cfg["deps"]
    ctx.need_container(inside=True)
    ctx.need_ros()
    found = packages(d["packages"])
    for name in d["packages"]:
        print("    %-32s %s" % (name, found.get(name, "MISSING")))
    missing = [p for p in d["packages"] if p not in found]
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    for name in d["ros_packages"]:
        try:
            print("    %-32s %s" % (name, get_package_prefix(name)))
        except PackageNotFoundError:
            print("    %-32s MISSING" % name)
            missing.append(name)
    broken = []
    for module in d["python_modules"]:
        try:
            mod = importlib.import_module(module)
            version = getattr(mod, "__version__", "")
            print("    import %-25s OK %s" % (module, version))
        except Exception as e:  # noqa: BLE001 (any import error is the finding)
            print("    import %-25s FAILED: %s" % (module, e))
            broken.append(module)
    if missing or broken:
        raise Fail("missing: %s" % ", ".join(missing + ["python " + b for b in broken]))


def step_gpu(ctx):
    g = ctx.cfg["gpu"]
    ctx.need_container(inside=True)
    if not os.path.exists(g["nvcc"]):
        raise Fail("no %s: JetPack's CUDA isn't mounted. On the Jetson: the mounts step, then start the container "
                   "again" % g["nvcc"])
    rc, out = ctx.run([g["nvcc"], "-O2", "-arch=" + g["arch"], "-o", g["binary"], ctx.path(g["source"]), "-lcublas",
                       "-lcudnn"], "gpu_nvcc.log", g["timeout"])
    if rc != 0:
        raise Fail("nvcc failed, %s/gpu_nvcc.log:\n%s" % (ctx.log_dir, tail(out)))
    rc, out = ctx.run([g["binary"]], "gpu_check.log", g["timeout"])
    if not ctx.dry:
        gpu_check_result(rc, out)


def step_tensorrt(ctx):
    t = ctx.cfg["tensorrt"]
    ctx.need_container(inside=True)
    if not os.path.exists(t["trtexec"]):
        raise Fail("no %s: JetPack's TensorRT isn't mounted (the mounts step on the Jetson, then start the container "
                   "again), or it's elsewhere on the Jetson (dpkg -L libnvinfer-bin)" % t["trtexec"])
    model = ctx.path(t["model"])
    if not os.path.isfile(model):
        raise Fail("no model at %s" % model)
    for prec in t["precisions"]:
        if prec not in ("fp32", "fp16"):
            raise Fail("tensorrt.precisions: fp32 or fp16, not %r" % prec)
        cmd = [t["trtexec"], "--onnx=" + model, "--shapes=" + t["shapes"], "--duration=%d" % t["duration"]]
        if prec == "fp16":
            cmd.append("--fp16")
        log = "tensorrt_%s.log" % prec
        rc, out = ctx.run(cmd, log, t["timeout"])
        if ctx.dry:
            continue
        if rc != 0 or "&&&& PASSED" not in out:
            raise Fail("trtexec %s failed (exit %d), %s/%s:\n%s" % (prec, rc, ctx.log_dir, log, tail(out)))
        trtexec_summary(prec, out)


def step_ros(ctx):
    r = ctx.cfg["ros"]
    ctx.need_container(inside=True)
    ctx.need_ros()
    print("  ROS_DISTRO %s, RMW %s, ROS_DOMAIN_ID %s, ROS_LOCALHOST_ONLY %s" % (
        os.environ.get("ROS_DISTRO", "-"), os.environ.get("RMW_IMPLEMENTATION", "default (rmw_fastrtps_cpp)"),
        os.environ.get("ROS_DOMAIN_ID", "unset (0)"), os.environ.get("ROS_LOCALHOST_ONLY", "unset")))
    cmd = ["ros2", "topic", "echo", "--once", r["topic"], "std_msgs/msg/String"]
    print("  $ " + " ".join(cmd) + "    (while this script publishes on %s every 0.5 s)" % r["topic"], flush=True)
    if ctx.dry:
        return
    from std_msgs.msg import String
    echo = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    node = ros_node("jetson_humble_check")
    pub = node.create_publisher(String, r["topic"], 10)
    n, t0 = 0, time.monotonic()
    try:
        while echo.poll() is None and time.monotonic() - t0 < r["timeout"]:
            pub.publish(String(data="jetson_humble %d" % n))
            n += 1
            time.sleep(0.5)
        if echo.poll() is None:
            raise Fail("ros2 topic echo received nothing in %d s" % r["timeout"])
        out = echo.stdout.read()
        ctx.save("ros_echo.log", out)
        if "jetson_humble" not in out:
            raise Fail("ros2 topic echo ended without the message (exit %d):\n%s" % (echo.returncode, tail(out)))
        print("  received by the other process after %.1f s (%d published)" % (time.monotonic() - t0, n))
        if r["hold"] > 0:
            print("  publishing %d s more: on the laptop (domain %s), ros2 topic echo %s"
                  % (r["hold"], os.environ.get("ROS_DOMAIN_ID", "0"), r["topic"]), flush=True)
            end = time.monotonic() + r["hold"]
            while time.monotonic() < end:
                pub.publish(String(data="jetson_humble %d" % n))
                n += 1
                time.sleep(0.5)
    finally:
        stop(echo, grace=3.0)
        node.destroy_node()


def step_realsense(ctx):
    c = ctx.cfg["realsense"]
    ctx.need_container(inside=True)
    ctx.need_ros()
    params = os.path.join(tempfile.gettempdir(), "jetson_humble_realsense_params.yaml")
    cmd = ["ros2", "run", "realsense2_camera", "realsense2_camera_node", "--ros-args", "-r", "__node:=" + c["node"],
           "-r", "__ns:=" + c["namespace"], "--params-file", params]
    print("  $ " + " ".join(cmd) + "    (%s: the YAML's realsense.parameters)" % params, flush=True)
    print("  topics: " + ", ".join(c["topics"]))
    if ctx.dry:
        return
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    with open(params, "w") as f:
        yaml.safe_dump({"/**": {"ros__parameters": c["parameters"]}}, f)
    os.makedirs(ctx.log_dir, exist_ok=True)
    log_path = os.path.join(ctx.log_dir, "realsense_driver.log")
    log = open(log_path, "w")
    driver = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = ros_node("jetson_humble_realsense_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    arrivals = {t: [] for t in c["topics"]}
    # best effort takes both the images' reliable QoS and the IMU's sensor-data QoS
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50)
    for topic, spec in c["topics"].items():
        node.create_subscription(get_message(spec["type"]), topic,
                                 lambda _msg, topic=topic: arrivals[topic].append(time.monotonic()), qos)

    def driver_log():
        log.flush()
        with open(log_path) as f:
            return tail(f.read())

    try:
        t0 = time.monotonic()
        while not all(arrivals.values()):
            if driver.poll() is not None:
                raise Fail("the driver exited (%d), %s:\n%s" % (driver.returncode, log_path, driver_log()))
            if time.monotonic() - t0 > c["startup_timeout"]:
                missing = [t for t, a in arrivals.items() if not a]
                raise Fail("nothing on %s in %d s, %s:\n%s"
                           % (", ".join(missing), c["startup_timeout"], log_path, driver_log()))
            executor.spin_once(timeout_sec=0.1)
        print("  every topic up after %.1f s; counting %d s" % (time.monotonic() - t0, c["duration"]), flush=True)
        for topic in arrivals:
            arrivals[topic] = []
        start = time.monotonic()
        while time.monotonic() - start < c["duration"]:
            if driver.poll() is not None:
                raise Fail("the driver exited during the count (%d), %s:\n%s"
                           % (driver.returncode, log_path, driver_log()))
            executor.spin_once(timeout_sec=0.05)
        span = time.monotonic() - start
        slow = []
        for topic, spec in c["topics"].items():
            a = arrivals[topic]
            hz = len(a) / span
            gap = max((b - x for x, b in zip(a, a[1:])), default=float("nan")) * 1000.0
            print("    %s: %.1f Hz (passes from %.1f), largest gap %.0f ms" % (topic, hz, spec["min_hz"], gap))
            if hz < spec["min_hz"]:
                slow.append(topic)
        if slow:
            raise Fail("too slow: " + ", ".join(slow))
    finally:
        executor.shutdown()
        node.destroy_node()
        stop(driver)
        log.close()


# ------------------------------------------------------------------------------------------------------------- main

STEPS = {"mounts": step_mounts, "host": step_host, "smoke": step_smoke, "deps": step_deps, "gpu": step_gpu,
         "tensorrt": step_tensorrt, "ros": step_ros, "realsense": step_realsense}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="\n".join(__doc__.split("\n")[3:]))
    ap.add_argument("--config", required=True, help="the settings (jetson_humble.yaml)")
    ap.add_argument("--dry-run", action="store_true", help="write nothing, start nothing; only read and print")
    ap.add_argument("steps", nargs="+", choices=list(STEPS), help="what to do, in this order")
    a = ap.parse_args()

    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    missing = [] if "log_dir" in cfg else ["log_dir"]
    for step in a.steps:
        for section, keys in KEYS[step].items():
            missing += ["%s.%s" % (section, k) for k in keys if k not in (cfg.get(section) or {})]
    if missing:
        sys.exit("jetson_humble.py: %s lacks %s" % (a.config, ", ".join(sorted(set(missing)))))

    ctx = Context(cfg, os.path.dirname(os.path.abspath(a.config)), a.dry_run)
    results = []
    for step in a.steps:
        print("\n== %s ==" % step, flush=True)
        ctx.warnings = []
        try:
            STEPS[step](ctx)
            verdict = "WARN" if ctx.warnings else ("-" if a.dry_run else "PASS")
            results.append((step, verdict, "; ".join(ctx.warnings)))
        except Fail as e:
            print("  FAIL: %s" % e)
            results.append((step, "FAIL", str(e).split("\n")[0]))
    if "rclpy" in sys.modules and sys.modules["rclpy"].ok():
        sys.modules["rclpy"].shutdown()

    print("\n== summary%s ==" % (" (dry run: nothing written or started)" if a.dry_run else ""))
    for step, verdict, note in results:
        print("  %-10s %s  %s" % (step, verdict, note))
    if os.path.isdir(ctx.log_dir):
        print("  logs: %s" % ctx.log_dir)
    sys.exit(1 if any(v == "FAIL" for _, v, _ in results) else 0)


if __name__ == "__main__":
    main()
