#!/usr/bin/env python3
"""Stop a kernel build that compiles but cannot boot.

  check-build.py config OUT_CONFIG SEED_CONFIG   run after olddefconfig
  check-build.py image IMAGE                     run after the build

"config" fails if the toolchain was not detected as clang r416183b1 with lld,
and lists every other symbol that differs from the seed.

"image" fails if the kernel was compiled for Android user space. That happens
with CROSS_COMPILE=aarch64-linux-android-, because the Makefile passes the
prefix to clang as --target. The stack canary is then read from the user thread
register instead of __stack_chk_guard:

    mrs x8, TPIDR_EL0
    ldr x8, [x8, #0x28]

A good build has none of these pairs, a bad one has about 12000.
"""
import os
import re
import struct
import sys

REQUIRED = {
    "CONFIG_CC_IS_CLANG": "y",
    "CONFIG_CLANG_VERSION": "120007",
    "CONFIG_LD_IS_LLD": "y",
    "CONFIG_RELR": "y",
}
MAX_CANARY_PAIRS = 100
IN_CI = os.environ.get("GITHUB_ACTIONS") == "true"


def report(level, text):
    print(f"::{level}::{text}" if IN_CI else f"{level.upper()}: {text}")


def load_config(path):
    symbols = {}
    with open(path) as f:
        for line in f:
            m = re.match(r"(CONFIG_\w+)=(.*)", line)
            if m:
                symbols[m[1]] = m[2]
                continue
            m = re.match(r"# (CONFIG_\w+) is not set", line)
            if m:
                symbols[m[1]] = "n"
    return symbols


def check_config(out_path, seed_path):
    out, seed = load_config(out_path), load_config(seed_path)
    bad = 0
    for name, want in REQUIRED.items():
        have = out.get(name, "n")
        if have != want:
            bad += 1
            report("error", f"{name} is {have}, expected {want}: wrong toolchain or make flags")
    drift = [n for n in sorted(set(out) | set(seed)) if out.get(n, "n") != seed.get(n, "n")]
    for name in drift:
        print(f"  {name}: seed {seed.get(name, 'n')} -> build {out.get(name, 'n')}")
    if drift:
        report("warning", f"{len(drift)} config symbols differ from the seed, see the log")
    else:
        print("config is identical to the seed")
    return 1 if bad else 0


def check_image(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[56:60] != b"ARM\x64":
        report("error", f"{path} is not an uncompressed arm64 kernel Image")
        return 1
    words = struct.unpack(f"<{len(data) // 4}I", data[: len(data) // 4 * 4])
    pairs = 0
    for i, word in enumerate(words):
        if (word & 0xFFFFFFE0) != 0xD53BD040:  # mrs Xt, TPIDR_EL0
            continue
        reg = word & 31
        for later in words[i + 1 : i + 12]:  # ldr Xm, [Xt, #0x28]
            if (later & 0xFFFFFC00) == 0xF9401400 and (later >> 5) & 31 == reg:
                pairs += 1
                break
    print(f"{path}: {len(data)} bytes, {pairs} canary reads from the user thread register")
    if pairs > MAX_CANARY_PAIRS:
        report("error", "kernel was compiled for Android user space and cannot boot, use ci/kmake.sh")
        return 1
    return 0


def main():
    args = sys.argv[1:]
    if len(args) == 3 and args[0] == "config":
        return check_config(args[1], args[2])
    if len(args) == 2 and args[0] == "image":
        return check_image(args[1])
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
