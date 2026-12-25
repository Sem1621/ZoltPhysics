#!/usr/bin/env python3
"""Package check (`zig build package-check`): can another project use this repository as a Zig package?

A package holds only the files that `.paths` of build.zig.zon lists. A file that build.zig imports but `.paths` leaves
out exists in every checkout, so no other build step notices that it is missing: until this check existed, every project
that depended on Zolt failed to build. `zig build package-check` runs

    python3 tools/check_package.py <zig> <ZoltHelloWorld binary>

It copies the tracked files of the working tree to a temporary folder (what a user gets from git), makes a small project
next to them, adds the copy to it with `zig fetch --save` (which drops the files that `.paths` does not list), and builds
ZoltHelloWorld/HelloWorld.zig there against `b.dependency("ZoltPhysics", ...).module("zolt")`. The program must print the
same bytes as the ZoltHelloWorld of this repository. A new file must be added to git before the check sees it.
"""
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

# The fingerprint belongs to the name (Zig checks its upper half)
BUILD_ZIG_ZON = """.{
    .name = .zolt_package_check,
    .version = "0.0.0",
    .fingerprint = 0xccb389ccab129c92,
    .minimum_zig_version = "0.17.1",
    .paths = .{""},
}
"""

BUILD_ZIG = """const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const zolt = b.dependency("ZoltPhysics", .{ .target = target, .optimize = optimize });
    b.installArtifact(b.addExecutable(.{
        .name = "app",
        .root_module = b.createModule(.{
            .root_source_file = b.path("main.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "zolt", .module = zolt.module("zolt") }},
        }),
        .use_llvm = true, // Like build.zig: the self-hosted backend of Zig 0.16 miscompiles some vector operations
    }));
}
"""


def fail(message):
    sys.exit("package-check: " + message)


def run(args, cwd):
    result = subprocess.run(args, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    if result.returncode != 0:
        fail("`%s` failed in a project that uses Zolt as a package:\n%s" % (" ".join(args[1:]), result.stdout))


def main():
    if len(sys.argv) != 3:
        fail("usage: check_package.py <zig> <ZoltHelloWorld binary>")
    zig, hello_world = sys.argv[1], os.path.abspath(sys.argv[2])
    if os.path.dirname(zig):
        zig = os.path.abspath(zig)

    with tempfile.TemporaryDirectory(prefix="zolt-package-check-") as tmp:
        # The tracked files, with the changes of the working tree
        repository = os.path.join(tmp, "repository")
        files = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, stdout=subprocess.PIPE, check=True).stdout
        for name in os.fsdecode(files).split("\0"):
            source = os.path.join(ROOT, name)
            if name and os.path.isfile(source):
                target = os.path.join(repository, name)
                os.makedirs(os.path.dirname(target), exist_ok=True)
                shutil.copyfile(source, target)

        app = os.path.join(tmp, "app")
        os.mkdir(app)
        with open(os.path.join(app, "build.zig.zon"), "w") as f:
            f.write(BUILD_ZIG_ZON)
        with open(os.path.join(app, "build.zig"), "w") as f:
            f.write(BUILD_ZIG)
        shutil.copyfile(os.path.join(ROOT, "ZoltHelloWorld", "HelloWorld.zig"), os.path.join(app, "main.zig"))

        run([zig, "fetch", "--save", repository], app)
        run([zig, "build"], app)

        program = os.path.join(app, "zig-out", "bin", "app" + (".exe" if os.name == "nt" else ""))
        actual = subprocess.run([program], stdout=subprocess.PIPE, check=True).stdout
        expected = subprocess.run([hello_world], stdout=subprocess.PIPE, check=True).stdout
        if not expected or actual != expected:
            fail("HelloWorld prints other bytes with the package (%d) than in this repository (%d)" % (len(actual), len(expected)))
    print("package-check: a project that uses Zolt as a package builds, HelloWorld prints the same %d bytes" % len(expected))


if __name__ == "__main__":
    main()
