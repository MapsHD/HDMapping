"""Relocate and sign the Mach-O files in the macOS directory bundle."""

from __future__ import annotations

import ctypes
import os
import re
import shutil
import stat
import subprocess
import sys
from collections import defaultdict
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory


in_shared_cache = ctypes.CDLL(None)._dyld_shared_cache_contains_path
in_shared_cache.argtypes = [ctypes.c_char_p]
in_shared_cache.restype = ctypes.c_bool


def is_system_library(path: str) -> bool:
    return path.startswith(("/usr/lib/", "/System/Library/")) or (
        path.startswith("/") and in_shared_cache(os.fsencode(path))
    )


@lru_cache(maxsize=None)
def architectures(path):
    return subprocess.check_output(["lipo", "-archs", path], text=True).split()


@lru_cache(maxsize=None)
def is_macos_dylib(path, arch):
    info = subprocess.run(
        ["otool", "-arch", arch, "-hlv", path], capture_output=True, text=True
    )
    if info.returncode or not re.search(r"^MH_.*\bDYLIB\b", info.stdout, re.MULTILINE):
        return False
    if re.search(
        r"^\s*(?:platform\s+(?:MACOS|1)|cmd LC_VERSION_MIN_MACOSX)$",
        info.stdout,
        re.MULTILINE,
    ):
        return True
    # Older Intel macOS libraries can predate the deployment target load commands.
    return arch in ("i386", "x86_64", "x86_64h") and not re.search(
        r"\bcmd LC_(?:BUILD_VERSION|VERSION_MIN_)", info.stdout
    )


@lru_cache(maxsize=None)
def load_commands(path, arch):
    output = subprocess.check_output(["otool", "-arch", arch, "-l", path], text=True)
    return re.findall(
        r"^\s*cmd (LC_(?:(?:LOAD(?:_WEAK|_UPWARD)?|REEXPORT|LAZY_LOAD)_DYLIB|RPATH))\n"
        r"\s*cmdsize \d+\n\s*(?:name|path) (.+) \(offset \d+\)$",
        output,
        re.MULTILINE,
    )


def expand(path: str, source: Path, executable_dir: Path) -> Path:
    head, _, tail = path.partition("/")
    if head == "@loader_path":
        return source.parent / tail
    if head == "@executable_path":
        return executable_dir / tail
    return Path(path)


def resolve_dependency(candidates, arch):
    for candidate in candidates:
        actual = candidate.resolve()
        if in_shared_cache(os.fsencode(actual)):
            return actual
        if actual.is_file() and is_macos_dylib(actual, arch):
            return candidate
    return None


def relocate(path, install_id, changes):
    path.chmod(path.stat().st_mode | stat.S_IWUSR)
    options = ["-id", install_id] if install_id else []
    for old, new in changes.items():
        if old != new:
            options.extend(["-change", old, new])
    if options:
        subprocess.run(["install_name_tool", *options, path], check=True)


def bundle(bin_dir: Path, output: Path) -> None:
    lib = output / "lib"
    sources = {}
    slices = defaultdict(set)
    changes = defaultdict(dict)
    visited = set()
    missing_weak = set()

    def prefix(target):
        return "@loader_path" if target.parent == lib else "@executable_path/../lib"

    def register(path, source):
        previous = sources.setdefault(path, source)
        if previous != source and not previous.samefile(source):
            sys.exit(f"Conflicting sources for {path.name}: {previous} and {source}")

    def visit(
        source: Path,
        target: Path,
        arch: str,
        inherited: tuple[Path, ...],
        executable_dir: Path,
    ) -> None:
        commands = load_commands(source, arch)
        # Repeated runpaths add no candidates and must not grow indefinitely in cycles.
        own = (
            expand(name, source, executable_dir).resolve()
            for cmd, name in commands
            if cmd == "LC_RPATH"
        )
        rpaths = tuple(dict.fromkeys((*own, *inherited)))
        key = (source, target, arch, rpaths, executable_dir)
        if key in visited:
            return
        visited.add(key)
        slices[target].add(arch)
        for cmd, name in commands:
            if cmd == "LC_RPATH" or is_system_library(name):
                continue
            if name.startswith("@rpath/"):
                candidates = (rpath / name[len("@rpath/") :] for rpath in rpaths)
            else:
                candidates = [expand(name, source, executable_dir)]
            path = resolve_dependency(candidates, arch)
            if path is None:
                if cmd != "LC_LOAD_WEAK_DYLIB":
                    sys.exit(f"Cannot resolve {name} ({arch}) required by {source}")
                missing_weak.add((target, arch, name))
                continue
            actual = path.resolve()
            if is_system_library(str(actual)):
                replacement = str(actual)
            else:
                while path.is_symlink():
                    register(lib / path.name, actual)
                    path = path.parent / os.readlink(path)
                register(lib / actual.name, actual)
                replacement = f"{prefix(target)}/{Path(name).name}"
                visit(actual, lib / actual.name, arch, rpaths, executable_dir)
            if changes[target, arch].setdefault(name, replacement) != replacement:
                sys.exit(f"Conflicting resolution of {name} ({arch}) in {target}")

    for binary in sorted((output / "bin").iterdir()):
        source = (bin_dir / binary.name).resolve()
        register(binary, source)
        for arch in architectures(source):
            visit(source, binary, arch, (), source.parent)

    # Keep an absent weak import from binding to another tool's unrelated library.
    absent = set()
    for target, arch, name in missing_weak:
        dependency = lib / Path(name).name
        source = sources.get(dependency)
        replacement = f"{prefix(target)}/{dependency.name}"
        if name in changes[target, arch]:
            sys.exit(f"Conflicting resolution of {name} ({arch}) in {target}")
        if source is not None and arch in slices[lib / source.name]:
            replacement = f"{prefix(target)}/.missing-weak/{dependency.name}"
        changes[target, arch][name] = replacement
        absent.add((target, arch, replacement))

    for target, source in sources.items():
        library = target.parent == lib
        if library and os.path.lexists(target):
            sys.exit(f"Conflicting destination names for {target}")
        if library and target.name != source.name:
            target.symlink_to(source.name)
            continue
        needed = sorted(slices[target])
        install_id = f"@loader_path/{target.name}" if library else None
        if len(architectures(source)) == 1:
            if library:
                shutil.copy2(source, target)
            relocate(target, install_id, changes[target, needed[0]])
        elif len(needed) == 1:
            arch = needed[0]
            subprocess.run(
                ["lipo", source, "-thin", arch, "-output", target], check=True
            )
            relocate(target, install_id, changes[target, arch])
        else:
            # install_name_tool applies each change to all slices of a universal binary.
            with TemporaryDirectory() as tmp:
                parts = []
                for arch in needed:
                    part = Path(tmp) / arch
                    subprocess.run(
                        ["lipo", source, "-thin", arch, "-output", part], check=True
                    )
                    relocate(part, install_id, changes[target, arch])
                    parts.append(part)
                subprocess.run(
                    ["lipo", "-create", *parts, "-output", target], check=True
                )

    for target in sources:
        if target.is_symlink():
            continue
        for arch in architectures(target):
            for cmd, name in load_commands(target, arch):
                if cmd == "LC_RPATH" or is_system_library(name):
                    continue
                if cmd == "LC_LOAD_WEAK_DYLIB" and (target, arch, name) in absent:
                    continue
                dependency = lib / Path(name).name
                if name != f"{prefix(target)}/{dependency.name}":
                    sys.exit(f"Dependency {name} of {target} is outside the bundle")
                if not dependency.is_file() or not is_macos_dylib(
                    dependency.resolve(), arch
                ):
                    sys.exit(f"Missing {arch} dependency {name} of {target}")
        subprocess.run(["codesign", "--force", "--sign", "-", target], check=True)
        subprocess.run(["codesign", "--verify", "--strict", target], check=True)


if __name__ == "__main__":
    bundle(Path(sys.argv[1]).absolute(), Path(sys.argv[2]).absolute())
