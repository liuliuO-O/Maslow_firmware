"""Locate a C++ compiler for the extracted production-code host tests."""
import os
from pathlib import Path
import shutil


def compiler_command():
    compiler = os.environ.get("CXX") or shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        raise RuntimeError("Set CXX to a host C++ compiler (Zig, GCC or Clang)")
    command = [compiler]
    if Path(compiler).name.lower() in ("zig", "zig.exe"):
        command.append("c++")
    return command


def executable(directory):
    return Path(directory) / ("test.exe" if os.name == "nt" else "test")
