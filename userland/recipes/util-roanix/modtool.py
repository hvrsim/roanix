#!/usr/bin/python3
"""List, load, and unload Roanix kernel driver modules."""

import argparse
import ctypes
import os
import sys


LIST = 0
LOAD = 1
UNLOAD = 2
DRIVER_DIRECTORY = "/usr/lib/roanix/drivers"


def module_control():
    """Bind the Roanix libc wrapper and report its errno on failure."""
    libc = ctypes.CDLL("libc.so", use_errno=True)
    modctl = libc.roanix_modctl
    modctl.argtypes = (ctypes.c_int, ctypes.c_size_t, ctypes.c_size_t)
    modctl.restype = ctypes.c_ssize_t

    def call(operation, argument=0, size=0):
        result = modctl(operation, argument, size)
        if result == -1:
            error = ctypes.get_errno()
            raise OSError(error, os.strerror(error))
        return result

    return call


def module_names(control):
    """Read a complete snapshot, retrying if the required buffer grows."""
    size = control(LIST)
    while size:
        buffer = ctypes.create_string_buffer(size)
        required = control(LIST, ctypes.addressof(buffer), size)
        if required <= size:
            return buffer.raw[:required]
        size = required
    return b""


def open_module(path):
    """Open a local image or look up a bare name among packaged drivers."""
    flags = os.O_RDONLY | os.O_NONBLOCK
    try:
        return os.open(path, flags)
    except FileNotFoundError as error:
        if "/" in path or path in ("", ".", ".."):
            raise
        filename = path if path.endswith(".ko") else path + ".ko"
        for directory in (DRIVER_DIRECTORY, os.path.join(DRIVER_DIRECTORY, "dynamic")):
            try:
                return os.open(os.path.join(directory, filename), flags)
            except FileNotFoundError:
                continue
        raise error from None


def main():
    """Dispatch one module operation."""
    if os.geteuid() != 0:
        print("modtool: root privileges required", file=sys.stderr)
        return 1

    parser = argparse.ArgumentParser(prog="modtool", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="list resident driver modules")
    load = commands.add_parser("load", help="load a Roanix driver module")
    load.add_argument("--if-needed", action="store_true", help="succeed if the named module is already resident")
    load.add_argument("file", metavar="FILE|NAME", help="module image path or packaged driver name")
    unload = commands.add_parser("unload", help="unload a resident driver module")
    unload.add_argument("name", metavar="NAME", help="module name shown by list")
    args = parser.parse_args()

    target = getattr(args, "file", getattr(args, "name", None))
    try:
        control = module_control()
        if args.command == "list":
            sys.stdout.buffer.write(module_names(control))
        elif args.command == "load":
            fd = open_module(args.file)
            try:
                try:
                    control(LOAD, fd)
                except FileExistsError:
                    name = os.fsencode(os.path.basename(args.file).removesuffix(".ko"))
                    if not args.if_needed or name not in module_names(control).splitlines():
                        raise
            finally:
                os.close(fd)
        else:
            name = args.name.encode("utf-8", errors="surrogateescape")
            buffer = ctypes.create_string_buffer(name)
            control(UNLOAD, ctypes.addressof(buffer), len(name))
    except OSError as error:
        subject = args.command if target is None else f"{args.command} {target!r}"
        detail = error.strerror or str(error)
        if args.command == "load" and isinstance(error, FileNotFoundError):
            if error.filename is None:
                detail = "kernel could not find a required resource"
            elif "/" in args.file:
                detail = f"module file not found (packaged drivers are in {DRIVER_DIRECTORY})"
            else:
                detail = f"module file not found locally or in {DRIVER_DIRECTORY}"
        print(f"modtool: {subject}: {detail}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
