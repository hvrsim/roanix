#!/usr/bin/python3
"""Display the Roanix kernel log, optionally waiting for new messages."""

import argparse
import os
import re
import signal
import sys


LEVELS = {
    "emergency": (0, b"[X] ", b"1;41;97"),
    "error": (1, b"[E] ", b"1;31"),
    "warn": (2, b"[!] ", b"1;33"),
    "info": (3, b"[*] ", b"1;32"),
    "debug": (4, b"[D] ", b"1;34"),
    "trace": (5, b"[T] ", b"0;35"),
}
MARKERS = {
    marker: (level, b"[\x1b[%sm%s\x1b[0m] " % (sgr, marker[1:2]))
    for level, marker, sgr in LEVELS.values()
}
SOURCE_LOCATION = re.compile(rb"\([^()\n]+:[0-9]+\)(?= )")


def read_chunks(fd):
    """Read until the device reports that no more data is available."""
    while True:
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            return
        if not chunk:
            return
        yield chunk


def line_batches(chunks):
    """Reassemble lines across reads and preserve an unterminated final line."""
    pending = b""
    for chunk in chunks:
        lines = (pending + chunk).split(b"\n")
        pending = lines.pop()
        if lines:
            yield [line + b"\n" for line in lines]
    if pending:
        yield [pending]


def render_chunks(chunks, threshold, color):
    """Filter by level and optionally style the marker and source location."""
    level = 0
    for lines in line_batches(chunks):
        output = bytearray()
        for line in lines:
            marker = MARKERS.get(line[:4])
            if marker is not None:
                level, colored = marker
            if level <= threshold:
                if color and marker is not None:
                    output.extend(colored)
                    location = SOURCE_LOCATION.match(line, 4)
                    if location is None:
                        output.extend(line[4:])
                    else:
                        output.extend(b"\x1b[2m" + location[0] + b"\x1b[0m")
                        output.extend(line[location.end():])
                else:
                    output.extend(line)
        if output:
            yield output


def main():
    """Drain the available log or stream it until interrupted."""
    parser = argparse.ArgumentParser(prog="dmesg", description=__doc__)
    parser.add_argument("-f", dest="follow", action="store_true", help="follow new messages")
    parser.add_argument(
        "-l", dest="level", metavar="LEVEL", choices=LEVELS,
        help="show this level and higher (emergency, error, warn, info, debug, trace)",
    )
    parser.add_argument("--no-color", action="store_true", help="disable terminal colors")
    args = parser.parse_args()

    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    flags = os.O_RDONLY if args.follow else os.O_RDONLY | os.O_NONBLOCK
    color = sys.stdout.isatty() and not args.no_color
    try:
        fd = os.open("/dev/kmsg", flags)
        try:
            chunks = read_chunks(fd)
            if color or args.level is not None:
                threshold = LEVELS[args.level or "trace"][0]
                chunks = render_chunks(chunks, threshold, color)
            for chunk in chunks:
                sys.stdout.buffer.write(chunk)
                sys.stdout.buffer.flush()
        finally:
            os.close(fd)
    except KeyboardInterrupt:
        return 130
    except OSError as error:
        print(f"dmesg: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
