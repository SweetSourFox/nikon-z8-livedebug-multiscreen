"""Camera-side FXT1 stdio endpoint for WSL2 <-> Windows WPD bridge or SSH.

Isolates binary stdout from sys.stdout text prints (e.g., comtypes codegen warnings)
before importing/opening WpdPtp.
"""
import argparse
import json
import os
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ptp_client import PtpError
from ptp_pipe_protocol import (
    OPEN, READ, WRITE, CLOSE, COMMAND, REPLY, PTP_ERROR, FATAL,
    read_frame, write_frame, unpack_transfer,
)


def serve(incoming, outgoing, factory, *, allow_control=False, allow_delete=False):
    transport = None
    seq = 0
    try:
        while True:
            frame = read_frame(incoming, eof=True)
            if frame is None:
                return 0
            kind, number, data = frame
            if number != seq + 1:
                raise ValueError('PTP pipe sequence')
            seq = number
            try:
                if kind == OPEN:
                    if transport is not None or data:
                        raise ValueError('PTP pipe open state')
                    candidate = factory()
                    transport = candidate.__enter__()
                    identity = dict(
                        profile=transport.profile,
                        model=transport.identity['model'],
                        version=transport.identity['version'],
                    )
                    result = json.dumps(identity, separators=(',', ':')).encode('utf-8')
                elif kind in (READ, WRITE, COMMAND):
                    if transport is None:
                        raise ValueError('PTP pipe session not open')
                    opcode, params, payload, maximum = unpack_transfer(
                        kind, data, allow_control=allow_control, allow_delete=allow_delete,
                    )
                    if kind == READ:
                        result = transport.read(opcode, params, maximum)
                        if not isinstance(result, bytes) or len(result) > maximum:
                            raise ValueError('native PTP read exceeds request')
                    elif kind == WRITE:
                        transport.write(opcode, params, payload)
                        result = b''
                    else:
                        transport.command_nodata(opcode, params)
                        result = b''
                elif kind == CLOSE:
                    if transport is None or data:
                        raise ValueError('PTP pipe close state')
                    closing, transport = transport, None
                    closing.close()
                    write_frame(outgoing, kind | REPLY, seq)
                    return 0
                else:
                    raise ValueError('PTP pipe operation')
                write_frame(outgoing, kind | REPLY, seq, result)
            except PtpError as exc:
                if transport is None:
                    raise
                write_frame(outgoing, PTP_ERROR, seq, struct.pack('<I', exc.code))
    except Exception as exc:
        sys.stderr.write(f'[ptp_remote] {type(exc).__name__}: {exc}\n')
        sys.stderr.flush()
        if seq:
            try:
                write_frame(outgoing, FATAL, seq, type(exc).__name__.encode('ascii'))
            except (OSError, ValueError):
                pass
        return 1
    finally:
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass


def main():
    # Mandatory binary stdout isolation BEFORE any comtypes / WPD import!
    if sys.platform == 'win32':
        import msvcrt
        for stream in (sys.stdin, sys.stdout):
            msvcrt.setmode(stream.fileno(), os.O_BINARY)
    real_stdout = sys.stdout.buffer
    real_stdin = sys.stdin.buffer
    sys.stdout = sys.stderr

    from ptp_contract import PROFILES
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stdio', action='store_true', required=True)
    parser.add_argument('--profile', choices=('auto', *PROFILES), default='auto')
    parser.add_argument('--allow-control', action='store_true', default=False)
    parser.add_argument('--allow-delete', action='store_true', default=False)
    args = parser.parse_args()

    from ptp_transport import open_native_transport
    return serve(
        real_stdin,
        real_stdout,
        lambda: open_native_transport(
            args.profile, allow_control=args.allow_control, allow_delete=args.allow_delete,
        ),
        allow_control=args.allow_control,
        allow_delete=args.allow_delete,
    )


if __name__ == '__main__':
    raise SystemExit(main())
