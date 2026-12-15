"""Fenestra FXP2 client (tuned 4 ms fetch polling for high-throughput read-only DRAM dumps).

Only Fenestra's vendor operations (0x95e0..0x95e3) are admitted by the transport.
No maintenance mode, shell-tool dependency, driver replacement or firmware write.
"""
import argparse
import json
import struct
import time
import zlib
from pathlib import Path
from ptp_identity import IDENTITY_OPERATION, parse_identity

HELLO, SUBMIT, FETCH, CONTROL = 0x95e0, 0x95e1, 0x95e2, 0x95e3
HEADER = struct.Struct('<4sHHQIIII')
MAX_PAYLOAD = 1024


class PtpError(RuntimeError):
    def __init__(self, code):
        self.code = code
        super().__init__(f'PTP response 0x{code:04x}')


class BackendError(RuntimeError):
    def __init__(self, code):
        self.code = code
        super().__init__(f'FXP2 backend result {code}')


def request_frame(session, request_id, operation, data=b''):
    if not 0 < session < 1 << 64 or not 0 < request_id < 1 << 32 or not 0 <= operation < 1 << 16 or len(data) > MAX_PAYLOAD:
        raise ValueError('invalid FXP2 request')
    raw = HEADER.pack(b'FXP2', 2, operation, session, request_id, len(data), 0, 0) + bytes(data)
    return raw[:28] + struct.pack('<I', zlib.crc32(raw)) + raw[32:]


def parse_response(raw, session, request_id, operation):
    if not 32 <= len(raw) <= 1056:
        raise ValueError('FXP2 response length')
    magic, version, op, token, rid, n, status, crc = HEADER.unpack_from(raw)
    if (magic, version, op, token, rid, n) != (b'FXP2', 2, operation, session, request_id, len(raw) - 32):
        raise ValueError('FXP2 response identity/length differs')
    if not status & 0x80000000 or status & 0x7fffffff > 6:
        raise ValueError('FXP2 response status')
    if zlib.crc32(raw[:28] + b'\0' * 4 + raw[32:]) != crc:
        raise ValueError('FXP2 response CRC')
    if status != 0x80000000:
        raise BackendError(status & 0x7fffffff)
    return raw[32:]


class Client:
    def __init__(self, transport, fetch_poll_s=0.004):
        self.transport = transport
        self.session = 0
        self.last_id = 0
        self.pending = None
        self.capabilities = 0
        self.control_available = False
        self.fetch_poll_s = fetch_poll_s

    def hello(self):
        if self.pending is not None:
            raise RuntimeError('pending job must be resolved before a new handshake')
        self.session = 0
        self.last_id = 0
        self.capabilities = 0
        self.control_available = False
        raw = self.transport.read(HELLO, (), 64)
        if len(raw) != 64 or raw[:4] != b'FXP2' or struct.unpack_from('<I', raw, 4)[0] != 2:
            raise ValueError('not a Fenestra FXP2 endpoint')
        token, limit, caps, firmware, retained = struct.unpack_from('<Q4I', raw, 8)
        if not token or limit != 1024 or not firmware or retained != 1:
            raise ValueError('endpoint contract differs')
        self.session = token
        self.last_id = 0
        self.capabilities = caps
        self.control_available = bool(struct.unpack_from('<I', raw, 36)[0] & 4)
        report = dict(
            protocol=2,
            firmware=f'C {firmware // 100}.{firmware % 100:02d}',
            session=token,
            payload_limit=limit,
            capabilities=caps,
            job_control=self.control_available,
            linux_backend=bool(struct.unpack_from('<I', raw, 32)[0]),
            privileged_backend=bool(struct.unpack_from('<I', raw, 36)[0]),
        )
        if caps & (1 << (IDENTITY_OPERATION - 1)):
            try:
                identity = self.identity()
                if identity['firmware_code'] != firmware or identity['capabilities'] != caps:
                    raise ValueError('identity differs from current handshake')
            except Exception:
                if self.pending is None:
                    self.session = 0
                raise
            report.update(model=identity['model'], identity=identity, identity_available=True)
        else:
            report['identity_available'] = False
        return report

    def submit(self, operation, data=b''):
        if not self.session or self.pending is not None:
            raise RuntimeError('handshake required or job already pending')
        rid = self.last_id + 1
        raw = request_frame(self.session, rid, operation, data)
        self.pending = (rid, operation, raw)
        self.last_id = rid
        self.transport.write(SUBMIT, (), raw)
        return rid

    def retry_submit(self):
        if self.pending is None:
            raise RuntimeError('no retained request')
        self.transport.write(SUBMIT, (), self.pending[2])

    def fetch(self, timeout=8):
        if self.pending is None:
            raise RuntimeError('no pending request')
        if not 0 < timeout <= 30:
            raise ValueError('bounded timeout required')
        rid, operation, _ = self.pending
        end = time.monotonic() + timeout
        params = (self.session & 0xffffffff, self.session >> 32, rid, 0, 1056)
        while True:
            try:
                raw = self.transport.read(FETCH, params, 1056)
            except PtpError as exc:
                if exc.code != 0x2019:
                    raise
                if time.monotonic() >= end:
                    raise TimeoutError(f'job {rid} result not ready; retained for query') from exc
                time.sleep(self.fetch_poll_s)
                continue
            try:
                data = parse_response(raw, self.session, rid, operation)
            except BackendError:
                self.pending = None
                raise
            self.pending = None
            return data

    def job_control(self, action=0, request_id=None):
        if not self.session or not self.control_available:
            raise RuntimeError('endpoint does not advertise out-of-band job control')
        if action not in (0, 1, 2):
            raise ValueError('unknown job control action')
        rid = request_id if request_id is not None else (self.pending[0] if self.pending else self.last_id)
        if type(rid) is not int or not 0 < rid < 1 << 32:
            raise ValueError('job identity required')
        raw = self.transport.read(CONTROL, (self.session & 0xffffffff, self.session >> 32, rid, action), 32)
        if len(raw) != 32:
            raise ValueError('job control length')
        magic, version, actual, state, cancelled, size, session = struct.unpack('<4s5IQ', raw)
        if ((magic, version, actual, session) != (b'FXC1', 1, rid, self.session) or state not in range(1, 6)
                or cancelled not in (0, 1) or size > 1056 or (state != 3 and size)):
            raise ValueError('job control identity/state')
        if state in (4, 5) and self.pending and self.pending[0] == rid:
            self.pending = None
        return dict(request_id=rid, state=state, cancel_requested=bool(cancelled),
                    response_bytes=size, terminal=state in (3, 4, 5))

    def cancel(self):
        return self.job_control(1)

    def release(self, request_id=None):
        return self.job_control(2, request_id)

    def query(self, operation, data=b''):
        if operation not in range(1, 33) or not self.capabilities & (1 << (operation - 1)):
            raise RuntimeError('operation not advertised by this firmware')
        self.submit(operation, data)
        return self.fetch()

    def identity(self):
        return parse_identity(self.query(IDENTITY_OPERATION))
