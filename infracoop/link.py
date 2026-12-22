import json
import select
import socket
import sys

PROTOCOL = "ICER/1.0"

VEH_STATUS = "VEH_STATUS"
HAZARD_NOTICE = "HAZARD_NOTICE"
AVOID_REQUEST = "AVOID_REQUEST"
AVOID_RESPONSE = "AVOID_RESPONSE"
AVOID_UPDATE = "AVOID_UPDATE"
AVOID_ACK = "AVOID_ACK"
AVOID_CANCEL = "AVOID_CANCEL"
AVOID_DONE = "AVOID_DONE"
MRM_NOTICE = "MRM_NOTICE"

QUIET = {VEH_STATUS}


def parse_addr(text, default_host="127.0.0.1"):
    host, _, port = text.rpartition(":")
    return (host or default_host, int(port))


def summarize(msg):
    kind = msg.get("type")
    if kind == HAZARD_NOTICE:
        return "zones=%d objects=%d" % (len(msg.get("zones", [])), len(msg.get("objects", [])))
    if kind == AVOID_REQUEST:
        return "req=%d reason=%s x=%.1f v=%.1f" % (msg["req_id"], msg["reason"], msg["ego"]["x"], msg["ego"]["v"])
    if kind == AVOID_RESPONSE:
        st = msg["status"]
        if st == "PATH":
            return "req=%d PATH id=%d pts=%d cand=%d/%d" % (msg["req_id"], msg["path_id"], len(msg["points"]),
                                                          msg["n_feasible"], msg["n_candidates"])
        if st == "WAIT":
            return "req=%d WAIT(%s) hold_x=%.1f retry=%.1fs" % (msg["req_id"], msg["reason"], msg["hold_x"],
                                                               msg["retry_after"])
        return "req=%d %s(%s)" % (msg["req_id"], st, msg.get("reason", ""))
    if kind == AVOID_UPDATE:
        return "path=%d rev=%d pts=%d cand=%d/%d" % (msg["path_id"], msg["rev"], len(msg["points"]), msg["n_feasible"],
                                                     msg["n_candidates"])
    if kind == AVOID_ACK:
        return "path=%d %s %s" % (msg["path_id"], msg["result"], msg.get("reason", ""))
    if kind == AVOID_CANCEL:
        return "path=%d reason=%s" % (msg["path_id"], msg["reason"])
    if kind == AVOID_DONE:
        return "path=%d %s" % (msg["path_id"], msg["result"])
    if kind == MRM_NOTICE:
        return "reason=%s stop_x=%.1f" % (msg["reason"], msg["stop_x"])
    return ""


class Link:
    def __init__(self, name, bind=("127.0.0.1", 0), recorder=None):
        self.name = name
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if sys.platform == "win32" and hasattr(socket, "SIO_UDP_CONNRESET"):
            self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        self.sock.bind(bind)
        self.sock.setblocking(False)
        self.addr = self.sock.getsockname()
        self.recorder = recorder
        self.up = True
        self.seq = 0
        self.tx = 0
        self.rx = 0
        self.dropped = 0

    def send(self, msg, addr):
        self.seq += 1
        msg = dict(msg, proto=PROTOCOL, src=self.name, seq=self.seq)
        if not self.up:
            self.dropped += 1
            self._record("TX-LOST", msg)
            return False
        try:
            self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode("utf-8"), addr)
        except OSError:
            self.dropped += 1
            return False
        self.tx += 1
        self._record("TX", msg)
        return True

    def recv(self, timeout=0.0):
        out = []
        if timeout > 0:
            ready, _, _ = select.select([self.sock], [], [], timeout)
            if not ready:
                return out
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
            except (BlockingIOError, ConnectionResetError, OSError):
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except ValueError:
                continue
            if msg.get("proto") != PROTOCOL:
                continue
            if not self.up:
                self.dropped += 1
                self._record("RX-LOST", msg)
                continue
            self.rx += 1
            self._record("RX", msg)
            out.append((msg, addr))
        return out

    def _record(self, direction, msg):
        if self.recorder is not None:
            self.recorder(self.name, direction, msg)

    def close(self):
        self.sock.close()
