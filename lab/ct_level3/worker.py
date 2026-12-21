"""A fresh policy interpreter per trial. No simulation objects or pickle over IPC."""

import importlib
import json
from pathlib import Path
import socket
import subprocess
import sys

from . import Frame, Observation, WIDTH, HEIGHT


class PolicyProcess:
    def __init__(self, factory):
        self.sock, child = socket.socketpair()
        with child:
            self.process = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "lab.ct_level3.worker",
                    str(child.fileno()),
                    factory,
                ],
                pass_fds=(child.fileno(),),
                stdin=subprocess.DEVNULL,
                cwd=Path(__file__).resolve().parents[2],
            )
        self.stream = self.sock.makefile("rb")

    def close(self):
        self.stream.close()
        self.sock.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def reset(self):
        if self.stream.readline(16) != b"ready\n":
            raise RuntimeError("policy initialization failed")

    def act(self, obs):
        if type(obs) is not Observation:
            raise ValueError("expected RGB-D observation")
        for frame in (obs.overhead, obs.side, obs.wrist):
            self.sock.sendall(frame.rgb)
            self.sock.sendall(frame.depth_m)
        result = json.loads(self.stream.readline(8192))
        if type(result) is not dict:
            raise ValueError("expected lab action")
        return result


def serve(sock, factory):
    module, member = factory.split(":")
    policy = getattr(importlib.import_module(module), member)()
    policy.reset()
    sock.sendall(b"ready\n")
    pixels = WIDTH * HEIGHT
    with sock.makefile("rb") as stream:
        while stream.peek(1):
            obs = Observation(
                *(
                    Frame(stream.read(3 * pixels), stream.read(4 * pixels))
                    for _ in range(3)
                )
            )
            action = policy.act(obs)
            sock.sendall(json.dumps(action, allow_nan=False).encode() + b"\n")


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        serve(channel, *sys.argv[2:])
