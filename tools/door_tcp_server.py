#!/usr/bin/env python3
"""Small PC-side server for commissioning the cabinet TCP protocol."""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time
from typing import Any


VALID_COMMANDS = {
    "open",
    "close",
    "open_left",
    "close_left",
    "open_right",
    "close_right",
    "open_all",
    "close_all",
    "stop",
    "reset_fault",
    "query_status",
}

ALIASES = {
    "lo": "open_left",
    "lopen": "open_left",
    "lc": "close_left",
    "lclose": "close_left",
    "ro": "open_right",
    "ropen": "open_right",
    "rc": "close_right",
    "rclose": "close_right",
    "oa": "open_all",
    "ca": "close_all",
    "reset": "reset_fault",
    "status": "query_status",
}

MAX_RECEIVED_FRAME = 4096


class DoorTcpServer:
    def __init__(self, bind_address: str, port: int) -> None:
        self.bind_address = bind_address
        self.port = port
        self._listener: socket.socket | None = None
        self._client: socket.socket | None = None
        self._client_address: tuple[str, int] | None = None
        self._lock = threading.Lock()
        self._running = threading.Event()
        self._command_sequence = 0

    def start(self) -> None:
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((self.bind_address, self.port))
        listener.listen(2)
        self._listener = listener
        self._running.set()
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def stop(self) -> None:
        self._running.clear()
        with self._lock:
            client = self._client
            self._client = None
            self._client_address = None
        if client is not None:
            self._close_socket(client)
        if self._listener is not None:
            self._close_socket(self._listener)
            self._listener = None

    def send_command(self, command: str) -> str | None:
        self._command_sequence += 1
        cmd_id = (
            f"pc-{time.time_ns() // 1_000_000}-{self._command_sequence}"
        )
        message = {
            "type": "command",
            "protocol_version": 1,
            "cmd_id": cmd_id,
            "command": command,
        }
        frame = (
            json.dumps(message, separators=(",", ":"), ensure_ascii=True)
            + "\n"
        ).encode("utf-8")

        with self._lock:
            client = self._client
            address = self._client_address
            if client is None:
                return None
            try:
                client.sendall(frame)
            except OSError as error:
                print(f"send failed: {error}")
                return None

        print(f"sent to {address}: {frame.decode('utf-8').rstrip()}")
        return cmd_id

    def _accept_loop(self) -> None:
        assert self._listener is not None
        while self._running.is_set():
            try:
                client, address = self._listener.accept()
            except OSError:
                break

            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            with self._lock:
                previous = self._client
                self._client = client
                self._client_address = address
            if previous is not None:
                self._close_socket(previous)

            print(f"ESP32 connected from {address[0]}:{address[1]}")
            threading.Thread(
                target=self._receive_loop,
                args=(client, address),
                daemon=True,
            ).start()

    def _receive_loop(
        self,
        client: socket.socket,
        address: tuple[str, int],
    ) -> None:
        buffer = bytearray()
        try:
            while self._running.is_set():
                chunk = client.recv(1024)
                if not chunk:
                    break
                buffer.extend(chunk)
                if len(buffer) > MAX_RECEIVED_FRAME and b"\n" not in buffer:
                    raise ValueError("received frame is too large")

                while True:
                    newline = buffer.find(b"\n")
                    if newline < 0:
                        break
                    if newline > MAX_RECEIVED_FRAME:
                        raise ValueError("received frame is too large")
                    frame = bytes(buffer[:newline]).rstrip(b"\r")
                    del buffer[: newline + 1]
                    if not frame:
                        continue
                    self._print_message(frame, address)
        except (OSError, ValueError) as error:
            print(f"connection {address[0]}:{address[1]} failed: {error}")
        finally:
            with self._lock:
                if self._client is client:
                    self._client = None
                    self._client_address = None
            self._close_socket(client)
            print(f"ESP32 disconnected: {address[0]}:{address[1]}")

    @staticmethod
    def _print_message(frame: bytes, address: tuple[str, int]) -> None:
        try:
            message: Any = json.loads(frame.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            print(f"invalid JSON from {address}: {error}; frame={frame!r}")
            return
        print(
            "received: "
            + json.dumps(message, ensure_ascii=False, separators=(",", ":"))
        )

    @staticmethod
    def _close_socket(sock: socket.socket) -> None:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Commissioning server for the ESP32 cabinet controller"
    )
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5000)
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    if not 1 <= arguments.port <= 65535:
        raise SystemExit("--port must be between 1 and 65535")

    server = DoorTcpServer(arguments.bind, arguments.port)
    server.start()
    print(f"listening on {arguments.bind}:{arguments.port}")
    print(
        "commands: open_left, close_left, open_right, close_right, "
        "open_all, close_all, lo, lc, ro, rc, oa, ca, "
        "stop, reset, status, help, quit"
    )

    try:
        while True:
            line = input("door> ").strip().lower()
            if not line:
                continue
            if line in {"quit", "exit"}:
                break
            if line == "help":
                print("valid commands: " + ", ".join(sorted(VALID_COMMANDS)))
                continue

            command = ALIASES.get(line, line)
            if command not in VALID_COMMANDS:
                print(f"unknown command: {line}")
                continue
            if server.send_command(command) is None:
                print("no ESP32 is connected")
    except (EOFError, KeyboardInterrupt):
        print()
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
