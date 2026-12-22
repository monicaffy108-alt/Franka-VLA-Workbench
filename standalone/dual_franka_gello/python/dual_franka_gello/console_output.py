# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Bound terminal output independently of the teleoperation heartbeat loop."""

from __future__ import annotations

import io
import logging
import os
import queue
import sys
import threading
from contextlib import contextmanager
from typing import Iterator, TextIO


class _QueuedStream(io.TextIOBase):
    def __init__(self, owner: AsyncConsole, index: int, original: TextIO) -> None:
        self.owner = owner
        self.index = index
        self.original = original

    @property
    def encoding(self) -> str:
        return "utf-8"

    def writable(self) -> bool:
        return True

    def isatty(self) -> bool:
        return self.original.isatty()

    def fileno(self) -> int:
        return self.original.fileno()

    def write(self, text: str) -> int:
        self.owner.write(self.index, text)
        return len(text)

    def flush(self) -> None:
        # print(..., flush=True), logging and input() must never wait for a terminal.
        pass


class AsyncConsole:
    """One bounded queue and an ordinary-priority writer for stdout/stderr.

    The writer uses private descriptors and raw writes, never Python buffered
    stream locks. Even a blocked terminal cannot stall interpreter finalization.
    Descriptors are closed by the writer itself; close() bounds the caller's wait.
    """

    def __init__(self, stdout_fd: int, stderr_fd: int, *, capacity: int = 256) -> None:
        if capacity < 1:
            raise ValueError("console queue capacity must be positive")
        self._fds = [os.dup(stdout_fd)]
        try:
            self._fds.append(os.dup(stderr_fd))
        except BaseException:
            os.close(self._fds[0])
            raise
        self._queue: queue.Queue[tuple[int, bytes]] = queue.Queue(maxsize=capacity)
        self._closing = threading.Event()
        self.dropped_chunks = 0
        self.failed_streams: set[int] = set()
        self._thread = threading.Thread(
            target=self._run, name="teleop-console", daemon=True
        )
        try:
            self._thread.start()
        except BaseException:
            for fd in self._fds:
                os.close(fd)
            raise

    def write(self, index: int, text: str) -> None:
        if not text or self._closing.is_set():
            return
        # Bound memory for each chunk as well as the number of queued chunks.
        payload = text[:16384].encode("utf-8", errors="replace")
        if len(text) > 16384:
            payload += b"\n[console output truncated]\n"
        try:
            self._queue.put_nowait((index, payload))
        except queue.Full:
            self.dropped_chunks += 1

    def _write(self, index: int, payload: bytes) -> None:
        if index in self.failed_streams:
            return
        remaining = memoryview(payload)
        try:
            while remaining:
                written = os.write(self._fds[index], remaining)
                if written == 0:
                    raise OSError("console write returned zero")
                remaining = remaining[written:]
        except OSError:
            # Broken pipes/closed output do not terminate robot control.
            self.failed_streams.add(index)

    @property
    def writer_tid(self) -> int | None:
        return self._thread.native_id

    def _run(self) -> None:
        reported_drops = 0
        try:
            # Monitor/viewer parents run FIFO50. File/terminal I/O never inherits
            # that priority; change only this writer thread.
            os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
            while not self._closing.is_set() or not self._queue.empty():
                try:
                    index, payload = self._queue.get(timeout=0.05)
                except queue.Empty:
                    continue
                self._write(index, payload)
                dropped = self.dropped_chunks
                if dropped != reported_drops:
                    self._write(
                        index,
                        f"\n[console backlog: dropped {dropped - reported_drops} chunks]\n".encode(),
                    )
                    reported_drops = dropped
        finally:
            for fd in self._fds:
                os.close(fd)

    def close(self, timeout_s: float = 0.2) -> bool:
        """Drain if possible after control cleanup; return false if output is stuck."""
        self._closing.set()
        self._thread.join(timeout=timeout_s)
        return not self._thread.is_alive()


def _redirect_handlers(old: TextIO, new: TextIO) -> None:
    # Cover existing console handlers as well as basicConfig created in main().
    loggers = [logging.getLogger(), *logging.root.manager.loggerDict.copy().values()]
    for logger in loggers:
        if not isinstance(logger, logging.Logger):
            continue
        for handler in logger.handlers:
            if isinstance(handler, logging.StreamHandler) and handler.stream is old:
                # setStream() flushes the old sink synchronously. Startup/cleanup
                # already own this transition, so assign without doing terminal I/O.
                handler.stream = new


@contextmanager
def queued_console() -> Iterator[AsyncConsole]:
    """Scope all teleop prints/logs to a bounded queue before opening devices."""
    original = (sys.stdout, sys.stderr)
    output = AsyncConsole(*(stream.fileno() for stream in original))
    streams = tuple(
        _QueuedStream(output, index, stream) for index, stream in enumerate(original)
    )
    try:
        sys.stdout, sys.stderr = streams
        for old, new in zip(original, streams):
            _redirect_handlers(old, new)
        yield output
    finally:
        sys.stdout, sys.stderr = original
        for old, new in zip(streams, original):
            _redirect_handlers(old, new)
        output.close()
