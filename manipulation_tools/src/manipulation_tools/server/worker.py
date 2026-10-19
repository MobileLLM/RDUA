"""One owner for native state, with deadlines that never interrupt CUDA calls."""
import asyncio
from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass
import logging
import threading
import time


class ServiceError(Exception):
    def __init__(self, code, message, status=400, retryable=False):
        super().__init__(message)
        self.code, self.status, self.retryable = code, status, retryable


@dataclass
class Job:
    function: object
    future: Future
    expires: float
    affinity: str | None = None


class Worker:
    def __init__(self, capacity=8):
        self.capacity = capacity
        self.jobs = deque()
        self.condition = threading.Condition()
        self.closed = False
        self.failure = None
        self.thread = threading.Thread(target=self._run, name='manipulation-gpu', daemon=True)
        self.thread.start()

    def submit(self, function, deadline, affinity=None):
        with self.condition:
            if self.closed or self.failure:
                raise ServiceError('backend_not_ready', self.failure or 'shutting down', 503)
            now = time.monotonic()
            for job in list(self.jobs):
                if job.expires <= now or job.future.cancelled():
                    self.jobs.remove(job)
                    if not job.future.done():
                        job.future.set_exception(ServiceError('deadline_exceeded', 'expired in queue', 504, True))
            if len(self.jobs) >= self.capacity:
                raise ServiceError('queue_full', 'GPU queue is full', 429, True)
            future = Future()
            self.jobs.append(Job(function, future, now + deadline, affinity))
            self.condition.notify_all()
            return future

    async def call(self, function, deadline, on_done=None, affinity=None):
        try:
            future = self.submit(function, deadline, affinity=affinity)
        except Exception:
            if on_done:
                on_done()
            raise
        if on_done:
            future.add_done_callback(lambda _: on_done())
        try:
            return await asyncio.wait_for(asyncio.wrap_future(future), deadline)
        except asyncio.TimeoutError:
            raise ServiceError('deadline_exceeded', 'deadline includes queue wait; running CUDA work retains worker ownership', 504, True)

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.jobs or self.closed)
                if self.closed and not self.jobs:
                    return
                job = self.jobs.popleft()
            if job.expires <= time.monotonic():
                if not job.future.done():
                    job.future.set_exception(ServiceError('deadline_exceeded', 'expired in queue', 504, True))
                continue
            if not job.future.set_running_or_notify_cancel():
                continue
            try:
                result = job.function()
                if time.monotonic() >= job.expires:
                    raise ServiceError('deadline_exceeded', 'native operation finished after deadline', 504, True)
                job.future.set_result(result)
            except ServiceError as exc:
                job.future.set_exception(exc)
            except Exception as exc:
                # Native exceptions may leave CUDA state unsafe. Fail closed until restart.
                logging.getLogger(__name__).exception('Native manipulation operation failed')
                self.failure = f'{type(exc).__name__}: {exc}'
                job.future.set_exception(ServiceError('backend_failure', self.failure, 503))
            if self.failure:
                with self.condition:
                    while self.jobs:
                        pending = self.jobs.popleft()
                        if not pending.future.done():
                            pending.future.set_exception(ServiceError('backend_not_ready', self.failure, 503))

    def close(self, timeout=5):
        with self.condition:
            self.closed = True
            while self.jobs:
                job = self.jobs.popleft()
                if not job.future.done():
                    job.future.set_exception(ServiceError('backend_not_ready', 'shutting down', 503))
            self.condition.notify()
        self.thread.join(timeout)
