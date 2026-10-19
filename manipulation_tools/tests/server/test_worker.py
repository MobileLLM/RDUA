"""Worker admission, deadlines, and fatal backend failures."""
import asyncio
import threading
import unittest

from manipulation_tools.server.worker import ServiceError, Worker


class WorkerTests(unittest.TestCase):
    def test_deadline_retains_ownership_and_queue_is_bounded(self):
        worker = Worker(1)
        self.addCleanup(worker.close)
        started, release = threading.Event(), threading.Event()
        def blocked():
            started.set()
            release.wait(2)
        async def exercise():
            call = asyncio.create_task(worker.call(blocked, .05))
            await asyncio.to_thread(started.wait, 1)
            queued = worker.submit(lambda: 42, 1)
            with self.assertRaises(ServiceError) as full:
                worker.submit(lambda: None, 1)
            self.assertEqual(full.exception.code, 'queue_full')
            with self.assertRaises(ServiceError) as expired:
                await call
            self.assertEqual(expired.exception.code, 'deadline_exceeded')
            self.assertFalse(queued.done())
            release.set()
            self.assertEqual(await asyncio.wrap_future(queued), 42)
        asyncio.run(exercise())

    def test_native_failure_closes_admission(self):
        worker = Worker()
        self.addCleanup(worker.close)
        def fail():
            raise RuntimeError('unsafe CUDA state')
        with self.assertLogs('manipulation_tools.server.worker', level='ERROR') as logs:
            with self.assertRaises(ServiceError):
                worker.submit(fail, 1).result(2)
        self.assertIn('Traceback', logs.output[0])
        self.assertIn('unsafe CUDA state', logs.output[0])
        with self.assertRaises(ServiceError) as error:
            worker.submit(lambda: None, 1)
        self.assertEqual(error.exception.code, 'backend_not_ready')
