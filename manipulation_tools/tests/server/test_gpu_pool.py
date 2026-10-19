"""Exercise scheduling without GPUs and transport with real spawned processes."""
from collections import OrderedDict
from pathlib import Path
import os
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from manipulation_tools.server.app import create_app
from manipulation_tools.server.config import Runtime, load_paths
from manipulation_tools.server.gpu_pool import GpuPool, Replica, available_devices
from manipulation_tools.server.worker import ServiceError


class MemoryReplica:
    def __init__(self, cached=()):
        self.metadata = {'cached_kinematics': list(cached)}

    def initialize(self):
        pass

    def close(self):
        pass


class SpawnBackend:
    """Picklable CPU substitute with the same mutable cache/registration contract."""
    def __init__(self, paths, runtime, storage):
        self.runtime = runtime
        self.storage = storage
        self.ready = False
        self.versions = {'test': '1'}
        self.grippers = [{'gripper_id': 'gloria_m', 'version': '1'}]
        self.solvers = OrderedDict()
        self.planners = OrderedDict()

    def initialize(self):
        self.ready = True

    def probe(self):
        return os.getpid(), os.environ['CUDA_VISIBLE_DEVICES'], self.runtime.device

    def prepare(self, record):
        record['collision_ready'] = True
        self.solvers[(record['kinematics_id'], 1)] = True

    def ik(self, request, record, scene):
        self.solvers.clear()
        self.solvers[(record['kinematics_id'], 1)] = True
        return {'solutions': [{'index': 0, 'success': True, 'joints': {'j': 0.},
            'position_error_m': 0., 'rotation_error_rad': 0., 'collision_status': 'unchecked',
            'self_collision_check': 'enabled', 'collision_geometry': None}],
            'scene_id': None, 'scene_revision': None}

    def reject(self):
        raise ServiceError('malformed_input', 'test rejection', 422, False)

    def crash(self):
        raise RuntimeError('test fatal error')


class SpawnSam3:
    def __init__(self, paths, runtime):
        self.ready = False
        self.versions = {}

    def initialize(self):
        self.ready = True
        self.versions = {'sam3': 'test'}


class PoolTests(unittest.TestCase):
    def pool(self, replicas, capacity=8):
        pool = GpuPool(replicas, capacity)
        self.addCleanup(pool.close)
        pool.start().result(5)
        return pool

    def test_device_selection(self):
        self.assertEqual(available_devices({}), ())
        self.assertEqual(available_devices({'CUDA_AVAILABLE_DEVICES': '2, 0'}), ('2', '0'))
        self.assertEqual(available_devices({'CUDA_AVAILABLE_DEVICES': 'GPU-abc,MIG-GPU-abc/1/0'}),
            ('GPU-abc', 'MIG-GPU-abc/1/0'))
        for value in ('', '-1', '0,0', '0,', 'all', '0;1', '01', '2.0'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                available_devices({'CUDA_AVAILABLE_DEVICES': value})
        with self.assertRaises(ValueError):
            available_devices({'CUDA_AVAILABLE_DEVICES': '0,1', 'CUDA_VISIBLE_DEVICES': '1'})
        self.assertEqual(available_devices({'CUDA_AVAILABLE_DEVICES': '1', 'CUDA_VISIBLE_DEVICES': '1,2'}), ('1',))

    def test_affinity_uses_resident_cache_and_not_history(self):
        replicas = [MemoryReplica(['a']), MemoryReplica(['b'])]
        pool = self.pool(replicas)
        current = lambda: replicas.index(pool.local.replica)
        for identity, index in [('b', 1), ('a', 0), ('b', 1), ('b', 1)]:
            self.assertEqual(pool.submit(current, 2, affinity=identity).result(3), index)
        replicas[1].metadata['cached_kinematics'] = []
        self.assertEqual(pool.submit(current, 2, affinity='b').result(3), 0)

    def test_busy_affinity_spills_over_and_queue_is_global(self):
        replicas = [MemoryReplica(['a']), MemoryReplica(['b'])]
        pool = self.pool(replicas, capacity=1)
        gates = [threading.Event(), threading.Event()]
        entered = [threading.Event(), threading.Event()]
        def block():
            index = replicas.index(pool.local.replica)
            entered[index].set()
            gates[index].wait(5)
            return index
        first = pool.submit(block, 4, affinity='a')
        self.assertTrue(entered[0].wait(2))
        second = pool.submit(block, 4, affinity='a')
        self.assertTrue(entered[1].wait(2))
        pending = pool.submit(lambda: 42, 4)
        try:
            with self.assertRaises(ServiceError) as raised:
                pool.submit(lambda: None, 4)
            self.assertEqual(raised.exception.code, 'queue_full')
            self.assertFalse(pending.done())
        finally:
            for gate in gates:
                gate.set()
        self.assertEqual(first.result(2), 0)
        self.assertEqual(second.result(2), 1)
        self.assertEqual(pending.result(2), 42)

    def test_timeout_keeps_owner_and_cancelled_job_does_not_run(self):
        import asyncio
        replicas = [MemoryReplica(['a'])]
        pool = self.pool(replicas)
        entered, release = threading.Event(), threading.Event()
        def block():
            entered.set()
            release.wait(5)
        async def scenario():
            task = asyncio.create_task(pool.call(block, .1, affinity='a'))
            await asyncio.to_thread(entered.wait, 2)
            pending = pool.submit(lambda: 'after', 3)
            cancelled = pool.submit(lambda: self.fail('cancelled job ran'), 3)
            cancelled.cancel()
            with self.assertRaises(ServiceError) as raised:
                await task
            self.assertEqual(raised.exception.code, 'deadline_exceeded')
            self.assertFalse(pending.done())
            release.set()
            self.assertEqual(await asyncio.wrap_future(pending), 'after')
        try:
            asyncio.run(scenario())
        finally:
            release.set()

    def test_backend_failure_closes_admission(self):
        pool = self.pool([MemoryReplica()])
        def crash():
            raise RuntimeError('unsafe state')
        with self.assertLogs('manipulation_tools.server.gpu_pool', level='ERROR'):
            with self.assertRaises(ServiceError):
                pool.submit(crash, 3).result(4)
        with self.assertRaises(ServiceError):
            pool.submit(lambda: None, 3)
        pool.close()
        self.assertTrue(all(not thread.is_alive() for thread in pool.threads))

    def test_startup_failure_is_reported(self):
        class BrokenReplica(MemoryReplica):
            def initialize(self):
                raise ServiceError('sam3_unavailable', 'no checkpoint', 503)
        pool = GpuPool([BrokenReplica()])
        self.addCleanup(pool.close)
        with self.assertRaises(ServiceError):
            pool.start().result(3)
        self.assertIn('no checkpoint', pool.failure)

    def test_shutdown_rejects_queued_work_and_waits_for_running_job(self):
        pool = self.pool([MemoryReplica()])
        entered, release = threading.Event(), threading.Event()
        def block():
            entered.set()
            release.wait(3)
        running = pool.submit(block, 5)
        self.assertTrue(entered.wait(2))
        queued = pool.submit(lambda: self.fail('queued job ran during shutdown'), 5)
        closing = threading.Thread(target=pool.close)
        closing.start()
        try:
            with self.assertRaises(ServiceError) as raised:
                queued.result(2)
            self.assertEqual(raised.exception.code, 'backend_not_ready')
            self.assertFalse(running.done())
            self.assertTrue(closing.is_alive())
        finally:
            release.set()
            closing.join(3)
        self.assertFalse(closing.is_alive())
        self.assertIsNone(running.result(1))


class ProcessTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.config = self.root / 'config.yaml'
        self.config.write_text('paths:\n    data_dir: data\n    curobo: c\n    graspgenx: g\n    gloria_source: m\n')

    def test_spawn_visibility_transport_and_record_mutations(self):
        replicas = [Replica(device, load_paths(self.config), Runtime(device=7), self.root,
            SpawnBackend, SpawnSam3) for device in ('2', '5')]
        for replica in replicas:
            self.addCleanup(replica.close)
            replica.initialize()
        probes = [r.invoke('backend', 'probe') for r in replicas]
        self.assertEqual([p[1:] for p in probes], [('2', 0), ('5', 0)])
        self.assertEqual(len({os.getpid(), *(p[0] for p in probes)}), 3)
        for replica in replicas:
            self.assertTrue(replica.metadata['ready'])
            self.assertEqual(replica.metadata['sam3_versions'], {'sam3': 'test'})
        record = {'kinematics_id': 'a'}
        replicas[0].invoke('backend', 'prepare', record)
        self.assertTrue(record['collision_ready'])
        self.assertEqual(replicas[0].metadata['cached_kinematics'], ['a'])
        self.assertEqual(replicas[1].metadata['cached_kinematics'], [])
        with self.assertRaises(ServiceError) as raised:
            replicas[0].invoke('backend', 'reject')
        self.assertEqual((raised.exception.code, raised.exception.status), ('malformed_input', 422))
        self.assertEqual(replicas[0].invoke('backend', 'probe'), probes[0])
        with self.assertRaisesRegex(RuntimeError, 'test fatal error'):
            replicas[0].invoke('backend', 'crash')

    def test_http_registration_and_ik_route_to_prepared_gpu(self):
        with patch.dict(os.environ, {'CUDA_AVAILABLE_DEVICES': '0,1', 'CUDA_VISIBLE_DEVICES': '0,1'}):
            app = create_app(self.config, SpawnBackend, SpawnSam3)
        with TestClient(app) as client:
            app.state.startup.result(15)
            health = client.get('/health/ready').json()
            self.assertTrue(health['ready'])
            self.assertTrue(health['backends']['sam3'])
            self.assertEqual(len(health['devices']), 2)
            (self.root / 'robot.urdf').write_text('<robot name="test"><link name="base"/>'
                '<link name="tool"/><joint name="j" type="revolute"><parent link="base"/>'
                '<child link="tool"/><axis xyz="0 0 1"/>'
                '<limit lower="-2" upper="2" effort="1" velocity="1"/></joint></robot>')
            response = client.post('/v1/kinematics', json={
                'asset_root': str(self.root), 'urdf': 'robot.urdf', 'base_link': 'base',
                'tool_link': 'tool', 'gripper_id': 'gloria_m', 'active_joints': ['j'],
                'default_joints': {'j': 0}})
            self.assertEqual(response.status_code, 202, response.text)
            identity = response.json()['kinematics_id']
            for _ in range(100):
                record = client.get('/v1/kinematics/' + identity).json()
                if record['status'] == 'ready':
                    break
                time.sleep(.01)
            self.assertEqual(record['status'], 'ready')
            self.assertTrue(record['collision_ready'])
            for _ in range(3):
                response = client.post('/v1/ik', json={'kinematics_id': identity,
                    'gripper_id': 'gloria_m', 'current_joints': {'j': 0}, 'targets': [{}]})
                self.assertEqual(response.status_code, 200, response.text)
            devices = client.get('/health/ready').json()['devices']
            self.assertEqual(sum(identity in d['cached_kinematics'] for d in devices), 1)
        self.assertTrue(all(not replica.process.is_alive() for replica in app.state.worker.replicas))
