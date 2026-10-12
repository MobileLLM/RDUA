"""Local file registrations and cached preparation for the loopback service."""
import hashlib
import json
from pathlib import Path, PurePosixPath
import threading
import time
import xml.etree.ElementTree as ET

from .worker import ServiceError


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def asset_root(name):
    path = Path(name).expanduser()
    if not path.is_absolute() or not path.is_dir():
        raise ServiceError('malformed_input', 'asset_root must be an existing absolute directory')
    return path.resolve()


def relative(root, name):
    root = Path(root).resolve()
    path = PurePosixPath(name)
    if not name or path.is_absolute() or '\\' in name or ':' in name:
        raise ServiceError('malformed_input', 'expected an asset-root-relative path')
    result = (root / name).resolve()
    if not result.is_relative_to(root):
        raise ServiceError('malformed_input', 'path escapes asset_root')
    return root / name


def file_hash(path):
    try:
        with path.open('rb') as stream:
            result = hashlib.sha256()
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                result.update(chunk)
            return result.hexdigest()
    except OSError as exc:
        raise ServiceError('malformed_input', f'Cannot read asset: {path}') from exc


def load_robot_file(name):
    import yaml
    from pydantic import ValidationError
    from manipulation_tools.contracts import Register

    path = Path(name).expanduser()
    if not path.is_absolute():
        raise ServiceError('malformed_input', 'config_path must be absolute')
    try:
        document = yaml.safe_load(path.read_text())
        spec = Register.model_validate(document)
        root = Path(spec.asset_root).expanduser()
        spec.asset_root = str((path.parent / root).resolve())
        return spec
    except (OSError, UnicodeError, yaml.YAMLError, ValidationError) as exc:
        raise ServiceError('malformed_input', f'Invalid robot YAML: {exc}') from exc


class Storage:
    def __init__(self, root, runtime):
        self.root, self.runtime = Path(root), runtime
        self.lock = threading.RLock()
        for name in ('robots', 'scenes'):
            (self.root / name).mkdir(parents=True, exist_ok=True)
        self.robots = {}
        self.scenes = {}
        for path in (self.root/'robots').glob('*/registration.json'):
            record = json.loads(path.read_text())
            if 'source_files' not in record:
                continue  # Legacy uploaded registrations must be registered from YAML.
            if record['status'] in ('queued', 'preparing'):
                record.update(status='failed', diagnostics='preparation interrupted; submit registration again')
            self.robots[record['kinematics_id']] = record
        for path in (self.root/'scenes').glob('*.json'):
            record = json.loads(path.read_text())
            if 'source_files' in record:
                self.scenes[record['scene_id']] = record

    def save_robot(self, record):
        with self.lock:
            root = self.root/'robots'/record['kinematics_id']
            root.mkdir(exist_ok=True)
            temp = root/'registration.tmp'
            temp.write_text(json.dumps(record, indent=4))
            temp.replace(root/'registration.json')

    def verify_sources(self, record):
        roots = ([record['spec']['asset_root']] if 'spec' in record else
                 [obstacle['asset_root'] for obstacle in record['obstacles'] if obstacle['kind'] == 'mesh'])
        for name, expected in record['source_files'].items():
            try:
                if not any(Path(name).resolve().is_relative_to(Path(root)) for root in roots):
                    raise ServiceError('source_changed', 'Asset now resolves outside its root', 409)
                actual = file_hash(Path(name))
            except ServiceError:
                actual = None
            if actual != expected:
                raise ServiceError('source_changed', f'Asset changed or missing: {name}; register the robot or scene again', 409)

    def validate_robot(self, spec):
        root = asset_root(spec.asset_root)
        spec.asset_root = str(root)
        path = relative(root, spec.urdf)
        if not path.is_file():
            raise ServiceError('malformed_input', 'URDF is missing')
        try:
            raw = path.read_bytes()
        except OSError as exc:
            raise ServiceError('malformed_input', f'Cannot read URDF: {path}') from exc
        sources = {str(path): hashlib.sha256(raw).hexdigest()}
        if b'<!DOCTYPE' in raw or b'<!ENTITY' in raw:
            raise ServiceError('malformed_input', 'XML entities are forbidden')
        try:
            xml = ET.fromstring(raw)
        except ET.ParseError as exc:
            raise ServiceError('malformed_input', str(exc)) from exc
        links = {x.get('name') for x in xml.findall('link')}
        joints = {x.get('name'): x for x in xml.findall('joint')}
        if xml.tag != 'robot' or len(links) != len(xml.findall('link')) or len(joints) != len(xml.findall('joint')):
            raise ServiceError('malformed_input', 'invalid robot or duplicate names')
        if spec.base_link not in links or spec.tool_link not in links:
            raise ServiceError('malformed_input', 'unknown base/tool link')
        children, edges, movable, limits = set(), {}, set(), {}
        for name, joint in joints.items():
            kind = joint.get('type')
            if kind not in ('fixed', 'revolute', 'continuous', 'prismatic') or joint.find('mimic') is not None:
                raise ServiceError('unsupported_capability', 'only trees without mimic joints are supported')
            parent, child = joint.find('parent'), joint.find('child')
            if parent is None or child is None:
                raise ServiceError('malformed_input', 'joint requires parent and child')
            a, b = parent.get('link'), child.get('link')
            if a not in links or b not in links or b in children:
                raise ServiceError('malformed_input', 'invalid tree edges')
            children.add(b)
            edges.setdefault(a, []).append(b)
            if kind != 'fixed':
                movable.add(name)
                limit = joint.find('limit')
                try:
                    low, high = (-6.283185307, 6.283185307) if kind == 'continuous' else (float(limit.get('lower')), float(limit.get('upper')))
                    import math
                    if not math.isfinite(low + high) or low >= high:
                        raise ValueError()
                except (AttributeError, ValueError, TypeError):
                    raise ServiceError('malformed_input', f'invalid joint limits: {name}')
                limits[name] = [low, high]
        visited = set()
        def visit(link):
            if link in visited:
                raise ServiceError('malformed_input', 'cyclic URDF')
            visited.add(link)
            for child in edges.get(link, []):
                visit(child)
        visit(spec.base_link)
        if visited != links or spec.base_link in children:
            raise ServiceError('malformed_input', 'base must be root of a connected tree')
        if movable != set(spec.active_joints) | set(spec.locked_joints):
            raise ServiceError('malformed_input', 'declare every movable joint active or locked')
        for name, value in (spec.default_joints | spec.locked_joints).items():
            if not limits[name][0] <= value <= limits[name][1]:
                raise ServiceError('malformed_input', f'joint outside URDF limits: {name}')
        for mesh in xml.iter('mesh'):
            if not mesh.get('filename'):
                raise ServiceError('malformed_input', 'mesh filename required')
            mesh_path = relative(root, str(PurePosixPath(spec.urdf).parent / mesh.get('filename', '')))
            sources[str(mesh_path)] = file_hash(mesh_path)
        for a, b in spec.collision_exclusions:
            if a not in links or b not in links or a == b:
                raise ServiceError('malformed_input', 'invalid collision exclusion')
        return limits, sources

    def robot(self, identity, ready=False):
        with self.lock:
            record = self.robots.get(identity)
            if record is None or record.get('retired'):
                raise ServiceError('unknown_id', 'unknown or retired kinematics ID', 404)
            if ready and record['status'] != 'ready':
                raise ServiceError('backend_not_ready', f"robot is {record['status']}", 503, record['status'] != 'failed')
            if ready:
                self.verify_sources(record)
            return json.loads(json.dumps(record))

    def scene(self, identity, session):
        if identity is None:
            return None
        with self.lock:
            record = self.scenes.get(identity)
            if record is None or record['session_id'] != session or record['expires_at'] <= time.time():
                raise ServiceError('unknown_id', 'unknown, expired, or foreign scene', 404)
            self.verify_sources(record)
            return json.loads(json.dumps(record))

    def add_scene(self, spec):
        sources = {}
        for obstacle in spec.obstacles:
            if obstacle.kind == 'mesh':
                obstacle.asset_root = str(asset_root(obstacle.asset_root))
                path = relative(Path(obstacle.asset_root), obstacle.mesh)
                if path.suffix.lower() not in ('.obj', '.stl', '.ply') or not path.is_file():
                    raise ServiceError('malformed_input', 'expected an existing OBJ/STL/PLY mesh')
                sources[str(path)] = file_hash(path)
        value = spec.model_dump(mode='json')
        value['source_files'] = sources
        identity = 's_' + digest(value)
        with self.lock:
            if identity in self.scenes and self.scenes[identity]['expires_at'] > time.time():
                return self.scenes[identity]
            # Include creation time in identity so recreating expired content is a new revision.
            value['created_at'] = time.time()
            identity = 's_' + digest(value)
            record = value | {'scene_id': identity, 'revision': identity[2:], 'expires_at': time.time() + spec.ttl_seconds}
            self.scenes[identity] = record
            (self.root/'scenes'/f'{identity}.json').write_text(json.dumps(record, indent=4))
            return record

    def expire_scenes(self):
        with self.lock:
            for identity, record in list(self.scenes.items()):
                if record['expires_at'] <= time.time():
                    del self.scenes[identity]
                    (self.root/'scenes'/f'{identity}.json').unlink(missing_ok=True)

