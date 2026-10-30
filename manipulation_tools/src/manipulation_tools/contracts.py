"""GPU-independent v1 wire contracts. Distances are metres; angles radians."""
from typing import Annotated, Literal
from pydantic import BaseModel, ConfigDict, Field, model_validator
import math

Finite = Annotated[float, Field(allow_inf_nan=False)]
FilePath = Annotated[str, Field(min_length=1, max_length=4096)]
Name = Annotated[str, Field(min_length=1, max_length=128, pattern=r'^[A-Za-z0-9_.:/-]+$')]
GripperID = Annotated[str, Field(min_length=1, max_length=128, pattern=r'^[A-Za-z0-9_][A-Za-z0-9_.-]*$')]


class Contract(BaseModel):
    model_config = ConfigDict(extra='forbid', validate_default=True)


class Pose(Contract):
    position: tuple[Finite, Finite, Finite] = (0., 0., 0.)
    quaternion_wxyz: tuple[Finite, Finite, Finite, Finite] = (1., 0., 0., 0.)

    @model_validator(mode='after')
    def unit_quaternion(self):
        norm = math.sqrt(sum(x*x for x in self.quaternion_wxyz))
        if abs(norm - 1) > 1e-3:
            raise ValueError('quaternion norm must be within 0.001 of one')
        self.quaternion_wxyz = tuple(x/norm for x in self.quaternion_wxyz)
        return self


class RegisterFile(Contract):
    config_path: FilePath


class Register(Contract):
    asset_root: FilePath
    urdf: FilePath
    base_link: Name
    tool_link: Name
    gripper_id: GripperID
    active_joints: list[Name] = Field(min_length=1, max_length=32)
    locked_joints: dict[Name, Finite] = Field(default_factory=dict)
    default_joints: dict[Name, Finite]
    tool_from_grasp: Pose = Field(default_factory=Pose)
    collision_exclusions: list[tuple[Name, Name]] = Field(default_factory=list, max_length=512)

    @model_validator(mode='after')
    def joints(self):
        if len(set(self.active_joints)) != len(self.active_joints):
            raise ValueError('duplicate joints')
        if set(self.default_joints) != set(self.active_joints):
            raise ValueError('default_joints must name exactly the active joints')
        if set(self.active_joints) & self.locked_joints.keys():
            raise ValueError('active and locked joints overlap')
        return self


class Obstacle(Contract):
    name: Name
    kind: Literal['box', 'sphere', 'mesh']
    pose: Pose = Field(default_factory=Pose)
    dimensions: tuple[Finite, Finite, Finite] | None = None
    radius: Annotated[float, Field(gt=0, le=100, allow_inf_nan=False)] | None = None
    asset_root: FilePath | None = None
    mesh: FilePath | None = None

    @model_validator(mode='after')
    def geometry(self):
        if self.kind == 'box' and (self.dimensions is None or any(x <= 0 or x > 100 for x in self.dimensions)):
            raise ValueError('box requires positive full dimensions <=100m')
        if self.kind == 'sphere' and self.radius is None:
            raise ValueError('sphere requires radius')
        if self.kind == 'mesh' and (self.asset_root is None or self.mesh is None):
            raise ValueError('mesh requires asset_root and root-relative mesh')
        if self.kind != 'mesh' and (self.mesh is not None or self.asset_root is not None):
            raise ValueError('asset fields only apply to meshes')
        return self


class SceneRequest(Contract):
    session_id: Name
    frame_id: Literal['world'] = 'world'
    obstacles: list[Obstacle] = Field(max_length=128)
    ttl_seconds: int = Field(default=3600, ge=60, le=86400)

    @model_validator(mode='after')
    def names(self):
        if len({o.name for o in self.obstacles}) != len(self.obstacles):
            raise ValueError('obstacle names must be unique')
        return self


class Operation(Contract):
    seed: Annotated[int, Field(strict=True, ge=0, le=4294967295)] | None = None
    deadline_seconds: Annotated[float, Field(gt=0, le=300, allow_inf_nan=False)] = 120


class Sam3Input(Operation):
    image: str = Field(min_length=1, description='Base64-encoded PNG or JPEG bytes (no data URL prefix)')
    confidence_threshold: Annotated[float, Field(ge=0, le=1, allow_inf_nan=False)] = 0.5
    max_objects: int = Field(default=32, ge=1, le=100)


class Sam3Request(Sam3Input):
    text: str = Field(min_length=1, max_length=512)

    @model_validator(mode='after')
    def nonempty_text(self):
        self.text = self.text.strip()
        if not self.text:
            raise ValueError('text must not be blank')
        return self


class Sam3BatchRequest(Operation):
    image: str | None = Field(default=None, min_length=1)
    images: list[Annotated[str, Field(min_length=1)]] | None = Field(default=None, min_length=1, max_length=4)
    texts: list[Annotated[str, Field(min_length=1, max_length=512)]] = Field(min_length=1, max_length=4)
    confidence_threshold: Annotated[float, Field(ge=0, le=1, allow_inf_nan=False)] = 0.5
    max_objects: int = Field(default=32, ge=1, le=100)

    @model_validator(mode='after')
    def nonempty_texts(self):
        if (self.image is None) == (self.images is None):
            raise ValueError('provide exactly one of image or images')
        self.texts = [text.strip() for text in self.texts]
        if any(not text for text in self.texts):
            raise ValueError('texts must not contain blank prompts')
        return self


class Grasps(Operation):
    gripper_id: GripperID
    frame_id: Name = 'object'
    points: list[tuple[Finite, Finite, Finite]] = Field(min_length=32, max_length=16384)
    num_grasps: int = Field(default=32, ge=1, le=128)
    top_k: int = Field(default=16, ge=1, le=64)
    filter_collisions: bool = False
    scene_pc: list[tuple[Finite, Finite, Finite]] | None = Field(default=None, max_length=16384)
    collision_threshold: float = Field(default=0.02, gt=0, le=0.1, allow_inf_nan=False)

    @model_validator(mode='after')
    def collision_scene(self):
        if self.filter_collisions and self.scene_pc is None:
            raise ValueError('filter_collisions requires scene_pc in the object point-cloud frame')
        return self


class IK(Operation):
    kinematics_id: Name
    gripper_id: GripperID
    frame_id: Literal['world'] = 'world'
    targets: list[Pose] = Field(min_length=1, max_length=64)
    current_joints: dict[Name, Finite]
    world_from_base: Pose = Field(default_factory=Pose)
    scene_id: Name | None = None
    session_id: Name | None = None
    contact_policy: Literal['forbid_all'] = 'forbid_all'
    return_best_effort: bool = False
    position_tolerance_m: Annotated[float, Field(ge=0, allow_inf_nan=False)] = .005
    rotation_tolerance_rad: Annotated[float, Field(ge=0, allow_inf_nan=False)] = .05

    @model_validator(mode='after')
    def scene_owner(self):
        if self.scene_id and not self.session_id:
            raise ValueError('scene_id requires session_id')
        return self


class Reachable(Grasps):
    kinematics_id: Name
    current_joints: dict[Name, Finite]
    world_from_base: Pose = Field(default_factory=Pose)
    world_from_object: Pose = Field(default_factory=Pose)
    scene_id: Name
    session_id: Name
    contact_policy: Literal['forbid_all'] = 'forbid_all'


class Trajectory(Operation):
    cartesian: bool = False
    kinematics_id: Name
    gripper_id: GripperID
    frame_id: Literal['world'] = 'world'
    current_joints: dict[Name, Finite]
    current_pose: Pose | None = None
    final_pose: Pose
    approach_pose: Pose | None = None
    continuation_poses: list[Pose] | None = Field(default=None, min_length=1, max_length=8)
    world_from_base: Pose = Field(default_factory=Pose)
    scene_id: Name | None = None
    session_id: Name | None = None
    control_frequency: Annotated[float, Field(ge=1e-6, le=1000, allow_inf_nan=False)] = 10.
    chunks: int = Field(default=16, ge=1, le=4096)
    max_joint_angle_target_change: Annotated[float, Field(ge=1e-6, le=100, allow_inf_nan=False)] = 2.
    contact_policy: Literal['forbid_all'] = 'forbid_all'

    @model_validator(mode='after')
    def scene_owner(self):
        if self.scene_id and not self.session_id:
            raise ValueError('scene_id requires session_id')
        return self


class TrajectoryBatch(Trajectory):
    final_pose: None = None
    approach_pose: None = None
    continuation_poses: None = None
    final_poses: list[Pose] = Field(min_length=1, max_length=64)
    approach_poses: list[Pose] | None = Field(default=None, min_length=1, max_length=64)
    continuation_pose_sequences: list[list[Pose]] | None = Field(default=None, min_length=1, max_length=64)

    @model_validator(mode='after')
    def matching_approaches(self):
        if self.approach_poses is not None and len(self.approach_poses) != len(self.final_poses):
            raise ValueError('approach_poses must match final_poses')
        if self.continuation_pose_sequences is not None:
            if len(self.continuation_pose_sequences) != len(self.final_poses):
                raise ValueError('continuation_pose_sequences must match final_poses')
            if any(not 1 <= len(sequence) <= 8 for sequence in self.continuation_pose_sequences):
                raise ValueError('each continuation sequence must contain 1 to 8 poses')
        return self


class Response(BaseModel):
    model_config = ConfigDict(extra='allow')
    request_id: str
    versions: dict[str, str]


class Grasp(Contract):
    pose: Pose
    confidence: Finite
    collision_status: Literal['unchecked', 'observed_clear']


class GraspResponse(Response):
    gripper_id: str
    gripper_version: str
    frame_id: str
    grasps: list[Grasp]


class SegmentedObject(Contract):
    score: Annotated[float, Field(ge=0, le=1, allow_inf_nan=False)]
    box: tuple[Finite, Finite, Finite, Finite]
    mask: str


class Sam3Segmentation(Contract):
    width: int
    height: int
    text: str
    box_format: Literal['xyxy_pixels'] = 'xyxy_pixels'
    mask_format: Literal['png_base64'] = 'png_base64'
    objects: list[SegmentedObject]


class Sam3Response(Sam3Segmentation, Response):
    elapsed_seconds: Finite


class IndexedSam3Segmentation(Sam3Segmentation):
    index: int
    image_index: int | None = None
    text_index: int | None = None


class Sam3BatchResponse(Response):
    results: list[IndexedSam3Segmentation]
    elapsed_seconds: Finite


class IKCandidate(Contract):
    joints: dict[str, Finite]
    pose_world: Pose
    position_error_m: Finite
    rotation_error_rad: Finite
    feasible: bool
    collision_status: Literal['unchecked', 'clear', 'no_valid_solution']


class Solution(Contract):
    index: int
    success: bool
    joints: dict[str, Finite] | None
    position_error_m: Finite
    rotation_error_rad: Finite
    collision_status: Literal['unchecked', 'clear', 'no_valid_solution']
    self_collision_check: Literal['enabled', 'disabled']
    collision_geometry: dict | None
    best_effort: IKCandidate | None = None


class IKResponse(Response):
    kinematics_id: str
    kinematics_version: str
    gripper_id: str
    gripper_version: str
    source_fingerprint: str
    solutions: list[Solution]
    scene_id: str | None
    scene_revision: str | None
    elapsed_seconds: Finite


class TrajectoryResponse(Response):
    failure_reason: str | None = None
    kinematics_id: str
    kinematics_version: str
    gripper_id: str
    gripper_version: str
    source_fingerprint: str
    success: bool
    action_chunk: list[dict[str, Finite]]
    control_frequency: Finite
    max_joint_angle_target_change: Finite
    total_steps: int
    truncated: bool
    duration_seconds: Finite
    collision_status: Literal['clear', 'unchecked', 'no_valid_solution']
    self_collision_check: Literal['enabled', 'disabled']
    collision_geometry: dict | None
    scene_id: str | None
    scene_revision: str | None
    elapsed_seconds: Finite


class IndexedTrajectoryResponse(TrajectoryResponse):
    index: int


class TrajectoryBatchResponse(Response):
    trajectories: list[IndexedTrajectoryResponse]
    elapsed_seconds: Finite
