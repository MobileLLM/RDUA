"""World-frame voxel averaging shared by perception tools."""

import numpy as np

from ..geometry import rotation


def fuse_clouds(clouds, voxel_size):
    points = np.concatenate([
        np.asarray(cloud["points"]) @ rotation(cloud["world_from_object"]["quaternion_wxyz"]).T
        + cloud["world_from_object"]["position"] for cloud in clouds
    ])
    _, indices, counts = np.unique(np.floor(points / voxel_size).astype(np.int64),
                                   axis=0, return_inverse=True, return_counts=True)
    fused = np.zeros((len(counts), 3))
    np.add.at(fused, indices, points)
    return fused / counts[:, None]
