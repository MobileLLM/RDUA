"""Request-local reseeding for serialized GPU workers (not a determinism guarantee)."""


def seed_randomness(seed):
    if seed is None:
        return
    import random
    import numpy as np
    import torch

    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
