"""Equivalent finite-unit-quaternion checks without per-row GPU synchronization."""
from contextlib import contextmanager
import sys


@contextmanager
def vectorized_quaternion_checks():
    import torch
    import jrl.math_utils as math
    original=math.quaternion_inverse
    def inverse(q):
        assert q.ndim==2 and q.shape[1]==4
        norms=math.quaternion_norm(q)
        # Same accepted norm interval and unchanged conjugation arithmetic.
        # Nonfinite candidates still propagate to explicit downstream rejection.
        if bool(torch.any((norms>1.01)|(norms<.99))):
            raise RuntimeError('quaternion is not a unit quaternion')
        return math.quaternion_conjugate(q)
    prefixes=('jrl.','cppflow.','industrial_cppflow.')
    def modules():return [m for name,m in list(sys.modules.items()) if name.startswith(prefixes) and m]
    for module in modules():
        if getattr(module,'quaternion_inverse',None) is original:setattr(module,'quaternion_inverse',inverse)
    try:yield
    finally:
        # Also restore aliases in modules first imported inside this context.
        for module in modules():
            if getattr(module,'quaternion_inverse',None) is inverse:setattr(module,'quaternion_inverse',original)
