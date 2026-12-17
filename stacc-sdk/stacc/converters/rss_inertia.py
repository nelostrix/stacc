"""Physical checks for explicitly authored rigid-body inertia tensors."""
import math


def valid_rigid_inertia(tensor):
    """Require a positive-definite tensor with physically possible moments.

    Tensor order is xx, yy, zz, xy, xz, yz. Scaling makes the determinant
    checks independent of the magnitude of the authored units.
    """
    try:
        values = tuple(float(v) for v in tensor)
    except (TypeError, ValueError, OverflowError):
        return False
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        return False
    scale = max(map(abs, values))
    if scale == 0:
        return False
    a, b, c, x, y, z = (v / scale for v in values)
    determinant = a*b*c + 2*x*y*z - a*z*z - b*y*y - c*x*x
    if a <= 0 or a*b - x*x <= 0 or determinant <= 0:
        return False
    # The second-moment matrix tr(I)/2 * identity - I must be
    # positive semidefinite. Check all principal minors, allowing rounding.
    u, v, w = (b+c-a)/2, (a+c-b)/2, (a+b-c)/2
    eps = 1e-12
    return (min(u, v, w) >= -eps and
            min(u*v-x*x, u*w-y*y, v*w-z*z) >= -eps and
            u*v*w - 2*x*y*z - u*z*z - v*y*y - w*x*x >= -eps)
