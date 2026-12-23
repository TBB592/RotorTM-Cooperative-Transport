"""Opt-in three-line allocation solver for week 5 validation.

Same strictly convex bounded least squares as Team.refine, including its
identity regularizer. No saturation after the fact. Keep the original
enumerator as a fallback, without changing its other users.
"""
import numpy as np
from native_inner_force import small_box_least_squares as enumerate_faces


def solve_three(C,y,lo,hi):
    """Return minimizer and number of candidate faces inspected (27 on fallback)."""
    C,y,lo,hi=(np.asarray(a,dtype=float) for a in (C,y,lo,hi))
    if (C.ndim!=2 or C.shape[1]!=3 or y.shape!=(C.shape[0],) or lo.shape!=(3,) or hi.shape!=(3,)
            or not all(np.isfinite(a).all() for a in (C,y,lo,hi)) or (lo>hi).any()):
        raise ValueError('三绳分配参数或边界无效')
    H=C.T@C
    b=C.T@y
    # Guess only. Each proposed face is solved with the same least-squares
    # operation as the enumerator, then certified by the gradient signs.
    try:
        guess=np.linalg.solve(H,b)
    except np.linalg.LinAlgError:
        return enumerate_faces(C,y,lo,hi)[0],27
    lower=guess<lo
    upper=guess>hi
    tol=1.e-11*(1.+np.max(np.abs(b)))
    for iteration in range(1,5):
        fixed=lower|upper
        free=~fixed
        x=np.where(lower,lo,hi)
        if free.any():
            x[free]=np.linalg.lstsq(C[:,free],y-C[:,fixed]@x[fixed],rcond=None)[0]
        below=x<lo
        above=x>hi
        if (below|above).any():
            lower|=below
            upper|=above
            continue
        grad=C.T@(C@x-y)
        if not np.isfinite(grad).all() or (abs(grad[free])>tol).any():
            break
        # At a lower limit the feasible derivative must be nonnegative.
        # When both limits coincide no feasible displacement exists.
        release=(lo!=hi)&((lower&(grad < -tol))|(upper&(grad > tol)))
        if not release.any():
            return x,iteration
        lower&=~release
        upper&=~release
    return enumerate_faces(C,y,lo,hi)[0],27
