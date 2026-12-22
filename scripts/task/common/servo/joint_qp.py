"""Small dense strictly convex QP for a joint jog, with inequality constraints."""
import numpy as np


def constrained_jog(design, goal, lower, upper, normals, limits):
    """Minimize ||design @ jog - goal||² with a box and normals @ jog <= limits.

    Dual active set. A violated plane enters with zero multiplier. Advance
    towards its equality while maintaining existing active equalities, dropping
    a constraint when its multiplier reaches zero. Do not return a partial step.
    """
    eye = np.eye(len(lower))
    a = np.vstack((eye, -eye, normals)) if len(normals) else np.vstack((eye, -eye))
    b = np.concatenate((upper, -lower, limits))
    if (not np.isfinite(a).all() or not np.isfinite(b).all() or
            not np.isfinite(design).all() or not np.isfinite(goal).all() or
            np.any(lower > upper)):
        raise ValueError('无效关节约束')
    h = design.T @ design
    x = np.linalg.solve(h, design.T @ goal)
    if np.all(a @ x <= b+1e-10):
        return x, 0
    # Scale each constraint in the Hessian metric to avoid mixing pixels,
    # radians and metres in the choice of the blocking plane.
    inverse = np.linalg.inv(h)
    lengths = np.sqrt(np.maximum(1e-24, np.einsum('ij,ij->i', a @ inverse, a)))
    c = a/lengths[:, None]
    d = b/lengths
    directions = c @ inverse
    active, dual = [], np.empty(0)
    entering = None
    for iteration in range(1, 41):
        if entering is None:
            residual = c @ x-d
            entering = int(np.argmax(residual))
            if residual[entering] <= 1e-11:
                if np.isfinite(x).all() and np.all(a @ x <= b+1e-8):
                    return x, iteration
                break
            amount = 0.
        direction = directions[entering]
        drop = full = np.inf
        if active:
            old = c[active]
            projected = directions[active]
            change = np.linalg.solve(old @ projected.T, old @ direction)
            direction = direction-change @ projected
            ratios = np.divide(dual, change, out=np.full_like(dual, np.inf), where=change > 1e-11)
            index = int(np.argmin(ratios))
            drop = max(0., ratios[index])
        response = c[entering] @ direction
        if response > 1e-12:
            full = max(0., (c[entering] @ x-d[entering])/response)
        step = min(drop, full)
        if not np.isfinite(step):
            break
        x -= step*direction
        amount += step
        if active:
            dual -= step*change
        if drop < full:
            active.pop(index)
            dual = np.delete(dual, index)
        else:
            active.append(entering)
            dual = np.append(dual, amount)
            entering = None
    raise ValueError('关节约束不可行或未收敛')
