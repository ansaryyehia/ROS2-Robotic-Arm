"""Position kinematics for the Lab 3 URDF (metres, radians).

Frame: base_link; TCP: tool_tip. The gripper joint is independent of TCP.
IK uses analytical planar solutions and a discrete search of free tool pitch.
This module does not plan collision-free paths or enforce tool orientation.
"""
import math

BASE = 0.071
L1 = 0.100
L2 = 0.128
L3 = 0.070
LE = 0.110
H = BASE + L1
JOINT_NAMES = ('joint1', 'joint2', 'joint3', 'joint4')
LIMIT = math.pi / 2


def _values(values, count):
    values = tuple(float(v) for v in values)
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f'Expected {count} finite numbers')
    return values


def forward_kinematics(q):
    """Return TCP (x, y, z) in metres for four arm angles in radians."""
    q1, q2, q3, q4 = _values(q, 4)
    a, b, c = q2, q2 + q3, q2 + q3 + q4
    r = L2*math.sin(a) + L3*math.sin(b) + LE*math.sin(c)
    z = H + L2*math.cos(a) + L3*math.cos(b) + LE*math.cos(c)
    return r*math.cos(q1), r*math.sin(q1), z


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def inverse_kinematics(x, y, z, current=None):
    """Return four joint angles or raise ValueError if no solution is found.

    Position only. Both elbow branches and signed radial directions are
    searched. Prefer nonsingular solutions near the current configuration.
    At singular targets (e.g. home) use a valid singular solution if needed.
    """
    x, y, z = _values((x, y, z), 3)
    ref = _values(current if current is not None else (0, 0, 0, 0), 4)
    rho = math.hypot(x, y)
    if math.hypot(rho, z-H) > L2+L3+LE+1e-9:
        raise ValueError('Target outside maximum reach')
    if rho < 1e-10:
        bases = [(max(-LIMIT, min(LIMIT, ref[0])), 0.0)]
    else:
        base = math.atan2(y, x)
        bases = [(base, rho), (_wrap(base+math.pi), -rho)]

    # A 0.25 degree pitch search, plus the reference pitch.
    pitches = [sum(ref[1:]), 0.0]
    pitches += [math.radians(k/4) for k in range(-1080, 1081)]
    best = None
    best_score = None
    for q1, r in bases:
        if abs(q1) > LIMIT + 1e-8:
            continue
        for phi in pitches:
            rw = r - LE*math.sin(phi)
            zw = z - H - LE*math.cos(phi)
            d = (rw*rw+zw*zw-L2*L2-L3*L3)/(2*L2*L3)
            if abs(d) > 1+1e-9:
                continue
            elbow = math.acos(max(-1.0, min(1.0, d)))
            for q3 in (elbow, -elbow):
                q2 = _wrap(math.atan2(rw, zw) - math.atan2(L3*math.sin(q3), L2+L3*math.cos(q3)))
                q4 = phi-q2-q3
                q = (q1, q2, q3, q4)
                if any(abs(v) > LIMIT+1e-8 for v in q):
                    continue
                q = tuple(max(-LIMIT, min(LIMIT, v)) for v in q)
                if math.dist(forward_kinematics(q), (x,y,z)) > 1e-7:
                    continue
                # Position Jacobian loses rank at the base axis or when
                # all three pitch links are collinear. Penalize these.
                singular = rho < 1e-6 or (abs(math.sin(q3)) < 1e-4 and abs(math.sin(q4)) < 1e-4)
                score = (int(singular), sum((a-b)**2 for a,b in zip(q,ref)))
                if best_score is None or score < best_score:
                    best, best_score = q, score
    if best is None:
        raise ValueError('No IK solution found within joint limits at this pitch resolution')
    return best


def self_test():
    import random
    home = forward_kinematics((0,0,0,0))
    assert math.dist(home, (0,0,0.479)) < 1e-12
    print('Home position:', tuple(round(v,6) for v in home), 'm')
    for name, target in [('Pick', (0.1,0.0,0.2)), ('Drop', (0.2,0.1,0.05))]:
        q = inverse_kinematics(*target)
        error = 1000*math.dist(forward_kinematics(q),target)
        assert error < 0.001
        print(f'{name} IK (rad):', [round(v,6) for v in q])
        print(f'{name} FK error: {error:.6f} mm')
    rng = random.Random(42)
    for _ in range(100):
        q = tuple(rng.uniform(-1.5,1.5) for _ in range(4))
        target = forward_kinematics(q)
        result = inverse_kinematics(*target)
        assert math.dist(forward_kinematics(result),target) < 1e-7
    print('100 FK -> IK -> FK round-trip tests passed.')
    try:
        inverse_kinematics(1,0,0.2)
    except ValueError:
        print('Unreachable target rejected correctly.')
    else:
        raise AssertionError('Unreachable target accepted')
    print('ALL KINEMATICS TESTS PASSED')


if __name__ == '__main__':
    self_test()
