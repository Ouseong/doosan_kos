"""Known-ingot plane/edge inverse sensor baseline. Offline, never sends motion.
Fits the existing finite rectangular-face + edge coverage model, not a GPIS mesh.
Requires a known near long edge and the existing limited-angle grasp convention.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

if __package__:
    from .sensor import observe, rotation, PINS, ANGLE_NAMES
else:
    from sensor import observe, rotation, PINS, ANGLE_NAMES

NAMES = ANGLE_NAMES + ['along_edge_y', 'inward_z', 'normal_offset']
LOW = np.array([-75., -10., -10., -148.5, -8., -.4])
HIGH = np.array([75., 10., 10., 148.5, 20., .4])
LIMIT = np.array([15., 5., 5., 20., 5., .4])


def validate(record):
    for key, value in [('profile', 'server_long_edge'), ('pin_order', 'z_ascending_y_ascending'),
                       ('gap_definition', 'reference_jaw_gap_mm_extension_12.5')]:
        if record.get(key) != value:
            raise ValueError('Expected '+key+'='+value)
    l = np.asarray(record['left_depth_mm'], float)
    r = np.asarray(record['right_depth_mm'], float)
    gap = float(record['gap_mm'])
    if l.shape != (25,) or r.shape != (25,):
        raise ValueError('Expected 25 pins per side')
    d = np.r_[l, r]
    if not np.isfinite(np.r_[d, gap]).all() or np.any((d < 0) | (d > 12.5)) or not 25 <= gap <= 30.5:
        raise ValueError('Invalid depths or unsupported reference gap (25..30.5 mm)')
    return d, gap


def predict_depths(parameters, gap, blur=1.):
    """q is projected G origin in near-edge O coordinates. Normal offset is nuisance."""
    R = rotation(parameters[:3])
    edge = -R @ np.r_[0., parameters[3:5]] + R[:, 0] * parameters[5]
    return observe(parameters[:3], edge[None, 1:], gap, x_offset=edge[0],
                   blur=blur, profile='server_long_edge')[0]


def contact_points(record):
    """Free pin tips + measured travel. Edge pad deformation makes these approximate."""
    d, gap = validate(record)
    free = (gap - 25.) / 2
    return np.concatenate([np.c_[-free-d[:25], PINS], np.c_[free+d[25:], PINS]])[d > .6]


def plane_seed(d, gap):
    # Each fully covered face obeys x = a*y+b*z+c_side. Robust fit is only an initial guess.
    active = d > .6
    if active.sum() < 8:
        return np.zeros(2)
    yz = np.tile(PINS, (2, 1))
    side = np.repeat([-1., 1.], 25)
    x = side * ((gap-25.)/2+d)
    A = np.c_[yz, np.ones(50), side]
    coef = np.linalg.lstsq(A[active], x[active], rcond=None)[0]
    fit = least_squares(lambda c: A[active]@c-x[active], coef, loss='soft_l1', f_scale=.15)
    normal = np.r_[1., -fit.x[:2]]
    normal /= np.linalg.norm(normal)
    beta = np.degrees(np.arctan2(-normal[2], normal[0]))
    gamma = np.degrees(np.arcsin(normal[1]))
    return np.clip([beta, gamma], -9.5, 9.5)


class GeometricPose:
    """Multi-start bounded fit with conservative ambiguity rejection.
    Heuristic uncertainty is NOT a calibrated probability or accuracy guarantee.
    """
    def estimate(self, record):
        if 'frames' in record:
            if (record.get('motion_basis') != 'fixture_known_plate_y' or
                    record.get('object_fixed') is not True or record.get('orientation_held_fixed') is not True):
                raise ValueError('Sequence requires fixed object, fixed orientation and known fixture plate-y axis')
            frames = record['frames']
            if not 1 <= len(frames) <= 7:
                raise ValueError('Expected 1..7 probes')
            contacts, offsets = [], []
            for i, frame in enumerate(frames):
                delta = np.asarray(frame['delta_plate_yz_mm'], float)
                if frame.get('probe_id') != i or delta.shape != (2,) or not np.isfinite(delta).all():
                    raise ValueError('Invalid probe id or displacement')
                if (i == 0 and not np.allclose(delta, 0)) or abs(delta[0]) > 150 or abs(delta[1]) > 20:
                    raise ValueError('Displacement must be relative to first probe within 150/20 mm')
                if any(np.allclose(delta, old) for old in offsets):
                    raise ValueError('Duplicate probe location')
                contacts.append(frame['contact']); offsets.append(delta)
        else:
            contacts, offsets = [record], [np.zeros(2)]
        measurements = [validate(c) for c in contacts]
        d, gap = measurements[0]
        observed = np.concatenate([v[0] for v in measurements])
        def forward(v):
            return np.concatenate([predict_depths(v+np.r_[np.zeros(3),delta,0.], g)
                                   for (_, g), delta in zip(measurements, offsets)])
        count = int(np.count_nonzero((d[:25]+d[25:])/2 > .6))
        base = dict(model_version='known-ingot-plane-edge-v1', synthetic_only=True,
                    real_world_validated=False, robot_command_issued=False,
                    geometry_mm={'thickness': 10, 'long_edge': 297, 'inward': 105},
                    position_definition='Projection of G origin in O, measured from known near long-edge midpoint',
                    assumptions=['known near long edge', 'psi +/-75, beta/gamma +/-10 degrees',
                                 'rigid rectangular ingot', 'synthetic edge coverage blur 1 mm'],
                    uncertainty_note='Local sensitivity and multistart ambiguity heuristic; NOT calibrated confidence.',
                    contact_count=count, probes_used=len(contacts),
                    position_reference='FIRST probe', motion_commands_enabled=False)
        if np.count_nonzero(observed > .6) < 10 or any(np.count_nonzero(v[0] >= 12.4) > 2 for v in measurements):
            return dict(base, status='abstain', angles_deg=None, position_mm=None,
                        T_G_plate_center_mm=None, reasons=['insufficient_contact_or_saturation'])
        bg = plane_seed(d, gap)
        solutions = []
        # Discrete pin gaps create flat objective regions. Coarse search prevents
        # claiming a failed local optimizer is the best geometric explanation.
        import itertools
        grid = np.array(list(itertools.product(np.arange(-70., 71., 5.),
                           np.r_[-147., np.arange(-144., 145., 6.), 147.],
                           np.arange(-6., 19., 3.))))
        aa = np.c_[grid[:, 0], np.tile(bg, (len(grid), 1))]
        RR = rotation(aa)
        coarse_parts = []
        for (_, g), delta in zip(measurements, offsets):
            edge = -np.einsum('nij,nj->ni', RR, np.c_[np.zeros(len(grid)), grid[:, 1:]+delta])
            coarse_parts.append(observe(aa, edge[:, 1:], g, x_offset=edge[:, 0], profile='server_long_edge'))
        coarse = np.concatenate(coarse_parts, axis=1)
        coarse_mse = np.mean((coarse-observed)**2, axis=1)
        order = np.argsort(coarse_mse)
        starts = []
        for idx in order:
            start = np.r_[aa[idx], grid[idx, 1:], 0.]
            if any(np.linalg.norm((start-old)/[10,5,5,20,3,.2]) < 1 for old in starts):
                continue
            starts.append(start)
            if len(starts) == 20:
                break
        for start in starts:
            fit = least_squares(lambda v: forward(v)-observed, start,
                                bounds=(LOW, HIGH), x_scale=[30, 5, 5, 100, 10, .2],
                                loss='soft_l1', f_scale=.15, max_nfev=150)
            mse = np.mean((forward(fit.x)-observed)**2)
            solutions.append((mse, fit.x))
        # A local rectangular corner can exchange its long/short edge roles.
        # Explicit 90-degree alternatives prevent a coarse search from hiding this symmetry.
        for _, seed in list(solutions):
            for sign in [-1, 1]:
                alt = seed.copy()
                alt[0] += sign*90
                alt[3] = sign*(seed[4]-148.5)
                alt[4] = 148.5-sign*seed[3]
                if np.any(alt <= LOW) or np.any(alt >= HIGH):
                    continue
                fit = least_squares(lambda v: forward(v)-observed, alt, bounds=(LOW,HIGH),
                                    x_scale=[30,5,5,100,10,.2], loss='soft_l1', f_scale=.15, max_nfev=100)
                solutions.append((np.mean((forward(fit.x)-observed)**2),fit.x))
        solutions.sort(key=lambda x: x[0])
        mse, p = solutions[0]
        # Unweighted finite differences: expose unobservable translations along a flat edge.
        steps = np.array([.1, .05, .05, .5, .1, .01])
        J = np.column_stack([(forward(p+np.eye(6)[i]*s)-
                              forward(p-np.eye(6)[i]*s))/(2*s)
                             for i, s in enumerate(steps)])
        _, singular, vt = np.linalg.svd(J, full_matrices=False)
        good = singular > 1e-5
        variance = np.sum((vt[good].T / singular[good])**2, axis=1) if good.any() else np.zeros(6)
        half = 2 * max(.15, np.sqrt(mse)) * np.sqrt(variance)
        null = np.sum(vt[~good]**2, axis=0) > .01
        half[null] = np.inf
        alternatives = np.array([v for loss, v in solutions if loss <= mse+.01])
        plausible_grid = coarse_mse <= mse+.01
        if plausible_grid.any():
            alternatives = np.r_[alternatives, np.c_[aa[plausible_grid], grid[plausible_grid, 1:], np.zeros(plausible_grid.sum())]]
        spread = np.max(np.abs(alternatives-p), axis=0)
        half = np.maximum(half, spread)
        valid = (half <= LIMIT) & (p > LOW+.001) & (p < HIGH-.001)
        reasons = []
        if np.sqrt(mse) > .5:
            valid[:] = False
            reasons.append('sensor_model_residual_too_large')
        for i in range(5):
            if not valid[i]:
                reasons.append(NAMES[i]+'_unobservable_or_ambiguous')
        angles = dict(zip(ANGLE_NAMES, p[:3].tolist())) if valid[:3].all() else None
        position = {NAMES[i]: float(p[i]) if valid[i] else None for i in [3, 4]}
        T = None
        if valid.all():
            R = rotation(p[:3]); t = R @ np.array([p[5], -p[3], 52.5-p[4]])
            T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; T = T.tolist()
        return dict(base, status='estimate' if valid[:5].all() else 'partial' if valid[:5].any() else 'abstain',
                    angles_deg=angles, position_mm=position, T_G_plate_center_mm=T,
                    candidate_angles_deg=dict(zip(ANGLE_NAMES, p[:3].tolist())),
                    candidate_position_mm={NAMES[i]: float(p[i]) for i in [3, 4]},
                    parameter_accepted=dict(zip(NAMES, valid.tolist())),
                    heuristic_halfwidth={k:float(v) if np.isfinite(v) else None for k,v in zip(NAMES,half)},
                    residual_rmse_mm=float(np.sqrt(mse)), reasons=reasons,
                    contact_points_G_mm=contact_points(contacts[0]).tolist(),
                    surface_note='Approximate measured pin tips only; full box is a known-shape fit, not reconstructed unseen surface.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        result = GeometricPose().estimate(json.loads(args.input.read_text()))
    except (ValueError, KeyError, TypeError) as e:
        result = dict(status='abstain', angles_deg=None, position_mm=None, T_G_plate_center_mm=None,
                      robot_command_issued=False, reasons=[str(e)])
    text = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(text+'\n')
    print(text)


if __name__ == '__main__':
    main()
