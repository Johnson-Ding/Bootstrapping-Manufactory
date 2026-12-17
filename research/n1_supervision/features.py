import numpy as np

from goal_harness import norm


def find_parts(xyz, rgb, masks):
    from perception import components

    x, y, z = xyz.transpose(2, 0, 1)
    # The short clevis top is orange. Refine the center using the
    # vertical planes of the 26 x 37.2 mm motor housing.
    tops = masks["orange"] & (y > 230) & (z > 817) & (z < 846)
    motors = []
    for c, span, n in components(tops, xyz, 2):
        if span > 20:
            continue
        near = xyz[
            (abs(x - c[0]) < 21)
            & (abs(y - c[1]) < 26)
            & (z < c[2] - 15)
            & (z > c[2] - 43)
        ]
        side = near[abs(near[:, 0] - c[0] + 13) < 4, 0] + 13
        back = near[abs(near[:, 1] - c[1] + 18.6) < 4, 1] + 18.6
        if len(side) >= 3 and len(back) >= 3:
            motors.append(np.array([np.median(side), np.median(back), c[2] - 50]))
    shoes = []
    for c, span, n in components(
        (y > 230) & (z > 788) & (z < 792) & (masks["shoe"] | masks["orange"]), xyz, 5
    ):
        if not 22 < span < 73:
            continue
        tile = xyz[(abs(x - c[0]) < 29) & (abs(y - c[1]) < 24) & (abs(z - c[2]) < 1)]
        if (
            len(tile) < 15
            or np.sum(
                (abs(x - c[0]) < 29)
                & (abs(y - c[1]) < 24)
                & (z > c[2] + 6)
                & (z < c[2] + 63)
            )
            >= 6
        ):
            continue
        shoes.append((tile.max(0) + tile.min(0)) * 0.5 - [0, 0, 5])
    return tuple(motors), tuple(shoes)


def cap(xyz, masks, out):
    x, y, z = xyz.transpose(2, 0, 1)
    orange = masks["orange"] | masks["shoe"]
    top = xyz[
        orange & (x > 210) & (x < 685) & (y < -380) & (y > -740) & (z > 935) & (z < 985)
    ]
    if len(top) >= 4:
        q = top[abs(top[:, 2] - np.median(top[:, 2])) < 0.6]
        if len(q) > 3 and max(np.ptp(q, 0)) < 44:
            out["tool_cap"] = 0.5 * (q.max(0) + q.min(0))
            out["tool_span"] = np.ptp(q, 0)


def visible(xyz, masks, out):

    cap(xyz, masks, out)
    x, y, z = xyz.transpose(2, 0, 1)
    near = (y > 595) & (y < 780) & (x > 245) & (x < 710)
    tops = (abs(z - 790.49) < 0.18) | (abs(z - 789.19) < 0.18)
    q = xyz[near & tops]
    if len(q):
        out["rack_heads"] = q
    base = out.get("palm_face")
    if base is None:
        return
    X, Y, H = (xyz - base).transpose(2, 0, 1)
    flank = xyz[(abs(X) < 28) & (abs(Y + 36) < 23) & (abs(H - 5) < 0.30)]
    if len(flank) > 5 and np.ptp(flank[:, 1]) > 25:
        out["thumb_on_palm"] = np.median(flank, 0)


def row_center(q, remaining=3):
    # Six fasteners on 34 mm centers. Require several concurrent heads and
    # reject competing hypotheses before extrapolating across a hidden one.
    if len(q) < 3:
        return
    best = None
    for pt in q:
        delta = (q[:, 0] - pt[0]) / 34
        group = np.rint(delta)
        mask = (
            (abs(delta - group) < 0.13) & (abs(q[:, 1] - pt[1]) < 4) & (abs(group) < 6)
        )
        n = len(set(group[mask]))
        if n < remaining or np.ptp(group[mask]) > 5:
            continue
        if remaining < 3 and (mask.sum() < 5 or np.ptp(group[mask]) >= remaining):
            continue
        origin = q[mask, :2].copy()
        origin[:, 0] -= 34 * (group[mask] - max(group[mask]))
        m = origin.mean(0)
        merit = (n, len(origin), -norm(origin - m))
        if best is None or merit > best[0]:
            best = (merit, np.array([*m, 780.0]))
    return None if best is None else best[1]
