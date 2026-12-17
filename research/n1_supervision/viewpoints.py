import numpy as np
def calibration(rotation):
    # MuJoCo camera columns are right, up, backward. The lens center
    # is 90 mm forward and 55 mm up from the two coincident head axes.
    r = rotation.reshape(3, 3)
    yaw = np.arctan2(r[0, 0], -r[1, 0])
    pitch = np.arctan2(r[2, 2], r[2, 1])
    return (float(yaw), float(pitch)), 55 * r[:, 1] - 90 * r[:, 2]


