"""
geometry.py  -  converting between the three "maps" (coordinate frames).

1. PIXELS  : where a mine is in the camera picture (u = right, v = down)
2. NED     : where the flight controller thinks things are
             (North, East, Down in metres from the EKF origin)
3. FIELD   : what humans use: x = metres down the field, y = metres right

Real-life example: a friend asks where the shop is. You can answer
"200 m north" (NED), "2nd left after the temple" (field frame), or point
at it on a photo (pixels). Same shop, three ways to describe it.
"""
import math

import config as C


class FieldFrame:
    """Converts between FIELD (x along, y right) and NED.

    Created at the start: drone sits at field (0, 0) with its nose
    pointing down the field. We remember where it was (n0, e0) and which
    way it faced (yaw0). Everything else follows from that.
    """

    def __init__(self, n0, e0, yaw0):
        self.n0, self.e0, self.yaw0 = n0, e0, yaw0
        self.c, self.s = math.cos(yaw0), math.sin(yaw0)

    def to_ned(self, x, y):
        n = self.n0 + x * self.c - y * self.s
        e = self.e0 + x * self.s + y * self.c
        return n, e

    def to_field(self, n, e):
        dn, de = n - self.n0, e - self.e0
        x = dn * self.c + de * self.s
        y = -dn * self.s + de * self.c
        return x, y


def pixel_to_body(u, v, height, roll=0.0, pitch=0.0):
    """Pixel (u, v) -> metres (forward, right) from the drone centre.

    Pin-hole camera rule (similar triangles):
        real_size / height = pixel_size / focal_length_in_pixels

    roll / pitch (radians, ArduPilot sign: roll + = right wing down,
    pitch + = nose up) correct for the drone being tilted while the picture
    was taken. Without this a 10 deg tilt at 3.5 m height moves every mine
    by 0.6 m. With roll = pitch = 0 it is the plain "camera looks straight
    down" formula.

    `height` is the lidar range (measured along the tilted camera axis); the
    vertical height used for the ground intersection is height*cos(roll)*cos(pitch).
    """
    cx, cy = C.CAM_WIDTH / 2, C.CAM_HEIGHT / 2
    fwd_b = -(v - cy) / C.CAM_FY                 # ray, body frame: x forward
    right_b = (u - cx) / C.CAM_FX                #                  y right
    if C.CAM_FLIP_FORWARD:                       #                  z down = 1
        fwd_b = -fwd_b
    if C.CAM_FLIP_RIGHT:
        right_b = -right_b
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # rotate the ray into the level frame: first roll about x, then pitch about y
    y1 = right_b * cr - sr
    z1 = right_b * sr + cr
    x2 = fwd_b * cp + z1 * sp
    z2 = -fwd_b * sp + z1 * cp
    scale = (height * cr * cp) / max(z2, 0.2)    # where the ray meets the flat ground
    return x2 * scale, y1 * scale


def body_to_ned(forward, right, drone_n, drone_e, yaw):
    """Metres (forward, right) of the drone -> NED, using the drone's yaw."""
    n = drone_n + forward * math.cos(yaw) - right * math.sin(yaw)
    e = drone_e + forward * math.sin(yaw) + right * math.cos(yaw)
    return n, e


def ned_to_pixel(n, e, drone_n, drone_e, yaw, height):
    """The reverse (used only by the simulator's fake camera)."""
    dn, de = n - drone_n, e - drone_e
    forward = dn * math.cos(yaw) + de * math.sin(yaw)
    right = -dn * math.sin(yaw) + de * math.cos(yaw)
    if C.CAM_FLIP_FORWARD:
        forward = -forward
    if C.CAM_FLIP_RIGHT:
        right = -right
    u = C.CAM_WIDTH / 2 + right / height * C.CAM_FX
    v = C.CAM_HEIGHT / 2 - forward / height * C.CAM_FY
    return u, v


def ground_footprint(height):
    """How many metres of ground the camera sees (width, length)."""
    return (C.CAM_WIDTH / C.CAM_FX * height, C.CAM_HEIGHT / C.CAM_FY * height)
