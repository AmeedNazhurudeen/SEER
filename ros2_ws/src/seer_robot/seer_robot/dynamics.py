"""Very simple vehicle dynamics for simulation. ALL numeric parameters are PLACEHOLDERS, not measured values of any
real SEER vehicle. Neutral buoyancy assumed. Roll and pitch are held at zero."""
import math

S = 1 / math.sqrt(2)
A, B = 0.2, 0.15   # thruster offsets from centre (m), matches the geometry used in the mixer test
HORIZ = [((A, B), (S, -S)), ((A, -B), (S, S)), ((-A, B), (S, S)), ((-A, -B), (S, -S))]   # FL FR RL RR


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ray_range(x, y, yaw, hx, hy, max_range):
    """Distance from (x, y) along heading yaw to the wall of a pool [-hx,hx] x [-hy,hy]."""
    dx, dy = math.cos(yaw), math.sin(yaw)
    ts = []
    if abs(dx) > 1e-9:
        ts.append(((hx if dx > 0 else -hx) - x) / dx)
    if abs(dy) > 1e-9:
        ts.append(((hy if dy > 0 else -hy) - y) / dy)
    t = min((t for t in ts if t >= 0), default=max_range)
    return min(t, max_range)


class VehicleSim:
    def __init__(self, mass=10.0, inertia_z=0.6, thrust_max=20.0, drag_lin=40.0, yaw_drag=12.0,
                 pool=(8.0, 5.0), seabed=10.0):
        self.m, self.iz, self.tmax, self.dl, self.dr = mass, inertia_z, thrust_max, drag_lin, yaw_drag
        self.hx, self.hy, self.seabed = pool[0], pool[1], seabed
        self.x = self.y = self.z = self.yaw = 0.0
        self.u = self.v = self.w = self.r = 0.0       # body-frame velocities and yaw rate

    def step(self, norm_thrust, dt):
        """norm_thrust: six values in [-1,1] (FL FR RL RR VL VR)."""
        T = [max(-1.0, min(1.0, n)) * self.tmax for n in norm_thrust]
        fx = sum(t * d[0] for t, (_, d) in zip(T, HORIZ))
        fy = sum(t * d[1] for t, (_, d) in zip(T, HORIZ))
        tz = sum(t * (p[0] * d[1] - p[1] * d[0]) for t, (p, d) in zip(T, HORIZ))
        fz = T[4] + T[5]
        self.u += (fx - self.dl * self.u) / self.m * dt
        self.v += (fy - self.dl * self.v) / self.m * dt
        self.w += (fz - self.dl * self.w) / self.m * dt
        self.r += (tz - self.dr * self.r) / self.iz * dt
        self.yaw = wrap(self.yaw + self.r * dt)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.u * c - self.v * s) * dt
        self.y += (self.u * s + self.v * c) * dt
        self.z += self.w * dt
        if self.z > 0.0:
            self.z, self.w = 0.0, min(self.w, 0.0)
        if self.z < -self.seabed:
            self.z, self.w = -self.seabed, max(self.w, 0.0)
        if abs(self.x) > self.hx:
            self.x, self.u = math.copysign(self.hx, self.x), 0.0
        if abs(self.y) > self.hy:
            self.y, self.v = math.copysign(self.hy, self.y), 0.0

    @property
    def depth(self):
        return -self.z

    def sonar(self, max_range=20.0):
        return ray_range(self.x, self.y, self.yaw, self.hx, self.hy, max_range)
