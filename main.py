import argparse, math, time
import dronecan

R_EARTH = 6378137.0


class Trajectory:
    """Returns (north_m, east_m, down_m, vn, ve, vd) relative to the start point.
    Replace this class later with your OpenVINS pose source."""

    def __init__(self, mode: str, speed: float, radius: float, heading_deg: float):
        self.mode, self.v, self.r = mode, speed, radius
        self.hdg = math.radians(heading_deg)

    def at(self, t: float):
        v, r = self.v, self.r
        if self.mode == "static" or v == 0:
            return 0, 0, 0, 0, 0, 0
        if self.mode == "circle":
            th = (v / r) * t
            return (r * math.sin(th), r * (1 - math.cos(th)), 0,
                    v * math.cos(th), v * math.sin(th), 0)
        if self.mode == "eight":
            w = v / r
            th = w * t
            return (r * math.sin(th), r * math.sin(th) * math.cos(th), 0,
                    r * w * math.cos(th), r * w * math.cos(2 * th), 0)
        if self.mode == "line":  # ping-pong along a heading, leg length 10 * radius
            leg = 10 * r
            s = (v * t) % (2 * leg)
            fwd = s < leg
            dist = s if fwd else 2 * leg - s
            sp = v if fwd else -v
            c, sn = math.cos(self.hdg), math.sin(self.hdg)
            return dist * c, dist * sn, 0, sp * c, sp * sn, 0
        raise ValueError(self.mode)


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--iface", default="vcan0")
    p.add_argument("--node-id", type=int, default=100)
    p.add_argument("--lat", type=float, default=23.2886)
    p.add_argument("--lon", type=float, default=77.2741)
    p.add_argument("--alt", type=float, default=50.0)
    p.add_argument("--mode", choices=["static", "circle", "eight", "line"], default="static")
    p.add_argument("--speed", type=float, default=2.0, help="m/s")
    p.add_argument("--radius", type=float, default=20.0, help="m")
    p.add_argument("--heading", type=float, default=0.0, help="deg, for line mode")
    a = p.parse_args()

    traj = Trajectory(a.mode, a.speed, a.radius, a.heading)
    lat0 = math.radians(a.lat)

    node = dronecan.make_node(a.iface, node_id=a.node_id, bitrate=1_000_000)
    node.node_info.name = "org.mock.gps"
    node.node_info.software_version.major = 1
    node.node_info.hardware_version.unique_id = list(range(16))
    node.mode = dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL
    node.health = dronecan.uavcan.protocol.NodeStatus().HEALTH_OK

    t0 = last_fix = last_aux = time.monotonic()
    print(f"Publishing Fix2 on {a.iface} as node {a.node_id}, mode={a.mode}")
    try:
        while True:
            node.spin(0.005)
            now = time.monotonic()

            if now - last_fix >= 0.1:  # 10 Hz
                last_fix = now
                n, e, d, vn, ve, vd = traj.at(now - t0)
                lat = a.lat + math.degrees(n / R_EARTH)
                lon = a.lon + math.degrees(e / (R_EARTH * math.cos(lat0)))
                alt = a.alt - d

                us = int(time.time() * 1e6)
                m = dronecan.uavcan.equipment.gnss.Fix2()
                m.timestamp.usec = us
                m.gnss_timestamp.usec = us
                m.gnss_time_standard = m.GNSS_TIME_STANDARD_UTC
                m.num_leap_seconds = 18
                m.latitude_deg_1e8 = int(lat * 1e8)
                m.longitude_deg_1e8 = int(lon * 1e8)
                m.height_msl_mm = int(alt * 1000)
                m.height_ellipsoid_mm = int(alt * 1000)
                m.ned_velocity = [vn, ve, vd]
                m.sats_used = 14
                m.status = m.STATUS_3D_FIX
                m.mode = m.MODE_SINGLE
                m.sub_mode = 0
                m.pdop = 1.2
                m.position_covariance = [0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.16]
                m.velocity_covariance = [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]
                node.broadcast(m)

            if now - last_aux >= 1.0:  # 1 Hz
                last_aux = now
                x = dronecan.uavcan.equipment.gnss.Auxiliary()
                x.hdop, x.vdop = 0.8, 1.0
                x.sats_visible, x.sats_used = 18, 14
                node.broadcast(x)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
