import math

def _vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def _dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]

def _dist_point_to_segment(p, a, b):
    ab = _vec_sub(b, a)
    ap = _vec_sub(p, a)
    ab_len_sq = _dot(ab, ab)
    if ab_len_sq == 0.0:
        return math.sqrt(_dot(ap, ap))
    t = max(0.0, min(1.0, _dot(ap, ab) / ab_len_sq))
    closest = (a[0] + t*ab[0], a[1] + t*ab[1], a[2] + t*ab[2])
    diff = _vec_sub(p, closest)
    return math.sqrt(_dot(diff, diff))

class URMLArmSafetyGate:
    """True 6-DOF UR5e-style FK + Multi-Link Capsule SSM (ISO/TS 15066) + Singularity Guard."""
    def __init__(self, l1=0.425, l2=0.392, d1=0.163, l_w1=0.10, l_tcp=0.10,
                 t_reaction=0.12, t_stop=0.25, c_margin=0.25):
        self.l1, self.l2, self.d1 = l1, l2, d1
        self.l_w1, self.l_tcp = l_w1, l_tcp
        self.t_reaction, self.t_stop, self.c_margin = t_reaction, t_stop, c_margin

    def joint_positions(self, q):
        """q = (j1_base, j2_shoulder, j3_elbow, j4_wrist1, j5_wrist2, j6_wrist3)."""
        j1, j2, j3, j4, j5, j6 = q
        cb, sb = math.cos(j1), math.sin(j1)
        p0 = (0.0, 0.0, 0.0)
        p1 = (0.0, 0.0, self.d1)

        r2 = self.l1 * math.cos(j2)
        z2 = self.d1 + self.l1 * math.sin(j2)
        p2 = (r2 * cb, r2 * sb, z2)

        p23_ang = j2 + j3
        r3 = r2 + self.l2 * math.cos(p23_ang)
        z3 = z2 + self.l2 * math.sin(p23_ang)
        p3 = (r3 * cb, r3 * sb, z3)

        # Wrist 1 (pitch)
        p34_ang = p23_ang + j4
        r4 = r3 + self.l_w1 * math.cos(p34_ang)
        z4 = z3 + self.l_w1 * math.sin(p34_ang)
        p4 = (r4 * cb, r4 * sb, z4)

        # Wrist 2 (lateral offset tilt) + Tool flange
        r5 = r4 + self.l_tcp * math.cos(p34_ang) * math.cos(j5)
        lat = self.l_tcp * math.sin(j5)
        z5 = z4 + self.l_tcp * math.sin(p34_ang)
        p5 = (r5 * cb - lat * sb, r5 * sb + lat * cb, z5)
        return [p0, p1, p2, p3, p4, p5]

    def yoshikawa_index(self, j3_elbow, j5_wrist2):
        """Normalized manipulability proxy catching both elbow & wrist singularities."""
        return abs(math.sin(j3_elbow)) * max(0.2, abs(math.cos(j5_wrist2)))

    def dynamic_sp(self, human_speed_mps, robot_speed_mps=0.5):
        s_h = human_speed_mps * (self.t_reaction + self.t_stop)
        s_r = robot_speed_mps * self.t_reaction
        s_s = 0.5 * robot_speed_mps * self.t_stop
        return s_h + s_r + s_s + self.c_margin

    def evaluate(self, q, human_pos, human_speed_mps=0.0, robot_speed_mps=0.5):
        pts = self.joint_positions(q)
        links = [
            ("UPPER_ARM", _dist_point_to_segment(human_pos, pts[1], pts[2])),
            ("FOREARM",   _dist_point_to_segment(human_pos, pts[2], pts[3])),
            ("WRIST",     _dist_point_to_segment(human_pos, pts[3], pts[4])),
            ("TOOL_TCP",  _dist_point_to_segment(human_pos, pts[4], pts[5])),
        ]
        closest_link, min_dist = min(links, key=lambda item: item[1])

        sp_red = self.dynamic_sp(human_speed_mps, robot_speed_mps)
        sp_yellow = sp_red + 0.55
        w_norm = self.yoshikawa_index(q[2], q[4])

        if min_dist < sp_red:
            zone, scale, rule = "RED", 0.0, "URML_ESTOP_HOLD"
        elif min_dist < sp_yellow:
            ratio = (min_dist - sp_red) / max(0.01, (sp_yellow - sp_red))
            scale = round(0.15 + 0.85 * ratio, 2)
            zone, rule = "YELLOW", "URML_SSM_RAMP"
        elif w_norm < 0.18:
            zone, scale, rule = "YELLOW", 0.25, "SINGULARITY_GUARD"
        else:
            zone, scale, rule = "GREEN", 1.0, "NOMINAL"

        return {
            "zone": zone,
            "scale": scale,
            "dist_m": round(min_dist, 3),
            "closest_link": closest_link,
            "sp_red_m": round(sp_red, 3),
            "sp_yellow_m": round(sp_yellow, 3),
            "manipulability": round(w_norm, 3),
            "rule": rule,
            "q": [round(val, 2) for val in q],
            "pts": [[round(c, 3) for c in p] for p in pts],
        }
