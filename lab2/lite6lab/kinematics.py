"""Independent six-axis kinematics: standard DH and exact pinned MJCF geometry.

Column vectors, right-handed frames, T_A_B maps B into A. Metres and radians.
Neither implementation imports MuJoCo or calls its pose/Jacobian routines.
"""
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

LAB = Path(__file__).resolve().parents[1]
MODEL = LAB / "vendor/mujoco_menagerie/ufactory_lite6/lite6_gripper_narrow.xml"
REVISION = "b0655057a9df2abe39ea7fc989914ba6f248301c"
LIMITS = np.deg2rad([[-360, 360], [-150, 150], [-3.5, 300],
                    [-360, 360], [-124, 124], [-360, 360]])
TCP_OFFSET = np.array([0., 0., .0811])
# theta offset, d, a, alpha; standard (not modified) DH.
DH = np.array([[0., .2433, 0., -np.pi/2],
               [-np.pi/2, 0., .200, np.pi],
               [-np.pi/2, 0., .087, np.pi/2],
               [0., .2276, 0., np.pi/2],
               [0., 0., 0., -np.pi/2],
               [0., .0615, 0., 0.]])

def joint_vector(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("Joint angles must be a finite (6,) vector in radians.")
    return q

def transform(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=float)
    if p is not None:
        T[:3, 3] = np.asarray(p, dtype=float)
    return T

def validate_transform(T):
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("Expected a finite homogeneous 4x4 transform.")
    R = T[:3, :3]
    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-10, rtol=0):
        raise ValueError("Invalid homogeneous bottom row.")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-9, rtol=0) or abs(np.linalg.det(R)-1) > 1e-9:
        raise ValueError("Rotation must be orthogonal with determinant +1.")
    return T

def rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])

def rx(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])

def dh_matrix(theta, d, a, alpha):
    """RotZ(theta) TransZ(d) TransX(a) RotX(alpha), evaluated explicitly."""
    c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                     [0., sa, ca, d], [0., 0., 0., 1.]])

def quaternion_matrix(wxyz):
    q = np.asarray(wxyz, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) == 0:
        raise ValueError("Invalid scalar-first quaternion.")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def so3_log(R):
    """Principal rotation vector; stable near zero and pi (SciPy implementation)."""
    return Rotation.from_matrix(np.asarray(R)).as_rotvec()

def pose_error(actual, desired):
    """Spatial error desired-actual, [m; rad], expressed in base coordinates."""
    return np.r_[desired[:3, 3]-actual[:3, 3],
                 so3_log(desired[:3, :3] @ actual[:3, :3].T)]

@dataclass
class ChainState:
    flange: np.ndarray
    tcp: np.ndarray
    frames: np.ndarray
    origins: np.ndarray
    axes: np.ndarray

class Kinematics:
    def __init__(self, model="nominal", tcp_offset=TCP_OFFSET):
        if model not in ("nominal", "mjcf"):
            raise ValueError("model must be nominal or mjcf")
        self.model = model
        self.tcp_offset = np.asarray(tcp_offset, dtype=float)
        if self.tcp_offset.shape != (3,) or not np.isfinite(self.tcp_offset).all():
            raise ValueError("TCP offset must be a finite 3-vector in metres.")
        self.fixed = []
        if model == "mjcf":
            root = ET.parse(MODEL).getroot()
            body = root.find("./worldbody/body[@name='link_base']")
            assert body is not None
            self.base = self._body_transform(body)
            for i in range(1, 7):
                body = body.find(f"./body[@name='link{i}']")
                if body is None:
                    raise ValueError(f"Missing link{i} in pinned XML")
                joint = body.find(f"./joint[@name='joint{i}']")
                if joint is None or joint.get("pos", "0 0 0") != "0 0 0":
                    raise ValueError("Unsupported joint anchor in pinned chain")
                self.fixed.append(self._body_transform(body))
        else:
            self.base = np.eye(4)

    @staticmethod
    def _body_transform(body):
        p = np.fromstring(body.get("pos", "0 0 0"), sep=" ")
        R = quaternion_matrix(np.fromstring(body.get("quat", "1 0 0 0"), sep=" "))
        return transform(R, p)

    def state(self, q):
        q = joint_vector(q)
        T = self.base.copy()
        frames, origins, axes = [T.copy()], [], []
        for i in range(6):
            if self.model == "nominal":
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, 2].copy())  # axis z_(i-1) of standard DH
                offset, d, a, alpha = DH[i]
                T = T @ dh_matrix(q[i]+offset, d, a, alpha)
            else:
                T = T @ self.fixed[i]
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, 2].copy())  # joint +Z after fixed body transform
                T = T @ transform(rz(q[i]))
            frames.append(T.copy())
        return ChainState(T, T @ transform(p=self.tcp_offset), np.array(frames),
                          np.array(origins), np.array(axes))

    def fk(self, q, tcp=True):
        s = self.state(q)
        return s.tcp if tcp else s.flange

    def jacobian(self, q, tcp=True):
        s = self.state(q)
        p = (s.tcp if tcp else s.flange)[:3, 3]
        return np.vstack([np.cross(s.axes, p-s.origins).T, s.axes.T])

    def finite_difference_jacobian(self, q, h=1e-6, tcp=True):
        q = joint_vector(q)
        if not np.isfinite(h) or h <= 0:
            raise ValueError("Finite difference step must be positive.")
        J = np.empty((6, 6))
        for i in range(6):
            step = np.eye(6)[i]*h
            plus, minus = self.fk(q+step, tcp), self.fk(q-step, tcp)
            J[:3, i] = (plus[:3, 3]-minus[:3, 3])/(2*h)
            J[3:, i] = so3_log(plus[:3, :3] @ minus[:3, :3].T)/(2*h)
        return J

def scaled_singular_values(J, length=.25):
    """Scale linear rows by characteristic length; singular values dimensionless."""
    return np.linalg.svd(np.diag([1/length]*3+[1]*3) @ J, compute_uv=False)
