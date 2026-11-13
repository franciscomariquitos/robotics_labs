"""Principal task1 code."""

from dataclasses import dataclass
from pathlib import Path
from scipy.spatial.transform import Rotation
import numpy as np
import xml.etree.ElementTree as ET

LAB = Path(__file__).resolve().parents[1]
MODEL = LAB / "data/model/lite6_gripper_narrow.xml"

# Gripper TCP offset relative to the flange, expressed in metres.
TCP_OFFSET = np.array([0.0, 0.0, 0.0811])

# Standard DH parameters: [theta_offset, d, a, alpha].
# Joint angles are added to the corresponding theta offsets.
DH = np.array(
    [
        [0.0, 0.2433, 0.0, -np.pi / 2],
        [-np.pi / 2, 0.0, 0.2, np.pi],
        [-np.pi / 2, 0.0, 0.087, np.pi / 2],
        [0.0, 0.2276, 0.0, np.pi / 2],
        [0.0, 0.0, 0.0, -np.pi / 2],
        [0.0, 0.0615, 0.0, 0.0],
    ]
)

# Manufacturer joint limits, converted from degrees to radians.
LIMITS = np.deg2rad([[-360, 360], [-150, 150], [-3.5, 300], [-360, 360], [-124, 124], [-360, 360]])

# Validate the six joint angles before kinematic computations.
def joint_vector(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("Joint angles must be a finite (6,) vector in radians.")
    return q

# Construct a homogeneous transformation from rotation and translation.
def transform(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=float)
    if p is not None:
        T[:3, 3] = np.asarray(p, dtype=float)
    return T

# Check the structure and validity of a rigid-body transformation.
def validate_transform(T):
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("Expected a finite homogeneous 4x4 transform.")
    R = T[:3, :3]
    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-10, rtol=0):
        raise ValueError("Invalid homogeneous bottom row.")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-09, rtol=0) or abs(np.linalg.det(R) - 1) > 1e-09:
        raise ValueError("Rotation must be orthogonal with determinant +1.")
    return T


# Rotation matrix about the local z-axis
def rz(t):
    c, s = (np.cos(t), np.sin(t))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


# Standard DH transformation between consecutive joint frames.
def dh_matrix(theta, d, a, alpha):
    """RotZ(theta) TransZ(d) TransX(a) RotX(alpha), evaluated explicitly."""
    c, s, ca, sa = (np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha))
    return np.array(
        [
            [c, -s * ca, s * sa, a * c],
            [s, c * ca, -c * sa, a * s],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )

# Convert scalar-first (w, x, y, z) quaternions into rotation matrices.
def quaternion_matrix(wxyz):
    q = np.asarray(wxyz, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) == 0:
        raise ValueError("Invalid scalar-first quaternion.")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )

# Convert a rotation matrix into its axis-angle rotation vector.
def so3_log(R):
    """Principal rotation vector; stable near zero and pi (SciPy implementation)."""
    return Rotation.from_matrix(np.asarray(R)).as_rotvec()

# Compute Cartesian position and orientation errors in the base frame.
def pose_error(actual, desired):
    """Spatial error desired-actual, [m; rad], expressed in base coordinates."""
    return np.r_[desired[:3, 3] - actual[:3, 3], so3_log(desired[:3, :3] @ actual[:3, :3].T)]

# Store flange/TCP poses and the intermediate frames and joint axes.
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

        # Load the fixed link transformations from the pinned MuJoCo model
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

    # Extract a body's fixed pose from its MJCF position and quaternion.
    @staticmethod
    def _body_transform(body):
        p = np.fromstring(body.get("pos", "0 0 0"), sep=" ")
        R = quaternion_matrix(np.fromstring(body.get("quat", "1 0 0 0"), sep=" "))
        return transform(R, p)

    # Propagate transformations along the six-joint kinematic chain.
    def state(self, q):
        q = joint_vector(q)
        T = self.base.copy()
        frames, origins, axes = ([T.copy()], [], [])

        for i in range(6):
            if self.model == "nominal":
                # Standard DH: record the joint axis before applying A_i.
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, 2].copy())
                offset, d, a, alpha = DH[i]
                T = T @ dh_matrix(q[i] + offset, d, a, alpha)
            else:
                # MJCF: apply the fixed link transform, then the joint rotation.
                T = T @ self.fixed[i]
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, 2].copy())
                T = T @ transform(rz(q[i]))
            frames.append(T.copy())

        # Return flange and TCP poses, plus data required for the Jacobian.
        return ChainState(
            T, T @ transform(p=self.tcp_offset), np.array(frames), np.array(origins), np.array(axes)
        )

    # Forward kinematics: return the gripper TCP or flange transformation.
    def fk(self, q, tcp=True):
        s = self.state(q)
        return s.tcp if tcp else s.flange

    # Analytical geometric Jacobian for six revolute joints:
    # linear part = z_i x (p_TCP - p_i), angular part = z_i.
    def jacobian(self, q, tcp=True):
        s = self.state(q)
        p = (s.tcp if tcp else s.flange)[:3, 3]
        return np.vstack([np.cross(s.axes, p - s.origins).T, s.axes.T])

    # Validate the analytical Jacobian using central finite differences.
    def finite_difference_jacobian(self, q, h=1e-06, tcp=True):
        q = joint_vector(q)
        if not np.isfinite(h) or h <= 0:
            raise ValueError("Finite difference step must be positive.")
        J = np.empty((6, 6))
        for i in range(6):
            step = np.eye(6)[i] * h
            plus, minus = (self.fk(q + step, tcp), self.fk(q - step, tcp))
            J[:3, i] = (plus[:3, 3] - minus[:3, 3]) / (2 * h)
            J[3:, i] = so3_log(plus[:3, :3] @ minus[:3, :3].T) / (2 * h)
        return J
