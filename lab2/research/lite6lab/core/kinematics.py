r"""
Independent six-axis kinematics: standard DH and exact pinned MJCF geometry.

Column vectors, right-handed frames, T_A_B maps B into A. Metres and radians.
Neither implementation imports MuJoCo or calls its pose/Jacobian routines.

Notas de leitura (PT)
Cinemática direta independente: convenção DH standard, cadeia MJCF nominal e Jacobiano
geométrico. As transformações usam vetores-coluna, metros e radianos; T_A_B transforma
coordenadas de B para A. A FK não consulta a FK nem o Jacobiano do simulador ou do controlador.
"""
from dataclasses import dataclass
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

from ..paths import LAB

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
    r"""
    Notas de leitura (PT)
    Valida uma configuração de exatamente seis juntas finitas. Entrada/saída: vetor (6,) em
    radianos; não faz clipping silencioso de valores inválidos.
    """
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("Joint angles must be a finite (6,) vector in radians.")
    return q

def transform(R=None, p=None):
    r"""
    Notas de leitura (PT)
    Constrói uma matriz homogénea 4x4 a partir de rotação 3x3 e translação em metros. Os campos
    omitidos mantêm rotação identidade ou translação nula.
    """
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=float)
    if p is not None:
        T[:3, 3] = np.asarray(p, dtype=float)
    return T

def validate_transform(T):
    r"""
    Notas de leitura (PT)
    Confirma dimensão 4x4, valores finitos, última linha homogénea e rotação ortogonal com
    determinante +1. Rejeita matrizes que representem escala/reflexão ou referenciais
    incoerentes.
    """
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
    r"""
    Notas de leitura (PT)
    Matriz de rotação direita em torno de +Z. O ângulo é dado em radianos e a matriz atua sobre
    vetores-coluna.
    """
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])

def rx(t):
    r"""
    Notas de leitura (PT)
    Matriz de rotação direita em torno de +X, em radianos. É usada na fatorização DH e na
    orientação da ferramenta.
    """
    c, s = np.cos(t), np.sin(t)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])

def dh_matrix(theta, d, a, alpha):
    r"""
    RotZ(theta) TransZ(d) TransX(a) RotX(alpha), evaluated explicitly.

    Notas de leitura (PT)
    Avalia RotZ(theta) TransZ(d) TransX(a) RotX(alpha). theta/alpha usam radianos; d/a usam
    metros. É DH standard: o eixo da junta i é z do frame anterior.
    """
    c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                     [0., sa, ca, d], [0., 0., 0., 1.]])

def quaternion_matrix(wxyz):
    r"""
    Notas de leitura (PT)
    Converte quaternion scalar-first [w,x,y,z] numa rotação. Normaliza a norma e rejeita o
    quaternion nulo ou não finito, evitando confundir a ordem com a convenção xyzw de SciPy.
    """
    q = np.asarray(wxyz, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) == 0:
        raise ValueError("Invalid scalar-first quaternion.")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def so3_log(R):
    r"""
    Principal rotation vector; stable near zero and pi (SciPy implementation).

    Notas de leitura (PT)
    Calcula o vetor de rotação principal de SO(3), em radianos. Usa a implementação numérica
    estável também perto de zero e de pi; a norma dá a magnitude do erro angular.
    """
    return Rotation.from_matrix(np.asarray(R)).as_rotvec()

def pose_error(actual, desired):
    r"""
    Spatial error desired-actual, [m; rad], expressed in base coordinates.

    Notas de leitura (PT)
    Devolve [posição desejada - atual; log(R_desejada R_atual^T)]. Os primeiros três valores
    estão em metros e os últimos três em radianos, expressos no referencial da base.
    """
    return np.r_[desired[:3, 3]-actual[:3, 3],
                 so3_log(desired[:3, :3] @ actual[:3, :3].T)]

@dataclass
class ChainState:
    r"""
    Notas de leitura (PT)
    Estado geométrico da cadeia: frames 4x4, origens e eixos das seis juntas, flange e TCP.
    Todos os campos são calculados a partir da mesma configuração, para FK e Jacobiano serem
    coerentes.
    """
    flange: np.ndarray
    tcp: np.ndarray
    frames: np.ndarray
    origins: np.ndarray
    axes: np.ndarray

class Kinematics:
    r"""
    Notas de leitura (PT)
    Escolhe DH nominal ou a cadeia fixa extraída do MJCF. Mantém a transformação da ferramenta
    separada da flange e nunca delega a FK ao fabricante.
    """
    def __init__(self, model="nominal", tcp_offset=TCP_OFFSET):
        r"""
        Notas de leitura (PT)
        Inicializa Kinematics.

                Escolhe DH nominal ou a cadeia fixa extraída do MJCF. Mantém a transformação da
        ferramenta separada da flange e nunca delega a FK ao fabricante.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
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
        r"""
        Notas de leitura (PT)
        Lê a transformação fixa pos/quat de um body MJCF. Interpreta a ordem wxyz do XML e
        devolve uma matriz 4x4 independente das rotinas FK de MuJoCo.
        """
        p = np.fromstring(body.get("pos", "0 0 0"), sep=" ")
        R = quaternion_matrix(np.fromstring(body.get("quat", "1 0 0 0"), sep=" "))
        return transform(R, p)

    def state(self, q):
        r"""
        Notas de leitura (PT)
        Acumula os seis elos e guarda frames, origens e eixos antes de cada rotação. Para DH usa
        o eixo Z anterior; para MJCF aplica primeiro o transform fixo do body. Devolve flange e
        TCP separadamente para FK/Jacobiano coerentes.
        """
        q = joint_vector(q)
        T = self.base.copy()
        frames, origins, axes = [T.copy()], [], []
        for i in range(6):
            if self.model == "nominal":
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, 2].copy())  # axis z_(i-1) of standard DH
                offset, d, a, alpha = DH[i]
                # Pós-multiplicar preserva T_base_i; z anterior é o eixo DH.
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
        r"""
        Notas de leitura (PT)
        Acumula a cadeia e devolve a transformação da flange ou do TCP, conforme tcp. A
        diferença é a transformação fixa da ferramenta; não altera as juntas nem consulta o
        controlador.
        """
        s = self.state(q)
        return s.tcp if tcp else s.flange

    def jacobian(self, q, tcp=True):
        r"""
        Notas de leitura (PT)
        Forma o Jacobiano geométrico 6x6: cada coluna linear é z_i × (p - origem_i), e a coluna
        angular é z_i. A velocidade de saída é [m/s; rad/s] quando qdot está em rad/s.
        """
        s = self.state(q)
        p = (s.tcp if tcp else s.flange)[:3, 3]
        # Jv = z × (p-o), Jw = z; cada coluna corresponde à mesma junta.
        return np.vstack([np.cross(s.axes, p-s.origins).T, s.axes.T])

    def finite_difference_jacobian(self, q, h=1e-6, tcp=True):
        r"""
        Notas de leitura (PT)
        Estima independentemente as colunas do Jacobiano por perturbações centrais nas juntas. O
        passo h está em radianos; é uma validação numérica, não o Jacobiano usado para comandar
        hardware.
        """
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
    r"""
    Scale linear rows by characteristic length; singular values dimensionless.

    Notas de leitura (PT)
    Escala as linhas lineares do Jacobiano por um comprimento de referência antes da SVD. Evita
    comparar diretamente metros e radianos no indicador adimensional de condicionamento.
    """
    return np.linalg.svd(np.diag([1/length]*3+[1]*3) @ J, compute_uv=False)
