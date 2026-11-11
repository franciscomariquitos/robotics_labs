r"""
Notas de leitura (PT)
Testes offline de kinematics. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import unittest
import numpy as np
import mujoco
from lite6lab.core.kinematics import *

class KinematicsTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de kinematics. Usa modelos/objetos simulados e ficheiros temporários;
    estes resultados não são evidência de um ensaio físico.
    """
    def test_dh_factorization_and_offsets(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: dh factorization and offsets.

                Contrato assert_allclose: dh_matrix(theta + offset, d, a, alpha), expected.
                Compara numericamente dh_matrix(theta + offset, d, a, alpha), expected com as
        tolerâncias explícitas do ensaio.
        """
        for theta in [-2.3, 0., .71]:
            for offset, d, a, alpha in DH:
                expected = transform(rz(theta+offset)) @ transform(p=[0,0,d]) @ transform(p=[a,0,0]) @ transform(rx(alpha))
                np.testing.assert_allclose(dh_matrix(theta+offset,d,a,alpha), expected, atol=1e-15)

    def test_known_zero_flange(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: known zero flange.

                Contrato assert_allclose: T[:3, 3], [0.087, 0, 0.1542].
                Compara numericamente T[:3, 3], [0.087, 0, 0.1542] com as tolerâncias explícitas
        do ensaio.
                Contrato assert_allclose: T[:3, :3], np.diag([1, -1, -1]).
                Compara numericamente T[:3, :3], np.diag([1, -1, -1]) com as tolerâncias
        explícitas do ensaio.
        """
        T = Kinematics().fk(np.zeros(6), tcp=False)
        np.testing.assert_allclose(T[:3,3], [.087,0,.1542], atol=1e-15)
        np.testing.assert_allclose(T[:3,:3], np.diag([1,-1,-1]), atol=1e-15)

    def test_rotations_and_homogeneous_structure(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: rotations and homogeneous structure.

                Compara s.frames.shape com (7, 4, 4).
        """
        rng = np.random.default_rng(20261101)
        for model in ["nominal","mjcf"]:
            kin = Kinematics(model)
            for q in rng.uniform(LIMITS[:,0],LIMITS[:,1],(100,6)):
                validate_transform(kin.fk(q))
                s = kin.state(q)
                self.assertEqual(s.frames.shape,(7,4,4))

    def test_invalid_inputs(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid inputs.

                Exige rejeição por ValueError.
        """
        for q in [[0]*5, [[0]*6], [np.nan]*6, [np.inf]*6]:
            with self.assertRaises(ValueError): Kinematics().fk(q)
        with self.assertRaises(ValueError): Kinematics("unknown")
        with self.assertRaises(ValueError): validate_transform(np.diag([1,1,-1,1]))

    def test_joint6_does_not_change_flange_position(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: joint6 does not change flange position.

                Contrato assert_allclose: T[:3, 3], kin.fk(q, False)[:3, 3].
                Compara numericamente T[:3, 3], kin.fk(q, False)[:3, 3] com as tolerâncias
        explícitas do ensaio.
        """
        q=np.array([.4,-.3,1.2,.3,.5,-.2])
        for model in ["nominal","mjcf"]:
            kin=Kinematics(model)
            T=kin.fk(q,False)
            for a in [-5,0,2]:
                q[5]=a
                np.testing.assert_allclose(T[:3,3],kin.fk(q,False)[:3,3],atol=1e-15)

    def test_tcp_transform(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: tcp transform.

                Contrato assert_allclose: k.fk(q), k.fk(q, False) @ transform(p=TCP_OFFSET).
                Compara numericamente k.fk(q), k.fk(q, False) @ transform(p=TCP_OFFSET) com as
        tolerâncias explícitas do ensaio.
        """
        q=np.array([.3,-.2,1.4,.6,.8,-.4])
        for model in ["nominal","mjcf"]:
            k=Kinematics(model)
            np.testing.assert_allclose(k.fk(q),k.fk(q,False)@transform(p=TCP_OFFSET),atol=1e-15)

    def test_geometric_jacobian_finite_difference(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: geometric jacobian finite difference.

                Contrato assert_allclose: k.jacobian(q), k.finite_difference_jacobian(q, h).
                Compara numericamente k.jacobian(q), k.finite_difference_jacobian(q, h) com as
        tolerâncias explícitas do ensaio.
        """
        rng=np.random.default_rng(1997)
        for model in ["nominal","mjcf"]:
            k=Kinematics(model)
            for q in [np.zeros(6), LIMITS[:,0]+1e-4, LIMITS[:,1]-1e-4, *rng.uniform(-.5,1.5,(20,6))]:
                for h in [1e-5,1e-6]:
                    np.testing.assert_allclose(k.jacobian(q),k.finite_difference_jacobian(q,h),atol=2e-9,rtol=1e-7)

    def test_mjcf_pose_and_jacobian(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: mjcf pose and jacobian.

                Contrato assertLess: np.linalg.norm(pose_error(k.fk(q, tcp), T)), 2e-14.
                Contrato assert_allclose: k.jacobian(q, tcp), np.vstack([jp, jr])[:, :6].
                Compara numericamente k.jacobian(q, tcp), np.vstack([jp, jr])[:, :6] com as
        tolerâncias explícitas do ensaio.
        """
        m=mujoco.MjModel.from_xml_path(str(MODEL)); d=mujoco.MjData(m)
        k=Kinematics("mjcf"); rng=np.random.default_rng(404)
        for q in [np.zeros(6),LIMITS[:,0]+1e-5,LIMITS[:,1]-1e-5,*rng.uniform(LIMITS[:,0],LIMITS[:,1],(128,6))]:
            d.qpos[:6]=q; d.qpos[6:]=[-.004,.004]
            mujoco.mj_forward(m,d)
            for name,tcp in [("attachment_site",False),("end_effector",True)]:
                sid=m.site(name).id
                T=transform(d.site_xmat[sid].reshape(3,3),d.site_xpos[sid])
                self.assertLess(np.linalg.norm(pose_error(k.fk(q,tcp),T)),2e-14)
                jp=np.zeros((3,m.nv)); jr=jp.copy()
                mujoco.mj_jacSite(m,d,jp,jr,sid)
                np.testing.assert_allclose(k.jacobian(q,tcp),np.vstack([jp,jr])[:,:6],atol=1e-14)

    def test_nominal_model_is_not_claimed_exact(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: nominal model is not claimed exact.

                Contrato assertGreater: np.linalg.norm(a[:3, 3] - b[:3, 3]), 0.0001.
                Contrato assertLess: np.linalg.norm(a[:3, 3] - b[:3, 3]), 0.003.
                Contrato assertLess: np.linalg.norm(so3_log(a[:3, :3] @ b[:3, :3].T)), 0.0001.
        """
        a=Kinematics().fk(np.zeros(6),False)
        b=Kinematics("mjcf").fk(np.zeros(6),False)
        self.assertGreater(np.linalg.norm(a[:3,3]-b[:3,3]),1e-4)
        self.assertLess(np.linalg.norm(a[:3,3]-b[:3,3]),.003)
        self.assertLess(np.linalg.norm(so3_log(a[:3,:3]@b[:3,:3].T)),1e-4)

    def test_singularity_and_so3_extremes(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: singularity and so3 extremes.

                Contrato assertLess:
        scaled_singular_values(Kinematics().jacobian(np.zeros(6)))[-1], 1e-12.
                Contrato assertAlmostEqual: np.linalg.norm(so3_log(rx(a))), a.
        """
        self.assertLess(scaled_singular_values(Kinematics().jacobian(np.zeros(6)))[-1],1e-12)
        for a in [0.,1e-12,np.pi-1e-10,np.pi]:
            self.assertAlmostEqual(np.linalg.norm(so3_log(rx(a))),a,places=10)

if __name__=="__main__": unittest.main()
