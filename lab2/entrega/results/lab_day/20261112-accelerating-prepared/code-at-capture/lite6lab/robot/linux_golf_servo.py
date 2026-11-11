"""Guarded Linux-RT servo adapter. Never used by the Windows/mode-0 entry point.

The caller supplies a fresh verified session, telemetry and an exact saved
trajectory. Simulation review and physical actual feedback remain distinct.
"""
import time
import numpy as np
from ..core.kinematics import Kinematics,LIMITS
from .hardware import checked
from .sdk_guard import motors_ready


def stream(arm,config,table,telemetry,physical,clock=time.perf_counter,sleep=time.sleep):
    t=np.asarray(table['t_s']);targets=np.asarray(table['q_rad'])
    if (t.ndim!=1 or targets.shape!=(len(t),6) or not np.isfinite(targets).all()
            or np.any(np.diff(t)<=0) or np.diff(t).min()<.005 or np.diff(t).max()>.02):
        raise ValueError('Invalid 50..200 Hz servo table')
    if bool(arm.is_simulation_robot)==physical:raise RuntimeError('Simulation/physical selection changed')
    kin=Kinematics('mjcf');sends=[];active=False;complete=False
    quantity='actual' if physical else 'target'
    actual_tcp=bool(np.linalg.norm(np.asarray(config['T_flange_tcp'])[:3,3])>1e-6)
    try:
        checked(arm.set_mode(1),'enter reviewed servo mode');active=True
        checked(arm.set_state(0),'start reviewed servo mode')
        deadline=clock()+2.
        while arm.mode!=1:
            if clock()>deadline:raise TimeoutError('Mode-1 report acknowledgement missing')
            sleep(.005)
        origin=clock()+.05
        for i,(stamp,target) in enumerate(zip(t,targets)):
            due=origin+stamp;remaining=due-clock()
            if remaining>.0003:sleep(remaining-.0003)
            while clock()<due:pass
            before=clock()
            if before-due>.002:raise TimeoutError('Servo deadline missed by more than 2 ms')
            if sends and not .005<=before-sends[-1]['sent_s']<=.02:
                raise TimeoutError('Servo interval outside 5..20 ms; no catch-up burst')
            if (not arm.connected or arm.mode!=1 or arm.state not in (0,1,2) or arm.error_code or arm.warn_code
                    or bool(arm.is_simulation_robot)==physical or not motors_ready(arm)):
                raise RuntimeError('Controller health/mode/motors changed')
            health=arm._lab_report_health
            if not health['reported'] or health['updated'] is None or time.monotonic()-health['updated']>1.:
                raise RuntimeError('Rich report disconnected or stale')
            if telemetry.error or not telemetry.rows:raise RuntimeError('Native telemetry unavailable')
            row=telemetry.rows[-1]
            if before-row['host_receive_perf_counter_s']>.03:raise RuntimeError('Native telemetry stale by more than 30 ms')
            measured=np.asarray(row[quantity+'_q_rad']);qd=np.asarray(row[quantity+'_qd_rad_s'])
            qdd=np.asarray(row[quantity+'_qdd_rad_s2'])
            if not np.isfinite(np.r_[measured,qd,qdd]).all():raise RuntimeError('Nonfinite native feedback')
            if np.max(abs(measured-target))>.03:raise RuntimeError('Joint tracking error above 0.03 rad')
            if np.min(np.minimum(measured-LIMITS[:,0],LIMITS[:,1]-measured))<np.deg2rad(5):
                raise RuntimeError('Actual joint margin below 5 degrees')
            if physical:
                if abs(qd).max()>config['joint_speed_limit_rad_s']+.001:raise RuntimeError('Actual joint speed cap exceeded')
                if abs(qdd).max()>config['joint_acc_limit_rad_s2']+.002:raise RuntimeError('Actual joint acceleration cap exceeded')
                speed=max(np.linalg.norm(kin.jacobian(measured)[:3]@qd),
                          np.linalg.norm(kin.jacobian(measured,tcp=actual_tcp)[:3]@qd))
                if speed>config['tcp_speed_limit_m_s']+.001:raise RuntimeError('Actual TCP speed cap exceeded')
            checked(arm.set_servo_angle_j(target.tolist(),is_radian=True),'reviewed servoj')
            after=clock()
            sends.append(dict(index=i,planned_s=float(stamp),sent_s=before,completed_s=after,lateness_s=before-due))
            if after-before>.002:raise TimeoutError('Servo SDK acknowledgement took more than 2 ms')
        deadline=clock()+2.
        while True:
            if telemetry.error or clock()-telemetry.rows[-1]['host_receive_perf_counter_s']>.03:
                raise RuntimeError('Native telemetry lost at final target')
            if np.max(abs(np.asarray(telemetry.rows[-1][quantity+'_q_rad'])-targets[-1]))<=.001:break
            if clock()>deadline:raise TimeoutError('Actual final target was not reached')
            sleep(.005)
        complete=True
        return sends
    except BaseException as exc:
        exc.servo_sends=sends
        raise
    finally:
        if active and not complete:checked(arm.set_state(4),'stop failed servo motion')
        if complete:
            checked(arm.set_mode(0),'restore mode 0 after completed motion')
            checked(arm.set_state(0),'restore standby after completed motion')
