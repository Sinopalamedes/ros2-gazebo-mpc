import importlib.util
import math
import unittest


@unittest.skipUnless(all(importlib.util.find_spec(n) for n in ('numpy','scipy','osqp')), 'Requires QP environment')
class ActuatorMpcTests(unittest.TestCase):
    def test_linearization_matches_nonlinear_step_and_jacobian(self):
        import numpy as np
        from vehicle_execution.control import Config
        from vehicle_execution.control.qp_mpc import linearized_actuator_model
        cfg=Config();tau=1.01;z=np.array([1.,2.,.3,.6,.12]);u=np.array([.1,-.2])
        def step(x,v):
            return np.array([x[0]+cfg.dt*x[3]*math.cos(x[2]),x[1]+cfg.dt*x[3]*math.sin(x[2]),
                x[2]+cfg.dt*x[3]*math.tan(x[4])/cfg.wheelbase,x[3]+cfg.dt*v[0],
                v[1]+(x[4]-v[1])*math.exp(-cfg.dt/tau)])
        a,b,c=linearized_actuator_model(z,u,cfg,tau)
        np.testing.assert_allclose(a@z+b@u+c,step(z,u),atol=1e-12)
        for i in range(5):
            dx=np.zeros(5);dx[i]=1e-6
            np.testing.assert_allclose(a[:,i],(step(z+dx,u)-step(z-dx,u))/2e-6,atol=1e-8)
        for i in range(2):
            du=np.zeros(2);du[i]=1e-6
            np.testing.assert_allclose(b[:,i],(step(z,u+du)-step(z,u-du))/2e-6,atol=1e-8)

    def test_measured_state_required_and_failure_clears_cached_control(self):
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc,QpSettings
        cfg=Config();mpc=QpMpc(QpSettings(steering_time_constant_s=1.01))
        result=mpc(State(speed_mps=.3),[[0,0],[3,0]],0,cfg,measured_steer=.1)
        self.assertEqual(result[2]['prediction_state_dimension'],5)
        self.assertAlmostEqual(result[2]['predicted_actual_steer_rad'][0],.1,places=5)
        self.assertLessEqual(abs(result[1]),cfg.steer_rate*cfg.dt+1e-9)
        for value in (None,float('nan'),True,.8):
            with self.assertRaisesRegex(ValueError,'ACTUAL_STEERING_REQUIRED'):
                mpc(State(),[[0,0],[3,0]],0,cfg,measured_steer=value)
            self.assertIsNone(mpc.solver)
            self.assertIsNone(mpc.previous_controls)

    def test_zero_tau_preserves_four_state_model(self):
        from vehicle_execution.control import Config,State
        from vehicle_execution.control.qp_mpc import QpMpc,QpSettings
        r=QpMpc(QpSettings())(State(),[[0,0],[3,0]],0,Config())
        self.assertEqual(r[2]['prediction_state_dimension'],4)
        self.assertEqual(r[2]['predicted_actual_steer_rad'],[])

    def test_explicit_horizon_override_is_bounded_and_recorded(self):
        from vehicle_execution.control import Config,State
        from vehicle_execution.control.qp_mpc import QpMpc,QpSettings
        settings=QpSettings(steering_time_constant_s=1.01,prediction_horizon=25)
        cfg=Config()
        r=QpMpc(settings)(State(),[[0,0],[3,0]],0,cfg,measured_steer=0.)
        self.assertEqual(len(r[2]['predicted_states']),26)
        self.assertEqual(len(r[2]['predicted_actual_steer_rad']),26)
        self.assertEqual(cfg.horizon,15)
        for value in (-1,61,1.5,True):
            with self.assertRaises(ValueError):QpSettings(prediction_horizon=value)
