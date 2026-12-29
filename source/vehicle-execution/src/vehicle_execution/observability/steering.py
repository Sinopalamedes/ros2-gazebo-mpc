"""实际左右轮角 → 后轴中心单轨等效转角；不参与控制或伪造反馈。"""
from collections import deque
import math
from threading import RLock


def equivalent_steer(left, right, wheelbase, track):
    # k=tan(delta)/(L+y*tan(delta)); y=+track/2(left), -track/2(right).
    # 分别换算曲率后取均值，保留两侧差值以暴露非理想Ackermann关系。
    values = (left, right, wheelbase, track)
    if not all(math.isfinite(v) for v in values) or wheelbase <= 0 or track <= 0:
        raise ValueError('INVALID_STEERING_GEOMETRY')
    if max(abs(left), abs(right)) >= math.pi/2:
        raise ValueError('INVALID_STEERING_ANGLE')
    curvatures = []
    for angle, y in ((left, track/2), (right, -track/2)):
        tangent = math.tan(angle)
        denominator = wheelbase + y*tangent
        if denominator <= 1e-6:
            raise ValueError('INVALID_STEERING_GEOMETRY')
        curvatures.append(tangent/denominator)
    return dict(equivalent_steer_rad=math.atan(wheelbase*sum(curvatures)/2),
                left_equivalent_steer_rad=math.atan(wheelbase*curvatures[0]),
                right_equivalent_steer_rad=math.atan(wheelbase*curvatures[1]),
                curvature_disagreement_inv_m=abs(curvatures[0]-curvatures[1]))


class SteeringFeedback:
    def __init__(self, wheelbase, track, max_age_s=0.075):
        self.wheelbase, self.track, self.max_age_s = wheelbase, track, max_age_s
        self.samples = deque(maxlen=100)
        self.rejected = 0
        self.lock = RLock()

    def append(self, stamp_ns, names, positions):
        with self.lock:
            return self._append(stamp_ns, names, positions)

    def _append(self, stamp_ns, names, positions):
        try:
            if (type(stamp_ns) is not int or stamp_ns < 0 or len(names) != len(positions)
                    or len(set(names)) != len(names) or (self.samples and stamp_ns <= self.samples[-1]['stamp_ns'])):
                raise ValueError('INVALID_JOINT_SAMPLE')
            angles = dict(zip(names, positions))
            left, right = angles['front_left_steer'], angles['front_right_steer']
            sample = dict(stamp_ns=stamp_ns, left_steer_rad=left, right_steer_rad=right,
                          **equivalent_steer(left, right, self.wheelbase, self.track))
            self.samples.append(sample)
            return sample
        except (KeyError, TypeError, ValueError, OverflowError):
            self.rejected += 1
            return None

    def at(self, stamp_ns):
        with self.lock:
            return self._at(stamp_ns)

    def _at(self, stamp_ns):
        # Causal alignment: never pair an odometry sample with a future joint sample.
        for sample in reversed(self.samples):
            if sample['stamp_ns'] <= stamp_ns:
                age = (stamp_ns-sample['stamp_ns'])*1e-9
                if age <= self.max_age_s:
                    return dict(sample, age_s=age, valid=True, source='gazebo_joint_state_publisher')
                return dict(valid=False, reason='STALE_JOINT_STATE', age_s=age)
        return dict(valid=False, reason='MISSING_JOINT_STATE')
