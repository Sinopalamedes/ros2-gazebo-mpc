import math
import unittest
from vehicle_execution.control_contract import failure_timing_evidence


class FailureTimingTests(unittest.TestCase):
    def test_absent_response_is_not_invented_timing(self):
        self.assertEqual(failure_timing_evidence(None,None,100.1,'owned'),{})

    def test_correlated_late_response_keeps_numeric_timing_only(self):
        response=dict(request_id='owned',diagnostic=dict(server_elapsed_s=.05,server_tf_lookup_s=.01,
            server_controller_s=.03,token='must not be copied',acceleration=99))
        evidence=failure_timing_evidence(response,100.09,100.11,'owned')
        self.assertAlmostEqual(evidence['result_received_monotonic_s'],100.09)
        self.assertAlmostEqual(evidence['client_receive_to_failure_s'],.02)
        self.assertEqual(evidence['received_server_timing']['server_elapsed_s'],.05)
        self.assertNotIn('token',str(evidence))
        self.assertNotIn('acceleration',str(evidence))

    def test_wrong_id_and_invalid_numbers_are_not_evidence(self):
        self.assertEqual(failure_timing_evidence(dict(request_id='old'),100.,100.1,'owned'),{})
        for value in (True,math.nan,-1):
            response=dict(request_id='owned',diagnostic=dict(server_elapsed_s=value))
            evidence=failure_timing_evidence(response,100.,100.1,'owned')
            self.assertEqual(evidence['received_server_timing'],{})
        self.assertEqual(failure_timing_evidence(dict(request_id='owned'),101.,100.,'owned'),{})


if __name__=='__main__':unittest.main()
