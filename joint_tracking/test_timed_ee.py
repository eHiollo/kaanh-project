import json
import math
import unittest
from unittest.mock import Mock,patch
from timed_ee_client import TimedEeClient,encode_ee_target

POSES=[[.4,-.2,.3,0,0,0,1],[-.4,.2,.3,0,0,0,-1]]

class TimedEeTests(unittest.TestCase):
    def test_wire_order_units_and_fixed_frame(self):
        doc=json.loads(encode_ee_target(8,0,POSES))
        self.assertEqual(doc,dict(stream_id=8,index=0,pose_m_quat=POSES,frame='wobj0',tool='tool0',final=False))
        self.assertNotIn('position_rad',doc)

    def test_bad_shapes_numbers_and_quaternions(self):
        for poses in (POSES[:1],[[0]*6,[0]*7],[[0]*7,[0]*7],[[math.nan,0,0,0,0,0,1],POSES[1]],[[0,0,0,0,0,0,2],POSES[1]]):
            with self.assertRaises(ValueError):encode_ee_target(1,0,poses)
        for sid,idx in [(0,0),(1,-1),(True,0),(1,False)]:
            with self.assertRaises(ValueError):encode_ee_target(sid,idx,POSES)

    def test_start_uses_ee_command_and_status(self):
        commands=Mock();commands.command.side_effect=[dict(active=False,stream_id=8),dict(active=True,ready=True,stream_id=9,control_space='ee')]
        commands.state.return_value={'robot_msg':dict(op_mode='Manual',activate='Enabled',status='Normal',motion='Stopped')}
        client=TimedEeClient(command_client=commands)
        try:
            self.assertEqual(client.start()['stream_id'],9)
            commands.start_plan.assert_called_once_with('timed_ee')
            self.assertTrue(all(c.args==('tee_status',) for c in commands.command.call_args_list))
        finally:client.socket.close()

    def test_send_once_no_command_queries_and_final_ownership(self):
        commands=Mock()
        with patch('timed_ee_client.TimedJointClient.__init__',return_value=None):
            client=TimedEeClient()
            client.socket=Mock();client.commands=commands;client.host='192.168.0.150';client.udp_port=10000
            client.stream_id=8;client.index=0;client.ended=False
            for i in range(20):self.assertEqual(client.send(POSES,final=i==19),i)
            self.assertEqual(client.socket.sendto.call_count,20)
            self.assertEqual(commands.mock_calls,[])
            docs=[json.loads(c.args[0]) for c in client.socket.sendto.call_args_list]
            self.assertEqual([d['index'] for d in docs],list(range(20)))
            self.assertFalse(any(d['final'] for d in docs[:-1]));self.assertTrue(docs[-1]['final'])
            with self.assertRaises(RuntimeError):client.send(POSES)

    def test_completion_reads_joint_band_and_command_velocity(self):
        commands=Mock();commands.command.return_value=dict(stream_id=9,active=True,reason=0,control_space='ee',final_reference_reached=True,endpoint_capture_complete=True,consumed=1,parameters={'endpoint_tolerance_deg':0},command_joint_rad=[0]*12,joint_goal_rad=[0]*12,command_joint_velocity_rad_s=[0]*12,endpoint_position_error_m=[.0005]*2,endpoint_position_tolerance_m=.001,endpoint_orientation_error_rad=[0]*2,endpoint_orientation_tolerance_rad=.00174533)
        client=TimedEeClient(command_client=commands);client.stream_id=9;client.index=1;client.ended=True
        try:
            with patch('timed_ee_client.time.sleep'):
                self.assertEqual(client.wait_finished(stable_s=0)['consumed'],1)
            self.assertEqual(commands.state.call_count,0)
        finally:client.socket.close()

    def test_cartesian_completion_cannot_pass_on_joint_state_alone(self):
        commands=Mock();commands.command.return_value=dict(stream_id=9,active=True,reason=0,control_space='ee',final_reference_reached=True,endpoint_capture_complete=True,consumed=1,parameters={'endpoint_tolerance_deg':0},command_joint_rad=[0]*12,joint_goal_rad=[0]*12,command_joint_velocity_rad_s=[0]*12,endpoint_position_error_m=[.006]*2,endpoint_position_tolerance_m=.001,endpoint_orientation_error_rad=[0]*2,endpoint_orientation_tolerance_rad=.00174533)
        client=TimedEeClient(command_client=commands);client.stream_id=9;client.index=1;client.ended=True
        clock=iter(i*.02 for i in range(100))
        try:
            with patch('timed_ee_client.time.sleep'),patch('timed_ee_client.time.monotonic',side_effect=lambda:next(clock)):
                with self.assertRaises(TimeoutError):client.wait_finished(timeout_s=.1,stable_s=0)
        finally:client.socket.close()

    def test_low_speed_near_target_still_waits_for_capture_completion(self):
        commands=Mock();commands.command.return_value=dict(stream_id=9,active=True,reason=0,control_space='ee',final_reference_reached=True,endpoint_capture_complete=False,consumed=1,parameters={'endpoint_tolerance_deg':.3},command_joint_rad=[0]*12,joint_goal_rad=[0]*12,command_joint_velocity_rad_s=[0]*12,endpoint_position_error_m=[.0005]*2,endpoint_position_tolerance_m=.002,endpoint_orientation_error_rad=[0]*2,endpoint_orientation_tolerance_rad=.00349)
        client=TimedEeClient(command_client=commands);client.stream_id=9;client.index=1;client.ended=True
        clock=iter(i*.02 for i in range(100))
        try:
            with patch('timed_ee_client.time.sleep'),patch('timed_ee_client.time.monotonic',side_effect=lambda:next(clock)):
                with self.assertRaises(TimeoutError):client.wait_finished(timeout_s=.1,stable_s=0)
        finally:client.socket.close()
