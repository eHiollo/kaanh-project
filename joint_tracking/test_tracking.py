import json
import socket
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET
import numpy as np
from analyze import errors, first_sustained, analytic_limits
from client import packet, Client
from prepare import ROOT,prepare,validate,check_ports
from trajectory import load,build
from timed_client import encode_target, TimedJointClient
from unittest.mock import Mock


class TrackingTests(unittest.TestCase):
    def test_completion_uses_reported_capture_band(self):
        commands=Mock()
        commands.command.return_value=dict(stream_id=9,active=True,reason=0,
            final_reference_reached=True,consumed=1,parameters={'endpoint_tolerance_deg':.5})
        commands.state.return_value={'motion_msg':{'motor_pos':[.45]*12}}
        client=TimedJointClient(command_client=commands)
        client.stream_id=9;client.index=1;client.ended=True;client.last_position_deg=[0]*12
        try:
            for tolerance,passes in [(None,True),(.3,False)]:
                clock=iter(i*.02 for i in range(100))
                with patch('timed_client.time.monotonic',side_effect=lambda:next(clock)),patch('timed_client.time.sleep'):
                    if passes:self.assertEqual(client.wait_finished(timeout_s=.2,stable_s=0)['consumed'],1)
                    else:
                        with self.assertRaises(TimeoutError):client.wait_finished(timeout_s=.2,stable_s=0,position_tolerance_deg=tolerance)
        finally:client.socket.close()

    def test_remote_target_host_without_robot_connection(self):
        commands=Mock()
        with patch('timed_client.socket.socket') as create:
            robot=TimedJointClient(command_client=commands,host='192.168.0.150',udp_port=10000)
            robot.stream_id=9;robot.send([.1]*12)
            body,destination=create.return_value.sendto.call_args.args
            self.assertEqual(destination,('192.168.0.150',10000))
            self.assertEqual(json.loads(body)['position_rad'],[.1]*12)
            self.assertEqual(commands.mock_calls,[])

    def test_remote_command_and_plan_hosts_without_network(self):
        with patch('client.websocket.create_connection') as connect,patch('client.threading.Thread'):
            c=Client(port=5999,host='192.168.0.150',plan_port=5888)
            c.start_plan('timed_aj')
            self.assertEqual([call.args[0] for call in connect.call_args_list],
                             ['ws://192.168.0.150:5999','ws://192.168.0.150:5888'])
            c.close()

    def test_upstream_start_uses_hardware_selected_A(self):
        commands=Mock()
        commands.command.side_effect=[dict(active=False,stream_id=8),dict(active=True,ready=True,stream_id=9)]
        commands.state.return_value={'robot_msg':dict(op_mode='Manual',activate='Enabled',status='Normal',motion='Stopped')}
        client=TimedJointClient(command_client=commands)
        try:
            self.assertEqual(client.start()['stream_id'],9)
            commands.start_plan.assert_called_once_with('timed_aj')
        finally:client.socket.close()

    def test_40ms_baseline_remains_selectable(self):
        commands=Mock()
        commands.command.side_effect=[dict(active=False,stream_id=8),dict(active=True,ready=True,stream_id=9)]
        commands.state.return_value={'robot_msg':dict(op_mode='Manual',activate='Enabled',status='Normal',motion='Stopped')}
        client=TimedJointClient(command_client=commands)
        try:
            client.start(delay=.04)
            commands.start_plan.assert_called_once_with('timed_aj --delay=0.04')
        finally:client.socket.close()

    def test_tuning_override_is_rejected_before_robot_access(self):
        commands=Mock();client=TimedJointClient(command_client=commands)
        try:
            for options in [dict(omega=30),dict(delay=.1),dict(jerk_deg_s3=10000),dict(lookahead=2),
                            dict(velocity_ff=0),dict(acceleration_ff=1),dict(velocity_bandwidth_hz=4),
                            dict(terminal_ff_time_s=0),dict(startup_ff_time_s=.04),dict(omega=float('nan'))]:
                with self.assertRaises(ValueError):client.start(**options)
            commands.assert_not_called()
            self.assertEqual(commands.mock_calls,[])
        finally:client.socket.close()

    def test_timed_protocol_keeps_radians_and_rejects_bad_targets(self):
        body=json.loads(encode_target(3,9,[.1]*12,True))
        self.assertEqual(body,dict(stream_id=3,index=9,position_rad=[.1]*12,final=True))
        for values in ([0]*14,[0]*11,[float('nan')]*12):
            with self.assertRaises(ValueError):encode_target(1,0,values)
        with self.assertRaises(ValueError):encode_target(0,0,[0]*12)
        with self.assertRaises(ValueError):encode_target(1,-1,[0]*12)
    def test_sample_and_mapping(self):
        a,initial,events=load()
        tr=build()
        np.testing.assert_allclose(tr['q'][0,:6],np.rad2deg(a[0,7:13]))
        np.testing.assert_allclose(tr['q'][0,6:],np.rad2deg(a[0,:6]))
        self.assertEqual(len([x for x in events if x['event']=='sent']),40)
        self.assertEqual(tr['q'].shape,(20,12))
        self.assertEqual(tr['positions'].shape,(20,12))
        np.testing.assert_array_equal(tr['positions'],tr['q'])
        np.testing.assert_allclose(tr['times'],np.arange(20)/30)
        self.assertEqual(tr['unselected_prediction_points_sent'],0)

    def test_packet_header_units_and_no_grippers(self):
        wire=packet(7,np.arange(12,dtype=float))
        size,seq,*_=struct.unpack('<IIQqqq',wire[:40])
        self.assertEqual(size,len(wire)-40)
        body=json.loads(wire[40:].rstrip(b'\0'))
        self.assertEqual(seq,0)
        self.assertEqual(body['motor_pos'],list(range(12)))
        self.assertFalse(body['filter'])
        with self.assertRaises(ValueError):packet(1,[0]*14)
        with self.assertRaises(ValueError):packet(1,[float('nan')]*12)

    def test_interpolation_through_original_times_and_hold(self):
        for hz in (60,125,250):
            tr=build('spline',hz)
            np.testing.assert_allclose(tr['spline'](tr['knots']),tr['q'],atol=1e-12)
            np.testing.assert_array_equal(tr['positions'][-1],tr['q'][-1])
            self.assertAlmostEqual(tr['duration'],20/30)
            for order in (0,1,2):
                knot=tr['knots'][8]
                np.testing.assert_allclose(tr['spline'](knot-1e-10,order),
                                           tr['spline'](knot+1e-10,order),atol=1e-4)
            self.assertGreater(np.ptp(tr['positions'][:3,0]),0)

    def test_historical_send_origin_not_shifted(self):
        tr=build('historical',60)
        self.assertGreater(tr['times'][0],.01)
        self.assertLess(tr['times'][0],.02)
        self.assertEqual(tr['positions'].shape,(40,12))

    def test_constructed_blocks_labelled(self):
        tr=build('spline',250,3)
        self.assertTrue(tr['constructed'])
        self.assertEqual(tr['q'].shape,(60,12))
        self.assertAlmostEqual(tr['duration'],2)
        np.testing.assert_allclose(tr['q'][20]-tr['q'][19],tr['q'][19]-tr['q'][18])

    def test_bounded_long_stream_is_within_model_limits(self):
        tr=build('raw30',30,10,'bounded_sine')
        self.assertTrue(tr['constructed'])
        self.assertEqual(tr['positions'].shape,(200,12))
        self.assertAlmostEqual(tr['duration'],200/30)
        limits=analytic_limits(tr['spline'],ROOT/'kaanh.xml')
        self.assertFalse(any(x[k] for x in limits for k in
                             ('position_exceeded','velocity_exceeded','acceleration_exceeded')))
        np.testing.assert_allclose(tr['q'][40],tr['q'][0],atol=1e-12)

    def test_virtual_config_preserves_limits(self):
        with tempfile.TemporaryDirectory() as d:
            dest=prepare(Path(d)/'runtime')
            before=ET.parse(ROOT/'kaanh.xml').getroot()
            after=ET.parse(dest/'kaanh.xml').getroot()
            self.assertTrue(all(x.get('is_virtual')=='true' for x in after.findall('.//EthercatSlave')))
            for a,b in zip(before.findall('.//MotorConfig'),after.findall('.//MotorConfig')):
                self.assertEqual(a.attrib,b.attrib)
            for a,b in zip(before.findall('.//Motion'),after.findall('.//Motion')):
                self.assertEqual(a.attrib,b.attrib)
            with patch('prepare.check_ports',return_value=[]):validate(dest/'kaanh.xml')
            after.find('.//EthercatSlave').set('is_virtual','false')
            ET.ElementTree(after).write(dest/'kaanh.xml')
            with self.assertRaises(ValueError):validate(dest/'kaanh.xml')

    def test_parallel_session_refuses_host_namespace_before_creating_runtime(self):
        from replay import Session
        import os
        with tempfile.TemporaryDirectory() as d:
            output=Path(d)/'must-not-exist'
            env={'JT_PARALLEL_VIRTUAL':'1','JT_HOST_NETNS':os.readlink('/proc/self/ns/net')}
            with patch.dict(os.environ,env):
                with self.assertRaisesRegex(RuntimeError,'separate network namespace'):Session(output,timed=True)
            self.assertFalse(output.exists())

    def test_parallel_virtual_ports_and_mutable_resources_are_separate(self):
        with tempfile.TemporaryDirectory() as d:
            dest=prepare(Path(d)/'parallel',port_offset=10000)
            before=ET.parse(ROOT/'kaanh.xml').getroot();after=ET.parse(dest/'kaanh.xml').getroot()
            for a,b in zip(before.iter(),after.iter()):
                # Plan registration below intentionally changes element layout.
                if a.tag!=b.tag:break
                for key in ('port','file_socket_port'):
                    if a.get(key) and a.tag!='CameraInfo':self.assertEqual(int(b.get(key)),int(a.get(key))+10000)
            self.assertEqual(after.find('.//ModbusTcpServer').get('port'),'10502')
            self.assertEqual(after.find('.//ModbusTcpServer').get('ip'),'127.0.0.1')
            self.assertEqual(after.find('.//System').get('file_socket_port'),'16789')
            manifest=json.loads((dest/'manifest.json').read_text())
            for port in ('5867','5888','5999','9998','9999'):
                self.assertEqual(manifest['port_map'][port],int(port)+10000)
            self.assertFalse((dest/'doc').is_symlink())
            self.assertFalse((dest/'translate_resources').is_symlink())
            self.assertEqual(after.find('.//System').get('mount_dir'),str(dest/'media'))
            with patch('prepare.check_ports',return_value=[]):validate(dest/'kaanh.xml')
            for a,b in zip(before.findall('.//MotorConfig'),after.findall('.//MotorConfig')):
                self.assertEqual(a.attrib,b.attrib)

    def test_occupied_port_is_rejected(self):
        with tempfile.TemporaryDirectory() as d, socket.socket() as s:
            s.bind(('0.0.0.0',0));s.listen()
            p=Path(d)/'test.xml';p.write_text(f'<root><Socket port="{s.getsockname()[1]}"/></root>')
            with self.assertRaises(RuntimeError):check_ports(p)
            self.assertGreater(s.fileno(),0)

    def test_no_invalid_zero_or_time_shift_acceptance(self):
        t=np.arange(0,1.001,.004)
        ref=np.repeat(t[:,None],12,axis=1)
        delayed=np.maximum(ref-.1,0)
        self.assertGreater(min(errors(delayed,ref)['rms_deg']),.09)
        delayed[0,0]=float('nan')
        with self.assertRaises(ValueError):errors(delayed,ref)
        self.assertAlmostEqual(first_sustained(t,t>=.7),.7,places=2)
        with self.assertRaises(ValueError):first_sustained(np.array([0.,.01,.005]),np.ones(3,dtype=bool))
        gap_time=np.array([0.,.004,.1,.104,.108])
        self.assertIsNone(first_sustained(gap_time,np.ones(5,dtype=bool)))
        tr=build('spline',250)
        limits=analytic_limits(tr['spline'],ROOT/'kaanh.xml')
        self.assertEqual(len(limits),12)
        self.assertGreater(max(x['amax_deg_s2'] for x in limits),0)


if __name__=='__main__':unittest.main()
