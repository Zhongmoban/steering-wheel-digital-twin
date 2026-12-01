import copy
import hashlib
import json
import math
import sys
import threading
import time
import unittest
from unittest import mock
import urllib.error
import urllib.request
from trajectory import default_route,validate_route,segments,import_route
from controller import Workbench,Simulator,Adapter,load_sdk,runtime_info
from app import create_server

class InstantSimulator(Simulator):
    def joint_move(self,q,*args):
        result=super().joint_move(q,*args);self.q=list(q);self.target=None
        self.tcp=list(min(self.candidates,key=lambda p:sum(abs(a-b) for a,b in zip(p['joints'],q)))['tcp'])
        return result

class RouteTests(unittest.TestCase):
    def setUp(self):self.points=default_route()
    def test_original_points_and_turns(self):
        self.assertEqual(len(self.points),4)
        self.assertAlmostEqual(math.degrees(self.points[0]['joints'][4]),270.697260208,places=6)
    def test_offline_and_live_route(self):
        points=self.points;offline=segments(points)
        origin=dict(name='起点0',joints=[0]*6,tcp=[0]*6)
        live=segments(points,origin)
        self.assertEqual(len(offline),6);self.assertEqual(len(live),8)
        self.assertEqual(live[0]['start'],origin['joints']);self.assertEqual(live[-1]['end'],origin['joints'])
        self.assertEqual(offline[-1]['end'],points[0]['joints'])
        self.assertEqual(live[3]['speed'],5);self.assertEqual(live[-4]['speed'],5)
    def test_import_formats(self):
        value=json.dumps({'points':self.points});self.assertEqual(import_route('x.json',value),self.points)
        row={'joint_rad':self.points[0]['joints'],'tcp_xyz_mm_rxryrz_rad':self.points[0]['tcp'],'tool_id':2,'user_frame_id':0}
        self.assertEqual(len(import_route('x.jsonl',json.dumps(row)+'\n'+json.dumps(row))),2)
    def test_reject_invalid_numbers(self):
        for key,v in [('speed',0),('speed',11),('dwell',-1),('joints',[True]*6),('tcp',[float('nan')]*6)]:
            values=copy.deepcopy(self.points);values[0][key]=v
            with self.assertRaises(ValueError):validate_route(values)

class RuntimeTests(unittest.TestCase):
    def test_report_actual_interpreter(self):
        info=runtime_info()
        self.assertEqual(info['version'],'.'.join(map(str,sys.version_info[:3])))
        self.assertEqual(info['executable'],sys.executable)
    def test_reject_wrong_python_before_loading_binary(self):
        for version in [(3,14,7),(3,12,0)]:
            with mock.patch('controller.sys.version_info',version),mock.patch('controller.importlib.util.spec_from_file_location') as loader:
                with self.assertRaisesRegex(RuntimeError,'Python版本不匹配'):load_sdk()
                loader.assert_not_called()
    def test_reject_32_bit_before_loading_binary(self):
        with mock.patch('controller.sys.maxsize',2**31-1),mock.patch('controller.importlib.util.spec_from_file_location') as loader:
            with self.assertRaisesRegex(RuntimeError,'Python版本不匹配'):load_sdk()
            loader.assert_not_called()

class SessionTests(unittest.TestCase):
    def setUp(self):
        self.c=Workbench(default_route(),robot_factory=InstantSimulator)
        self.c.connect('mock','127.0.0.1','test-client')
        end=time.monotonic()+2
        while not self.c.snapshot()['connected'] and time.monotonic()<end:time.sleep(.01)
        self.assertTrue(self.c.snapshot()['connected'])
    def tearDown(self):
        self.c.stop.set();self.c.close.set();self.c.thread.join(timeout=3)
    def test_no_commands_on_connection(self):self.assertEqual(self.c.robot.commands,[])
    def test_offline_cannot_execute(self):
        p=self.c.prepare(default_route(),False,'test-client');self.c.review(p['id'],'test-client')
        with self.assertRaisesRegex(ValueError,'离线'):self.c.execute(p['id'],'test-client','')
        self.assertEqual(self.c.robot.commands,[])
    def test_must_review_and_own(self):
        p=self.c.prepare(default_route(),True,'test-client')
        with self.assertRaises(ValueError):self.c.review(p['id'],'other-client')
        with self.assertRaises(ValueError):self.c.execute(p['id'],'test-client','')
        self.assertEqual(self.c.robot.commands,[])
    def test_start_drift_rejected(self):
        p=self.c.prepare(default_route(),True,'test-client');self.c.review(p['id'],'test-client')
        self.c.robot.q[0]+=.01;time.sleep(.1)
        with self.assertRaisesRegex(ValueError,'偏离'):self.c.execute(p['id'],'test-client','')
        self.assertEqual(self.c.robot.commands,[])
    def test_final_precommand_drift(self):
        p=self.c.prepare(default_route(),True,'test-client');raw=self.c.plans[p['id']]
        self.c.lease=time.monotonic();self.c.robot.q[0]+=.01
        with self.assertRaisesRegex(ValueError,'偏离'):Adapter(self.c.robot,self.c,raw).joint_move([0]*6,0,False,.1)
        self.assertEqual(self.c.robot.commands,[])
    def test_watchdog(self):
        self.c.lease=time.monotonic()-3
        with self.assertRaises(RuntimeError):self.c.check_stop()
    def test_preview_expiry(self):
        p=self.c.prepare(default_route(),True,'test-client');self.c.plans[p['id']]['created']-=601
        with self.assertRaises(ValueError):self.c.review(p['id'],'test-client')
    def test_full_simulated_cycle(self):
        q0=list(self.c.robot.q);p=self.c.prepare(default_route(),True,'test-client');self.c.review(p['id'],'test-client');self.c.execute(p['id'],'test-client','')
        end=time.monotonic()+12
        while self.c.snapshot()['running'] and time.monotonic()<end:
            self.c.heartbeat('test-client');time.sleep(.05)
        s=self.c.snapshot();self.assertFalse(s['running']);self.assertEqual(s['error'],'');self.assertEqual(len(self.c.robot.commands),8);self.assertEqual(self.c.robot.q,q0)
        with self.assertRaises(ValueError):self.c.execute(p['id'],'test-client','')

class HttpTests(unittest.TestCase):
    def setUp(self):
        self.server,self.c=create_server(0,Workbench(default_route(),robot_factory=InstantSimulator))
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start();self.base='http://127.0.0.1:%d'%self.server.server_port
        with urllib.request.urlopen(self.base+'/api/bootstrap') as r:self.token=json.load(r)['token']
    def tearDown(self):self.c.close.set();self.c.stop.set();self.server.shutdown();self.server.server_close()
    def request(self,path,body=None,headers=None):
        h={'X-Twin-Token':self.token};h.update(headers or {})
        req=urllib.request.Request(self.base+path,data=json.dumps(body).encode() if body is not None else None,headers=h)
        with urllib.request.urlopen(req) as r:return json.load(r)
    def test_auth_and_cross_origin(self):
        with self.assertRaises(urllib.error.HTTPError) as e:self.request('/api/state',headers={'X-Twin-Token':'bad'})
        self.assertEqual(e.exception.code,403)
        with self.assertRaises(urllib.error.HTTPError) as e:self.request('/api/connect',{},headers={'Origin':'https://example.com'})
        self.assertEqual(e.exception.code,403)
    def test_prepare_and_review_without_moving(self):
        p=self.request('/api/prepare',dict(client='test-client',points=default_route(),useLive=False))['data']
        self.assertFalse(p['fromLive']);self.assertEqual(len(p['segments']),6)
        self.assertTrue(self.request('/api/review',dict(client='test-client',planId=p['id']))['ok'])
        self.assertFalse(self.request('/api/state')['data']['connected'])
    def test_no_private_static_files(self):
        for path in ['/controller.py','/vendor/jaka/jkrc.pyd','/../app.py']:
            with self.assertRaises(urllib.error.HTTPError):urllib.request.urlopen(self.base+path)
    def test_bootstrap_reports_actual_runtime(self):
        boot=self.request('/api/bootstrap')
        self.assertEqual(boot['python'],runtime_info()['version'])
        self.assertEqual(boot['runtime'],runtime_info())

if __name__=='__main__':unittest.main()
