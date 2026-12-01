"""Single-owner SDK session. No network or hardware connection is made on startup."""
import importlib.util
import ipaddress
import json
import math
import os
import platform
import secrets
import sys
import threading
import time
import urllib.request
from pathlib import Path
from trajectory import motion, validate_route, route_hash, segments, sdk_points
ROOT=Path(__file__).resolve().parent
_dll_handles=[]

def runtime_info():
    return dict(version=platform.python_version(),executable=sys.executable,
                bits=64 if sys.maxsize>2**32 else 32,implementation=platform.python_implementation(),
                sdkCompatible=(os.name=='nt' and sys.maxsize>2**32 and
                               sys.version_info[:2]==(3,8) and platform.python_implementation()=='CPython'))

def require_sdk_runtime():
    info=runtime_info()
    if not info['sdkCompatible']:
        raise RuntimeError('Python版本不匹配：当前为%s %s（%s位），路径：%s。连接实机需要 Windows 64 位 Python 3.8。离线预览和本机模拟可在当前环境使用。'
                           % (info['implementation'],info['version'],info['bits'],info['executable']))

def load_sdk():
    require_sdk_runtime()
    folder=ROOT/'vendor/jaka'
    if not all((folder / filename).is_file() for filename in ('jkrc.pyd', 'jakaAPI.dll')):
        raise RuntimeError('缺少 JAKA SDK。请按 vendor/jaka/README.md 放置 jkrc.pyd 和 jakaAPI.dll。')
    if hasattr(os, 'add_dll_directory'):
        _dll_handles.append(os.add_dll_directory(str(folder)))
    try:
        spec=importlib.util.spec_from_file_location('jkrc', str(folder/'jkrc.pyd'))
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return module
    except (ImportError, OSError, SystemError) as exc:
        raise RuntimeError('SDK加载失败：请使用Python3.8 x64并安装VC++2013 x64运行库。'+str(exc)) from exc

class Simulator:
    def __init__(self, points):
        self.q=list(points[0]['joints']);self.q[0]-=math.radians(3)
        self.tcp=list(points[0]['tcp']);self.target=None;self.last=time.monotonic();self.candidates=list(points)
        self.commands=[]
    def login(self):return (0,)
    def logout(self):return (0,)
    def is_in_servomove(self):return (0,0)
    def joint_move(self, q, mode, block, speed):
        self.commands.append(list(q));self.target=list(q);self.speed=speed;self.last=time.monotonic();return (0,)
    def motion_abort(self):self.target=None;return (0,)
    def get_robot_status(self):
        now=time.monotonic();dt=min(now-self.last,.2);self.last=now
        if self.target is not None:
            d=max(abs(a-b) for a,b in zip(self.target,self.q));t=min(1,self.speed*dt/max(d,1e-12))
            self.q=[a+(b-a)*t for a,b in zip(self.q,self.target)]
            if t>=1:
                self.q=list(self.target);self.target=None
                near=min(self.candidates,key=lambda p:sum(abs(a-b) for a,b in zip(p['joints'],self.q)))
                self.tcp=list(near['tcp'])
        s=[0]*24;s[1]=int(self.target is None);s[2]=s[3]=s[22]=1;s[8]=0;s[9]=2;s[18]=list(self.tcp);s[19]=list(self.q)
        return (0,s)

class Workbench:
    def __init__(self, default, robot_factory=None):
        self.default=default;self.factory=robot_factory;self.lock=threading.RLock();self.thread=None
        self.close=threading.Event();self.stop=threading.Event();self.run_event=threading.Event()
        self.plans={};self.pending=None;self.lease=0;self.events=[];self.robot=None
        self.state=dict(phase='disconnected',mode=None,ip='',connected=False,running=False,joints=None,tcp=None,sampleTime=0,segment=0,totalSegments=0,owner='',session='',error='',message='尚未连接设备',powered=False,enabled=False,inpos=False,tool=None,frame=None)
    def log(self, text):
        with self.lock:
            self.events.append(dict(time=time.strftime('%H:%M:%S'),text=text));self.events=self.events[-100:]
    def update(self, **kw):
        with self.lock:self.state.update(kw)
    def snapshot(self):
        with self.lock:return dict(self.state,events=list(self.events))
    def owned(self,client):
        if not isinstance(client,str) or not 8<=len(client)<=100:raise ValueError('页面会话无效，请刷新')
        if self.state['owner'] and self.state['owner']!=client:raise ValueError('设备由另一个页面会话连接，请在原页面断开后再连接')
    def connect(self, mode, ip, client):
        if mode not in ('mock','real'):raise ValueError('请选择本机模拟或实体机械臂')
        ip=str(ipaddress.IPv4Address(ip))
        with self.lock:
            self.owned(client)
            if self.thread and self.thread.is_alive():raise ValueError('已有设备会话，请先断开')
            if mode=='real' and self.factory is None:
                try:
                    with urllib.request.urlopen('http://127.0.0.1:8092/health',timeout=.4) as response:old=json.load(response)
                    if old.get('service')=='jaka-sync-v1' and old.get('mode')=='real':raise ValueError('旧平台8092实机桥接仍在运行，请先确认停稳并关闭旧桥接，避免两个SDK会话争用')
                except (OSError, urllib.error.URLError):pass
            self.plans.clear();self.pending=None;self.close.clear();self.stop.clear();self.run_event.clear()
            self.update(phase='connecting',mode=mode,ip=ip,owner=client,session=secrets.token_hex(12),connected=False,running=False,joints=None,tcp=None,sampleTime=0,error='',message='正在建立只读连接')
            self.thread=threading.Thread(target=self.worker,daemon=True);self.thread.start()
            self.log('开始%s连接' % ('本机模拟' if mode=='mock' else '实机只读'))
    def disconnect(self, client):
        with self.lock:
            self.owned(client)
            if self.state['running'] or self.run_event.is_set():raise ValueError('请先请求停止，并核对停稳后再断开')
            self.close.set();self.stop.set();self.plans.clear()
            if self.thread and self.thread.is_alive():self.update(phase='disconnecting',message='正在退出设备会话')
    def publish(self,status):
        self.update(connected=True,joints=motion.vector(status[19]),tcp=motion.vector(status[18]),sampleTime=time.time(),inpos=bool(status[1]),powered=bool(status[2]),enabled=bool(status[3]),tool=status[9],frame=status[8])
    def fresh(self):
        if not self.state['connected'] or time.time()-self.state['sampleTime']>1:raise ValueError('没有新鲜反馈，请检查连接')
        if not self.state['inpos']:raise ValueError('机械臂未停稳，无法采集起点')
    def prepare(self, values, use_live, client):
        points=validate_route(values)
        with self.lock:
            if self.state['running']:raise ValueError('运行中不能准备其他轨迹')
            origin=None
            if use_live:
                self.owned(client);self.fresh()
                if (self.state['tool'],self.state['frame'])!=(points[0]['tool'],points[0]['frame']):raise ValueError('当前工具/用户坐标系与轨迹不一致')
                origin=dict(name='实际起点0',joints=list(self.state['joints']),tcp=list(self.state['tcp']))
            plan_id=secrets.token_urlsafe(24)
            plan=dict(id=plan_id,owner=client,points=points,hash=route_hash(points),origin=origin,session=self.state['session'],created=time.monotonic(),reviewed=False,used=False)
            self.plans={plan_id:plan}
            seg=segments(points,origin)
            return dict(id=plan_id,hash=plan['hash'],origin=origin,segments=seg,duration=sum(s['duration']+s['dwell'] for s in seg),fromLive=origin is not None)
    def get_plan(self,plan_id,client):
        p=self.plans.get(plan_id)
        if not p or p['owner']!=client:raise ValueError('预览版本已失效，请重新预览')
        if p['used'] or time.monotonic()-p['created']>600:raise ValueError('预览已使用或超过10分钟，请重新预览')
        return p
    def review(self,plan_id,client):
        with self.lock:
            p=self.get_plan(plan_id,client);p['reviewed']=True
            return dict(reviewed=True,fromLive=p['origin'] is not None)
    def validate_origin(self,p,status=None):
        if p['origin'] is None:raise ValueError('离线预览不能用于执行，请选择包含设备起点的预览')
        if p['session']!=self.state['session']:raise ValueError('设备连接已改变，请重新预览')
        if status is None:
            self.fresh();q=self.state['joints']
        else:
            if status[1]!=1:raise ValueError('实际发送前设备未停稳')
            q=motion.vector(status[19])
        if max(abs(a-b) for a,b in zip(q,p['origin']['joints']))>math.radians(.1):
            self.plans.clear();raise ValueError('当前位置偏离预览起点超过0.1°，已取消，请重新预览')
    def execute(self,plan_id,client,confirm_real):
        with self.lock:
            self.owned(client);p=self.get_plan(plan_id,client)
            if not p['reviewed']:raise ValueError('请先确认已经检查本版预览')
            if self.state['running'] or self.run_event.is_set():raise ValueError('已有执行任务')
            self.validate_origin(p)
            if not self.state['powered'] or not self.state['enabled']:raise ValueError('请先在示教器上完成上电与使能，本平台不会自动上电')
            if self.state['mode']=='real' and confirm_real!='已现场确认路径和实体急停':raise ValueError('执行实机前需要现场确认')
            p['used']=True;self.pending=p;self.lease=time.monotonic();self.stop.clear();self.run_event.set()
            self.update(running=True,phase='running',segment=0,totalSegments=len(p['points'])*2,error='',message='执行已提交，正在核对首段起点')
            self.log('提交轨迹 '+p['hash'][:10])
    def heartbeat(self,client):
        with self.lock:
            self.owned(client);self.lease=time.monotonic()
    def request_stop(self,client):
        with self.lock:
            self.owned(client);self.stop.set();self.log('已请求普通网络停止')
    def check_stop(self):
        if self.stop.is_set() or self.close.is_set() or time.monotonic()-self.lease>2:
            raise RuntimeError('收到停止请求或页面心跳超过2秒，取消后续运动')
    def worker(self):
        robot=None
        try:
            if self.factory:robot=self.factory(self.default)
            elif self.state['mode']=='mock':robot=Simulator(self.default)
            else:robot=load_sdk().RC(self.state['ip'])
            self.robot=robot;motion.checked('登录',robot.login())
            self.publish(motion.read_status(robot));self.update(phase='ready',message='只读反馈已就绪');self.log('连接成功，尚未执行运动')
            while not self.close.is_set():
                self.publish(motion.read_status(robot))
                if self.run_event.is_set():
                    self.run_event.clear();p=self.pending
                    try:
                        self.validate_origin(p,motion.read_status(robot))
                        origin=dict(joints=list(self.state['joints']),tcp=list(self.state['tcp']))
                        if isinstance(robot,Simulator):robot.candidates=p['points']+[origin]
                        motion.ACTION_SETTINGS=[dict(speed_deg=v['speed'],dwell=v['dwell'],timeout=max(180,1440/v['speed']+30)) for v in p['points']]
                        motion.run(Adapter(robot,self,p),sdk_points(p['points']))
                        self.update(message='往返执行完成，已返回本次实际起点');self.log('轨迹执行完成')
                    except BaseException as exc:
                        self.update(error=str(exc),message='执行已中断，不自动返程或恢复');self.log('执行中断：'+str(exc))
                    finally:self.update(running=False,phase='ready');self.pending=None
                self.close.wait(.05)
        except Exception as exc:
            self.update(phase='error',error=str(exc),message='设备连接失败或反馈中断');self.log('连接异常：'+str(exc))
        finally:
            if robot:
                try:motion.checked('登出',robot.logout())
                except Exception as exc:self.log('登出返回异常：'+str(exc))
            self.robot=None
            self.update(connected=False,running=False,sampleTime=0,owner='',phase='error' if self.state['error'] else 'disconnected')

class Adapter:
    def __init__(self,robot,controller,plan):self.robot,self.c,self.plan=robot,controller,plan
    def __getattr__(self,name):return getattr(self.robot,name)
    def login(self):return (0,)
    def logout(self):return (0,)
    def get_robot_status(self):
        self.c.check_stop();v=self.robot.get_robot_status()
        if v and v[0]==0:self.c.publish(v[1])
        return v
    def joint_move(self,*args):
        self.c.check_stop()
        if self.c.state['segment']==0:self.c.validate_origin(self.plan,motion.read_status(self.robot))
        self.c.update(segment=self.c.state['segment']+1)
        return self.robot.joint_move(*args)
