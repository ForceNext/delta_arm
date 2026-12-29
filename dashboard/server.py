#!/usr/bin/env python3
"""Local Delta dashboard. No shared memory access unless --live is explicit."""
import argparse
import json
import math
import mmap
import secrets
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(ROOT/'delta_bottom/tools'), str(ROOT/'ros2_ws/src/Kinematics/scripts')]
import set_angle as shm
from xbox_teleop import DeltaKinematics, check_reachable

kin = DeltaKinematics()
clock = time.monotonic


class Link:
    def __init__(self):
        # Attach only. A missing driver must not create a new control channel.
        self.path = Path('/dev/shm'+shm.SHM_NAME)
        with self.path.open('r+b') as f:
            self.mm = mmap.mmap(f.fileno(), shm.DATA_SIZE)
            self.inode = self.path.stat().st_ino
        self.sem = shm._libc.semget(shm.SEM_KEY, 1, 0)
        if self.sem < 0:
            raise RuntimeError("请先启动 delta_bottom")
        self.data = shm.ArmSharedData.from_buffer(self.mm)

    def snapshot(self):
        shm.sem_p(self.sem)
        try:
            return shm.ArmSharedData.from_buffer_copy(self.mm)
        finally:
            shm.sem_v(self.sem)

    def write(self, expected, q):
        shm.sem_p(self.sem)
        try:
            c = self.data.command
            if c.magic != shm.ARM_SHM_MAGIC or c.seq != expected:
                raise ValueError("下位机已重启或控制权发生变化")
            if q is not None:
                if not all(self.data.status.online):
                    raise ValueError("有电机离线")
                c.theta[:] = q
            c.mode = int(q is not None)
            c.seq += 1
            return c.seq
        finally:
            shm.sem_v(self.sem)


class Panel:
    def __init__(self, live):
        cfg = yaml.safe_load((ROOT/'delta_bottom/configs/hardware_config.yaml').read_text())
        self.j = {k: v[0] for k, v in cfg['joint'].items()}
        self.ports = cfg['serial']['ports']
        self.link = Link() if live else None
        self.lock = threading.Lock()
        self.owner = self.motion = self.expected = None
        self.draw_path = []
        self.drawing = False
        self.settle_since = 0
        self.lease = self.deadline = self.last_sample = self.last_tick = 0
        self.seq = self.prev_seq = self.rate = self.mode = 0
        self.rate_time = self.step_time = clock()
        self.rate_start = None
        self.writes = self.reads = 0
        self.sample_seq = None
        self.alive = False
        self.online = [False]*3
        self.q = self.xy = self.counts = self.command = None
        self.note = ''
        if not live:
            self.command = self.solve([0, 0, 250])
            self.measure(self.command, clock())

    def solve(self, xyz):
        if len(xyz) != 3 or not all(type(x) in (float,int) and math.isfinite(x) for x in xyz):
            raise ValueError('坐标无效')
        ok, why, q = check_reachable(kin, *xyz, self.j['min_pos'], self.j['max_pos'], 138, 300, 150)
        if not ok:
            raise ValueError(why)
        return q

    def measure(self, q, now, counts=None):
        ok, xyz = kin.forward(q)
        if not ok or not all(map(math.isfinite, xyz)):
            return
        self.xy, self.q, self.last_sample = list(xyz), list(q), now
        self.counts = counts if counts is not None else [
            round((v-self.j['offset'][i])*self.j['dir'][i]*self.j['gear_ratio'][i]*51200/360)
            for i,v in enumerate(q)]

    def ready(self, now):
        return self.alive and all(self.online) and now-self.last_sample < .35

    def stop(self, message='', lock=False):
        moving = self.motion is not None
        self.motion = None
        self.draw_path = []
        self.drawing = False
        self.settle_since = 0
        self.note = message
        if lock:
            self.owner = self.expected = None
        if moving:
            if self.link:
                try:
                    self.seq = self.link.write(self.seq, None)
                except (OSError, ValueError) as e:
                    self.owner = self.expected = None
                    self.note = str(e)
            self.mode = 0
            if self.owner:
                self.expected = self.seq

    def tick(self, now):
        if self.link:
            data = self.link.snapshot()
            c, s = data.command, data.status
            if c.magic != shm.ARM_SHM_MAGIC:
                raise ValueError("共享内存版本不匹配")
            if self.owner and c.seq != self.expected:
                self.motion = None  # Do not overwrite another writer.
                self.stop('检测到外部写入，已退出控制', True)
            self.seq, self.mode = c.seq, c.mode
            self.command = list(c.theta) if c.mode == 1 and all(map(math.isfinite,c.theta)) else None
            self.online = list(map(bool, s.online))
            if self.rate_start is None:
                self.write_start, self.read_start = s.write_batches, s.read_batches
                self.rate_start = s.seq
                self.prev_seq = s.seq
            if s.seq != self.prev_seq:
                if s.seq < self.prev_seq:
                    self.last_sample = 0
                    self.sample_seq = None
                    self.write_start, self.read_start = s.write_batches, s.read_batches
                    self.stop('下位机重启', True)
                    self.rate_time, self.rate_start = now, s.seq
                self.last_tick, self.prev_seq = now, s.seq
                # Counters also catch samples published between Python polls.
                if self.sample_seq is not None and s.read_batches != self.sample_seq:
                    self.measure(s.joint_theta, now, list(s.motor_pos))
                self.sample_seq = s.read_batches
            self.alive = now-self.last_tick < .15 and self.last_tick > 0
            if now-self.rate_time >= 1:
                elapsed = now-self.rate_time
                self.rate = round((s.seq-self.rate_start)/elapsed)
                self.writes = round(((s.write_batches-self.write_start)%65536)/elapsed,1)
                self.reads = round(((s.read_batches-self.read_start)%65536)/elapsed,1)
                self.write_start, self.read_start = s.write_batches, s.read_batches
                self.rate_time, self.rate_start = now, s.seq
                if self.link.path.stat().st_ino != self.link.inode:
                    raise ValueError("共享内存已替换，请重启面板")
        else:
            self.online, self.alive = [True]*3, True
            if now-self.last_sample >= .02:
                self.measure(self.command, now)

        if self.owner and (not self.ready(now) or now > self.lease):
            self.stop('反馈过期或连接中断，已锁定', True)
        if not self.motion:
            return
        if now > self.deadline and not self.draw_path:
            self.stop('点动心跳超时，已停发', True)
            return
        if self.draw_path and math.dist(self.xy, self.motion[1]) < .6:
            next_point = self.draw_path.pop(0)
            self.motion = self.xy[:], next_point, self.motion[2]
            self.settle_since = 0
        if now > self.deadline:
            self.stop('点动心跳超时，已停发', True)
            return
        dt = now-self.step_time
        if dt < .01:
            return
        self.step_time = now
        pos, goal, speed = self.motion
        distance = math.dist(pos, goal)
        if distance < .001:
            if math.dist(self.xy, goal) < .5:
                self.stop('绘图完成' if self.drawing else '已到达目标')
                return
            if self.drawing:
                # 实机反馈可能有 0.5~几 mm 的稳态偏差；命令到位后最多等 0.4s，
                # 实测仍到不了 0.5mm 就继续下一个点/结束，避免绘图卡死在某个点。
                if self.settle_since == 0:
                    self.settle_since = now
                if now - self.settle_since > .4:
                    if self.draw_path:
                        next_point = self.draw_path.pop(0)
                        self.motion = self.xy[:], next_point, speed
                        self.settle_since = 0
                        return
                    self.stop('绘图完成')
                    return
        ratio = min(1, speed*min(dt,.025)/max(.001,distance))
        point = [x+(y-x)*ratio for x,y in zip(pos,goal)]
        q = self.solve(point)
        if max(abs(a-b) for a,b in zip(q,self.q)) > 4:
            self.stop('跟随偏差超过 4°，已锁定', True)
            return
        if self.link:
            self.seq = self.expected = self.link.write(self.seq,q)
        self.mode, self.command = 1, q
        self.motion = point, goal, speed

    def action(self, body):
        now = clock()
        op = body['op']
        if op == 'stop':
            self.stop('已停发并锁定', True)
            return {}
        if op == 'arm':
            if self.owner or self.mode or not self.ready(now):
                raise ValueError('请确认三轴在线、反馈新鲜且无其他控制端')
            self.solve(self.xy)
            self.order = 0
            self.owner = secrets.token_hex(16)
            self.expected, self.lease, self.note = self.seq, now+2, ''
            return {'token':self.owner}
        if not self.owner or body.get('token') != self.owner or now > self.lease:
            raise ValueError('控制已锁定')
        if op in ('move','release'):
            # A late start packet must not restart a motion after button release.
            order = body['order']
            if type(order) != int or order <= self.order:
                raise ValueError('忽略过期操作')
            self.order = order
        if op == 'release':
            self.stop()
            return {}
        if op == 'ping':
            self.lease = now+2
            if self.motion and body.get('hold') == self.hold:
                self.deadline = now+.3
            return {}
        if op == 'draw':
            if self.motion or not self.ready(now) or self.mode:
                raise ValueError('当前无法启动运动')
            raw = body.get('path')
            if not isinstance(raw, list) or not 1 <= len(raw) <= 500:
                raise ValueError('绘图路径无效')
            try:
                speed = float(body.get('speed', 10))
            except (TypeError, ValueError):
                raise ValueError('速度无效')
            if not math.isfinite(speed) or not 1 <= speed <= 30:
                raise ValueError('速度应在 1–30 mm/s')
            speed = max(1.0, min(30.0, speed))
            path=[]
            for p in raw:
                if not isinstance(p,list) or len(p)!=3: raise ValueError('绘图点无效')
                try:
                    point=[float(v) for v in p]
                except (TypeError, ValueError):
                    raise ValueError('绘图点无效')
                if not all(map(math.isfinite, point)):
                    raise ValueError('绘图点无效')
                self.solve(point)
                if not path or math.dist(path[-1],point)>1: path.append(point)
            if not path: raise ValueError('绘图路径为空')
            # 预校验整条折线（当前点→首点、相邻点之间）。否则不可达段会在 tick 中
            # 抛异常，run() 会把 alive=False 并锁定面板，而不是友好地报错。
            segments = [self.xy[:]] + path
            for i in range(len(segments)-1):
                a, b = segments[i], segments[i+1]
                steps = max(1, math.ceil(math.dist(a, b)))
                for n in range(1, steps + 1):
                    try:
                        self.solve([x+(y-x)*n/steps for x, y in zip(a, b)])
                    except ValueError as e:
                        raise ValueError(f'绘图路径第 {i + 1} 段经过不可达区域：{e}')
            self.draw_path=path[1:]
            self.drawing=True
            self.settle_since=0
            self.motion=self.xy[:],path[0],speed
            hold=body.get('hold','draw')
            self.hold=hold if isinstance(hold,str) and hold else 'draw'
            self.note=''
            self.step_time, self.deadline = now, now+3600
            return {}
        if op != 'move' or self.motion or not self.ready(now) or self.mode:
            raise ValueError('当前无法启动运动')
        speed = float(body['speed'])
        if not 1 <= speed <= 30:
            raise ValueError('速度应在 1–30 mm/s')
        start = self.xy[:]
        if 'jog' in body:
            axis, direction = body['jog']
            if type(axis) != int or axis not in range(3) or direction not in (-1,1):
                raise ValueError('方向错误')
            goal = start[:]
            for _ in range(301):
                candidate = goal[:]
                candidate[axis] += direction
                try:
                    self.solve(candidate)
                except ValueError:
                    break
                goal = candidate
            if goal == start:
                raise ValueError('该方向已到达工作空间边界')
        else:
            goal = body['goal']
        self.solve(goal)
        # Validate the whole line before dispatch and every interpolated point at runtime.
        steps = max(1,math.ceil(math.dist(start,goal)))
        for n in range(steps):
            self.solve([a+(b-a)*n/steps for a,b in zip(start,goal)])
        self.hold = body['hold']
        if not isinstance(self.hold,str) or not self.hold:
            raise ValueError('缺少按压编号')
        self.motion = start, goal, speed
        self.settle_since = 0
        self.note = ''
        self.step_time, self.deadline = now, now+.3
        return {}

    def status(self):
        now = clock()
        return dict(writes=self.writes, reads=self.reads, live=bool(self.link), connected=self.alive, online=self.online,
                    ready=self.ready(now), armed=bool(self.owner), moving=bool(self.motion), drawing=bool(self.drawing),
                    mode=self.mode, xyz=self.xy, q=self.q, counts=self.counts,
                    target=self.motion[1] if self.motion else None, cmd=self.command if self.mode else None,
                    age=round((now-self.last_sample)*1000) if self.last_sample else None,
                    rate=self.rate if self.alive else 0, ports=self.ports, note=self.note)

    def run(self):
        while True:
            with self.lock:
                try:
                    self.tick(clock())
                except (OSError, ValueError, OverflowError) as e:
                    self.alive = False
                    self.stop(str(e), True)
            time.sleep(.003 if self.link else .004)


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def reply(self, data, code=200, mime='application/json'):
        raw = data if isinstance(data,bytes) else json.dumps(data,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',mime+'; charset=utf-8')
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.send_header('Content-Length',str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.headers.get('Host') != address:
            return self.send_error(403)
        if self.path == '/state':
            with panel.lock:
                state = panel.status()
            return self.reply(state)
        files = {'/':('index.html','text/html'),'/ui.js':('ui.js','text/javascript'),'/ui.css':('ui.css','text/css')}
        if self.path not in files:
            return self.send_error(404)
        name, mime = files[self.path]
        self.reply((HERE/name).read_bytes(),mime=mime)

    def do_POST(self):
        if (self.path != '/control' or self.headers.get('Host') != address or
            self.headers.get('Origin') != 'http://'+address or
            self.headers.get_content_type() != 'application/json'):
            return self.send_error(403)
        try:
            size = int(self.headers['Content-Length'])
            if not 0 < size <= 16384:
                raise ValueError('请求长度无效')
            body = json.loads(self.rfile.read(size))
            with panel.lock:
                result = panel.action(body)
        except (KeyError, ValueError, TypeError, OverflowError) as e:
            return self.reply({'error':str(e)},400)
        self.reply(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--live',action='store_true',help='连接本机 delta_bottom')
    parser.add_argument('--port',type=int,default=8765)
    args = parser.parse_args()
    try:
        panel = Panel(args.live)
    except (OSError, RuntimeError, ValueError) as e:
        parser.error(f'无法连接下位机，请先启动 delta_bottom。{e}')
    http = ThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    address = '127.0.0.1:'+str(http.server_port)
    threading.Thread(target=panel.run,daemon=True).start()
    print(('实机' if args.live else '模拟')+'面板 http://'+address,flush=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with panel.lock:
            panel.stop(lock=True)
        http.server_close()
