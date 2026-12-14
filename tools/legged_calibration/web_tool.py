"""Local calibration UI. Record only between Start and Stop, write YAML on confirmation."""

from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Event, Lock, Thread
import time

import numpy as np
from recorder import arguments, motion_preview, Recorder
from solver import MAX_TRANSLATION_STD_MM, MIN_TRANSLATION_EIG, save_yaml, solve


PAGE = Path(__file__).with_name('calibration.html').read_text(encoding='utf-8')
# A visual reference for recording, not an extra solver rejection threshold.
ENERGY_GUIDE = 1.0  # rad²/s


class Session:
    """HTTP operations are serialized separately from the ROS subscription callbacks."""

    def __init__(self, recorder, output=None):
        self.rec = recorder
        self.output = output
        self.replay = recorder.args.input
        self.requests = Lock()
        self.samples = Lock()
        self.last_seen = [-float('inf')] * 2
        self.live_frames = ['', '']
        self.phase = 'replay' if self.replay else 'idle'
        self.started = self.ended = None
        self.elapsed = 0.
        self.issue = ''
        self.data = recorder.data() if self.replay else None
        self.solution = self.result = None
        self.saved = False
        self.reset_preview()
        if self.replay:
            streams = [self.data[name + '_gyro'] for name in ('robot', 'lidar')]
            if all(map(len, streams)):
                self.elapsed = max(0., min(s[-1, 0] for s in streams) - max(s[0, 0] for s in streams))

    @property
    def path(self):
        return self.output or self.rec.run_dir / 'lidar_extrinsics.yaml'

    def reset_preview(self):
        self.streams = [np.empty((0, 0)), np.empty((0, 0))]
        self.preview = dict(energy=[0.] * 3, second_energy=None, observability=None)

    def receive(self, index, msg):
        with self.samples:
            self.last_seen[index] = time.monotonic()
            self.live_frames[index] = (msg.child_frame_id if index and self.rec.args.odom
                                       else msg.header.frame_id)
            if self.phase != 'recording' or self.issue:
                return
            try:
                self.rec.append(index, msg)
            except ValueError as exc:
                self.issue = str(exc)

    def online(self):
        now = time.monotonic()
        return [now - stamp < 1. for stamp in self.last_seen]

    def start(self):
        if self.phase not in ('idle', 'finished'):
            raise ValueError('当前状态无法开始采集')
        if self.rec.args.record and self.rec.args.record.exists():
            raise ValueError('录制文件已存在，请使用新的 --record 路径')
        with self.samples:
            if not all(self.online()):
                raise ValueError('请等待两路数据在线')
            if self.rec.reference and self.live_frames[0] != self.rec.reference:
                raise ValueError(f'机身坐标系应为 {self.rec.reference}，请检查数据源')
            self.rec.reset()
            self.issue = ''
            self.started = datetime.now().isoformat(timespec='seconds')
            self.ended = None
            self.start_clock = time.monotonic()
            self.phase = 'recording'
        self.solution = self.result = self.data = None
        self.saved = False
        self.reset_preview()

    def stop(self):
        if self.phase not in ('recording', 'unsaved'):
            raise ValueError('当前没有进行中的采集')
        with self.samples:
            if self.phase == 'recording':
                self.phase = 'unsaved'
                self.ended = datetime.now().isoformat(timespec='seconds')
                self.elapsed = time.monotonic() - self.start_clock
        # The callback no longer appends. Disk I/O and fitting never hold the sample lock.
        self.data = self.rec.data()
        self.rec.save(self.data)
        self.phase = 'finished'

    def status(self):
        rec = self.rec
        with self.samples:
            active = self.phase == 'recording'
            counts = list(map(len, rec.rows))
            frames = list(self.live_frames if self.phase == 'idle' else rec.frames)
            online = self.online()
            elapsed = time.monotonic() - self.start_clock if active else self.elapsed
            # Copy only new tuple references. Never convert the growing IMU lists under lock.
            new = [rows[len(cache):] for rows, cache in zip(rec.rows, self.streams)]
        dual = (not rec.args.odom if self.data is None else
                bool(len(self.data['robot_imu']) and len(self.data['lidar_imu'])))
        if any(new):
            for i, rows in enumerate(new):
                if rows:
                    old = self.streams[i]
                    self.streams[i] = np.vstack((old, rows)) if len(old) else np.asarray(rows)
            try:
                self.preview = motion_preview(self.streams, rec.metadata, dual)
            except ValueError as exc:
                reason = ('等待两路有效数据覆盖同一时段' if min(counts) < 20
                          or 'overlapping' in str(exc) else '请检查时间戳顺序和传感器数据')
                self.preview = dict(energy=[0.] * 3, second_energy=None,
                                    observability=None, preview_error=reason)
        recorded = self.phase in ('finished', 'replay')
        record = self.replay or rec.record_path
        return dict(phase=self.phase, replay=bool(self.replay), frames=frames, topics=rec.topics,
                    online=online, count=counts, elapsed=float(elapsed), started=self.started,
                    ended=self.ended, dual=dual, issue=self.issue, **self.preview,
                    energy_guide=ENERGY_GUIDE, std_limit=MAX_TRANSLATION_STD_MM,
                    min_eig=MIN_TRANSLATION_EIG, record=str(record.resolve()) if recorded else None,
                    path=str(self.path.resolve()) if recorded else None, saved=self.saved,
                    solved=self.result is not None, mount=rec.cad['mount_frame'],
                    sensor=rec.cad.get('lidar_imu_frame', 'lidar_imu'))

    def fit(self, mode):
        if self.phase not in ('finished', 'replay') or self.issue:
            raise ValueError(self.issue or '请先结束采集并保存数据')
        self.solution = self.result = None
        self.saved = False
        result, report, curves = solve(self.data, self.rec.cad, mode=mode)
        self.solution = result
        self.result = dict(report=report, curves=curves, token=str(time.monotonic_ns()))
        return self.result

    def save(self, body):
        if not self.result or body.get('token') != self.result['token']:
            raise ValueError('求解结果已变化，请刷新页面后确认')
        if self.path.resolve() == (self.replay or self.rec.record_path).resolve():
            raise ValueError('标定结果不能覆盖输入数据')
        if self.path.exists() and not body.get('overwrite'):
            return dict(overwrite=True, path=str(self.path.resolve()))
        save_yaml(self.path, self.solution)
        self.saved = True
        return dict(saved=True, path=str(self.path.resolve()))


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, code=200):
        html = isinstance(body, str)
        content = (body if html else json.dumps(body, allow_nan=False)).encode()
        self.send_response(code)
        kind = 'text/html; charset=utf-8' if html else 'application/json'
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        if self.path == '/':
            return self.reply(PAGE)
        session = self.server.session
        with session.requests:
            if self.path == '/status':
                return self.reply(session.status())
            if self.path == '/result':
                return self.reply(session.result)
        self.send_error(404)

    def do_POST(self):
        if self.headers.get('X-Calibration') != '1':
            return self.send_error(403)
        session = self.server.session
        try:
            body = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or '{}')
            if not isinstance(body, dict):
                raise ValueError('Expected a JSON object')
            with session.requests:
                if self.path == '/start':
                    session.start()
                elif self.path == '/stop':
                    session.stop()
                elif self.path == '/solve':
                    return self.reply(session.fit(body.get('mode', 'cad_prior')))
                elif self.path == '/save':
                    return self.reply(session.save(body))
                else:
                    return self.send_error(404)
                return self.reply(session.status())
        except (ValueError, OSError, np.linalg.LinAlgError) as exc:
            self.reply(dict(error=str(exc)), 400)


def spin(recorder, done):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    try:
        while not done.is_set() and rclpy.ok():
            recorder.spin()
    except ExternalShutdownException:
        pass


def main():
    parser = arguments()
    parser.add_argument('--output', type=Path,
                        help='Override work_dirs/calibration/<robot>/<timestamp>/lidar_extrinsics.yaml')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    recorder = Recorder(args)
    with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
        if args.input:
            recorder.open()
        session = server.session = Session(recorder, args.output)
        if not args.input:
            recorder.open(session.receive)
            done = Event()
            thread = Thread(target=spin, args=(recorder, done))
            thread.start()
        print(f'http://127.0.0.1:{server.server_port}', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if not args.input:
                import rclpy
                done.set()
                thread.join()
                recorder.node.destroy_node()
                rclpy.try_shutdown()


if __name__ == '__main__':
    main()
