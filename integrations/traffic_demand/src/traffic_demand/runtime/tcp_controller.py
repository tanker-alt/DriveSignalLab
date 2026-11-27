"""Single selected ego adapter for the existing CoDriveSignal TCP CPU worker.

The runner owns ticks and vehicle lifetime. This adapter never ticks or spawns
another vehicle. Initial smoke scope is straight frozen routes only.
"""
import json
import math
import queue
import subprocess
import struct
import threading
import time
from pathlib import Path

from .scenario import demand_rows, file_hash


def save_rgb_npy(path, image):
    """Write NumPy v1 format without adding numpy to the CARLA Python environment."""
    raw = bytes(image.raw_data)
    if len(raw) != image.width * image.height * 4:
        raise ValueError('invalid BGRA image size')
    rgb = bytearray(image.width * image.height * 3)
    rgb[0::3], rgb[1::3], rgb[2::3] = raw[2::4], raw[1::4], raw[0::4]
    header = str(dict(descr='|u1', fortran_order=False, shape=(image.height, image.width, 3))).encode('ascii')
    header += b' ' * ((64 - (10 + len(header) + 1) % 64) % 64) + b'\n'
    with Path(path).open('wb') as stream:
        stream.write(b'\x93NUMPY\x01\x00' + struct.pack('<H', len(header)) + header)
        stream.write(rgb)


def checked_control(result):
    values = {key: result[key] for key in ('steer', 'throttle', 'brake')}
    for key, value in values.items():
        low = -1 if key == 'steer' else 0
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= 1:
            raise ValueError('invalid TCP control: ' + key)
    if values['brake'] > .5:
        values['throttle'] = 0.0
    return values


def local_target(points, index, location, yaw, lookahead=15.0):
    target = points[index]
    distance = 0.0
    for following in points[index+1:]:
        distance += math.hypot(following['x']-target['x'], following['y']-target['y'])
        target = following
        if distance >= lookahead:
            break
    angle = math.radians(yaw)
    dx, dy = target['x']-location.x, target['y']-location.y
    return [-math.sin(angle)*dx+math.cos(angle)*dy, -(math.cos(angle)*dx+math.sin(angle)*dy)]


class TCPController:
    def __init__(self, vehicle_id, worker_python, worker_script, timeout_s=120):
        self.vehicle_id = vehicle_id
        self.worker_python = Path(worker_python)
        self.worker_script = Path(worker_script)
        self.timeout_s = timeout_s
        self.process = self.steps = self.stderr = None
        self.replies = queue.Queue(maxsize=8)
        self.images = queue.Queue(maxsize=8)
        self.first = True
        self.last_inference_tick = None
        self.control = None
        self.inferences = 0

    def validate(self, scenario, data):
        for path in (self.worker_python, self.worker_script):
            if not path.is_file():
                raise ValueError('missing worker dependency: ' + str(path))
        row = next((r for r in demand_rows(scenario) if r['vehicle_id'] == self.vehicle_id), None)
        if row is None:
            raise ValueError('selected vehicle_id is not in frozen demand')
        self.points = data['routes'][row['route_id']]['route']
        yaw = self.points[0]['yaw']
        if any(abs((p['yaw']-yaw+180) % 360-180) > 15 for p in self.points):
            raise ValueError('initial TCP smoke supports straight frozen routes only; choose a straight vehicle_id')
        self.route_id = row['route_id']

    def description(self):
        return dict(kind='TCP CPU smoke, not VLA', vehicle_id=self.vehicle_id,
                    route_id=self.route_id, worker_python=str(self.worker_python),
                    worker_script=str(self.worker_script), worker_sha256=file_hash(self.worker_script),
                    camera=dict(width=900, height=256, fov=100, x=-1.5, z=2),
                    command=3, inference_every_ticks=4, timeout_wall_s=self.timeout_s,
                    scope='straight route; raw learned controls; no TM fallback or traffic-light override')

    def start(self, folder):
        self.folder = Path(folder)/'ego_tcp'
        self.folder.mkdir()
        self.steps = (self.folder/'steps.jsonl').open('w', encoding='utf-8')
        self.stderr = (self.folder/'worker.stderr.log').open('w', encoding='utf-8')
        self.process = subprocess.Popen([str(self.worker_python), '-u', str(self.worker_script)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.stderr, text=True)

        def reader():
            try:
                for line in self.process.stdout:
                    self.replies.put(line)
            finally:
                self.replies.put(None)
        threading.Thread(target=reader, daemon=True).start()
        ready = self.reply()
        if ready.get('ready') is not True:
            raise RuntimeError('TCP worker did not report ready')
        (self.folder/'worker_ready.json').write_text(json.dumps(ready, indent=2), encoding='utf-8')
        print('TCP worker ready; selected ' + self.vehicle_id, flush=True)

    def reply(self):
        try:
            line = self.replies.get(timeout=self.timeout_s)
        except queue.Empty:
            raise RuntimeError('TCP worker timed out; see ego_tcp/worker.stderr.log')
        if line is None:
            raise RuntimeError('TCP worker exited; see ego_tcp/worker.stderr.log')
        return json.loads(line)

    def attach(self, world, record, owned, frame):
        import carla
        self.attach_frame = frame
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        for key, value in dict(image_size_x='900', image_size_y='256', fov='100', sensor_tick='0.0').items():
            bp.set_attribute(key, value)
        sensor = world.spawn_actor(bp, carla.Transform(carla.Location(x=-1.5, z=2)), attach_to=record['actor'])
        owned[sensor.id] = sensor
        record['rgb_sensor'] = sensor

        def receive(image):
            try:
                self.images.put_nowait(image)
            except queue.Full:
                # Bounded queue; frame loss is subsequently detected explicitly.
                pass
        sensor.listen(receive)

    def image_at(self, frame):
        deadline = time.monotonic()+30
        while True:
            try:
                image = self.images.get(timeout=max(.001, deadline-time.monotonic()))
            except queue.Empty:
                raise RuntimeError('RGB camera timeout for frame {}'.format(frame))
            if image.frame == frame:
                return image
            if image.frame > frame or time.monotonic() >= deadline:
                raise RuntimeError('RGB frame mismatch: wanted {}, received {}'.format(frame, image.frame))

    def step(self, world, record, frame, tick, now):
        import carla
        actor = record['actor']
        transform = actor.get_transform()
        yaw = math.radians(transform.rotation.yaw)
        world.get_spectator().set_transform(carla.Transform(
            carla.Location(x=transform.location.x-7*math.cos(yaw),
                           y=transform.location.y-7*math.sin(yaw), z=transform.location.z+4),
            carla.Rotation(pitch=-15, yaw=transform.rotation.yaw)))
        if frame == self.attach_frame:
            return  # Sensor's first measurement arrives after the next runner tick.
        image = self.image_at(frame)
        if self.last_inference_tick is None or tick-self.last_inference_tick >= 4:
            velocity = actor.get_velocity()
            speed = math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)
            target = local_target(self.points, record['progress'].index, transform.location, transform.rotation.yaw)
            image_path = self.folder/'frame.npy'
            save_rgb_npy(image_path, image)
            if self.first:
                image.save_to_disk(str(self.folder/'first_frame.png'))
                self.first = False
            request = dict(image=str(image_path.resolve()), target=target, speed=speed, command=3)
            self.process.stdin.write(json.dumps(request)+'\n')
            self.process.stdin.flush()
            result = self.reply()
            values = checked_control(result)
            self.control = carla.VehicleControl(**values)
            self.last_inference_tick = tick
            self.steps.write(json.dumps(dict(frame=frame, image_frame=image.frame, sim_s=now,
                vehicle_id=self.vehicle_id, actor_id=actor.id, route_id=self.route_id,
                route_index=record['progress'].index, speed_mps=speed, target=target,
                control=values, inference_wall_s=result.get('seconds')))+'\n')
            self.steps.flush()
            self.inferences += 1
            if self.inferences == 1 or self.inferences % 25 == 0:
                print('TCP ego sim_s={:.1f} speed={:.2f} m/s'.format(now, speed), flush=True)
        actor.apply_control(self.control)

    def close(self):
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=10)
            for stream in (self.process.stdin, self.process.stdout):
                stream.close()
        for stream in (self.steps, self.stderr):
            if stream is not None:
                stream.close()
