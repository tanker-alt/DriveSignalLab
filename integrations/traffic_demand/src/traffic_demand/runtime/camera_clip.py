"""Record fixed-time CARLA RGB clips without taking ownership of world ticks."""
import json
from pathlib import Path
from queue import Full, Queue
import subprocess
from threading import Thread

class CameraClip:
    def __init__(self, world, api, encoder, output, location, yaw=0, seconds=30, fps=10):
        self.output = Path(output)
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.encoder_log = self.output.with_suffix('.encoder.log').open('wb')
        self.width, self.height = 960, 540
        self.limit = round(seconds * fps)
        self.frames = []
        self.dropped = 0
        self.pending = Queue(maxsize=80)
        self.process = subprocess.Popen([str(encoder), str(self.output), str(self.width),
                                         str(self.height), str(fps)],
                                        stdin=subprocess.PIPE, stderr=self.encoder_log)
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        bp.set_attribute('image_size_x', str(self.width))
        bp.set_attribute('image_size_y', str(self.height))
        bp.set_attribute('fov', '83')
        bp.set_attribute('sensor_tick', str(1 / fps))
        self.sensor = world.spawn_actor(bp, api.Transform(location, api.Rotation(pitch=-90, yaw=yaw)))
        self.worker = Thread(target=self.write, daemon=True)
        self.worker.start()
        self.sensor.listen(self.receive)
    def receive(self, image):
        if len(self.frames) >= self.limit:
            return
        try:
            self.pending.put_nowait(image.raw_data)
        except Full:
            self.dropped += 1
            return
        self.frames.append([image.frame, image.timestamp])
    def write(self):
        try:
            while (payload := self.pending.get()) is not None:
                self.process.stdin.write(payload)
        finally:
            self.process.stdin.close()
    @property
    def done(self):
        return len(self.frames) >= self.limit
    def close(self):
        if self.sensor is None:
            return
        self.sensor.stop()
        self.sensor.destroy()
        self.sensor = None
        self.pending.put(None)
        self.worker.join()
        rc = self.process.wait(timeout=25)
        self.encoder_log.close()
        self.output.with_suffix('.json').write_text(json.dumps(dict(
            frames=len(self.frames), dropped=self.dropped, expected=self.limit, encoder_status=rc,
            first=self.frames[0] if self.frames else None,
            last=self.frames[-1] if self.frames else None), indent=2))
        if rc or len(self.frames) != self.limit or self.dropped:
            raise RuntimeError(f'incomplete camera clip {self.output}')
