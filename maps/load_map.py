"""Load an isolated map using a matching CARLA API, preserving native UE5 scenery."""
import argparse
import hashlib
import json
import os
import queue
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_dir', help='Path to a map folder, e.g. maps/MapDataset/500/cross_1x6')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--photos', action='store_true')
    args = parser.parse_args()
    folder = Path(args.map_dir).resolve()
    if not (folder / 'map.xodr').is_file():
        parser.error('map_dir must contain map.xodr')
    import carla
    client = carla.Client(args.host, args.port)
    client.set_timeout(120)
    client_version, server_version = client.get_client_version(), client.get_server_version()
    if client_version != server_version:
        raise RuntimeError('Use the Python API matching the server: ' + server_version)
    appearance = 'native'
    raw = (folder / 'map.xodr').read_bytes()
    design = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    digest = hashlib.sha256(raw).hexdigest()
    topology = json.loads((folder / 'topology_validation.json').read_text(encoding='utf-8'))
    if digest != design['opendrive_sha256'] or not topology.get('passed') or topology['opendrive_sha256'] != digest:
        raise RuntimeError('Map integrity or topology validation failed')
    world = client.get_world()
    if world.get_settings().synchronous_mode or any(world.get_actors().filter(pattern) for pattern in ('vehicle.*', 'walker.*', 'sensor.*')):
        raise RuntimeError('Active simulation; refusing map replacement')
    world = client.generate_opendrive_world(raw.decode('utf-8'), carla.OpendriveGenerationParameters(vertex_distance=1., max_road_length=50., wall_height=0., additional_width=0., smooth_junctions=False, enable_mesh_visibility=True, enable_pedestrian_navigation=False))
    if hashlib.sha256(world.get_map().to_opendrive().encode()).hexdigest() != digest:
        raise RuntimeError('Loaded OpenDRIVE differs from input')
    lights = list(world.get_actors().filter('traffic.traffic_light'))
    ids = [light.get_opendrive_id() for light in lights]
    if len(set(ids)) != len(ids) or set(ids) != set(design['signals']):
        raise RuntimeError('Native signal IDs differ from manifest')
    for light in lights:
        spec = design['signals'][light.get_opendrive_id()]
        expected = {(spec['road_id'], lane) for lane in spec['incoming_lanes']}
        if expected != {(wp.road_id, wp.lane_id) for wp in light.get_affected_lane_waypoints()}:
            raise RuntimeError('Signal lane binding differs: ' + light.get_opendrive_id())
    if args.photos:
        from PIL import Image
        original = world.get_settings()
        camera = None
        try:
            settings = world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = .05
            settings.no_rendering_mode = False
            world.apply_settings(settings)
            cfg = design['config']
            width, height = (1280, 480) if cfg['rows'] == 1 else (960, 960)
            span_x = (cfg['columns'] - 1) * cfg['spacing_m'] + 400
            span_y = (cfg['rows'] - 1) * cfg['spacing_m'] + 400
            transform = carla.Transform(carla.Location(x=(cfg['columns'] - 1) * cfg['spacing_m'] / 2, y=-(cfg['rows'] - 1) * cfg['spacing_m'] / 2, z=1.08 * max(span_x / 2, span_y * width / height / 2)), carla.Rotation(pitch=-90))
            bp = world.get_blueprint_library().find('sensor.camera.rgb')
            bp.set_attribute('image_size_x', str(width))
            bp.set_attribute('image_size_y', str(height))
            frames = queue.Queue()
            camera = world.spawn_actor(bp, transform)
            camera.listen(frames.put)
            frame = None
            for tick in range(80):
                world.tick(30)
                while not frames.empty():
                    frame = frames.get_nowait()
                if frame is not None and tick >= 15:
                    break
            if frame is None:
                raise RuntimeError('No rendered camera frames; --photos requires a rendering server')
            rgba = Image.frombytes('RGBA', (frame.width, frame.height), bytes(frame.raw_data), 'raw', 'BGRA')
            rgba.convert('RGB').save(folder / 'runtime_overview.png')
        finally:
            if camera:
                camera.stop()
                camera.destroy()
            world.apply_settings(original)
    result = dict(passed=True, scope='map load and native signal ID/lane binding; not driving or visual approval', map_name=folder.name, opendrive_sha256=digest, client_version=client_version, server_version=server_version, appearance=appearance, signals=len(ids), photos=args.photos, native_scenery_may_differ_from_v9=True)
    (folder / 'runtime_load_report.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
    # CARLA 1.0 bindings can fault during interpreter teardown after RPC cleanup.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)
