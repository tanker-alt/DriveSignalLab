import carla, hashlib, json, sys, time, xml.etree.ElementTree as ET
from pathlib import Path

def key(element):
    return element.tag, sorted(element.attrib.items()), (element.text or '').strip(), [key(c) for c in element]

def main(root, port, host="127.0.0.1"):
    client = carla.Client(host, port)
    client.set_timeout(180)
    assert client.get_client_version() == client.get_server_version() == '1.0'
    for package in ([root] if (root/'map.xodr').is_file() else sorted(root.iterdir())):
        if not (package/'map.xodr').is_file():
            continue
        live = client.get_world()
        assert not live.get_settings().synchronous_mode
        live.wait_for_tick(10)
        assert not any(live.get_actors().filter(p) for p in ('vehicle.*','sensor.*','walker.*'))
        design = json.loads((package/'manifest.json').read_text(encoding='utf-8-sig'))
        raw = (package/'map.xodr').read_bytes()
        assert hashlib.sha256(raw).hexdigest() == design['opendrive_sha256']
        print('LOADING',package.name,flush=True)
        t0 = time.monotonic()
        world = client.generate_opendrive_world(raw.decode('utf-8-sig'),carla.OpendriveGenerationParameters(
            vertex_distance=2.0, max_road_length=50.0, wall_height=0.0, additional_width=0.6,
            smooth_junctions=False, enable_mesh_visibility=True))
        frames = [world.wait_for_tick(20).frame for _ in range(3)]
        actors = world.get_actors().filter('traffic.traffic_light')
        lights = {str(a.get_opendrive_id()): a for a in actors}
        assert len(lights)==len(actors) and set(lights)==set(design['signals']), (len(lights),len(design['signals']))
        for sid,cfg in design['signals'].items():
            assert {(p.road_id,p.lane_id) for p in lights[sid].get_affected_lane_waypoints()} == {(cfg['road_id'], l) for l in cfg['incoming_lanes']}, sid
        assert key(ET.fromstring(world.get_map().to_opendrive())) == key(ET.fromstring(raw))
        print(json.dumps(dict(map=package.name,world=world.id,frames=frames,signals=len(lights),
            map_sha256=design['opendrive_sha256'],load_seconds=round(time.monotonic()-t0,2))),flush=True)

if __name__ == '__main__':
    main(Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else '127.0.0.1')
