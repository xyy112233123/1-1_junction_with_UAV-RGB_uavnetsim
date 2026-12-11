"""Historical TransSimHub RGB renderer/detector, with NEW network-derived assets."""
import json
import sys
import traceback
from pathlib import Path


def main():
    output, assets = map(Path, sys.argv[1:3])
    import random
    random.seed(int(sys.argv[3]))
    wire = sys.stdout
    sys.stdout = sys.stderr
    renderer = None
    try:
        import cv2
        import numpy as np
        np.random.seed(int(sys.argv[3]))
        from PIL import Image
        from perception_rgb_only import detect, world_xy, Tracker
        from geometry_identity import Map
        import xml.etree.ElementTree as ET
        from tshub.tshub_env3d.core import SceneStatic, build_frame
        from tshub.tshub_env3d.renderers.panda.tshub_render import TSHubRenderer
        import platform
        import perception_rgb_only
        (output / 'RUNTIME_MANIFEST.json').write_text(json.dumps(dict(executable=sys.executable,python=platform.python_version(),sys_path=sys.path,module_files={n:getattr(sys.modules.get(n),'__file__',None) for n in ['cv2','numpy','perception_rgb_only','tshub','PIL']},numpy_version=np.__version__,opencv_version=cv2.__version__),indent=2))
        tracker = Tracker()
        lanes = {x.get('id'):dict(shape=[[float(z) for z in v.split(',')] for v in x.get('shape').split()],width=float(x.get('width','3.2')),length=float(x.get('length'))) for x in ET.parse(str(assets.parent/'network.net.xml')).getroot().iter('lane') if not x.get('id').startswith(':')}
        public_map = Map(lanes)
        sensor = 'aircraft_nadir_rgb'
        renderer = TSHubRenderer(simid='junction-3in2out', scenario_glb_dir=str(assets),
            sensor_config={'aircraft': {'drone_1': {'sensor_types': [sensor]}}}, preset='1080P',
            resolution=1., render_mode='offscreen', rendering_backend='pandagl', sky='day')
        renderer.reset(SceneStatic(scenario_glb_dir=str(assets), sensor_config=renderer.sensor_config))
        for line in sys.stdin:
            row = json.loads(line)
            if row.get('op') == 'close':
                break
            frame = build_frame({'vehicle': row['vehicles'], 'aircraft': {'drone_1': {
                'position': [300., 300., 450.], 'heading': [0., 1., 0.], 'aircraft_type': 'drone'}}})
            image = renderer.sync(frame)['drone_1'][sensor].copy()
            camera = renderer.scene_sync._aircraft_elements['drone_1'].sensors[sensor].camera.camera_np
            camera.node().getLens().setFov(100.,75.)
            image = renderer.sync(frame)['drone_1'][sensor].copy()
            if image.shape != (1080, 1920, 3):
                raise ValueError('Unexpected RGB dimensions')
            camera = renderer.scene_sync._aircraft_elements['drone_1'].sensors[sensor].camera.camera_np
            lens = camera.node().getLens()
            calibration = dict(camera_position_m=[float(v) for v in camera.getPos(renderer._showbase_instance.render)],
                               hfov_deg=float(lens.getFov()[0]), vfov_deg=float(lens.getFov()[1]))
            detections = detect(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            for det in detections:
                det['world_xy_m'] = world_xy(det['center_px'], calibration)
                det.update(public_map.locate(det['world_xy_m']) or dict(lane=None))
            tracker.update(detections, int(row['time']), row['time'])
            path = output / ('rgb_%03d.png' % row['time'])
            Image.fromarray(image).save(str(path))
            result = dict(ok=True, tracks=detections, time=row['time'], image=str(path), calibration=calibration)
            with (output / 'frames.jsonl').open('a') as log:
                log.write(json.dumps(result) + '\n')
            wire.write(json.dumps(result) + '\n')
            wire.flush()
    except Exception:
        traceback.print_exc()
        wire.write(json.dumps(dict(ok=False, error=traceback.format_exc())) + '\n')
        wire.flush()
    finally:
        if renderer is not None:
            renderer.destroy()


if __name__ == '__main__':
    main()
