"""One baseline pair or nine independent camera observations. No robot client."""
import argparse
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
import cv2
import numpy as np
from inspect_frame import GRASP,read
from drivers.camera import make_camera
from utils.camera_utils import load_config,validate_runtime_camera_calibration

def acquire(run,batch):
    cfg_path=GRASP/'config/default.yaml'
    cfg=load_config(cfg_path)
    mode=cfg['camera']
    if mode['type']!='orbbec_gemini2' or mode.get('color_distortion_mode')!='zero':
        raise ValueError('Check Gemini 2 and zero distortion configuration')
    if not all(str(v or '').strip() for v in (mode['serial'],cfg['robot']['id'],cfg['calibration']['installation_id'])):
        raise ValueError('Missing camera.serial, robot.id or calibration.installation_id')
    if batch:
        if (run/'capture_config.yaml').read_bytes()!=cfg_path.read_bytes():
            raise ValueError('Configuration changed since baseline')
        read(run/'first')
        if any((run/key).exists() for key in keys):
            raise FileExistsError('Use a fresh RUN. Previous images are kept.')
    else:
        run.mkdir(parents=True)
        shutil.copyfile(cfg_path,run/'capture_config.yaml')
        shutil.copyfile(GRASP/mode['preset_json'],run/'preset.json')
    if (run/'preset.json').read_bytes()!=(GRASP/mode['preset_json']).read_bytes():
        raise ValueError('Camera preset changed')
    cam=make_camera(cfg)
    try:
        cam.open()
        serial=str(cam.serial)
        print('Camera serial:',serial)
        if serial!=str(mode['serial']) or input('Type serial to confirm: ').strip()!=serial:
            raise ValueError('Serial mismatch')
        for key in (keys if batch else ['first']):
            input(f'{key}: scene still, hands out. Press Enter: ')
            cam.warm_up(20)
            rgb,dep=cam.get_frame()
            if rgb is None or dep is None:
                raise ValueError('Missing frame')
            h,w=rgb.shape[:2]
            if (w,h)!=(mode['color_width'],mode['color_height']):
                raise ValueError('Active size mismatch')
            validate_runtime_camera_calibration(GRASP,mode['type'],cam.K,(w,h),cam.D)
            folder=run/key
            folder.mkdir()
            for name,image in [('color_bgr',rgb),('depth_mm_16uc1',dep)]:
                if image.dtype != (np.uint8 if name=='color_bgr' else np.uint16):
                    raise ValueError('Unexpected dtype')
                if not cv2.imwrite(str(folder/(name+'.png')),image):
                    raise OSError(f'Write failed: {name}')
            np.savez(folder/'intrinsics.npz',camera_matrix=cam.K,dist_coeffs=cam.D,resolution=[w,h])
            note=dict(case=key,serial=serial,resolution_wh=[w,h],requested_fps=mode['fps'],
                      depth_unit='mm',distortion_mode=mode['color_distortion_mode'],
                      host_time_utc=datetime.now(timezone.utc).isoformat())
            (folder/'frame.json').write_text(json.dumps(note,indent=2))
            read(folder)
            print('SAVED',key,f'{w}x{h}',rgb.dtype,dep.dtype,flush=True)
    finally:
        cam.close()

keys=[f'{case}_{i:02d}' for case in ('matte','occluded','shiny') for i in range(1,4)]
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    ap.add_argument('--batch',action='store_true')
    a=ap.parse_args()
    acquire(a.run,a.batch)
