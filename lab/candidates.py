"""Offline image processing only. No driver, robot, ROS node or live camera."""
import argparse
import sys
from pathlib import Path
import numpy as np
root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/'p6'), str(root/'src/zekeep_grasp')]
from inspect_frame import read
from scripts.main import (PROJECT_ROOT, load_config, load_yolo, resolve_checkpoint_path,
                          build_net, infer_configured_frame)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--target',default='red block')
    a=p.parse_args()
    rgb,depth,K,_=read(a.folder)
    cfg=load_config(PROJECT_ROOT/'config/default.yaml')
    gp=cfg.get('graspnet',{})
    yolo,opts=load_yolo(cfg,project_root=PROJECT_ROOT,extra_classes=[a.target])
    net=build_net(resolve_checkpoint_path(gp.get('checkpoint','checkpoint-rs.tar')),
                  num_view=int(gp.get('num_view',300)))
    np.random.seed(42)
    r=infer_configured_frame(net,rgb,depth,K,cfg,yolo,opts,a.target)
    print('target',a.target,'selected',getattr(r.selected_target,'class_name','none'))
    print('status',r.status)
    print('pre_bbox',len(r.pre_bbox_grasps),'bbox',len(r.bbox_grasps),'kept',len(r.grasps))
    if r.best is not None:
        print('camera_xyz_mm',np.round(1000*r.best.translation,2))
        print('width_mm',round(1000*r.best.width,2),'score',round(r.best.score,4))
    print('offline only; no movement')
if __name__=='__main__':
    main()
