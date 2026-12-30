"""Read an RGB-D pair and use the repository's pinhole back-projection."""
from pathlib import Path
import argparse
import sys

import cv2
import numpy as np

GRASP = Path(__file__).resolve().parents[1] / 'src/zekeep_grasp'
sys.path.insert(0, str(GRASP))
from scripts.backproject_pixel import backproject_pixel


def read(folder):
    rgb, depth = (cv2.imread(str(folder/name), cv2.IMREAD_UNCHANGED)
                  for name in ('color_bgr.png', 'depth_mm_16uc1.png'))
    if rgb is None or depth is None:
        raise ValueError(f'{folder}: missing PNG')
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError(f'{folder}: expected 8-bit BGR')
    if depth.shape != rgb.shape[:2] or depth.dtype != np.uint16:
        raise ValueError(f'{folder}: depth must match color and be uint16')
    with np.load(folder/'intrinsics.npz', allow_pickle=False) as z:
        K, D = z['camera_matrix'], z['dist_coeffs'].ravel()
        if tuple(z['resolution']) != depth.shape[::-1]:
            raise ValueError(f'{folder}: resolution mismatch')
    h,w=depth.shape
    if (K.shape != (3,3) or not np.isfinite(K).all() or min(K[0,0], K[1,1])<=0
        or not 0<=K[0,2]<w or not 0<=K[1,2]<h or not np.allclose(K[2],[0,0,1])
        or D.size<5 or not np.all(D==0)):
        raise ValueError(f'{folder}: check K/D. This lesson expects zero distortion mode.')
    return rgb, depth, K, D


def patch(depth,u,v):
    h,w=depth.shape
    if not (5<=u<w-5 and 5<=v<h-5):
        raise ValueError('11x11 window outside image')
    arr=depth[v-5:v+6,u-5:u+6]
    good=arr[arr>0]
    line=f'center={depth[v,u]:3}  valid={len(good):3}/121'
    if good.size:
        lo,med,hi=np.percentile(good,[10,50,90])
        line+=f'  median={med:.1f}  P90-P10={hi-lo:.1f} mm'
    return line


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder',type=Path)
    group=ap.add_mutually_exclusive_group()
    group.add_argument('--demo',action='store_true')
    group.add_argument('--point',nargs=2,type=int)
    group.add_argument('--pick',action='store_true')
    args=ap.parse_args()
    img,d,K,_=read(args.folder)
    print(f'BGR {img.shape} {img.dtype}   Depth {d.shape} {d.dtype}')
    print(f'fx={K[0,0]:.2f} fy={K[1,1]:.2f} cx={K[0,2]:.2f} cy={K[1,2]:.2f}')
    print(f'nonzero={np.count_nonzero(d)}/{d.size} ({(d>0).mean():.2%})')
    def report(label,u,v):
        summary=patch(d,u,v)
        val='invalid'
        if d[v,u]:
            x,y,z,_=backproject_pixel(u=u,v=v,depth_mm=d,camera_matrix=K)
            val=f'({x:+.6f}, {y:+.6f}, {z:.6f}) m'
        print(f'{label} ({u},{v})  XYZ={val}\n  {summary}',flush=True)
    if args.demo:
        for l,p in zip('ABCD',[(667,475),(709,452),(754,475),(675,489)]):
            report(l,*p)
    elif args.point:
        report('P',*args.point)
    elif args.pick:
        from utils.native_runtime import configure_opencv_qt
        configure_opencv_qt()
        title='RGB-D   A / B / C   |   Q: close'
        labels=iter('ABC')
        def click(event,x,y,flags,param):
            if event!=cv2.EVENT_LBUTTONDOWN:
                return
            if not(5<=x<d.shape[1]-5 and 5<=y<d.shape[0]-5):
                print('11x11 window outside image',flush=True)
                return
            label=next(labels,None)
            if label:
                report(label,x,y)
                cv2.circle(img,(x,y),5,(255,255,255),2)
                cv2.putText(img,label,(x-7,y-10),0,.64,(0,0,0),4)
                cv2.putText(img,label,(x-7,y-10),0,.64,(255,255,255),2)
                cv2.imshow(title,img)
        cv2.namedWindow(title,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title,960,600)
        cv2.imshow(title,img)
        cv2.setMouseCallback(title,click)
        while cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)>=1:
            if cv2.waitKey(40)&255 in (27,113,81):
                break
        cv2.destroyAllWindows()

if __name__=='__main__':
    main()
