"""Inspect a saved colour image. No robot or camera imports."""
import argparse, os
from pathlib import Path
import yaml
os.environ["YOLO_AUTOINSTALL"]="false"
from ultralytics import YOLOE

def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("image",type=Path)
    arg.add_argument("--conf",type=float,default=0.25)
    arg.add_argument("--device",default="0")
    args=arg.parse_args()
    if not 0 < args.conf < 1:
        arg.error("use 0 < conf < 1")
    root=Path("src/zekeep_grasp")
    cfg=yaml.safe_load((root/"config/default.yaml").read_text())["yolo"]
    out=Path("data")/f"{args.image.parent.name}_detect_{args.conf:g}.png"
    if out.exists():
        arg.error(f"keep existing {out}, rename it first")
    out.parent.mkdir(parents=True,exist_ok=True)
    model=YOLOE(str(root/"models"/cfg["model_name"]))
    model.set_classes(cfg["custom_classes"])
    result=model.predict(str(args.image),conf=args.conf,device=args.device,
                         imgsz=cfg["imgsz"],verbose=False,save=False)[0]
    print("detections",len(result.boxes),"conf",args.conf)
    for box in result.boxes:
        x,y,w,h=box.xywh[0].round().int().tolist()
        print(f"{result.names[int(box.cls.item())]:18} {box.conf.item():.3f} center {x} {y} size {w} {h}")
    result.save(filename=str(out))
    if not out.is_file():
        raise OSError(out)
    print(out)
if __name__=="__main__":
    main()
