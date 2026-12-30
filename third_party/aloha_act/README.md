# Zekeeparm ACT

基于 [IMETA-Robotics/aloha_act](https://github.com/IMETA-Robotics/aloha_act) 和 [DETR](https://github.com/facebookresearch/detr)。
安装与运行步骤见 [ACT 使用说明](../../src/zekeep_act/README.md)。

[task_config.py](task_config.py) 中的 `zekeep_pick_place` 使用六个关节和一个夹爪的电机弧度。相机顺序为 `cam_right_wrist`、`cam_high`。默认读取 `data/aloha_act/zekeep_pick_place/episode_*.hdf5`，可通过 `ALOHA_DATA_DIR` 指定数据根目录。

在 Zekeeparm 根目录执行以下命令。训练会写入 `third_party/aloha_act/output/act_ckpt/act-zekeep_pick_place/`，已有训练结果时请指定独立的 `--ckpt_dir`。

```bash
./tools/act.sh doctor
./tools/act.sh train --ckpt_dir output/act_ckpt/act-zekeep_pick_place-new
./tools/act.sh eval-dataset --episode_idx 0 --output eval_act_ep0.png
./tools/act.sh eval-real --ckpt_name policy_best.ckpt
```

离线评估和真机推理从指定目录加载 `dataset_stats.pkl` 与策略权重。默认动作块长度为 30。真机推理使用 `zekeeparm_SDK`、双相机配置和夹爪保护。
