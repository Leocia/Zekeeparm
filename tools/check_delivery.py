"""Check the pristine source delivery without dependencies, downloads or hardware."""
from pathlib import Path
import argparse
import ast
import hashlib
import json
import os
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = {'.git', '.venv', '.venv-ros', '__pycache__', '.pytest_cache',
            'node_modules', 'build', 'install', 'dist', 'log', 'logs', 'Log'}
WEIGHTS = {'.pt', '.pth', '.safetensors', '.onnx', '.engine', '.ckpt'}
BUNDLED_MODELS = {
    'mobileclip2_b.ts',
    'src/zekeep_grasp/models/yoloe-26l-seg.pt',
    'third_party/graspnet-baseline/checkpoints/checkpoint-rs.tar',
}
BUNDLED_MODEL_LINKS = {
    'src/zekeep_grasp/mobileclip2_b.ts': '../../mobileclip2_b.ts',
}
BUNDLED_MODEL_PREFIXES = ('.models/asr/',)


def check(root=ROOT, *, allow_models=False):
    root = Path(root)
    # Help and invalid selections must exit before installing anything.
    for script, modules in [('setup.sh', ('ros', 'vision', 'teleop', 'all')),
                            ('tools/install_optional.sh', ('collect', 'models', 'openpi', 'sim', 'web-sim'))]:
        for args in ([], ['--help']):
            result = subprocess.run(['bash', str(root / script), *args],
                                    check=True, capture_output=True, text=True, timeout=10)
            assert all(module in result.stdout for module in modules), script
        for args in (['__invalid_module__'], [modules[0], modules[1]]):
            result = subprocess.run(['bash', str(root / script), *args],
                                    capture_output=True, text=True, timeout=10)
            assert result.returncode == 2 and result.stderr, (script, args)
    counts = dict(files=0, python=0, shell=0, json=0, xml=0)
    for path in sorted(root.rglob('*')):
        relative = path.relative_to(root)
        if relative.parts[0] == '.git':
            continue
        rel_posix = relative.as_posix()
        if path.is_symlink():
            if allow_models and BUNDLED_MODEL_LINKS.get(rel_posix) == os.readlink(path):
                counts['files'] += 1
                continue
            raise ValueError(f'External or generated link in delivery: {relative}')
        if path.is_dir():
            if path.name in EXCLUDED or path.name.endswith('.egg-info'):
                raise ValueError(f'Generated directory in delivery: {relative}')
            if rel_posix == '.models' and not allow_models:
                raise ValueError(f'Bundled model directory in source-only delivery: {relative}')
            continue
        counts['files'] += 1
        if allow_models and (
            rel_posix in BUNDLED_MODELS
            or (any(rel_posix.startswith(prefix) for prefix in BUNDLED_MODEL_PREFIXES)
                and path.suffix not in {'.pyc', '.key', '.pem'})
        ):
            continue
        historical_sample = (rel_posix == "p6/sample/intrinsics.npz"
                             and hashlib.sha256(path.read_bytes()).hexdigest() ==
                             "ce16d8a354b152401c5dbfa1af167d563195c7b369a94029c5d8ffdfbe5a9479")
        if (path.suffix in WEIGHTS | {'.so', '.pyc', '.key', '.pem'}
                or path.name in {'mobileclip2_b.ts', 'checkpoint-rs.tar', 'identity.local.json'}
                or (path.name == 'intrinsics.npz' and not historical_sample)
                or (path.name.startswith('hand_eye') and path.suffix == '.npz')
                or path.name.endswith(('.local.json', '.local.yaml', '.local.yml'))
                or path.name in {'.env', '.env.local'}):
            raise ValueError(f'Private, generated or device-specific file: {relative}')
        if path.suffix == '.py':
            ast.parse(path.read_text(), filename=str(relative))
            counts['python'] += 1
        elif path.suffix == '.sh':
            subprocess.run(['bash', '-n', str(path)], check=True, capture_output=True)
            counts['shell'] += 1
        elif path.suffix in {'.json', '.webmanifest'}:
            contents = json.loads(path.read_text())
            counts['json'] += 1
            if path.name == 'block_colors.json' and contents.get('camera_serial'):
                raise ValueError('Old color-calibration camera serial retained')
        elif path.name == 'package.xml' or path.suffix in {'.urdf', '.srdf'}:
            ET.parse(path)
            counts['xml'] += 1
        if path.suffix in {'.py', '.js', '.sh', '.json', '.yaml', '.yml'}:
            text = path.read_text()
            if re.search(r'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----', text):
                raise ValueError(f'Private key material in {relative}')
            if re.search(r'"api_key"\s*:\s*"(?!"|YOUR_|\$|example)[^"]{12,}"', text):
                raise ValueError(f'Embedded credential in {relative}')
    config = (root / 'src/zekeep_grasp/config/default.yaml').read_text()
    for name in ('serial', 'id', 'installation_id'):
        if not re.search(rf'^  {name}: ""(?:\s|$)', config, re.M):
            raise ValueError(f'New-device field must be empty: {name}')
    for filename, fields in {
        'src/zekeep_bringup/config/zekeep_hardware.yaml': ('channel',),
        'zekeeparm_SDK/config/rebotarm_dm.yaml': ('channel',),
        'src/zekeep_teleop/configs/zhongling_b601_teleop.yaml': ('port', 'id'),
        'src/zekeep_embodied/configs/record.yaml': ('device', 'installation_id'),
    }.items():
        config = (root / filename).read_text()
        for field in fields:
            values = re.findall(rf'^ *{field}: *(.*?) *(?:#.*)?$', config, re.M)
            if not values or any(value != '""' for value in values):
                raise ValueError(f'New-device field must be empty: {filename}: {field}')
    for filename in ('third_party/openpi/pyproject.toml', 'third_party/openpi/uv.lock',
                     'third_party/aloha_act/detr/setup.py',
                     'third_party/data_collection/dataset/hdf5_dataset.py'):
        if not (root / filename).is_file():
            raise ValueError(f'Missing source required by optional installer: {filename}')
    expected = {'zekeep_msgs', 'zekeepcontroller', 'zekeep_bringup', 'zekeep_moveit_config',
                'zekeep_teach', 'zekeep_shadow', 'zekeep_llm', 'zekeep_sim'}
    packages = {ET.parse(path).getroot().findtext('name') for path in (root / 'src').glob('*/package.xml')}
    if packages != expected:
        raise ValueError(f'ROS package set differs: {packages ^ expected}')
    if any((root / 'src' / name).exists() for name in ('rebot_grasp', 'zekeep_vlm')):
        raise ValueError('Duplicate source and portable package names')
    return counts


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Check source delivery package integrity.')
    parser.add_argument('--allow-models', action='store_true',
                        help='Allow the bundled offline model weights and internal model symlink.')
    args = parser.parse_args()
    print(json.dumps(check(allow_models=args.allow_models), ensure_ascii=False))
    mode = 'with bundled models' if args.allow_models else 'source-only'
    print(f'Delivery checks ({mode}): OK; no device, GPU or clean-machine installation tested.')
