"""CPU-only SenseVoice transcription of short 16 kHz PCM recordings."""

from contextlib import redirect_stdout
import json
from pathlib import Path
import re
import struct
import sys

PCM_RATE = 16000
MAX_RECORDING_SECONDS = 20
MAX_PCM_BYTES = PCM_RATE * 2 * MAX_RECORDING_SECONDS


def recognized_text(raw):
    tags = set(re.findall(r'<\|([^|]+)\|>', raw))
    text = re.sub(r'<\|[^|]+\|>', '', raw).strip()
    if ('nospeech' in tags or (tags and 'Speech' not in tags)
            or not any(character.isalnum() for character in text)):
        raise ValueError('没有识别到清晰语音，请重新录制')
    return text


def _load_recognizer(model_dir, runtime_dir):
    if not (Path(model_dir) / 'model_quant.onnx').is_file():
        raise RuntimeError('本地语音模型尚未安装')
    runtime_str = str(runtime_dir)
    if runtime_str not in sys.path:
        sys.path.insert(0, runtime_str)
    from funasr_onnx import SenseVoiceSmall

    return SenseVoiceSmall(str(model_dir), device_id='-1', quantize=True, intra_op_num_threads=4)


def _transcribe_with(pcm, recognizer):
    if len(pcm) < PCM_RATE // 2 or len(pcm) > MAX_PCM_BYTES or len(pcm) % 2:
        raise ValueError('录音长度无效，请录制 0.25～20 秒语音')
    import numpy as np

    audio = np.frombuffer(pcm, dtype='<i2').astype(np.float32) / 32768.0
    if float(np.sqrt(np.mean(audio ** 2))) < .001:
        raise ValueError('未检测到有效语音，请检查麦克风')
    result = recognizer(audio, language='auto', textnorm='withitn')
    if not result:
        raise ValueError('没有识别到语音')
    return recognized_text(result[0])


def transcribe(pcm, model_dir, runtime_dir):
    recognizer = _load_recognizer(model_dir, runtime_dir)
    return _transcribe_with(pcm, recognizer)


def _read_exact(stream, count):
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            return b''
        chunks.append(chunk)
        remaining -= len(chunk)
    return b''.join(chunks)


def _serve(model_dir, runtime_dir):
    with redirect_stdout(sys.stderr):
        recognizer = _load_recognizer(model_dir, runtime_dir)
    print(json.dumps({'ready': True}, ensure_ascii=False), flush=True)
    stdin = sys.stdin.buffer
    while True:
        header = _read_exact(stdin, 4)
        if not header:
            return
        (length,) = struct.unpack('>I', header)
        if length > MAX_PCM_BYTES + 1:
            print(json.dumps({'error': '录音长度超出限制'}, ensure_ascii=False), flush=True)
            return
        pcm = _read_exact(stdin, length) if length else b''
        if len(pcm) != length:
            return
        try:
            with redirect_stdout(sys.stderr):
                text = _transcribe_with(pcm, recognizer)
            print(json.dumps({'text': text}, ensure_ascii=False), flush=True)
        except Exception as exc:
            print(json.dumps({'error': str(exc)}, ensure_ascii=False), flush=True)


def main():
    if len(sys.argv) == 4 and sys.argv[1] == '--serve':
        try:
            _serve(Path(sys.argv[2]), Path(sys.argv[3]))
        except Exception as exc:
            print(json.dumps({'error': str(exc)}, ensure_ascii=False), flush=True)
            raise SystemExit(1)
        return
    if len(sys.argv) != 3:
        raise SystemExit('usage: speech_worker.py [--serve] MODEL_DIR RUNTIME_DIR')
    try:
        pcm = sys.stdin.buffer.read(MAX_PCM_BYTES + 1)
        with redirect_stdout(sys.stderr):
            text = transcribe(pcm, Path(sys.argv[1]), Path(sys.argv[2]))
        print(json.dumps({'text': text}, ensure_ascii=False), flush=True)
    except Exception as exc:
        print(json.dumps({'error': str(exc)}, ensure_ascii=False), flush=True)
        raise SystemExit(1)


if __name__ == '__main__':
    main()
