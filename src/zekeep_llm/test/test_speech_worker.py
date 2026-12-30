"""ASR text filtering without audio recording, LLM requests or robot motion."""

import unittest

from zekeep_llm.speech_worker import recognized_text


class SpeechWorkerTest(unittest.TestCase):
    def test_strips_model_tags_from_command(self):
        self.assertEqual(recognized_text('<|zh|><|NEUTRAL|><|Speech|><|withitn|>查询机械臂状态。'), '查询机械臂状态。')

    def test_silence_and_empty_result_are_rejected(self):
        for result in ('<|nospeech|><|NEUTRAL|>', '...', '<|nospeech|>停止', '<|BGM|>停止'):
            with self.assertRaises(ValueError):
                recognized_text(result)


if __name__ == '__main__':
    unittest.main()
