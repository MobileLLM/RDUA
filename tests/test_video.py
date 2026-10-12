"""Check multi-camera MP4 encoding, trace references, and error cleanup."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

import imageio.v2 as imageio
import numpy as np

from codesign.evaluation.video import ObservationVideos


class VideoTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.output = Path(self.temp.name)

    def test_multiple_cameras_encode_observation_frames_at_control_rate(self):
        recorder = ObservationVideos(self.output, 0.05, ['robot/camera', 'robot%2Fcamera'])
        red = np.full((25, 31, 3), [240, 10, 10], dtype=np.uint8)
        blue = np.full((24, 32, 3), [10, 10, 240], dtype=np.uint8)
        obs = {'joint_position': np.array([1.0]), 'camera_rgb': {'robot/camera': red, 'robot%2Fcamera': blue}}
        try:
            for index in range(3):
                logged = recorder.append(obs)
                self.assertEqual(logged['camera_rgb']['robot/camera']['frame_index'], index)
                self.assertIs(obs['camera_rgb']['robot/camera'], red)
                self.assertIs(logged['joint_position'], obs['joint_position'])
        finally:
            recorder.close()
        self.assertEqual(len(list((self.output / 'videos').glob('*.mp4'))), 2)
        for camera, channel in [('robot/camera', 0), ('robot%2Fcamera', 2)]:
            metadata = recorder.metadata[camera]
            self.assertTrue(metadata['finalized'])
            path = self.output / metadata['path']
            self.assertEqual(path.parent, self.output / 'videos')
            reader = imageio.get_reader(path, format='FFMPEG')
            try:
                self.assertEqual(reader.count_frames(), 3)
                self.assertAlmostEqual(reader.get_meta_data()['fps'], 20)
                frame = reader.get_data(0)
                self.assertEqual(frame.shape, (metadata['encoded_height'], metadata['encoded_width'], 3))
                self.assertGreater(frame[:, :, channel].mean(), 220)
            finally:
                reader.close()

    def test_missing_or_invalid_frames_fail_explicitly(self):
        recorder = ObservationVideos(self.output, 0.05, ['camera'])
        try:
            with self.assertRaisesRegex(ValueError, 'declared cameras'):
                recorder.append({})
            with self.assertRaisesRegex(ValueError, 'uint8 RGB'):
                recorder.append({'camera_rgb': {'camera': np.zeros((24, 32))}})
        finally:
            recorder.close()

    def test_close_attempts_every_writer_on_error(self):
        recorder = ObservationVideos(self.output, 0.05, ['first', 'second'])
        first, second = Mock(), Mock()
        first.close.side_effect = RuntimeError('encoder failure')
        recorder.writers = {'first': first, 'second': second}
        recorder.metadata = {name: {'path': f'videos/{name}.mp4', 'finalized': False} for name in recorder.writers}
        (recorder.directory / 'second.mp4').write_bytes(b'encoded')
        with self.assertRaisesRegex(RuntimeError, 'encoder failure'):
            recorder.close()
        first.close.assert_called_once()
        second.close.assert_called_once()
        self.assertTrue(recorder.metadata['second']['finalized'])


if __name__ == '__main__':
    unittest.main()
