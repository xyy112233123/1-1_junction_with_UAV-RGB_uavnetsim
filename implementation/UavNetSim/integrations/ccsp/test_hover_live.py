"""Test that the live HTTP preview serves only the latest bounded frame."""
import json
import time
import unittest
from urllib.request import urlopen
from hover_live import Preview


class PreviewTests(unittest.TestCase):
    def test_latest_frame_and_age(self):
        preview = Preview(0)
        url = f'http://127.0.0.1:{preview.server.server_port}'
        try:
            with urlopen(url) as response:
                self.assertIn('在线车辆测速', response.read().decode())
            preview.publish(b'first', {'frame': 1, 'published_monotonic_s': time.perf_counter()})
            preview.publish(b'second', {'frame': 2, 'published_monotonic_s': time.perf_counter()-.1})
            with urlopen(url+'/state') as response:
                state = json.load(response)
            self.assertEqual(state['frame'], 2)
            self.assertGreaterEqual(state['latest_frame_age_ms'], 100)
            self.assertNotIn('published_monotonic_s', state)
            with urlopen(url+'/frame.jpg') as response:
                self.assertEqual(response.read(), b'second')
                self.assertEqual(response.headers['Cache-Control'], 'no-store')
        finally:
            preview.close()
        self.assertFalse(preview.thread.is_alive())


if __name__ == '__main__':
    unittest.main()
