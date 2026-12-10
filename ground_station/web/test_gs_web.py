"""python3 -m unittest test_gs_web   (no hardware needed)"""
import unittest

import gs_web as G


class SafeSkipsTheQueue(unittest.TestCase):
    def setUp(self):
        G.S = G.State()

    def test_safe_drops_route_upload_and_inflight(self):
        wps = [{'lat': 44.5646, 'lon': -123.2620, 'margin': 20}, {'lat': 44.5650, 'lon': -123.2615, 'margin': 20}]
        _, err = G.cmd_route(wps, 8, 10, auto=True)
        self.assertIsNone(err)
        G.S.inflight = G.S.queue.popleft()          # first route command sent, waiting for its ack
        inflight, queued = G.S.inflight, list(G.S.queue)

        self.assertIsNone(G.cmd_mode('SAFE'))

        self.assertEqual([c.label for c in G.S.queue], ['mode SAFE'])
        self.assertIsNone(G.S.inflight)
        self.assertIsNone(G.S.route['upload'])     # a failed commit can no longer re-queue the upload and its AUTO
        self.assertTrue(all(c.status == 'cancelled' for c in [inflight] + queued))

    def test_other_modes_still_queue(self):
        G.cmd_heading(90)
        G.cmd_mode('AUTO')
        self.assertEqual([c.label for c in G.S.queue], ['heading 90°', 'mode AUTO'])


if __name__ == '__main__':
    unittest.main()
