import struct
import unittest

from test_rawimu_live import ROOT, live, reference_crc, session


def frame(i):
    header = struct.pack('<3sBHHI', b'\xaa\x44\x13', 40, 325, 2446, 12345000 + i*10)
    body = struct.pack('<IdI6i', 2446, 12345 + i*.01, 0x12448000 | ((255+i) % 256),
                       33, -22, 11, -66, 55, -44)
    return header + body + struct.pack('<I', reference_crc(header + body))


class RawimusTests(unittest.TestCase):
    def test_short_replay_matches_long_header_measurements(self):
        s = session()
        worker = live.ReplayWorker(s, str(ROOT / 'examples/rawimus_100hz.dat'), speed=0)
        worker.start()
        worker.join(10)
        self.assertEqual(s.state, 'finished')
        self.assertEqual(s.parser.fmt_counts, {'RAWIMUSB': 2000})
        self.assertEqual(s.parser.n_crc, 0)
        self.assertAlmostEqual(worker.timeline()['duration'], 19.99, places=5)
        long = session()
        long.feed((ROOT / 'examples/rawimu_test.dat').read_bytes())
        short_data, long_data = s.status_snapshot(), long.status_snapshot()
        for k in ('gx', 'gy', 'gz', 'ax', 'ay', 'az', 'status', 'week', 'sow'):
            self.assertEqual(short_data[k], long_data[k], k)

    def test_fragmented_short_frames_and_crc_recovery(self):
        s = session()
        broken = bytearray(frame(0))
        broken[-1] ^= 1
        for b in broken + frame(0) + frame(1):
            s.feed(bytes([b]))
        self.assertEqual(s.parser.n_crc, 1)
        self.assertEqual(s.parser.fmt_counts.get('RAWIMUSB'), 2)
        d = s.status_snapshot()
        self.assertEqual(d['counter'], [255, 0])
        self.assertEqual(d['stat_byte'], [128, 128])
        self.assertAlmostEqual(d['time_interval_ms'][1], 10., delta=.001)
        self.assertAlmostEqual(d['header_interval_ms'][1], 10., delta=.001)
        self.assertEqual(s.parser.frame_header_time, (2446, 12345.01))
        raw = s.parser.reg.by_id[325]['decode'](frame(0)[12:-4])
        self.assertEqual(raw['week'], 2446)
        self.assertEqual(tuple(raw['acc']), (11, -22, 33))
        self.assertEqual(tuple(raw['gyr']), (-44, 55, -66))
        self.assertIn('#RAWIMUSB', s.parser.reg.by_prefix)

    def test_mixed_stream(self):
        s = session()
        s.feed((ROOT/'examples/rawimu_test.dat').read_bytes()[:72] + frame(0))
        self.assertEqual(s.parser.fmt_counts, {'RAWIMU': 1, 'RAWIMUSB': 1})
