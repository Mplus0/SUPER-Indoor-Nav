import math
import struct
import unittest
from types import SimpleNamespace as Box
import numpy as np

from gps_handoff.cloud import translate
from gps_handoff.fusion import Handoff
from gps_handoff.geo import LocalFrame
from gps_handoff.model import GpsModel


class Geometry(unittest.TestCase):
    def test_equatorial_known_east_and_up(self):
        origin = LocalFrame(0, 0, 0)
        np.testing.assert_allclose(origin.world(0, .001, 0),
                                   [111.319490788, 0, -.000971446], atol=1e-6)
        np.testing.assert_allclose(origin.world(0, 0, 5), [0,0,5], atol=1e-7)

    def test_rotated_world(self):
        f = LocalFrame(22.5, 113.9, 20, 90)
        self.assertLess(f.world(22.5, 113.901, 20)[1], -100.)
        for p in ((-16,-32.6,1.63),(-16,3.48,1.35),(14,8,5.1)):
            np.testing.assert_allclose(f.world(*f.geodetic(p)), p, atol=1e-6)

    def test_invalid_point(self):
        for p in ((91,0,0),(0,-181,0),(0,0,math.nan)):
            with self.assertRaises(ValueError):
                LocalFrame(0,0,0).world(*p)

    def test_cloud_stride_and_endian(self):
        for order in ('>', '<'):
            raw = struct.pack(order+'4f4x4f4x', 1,2,3,4,5,6,7,8)
            msg = Box(header=Box(frame_id='world'), height=2, width=1, row_step=20,
                      point_step=16, is_bigendian=order=='>', data=raw,
                      fields=[Box(name=k, offset=4*i, datatype=7, count=1)
                              for i,k in enumerate('xyzi')])
            translate(msg, [.25, -.5])
            self.assertEqual(struct.unpack(order+'4f4x4f4x', msg.data),
                             (1.25,1.5,3,4,5.25,5.5,7,8))
            msg.header.frame_id = 'camera_init'
            with self.assertRaises(ValueError):
                translate(msg, [1,1])

    def test_simulator_modes_and_rate(self):
        profile = [[0,'fix',.3,0], [1,'no_fix',1,0], [2,'silent',1,0]]
        a,b = [GpsModel(LocalFrame(0,0,0), profile) for _ in range(2)]
        self.assertEqual(a.sample(5,[0]*3), b.sample(5,[0]*3))
        self.assertIsNone(a.sample(5.1,[0]*3))
        self.assertFalse(a.sample(6,[0]*3)[0])
        self.assertIsNone(a.sample(7,[0]*3))


class Fusion(unittest.TestCase):
    def setUp(self):
        self.h = Handoff()

    def tick(self, t, fix=True, sigma=.3):
        if fix:
            self.h.fix(t, (t+1, 0), sigma)
        return self.h.odom(t, [t,0,1.35], t)

    def lock(self):
        for t in (.1,.2,.3,.4):
            self.tick(t)
        self.assertEqual(self.h.status(.4)[0], 'FUSED')
        self.assertGreater(self.h.offset[0], 0)

    def test_no_fake_odom(self):
        self.h.fix(1, [2,3], .1)
        self.assertEqual(self.h.status(1)[0], 'WAIT_LIO')
        self.assertIsNone(self.h.odom(1, [1,2,3], 2))
        self.assertIsNone(self.h.odom(2, [1,math.nan,3], 2))
        self.tick(2.)
        self.assertIsNone(self.tick(2.))
        self.assertIsNone(self.tick(1.9))
        self.assertEqual(self.h.status(2.5)[0], 'DEGRADED')

    def test_interpolation_and_duplicate(self):
        self.tick(1, False)
        self.h.fix(1.1, (1.1,0), .2)
        self.h.fix(1.1, (1.9,0), .2)
        self.h.fix(1., None, 0)
        self.tick(1.2, False)
        self.assertEqual(self.h.count, 1)
        for i in range(2,6):
            t = 1+.2*i
            self.h.fix(t-.1, (t-.1,0), .2)
            self.tick(t, False)
        self.assertEqual(self.h.status(2)[0], 'FUSED')
        np.testing.assert_allclose(self.h.offset, 0., atol=1e-12)

    def test_drop_and_recover(self):
        self.lock()
        offset = self.h.offset.copy()
        for i, (xy, sigma, reason) in enumerate([
                (None, .1, 'no_fix'), ([0,0], .8, 'poor_quality'),
                ([0,0], math.nan, 'poor_quality'), ([0,0], 0, 'poor_quality'),
                ([10,10], .1, 'outlier')]):
            t = .5 + i*.1
            self.h.fix(t, xy, sigma)
            result = self.tick(t, False)
            self.assertEqual(self.h.status(t), ('LIO_ONLY',reason))
            np.testing.assert_allclose(result, [t+offset[0],0,1.35])
        for t in (1.,1.1):
            self.tick(t)
            self.assertEqual(self.h.status(t)[0], 'RECOVERING')
        self.tick(1.2)
        self.assertEqual(self.h.status(1.2)[0], 'FUSED')

    def test_silent_and_degraded(self):
        self.lock()
        for i in range(5,13):
            self.tick(i*.1, False)
        self.assertEqual(self.h.status(1.2), ('LIO_ONLY','gps_timeout'))
        self.assertEqual(self.h.status(1.6)[0], 'DEGRADED')
        self.tick(2.)
        self.assertEqual(self.h.status(2.)[0], 'RECOVERING')

    def test_lio_gap_resets_confidence(self):
        self.lock()
        self.tick(.8)
        self.assertEqual(self.h.status(.8)[0], 'RECOVERING')

    def test_slew_and_height(self):
        last = np.zeros(2)
        for i in range(1,150):
            t = i*.1
            result = self.tick(t)
            self.assertLessEqual(np.linalg.norm(self.h.offset-last), .00800001)
            self.assertEqual(result[2], 1.35)
            last = self.h.offset.copy()
        self.assertGreater(self.h.offset[0], .9)

    def test_invalid_configuration(self):
        for opt in ({'max_sigma':-1}, {'correction_rate':math.inf}, {'good_fixes':0}):
            with self.assertRaises(ValueError):
                Handoff(**opt)
