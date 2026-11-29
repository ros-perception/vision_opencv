import subprocess
import sys
import unittest

from cv_bridge import CvBridge, CvBridgeError, getCvType
from cv_bridge._cv_bridge import CV_MAT_CNWrap, CV_MAT_DEPTHWrap


class TestLazyImport(unittest.TestCase):

    def test_passthrough_does_not_load_opencv(self):
        # Converting without a color conversion needs neither cv2 nor the compiled module
        script = """
import sys
import numpy as np
import sensor_msgs.msg
from cv_bridge import CvBridge
br = CvBridge()
for encoding in ['rgb8', 'mono16', 'bayer_rggb8', 'yuv422', '32FC1', '16SC3', '64F']:
    msg = sensor_msgs.msg.Image(height=2, width=4, encoding=encoding)
    dtype, n_channels = br.encoding_to_dtype_with_channels(encoding)
    msg.step = 4 * n_channels * np.dtype(dtype).itemsize
    msg.data = bytes(2 * msg.step)
    msg.is_bigendian = sys.byteorder == 'big'
    im = br.imgmsg_to_cv2(msg)
    assert im.dtype == np.dtype(dtype), encoding
br.cv2_to_imgmsg(np.zeros((2, 4, 3), np.uint8))
loaded = [m for m in ('cv2', 'cv_bridge._cv_bridge') if m in sys.modules]
assert not loaded, loaded
"""
        subprocess.run([sys.executable, '-c', script], check=True)

    def test_encodings_match_compiled_module(self):
        br = CvBridge()
        encodings = ['bgr8', 'rgb8', 'bgra8', 'rgba8', 'mono8', 'bgr16', 'rgb16', 'bgra16',
                     'rgba16', 'mono16', 'yuv422', 'yuv422_yuy2', 'nv12', 'nv21']
        for pattern in ['rggb', 'bggr', 'gbrg', 'grbg']:
            encodings += ['bayer_%s8' % pattern, 'bayer_%s16' % pattern]
        for depth in ['8U', '8S', '16U', '16S', '32S', '32F', '64F']:
            encodings.append(depth)
            encodings += ['%sC%d' % (depth, c) for c in [1, 2, 3, 4, 5, 10]]
        for encoding in encodings:
            cvtype = getCvType(encoding)
            expected = (br.cvdepth_to_numpy_depth[CV_MAT_DEPTHWrap(cvtype)],
                        CV_MAT_CNWrap(cvtype))
            self.assertEqual(br.encoding_to_dtype_with_channels(encoding), expected, encoding)

    def test_unknown_encoding(self):
        br = CvBridge()
        for encoding in ['', 'foo', '8UC', '8u', 'rgb8 ', '12UC1']:
            self.assertRaises(CvBridgeError, br.encoding_to_dtype_with_channels, encoding)

    def test_cvtype_to_name(self):
        import cv2
        br = CvBridge()
        self.assertEqual(br.cvtype_to_name[cv2.CV_8UC3], '8UC3')
        self.assertEqual(br.cvtype_to_name[cv2.CV_64FC1], '64FC1')
        self.assertEqual(len(br.cvtype_to_name), 28)


if __name__ == '__main__':
    unittest.main()
