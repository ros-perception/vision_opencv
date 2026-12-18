import sys
import unittest

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import sensor_msgs.msg


class TestConversions(unittest.TestCase):

    def test_mono16_cv2(self):
        br = CvBridge()
        im = np.uint8(np.random.randint(0, 255, size=(480, 640, 3)))
        self.assertRaises(CvBridgeError, lambda: br.imgmsg_to_cv2(br.cv2_to_imgmsg(im), 'mono16'))
        br.imgmsg_to_cv2(br.cv2_to_imgmsg(im, 'rgb8'), 'mono16')

    def test_encode_decode_cv2(self):
        import cv2
        fmts = [cv2.CV_8U, cv2.CV_8S, cv2.CV_16U, cv2.CV_16S, cv2.CV_32S, cv2.CV_32F, cv2.CV_64F]

        cvb_en = CvBridge()
        cvb_de = CvBridge()

        for w in range(100, 800, 100):
            for h in range(100, 800, 100):
                for f in fmts:
                    for channels in ([], 1, 2, 3, 4, 5):
                        if channels == []:
                            original = np.uint8(np.random.randint(0, 255, size=(h, w)))
                        else:
                            original = np.uint8(np.random.randint(0, 255, size=(h, w, channels)))
                        rosmsg = cvb_en.cv2_to_imgmsg(original)
                        newimg = cvb_de.imgmsg_to_cv2(rosmsg)

                        self.assertTrue(original.dtype == newimg.dtype)
                        if channels == 1:
                            # in that case, a gray image has a shape of size 2
                            self.assertTrue(original.shape[:2] == newimg.shape[:2])
                        else:
                            self.assertTrue(original.shape == newimg.shape)
                        self.assertTrue(len(original.tobytes()) == len(newimg.tobytes()))

    # From:
    # http://docs.opencv.org/2.4/modules/highgui/doc/reading_and_writing_images_and_video.html#Mat
    # imread(const string& filename, int flags)
    def test_encode_decode_cv2_compressed(self):
        # FIXME: remove jp2(a.k.a JPEG2000) as its JASPER codec is disabled within Ubuntu opencv
        # library due to security issues, but it works once you rebuild your opencv library with
        # JASPER enabled
        formats = ['jpg', 'jpeg', 'jpe', 'png', 'bmp', 'dib',
                   'sr', 'ras', 'tif', 'tiff']  # this formats rviz is not support

        cvb_en = CvBridge()
        cvb_de = CvBridge()

        for w in range(100, 800, 100):
            for h in range(100, 800, 100):
                for f in formats:
                    for channels in ([], 1, 3):
                        if channels == []:
                            original = np.uint8(np.random.randint(0, 255, size=(h, w)))
                        else:
                            original = np.uint8(np.random.randint(0, 255, size=(h, w, channels)))

                        compress_rosmsg = cvb_en.cv2_to_compressed_imgmsg(original, f)
                        newimg = cvb_de.compressed_imgmsg_to_cv2(compress_rosmsg)
                        self.assertTrue(original.dtype == newimg.dtype)
                        if channels == 1:
                            # in that case, a gray image has a shape of size 2
                            self.assertTrue(original.shape[:2] == newimg.shape[:2])
                        else:
                            self.assertTrue(original.shape == newimg.shape)
                        self.assertTrue(len(original.tobytes()) == len(newimg.tobytes()))

    def test_compressed_desired_encoding(self):
        # The decoded image is not always bgr8: mono, 16 bit and 4 channel images keep their
        # layout through PNG, and converting them to a desired encoding must start from it.
        br = CvBridge()
        rng = np.random.default_rng(0)
        mono8 = rng.integers(0, 256, (6, 8), dtype=np.uint8)
        mono16 = rng.integers(0, 65536, (6, 8), dtype=np.uint16)
        bgr8 = rng.integers(0, 256, (6, 8, 3), dtype=np.uint8)
        bgra8 = rng.integers(0, 256, (6, 8, 4), dtype=np.uint8)
        bgr16 = rng.integers(0, 65536, (6, 8, 3), dtype=np.uint16)

        def decode(img, desired_encoding):
            msg = br.cv2_to_compressed_imgmsg(img, 'png')
            return br.compressed_imgmsg_to_cv2(msg, desired_encoding)

        np.testing.assert_array_equal(decode(mono8, 'mono8'), mono8)
        np.testing.assert_array_equal(decode(mono8, 'bgr8'), np.dstack([mono8] * 3))
        np.testing.assert_array_equal(decode(mono16, 'mono16'), mono16)
        # Scaled down as for an uncompressed mono16 image
        np.testing.assert_array_equal(
            decode(mono16, 'mono8'),
            br.imgmsg_to_cv2(br.cv2_to_imgmsg(mono16, 'mono16'), 'mono8'))
        np.testing.assert_array_equal(decode(bgr8, 'bgr8'), bgr8)
        np.testing.assert_array_equal(decode(bgr8, 'rgb8'), bgr8[:, :, ::-1])
        np.testing.assert_array_equal(decode(bgra8, 'bgra8'), bgra8)
        np.testing.assert_array_equal(decode(bgra8, 'rgba8'), bgra8[:, :, [2, 1, 0, 3]])
        np.testing.assert_array_equal(decode(bgra8, 'bgr8'), bgra8[:, :, :3])
        np.testing.assert_array_equal(decode(bgr16, 'bgr16'), bgr16)
        np.testing.assert_array_equal(decode(bgr16, 'rgb16'), bgr16[:, :, ::-1])

    def test_invalid_compressed_image(self):
        br = CvBridge()
        for data in (b'', b'not an image'):
            msg = sensor_msgs.msg.CompressedImage(format='png', data=data)
            for encoding in ('passthrough', 'bgr8'):
                with self.subTest(data=data, encoding=encoding):
                    with self.assertRaises(CvBridgeError):
                        br.compressed_imgmsg_to_cv2(msg, encoding)

    def test_compressed_format(self):
        br = CvBridge()

        # 8 bit images keep the bare format: readers then assume mono8 or bgr8.
        self.assertEqual(br.cv2_to_compressed_imgmsg(np.zeros((4, 4, 3), np.uint8), 'jpg').format,
                         'jpg')
        self.assertEqual(br.cv2_to_compressed_imgmsg(np.zeros((4, 4), np.uint8), 'png').format,
                         'png')

        # 16 bit images announce their type when the format keeps the 16 bits.
        # pgm only stores one channel and ppm only three.
        cases = (('png', (4, 4), '16UC1'), ('png', (4, 4, 3), '16UC3'),
                 ('png', (4, 4, 4), '16UC4'), ('png', (4, 4, 1), '16UC1'),
                 ('PNG', (4, 4), '16UC1'),
                 ('tiff', (4, 4), '16UC1'), ('tiff', (4, 4, 3), '16UC3'),
                 ('tif', (4, 4), '16UC1'), ('tif', (4, 4, 3), '16UC3'),
                 ('pgm', (4, 4), '16UC1'), ('ppm', (4, 4, 3), '16UC3'),
                 ('pnm', (4, 4), '16UC1'), ('pnm', (4, 4, 3), '16UC3'))
        for dst_format, shape, cv_type in cases:
            img = (np.arange(np.prod(shape)) * 4000).astype(np.uint16).reshape(shape)
            msg = br.cv2_to_compressed_imgmsg(img, dst_format)
            self.assertEqual(msg.format, '%s; %s compressed' % (cv_type, dst_format))
            decoded = br.compressed_imgmsg_to_cv2(msg)
            self.assertEqual(decoded.dtype, np.uint16, msg=(dst_format, shape))
            np.testing.assert_array_equal(decoded, img.squeeze(), err_msg=dst_format)

        # jp2 keeps 16 bits too, as in C++. OpenJPEG cannot encode very small images, and
        # OpenCV writes it lossy by default, so the values are only close.
        gradient = 1000 + 400 * np.add.outer(np.arange(64), np.arange(64))
        for img, cv_type in ((gradient.astype(np.uint16), '16UC1'),
                             (np.dstack([gradient] * 3).astype(np.uint16), '16UC3')):
            msg = br.cv2_to_compressed_imgmsg(img, 'jp2')
            self.assertEqual(msg.format, '%s; jp2 compressed' % cv_type)
            decoded = br.compressed_imgmsg_to_cv2(msg)
            self.assertEqual(decoded.dtype, np.uint16)
            self.assertLessEqual(np.abs(decoded.astype(int) - img).max(), 100)

        # Signed and floating point images are stored as 8 bits, so no type is announced.
        for dtype in (np.int8, np.int16, np.int32, np.float32, np.float64):
            for shape in ((4, 4), (4, 4, 3)):
                msg = br.cv2_to_compressed_imgmsg(np.zeros(shape, dtype), 'png')
                self.assertEqual(msg.format, 'png', msg=(dtype, shape))
                self.assertEqual(br.compressed_imgmsg_to_cv2(msg).dtype, np.uint8)

        # These formats reduce the image to 8 bits, so the format must not announce 16.
        for dst_format in ('jpg', 'jpeg', 'bmp'):
            for shape in ((4, 4), (4, 4, 3)):
                msg = br.cv2_to_compressed_imgmsg(np.zeros(shape, np.uint16), dst_format)
                self.assertEqual(msg.format, dst_format)
                self.assertEqual(br.compressed_imgmsg_to_cv2(msg).dtype, np.uint8)

        # 8 bit images never announce a type, also in the formats that could keep 16 bits.
        for dst_format in ('png', 'tiff', 'pnm'):
            for shape in ((4, 4), (4, 4, 3)):
                msg = br.cv2_to_compressed_imgmsg(np.zeros(shape, np.uint8), dst_format)
                self.assertEqual(msg.format, dst_format)

    def test_yuv420_semi_planar(self):
        import cv2
        br = CvBridge()
        rng = np.random.default_rng(0)
        w, h = 64, 48
        for encoding, code in (('nv12', cv2.COLOR_YUV2BGR_NV12), ('nv21', cv2.COLOR_YUV2BGR_NV21)):
            yuv = rng.integers(0, 256, size=(h * 3 // 2, w), dtype=np.uint8)
            msg = br.cv2_to_imgmsg(yuv, encoding)
            self.assertEqual(msg.height, h)
            self.assertEqual(msg.width, w)
            self.assertEqual(msg.step, w)
            self.assertEqual(len(msg.data), w * h * 3 // 2)

            self.assertTrue((br.imgmsg_to_cv2(msg) == yuv).all())
            bgr = br.imgmsg_to_cv2(msg, 'bgr8')
            self.assertEqual(bgr.shape, (h, w, 3))
            self.assertTrue((bgr == cv2.cvtColor(yuv, code)).all())

            self.assertRaises(CvBridgeError,
                              lambda: br.cv2_to_imgmsg(np.zeros((h + 1, w), np.uint8), encoding))

            # Odd width or height is rejected, as in C++
            for odd_w, odd_h in ((w - 1, h), (w, h - 1)):
                odd = br.cv2_to_imgmsg(np.zeros((odd_h, odd_w), np.uint8), 'mono8')
                odd.encoding = encoding
                odd.data = bytes(odd_w * odd_h * 3 // 2 + odd_w)  # large enough for any layout
                self.assertRaises(CvBridgeError, lambda: br.imgmsg_to_cv2(odd))

    def test_endianness(self):
        br = CvBridge()
        dtype = np.dtype('int32')
        # Set to big endian.
        dtype = dtype.newbyteorder('>')
        img = np.random.randint(0, 255, size=(30, 40))
        msg = br.cv2_to_imgmsg(img.astype(dtype))
        self.assertTrue(msg.is_bigendian)
        self.assertTrue((br.imgmsg_to_cv2(msg) == img).all())

    def test_generic_to_known_format(self):
        # A generic type can be labelled as a known format of the same type (#497)
        br = CvBridge()
        img = np.arange(2 * 3 * 3, dtype=np.uint16).reshape(2, 3, 3) * 1000
        msg = br.cv2_to_imgmsg(img, '16UC3')
        np.testing.assert_array_equal(br.imgmsg_to_cv2(msg, 'bgr16'), img)
        np.testing.assert_array_equal(br.imgmsg_to_cv2(msg, 'rgb16'), img)
        # A different depth or number of channels is still rejected
        self.assertRaises(CvBridgeError, br.imgmsg_to_cv2, msg, 'bgr8')
        self.assertRaises(CvBridgeError, br.imgmsg_to_cv2, msg, 'mono16')

    def test_cv2_to_imgmsg_data(self):
        # The message holds the pixels in row order, whatever the dtype and memory layout. #443
        br = CvBridge()
        rng = np.random.default_rng(0)
        for dtype in (np.uint8, np.int8, np.uint16, np.int16, np.int32, np.float32, np.float64):
            for shape in ((6, 8), (6, 8, 1), (6, 8, 3), (6, 8, 4)):
                img = (rng.random(shape) * 100).astype(dtype)
                msg = br.cv2_to_imgmsg(img)
                self.assertEqual(bytes(msg.data), img.tobytes(), msg=(dtype, shape))
                self.assertEqual(msg.step, img.strides[0], msg=(dtype, shape))
                np.testing.assert_array_equal(br.imgmsg_to_cv2(msg).reshape(shape), img)

        # Arrays that are not C contiguous are copied in row order
        base = np.arange(10 * 12 * 3, dtype=np.float32).reshape(10, 12, 3)
        for img in (base[::2, 1:7], base[:, :, ::-1], np.asfortranarray(base),
                    base.transpose(1, 0, 2)):
            self.assertFalse(img.flags['C_CONTIGUOUS'])
            msg = br.cv2_to_imgmsg(img)
            self.assertEqual(bytes(msg.data), img.tobytes())
            self.assertEqual(msg.step, img.shape[1] * 3 * 4)
            np.testing.assert_array_equal(br.imgmsg_to_cv2(msg), img)

        # Big endian floats keep their byte order
        img = np.linspace(0, 1, 20, dtype='>f4').reshape(4, 5)
        msg = br.cv2_to_imgmsg(img)
        self.assertTrue(msg.is_bigendian)
        self.assertEqual(bytes(msg.data), img.tobytes())
        np.testing.assert_array_equal(br.imgmsg_to_cv2(msg), img)

    def test_row_padding(self):
        # Rows padded to a 4-byte boundary: the padding is not a whole number of pixels.
        br = CvBridge()
        for encoding, dtype, channels in [('rgb8', np.uint8, 3), ('mono8', np.uint8, 1),
                                          ('16UC3', np.uint16, 3)]:
            h, w = 3, 5
            shape = (h, w, channels) if channels > 1 else (h, w)
            img = np.arange(1, np.prod(shape) + 1).astype(dtype).reshape(shape)
            row_bytes = w * channels * np.dtype(dtype).itemsize
            step = (row_bytes + 3) // 4 * 4
            if step == row_bytes:
                step += 4
            data = np.zeros((h, step), dtype=np.uint8)
            data[:, :row_bytes] = img.view(np.uint8).reshape(h, row_bytes)
            msg = sensor_msgs.msg.Image(height=h, width=w, encoding=encoding, step=step,
                                        is_bigendian=(sys.byteorder == 'big'),
                                        data=data.tobytes())
            np.testing.assert_array_equal(br.imgmsg_to_cv2(msg), img, err_msg=encoding)

    def test_malformed_image(self):
        br = CvBridge()

        def image(step, size):
            return sensor_msgs.msg.Image(height=2, width=4, encoding='rgb8', step=step,
                                         data=bytes(size))

        # A row needs 12 bytes.
        self.assertRaises(CvBridgeError, br.imgmsg_to_cv2, image(step=0, size=24))
        self.assertRaises(CvBridgeError, br.imgmsg_to_cv2, image(step=9, size=24))
        # The second row is not complete.
        self.assertRaises(CvBridgeError, br.imgmsg_to_cv2, image(step=16, size=27))
        # Only the padding of the last row is missing.
        self.assertEqual(br.imgmsg_to_cv2(image(step=16, size=28)).shape, (2, 4, 3))

    def test_cv2_type_codes_from_other_opencv(self):
        # The Python cv2 module may come from another OpenCV version than the one cv_bridge
        # was built against (e.g. opencv-python 5 next to the system OpenCV 4), so its type
        # codes do not match the ones returned by getCvType(). Encoding must still work.
        br = CvBridge()
        br.cvtype_to_name = {(k << 2) | 0x7f: v for k, v in br.cvtype_to_name.items()}
        img = np.zeros((2, 4, 3), dtype=np.uint8)
        for encoding in ['rgb8', 'bgr8', '8UC3']:
            msg = br.cv2_to_imgmsg(img, encoding)
            self.assertEqual(msg.encoding, encoding)
            np.testing.assert_array_equal(br.imgmsg_to_cv2(msg), img, err_msg=encoding)
        self.assertEqual(br.cv2_to_imgmsg(np.zeros((2, 4), np.uint16), 'mono16').encoding,
                         'mono16')
        # An encoding that does not match the image is still rejected
        self.assertRaises(CvBridgeError, br.cv2_to_imgmsg, img, 'mono8')
        self.assertRaises(CvBridgeError, br.cv2_to_imgmsg, img, '16UC3')


if __name__ == '__main__':

    suite = unittest.TestSuite()
    suite.addTest(TestConversions('test_mono16_cv2'))
    suite.addTest(TestConversions('test_encode_decode_cv2'))
    suite.addTest(TestConversions('test_encode_decode_cv2_compressed'))
    suite.addTest(TestConversions('test_compressed_desired_encoding'))
    suite.addTest(TestConversions('test_invalid_compressed_image'))
    suite.addTest(TestConversions('test_compressed_format'))
    suite.addTest(TestConversions('test_yuv420_semi_planar'))
    suite.addTest(TestConversions('test_endianness'))
    suite.addTest(TestConversions('test_generic_to_known_format'))
    suite.addTest(TestConversions('test_cv2_to_imgmsg_data'))
    suite.addTest(TestConversions('test_row_padding'))
    suite.addTest(TestConversions('test_malformed_image'))
    suite.addTest(TestConversions('test_cv2_type_codes_from_other_opencv'))
    unittest.TextTestRunner(verbosity=2).run(suite)
