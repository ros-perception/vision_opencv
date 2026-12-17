# Software License Agreement (BSD License)
#
# Copyright (c) 2011, Willow Garage, Inc.
# Copyright (c) 2016, Tal Regev.
# Copyright (c) 2018 Intel Corporation.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Willow Garage, Inc. nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
####################################################################

import re
import sys

import sensor_msgs.msg

# OpenCV depth codes, which are the same in OpenCV 4 and 5.
_CV_DEPTH_TO_NUMPY = {0: 'uint8', 1: 'int8', 2: 'uint16', 3: 'int16', 4: 'int32', 5: 'float32',
                      6: 'float64'}
_CV_DEPTH_NAMES = {'8U': 'uint8', '8S': 'int8', '16U': 'uint16', '16S': 'int16',
                   '32S': 'int32', '32F': 'float32', '64F': 'float64'}

# (numpy dtype, number of channels) of the named encodings known to cv_bridge::getCvType().
# Decoding them here means converting a message does not have to load the compiled module
# (and with it the OpenCV libraries) when no color conversion is requested.
_NAMED_ENCODINGS = {
    'bgr8': ('uint8', 3), 'rgb8': ('uint8', 3), 'bgra8': ('uint8', 4), 'rgba8': ('uint8', 4),
    'mono8': ('uint8', 1), 'bgr16': ('uint16', 3), 'rgb16': ('uint16', 3),
    'bgra16': ('uint16', 4), 'rgba16': ('uint16', 4), 'mono16': ('uint16', 1),
    'yuv422': ('uint8', 2), 'yuv422_yuy2': ('uint8', 2), 'nv12': ('uint8', 1),
    'nv21': ('uint8', 1),
}
for _pattern in ('rggb', 'bggr', 'gbrg', 'grbg'):
    _NAMED_ENCODINGS['bayer_%s8' % _pattern] = ('uint8', 1)
    _NAMED_ENCODINGS['bayer_%s16' % _pattern] = ('uint16', 1)

_GENERIC_ENCODING = re.compile(r'(8U|8S|16U|16S|32S|32F|64F)(?:C([0-9]+))?')


class CvBridgeError(TypeError):
    """This is the error raised by :class:`cv_bridge.CvBridge` methods when they fail."""

    pass


class CvBridge(object):
    """
    The CvBridge is an object that converts between OpenCV Images and ROS Image messages.

       .. doctest::
           :options: -ELLIPSIS, +NORMALIZE_WHITESPACE

           >>> import cv2
           >>> import numpy as np
           >>> from cv_bridge import CvBridge
           >>> br = CvBridge()
           >>> dtype, n_channels = br.encoding_as_cvtype2('8UC3')
           >>> im = np.ndarray(shape=(480, 640, n_channels), dtype=dtype)
           >>> msg = br.cv2_to_imgmsg(im)  # Convert the image to a message
           >>> im2 = br.imgmsg_to_cv2(msg) # Convert the message to a new image
           >>> # Convert the image to a compress message
           >>> cmprsmsg = br.cv2_to_compressed_imgmsg(im)
           >>> # Convert the compress message to a new image
           >>> im22 = br.compressed_imgmsg_to_cv2(msg)
           >>> cv2.imwrite("this_was_a_message_briefly.png", im2)

    """

    # Compressed formats that store 16 bit images without reducing them to 8 bits.
    # The same list as keeps16Bits() in C++, plus pnm, which C++ has no Format for.
    _16bit_formats = ('jp2', 'png', 'tiff', 'tif', 'pgm', 'ppm', 'pnm')

    # Semi-planar YUV 4:2:0 encodings: a full resolution Y plane followed by a half height
    # interleaved UV plane, stored in a single channel array of height * 3 / 2 rows.
    _yuv420_semi_planar_encodings = ('nv12', 'nv21')

    def __init__(self):
        # cv2 is only imported when it is needed, see cvtype_to_name
        self._cvtype_to_name = None
        self.cvdepth_to_numpy_depth = dict(_CV_DEPTH_TO_NUMPY)

        self.numpy_type_to_cvtype = {'uint8': '8U', 'int8': '8S', 'uint16': '16U',
                                     'int16': '16S', 'int32': '32S', 'float32': '32F',
                                     'float64': '64F'}
        self.numpy_type_to_cvtype.update({v: k for k, v in self.numpy_type_to_cvtype.items()})

    @property
    def cvtype_to_name(self):
        """Map the type codes of the Python cv2 module to names like ``8UC3``."""
        if self._cvtype_to_name is None:
            import cv2
            self._cvtype_to_name = {}
            for t in ['8U', '8S', '16U', '16S', '32S', '32F', '64F']:
                for c in [1, 2, 3, 4]:
                    nm = '%sC%d' % (t, c)
                    self._cvtype_to_name[getattr(cv2, 'CV_%s' % nm)] = nm
        return self._cvtype_to_name

    @cvtype_to_name.setter
    def cvtype_to_name(self, value):
        self._cvtype_to_name = value

    def dtype_with_channels_to_cvtype2(self, dtype, n_channels):
        return '%sC%d' % (self.numpy_type_to_cvtype[dtype.name], n_channels)

    def cvtype2_to_dtype_with_channels(self, cvtype):
        from cv_bridge._cv_bridge import CV_MAT_CNWrap, CV_MAT_DEPTHWrap
        return self.cvdepth_to_numpy_depth[CV_MAT_DEPTHWrap(cvtype)], CV_MAT_CNWrap(cvtype)

    def encoding_to_cvtype2(self, encoding):
        from cv_bridge._cv_bridge import getCvType

        try:
            return getCvType(encoding)
        except RuntimeError as e:
            raise CvBridgeError(e)

    def encoding_to_dtype_with_channels(self, encoding):
        if encoding in _NAMED_ENCODINGS:
            return _NAMED_ENCODINGS[encoding]
        m = _GENERIC_ENCODING.fullmatch(encoding)
        if m:
            n_channels = int(m.group(2)) if m.group(2) is not None else 1
            if 1 <= n_channels <= 4:
                return _CV_DEPTH_NAMES[m.group(1)], n_channels
        # Anything else is left to the compiled module, which also reports the errors
        return self.cvtype2_to_dtype_with_channels(self.encoding_to_cvtype2(encoding))

    def compressed_imgmsg_to_cv2(self, cmprs_img_msg, desired_encoding='passthrough'):
        """
        Convert a sensor_msgs::CompressedImage message to an OpenCV :cpp:type:`cv::Mat`.

        :param cmprs_img_msg:   A :cpp:type:`sensor_msgs::CompressedImage` message
        :param desired_encoding:  The encoding of the image data, one of the following strings:

           * ``"passthrough"``
           * one of the standard strings in sensor_msgs/image_encodings.h

        :rtype: :cpp:type:`cv::Mat`
        :raises CvBridgeError: when conversion is not possible.

        If desired_encoding is ``"passthrough"``, then the returned image has the same encoding
        as img_msg. Otherwise desired_encoding must be one of the standard image encodings

        This function returns an OpenCV :cpp:type:`cv::Mat` message on success,
        or raises :exc:`cv_bridge.CvBridgeError` on failure.

        If the image only has one channel, the shape has size 2 (width and height)
        """
        import cv2
        import numpy as np

        str_msg = cmprs_img_msg.data
        buf = np.ndarray(shape=(1, len(str_msg)),
                         dtype=np.uint8, buffer=cmprs_img_msg.data)
        try:
            im = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
        except cv2.error as e:
            raise CvBridgeError('Could not decode the compressed image') from e
        if im is None:
            raise CvBridgeError('Could not decode the compressed image')

        if desired_encoding == 'passthrough':
            return im

        # The decoded image keeps the layout that was compressed: mono or color, 8 or 16 bit
        n_channels = 1 if im.ndim == 2 else im.shape[2]
        layout = {1: 'mono', 3: 'bgr', 4: 'bgra'}.get(n_channels)
        bits = {np.dtype(np.uint8): '8', np.dtype(np.uint16): '16'}.get(im.dtype)
        if layout is None or bits is None:
            raise CvBridgeError('Cannot convert a decoded image with %d channels of %s'
                                % (n_channels, im.dtype))
        if n_channels == 1 and im.ndim == 3:
            im = im[:, :, 0]

        from cv_bridge._cv_bridge import cvtColor2

        try:
            res = cvtColor2(im, layout + bits, desired_encoding)
        except RuntimeError as e:
            raise CvBridgeError(e)

        return res

    def imgmsg_to_cv2(self, img_msg, desired_encoding='passthrough'):
        """
        Convert a sensor_msgs::Image message to an OpenCV :cpp:type:`cv::Mat`.

        :param img_msg:   A :cpp:type:`sensor_msgs::Image` message
        :param desired_encoding:  The encoding of the image data, one of the following strings:

           * ``"passthrough"``
           * one of the standard strings in sensor_msgs/image_encodings.h

        :rtype: :cpp:type:`cv::Mat`
        :raises CvBridgeError: when conversion is not possible.

        If desired_encoding is ``"passthrough"``, then the returned image has the same encoding
        as img_msg. Otherwise desired_encoding must be one of the standard image encodings

        This function returns an OpenCV :cpp:type:`cv::Mat` message on success,
        or raises :exc:`cv_bridge.CvBridgeError` on failure.

        If the image only has one channel, the shape has size 2 (width and height)
        """
        import numpy as np
        dtype, n_channels = self.encoding_to_dtype_with_channels(img_msg.encoding)
        dtype = np.dtype(dtype)
        dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')

        img_buf = np.asarray(img_msg.data, dtype=dtype) if isinstance(
            img_msg.data, list) else img_msg.data

        rows = img_msg.height
        if img_msg.encoding in self._yuv420_semi_planar_encodings:
            if img_msg.height % 2 != 0 or img_msg.width % 2 != 0:
                raise CvBridgeError('Image is wrongly formed: %s requires even width and height, '
                                    'got %d x %d' % (img_msg.encoding, img_msg.width,
                                                     img_msg.height))
            # Y plane followed by the half height interleaved UV plane
            rows = img_msg.height * 3 // 2

        row_bytes = img_msg.width * n_channels * dtype.itemsize
        if img_msg.step < row_bytes:
            raise CvBridgeError('Image is wrongly formed: step (%d) < width * byte_depth * '
                                'num_channels (%d)' % (img_msg.step, row_bytes))
        # The padding after the last row may be missing.
        min_size = (rows - 1) * img_msg.step + row_bytes if rows else 0
        if len(img_msg.data) < min_size:
            raise CvBridgeError('Image is wrongly formed: data has %d bytes, but height, width '
                                'and step need at least %d' % (len(img_msg.data), min_size))

        # Rows are img_msg.step bytes apart, and the padding at the end of a row
        # need not be a whole number of pixels, so pass step as the row stride.
        if n_channels == 1:
            im = np.ndarray(shape=(rows, img_msg.width),
                            dtype=dtype, buffer=img_buf,
                            strides=(img_msg.step, dtype.itemsize))
        else:
            im = np.ndarray(shape=(rows, img_msg.width, n_channels),
                            dtype=dtype, buffer=img_buf,
                            strides=(img_msg.step, dtype.itemsize * n_channels, dtype.itemsize))
        im = np.ascontiguousarray(im)

        # If the byte order is different between the message and the system.
        if img_msg.is_bigendian == (sys.byteorder == 'little'):
            im = im.byteswap().view(im.dtype.newbyteorder())

        if desired_encoding == 'passthrough':
            return im

        from cv_bridge._cv_bridge import cvtColor2

        try:
            res = cvtColor2(im, img_msg.encoding, desired_encoding)
        except RuntimeError as e:
            raise CvBridgeError(e)

        return res

    def cv2_to_compressed_imgmsg(self, cvim, dst_format='jpg'):
        """
        Convert an OpenCV :cpp:type:`cv::Mat` type to a ROS sensor_msgs::CompressedImage message.

        :param cvim:      An OpenCV :cpp:type:`cv::Mat`
        :param dst_format:  The format of the image data, one of the file extensions
           supported by the OpenCV ``imencode`` function:

           * bmp, dib
           * jpeg, jpg, jpe
           * jp2
           * png
           * pbm, pgm, ppm
           * sr, ras
           * tiff, tif

        :rtype:           A sensor_msgs.msg.CompressedImage message
        :raises CvBridgeError: when the ``cvim`` has a type that is incompatible with ``format``

        This function returns a sensor_msgs::CompressedImage message on success,
        or raises :exc:`cv_bridge.CvBridgeError` on failure.
        """
        import cv2
        import numpy as np
        if not isinstance(cvim, (np.ndarray, np.generic)):
            raise TypeError('Your input type is not a numpy array')
        cmprs_img_msg = sensor_msgs.msg.CompressedImage()
        cmprs_img_msg.format = dst_format
        # A reader cannot tell the depth from the bare format and assumes 8 bits, so 16 bit
        # images are announced as '<type>; <format> compressed', the form the C++ cv_bridge
        # uses. Only for formats that keep the 16 bits.
        if cvim.dtype == np.uint16 and dst_format.lower() in self._16bit_formats:
            n_channels = 1 if cvim.ndim < 3 else cvim.shape[2]
            cv_type = self.dtype_with_channels_to_cvtype2(cvim.dtype, n_channels)
            cmprs_img_msg.format = '%s; %s compressed' % (cv_type, dst_format)
        ext_format = '.' + dst_format
        try:
            cmprs_img_msg.data.frombytes(cv2.imencode(ext_format, cvim)[1].reshape(-1))
        except RuntimeError as e:
            raise CvBridgeError(e)

        return cmprs_img_msg

    def cv2_to_imgmsg(self, cvim, encoding='passthrough', header=None):
        """
        Convert an OpenCV :cpp:type:`cv::Mat` type to a ROS sensor_msgs::Image message.

        :param cvim:      An OpenCV :cpp:type:`cv::Mat`
        :param encoding:  The encoding of the image data, one of the following strings:

           * ``"passthrough"``
           * one of the standard strings in sensor_msgs/image_encodings.h
        :param header:    A std_msgs.msg.Header message

        :rtype:           A sensor_msgs.msg.Image message
        :raises CvBridgeError: when the ``cvim`` has a type that is incompatible with ``encoding``

        If encoding is ``"passthrough"``, then the message has the same encoding as the image's
        OpenCV type. Otherwise desired_encoding must be one of the standard image encodings

        This function returns a sensor_msgs::Image message on success,
        or raises :exc:`cv_bridge.CvBridgeError` on failure.
        """
        import numpy as np
        if not isinstance(cvim, (np.ndarray, np.generic)):
            raise TypeError('Your input type is not a numpy array')
        img_msg = sensor_msgs.msg.Image()
        img_msg.height = cvim.shape[0]
        img_msg.width = cvim.shape[1]
        if encoding in self._yuv420_semi_planar_encodings:
            # The array holds the Y plane followed by the half height interleaved UV plane
            if len(cvim.shape) != 2 or cvim.shape[0] % 3 != 0 or cvim.shape[1] % 2 != 0:
                raise CvBridgeError('%s image needs a 2D array with an even number of columns '
                                    'and a number of rows multiple of 3, got shape %s'
                                    % (encoding, cvim.shape))
            img_msg.height = cvim.shape[0] // 3 * 2
        if header is not None:
            img_msg.header = header
        if len(cvim.shape) < 3:
            cv_type = self.dtype_with_channels_to_cvtype2(cvim.dtype, 1)
        else:
            cv_type = self.dtype_with_channels_to_cvtype2(cvim.dtype, cvim.shape[2])
        if encoding == 'passthrough':
            img_msg.encoding = cv_type
        else:
            img_msg.encoding = encoding
            # Verify that the supplied encoding is compatible with the type of the OpenCV image.
            # The type code is decoded by the compiled cv_bridge module that produced it, so the
            # check also works when the Python cv2 module comes from another OpenCV version,
            # whose type codes differ (for example OpenCV 5 from pip next to OpenCV 4).
            depth, n_channels = self.encoding_to_dtype_with_channels(encoding)
            if self.dtype_with_channels_to_cvtype2(np.dtype(depth), n_channels) != cv_type:
                raise CvBridgeError('encoding specified as %s, but image has incompatible type %s'
                                    % (encoding, cv_type))
        if cvim.dtype.byteorder == '>':
            img_msg.is_bigendian = True
        # Copy the pixels once: view the (C contiguous) array as bytes instead of going through
        # tobytes(), which makes a second copy. #443
        img_msg.data.frombytes(np.ascontiguousarray(cvim).reshape(-1).view(np.uint8))
        img_msg.step = len(img_msg.data) // cvim.shape[0]

        return img_msg
