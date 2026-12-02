from .core import CvBridge, CvBridgeError  # noqa: F401

# python bindings
# They are loaded on first use, as the compiled module pulls in the OpenCV libraries.
_BINDINGS = ('cvtColorForDisplay', 'getCvType')


def __getattr__(name):
    if name in _BINDINGS:
        # This try is just to satisfy doc jobs that are built differently.
        try:
            from cv_bridge import _cv_bridge
        except ImportError:
            pass
        else:
            return getattr(_cv_bridge, name)
    raise AttributeError('module %r has no attribute %r' % (__name__, name))


def __dir__():
    return sorted(list(globals()) + list(_BINDINGS))
