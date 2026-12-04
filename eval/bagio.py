"""Small helpers to read the curb_test MCAP bags (rosbag2_py)."""
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

_DT = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}


def reader(bag, topics, start_abs=None):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    if start_abs is not None:
        r.seek(int(start_abs * 1e9))
    while r.has_next():
        topic, data, t = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic])), t * 1e-9


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def cloud_to_struct(msg):
    """PointCloud2 -> numpy structured array with the message's own fields."""
    dt = np.dtype({'names': [f.name for f in msg.fields],
                   'formats': [_DT[f.datatype] for f in msg.fields],
                   'offsets': [f.offset for f in msg.fields],
                   'itemsize': msg.point_step})
    return np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)


def local_ground_height(xyz, cell=1.0, nb=1):
    """Height of each point above the local ground: min z over its (2*nb+1)^2 cell neighbourhood."""
    ij = np.floor(xyz[:, :2] / cell).astype(np.int64)
    ij -= ij.min(0)
    W = ij[:, 1].max() + 1 + 2 * nb
    H = ij[:, 0].max() + 1 + 2 * nb
    g = np.full((H, W), np.inf)
    np.minimum.at(g, (ij[:, 0] + nb, ij[:, 1] + nb), xyz[:, 2])
    from scipy.ndimage import minimum_filter
    g = minimum_filter(g, size=2 * nb + 1, mode='constant', cval=np.inf)
    return xyz[:, 2] - g[ij[:, 0] + nb, ij[:, 1] + nb]
