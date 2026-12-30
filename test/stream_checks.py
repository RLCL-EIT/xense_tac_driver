"""Wire expectations shared by the live and replay checks."""

import numpy as np
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import Image

SIDES = ('left', 'right')
TOPICS = ('rectify', 'force', 'force_norm', 'force_resultant')


def message_type(topic):
    return WrenchStamped if topic == 'force_resultant' else Image


def checked_values(side, topic, msg):
    assert msg.header.frame_id == f'{side}_xense'
    if topic == 'force_resultant':
        f, t = msg.wrench.force, msg.wrench.torque
        values = [f.x, f.y, f.z, t.x, t.y, t.z]
        assert values[:3] != [1., 1., 1.], f'{side}: unexpected unit triple, check runtime SDK'
    else:
        color = topic == 'rectify'
        layout = (700, 400, 'bgr8', 1200) if color else (35, 20, '32FC3', 240)
        assert (msg.height, msg.width, msg.encoding, msg.step) == layout
        assert not msg.is_bigendian and len(msg.data) == msg.height * msg.step
        if color:
            return np.frombuffer(msg.data, 'u1')
        values = np.frombuffer(msg.data, '<f4')
    assert np.isfinite(values).all()
    return values
