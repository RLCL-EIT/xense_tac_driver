"""Check the isolated preview while visualize.launch.py is running."""
import math
import time
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_path
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init()
    node = rclpy.create_node('check_xense_preview')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    descriptions = []
    transforms = {}

    def receive(msg):
        for item in msg.transforms:
            transforms[item.child_frame_id] = item

    node.create_subscription(TFMessage, '/xense_preview/tf_static', receive, qos)
    node.create_subscription(String, '/xense_preview/robot_description', descriptions.append, qos)
    images = [f'/xense/{side}/rectify' for side in ('left', 'right')]
    deadline = time.monotonic() + 18
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if descriptions and len(transforms) >= 4 and all(node.count_subscribers(t) for t in images):
            break
    assert descriptions, 'missing preview description'
    model = ElementTree.fromstring(descriptions[-1].data)
    for side, topic in zip(('left', 'right'), images):
        name = side + '_xense'
        body = transforms[name]
        contact = transforms[name + '_contact']
        assert body.header.frame_id == 'xense_preview'
        assert contact.header.frame_id == name
        xyz = contact.transform.translation
        assert math.dist((xyz.x, xyz.y, xyz.z), (0.028776926, 0.022014702, 0)) < 1e-8
        mesh = model.find(f"link[@name='{name}']/visual/geometry/mesh")
        assert mesh.get('filename') == 'package://xense_tac_driver/meshes/xense_g1_ws.stl'
        assert (get_package_share_path('xense_tac_driver') / 'meshes/xense_g1_ws.stl').is_file()
        assert node.count_subscribers(topic) > 0, topic
        print(name, 'model, contact TF and image subscription OK')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
