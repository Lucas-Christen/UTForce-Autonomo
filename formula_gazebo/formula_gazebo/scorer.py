"""Pontuacao FS: cones derrubados/deslocados (DOO) e tempos de volta.

Assina /world/formula_track/dynamic_pose/info (gz.msgs.Pose_V -> tf2_msgs/TFMessage) — contem apenas modelos
NAO estaticos, por isso a pista precisa ser gerada com `gen_track --dynamic-cones`. Um cone conta como
derrubado quando se desloca mais de `knock_threshold` m da posicao inicial. Publica /racing/score (String JSON)
a cada 2 s e grava score.json ao encerrar.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


class Scorer(Node):
    def __init__(self):
        super().__init__('scorer')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('knock_threshold', 0.20)
        self.declare_parameter('penalty_per_cone_s', 2.0)
        self.declare_parameter('output_json', '')
        self.initial = {}
        self.knocked = set()
        self.create_subscription(TFMessage, '/world/formula_track/dynamic_pose/info', self.on_poses, 10)
        self.pub = self.create_publisher(String, '/racing/score', 1)
        self.create_timer(2.0, self.publish)

    def on_poses(self, msg: TFMessage):
        thr = self.get_parameter('knock_threshold').value
        for t in msg.transforms:
            name = t.child_frame_id
            if not name.startswith('cone_'):
                continue
            p = (t.transform.translation.x, t.transform.translation.y)
            if name not in self.initial:
                self.initial[name] = p
            elif name not in self.knocked and math.hypot(p[0] - self.initial[name][0], p[1] - self.initial[name][1]) > thr:
                self.knocked.add(name)
                self.get_logger().warn(f'🔶 cone derrubado/deslocado: {name} (total {len(self.knocked)})')

    def summary(self):
        return {'cones_tracked': len(self.initial), 'cones_knocked': len(self.knocked),
                'knocked': sorted(self.knocked),
                'penalty_s': len(self.knocked) * float(self.get_parameter('penalty_per_cone_s').value)}

    def publish(self):
        self.pub.publish(String(data=json.dumps(self.summary())))

    def save(self):
        out = self.get_parameter('output_json').value
        if out:
            with open(out, 'w') as f:
                json.dump(self.summary(), f, indent=2)


def main():
    rclpy.init()
    node = Scorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.save()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
