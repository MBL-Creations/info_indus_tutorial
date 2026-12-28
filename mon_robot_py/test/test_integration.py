"""Test d'intégration (launch_testing) : /target -> five_bar_ik -> consigne moteurs."""
import time
import unittest

from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Float64MultiArray


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='mon_robot_py', executable='five_bar_ik'),
        launch_testing.actions.ReadyToTest(),
    ])


class TestChaineIk(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_target_donne_une_consigne(self):
        noeud = rclpy.create_node('testeur_integration')
        recus = []
        noeud.create_subscription(Float64MultiArray, '/forward_position_controller/commands',
                                  recus.append, 10)
        pub = noeud.create_publisher(Point, 'target', 10)
        try:
            fin = time.time() + 10.0
            while time.time() < fin and not recus:
                pub.publish(Point(x=30.83, y=201.17, z=0.0))
                rclpy.spin_once(noeud, timeout_sec=0.1)
            self.assertTrue(recus, 'five_bar_ik n\u2019a rien publié')
            self.assertAlmostEqual(recus[-1].data[0], 1.5708, places=3)
            self.assertAlmostEqual(recus[-1].data[1], 1.1505, places=3)
        finally:
            noeud.destroy_node()
