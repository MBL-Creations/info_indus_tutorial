"""Le YAML de dimensions est bien la seule source : URDF et code disent la même chose."""
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from mon_robot_py.five_bar import FiveBarParams
from mon_robot_py.parametres import fichier_par_defaut
import pytest
import xacro


def urdf(control):
    chemin = os.path.join(get_package_share_directory('mon_robot_py'),
                          'urdf', 'five_bar.urdf.xacro')
    xml = xacro.process_file(chemin, mappings={'control': control}).toxml()
    return ET.fromstring(xml)


def origine_mm(robot, joint):
    j = robot.find(f"joint[@name='{joint}']")
    x, y, _ = (float(v) * 1000.0 for v in j.find('origin').get('xyz').split())
    return x, y


def test_urdf_lit_le_yaml():
    p = FiveBarParams.from_yaml(fichier_par_defaut())
    robot = urdf('true')
    assert origine_mm(robot, 'motor_left') == pytest.approx(p.m1)
    assert origine_mm(robot, 'motor_right') == pytest.approx(p.m2)
    assert origine_mm(robot, 'elbow_left') == pytest.approx((p.l1_left, 0.0))
    assert origine_mm(robot, 'elbow_right') == pytest.approx((p.l1_right, 0.0))


def test_valeurs_par_defaut_du_code_egales_au_yaml():
    # Les valeurs par défaut de FiveBarParams servent aux tests sans ROS :
    # elles doivent rester identiques au YAML.
    assert FiveBarParams.from_yaml(fichier_par_defaut()) == FiveBarParams()


def test_argument_control():
    assert urdf('true').find('ros2_control') is not None
    assert urdf('false').find('ros2_control') is None
