"""Chargement des dimensions du robot depuis config/five_bar.yaml (côté ROS)."""
import os

from ament_index_python.packages import get_package_share_directory
from mon_robot_py.five_bar import FiveBarParams


def fichier_par_defaut():
    """Chemin du five_bar.yaml installé avec le paquet."""
    return os.path.join(get_package_share_directory('mon_robot_py'), 'config', 'five_bar.yaml')


def charger_dimensions(node):
    """
    Déclare le paramètre `fichier_dimensions` et charge les dimensions.

    Le même YAML est lu par l'URDF : une longueur changée l'est partout.
    """
    chemin = node.declare_parameter('fichier_dimensions', fichier_par_defaut()).value
    p = FiveBarParams.from_yaml(chemin)
    node.get_logger().info(f'Dimensions lues dans {chemin}')
    return p
