"""Tests des nœuds ROS : chaque nœud est lancé dans le processus du test."""
import math
import time

from geometry_msgs.msg import Point
from mon_robot_py.dessin import Dessin
from mon_robot_py.doubler import Doubler
from mon_robot_py.five_bar import forward, inverse
from mon_robot_py.five_bar_ik import FiveBarIk
from mon_robot_py.five_bar_node import FiveBarNode
from mon_robot_py.five_bar_passive import FiveBarPassive
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

POSE_CAO = inverse(30.83, 201.17)


@pytest.fixture
def ros():
    """Contexte ROS isolé + nœud « testeur » qui publie et écoute."""
    deja_lance = rclpy.ok()
    if not deja_lance:
        rclpy.init()
    testeur = rclpy.create_node('testeur')
    executor = SingleThreadedExecutor()
    executor.add_node(testeur)
    yield executor, testeur
    for noeud in executor.get_nodes():
        executor.remove_node(noeud)
        noeud.destroy_node()
    executor.shutdown()
    if not deja_lance:
        rclpy.shutdown()


def attendre(executor, condition, publier=None, timeout=5.0):
    """Fait tourner les nœuds jusqu'à ce que condition() soit vraie."""
    fin = time.time() + timeout
    while time.time() < fin:
        if publier:
            publier()
        executor.spin_once(timeout_sec=0.05)
        if condition():
            return True
    return False


def ecouter(testeur, type_msg, topic):
    recus = []
    testeur.create_subscription(type_msg, topic, recus.append, 10)
    return recus


def js(noms, positions):
    msg = JointState()
    msg.name = list(noms)
    msg.position = [float(p) for p in positions]
    return msg


def test_doubler_applique_le_gain(ros):
    executor, testeur = ros
    noeud = Doubler()
    noeud.set_parameters([Parameter('gain', value=3.0)])
    noeud.gain = 3.0  # le gain est lu au démarrage
    executor.add_node(noeud)
    sorties = ecouter(testeur, Float64, 'sortie')
    pub = testeur.create_publisher(Float64, 'entree', 10)
    assert attendre(executor, lambda: sorties, lambda: pub.publish(Float64(data=1.5)))
    assert sorties[-1].data == pytest.approx(4.5)


def test_ik_publie_la_consigne_moteurs(ros):
    executor, testeur = ros
    executor.add_node(FiveBarIk())
    cmds = ecouter(testeur, Float64MultiArray, '/forward_position_controller/commands')
    pub = testeur.create_publisher(Point, 'target', 10)
    assert attendre(executor, lambda: cmds,
                    lambda: pub.publish(Point(x=30.83, y=201.17, z=0.0)))
    assert list(cmds[-1].data) == pytest.approx(list(POSE_CAO), abs=1e-6)


def test_ik_refuse_une_cible_inatteignable(ros):
    executor, testeur = ros
    executor.add_node(FiveBarIk())
    cmds = ecouter(testeur, Float64MultiArray, '/forward_position_controller/commands')
    pub = testeur.create_publisher(Point, 'target', 10)
    attendre(executor, lambda: False, lambda: pub.publish(Point(x=0.0, y=500.0, z=0.0)),
             timeout=1.0)
    assert cmds == []


def test_passive_calcule_les_coudes(ros):
    executor, testeur = ros
    executor.add_node(FiveBarPassive())
    recus = ecouter(testeur, JointState, 'joint_states')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    assert attendre(executor, lambda: [m for m in recus if 'elbow_left' in m.name],
                    lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO)))
    coudes = [m for m in recus if 'elbow_left' in m.name][-1]
    # Valeurs de la CAO : coude gauche -39,5°, coude droit 52,7°
    assert math.degrees(coudes.position[0]) == pytest.approx(-39.49, abs=0.1)
    assert math.degrees(coudes.position[1]) == pytest.approx(52.70, abs=0.1)


def test_five_bar_node_publie_les_4_joints(ros):
    executor, testeur = ros
    executor.add_node(FiveBarNode())
    recus = ecouter(testeur, JointState, 'joint_states')
    assert attendre(executor, lambda: recus)
    assert recus[-1].name == ['motor_left', 'elbow_left', 'motor_right', 'elbow_right']
    q1, q2 = recus[-1].position[0], recus[-1].position[2]
    assert forward(q1, q2) == pytest.approx((30.83, 201.17), abs=0.01)


def test_dessin_envoie_des_cibles(ros):
    executor, testeur = ros
    executor.add_node(Dessin())
    cibles = ecouter(testeur, Point, 'target')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    assert attendre(executor, lambda: len(cibles) > 5,
                    lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO)))
    # Les cibles de l'outil restent atteignables
    for c in cibles:
        inverse(c.x, c.y)


def test_dessin_refuse_une_forme_trop_grande(ros):
    executor, testeur = ros
    noeud = Dessin()
    noeud.set_parameters([Parameter('taille', value=200.0)])
    executor.add_node(noeud)
    cibles = ecouter(testeur, Point, 'target')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    attendre(executor, lambda: False,
             lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO)), timeout=1.0)
    assert cibles == []


def test_dessin_change_de_forme_sans_relancer(ros):
    executor, testeur = ros
    noeud = Dessin()
    executor.add_node(noeud)
    cibles = ecouter(testeur, Point, 'target')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    publier = lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO))  # noqa: E731
    assert attendre(executor, lambda: len(cibles) > 5, publier)
    noeud.set_parameters([Parameter('forme', value='cercle')])
    assert noeud.cibles is None   # trajet de l'étoile abandonné
    cibles.clear()
    assert attendre(executor, lambda: len(cibles) > 5, publier)
    assert noeud.get_parameter('forme').value == 'cercle'


def test_dessin_cherche_une_autre_place(ros):
    # Centre trop à droite : la forme est déplacée au plus près, puis dessinée.
    executor, testeur = ros
    noeud = Dessin()
    noeud.set_parameters([Parameter('centre_u', value=60.0)])
    executor.add_node(noeud)
    cibles = ecouter(testeur, Point, 'target')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    assert attendre(executor, lambda: len(cibles) > 5,
                    lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO)))
    centre_u = sum(u for u, v in noeud.prevu) / len(noeud.prevu)
    assert centre_u < 60.0


def test_dessin_sans_recherche_refuse(ros):
    executor, testeur = ros
    noeud = Dessin()
    noeud.set_parameters([Parameter('centre_u', value=60.0),
                          Parameter('chercher_place', value=False)])
    executor.add_node(noeud)
    cibles = ecouter(testeur, Point, 'target')
    pub = testeur.create_publisher(JointState, 'joint_states', 10)
    attendre(executor, lambda: False,
             lambda: pub.publish(js(['motor_left', 'motor_right'], POSE_CAO)), timeout=1.0)
    assert cibles == []
