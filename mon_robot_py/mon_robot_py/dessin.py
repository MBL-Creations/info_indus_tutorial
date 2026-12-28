import math

from geometry_msgs.msg import Point
from mon_robot_py.five_bar import distal_angle, pen_forward, pen_inverse, tool_from_pen
from mon_robot_py.formes import echantillonner, forme
from mon_robot_py.parametres import charger_dimensions
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker


class Dessin(Node):
    """
    Fait dessiner une forme au stylo.

    Envoie, point par point, la cible de l'outil sur /target (u, v en mm) :
    five_bar_ik la transforme en consigne moteurs. Le trait réel, calculé
    à partir de /joint_states, est publié sur /dessin pour RViz.
    """

    def __init__(self):
        super().__init__('dessin')
        self.declare_parameter('forme', 'etoile')
        self.declare_parameter('centre_u', -30.0)     # mm (zone sûre : carré de 75 mm
        self.declare_parameter('centre_v', 155.0)     # mm  centré en (-30, 155))
        self.declare_parameter('taille', 60.0)        # mm
        self.declare_parameter('vitesse', 20.0)       # mm/s pendant le dessin
        self.declare_parameter('vitesse_approche', 10.0)  # mm/s jusqu'au départ
        self.declare_parameter('frequence', 50.0)     # Hz
        self.declare_parameter('boucle', False)
        self.declare_parameter('angle_min_deg', 30.0)  # entre les bras passifs
        self.declare_parameter('saut_max', 0.05)      # rad par pas, par moteur
        self.declare_parameter('chercher_place', True)  # autre centre si ça dépasse
        self.declare_parameter('z_trait', 0.004)      # m, 1 mm au-dessus du plateau (CAO)

        self.p = charger_dimensions(self)
        self.dt = 1.0 / self.get_parameter('frequence').value
        self.pub_target = self.create_publisher(Point, 'target', 10)
        self.pub_trait = self.create_publisher(Marker, 'dessin', 10)
        self.create_subscription(JointState, 'joint_states', self.on_js, 10)

        self.q = None           # angles moteurs mesurés
        self.recommencer()
        self.timer = self.create_timer(self.dt, self.step)
        # Nouvelle forme sans relancer : ros2 param set /dessin forme cercle
        self.add_on_set_parameters_callback(self.on_params)
        self.get_logger().info('En attente de motor_left / motor_right sur /joint_states...')

    def recommencer(self):
        self.cibles = None      # positions de l'outil à envoyer (mm)
        self.debut = 0          # index du premier point dessiné
        self.i = 0
        self.trait = []
        self.prevu = []

    def on_params(self, params):
        if any(p.name in ('forme', 'centre_u', 'centre_v', 'taille') for p in params):
            # Appliqué au prochain pas : le dessin repart de la position actuelle.
            self.recommencer()
            self.timer.reset()
            self.get_logger().info('Nouveaux paramètres : nouveau dessin.')
        return SetParametersResult(successful=True)

    def on_js(self, msg):
        if 'motor_left' not in msg.name or 'motor_right' not in msg.name:
            return  # messages des coudes (five_bar_passive)
        self.q = (msg.position[msg.name.index('motor_left')],
                  msg.position[msg.name.index('motor_right')])
        if self.cibles is not None and self.i > self.debut:
            try:
                self.trait.append(pen_forward(*self.q, self.p))
            except ValueError:
                return
            self.publier_trait()

    def preparer(self):
        # Tout le trajet est calculé et vérifié avant de bouger.
        g = self.get_parameter
        nom, taille = g('forme').value, g('taille').value
        cu, cv = g('centre_u').value, g('centre_v').value
        try:
            depart = pen_forward(*self.q, self.p)
            forme(nom, cu, cv, taille)
        except ValueError as e:
            return self.refus(str(e))
        trajet = self.trajet(nom, cu, cv, taille, depart)
        if isinstance(trajet, str) and g('chercher_place').value:
            place = self.chercher_place(nom, cu, cv, taille, depart)
            if place is None:
                return self.refus(f'{trajet}, et aucun autre endroit ne convient')
            self.get_logger().warn(
                f"'{nom}' ne tient pas en ({cu:.0f}, {cv:.0f}) mm ({trajet}) : "
                f'dessiné en ({place[0]:.0f}, {place[1]:.0f}) mm.')
            trajet = place[2]
        if isinstance(trajet, str):
            return self.refus(trajet)
        self.cibles, self.debut, self.prevu = trajet
        self.get_logger().info(
            f"'{nom}' vérifiée : {len(self.cibles)} points, "
            f'environ {len(self.cibles) * self.dt:.0f} s. Le dessin commence.')
        return True

    def trajet(self, nom, cu, cv, taille, depart):
        """(cibles outil, index du début du dessin, points prévus) ou la raison du refus."""
        g = self.get_parameter
        pts = forme(nom, cu, cv, taille)
        approche = echantillonner([depart, pts[0]], g('vitesse_approche').value * self.dt)
        dessin = echantillonner(pts, g('vitesse').value * self.dt)
        cibles, prec = [], None
        angle_min = math.radians(g('angle_min_deg').value)
        for u, v in approche + dessin:
            try:
                q = pen_inverse(u, v, self.p)
                tool = tool_from_pen(u, v, self.p)
            except ValueError:
                return f"stylo en ({u:.1f}, {v:.1f}) mm hors d'atteinte"
            if distal_angle(*q, self.p) < angle_min:
                return f'({u:.1f}, {v:.1f}) mm trop près d\u2019une singularité'
            if prec and max(abs(q[0] - prec[0]), abs(q[1] - prec[1])) > g('saut_max').value:
                return f'saut d\u2019angle trop grand vers ({u:.1f}, {v:.1f}) mm'
            cibles.append(tool)
            prec = q
        return cibles, len(approche), dessin

    def chercher_place(self, nom, cu, cv, taille, depart, pas=5.0, rayon=100.0):
        """Centre le plus proche de (cu, cv) où la forme passe : (u, v, trajet) ou None."""
        angle_min = math.radians(self.get_parameter('angle_min_deg').value)
        n = int(rayon / pas)
        centres = sorted(((cu + i * pas, cv + j * pas)
                          for i in range(-n, n + 1) for j in range(-n, n + 1)),
                         key=lambda c: math.hypot(c[0] - cu, c[1] - cv))
        for u0, v0 in centres:
            if not self.atteignable(forme(nom, u0, v0, taille), angle_min):
                continue  # tri rapide, avant la vérification complète
            trajet = self.trajet(nom, u0, v0, taille, depart)
            if not isinstance(trajet, str):
                return u0, v0, trajet
        return None

    def atteignable(self, points, angle_min):
        for u, v in echantillonner(points, 3.0):
            try:
                if distal_angle(*pen_inverse(u, v, self.p), self.p) < angle_min:
                    return False
            except ValueError:
                return False
        return True

    def refus(self, raison):
        self.get_logger().error(
            f'Dessin refusé, rien n\u2019est envoyé : {raison}. '
            'Réduis la taille ou rapproche le centre de (-30, 155) mm.')
        self.timer.cancel()
        return False

    def step(self):
        if self.q is None:
            return
        if self.cibles is None and not self.preparer():
            return
        if self.i >= len(self.cibles):
            if not self.get_parameter('boucle').value:
                self.get_logger().info('Dessin terminé.')
                self.timer.cancel()
                return
            self.i = self.debut
        u, v = self.cibles[self.i]
        self.pub_target.publish(Point(x=u, y=v, z=0.0))
        if self.i % 25 == 0:
            self.publier_prevu()   # republié : RViz peut s'abonner en retard
            if self.i > self.debut + 50 and len(self.trait) < 2:
                self.get_logger().warn(
                    'Aucun retour moteur : vérifier que joint_state_broadcaster est actif '
                    '(ros2 control list_controllers).', throttle_duration_sec=5.0)
        self.i += 1

    def publier_trait(self):
        u_v = self.trait[-5000:]
        self.pub_trait.publish(self.marker(0, u_v, 0.003, (1.0, 0.85, 0.0)))  # jaune : réel

    def publier_prevu(self):
        u_v = self.prevu
        self.pub_trait.publish(self.marker(1, u_v, 0.001, (0.2, 0.6, 1.0)))   # bleu : prévu

    def marker(self, ident, points, largeur, couleur):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'dessin', ident
        m.type, m.action = Marker.LINE_STRIP, Marker.ADD
        m.scale.x = largeur
        m.color.r, m.color.g, m.color.b = couleur
        m.color.a = 1.0
        m.pose.orientation.w = 1.0
        z = self.get_parameter('z_trait').value
        m.points = [Point(x=u / 1000.0, y=v / 1000.0, z=z) for u, v in points]
        return m


def main():
    rclpy.init()
    rclpy.spin(Dessin())
    rclpy.shutdown()
