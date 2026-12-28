"""
Modèle géométrique du pantographe (5 barres plan). Bibliothèque pure, sans ROS.

Repère plan (mm) : origine au milieu des deux axes moteurs,
u vers la droite, v vers l'avant (côté outil). Angles en radians,
mesurés depuis l'axe +u, sens trigonométrique (anti-horaire).
L'outil est l'axe de la liaison commune des deux bras passifs.
Le stylo est dans le trou percé dans le bras passif gauche, à côté de l'outil.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FiveBarParams:
    m1: tuple = (-69.0, 0.0)   # axe moteur gauche
    m2: tuple = (69.0, 0.0)    # axe moteur droit
    l1_left: float = 80.0      # bras moteur gauche
    l2_left: float = 157.0     # bras passif gauche
    l1_right: float = 79.0     # bras moteur droit
    l2_right: float = 147.0    # bras passif droit
    # Trou du stylo, dans le repère du bras passif gauche
    # (origine au coude gauche, axe x vers l'outil), relevé dans le CAO
    pen_a: float = 141.03
    pen_b: float = 20.92

    @staticmethod
    def from_yaml(path):
        import yaml
        with open(path) as f:
            d = yaml.safe_load(f)['five_bar']
        defaut = FiveBarParams()
        return FiveBarParams(tuple(d['m1']), tuple(d['m2']), d['l1_left'],
                             d['l2_left'], d['l1_right'], d['l2_right'],
                             d.get('pen_a', defaut.pen_a), d.get('pen_b', defaut.pen_b))


def _circle_intersections(c1, r1, c2, r2):
    """Les deux points d'intersection de deux cercles (ValueError si aucun)."""
    dx, dy = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dy)
    if d < 1e-9:
        raise ValueError('cercles concentriques')
    a = (r1 ** 2 - r2 ** 2 + d ** 2) / (2 * d)
    h2 = r1 ** 2 - a ** 2
    if h2 < 0:
        raise ValueError('point inatteignable')
    h = math.sqrt(h2)
    bx, by = c1[0] + a * dx / d, c1[1] + a * dy / d
    return ((bx - h * dy / d, by + h * dx / d),
            (bx + h * dy / d, by - h * dx / d))


def forward(q1, q2, p=FiveBarParams()):
    """
    MGD : angles moteurs (q1, q2) -> position de l'outil (u, v).

    Parmi les deux solutions, on garde celle la plus en avant (v max).
    """
    a = (p.m1[0] + p.l1_left * math.cos(q1), p.m1[1] + p.l1_left * math.sin(q1))
    b = (p.m2[0] + p.l1_right * math.cos(q2), p.m2[1] + p.l1_right * math.sin(q2))
    s1, s2 = _circle_intersections(a, p.l2_left, b, p.l2_right)
    return max(s1, s2, key=lambda s: s[1])


def _elbow(m, tool, l1, l2, sign):
    """
    Coude : intersection cercle(m, l1) / cercle(tool, l2).

    sign = signe de (coude-m) x (tool-coude) : -1 pour le côté gauche,
    +1 pour le côté droit (coudes vers l'extérieur, comme dans le CAO).
    """
    for e in _circle_intersections(m, l1, tool, l2):
        cross = (e[0] - m[0]) * (tool[1] - e[1]) - (e[1] - m[1]) * (tool[0] - e[0])
        if cross * sign > 0:
            return e
    raise ValueError('configuration introuvable')


def inverse(u, v, p=FiveBarParams()):
    """
    MGI : position de l'outil (u, v) -> angles moteurs (q1, q2).

    Configuration retenue : coudes vers l'extérieur. ValueError si inatteignable.
    """
    tool = (u, v)
    a = _elbow(p.m1, tool, p.l1_left, p.l2_left, -1)
    b = _elbow(p.m2, tool, p.l1_right, p.l2_right, +1)
    return (_angle_moteur(a[1] - p.m1[1], a[0] - p.m1[0]),
            _angle_moteur(b[1] - p.m2[1], b[0] - p.m2[0]))


def _angle_moteur(dy, dx):
    # Angle dans [-pi/2, 3pi/2[ : les bras travaillent vers le haut, donc
    # l'angle reste continu quand un bras passe à l'horizontale côté gauche
    # (sinon atan2 saute de +pi à -pi et le moteur ferait un tour complet).
    q = math.atan2(dy, dx)
    return q + 2 * math.pi if q < -math.pi / 2 else q


def _left_elbow(q1, p):
    return (p.m1[0] + p.l1_left * math.cos(q1), p.m1[1] + p.l1_left * math.sin(q1))


def pen_forward(q1, q2, p=FiveBarParams()):
    """MGD du stylo : angles moteurs (q1, q2) -> position du stylo (u, v)."""
    tool = forward(q1, q2, p)
    a = _left_elbow(q1, p)
    psi = math.atan2(tool[1] - a[1], tool[0] - a[0])
    c, s = math.cos(psi), math.sin(psi)
    return (a[0] + c * p.pen_a - s * p.pen_b, a[1] + s * p.pen_a + c * p.pen_b)


def tool_from_pen(u, v, p=FiveBarParams()):
    """
    Position de l'outil (u, v) qui met le stylo au point demandé.

    Le stylo est fixé au bras passif gauche : on résout d'abord le bras gauche
    avec le stylo comme extrémité, puis on en déduit l'axe de l'outil.
    """
    d = math.hypot(p.pen_a, p.pen_b)
    a = _elbow(p.m1, (u, v), p.l1_left, d, -1)
    psi = math.atan2(v - a[1], u - a[0]) - math.atan2(p.pen_b, p.pen_a)
    return (a[0] + p.l2_left * math.cos(psi), a[1] + p.l2_left * math.sin(psi))


def pen_inverse(u, v, p=FiveBarParams()):
    """MGI du stylo : position du stylo (u, v) -> angles moteurs (q1, q2)."""
    return inverse(*tool_from_pen(u, v, p), p)


def distal_angle(q1, q2, p=FiveBarParams()):
    """
    Angle (rad, entre 0 et pi/2) entre les deux bras passifs.

    Proche de 0 : bras alignés, singularité à éviter.
    """
    tool = forward(q1, q2, p)
    a = _left_elbow(q1, p)
    b = (p.m2[0] + p.l1_right * math.cos(q2), p.m2[1] + p.l1_right * math.sin(q2))
    ang = abs(math.atan2(tool[1] - a[1], tool[0] - a[0])
              - math.atan2(tool[1] - b[1], tool[0] - b[0])) % math.pi
    return min(ang, math.pi - ang)
