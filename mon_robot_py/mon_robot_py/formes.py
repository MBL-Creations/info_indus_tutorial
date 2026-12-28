"""
Formes à dessiner. Bibliothèque pure, sans ROS.

Mêmes unités et même repère que five_bar.py : millimètres, (u, v),
origine au milieu des axes moteurs. Chaque forme est une liste de points.
"""
import math

from mon_robot_py.dessins_images import DESSINS

FORMES = ('cercle', 'carre', 'etoile', 'coeur', 'spirale') + tuple(DESSINS)


def forme(nom, cu, cv, taille, n=200):
    """Points (u, v) d'une forme de largeur `taille`, centrée en (cu, cv)."""
    t = [2 * math.pi * i / n for i in range(n + 1)]
    r = taille / 2
    if nom == 'cercle':
        return [(cu + r * math.cos(a), cv + r * math.sin(a)) for a in t]
    if nom == 'carre':
        return [(cu + x, cv + y) for x, y in
                [(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)]]
    if nom == 'etoile':
        pts = []
        for i in range(11):
            ri = r if i % 2 == 0 else 0.4 * r
            a = math.pi / 2 + i * math.pi / 5
            pts.append((cu + ri * math.cos(a), cv + ri * math.sin(a)))
        return pts
    if nom == 'coeur':
        k = taille / 34.0
        return [(cu + k * 16 * math.sin(a) ** 3,
                 cv + k * (13 * math.cos(a) - 5 * math.cos(2 * a)
                           - 2 * math.cos(3 * a) - math.cos(4 * a)))
                for a in t]
    if nom == 'spirale':
        tours = 3
        return [(cu + r * i / n * math.cos(2 * math.pi * tours * i / n),
                 cv + r * i / n * math.sin(2 * math.pi * tours * i / n))
                for i in range(n + 1)]
    if nom in DESSINS:
        return [(cu + taille * x, cv + taille * y) for x, y in DESSINS[nom]]
    raise ValueError(f'forme inconnue : {nom} (choix : {", ".join(FORMES)})')


def echantillonner(points, pas):
    """Redécoupe un trajet en segments de longueur <= pas (vitesse constante)."""
    sortie = [points[0]]
    for (u0, v0), (u1, v1) in zip(points, points[1:]):
        n = max(1, math.ceil(math.hypot(u1 - u0, v1 - v0) / pas))
        sortie += [(u0 + (u1 - u0) * i / n, v0 + (v1 - v0) * i / n)
                   for i in range(1, n + 1)]
    return sortie
