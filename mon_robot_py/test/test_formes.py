import math

from mon_robot_py.dessins_images import DESSINS
from mon_robot_py.formes import echantillonner, forme, FORMES
import pytest


@pytest.mark.parametrize('nom', [n for n in FORMES if n != 'spirale' and n not in DESSINS])
def test_forme_fermee(nom):
    pts = forme(nom, -30.0, 155.0, 60.0)
    assert pts[0] == pytest.approx(pts[-1], abs=1e-9)


@pytest.mark.parametrize('nom', FORMES)
def test_forme_dans_son_cadre(nom):
    # Aucun point ne sort du carré de côté `taille` centré sur (cu, cv)
    for u, v in forme(nom, -30.0, 155.0, 60.0):
        assert abs(u + 30.0) <= 30.0 + 1e-9
        assert abs(v - 155.0) <= 30.0 + 1e-9


def test_echantillonner_pas_max_et_extremites():
    pts = echantillonner([(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)], 0.4)
    assert pts[0] == (0.0, 0.0)
    assert pts[-1] == pytest.approx((10.0, 5.0))
    for (u0, v0), (u1, v1) in zip(pts, pts[1:]):
        assert math.hypot(u1 - u0, v1 - v0) <= 0.4 + 1e-9


def test_forme_inconnue():
    with pytest.raises(ValueError):
        forme('hexagone', 0.0, 150.0, 40.0)
