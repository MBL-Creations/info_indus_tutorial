import math

from mon_robot_py.five_bar import (distal_angle, forward, inverse, pen_forward,
                                   pen_inverse, tool_from_pen)
from mon_robot_py.formes import echantillonner, forme, FORMES
import pytest


def test_stylo_dans_la_pose_cao():
    # Trou du stylo relevé dans le CAO quand q1 = 90°, q2 = 65.92°
    u, v = pen_forward(math.radians(90.0), math.radians(65.9204))
    assert u == pytest.approx(4.53, abs=0.05)
    assert v == pytest.approx(202.15, abs=0.05)


@pytest.mark.parametrize('pt', [(4.53, 202.15), (-30.0, 155.0), (0.0, 170.0)])
def test_stylo_mgd_mgi_aller_retour(pt):
    q1, q2 = pen_inverse(*pt)
    assert pen_forward(q1, q2) == pytest.approx(pt, abs=1e-6)
    assert forward(q1, q2) == pytest.approx(tool_from_pen(*pt), abs=1e-6)


@pytest.mark.parametrize('nom', FORMES)
def test_formes_dessinables(nom):
    prec = None
    for u, v in echantillonner(forme(nom, -30.0, 155.0, 60.0), 0.5):
        q = pen_inverse(u, v)
        assert distal_angle(*q) > math.radians(30)
        if prec:
            assert max(abs(q[0] - prec[0]), abs(q[1] - prec[1])) < 0.05
        prec = q


def test_stylo_inatteignable():
    with pytest.raises(ValueError):
        pen_inverse(0.0, 400.0)


def test_forme_inconnue():
    with pytest.raises(ValueError):
        forme('triangle', 0.0, 150.0, 50.0)


def test_mgi_outil_inchange():
    assert inverse(30.83, 201.17) == pytest.approx((math.pi / 2, 1.1505), abs=1e-3)
