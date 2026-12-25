"""Tests of the teaser's wall and pocket rebuild (tool/plane/teaser_walls.py) without a run: the face rule's crossing test, the
labelling of a synthetic band with a closed box of walls (a pocket) and an open one, the cell keys, the coupled triangles
(the body's air_triangles), a wall's triangle and the face rule's winner among them. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_teaser_walls.py
"""
from __future__ import annotations

import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import teaser_walls as tw  # noqa: E402


def test_crossing_of_a_segment_through_a_triangle():
    X = np.array([[0.0, 0.0, 0.5], [1.0, 0.0, 0.5], [0.0, 1.0, 0.5]])
    F = np.array([[0, 1, 2]])
    P = np.array([[0.2, 0.2, 0.0], [0.9, 0.9, 0.0], [0.2, 0.2, 0.6]])
    Q = np.array([[0.2, 0.2, 1.0], [0.9, 0.9, 1.0], [0.2, 0.2, 1.0]])
    ok, t = tw.crossings(X, F, P, Q, np.zeros(3, int))
    assert ok.tolist() == [True, False, False]        # through it; beside it (outside the edge x + y = 1); above its plane
    assert t[0] == 0.5


def band_with_a_box(n=8, lo=2, hi=4, close_one_face=True):
    """The cells of an n^3 block of one level, all INTERIOR, with the faces of the box [lo, hi]^3 of cells walled; with
    close_one_face False one of its faces is left open."""
    I = np.stack(np.meshgrid(*[np.arange(n)] * 3, indexing="ij"), -1).reshape(-1, 3)
    typ = np.full(len(I), tw.INTERIOR, np.uint8)
    inside = ((I >= lo) & (I <= hi)).all(1)
    for a in range(3):
        # a cell's lower face along a is a wall where it separates the box from the outside: the box's lower boundary
        # (the cell at lo inside) and its upper boundary (the cell at hi + 1, outside, owns the face)
        other = [b for b in range(3) if b != a]
        within = ((I[:, other] >= lo) & (I[:, other] <= hi)).all(1)
        typ[within & (I[:, a] == lo)] |= tw.WALL_BIT[a]
        typ[within & (I[:, a] == hi + 1)] |= tw.WALL_BIT[a]
    if not close_one_face:
        within = ((I[:, [1, 2]] >= lo) & (I[:, [1, 2]] <= hi)).all(1)
        typ[within & (I[:, 0] == lo)] &= np.uint8(~tw.WALL_BIT[0] & 0xFF)
    return I, typ, inside


def test_a_closed_box_is_a_pocket():
    I, typ, inside = band_with_a_box()
    lab, comp_open = tw.label(I, typ)
    pockets = [c for c in np.unique(lab[lab >= 0]) if not comp_open[c]]
    assert len(pockets) == 1
    assert set(np.flatnonzero(lab == pockets[0])) == set(np.flatnonzero(inside))     # its 27 cells
    assert comp_open[lab[~inside]].all()                                              # the rest reaches the block's edge


def test_an_open_box_is_no_pocket():
    I, typ, _ = band_with_a_box(close_one_face=False)
    lab, comp_open = tw.label(I, typ)
    assert comp_open[lab[lab >= 0]].all() and len(np.unique(lab[lab >= 0])) == 1


def test_a_neumann_cell_is_no_component():
    I, typ, inside = band_with_a_box()
    typ[0] = tw.NEUMANN
    lab, comp_open = tw.label(I, typ)
    assert lab[0] == -1
    assert sum(1 for c in np.unique(lab[lab >= 0]) if not comp_open[c]) == 1


def test_cell_keys_are_unique():
    I = np.stack(np.meshgrid(np.arange(300, 310), np.arange(240, 250), np.arange(260, 270), indexing="ij"), -1).reshape(-1, 3)
    assert len(np.unique(tw.key3(I))) == len(I)


def test_coupled_triangles_from_the_scene_key():
    cfg = {"bodies": [{"air_triangles": [[5, 2], [0, 3]]}]}
    assert tw.coupled_triangles(cfg, 8).tolist() == [True, True, True, False, False, True, True, False]
    assert tw.coupled_triangles({"bodies": [{}]}, 4).tolist() == [True] * 4          # no key: every triangle
    with pytest.raises(ValueError):
        tw.coupled_triangles({"bodies": [{"air_triangles": [[6, 3]]}]}, 8)           # past the last triangle


def two_layers():
    """Two horizontal triangles over six cell columns at dx 1 (the cells' keys need indices >= 0): triangle 0 at z = 1.05,
    0.05 from the centre of the faces at z = 1 (between the cell centres z = 0.5 and 1.5), triangle 1 at z = 1.3."""
    tri = np.array([[1.0, 1.0, 0.0], [5.0, 1.0, 0.0], [1.0, 5.0, 0.0]])
    return np.concatenate([tri + [0.0, 0.0, 1.05], tri + [0.0, 0.0, 1.3]]), np.array([[0, 1, 2], [3, 4, 5]])


def test_a_wall_goes_to_a_coupled_triangle():
    """Two layers cross one face: among every triangle the nearer one wins it; with the nearer one out of the air's sheet
    (an uncoupled flap over a wing, S4 Task 7) the wall is the other layer's, as the solver builds it."""
    X, F = two_layers()
    owner, axis = np.array([[2, 2, 1]]), np.array([2])
    win, miss = tw.wall_triangles(X, F, owner, axis, 1.0)
    assert win.tolist() == [0] and miss == 0
    win, miss = tw.wall_triangles(X, F, owner, axis, 1.0, tris=[1])
    assert win.tolist() == [1] and miss == 0


def test_the_face_rule_takes_the_crossing_nearest_the_face_centre():
    X, F = two_layers()
    known = np.array([False, True])                     # triangle 1 held: a face it wins is a solid face
    own, ax, tri, tt = tw.all_crossings(X, F, 1.0)
    fr = tw.face_rule(own, ax, tri, tt, known)
    assert len(fr["keys"]) == 6 and len(own) == 12                             # six faces, each crossed by both
    assert (fr["axis"] == 2).all() and (fr["owner"][:, 2] == 1).all()          # the z faces at z = 1 only
    assert (fr["winner"] == 0).all() and not fr["solid"].any()                 # triangle 0 wins each: interface walls
    own, ax, tri, tt = tw.all_crossings(X, F, 1.0, tris=[1])
    fr1 = tw.face_rule(own, ax, tri, tt, known)
    assert np.array_equal(np.sort(fr1["keys"]), np.sort(fr["keys"]))
    assert (fr1["winner"] == 1).all() and fr1["solid"].all()                   # triangle 1 alone: solid faces
