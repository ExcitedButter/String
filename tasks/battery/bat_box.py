"""Battery task v2 (bimanual): the battery BOX is a free body held by the LEFT hand. Geometry in the box frame (= the compartment frame of
bat_geom.py: x = channel axis, spring at small x, + post at large x, y across, z up; V-groove apex at Z_V, wall tops at RAIL_H).

  box     ONE stiff tet body (E 5e7, density DENS_BOX): the V-groove floor (faces 30 deg, as v1.2), the back wall behind the spring
          plate, the + contact post, the two flexible SNAP TABS (part of the same body: their stiffness is set by the tab wall thickness,
          TAB_T2 = 2.5 mm x (E_LIP0 / E_BOX)^(1/3) x lip_scale^(1/3), i.e. the v1.2 tab stiffness at lip_scale 1), and a vertical HANDLE
          under the battery region that the left hand grips (thumb on its -x face, index over middle on its +x face).
  plate   the spring contact, a free stiff tet plate as v1.2, tied by its 4 springs to the box's back wall (body-body springs, no preload).
  pedestal  a static support under the handle at the start (the box stands on it; the left hand grasps the handle and lifts the box off).
  cradle    static V-cradle the battery starts in (as round 2 v1), 80 mm beside the box on the -y side."""
import numpy as np
import bat_geom as G
from bat_geom import voxel_mesh, tet_volumes, mm
E_BOX, DENS_BOX = 5e7, 600.0
XH, WHX, WHY = 37.0 * mm, 18.0 * mm, 13.0 * mm               # handle centre x, half-widths (x: the squeeze direction of the left hand, y)
YH0, YH1 = -13.0 * mm, 18.0 * mm                            # v2b: handle y extent (widened toward +y: the left index/middle touch the +x face at y ~ +13.5 mm)
ZB = -9.0 * mm                                              # box bottom (floor under the V apex Z_V = -1.84 mm: 7.2 mm thick)
ZH0 = -62.0 * mm                                            # handle bottom
XB0 = G.X_P0 - G.PLATE_T - G.PLATE_TRAVEL - 4 * mm          # back face of the back wall (-22 mm)
XBW1 = G.X_P0 - G.PLATE_T - G.PLATE_TRAVEL                  # front face of the back wall (-18 mm)
XB1 = G.X_W + 5 * mm                                        # + end of the box (back of the post)
YO = G.W_IN + 6 * mm                                        # outer half-width (21.1 mm)
Z_BACK = G.C_Z + 14 * mm


def tab_t(lip_scale=1.0): return 2.5 * mm * (G.E_LIP0 / E_BOX) ** (1.0 / 3.0) * lip_scale ** (1.0 / 3.0)


def box_mesh(lip_scale=1.0):
    """Returns V, T (box frame, m), and dict(vtop=row of displaced vertices...)."""
    T2 = tab_t(lip_scale); t30 = np.tan(np.radians(G.V_ANG))
    xs = sorted(set(np.round(np.r_[np.linspace(XB0, XBW1, 3), np.arange(XBW1, G.TAB_X[0], 5 * mm), np.linspace(G.TAB_X[0], G.TAB_X[1], 9), np.arange(G.TAB_X[1], G.X_W, 4.5 * mm), [G.X_W, XB1],
                                    [XH - WHX, XH - WHX / 2, XH, XH + WHX / 2, XH + WHX]], 7)))
    xs = np.array([x for i, x in enumerate(xs) if i == 0 or x - xs[i - 1] > 0.6 * mm or x in (G.X_W, XH - WHX, XH + WHX, G.TAB_X[0], G.TAB_X[1], XBW1)])
    yw = [0.0, 4 * mm, G.POST_Y, 11.5 * mm, WHY, G.W_IN - G.LIP_IN, G.W_IN, G.W_IN + 0.5 * T2, G.W_IN + T2, YO]
    yw = sorted(set(np.round(yw, 7))); ys = np.array(sorted(set([-y for y in yw] + yw + [round(YH1, 7), round(0.5 * (WHY + YH1), 7)])))
    zlev = [ZH0, -51 * mm, -40 * mm, -29 * mm, -19 * mm, ZB, -5 * mm, 3.0 * mm, G.C_Z - 1 * mm, G.LIP_Z[0], G.POST_Z, G.LIP_Z[1], G.TAB_Z1, Z_BACK]
    zs = np.array(zlev); K_VT = 7                                   # index of the displaced level (the V surface; parametric value 3 mm)
    def fill(x, y, z):
        ay = abs(y)
        if z < ZB: return abs(x - XH) < WHX and YH0 < y < YH1
        if ay > YO or x < XB0 or x > XB1: return False
        if z < zs[K_VT]: return True                                 # floor (below the V surface)
        if XB0 < x < XBW1: return z < Z_BACK                         # back wall
        if G.X_W < x < XB1: return ay < G.POST_Y and z < G.POST_Z    # + post
        if G.TAB_X[0] < x < G.TAB_X[1]:
            if G.W_IN < ay < G.W_IN + T2: return z < G.TAB_Z1        # tab wall (stands on the wall top)
            if G.W_IN - G.LIP_IN < ay < G.W_IN: return G.LIP_Z[0] < z < G.TAB_Z1   # lip
        return False
    V, T, idx = voxel_mesh(xs, ys, zs, fill); V = V.copy()
    # displace the V-surface level: z = min(Z_V + |y| tan30, RAIL_H)
    I, J, Kk = np.nonzero(idx >= 0); vid = idx[I, J, Kk]; on = Kk == K_VT
    V[vid[on], 2] = np.minimum(G.Z_V + np.abs(V[vid[on], 1]) * t30, G.RAIL_H)
    # lip ramp: the lip's inner top edge recedes toward the wall (as bat_geom.tab_mesh)
    top_in = (np.abs(np.abs(V[:, 1]) - (G.W_IN - G.LIP_IN)) < 1e-9) & (np.abs(V[:, 2] - G.TAB_Z1) < 1e-9)
    V[top_in, 1] = np.sign(V[top_in, 1]) * (G.W_IN - 0.15 * mm)
    vol = tet_volumes(V, T); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    assert tet_volumes(V, T).min() > 0, "box mesh: non-positive tet"
    lipv = np.nonzero((np.abs(np.abs(V[:, 1]) - (G.W_IN - G.LIP_IN)) < 1e-9) & (V[:, 2] > G.LIP_Z[0] - 1e-9) & (V[:, 2] < G.LIP_Z[1] + 1e-9))[0]
    floor = np.nonzero((V[:, 2] < ZB + 1e-9) & (V[:, 2] > ZB - 1e-9) | ((V[:, 2] < -5 * mm + 1e-9) & (V[:, 2] > -5 * mm - 1e-9)))[0]
    return V, T, dict(lip=lipv, rigid=floor, tab_t=T2)


def pedestal():
    """Static support under the handle (box frame, at the box's START height: the box stands on it)."""
    return G.box((XH - WHX - 6 * mm, YH0 - 6 * mm, ZH0 - 12 * mm), (XH + WHX + 6 * mm, YH1 + 6 * mm, ZH0 - 0.4 * mm))


def handle_faces():
    """x of the handle's -x and +x faces, the grip heights (box frame, m)."""
    return XH - WHX, XH + WHX


if __name__ == "__main__":
    for ls in (0.7, 1.0, 1.3):
        V, T, d = box_mesh(ls)
        print("box lip_scale %.1f: %d verts %d tets, vol %.1f cm3, mass %.1f g (density %.0f), min tet %.4f mm3, tab wall %.2f mm, lip verts %d, bbox %s %s" % (
            ls, len(V), len(T), tet_volumes(V, T).sum() * 1e6, tet_volumes(V, T).sum() * DENS_BOX * 1e3, DENS_BOX, tet_volumes(V, T).min() * 1e9, d["tab_t"] * 1e3, len(d["lip"]), np.round(V.min(0) * 1e3, 1), np.round(V.max(0) * 1e3, 1)))
    # battery seated vs box surface: smallest distance of battery vertices to box vertices (coarse) and lip overlap
    Vb, Tb = G.battery_mesh(); Bs = G.battery_pose(Vb, G.X_P0 - G.SEAT_C, G.C_Z, 0.0); V, T, d = box_mesh()
    from scipy.spatial import cKDTree
    print("seated battery: nearest box vertex %.2f mm; V gap %.2f mm" % (1e3 * cKDTree(V).query(Bs)[0].min(), 1e3 * G.v_gap(Bs)))
    G.write_obj("/tmp/_box_check.obj", V, G.surface_tris(T)) if False else None
