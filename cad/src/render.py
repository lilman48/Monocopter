"""Offscreen renders of the assembly (PyVista / VTK)."""

from __future__ import annotations

import numpy as np
import pyvista as pv

from assembly import Item


def to_mesh(item: Item, tol: float = 0.15) -> pv.PolyData:
    verts, tris = item.shape.val().tessellate(tol, 0.2)
    pts = np.array([(v.x, v.y, v.z) for v in verts])
    faces = np.hstack([[3, *t] for t in tris])
    return pv.PolyData(pts, faces).compute_normals(split_vertices=True, feature_angle=35)


EXPLODE = {  # group -> z offset (mm) for the exploded view
    "legs": -70, "vanes": -45, "duct": 0, "hub": 0, "pylons": 70,
    "bowl": 110, "core": 175, "shell": 245, "dome": 330,
}


def render(meshes, path, view="iso", explode=False, clip=False, size=(1600, 1800),
           zoom=1.0, bg="white", cam=None):
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background(bg)
    p.enable_anti_aliasing("ssaa")
    for item, mesh in meshes:
        m = mesh.copy()
        if explode:
            m.translate((0, 0, EXPLODE.get(item.group, 0)), inplace=True)
        if clip:
            m = m.clip(normal=(0, 1, 0), origin=(0, 0.01, 0), invert=False)
            if m.n_points == 0:
                continue
        p.add_mesh(m, color=item.color, smooth_shading=True, specular=0.35,
                   specular_power=20, ambient=0.18, diffuse=0.85)
    p.enable_lightkit()
    if cam:
        p.camera_position = cam
    elif view == "iso":
        p.view_vector((1.0, -1.25, 0.55), viewup=(0, 0, 1))
    elif view == "front":
        p.view_vector((0, -1, 0.0), viewup=(0, 0, 1))
    elif view == "bottom":
        p.view_vector((0.6, -0.7, -0.9), viewup=(0, 0, 1))
    elif view == "top":
        p.view_vector((0, 0, 1), viewup=(0, 1, 0))
    p.reset_camera()
    p.camera.zoom(zoom)
    p.screenshot(str(path))
    p.close()


def turntable(meshes, path, frames=36, size=(560, 680), zoom=1.3):
    """Spinning GIF of the assembly."""
    import imageio.v2 as imageio

    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background("white")
    p.enable_anti_aliasing("ssaa")
    for item, mesh in meshes:
        p.add_mesh(mesh, color=item.color, smooth_shading=True, specular=0.35,
                   specular_power=20, ambient=0.18, diffuse=0.85)
    p.enable_lightkit()
    p.view_vector((1.0, -1.25, 0.5), viewup=(0, 0, 1))
    p.reset_camera()
    p.camera.zoom(zoom)
    p.show(auto_close=False)
    imgs = []
    for _ in range(frames):
        imgs.append(p.screenshot(return_img=True))
        p.camera.Azimuth(360 / frames)
        p.render()
    p.close()
    imageio.mimsave(str(path), imgs, duration=0.08, loop=0)
