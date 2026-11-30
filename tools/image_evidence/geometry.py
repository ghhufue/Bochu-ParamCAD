"""Camera coordinates and STEP-tessellation reference labels."""

from __future__ import annotations

import numpy as np


def pixel_rays(K: np.ndarray, shape: tuple[int, int]) -> np.ndarray:
    h, w = shape
    y, x = np.mgrid[:h, :w]
    return np.stack(((x+.5-K[0, 2])/K[0, 0], (y+.5-K[1, 2])/K[1, 1], np.ones((h, w))), axis=-1)


def unit(vectors):
    lengths = np.linalg.norm(vectors, axis=-1, keepdims=True)
    return np.divide(vectors, lengths, out=np.zeros_like(vectors), where=lengths > 1e-10)


def quaternion_rotation(q) -> np.ndarray:
    w, x, y, z = unit(np.asarray(q, dtype=np.float64))
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


def reference(vertices, triangles, vertex_normals, K, pose, shape):
    """Z-buffer the unchanged surface tessellation independently of detector inputs."""
    local = (vertices - pose[:3, 3]) @ pose[:3, :3]
    pixels = (local @ K.T)[:, :2] / local[:, 2, None]
    vertex_normals = vertex_normals @ pose[:3, :3]
    depth = np.full(shape, np.inf)
    hits = np.full(shape, -1, dtype=np.int32)
    normals = np.zeros((*shape, 3), dtype=np.float32)
    h, w = shape
    for index, face in enumerate(triangles):
        z = local[face, 2]
        if np.min(z) <= 0:
            raise ValueError("Reference camera intersects the STEP tessellation")
        a, b, c = pixels[face]
        left, top = np.maximum(np.floor(pixels[face].min(axis=0)).astype(int), (0, 0))
        right, bottom = np.minimum(np.ceil(pixels[face].max(axis=0)).astype(int), (w-1, h-1))
        if right < left or bottom < top:
            continue
        ab, ac = b-a, c-a
        determinant = ab[0]*ac[1] - ab[1]*ac[0]
        if abs(determinant) < 1e-10:
            continue
        y, x = np.ogrid[top:bottom+1, left:right+1]
        dx, dy = x+.5-a[0], y+.5-a[1]
        s = (dx*ac[1] - dy*ac[0])/determinant
        t = (dy*ab[0] - dx*ab[1])/determinant
        first = 1-s-t
        inverse_z = first/z[0] + s/z[1] + t/z[2]
        region = np.s_[top:bottom+1, left:right+1]
        target = depth[region]
        keep = (first >= -1e-7) & (s >= -1e-7) & (t >= -1e-7) & (inverse_z > 1/target)
        if not keep.any():
            continue
        target[keep] = 1/inverse_z[keep]
        hits[region][keep] = index
        n = vertex_normals[face]/z[:, None]
        normals[region][keep] = unit(first[keep, None]*n[0] + s[keep, None]*n[1] + t[keep, None]*n[2])
    depth[~np.isfinite(depth)] = np.nan
    toward = (normals*pixel_rays(K, shape)).sum(axis=-1) <= 0
    normals[~toward] *= -1
    return depth.astype(np.float32), hits, normals


def reference_edges(depth, normals, K):
    foreground = np.isfinite(depth)
    silhouette = np.zeros_like(foreground)
    internal = np.zeros_like(foreground)
    rays = pixel_rays(K, depth.shape)
    xyz = rays*depth[..., None]
    for a, b in [(np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1, :], np.s_[1:, :])]:
        silhouette[a] |= foreground[a] & ~foreground[b]
        silhouette[b] |= foreground[b] & ~foreground[a]
        dot = (normals[a]*normals[b]).sum(axis=-1)
        delta = xyz[a]-xyz[b]
        gap = np.minimum(abs((delta*normals[a]).sum(axis=-1)), abs((delta*normals[b]).sum(axis=-1)))
        step = depth[a]/min(K[0, 0], K[1, 1])
        sharp = foreground[a] & foreground[b] & ((dot < np.cos(np.deg2rad(23))) | (gap > 2.5*step))
        internal[a] |= sharp
    # Evaluate the two kinds independently near junctions.
    return silhouette, internal


def planar_regions(vertices, triangles, hits):
    """Group triangles within a tessellated face by their shared vertices."""
    parent = list(range(len(triangles)))

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    owners = {}
    for index, triangle in enumerate(triangles):
        for vertex in triangle:
            previous = owners.setdefault(int(vertex), index)
            parent[root(index)] = root(previous)
    group = np.array([root(i) for i in range(len(triangles))])
    labels = np.where(hits >= 0, group[np.maximum(hits, 0)], -1)
    masks = []
    for face in np.unique(labels[labels >= 0]):
        region = labels == face
        if region.sum() < 160:
            continue
        points = vertices[np.unique(triangles[group == face])]
        centered = points-points.mean(axis=0)
        _, _, basis = np.linalg.svd(centered, full_matrices=False)
        if np.max(np.abs(centered @ basis[-1])) <= .04:
            masks.append(region)
    return np.asarray(masks, dtype=bool).reshape(-1, *hits.shape)
