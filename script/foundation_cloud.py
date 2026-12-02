#!/usr/bin/python3
"""Export a Seeker sample as a metric RGB PLY, or open a saved cloud in VTK."""
import argparse
import json
from pathlib import Path

import numpy as np


def write_cloud(path, depth, bgr, intrinsics):
    if depth.ndim != 2 or bgr.shape != (*depth.shape, 3):
        raise ValueError("Depth and rectified left RGB image must have matching dimensions")
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0))
    z = depth[v, u]
    vertices = np.empty(z.size, dtype=[
        ('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
        ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    k = np.asarray(intrinsics)
    vertices['x'] = (u - k[0, 2]) * z / k[0, 0]
    vertices['y'] = (v - k[1, 2]) * z / k[1, 1]
    vertices['z'] = z
    vertices['red'], vertices['green'], vertices['blue'] = bgr[v, u, ::-1].T
    header = f"""ply
format binary_little_endian 1.0
comment virtual left optical frame in metres: X right, Y down, Z forward
element vertex {z.size}
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
end_header
"""
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        vertices.tofile(stream)
    return z.size


def view_cloud(path):
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy

    reader = vtk.vtkPLYReader()
    reader.SetFileName(str(path))
    reader.Update()
    cloud = reader.GetOutput()
    if not cloud.GetNumberOfPoints():
        raise ValueError(f"No valid points in {path}")
    xyz = vtk_to_numpy(cloud.GetPoints().GetData())
    glyphs = vtk.vtkVertexGlyphFilter()
    glyphs.SetInputData(cloud)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(glyphs.GetOutputPort())
    mapper.SetColorModeToDirectScalars()
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetPointSize(2)
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.10, 0.11, 0.13)
    renderer.AddActor(actor)
    window = vtk.vtkRenderWindow()
    window.SetWindowName(f"Seeker RGB cloud | {path.parent.parent.name} | {len(xyz):,} points")
    window.SetSize(960, 600)
    window.AddRenderer(renderer)
    controls = vtk.vtkRenderWindowInteractor()
    controls.SetRenderWindow(window)
    controls.SetInteractorStyle(vtk.vtkInteractorStyleTrackballCamera())
    camera = renderer.GetActiveCamera()
    camera.SetPosition(0, 0, 0)
    camera.SetFocalPoint(0, 0, float(np.median(xyz[:, 2])))
    camera.SetViewUp(0, -1, 0)
    camera.SetViewAngle(48)
    renderer.ResetCameraClippingRange()
    window.Render()
    controls.Start()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='Sample directory to export or PLY file to view')
    args = parser.parse_args()
    if args.path.is_dir():
        import cv2
        info = json.loads((args.path/'pair.json').read_text())
        folder = args.path/'foundation'
        n = write_cloud(folder/'cloud.ply', np.load(folder/'depth_m.npy'),
                        cv2.imread(str(args.path/'left.png')), info['K'])
        print(f"{folder/'cloud.ply'} ({n} points)")
    else:
        view_cloud(args.path)
