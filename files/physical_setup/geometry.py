"""Geometry shared by the two physical source-motion scans. Lengths are in cm."""
from pathlib import Path
import numpy as np
import openmc
import pyvista as pv
import vtk
from vtk.util.numpy_support import vtk_to_numpy

files = Path(__file__).resolve().parent.parent / "files"


def box(x0, x1, y0, y1, z0, z1):
    return (+openmc.XPlane(x0=x0) & -openmc.XPlane(x0=x1)
            & +openmc.YPlane(y0=y0) & -openmc.YPlane(y0=y1)
            & +openmc.ZPlane(z0=z0) & -openmc.ZPlane(z0=z1))


def fixture(parts, pitch):
    """Sample closed STL interiors at voxel centers. Later parts occupy shared voxels."""
    meshes = []
    for filename, angle, shift, material in parts:
        mesh = pv.read(files / filename).scale(0.1).rotate_z(angle).translate(shift)
        meshes.append(mesh)
    bounds = np.array([mesh.bounds for mesh in meshes])
    low = np.floor(bounds[:, ::2].min(axis=0) / pitch) * pitch
    shape = np.maximum(1, np.ceil((bounds[:, 1::2].max(axis=0) - low) / pitch).astype(int))
    labels = np.zeros(shape[::-1], dtype=np.uint8)
    for index, mesh in enumerate(meshes, start=1):
        stencil = vtk.vtkPolyDataToImageStencil()
        stencil.SetInputData(mesh)
        stencil.SetOutputOrigin(*(low + pitch/2))
        stencil.SetOutputSpacing(pitch, pitch, pitch)
        stencil.SetOutputWholeExtent(0, shape[0]-1, 0, shape[1]-1, 0, shape[2]-1)
        mask = vtk.vtkImageStencilToImage()
        mask.SetInputConnection(stencil.GetOutputPort())
        mask.SetInsideValue(1)
        mask.SetOutsideValue(0)
        mask.Update()
        inside = vtk_to_numpy(mask.GetOutput().GetPointData().GetScalars()).reshape(labels.shape)
        labels[inside != 0] = index
    return low, labels


def fixture_cell(voxels, shift, fills, pitch):
    low, labels = voxels
    low = low + shift
    high = low + np.array(labels.shape[::-1]) * pitch
    lattice = openmc.RectLattice()
    lattice.lower_left = low
    lattice.pitch = [pitch]*3
    universes = [openmc.Universe(cells=[openmc.Cell(fill=m)]) for m in fills]
    lattice.universes = np.array(universes, dtype=object)[labels[:, ::-1, :]]
    lattice.outer = universes[0]
    return openmc.Cell(fill=lattice, region=box(low[0], high[0], low[1], high[1], low[2], high[2]))
