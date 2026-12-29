// ChangCAD - import / export of CAD and mesh formats.
#pragma once

#include <QString>
#include <QVector>

#include <TopoDS_Shape.hxx>

#include "MeshImport.h"
#include "Model.h"

namespace FileIO {

// Export the visible bodies. fmt: step | iges | stl | dae | dxf3d | dxfsolid | ifc | obj | glb | brep
// dxfsolid: AutoCAD 3D solids (3DSOLID), one per solid · dae / dxf3d: SketchUp, one closed group per solid
// assembled: put each part where it sits in the assembly instead of where it was modelled.
bool exportModel(const Model& m, const QString& path, const QString& fmt, const QVector<int>& bodyIds, QString* err,
                 bool assembled = false);
extern int lastSolids, lastMeshed;  // the last "dxfsolid" export: solids written, pieces that went as faces

// Import a solid from STEP / IGES / STL / BREP.
bool importShape(const QString& path, TopoDS_Shape& out, QString* err);

// One mesh (from SketchUp DAE / OBJ) as faces: a solid when it is closed, else an open skin.
TopoDS_Shape meshShape(const MeshImport::Mesh& m, QString* err);

// Read closed outlines from a DXF file (centred on the origin). Units are converted to mm.
struct DxfResult {
  QVector<SkShape> loops;
  int open = 0;
  int skipped = 0;
  double w = 0, h = 0;
};
bool importDxf(const QString& path, DxfResult& out, QString* err);

// Points inside the solid regions of a sketch (outer outlines minus holes), for extruding a whole DXF at once.
QVector<QPointF> solidPicks(const Feature& sketch);

}  // namespace FileIO
