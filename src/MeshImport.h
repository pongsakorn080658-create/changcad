// ChangCAD - meshes exported from SketchUp and other modellers: COLLADA (.dae) and Wavefront OBJ.
// A SketchUp .skp file itself is a closed format; SketchUp exports these (File > Export > 3D Model).
#pragma once

#include <QColor>
#include <QString>
#include <QVector>

#include <array>

#include <gp_Pnt.hxx>

namespace MeshImport {

struct Mesh {
  QString name;                       // the group / component / object it came from
  QVector<gp_Pnt> pts;                // mm, Z up
  QVector<std::array<int, 3>> tris;   // indices into pts
  QColor color;                       // invalid when the file gives none; alpha below 1 = see-through
  QString mat;                        // exports: the material key, so parts of one material share one material
  QString matName;                    // exports: that material's name as people see it
};

// COLLADA: units and the up axis come from the file. Each group / component at the top of the model
// becomes one mesh (loose faces together in one more).
bool readDae(const QString& path, QVector<Mesh>& out, QString* err);

// OBJ has no units: every coordinate is multiplied by scale (to mm). Y up is turned to Z up when yUp.
// Each o / g block becomes one mesh.
bool readObj(const QString& path, double scale, bool yUp, QVector<Mesh>& out, QString* err);

// Size of an OBJ file in its own units (for choosing the unit), and whether it looks Y-up.
bool objExtent(const QString& path, double& dx, double& dy, double& dz, QString* err);

// Join points that sit on top of each other and drop repeated / back-to-back triangles (SketchUp writes
// each face with its own corners, and two-sided faces twice).
void weld(Mesh& m, double tol = 1e-3);

// Before an export: SketchUp joins points closer than 0.001 inch (0.0254 mm), so a triangle with a shorter
// side, or a sliver whose tip is that close to its long side, never becomes a face there and only its edges
// show. Join the ends of such short sides and leave slivers out. Returns how many triangles were left out.
int tidyForExport(Mesh& m, double tol = 0.05);

// COLLADA for SketchUp and viewers: millimetres, Z up, one node per part, one material per material key
// (named after the material, with its see-through amount).
bool writeDae(const QString& path, const QVector<Mesh>& parts, QString* err);

// 3D DXF (R12): each part a block of 3DFACEs inserted at 0,0,0 on a layer per material, coloured by layer.
// For SketchUp Pro's "Preserve drawing origin" and CAD programs.
bool writeDxf3d(const QString& path, const QVector<Mesh>& parts, QString* err);

}  // namespace MeshImport
