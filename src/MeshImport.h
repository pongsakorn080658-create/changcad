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
  QColor color;                       // invalid when the file gives none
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

}  // namespace MeshImport
