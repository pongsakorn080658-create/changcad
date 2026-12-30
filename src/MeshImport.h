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
  QVector<int> face;                  // exports: per triangle, which face of the solid it came from (empty: not known)
  QVector<bool> flat;                 // exports: per face, whether it is flat
  QVector<int> surf;                  // exports: per face, the face of the solid it was cut from (empty: itself)
  int group = -1;                     // exports: the part this piece belongs to (pieces of one part go out together)
  QString part;                       // exports: that part's name
  QString kind;                       // exports: what the piece is (mullion, transom, glass ...): its group and SketchUp tag
  QString cad;                        // exports: its CAD layer
};

// exports: a flat face with holes (a panel with windows) is cut into pieces without holes by straight lines
// through the holes' sides (upright on a standing face), so each piece goes out as one polygon and no lines run
// corner to corner across it. The pieces keep the face they came from in surf (CAD hides the lines between them).
int splitHoledFaces(Mesh& m);

// exports: the triangles of each flat face joined into as few polygons as it takes (one for a face without holes),
// each a simple loop of points round its edge, so programs such as SketchUp get whole faces with no lines across
// them. Triangles of curved faces, and of anything that would not join, are left in loose.
void facePolygons(const Mesh& m, QVector<QVector<int>>& polys, QVector<int>& loose);

// exports: each flat face of the solid whole, as its loops round its edge (the outer one first, then its holes), each
// in the triangles' own direction (front out). tris: per flat face, its triangles (a way back for a face with holes
// that a program will not take whole). Curved faces (and a flat one whose edge will not close up) as their triangles
// in curved, one list per face.
void faceLoops(const Mesh& m, QVector<QVector<QVector<int>>>& flat, QVector<QVector<int>>& tris, QVector<QVector<int>>& curved);

// SketchUp through the ChangCAD import extension (.ccsu, JSON): a group per part, a group per piece in it tagged with
// its kind (mullion, transom, glass ...), each flat face one face with its holes (Push/Pull works on a section end),
// curved faces smooth
bool writeCcsu(const QString& path, const QVector<Mesh>& parts, QString* err);
// the extension itself (.rbz): File › Import › ChangCAD (*.ccsu) in SketchUp 2017 and later
bool writeSketchUpExtension(const QString& path, QString* err);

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
// slivers false: keep them (a flat face that goes out as its edge loops needs all of its edge, or the curved face
// beside it would not meet it and the solid would not close)
int tidyForExport(Mesh& m, double tol = 0.05, bool slivers = true);

// COLLADA for SketchUp and viewers: millimetres, Z up, one node per part, one material per material key
// (named after the material, with its see-through amount).
bool writeDae(const QString& path, const QVector<Mesh>& parts, QString* err);

// 3D DXF (R12): each part a block of 3DFACEs inserted at 0,0,0 on a layer per material, coloured by layer.
// For SketchUp Pro's "Preserve drawing origin" and CAD programs.
bool writeDxf3d(const QString& path, const QVector<Mesh>& parts, QString* err);

}  // namespace MeshImport
