// ChangCAD - building, aluminium and sheet parts: sections, members, plates and bolts, slabs,
// curtain walls, folded panels (ACP / aluminium sheet) and their flat patterns.
#pragma once

#include <QLineF>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <QVector>

#include <TopoDS_Face.hxx>

#include "Model.h"

namespace Build {

// ---- sections
struct Preset {
  QString name;    // e.g. "H 200x100x5.5x8"
  QString label;   // shown in lists
};
QVector<Preset> presets(const QString& group);  // "steel", "concrete", "alu", "mullion", "transom"
// outlines of a section, centred on its bounding box; false if the name is not understood
bool section(const QString& name, const Model& m, const Feature* f, QVector<SkShape>& loops, QRectF& box, QString* err = nullptr);
// the outline of one loop as points (arcs and circles as short lines)
QVector<QPointF> loopPoints(const SkShape& s);
// the face of a section placed in a plane (holes cut out)
TopoDS_Shape sectionFace(const QVector<SkShape>& loops, const Plane3& pl);

// ---- folded panels
struct Fold {
  double len;      // outside length (mm)
  double ang;      // bend before this piece (degrees, + = towards the back)
};
QVector<Fold> parseFolds(const QString& spec);   // "25" · "25, 15" · "25@90, 15@-90"
struct Flat {
  QVector<QPointF> outline;          // cut line (closed)
  QVector<QLineF> bends;             // bend / groove lines
  QRectF box;
  double bendDeduction = 0;          // per 90° bend, for the record
  QVector<QVector<QPointF>> holes;   // cut-outs made later on the face (closed)
  QVector<QPair<QPointF, double>> circles;  // round holes: centre, radius
  int skipped = 0;                   // cuts on a flange or only part way through: not in the flat sheet
};
Flat flatPattern(const Feature& f, const Model* m = nullptr);  // m: also the openings cut into the panel later

// ---- openings (ตัดเจาะ)
// the cutting solid of a Cut step: its drawing pushed from `front` mm in front of the face to `back` mm behind it
TopoDS_Shape cutTool(const Feature& f, double front, double back);
// a line cut: the solid that takes off one side of the plane through the line (see FT::Cut, S kind "line")
TopoDS_Shape lineCutTool(const Feature& f, const TopoDS_Shape& target);
// the Cut steps for an opening drawn on a face of `clicked`: one per part it goes through, among `cand`
// (through: the clicked part and the parts stacked on it with gaps up to `gap`)
QVector<Feature> cutPlan(const Model& m, const Feature& base, int clicked, QVector<int> cand, double gap, QString* err = nullptr);
bool writeFlatDxf(const QString& path, const QVector<QPair<QString, Flat>>& flats, bool acp, QString* err);

// ---- generated parts of a step (no dependence on earlier steps)
struct Parts {
  TopoDS_Shape a, b, c, env;
  QString err;
};
Parts make(const Feature& f, const Model& m);

// helpers shared with the model
TopoDS_Face outlineFaceOf(const Feature& f, const Plane3& pl);   // f.shapes[0] or the f.pts polygon
TopoDS_Shape offsetOf(const TopoDS_Face& face, double d, const Plane3& pl);
TopoDS_Shape fuseShapes(const QVector<TopoDS_Shape>& v);

}  // namespace Build
