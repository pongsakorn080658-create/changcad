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
};
Flat flatPattern(const Feature& f);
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
