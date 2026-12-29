// ChangCAD - CAD plans (DXF) placed under the model as lines to work on: layers, colours, text, snapping.
#pragma once

#include <QColor>
#include <QHash>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <QVector>

#include <memory>

#include "Model.h"

struct PlanText {
  QPointF p;          // insertion point (mm)
  double h = 100;     // text height (mm)
  double rot = 0;     // radians
  QString s;
};

// lines of one layer that share a colour and a line type
struct PlanGroup {
  QColor color;
  int ltype = 0;      // 0 solid, 1 dashed, 2 dotted, 3 dash-dot (centre lines)
  QVector<Seg> segs;
};

struct PlanLayer {
  QString name;
  QColor color;
  int ltype = 0;
  bool off = false;   // switched off or frozen in the drawing
  int count = 0;      // number of pieces
  QVector<PlanGroup> groups;
  QVector<PlanText> texts;
};

struct PlanSnap {
  enum K { None = 0, End, Mid, Center, Int, Near };
  K k = None;
  QPointF p;
  bool line = false;   // Near on a straight line: its two ends (for crossing it with a guide line)
  QPointF s0, s1;
};

struct PlanIndex;

struct PlanData {
  QVector<PlanLayer> layers;
  QVector<QVector<Seg>> closed;   // closed outlines (closed polylines, circles), for "click inside"
  QVector<int> closedLayer;       // layer of each closed outline
  QRectF bounds;                  // where most of the drawing is (stray far-away objects ignored)
  int entities = 0, skipped = 0, texts = 0;

  // snapping index for the visible layers, rebuilt when the visible layers change
  std::shared_ptr<PlanIndex> index;
  QStringList indexHidden;
  bool indexBuilt = false;

  int layerIndex(const QString& name) const;
  // nearest snap point within r (mm) of q, drawing coordinates
  PlanSnap snap(const QPointF& q, double r, const QStringList& hidden);
  // the smallest closed outline around q (polyline, circle, or lines that close up)
  bool loopAt(const QPointF& q, const QStringList& hidden, QVector<Seg>& out);
  // the drawn line nearest q (within r) as points along it; whole: with the lines joined on end to end (through
  // corners, straight on where lines branch, stopping where it turns back or meets nothing), arcs as short chords
  bool chainAt(const QPointF& q, double r, const QStringList& hidden, bool whole, QVector<QPointF>& out);
};

namespace Plan {
// mm per drawing unit written in the file ($INSUNITS); 0 if the file does not say
double fileUnit(const QByteArray& raw);
// read every line, arc, circle, polyline, spline, block, dimension and text of the model space
bool parse(const QByteArray& raw, double mmPerUnit, PlanData& out, QString* err);
// AutoCAD colour number -> RGB
QColor aci(int i);
QPointF segStart(const Seg& s);
QPointF segEnd(const Seg& s);
double loopArea(const QVector<Seg>& loop);
bool insideLoop(const QVector<Seg>& loop, const QPointF& q);
QVector<QPointF> loopPoints(const QVector<Seg>& loop, double maxAngleStep = 0.2);
}  // namespace Plan
