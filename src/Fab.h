// Piece marks for fabrication: every solid of the model sorted into alike pieces (same material, size and volume)
// with one mark each; an elevation drawing with the marks on it; a sheet per mark with three views and its sizes.
#pragma once
#include "Model.h"

#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>

#include <QPointF>
#include <QVector>

namespace Fab {

struct Item {
  int body = 0;
  TopoDS_Shape s;  // where it stands in the model
};
struct Group {
  QString mark;   // A1, S3, P2, G1 ...
  QString mat;    // material key
  QString name;   // the part it came from (the first one)
  int qty = 0;
  double L = 0, W = 0, T = 0;  // its box, longest first (mm)
  double vol = 0;              // mm³
  double kg = 0;               // each
  QVector<Item> items;
};
// the solids of the parts given (all shown parts when ids is empty); concrete, plaster and brick left out
QVector<Group> markSolids(const Model& m, const QVector<int>& ids);
// an elevation seen along eye (up the drawing = up): the visible edges, each piece's mark, and the schedule;
// .dxf or .pdf by the file's extension
bool exportElevation(const QVector<Group>& gs, const gp_Dir& eye, const gp_Dir& up, const QString& path, QString* err);
// a PDF with a page per mark: three views square to the piece, its sizes, how many, material and weight
bool exportPieceSheets(const QVector<Group>& gs, const QString& path, QString* err);
// the edges of a shape seen in a view (its main direction toward the viewer, its x to the right) as polylines in the
// view's own x, y: the visible ones, and the hidden ones if asked
void viewEdges(const TopoDS_Shape& s, const gp_Ax2& view, QVector<QVector<QPointF>>& vis, QVector<QVector<QPointF>>* hid);

}  // namespace Fab
