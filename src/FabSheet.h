// ChangCAD - fabrication sheets for aluminium and steel pieces, laid out like a shop's cutting form (A3):
// two views of the piece made from its real shape (hidden edges dashed), the sections of the members that meet it,
// holes dimensioned from end A with Ø callouts and leaders, the section, notes and a title block (built in, or the
// user's own from a DXF). Drawn on screen, into a PDF, or written as a DXF.
#pragma once

#include "Alu.h"
#include "Model.h"

#include <QColor>
#include <QPainter>
#include <QRectF>
#include <QSizeF>
#include <QString>
#include <QVector>

namespace FabSheet {

// how a line is drawn (and its DXF layer / line type)
enum Style { Outline, Hidden, Centre, Thin, Phantom, Frame, HoleLine, TitleLine };

struct Ent {
  enum K { Line, Poly, Circle, Label, Solid } k = Line;
  int st = Thin;
  QVector<QPointF> p;  // paper mm, y down. Line: 2 points · Poly: a polyline · Solid: a filled outline · Circle / Label: p[0]
  bool closed = false;
  double r = 0;        // circle
  double h = 2.5;      // text height (mm)
  double rot = 0;      // text turn, degrees counter-clockwise as seen
  int ha = 0, va = 0;  // text: 0 left / baseline, 1 centre / middle, 2 right / top
  bool bold = false;
  QString s;
  QColor fill;         // Solid
};

struct Sheet {
  QSizeF paper{420, 297};  // A3 landscape (mm)
  QVector<Ent> e;
  QString name;
  bool ownTitle = false;   // the user's title block is on it
};

// the user's own title block (or whole sheet frame) read from a DXF, in its drawing units
struct TitleBlock {
  bool ok = false;
  bool whole = false;            // the DXF is the whole sheet (frame and title): fitted to the paper; else a block put bottom right
  QVector<QVector<QPointF>> lines;  // polylines (y up, drawing units)
  struct T {
    QPointF p;
    double h = 2.5, rot = 0;
    QString s;
  };
  QVector<T> texts;
  QRectF box;                    // its extent
  QString file;
};
// read a DXF title block: lines, arcs, circles, polylines and text of model space (blocks exploded)
bool readTitle(const QString& path, bool whole, TitleBlock& out, QString* err);

struct Info {
  QString job;
  int page = 1, pages = 1;
  const TitleBlock* title = nullptr;  // the user's, or none for the built-in one
};

// the cutting form of one piece
Sheet pieceSheet(const Alu::Piece& p, const Model& m, const Info& in);
// drawn fitted into target (same shape as the paper)
void paint(QPainter& g, const Sheet& s, const QRectF& target);
// every sheet side by side in one DXF at paper size (mm), with HIDDEN / CENTER / PHANTOM line types
bool saveDxf(const QVector<Sheet>& sheets, const QString& path, QString* err);

}  // namespace FabSheet
