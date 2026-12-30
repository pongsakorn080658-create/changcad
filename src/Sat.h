// ChangCAD - parts as real AutoCAD 3D solids. Each solid's exact faces and edges are written as ACIS 7.0 text (SAT),
// the form AutoCAD keeps inside a 3DSOLID, in a DXF R2000 drawing that AutoCAD and other CAD programs open as solids
// that can be edited further (UNION, SUBTRACT, SLICE, PRESSPULL, ...), not as loose 3D faces.
// The records follow the public SAT text format as the open-source acadrust and ezdxf libraries read and write it.
#pragma once
#include <QByteArray>
#include <QColor>
#include <QString>
#include <QVector>
#include <TopoDS_Shape.hxx>

namespace Sat {

// one closed solid as SAT text (ending in End-of-ACIS-data); empty when none of its faces can be written.
// faces: faces written, skipped: faces left out (a surface that cannot be described)
QByteArray solid(const TopoDS_Shape& s, int* faces = nullptr, int* skipped = nullptr);

struct Part {
  QString name;   // the part's name (kept on each of its solids as a DXF comment for other programs)
  QString layer;  // the layer its solids go on
  QColor color;   // the layer's colour
  TopoDS_Shape shape;  // where it is in the model
  int group = -1;      // parts with the same number go in one CAD group (named after the first one's name)
};

struct Stats {
  int solids = 0;  // 3DSOLIDs written
  int meshed = 0;  // pieces that were not closed solids (or could not be described), written as 3D faces
  int layers = 0;
};

// every solid of every part as its own 3DSOLID on its part's layer; parts with a group number in a GROUP each (selected together, PICKSTYLE)
bool writeDxf(const QString& path, const QVector<Part>& parts, QString* err, Stats* st = nullptr);

}  // namespace Sat
