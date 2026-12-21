// ChangCAD - ready-made kits: stairs (straight, L, U, spiral), door and window sets, composite cladding,
// and the aluminium cut list.
#pragma once

#include <QStringList>
#include <QVector>

#include "Build.h"

namespace Build {

Parts stair(const Feature& f);                                   // FT::Stair
QStringList openingKinds();                                      // door / window types (index = P "kind")
bool openingIsDoor(int kind);
Parts opening(const Feature& f);                                 // FT::Opening: frame, glass, door leaves
TopoDS_Shape openingCutter(const Feature& f);                    // the hole it makes in the wall
double thicknessAt(const TopoDS_Shape& body, const gp_Pnt& p, const gp_Dir& outward);
Parts clad(const Feature& f, const TopoDS_Shape& target);        // FT::Clad: panels wrapped round a part

struct CutRow {
  QString sec;      // section
  long len = 0;     // mm
  QString ends;     // end cuts, e.g. "45° / 90°"
  int qty = 0;
  QString from;     // parts it comes from
};
QVector<CutRow> cutList(const Model& m);
int barsNeeded(QVector<double> pieces, double stock, double kerf, double* waste = nullptr);

}  // namespace Build
