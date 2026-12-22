// ChangCAD - which program this is (see Edition.h).
#include "Edition.h"

namespace Edition {
namespace {
Kind gKind = Cad;
}
Kind current() { return gKind; }
void set(Kind k) { gKind = k; }
QString name() { return gKind == Maker ? QString("ช่างเมกเกอร์") : QString("ช่างแคด"); }
QString appId() { return gKind == Maker ? QString("ChangMaker") : QString("ChangCAD"); }
QString other() { return gKind == Maker ? QString("ช่างแคด") : QString("ช่างเมกเกอร์"); }
QStringList workspaces() {
  if (gKind == Maker) return {"toy", "goods"};
  return {"mech", "arch", "alu", "sheet"};
}
bool has(const QString& ws) { return workspaces().contains(ws); }
QString wsDefault() { return workspaces().first(); }
}  // namespace Edition
