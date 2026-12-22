// ChangCAD - which program this is. One code base builds two programs:
//   ChangCAD (ช่างแคด)          architecture, aluminium, sheet work, mechanical
//   ChangMaker (ช่างเมกเกอร์)   toys and household goods
// Both open the same .ccad files; only the workspaces and their tools differ.
#pragma once

#include <QString>
#include <QStringList>

namespace Edition {
enum Kind { Cad = 0, Maker = 1 };
Kind current();
void set(Kind k);
inline bool maker() { return current() == Maker; }
QString name();          // shown to people: ช่างแคด / ช่างเมกเกอร์
QString appId();         // settings, autosave and file names: ChangCAD / ChangMaker
QString other();         // the other program, for messages
QStringList workspaces();  // workspace ids in this program, the first is the default
bool has(const QString& ws);
QString wsDefault();
}  // namespace Edition
