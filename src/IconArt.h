// ChangCAD - full colour tool icons (isometric scenes) as SVG text.
#pragma once
#include <QString>
#include <QStringList>

QString toolIconSvg(const QString& name);  // empty when the name has no colour icon
QStringList toolIconNames();
