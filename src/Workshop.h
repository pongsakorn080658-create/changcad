#pragma once
#include "Model.h"
#include "MeshImport.h"
#include <functional>

namespace Workshop {
struct Change {
  double start=0, end=0, length=0, clearance=0;
  int anchor=0, target=0;
  QString section;
  bool rotate=false;
  double roll=0;
};
struct Clash { int a,b; double volume; };
bool edit(Model& model, const QVector<int>& ids, const Change& change, QString& error);
bool mullion(Feature& wall,const Model& model,int side,int index,double position,bool equal);
bool bindWall(Model& model, int wall, int beam, QString& error);
bool follow(Feature& f, const Model& model, int before);
bool plate(Model& model, int id, int end, double rim, double thickness, double diameter, QString& error);
QVector<Clash> clashes(const Model& model, const QVector<int>& ids, int& failed,
                       const std::function<bool(int,int)>& progress = {});
bool workbook(const Model& m, const QString& path, double stock, double kerf, QString& error);
bool ifc(const QString& path, const QVector<MeshImport::Mesh>& parts, const QStringList& classes, QString* error);
}
