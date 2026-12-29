#include "Workshop.h"
#include "FileIO.h"
#include "Alu.h"
#include "Build.h"
#include <QApplication>
#include <QJsonDocument>
#include <QFile>
#include <QTemporaryDir>
#include <QDebug>
#include <BRepPrimAPI_MakeBox.hxx>
#define REQUIRE(x) do { if(!(x)){qCritical()<<__LINE__<<#x<<err;return 1;} } while(0)
int main(int argc,char** argv){
  QApplication app(argc,argv);
  QString err;
  Model m;
  QFile input("examples/Facade.ccad");
  REQUIRE(input.open(QIODevice::ReadOnly));
  REQUIRE(m.fromJson(QJsonDocument::fromJson(input.readAll()).object(),&err));
  m.rebuild();
  int beam=m.feats[2].body, other=m.feats[3].body,wall=m.feats[4].body;
  Feature split=m.feats[4];
  REQUIRE(Workshop::mullion(split,m,0,1,1260,false));
  REQUIRE(Build::curtainLayout(split,m).sides[0].pos[1]==1260);
  REQUIRE(!Workshop::mullion(split,m,0,1,2999,false));
  REQUIRE(Workshop::mullion(split,m,0,1,0,true));
  REQUIRE(Build::curtainLayout(split,m).sides[0].pos[1]==1500);
  REQUIRE(Workshop::bindWall(m,wall,beam,err));
  Workshop::Change edit;
  edit.length=4700;edit.anchor=2;
  REQUIRE(Workshop::edit(m,{beam,other},edit,err));
  m.rebuild();
  REQUIRE(std::abs(m.feats[4].pts[0].x()+100)<.01);
  REQUIRE(std::abs(m.feats[4].pts[1].x()-4600)<.01);
  REQUIRE(Workshop::plate(m,beam,1,60,12,16,err));
  m.rebuild();
  REQUIRE(m.shape.contains(m.feats.last().body));
  REQUIRE(m.shape.contains(m.feats.last().body2));
  QFile linked("Facade-linked.ccad");
  REQUIRE(linked.open(QIODevice::WriteOnly));
  REQUIRE(linked.write(QJsonDocument(m.toJson()).toJson())>0);
  linked.close();
  Model restored;
  REQUIRE(restored.fromJson(m.toJson(),&err));
  restored.rebuild();
  edit.length=4500;
  REQUIRE(Workshop::edit(restored,{beam,other},edit,err));
  restored.rebuild();
  REQUIRE(std::abs(restored.feats.last().pl.o.X()-4500)<.01);
  REQUIRE(std::abs(restored.feats[4].pts[1].x()-4500)<.01);
  for(auto& f:restored.feats) REQUIRE(f.err.isEmpty());
  restored.deleteBody(beam);
  restored.rebuild();
  REQUIRE(restored.feats.last().p("supportBody")==0 && restored.shape.contains(wall));
  Model sample;
  REQUIRE(input.seek(0));
  REQUIRE(sample.fromJson(QJsonDocument::fromJson(input.readAll()).object(),&err));
  sample.rebuild();
  REQUIRE(Workshop::workbook(sample,"Facade.xlsx",6000,3,err));
  REQUIRE(FileIO::exportModel(sample,"Facade.ifc","ifc",{},&err));
  Model trial;
  int a=trial.addBody("A","steel"),b=trial.addBody("B","steel");
  trial.shape[a]=BRepPrimAPI_MakeBox(10,10,10).Shape();
  trial.shape[b]=BRepPrimAPI_MakeBox(gp_Pnt(5,0,0),10,10,10).Shape();
  int failed=0;
  auto result=Workshop::clashes(trial,{},failed);
  REQUIRE(!failed && result.size()==1 && std::abs(result[0].volume-500)<.001);
  trial.shape[b]=BRepPrimAPI_MakeBox(gp_Pnt(10,0,0),10,10,10).Shape();
  REQUIRE(Workshop::clashes(trial,{},failed).isEmpty() && !failed);
  int target=sample.addBody("target","steel");
  sample.shape[target]=BRepPrimAPI_MakeBox(gp_Pnt(4200,0,0),100,500,500).Shape();
  edit.target=target;edit.anchor=0;edit.clearance=5;
  REQUIRE(Workshop::edit(sample,{beam,target},edit,err));
  REQUIRE(std::abs(Alu::axisOf(sample,beam).segLen(0)-4195)<.01);
  QTemporaryDir dir;
  REQUIRE(dir.isValid());
  QVector<MeshImport::Mesh> many;
  for(int i=0;i<401;++i) {
    MeshImport::Mesh part;
    part.name=QString("เสา %1").arg(i);
    part.pts={gp_Pnt(i,0,0),gp_Pnt(i,100,0),gp_Pnt(i,100,100)};
    part.tris.push_back({0,1,2});
    many.push_back(part);
  }
  REQUIRE(MeshImport::writeDae(dir.filePath("many.dae"),many,&err));
  many.clear();
  REQUIRE(MeshImport::readDae(dir.filePath("many.dae"),many,&err));
  REQUIRE(many.size()==401 && many.last().name=="เสา 400");
  qInfo()<<"Workshop OK";
}
