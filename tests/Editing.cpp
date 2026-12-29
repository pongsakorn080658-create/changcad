#include "MainWindow.h"
#include <QApplication>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QTimer>
#include <QDialog>

int main(int argc, char** argv) {
  QApplication app(argc, argv);
  app.setApplicationName("ChangCAD-EditingTest");
  MainWindow window;
  auto& model = window.doc();
  auto* view = window.viewer();
  window.chooseTool(Tool::Select);
  QVector<int> ids;
  for (int i = 0; i < 3; ++i) {
    Feature f;
    f.id = model.newId();
    f.type = FT::Member;
    f.body = model.addBody(QString::number(i), "steel");
    f.S["group"] = "steel";
    f.S["sec"] = "BOX 50x50x2.3";
    f.p3 = {gp_Pnt(0,i*100,0),gp_Pnt(300,i*100+400,0)};
    ids << f.body;
    model.feats << f;
  }
  model.rebuild();
  const auto& selected = view->selectedBodies();
  view->pickMany({ids[0]},0);
  view->pickMany({ids[1]},1);
  view->pickMany({ids[1]},1);
  view->pickMany({ids[2]},2);
  if (selected != ids.mid(0,2)) return 1;
  view->pickMany({ids[0]},2);
  if (selected != QVector<int>{ids[1]}) return 2;
  model.body(ids[0])->set = model.body(ids[1])->set = model.newSetId();
  view->pickMany({ids[0]},0);
  if (selected != ids.mid(0,2)) return 3;
  view->pickMany({ids[2]},1);
  view->pickMany({ids[1]},2);
  if (selected != QVector<int>{ids[2]}) return 4;
  QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
  QComboBox* anchor = nullptr;
  QDoubleSpinBox* length = nullptr;
  for (auto* box : window.findChildren<QComboBox*>())
    if (box->itemText(2).startsWith("ตรึงกลาง")) anchor = box;
  for (auto* box : window.findChildren<QDoubleSpinBox*>())
    if (box->value() == 500 && box->decimals() == 2) length = box;
  if (!anchor || !length) return 5;
  anchor->setCurrentIndex(2);
  length->setValue(750.5);
  app.processEvents();
  auto pts = model.feats.last().p3;
  if (std::abs(pts[0].Distance(pts[1])-750.5)>1e-6 ||
      std::abs(pts[0].X()+pts[1].X()-300)>1e-6 ||
      std::abs(pts[0].Y()+pts[1].Y()-800)>1e-6) return 6;
  Feature wall;
  wall.type = FT::Curtain;
  wall.id = model.newId();
  wall.pts = {{0,0},{3000,0}};
  wall.h = 3500;
  wall.P["sp"] = 1500;
  wall.P["br"] = 1;
  wall.body = model.addBody("frame","alu_white");
  wall.body2 = model.addBody("glass","glass_clear");
  wall.body3 = model.addBody("brackets","steel_galv");
  model.feats << wall;
  model.rebuild();
  window.chooseTool(Tool::Divide);
  view->tp["div.mode"] = 6;
  view->cwSelF = wall.id;
  view->cwSelSide = 0;
  view->cwBrkK = 1;
  view->cwBrkLv = 1;
  view->transomPicked();
  QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
  QDoubleSpinBox* slide = nullptr;
  QPushButton* apply = nullptr;
  for (auto* box : window.findChildren<QDoubleSpinBox*>())
    if (box->toolTip().startsWith("เลื่อนฉากตั้ง")) slide = box;
  for (auto* button : window.findChildren<QPushButton*>())
    if (button->text() == "ใช้") apply = button;
  if (!apply || !slide || !slide->isEnabled()) return 7;
  slide->setValue(-8.5);
  apply->click();
  const auto brackets = Build::curtainLayout(*model.feat(wall.id), model).bracketsAt(0,1);
  if (brackets.size() != 2 || brackets[1].slide != -8.5 || brackets[0].slide != 0 ||
      !brackets[1].left || !brackets[1].right || !model.feat(wall.id)->err.isEmpty()) return 8;
  window.chooseTool(Tool::Select);
  view->pickMany({ids[0]},0);
  QCoreApplication::sendPostedEvents(nullptr,QEvent::DeferredDelete);
  QPushButton* batch=nullptr;
  for(auto* button:window.findChildren<QPushButton*>())
    if(button->text().startsWith("แก้หลายชิ้น"))batch=button;
  if(!batch)return 9;
  QTimer::singleShot(0,&window,[]{
    auto dlg=qobject_cast<QDialog*>(QApplication::activeModalWidget());
    if(!dlg)return;
    for(auto* field:dlg->findChildren<QDoubleSpinBox*>())
      if(!field->specialValueText().isEmpty())field->setValue(640);
    dlg->accept();
  });
  batch->click();
  for(int i=0;i<2;++i)
    if(std::abs(model.feats[i].p3[0].Distance(model.feats[i].p3[1])-640)>.001)return 10;
  return 0;
}
