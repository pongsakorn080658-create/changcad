#include "MainWindow.h"
#include "Workshop.h"
#include "Alu.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QVBoxLayout>

namespace {
QDoubleSpinBox* numberBox(QFormLayout* form,QString label,double val,double min=-1e6,double max=1e6) {
  auto box=new QDoubleSpinBox;
  box->setDecimals(2);
  box->setRange(min,max);
  box->setSuffix(" มม.");
  box->setValue(val);
  box->setKeyboardTracking(false);
  form->addRow(label,box);
  return box;
}
QDialogButtonBox* buttons(QDialog& dlg,QVBoxLayout* layout,QString text) {
  auto b=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
  b->button(QDialogButtonBox::Ok)->setText(text);
  b->button(QDialogButtonBox::Cancel)->setText("ยกเลิก");
  QObject::connect(b,&QDialogButtonBox::accepted,&dlg,&QDialog::accept);
  QObject::connect(b,&QDialogButtonBox::rejected,&dlg,&QDialog::reject);
  layout->addWidget(b);
  return b;
}
}

void MainWindow::workshop(int mode) {
  if(asmStage || model.stopAt>=0 || selMany.isEmpty()){
    toast("กลับไปโหมดออกแบบเต็มขั้นตอน แล้วเลือกชิ้นงานก่อน",true);return;
  }
  const auto ids=selMany;
  QDialog dlg(this);
  dlg.setWindowTitle("โครงเหล็กและผนังกระจก");
  dlg.setMinimumWidth(440);
  auto layout=new QVBoxLayout(&dlg);
  auto title=new QLabel(QString("เลือก %1 ชิ้น · ปรับพร้อมกันในขั้นตอนเดียว").arg(ids.size()));
  title->setObjectName("h3");layout->addWidget(title);
  auto form=new QFormLayout;
  layout->addLayout(form);
  auto action=new QComboBox;
  action->addItems({"ปรับความยาว / หน้าตัด","ยืดหรือตัดถึงผิว","สร้างเพลทปลายและน็อต","ผูกผนังกับคาน","เลิกผูกผนังหรือเพลท"});
  action->setCurrentIndex(mode);
  form->addRow("คำสั่ง",action);
  auto target=new QComboBox;
  for(int id:ids) if(const auto* b=model.body(id))target->addItem(QString("%1 · #%2").arg(b->name).arg(id),id);
  target->setCurrentIndex(target->count()-1);
  form->addRow("ผิวเป้าหมาย",target);
  auto anchor=new QComboBox;
  anchor->addItems({"ตรึงต้น","ตรึงปลาย","ตรึงกลาง"});
  form->addRow("จุดตรึง",anchor);
  auto length=numberBox(form,"ความยาวใหม่",0,0);
  length->setSpecialValueText("ใช้ระยะเพิ่ม / ลด");
  auto start=numberBox(form,"เพิ่ม / ลดด้านต้น",0);
  auto end=numberBox(form,"เพิ่ม / ลดด้านปลาย",0);
  auto gap=numberBox(form,"เว้นช่องถึงผิว",0,0);
  auto section=new QComboBox;
  section->addItem("คงหน้าตัดเดิม",QString());
  for(auto& entry:Alu::library()) section->addItem(entry.spec,entry.spec);
  section->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  section->setMinimumContentsLength(26);
  form->addRow("หน้าตัด",section);
  auto rotate=new QCheckBox("เปลี่ยนมุมหน้าตัด");form->addRow(rotate);
  auto roll=numberBox(form,"หมุนรอบแกน",0,-360,360);roll->setSuffix(" °");
  auto side=new QComboBox;
  side->addItems({"ด้านปลาย","ด้านต้น","ทั้งสองด้าน"});
  form->addRow("ตำแหน่งเพลท",side);
  auto rim=numberBox(form,"เผื่อขอบแต่ละด้าน",60,1,5000);
  auto thick=numberBox(form,"ความหนาเพลท",12,1,500);
  auto dia=numberBox(form,"น็อต Ø",16,4,64);
  auto hint=new QLabel;
  hint->setWordWrap(true);layout->addWidget(hint);
  auto summary=new QLabel;
  summary->setWordWrap(true);layout->addWidget(summary);
  buttons(dlg,layout,"ตรวจค่าและใช้");
  auto update=[&]{
    const int k=action->currentIndex();
    form->setRowVisible(target,k==1);
    form->setRowVisible(anchor,k==1 || (k==0 && length->value()>0));
    form->setRowVisible(length,k==0);
    form->setRowVisible(start,k==0 && length->value()==0);
    form->setRowVisible(end,k==0 && length->value()==0);
    form->setRowVisible(section,k==0);
    form->setRowVisible(rotate,k==0);
    form->setRowVisible(roll,k==0 && rotate->isChecked());
    form->setRowVisible(gap,k==1);
    form->setRowVisible(side,k==2);
    for(auto item:{rim,thick,dia}) form->setRowVisible(item,k==2);
    const QStringList tips={
      "ใช้กับท่อนตรง · ค่าบวกยืด ค่าลบหด · ตรวจวัสดุให้ตรงกับหน้าตัดที่เลือก",
      "ใช้ผิวแรกที่แกนจากจุดตรึงตัดผ่าน · เลือกเป้าหมายหนึ่งชิ้นและท่อนที่จะปรับอย่างน้อยหนึ่งท่อน",
      "สร้างเพลทติดปลายท่อนพร้อมรูและน็อต 4 ตัว ปรับรายละเอียดภายหลังได้ · ตรวจจุดต่อก่อนผลิต",
      "เลือกกรอบผนังตรงและคานแนวนอนที่สร้างก่อนหน้าอย่างละหนึ่งชิ้น · รักษาระยะเยื้องเมื่อเปลี่ยนแนวคาน",
      "เลือกกรอบผนังหรือเพลท · คงตำแหน่งปัจจุบันไว้"};
    hint->setText(tips[k]);
    QStringList lines;
    if(k==0) for(int id:ids.mid(0,5)){
      const auto axis=Alu::axisOf(model,id);
      if(axis.ok && axis.path.size()==2){
        double old=axis.segLen(0);
        double next=length->value()>0?length->value():old+start->value()+end->value();
        lines<<QString("#%1    %2 → %3 มม.").arg(id).arg(old,0,'f',2).arg(next,0,'f',2);
      }
    }
    summary->setText(lines.join("\n"));
    dlg.adjustSize();
  };
  connect(action,&QComboBox::currentIndexChanged,&dlg,update);
  for(auto box:{length,start,end}) connect(box,&QDoubleSpinBox::valueChanged,&dlg,update);
  connect(rotate,&QCheckBox::toggled,&dlg,update);
  update();
  while(dlg.exec()==QDialog::Accepted) {
    int k=action->currentIndex();
    QString error;
    Model next=model;
    bool ok=true;
    if(k<2){
      Workshop::Change c;
      c.anchor=anchor->currentIndex();
      if(k==0){
        c.length=length->value(); c.start=start->value(); c.end=end->value();
        c.section=section->currentData().toString();
        c.rotate=rotate->isChecked(); c.roll=roll->value();
      } else {
        c.target=target->currentData().toInt(); c.clearance=gap->value();
        if(c.anchor==2){error="เลือกตรึงต้นหรือปลายสำหรับการยืดถึงผิว";ok=false;}
      }
      if(ok) ok=Workshop::edit(next,ids,c,error);
    } else if(k==2){
      for(int id:ids) for(int at:{0,1})
        if(ok && side->currentIndex()!=at) ok=Workshop::plate(next,id,at,rim->value(),thick->value(),dia->value(),error);
    } else if(k==3){
      ok=ids.size()==2 && (Workshop::bindWall(next,ids[0],ids[1],error)||Workshop::bindWall(next,ids[1],ids[0],error));
      if(ids.size()!=2) error="เลือกกรอบผนังหนึ่งชิ้นและคานหนึ่งชิ้น";
    } else {
      ok=false;
      for(auto& f:next.feats)
        if(f.p("supportBody")>0 && (ids.contains(f.body)||ids.contains(f.body2)||ids.contains(f.body3))){
          f.P.remove("supportBody");ok=true;
        }
      if(!ok)error="ไม่พบแนวที่ผูกไว้";
    }
    if(ok) {
      QApplication::setOverrideCursor(Qt::WaitCursor);
      next.rebuild();
      QApplication::restoreOverrideCursor();
      for(const auto& f:next.feats) if(!f.err.isEmpty()){
        auto old=model.feat(f.id);
        if(!old || old->err!=f.err){ok=false;error=f.err;break;}
      }
    }
    if(!ok){QMessageBox::warning(this,"ตรวจค่าชิ้นงาน",error);continue;}
    pushUndo();
    model=std::move(next);
    rebuild();
    toast(action->currentText()+" · Ctrl+Z ย้อนกลับ");
    return;
  }
}

void MainWindow::checkInterference(){
  if(asmStage){toast("กลับไปตรวจในโหมดออกแบบ",true);return;}
  if(selMany.size()==1){toast("เลือกตั้งแต่ 2 ชิ้น หรือกด Esc เพื่อตรวจทั้งงาน",true);return;}
  QProgressDialog progress("ตรวจชิ้นที่แสดงอยู่…","หยุด",0,100,this);
  progress.setWindowModality(Qt::WindowModal);
  progress.setMinimumDuration(0);
  int failed=0;
  const auto hits=Workshop::clashes(model,selMany,failed,[&](int i,int n){
    progress.setValue(i*100/n);return !progress.wasCanceled();
  });
  progress.close();
  if(failed<0) return;
  QDialog dialog(this);dialog.setWindowTitle("ตรวจปริมาตรชนกัน");
  auto layout=new QVBoxLayout(&dialog);
  layout->addWidget(new QLabel(QString("พบ %1 คู่ · คำนวณไม่ได้ %2 คู่ · คลิกคู่เพื่อเลือกในแบบ").arg(hits.size()).arg(failed)));
  auto list=new QListWidget;layout->addWidget(list);
  for(auto& h:hits)
    list->addItem(QString("%1 (#%2)  ×  %3 (#%4)    %5 มม.³").arg(model.body(h.a)->name).arg(h.a).arg(model.body(h.b)->name).arg(h.b).arg(h.volume,0,'f',3));
  connect(list,&QListWidget::currentRowChanged,&dialog,[&](int i){if(i>=0 && i<hits.size())setSelection({hits[i].a,hits[i].b});});
  layout->addWidget(new QLabel("ตรวจระหว่างชิ้นตันที่มองเห็นเท่านั้น รวมจุดซ้อนที่ตั้งใจไว้ เช่น พุกกับคาน"));
  dialog.resize(600,350);dialog.exec();
}

void MainWindow::exportWorkbook(){
  QDialog dlg(this);dlg.setWindowTitle("Excel · รายการผลิตทั้งงาน");
  auto layout=new QVBoxLayout(&dlg);
  auto form=new QFormLayout;layout->addLayout(form);
  auto stock=numberBox(form,"ความยาวเส้นมาตรฐาน",6000,1);
  auto kerf=numberBox(form,"ความหนาใบตัดระหว่างชิ้น",3,0,100);
  layout->addWidget(new QLabel("รวมรายการตัด จัดเส้น กระจกผนัง อุปกรณ์ รูและบาก ตรวจฉาก และจุดต่อ"));
  buttons(dlg,layout,"ส่งออก");
  if(dlg.exec()!=QDialog::Accepted)return;
  QString path=QFileDialog::getSaveFileName(this,"รายการผลิต","ChangCAD.xlsx","Excel (*.xlsx)");
  if(path.isEmpty())return;
  if(!path.endsWith(".xlsx",Qt::CaseInsensitive))path+=".xlsx";
  QString error;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  bool ok=Workshop::workbook(model,path,stock->value(),kerf->value(),error);
  QApplication::restoreOverrideCursor();
  if(ok)toast("บันทึก Excel แล้ว");
  else QMessageBox::warning(this,"Excel",error);
}
