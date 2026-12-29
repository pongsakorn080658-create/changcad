#include <QPolygonF>
#include "Workshop.h"
#include "Alu.h"
#include "Build.h"
#include <QDateTime>
#include <QSaveFile>
#include <QTextStream>
#include <QUuid>
#include <QVariant>
#include <QtEndian>

namespace {
// Store-only ZIP for the Office Open XML parts. No external runtime or Office installation.
struct Package {
  QByteArray bytes, directory;
  quint16 count=0;
  static QByteArray number(quint32 v,int size=4) {
    quint32 n=qToLittleEndian(v);
    return QByteArray(reinterpret_cast<const char*>(&n),size);
  }
  void add(QByteArray name,const QString& xml) {
    const auto data=xml.toUtf8();
    quint32 crc=0xffffffffu;
    for(unsigned char b:data){
      crc^=b;
      for(int bit=0;bit<8;++bit) crc=(crc>>1)^((crc&1)?0xedb88320u:0u);
    }
    auto fields=number(20,2)+number(0)+number(0,2)+number(33,2)+number(~crc)+number(data.size())+
                number(data.size())+number(name.size(),2)+number(0,2);
    directory+=number(0x02014b50)+number(20,2)+fields+QByteArray(10,0)+number(bytes.size())+name;
    bytes+=number(0x04034b50)+fields+name+data;
    ++count;
  }
  QByteArray finish() const {
    return bytes+directory+number(0x06054b50)+number(0)+number(count,2)+number(count,2)+
           number(directory.size())+number(bytes.size())+number(0,2);
  }
};
struct Sheet {
  QString name,xml;
  void row(std::initializer_list<QVariant> cells) {
    xml+="<row>";
    for(const auto& v:cells) {
      if(v.typeId()==QMetaType::QString)
        xml+="<c t=\"inlineStr\"><is><t>"+v.toString().toHtmlEscaped()+"</t></is></c>";
      else xml+="<c><v>"+v.toString()+"</v></c>";
    }
    xml+="</row>";
  }
};
QString guid() {
  static const char alphabet[]="0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
  QString s;
  unsigned bits=0;
  int n=4;
  for(unsigned char b:QUuid::createUuid().toRfc4122()) {
    bits=(bits<<8)|b; n+=8;
    while(n>=6){ n-=6; s+=QLatin1Char(alphabet[(bits>>n)&63]); }
  }
  return "'"+s+"'";
}
QString real(double v) {
  auto s=QString::number(v,'g',15).toUpper();
  if(!s.contains('.')) s.insert(s.contains('E')?s.indexOf('E'):s.size(),'.');
  return s;
}
QString stepName(const QString& s) {
  if(s.isEmpty()) return "'Part'";
  QString hex;
  for(auto ch:s) hex+=QString::number(ch.unicode(),16).rightJustified(4,'0');
  return "'\\X2\\"+hex.toUpper()+"\\X0\\'";
}
}

bool Workshop::workbook(const Model& m,const QString& path,double stock,double kerf,QString& error) {
  if(stock<=0 || kerf<0){error="ตรวจความยาวสต็อกและใบตัด";return false;}
  Sheet cuts{"รายการตัด",{}}, bars{"จัดเส้น",{}}, glass{"กระจก",{}}, hw{"อุปกรณ์",{}}, holes{"รูและบาก",{}}, checks{"ตรวจฉาก",{}};
  cuts.row({"เบอร์","หน้าตัด","ยาว มม.","มุมต้น °","มุมปลาย °","จำนวน","กก. รวม","ที่มา"});
  holes.row({"เบอร์","หน้า","จากต้น มม.","เยื้อง","Ø","กว้าง","สูง","สล็อต","แนวสล็อต"});
  const auto pieces=Alu::pieces(m);
  for(const auto& p:pieces) {
    cuts.row({p.mark,p.sec,p.len,p.angA,p.angB,p.qty,p.len*p.qty*p.kgm/1000,p.from.join(", ")});
    for(const auto& h:p.holes) holes.row({p.mark,h.face,h.at,h.off,h.dia,h.w,h.h,h.slot,h.slotAlong?"ตามยาว":"ขวาง"});
  }
  bars.row({"เส้น","หน้าตัด","สต็อก มม.","ใบตัด มม.","เบอร์ × ความยาว","เหลือ มม.","สถานะ"});
  int index=0;
  for(const auto& b:Alu::barPlan(pieces,stock,kerf)){
    QStringList parts;
    for(const auto& cut:b.cuts) parts<<cut.first+" × "+QString::number(cut.second,'f',2);
    bars.row({++index,b.sec,b.stock,kerf,parts.join(" / "),b.left,b.left<0?"เกินสต็อก":"พอดีสต็อก"});
  }
  hw.row({"หมวด","รายการ","สเปก","จำนวน","หน่วย","ที่มา"});
  for(const auto& h:Alu::hardware(m)) hw.row({h.group,h.item,h.spec,h.qty,h.unit,h.from});
  glass.row({"ผนัง","ด้าน","ช่อง","สเปก","กว้างกรอบ มม.","สูงกรอบ มม.","พื้นที่ ตร.ม.","จุด s,z มม."});
  checks.row({"ผนัง","ด้าน","แนวเสา","ระดับ","ท่า","ซ้าย","ขวา","เลื่อนทั้งตัว มม.","ข้อสังเกต"});
  QHash<int,QString> names;
  for(const auto& body:m.bodies) names.insert(body.id,body.name);
  Sheet joints{"จุดต่อ",{}};
  joints.row({"ชนิด","ชิ้นหลัก","ชิ้นร่วม / น็อต","กว้าง มม.","สูง มม.","หนา / ขนาดเชื่อม มม.","ยาวแนวเชื่อม มม.","จำนวนรู","Ø รู มม."});
  const QStringList welds{"ยังไม่ระบุ","มุม","ชน","ปลั๊ก"};
  for(const auto& f:m.feats) {
    if(f.off || !f.err.isEmpty())continue;
    if(f.type==FT::Weld)
      joints.row({"เชื่อม"+welds.value(int(f.p("weldType"))),names.value(f.body),names.value(f.src),"","",f.p("weldSize"),f.p("weldLength"),"",""});
    if(f.type==FT::Plate && m.shape.contains(f.body))
      joints.row({"เพลท",names.value(f.body),f.p("bolts",1)>.5?names.value(f.body2):QString(),f.p("w",300),f.p("h",300),f.p("t",12),"",
                  int(f.p("nx",2))*int(f.p("ny",2)),f.p("bd",16)+2});
  }
  for(const auto& f:m.feats) if(!f.off && f.type==FT::Curtain && names.contains(f.body) && m.shape.contains(f.body)) {
    const auto c=Build::curtainLayout(f,m);
    const auto name=names.value(f.body);
    for(const auto& p:c.panes()) {
      if(p.sz.size()<3) continue;
      double area=0;
      QStringList corners;
      for(int k=0;k<p.sz.size();++k){
        auto a=p.sz[k], b=p.sz[(k+1)%p.sz.size()];
        area+=a.x()*b.y()-a.y()*b.x();
        corners<<QString("%1,%2").arg(a.x(),0,'f',2).arg(a.y(),0,'f',2);
      }
      auto rect=QPolygonF(p.sz).boundingRect();
      glass.row({name,p.side+1,p.bay+1,p.glass.label(),rect.width(),rect.height(),std::abs(area)/2e6,corners.join(" | ")});
    }
    if(f.p("br",1)<.5 || c.unit) continue;
    for(int side=0;side<c.sides.size();++side)
      for(int k=0;k<c.sides[side].pos.size();++k)
        for(const auto& b:c.bracketsAt(side,k)) {
          if(!b.left && !b.right) continue;
          QStringList warnings;
          if(b.miss) warnings<<"ตรวจแนวน็อต";
          if(b.hitsTr) warnings<<"ชนทรานซัม";
          if(!b.lying && b.slide!=0) warnings<<"ตรวจหน้าแนบคานและพุก";
          checks.row({name,side+1,k+1,b.lv+1,b.lying?"นอน":"ตั้ง",int(b.left),int(b.right),b.lying?b.dy:b.slide,warnings.join(" / ")});
        }
  }
  Package zip;
  const QString ns="http://schemas.openxmlformats.org/spreadsheetml/2006/main";
  const QString rel="http://schemas.openxmlformats.org/officeDocument/2006/relationships";
  const QString start="<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">";
  zip.add("_rels/.rels",start+"<Relationship Id=\"rId1\" Type=\""+rel+"/officeDocument\" Target=\"xl/workbook.xml\"/></Relationships>");
  QString types=R"(<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>)";
  QString book="<workbook xmlns=\""+ns+"\" xmlns:r=\""+rel+"\"><sheets>",rels=start;
  int i=0;
  for(auto sheet:{&cuts,&bars,&glass,&hw,&holes,&checks,&joints}){
    QString id=QString::number(++i), file="worksheets/sheet"+id+".xml";
    types+="<Override PartName=\"/xl/"+file+"\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml\"/>";
    book+="<sheet name=\""+sheet->name+"\" sheetId=\""+id+"\" r:id=\"rId"+id+"\"/>";
    rels+="<Relationship Id=\"rId"+id+"\" Type=\""+rel+"/worksheet\" Target=\""+file+"\"/>";
    zip.add("xl/"+file.toUtf8(),"<worksheet xmlns=\""+ns+"\"><sheetViews><sheetView workbookViewId=\"0\"><pane ySplit=\"1\" topLeftCell=\"A2\" activePane=\"bottomLeft\" state=\"frozen\"/></sheetView></sheetViews><cols><col min=\"1\" max=\"9\" width=\"23\" customWidth=\"1\"/></cols><sheetData>"+sheet->xml+"</sheetData></worksheet>");
  }
  zip.add("[Content_Types].xml",types+"</Types>");
  zip.add("xl/workbook.xml",book+"</sheets></workbook>");
  zip.add("xl/_rels/workbook.xml.rels",rels+"</Relationships>");
  QSaveFile out(path);
  auto data=zip.finish();
  if(out.open(QIODevice::WriteOnly) && out.write(data)==data.size() && out.commit()) return true;
  error=out.errorString();return false;
}

bool Workshop::ifc(const QString& path,const QVector<MeshImport::Mesh>& parts,const QStringList& classes,QString* error) {
  QSaveFile f(path);
  if(!f.open(QIODevice::WriteOnly)){if(error)*error=f.errorString();return false;}
  QTextStream s(&f);
  s<<"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');\n"
     "FILE_NAME('ChangCAD.ifc','"<<QDateTime::currentDateTimeUtc().toString(Qt::ISODate)<<"',('ChangCAD'),('ChangCAD'),'ChangCAD 2.5','ChangCAD','');\n"
     "FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n"
     "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n"
     "#3=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,0.00001,#2,$);\n"
     "#4=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);\n#5=IFCUNITASSIGNMENT((#4));\n"
     "#6=IFCPROJECT("<<guid()<<",$,'ChangCAD',$,$,$,$,(#3),#5);\n"
     "#7=IFCLOCALPLACEMENT($,#2);\n#8=IFCBUILDING("<<guid()<<",$,'Building',$,$,#7,$,$,.ELEMENT.,$,$,$);\n"
     "#9=IFCRELAGGREGATES("<<guid()<<",$,$,$,#6,(#8));\n"
     "#10=IFCBUILDINGSTOREY("<<guid()<<",$,'Level 0',$,$,#7,$,$,.ELEMENT.,0.);\n"
     "#11=IFCRELAGGREGATES("<<guid()<<",$,$,$,#8,(#10));\n";
  QStringList elements;
  int next=12;
  for(int i=0;i<parts.size();++i){
    const auto& p=parts[i];
    int k=next;next+=8;
    s<<"#"<<k<<"=IFCCARTESIANPOINTLIST3D((";
    bool first=true;
    for(const auto& v:p.pts){
      if(!first)s<<",";
      first=false;
      s<<"("<<real(v.X())<<","<<real(v.Y())<<","<<real(v.Z())<<")";
    }
    s<<"));\n#"<<k+1<<"=IFCTRIANGULATEDFACESET(#"<<k<<",$,$,(";
    first=true;
    for(const auto& t:p.tris){
      if(!first)s<<",";
      first=false;
      s<<"("<<t[0]+1<<","<<t[1]+1<<","<<t[2]+1<<")";
    }
    s<<"),$);\n#"<<k+2<<"=IFCSHAPEREPRESENTATION(#3,'Body','Tessellation',(#"<<k+1<<"));\n"
      <<"#"<<k+3<<"=IFCPRODUCTDEFINITIONSHAPE($,$,(#"<<k+2<<"));\n"
      <<"#"<<k+4<<"="<<classes.value(i,"IFCBUILDINGELEMENTPROXY")<<"("<<guid()<<",$,"<<stepName(p.name)<<",$,$,#7,#"<<k+3<<",$,.NOTDEFINED.);\n";
    elements<<"#"+QString::number(k+4);
    QColor c=p.color.isValid()?p.color:QColor(180,185,190);
    s<<"#"<<k+5<<"=IFCCOLOURRGB($,"<<real(c.redF())<<","<<real(c.greenF())<<","<<real(c.blueF())<<");\n"
      <<"#"<<k+6<<"=IFCSURFACESTYLESHADING(#"<<k+5<<","<<real(1-c.alphaF())<<");\n"
      <<"#"<<k+7<<"=IFCSURFACESTYLE($,.BOTH.,(#"<<k+6<<"));\n"
      <<"#"<<next++<<"=IFCSTYLEDITEM(#"<<k+1<<",(#"<<k+7<<"),$);\n";
  }
  s<<"#"<<next<<"=IFCRELCONTAINEDINSPATIALSTRUCTURE("<<guid()<<",$,$,$,("<<elements.join(",")<<"),#10);\nENDSEC;\nEND-ISO-10303-21;\n";
  s.flush();
  if(s.status()==QTextStream::Ok && f.commit()) return true;
  if(error)*error=f.errorString();
  return false;
}
