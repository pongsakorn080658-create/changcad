#include "Workshop.h"
#include "Alu.h"
#include "Build.h"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Bnd_Box.hxx>
#include <gp_Lin.hxx>
#include <QSet>
#include <algorithm>

namespace Workshop {
bool edit(Model& m, const QVector<int>& ids, const Change& c, QString& err) {
  QMap<int,Feature> changes;
  for (int id : ids) {
    if (id == c.target) continue;
    const auto a=Alu::axisOf(m,id);
    if (!a.ok || a.closed || a.path.size()!=2) {
      err=QString("ชิ้น %1 ต้องเป็นเสา คาน หรือโปรไฟล์แนวตรงช่วงเดียว").arg(id);
      return false;
    }
    double len=a.segLen(0), left=c.start, right=c.end;
    if (c.target) {
      if (!m.shape.contains(c.target)) {err="ไม่มีผิวเป้าหมาย"; return false;}
      const int fixed=c.anchor==1 ? 1 : 0;
      const gp_Pnt p=a.path[fixed];
      try {
        IntCurvesFace_ShapeIntersector inter;
        inter.Load(m.shape[c.target],1e-6);
        inter.Perform(gp_Lin(p,gp_Dir(gp_Vec(p,a.path[1-fixed]))),0.001,1e7);
        double distance=1e8;
        if (inter.IsDone())
          for(int i=1;i<=inter.NbPnt();++i) distance=std::min(distance,inter.WParameter(i));
        if(distance>=1e8) {err=QString("แนวแกนชิ้น %1 ไม่ตัดผิวเป้าหมาย ลองสลับจุดตรึง").arg(id);return false;}
        left=fixed ? distance-c.clearance-len : 0;
        right=fixed ? 0 : distance-c.clearance-len;
      } catch(Standard_Failure&) {err="คำนวณจุดตัดไม่สำเร็จ";return false;}
    } else if(c.length>0) {
      const double share=c.anchor==2 ? .5 : c.anchor;
      left=(c.length-len)*share;
      right=(c.length-len)*(1-share);
    }
    Feature f;
    int index=-1;
    if(!Alu::stretchPlan(m,id,1,len+left+right,index,f,&err)) return false;
    if(f.s("kind")=="arm" || f.s("kind")=="reinf" || f.p3.size()!=2) {err="ใช้แผงเฉพาะสำหรับขาเหล็กและเหล็กเสริม";return false;}
    const gp_Vec direction=gp_Vec(f.p3[0],f.p3[1]).Normalized();
    for(auto& p:f.p3) p.Translate(-direction*left);
    if(!c.section.isEmpty()) f.S["sec"]=c.section;
    if(c.rotate) f.P["roll"]=c.roll;
    changes[index]=f;
  }
  if(changes.isEmpty()){err="เลือกชิ้นงานก่อน";return false;}
  for(auto it=changes.cbegin();it!=changes.cend();++it) m.feats[it.key()]=it.value();
  return true;
}

static bool beamFor(const Model& m,int id,int before,Alu::Axis& a) {
  if(!m.shape.contains(id)) return false;
  a=Alu::axisOf(m,id,before);
  return a.ok && !a.closed && a.path.size()==2 && a.segLen(0)>1;
}

bool follow(Feature& f,const Model& m,int before) {
  Alu::Axis a;
  if(!beamFor(m,int(f.p("supportBody")),before,a)) return false;
  if(f.type==FT::Plate) {
    const bool end=f.p("supportEnd")>.5;
    f.pl.o=a.path[end].Translated(gp_Vec(a.xs[0])*a.env.center().x()+gp_Vec(a.ys[0])*a.env.center().y());
    f.pl.n=end?a.d[0]:a.d[0].Reversed();
    f.pl.x=a.xs[0];
    return true;
  }
  if(f.type!=FT::Curtain || f.pts.size()!=2 || std::abs(a.d[0].Z())>1e-6) return false;
  const bool reverse=f.p("supportFlip")>.5;
  const gp_Pnt start=a.path[reverse], finish=a.path[!reverse];
  const gp_Vec x=gp_Vec(start,finish).Normalized(), y=gp_Vec(0,0,1).Crossed(x);
  if(start.Distance(finish)+f.p("supportB")-f.p("supportA")<1) return false;
  f.pl.o.SetZ(start.Z()+f.p("supportZ"));
  const gp_Vec offset=y*f.p("supportY");
  f.pts={f.pl.uv(start.Translated(offset+x*f.p("supportA"))),
         f.pl.uv(finish.Translated(offset+x*f.p("supportB")))};
  return true;
}

// Keep the number and order of bays so pane, vent and bracket assignments survive.
bool mullion(Feature& wall,const Model& model,int side,int index,double position,bool equal) {
  const auto layout=Build::curtainLayout(wall,model);
  if(side<0 || side>=layout.sides.size()) return false;
  auto points=layout.sides[side].pos;
  if(index<=0 || index+1>=points.size()) return false;
  if(equal) {
    for(int k=1;k+1<points.size();++k)
      points[k]=points.first()+(points.last()-points.first())*k/(points.size()-1);
  } else points[index]=position;
  for(int k=1;k<points.size();++k){
    if(points[k]-points[k-1]<=layout.wM+20) return false;
    for(const auto& sub:layout.subs) if(sub.side==side){
      const double previous=layout.sides[side].pos[k];
      if((sub.s-previous)*(sub.s-points[k])<=0 || std::abs(sub.s-points[k])<layout.wM+20) return false;
    }
  }
  Feature trial=wall;
  const QString key=QString::number(side);
  for(QString field: {QString("ma"),QString("mx")}) {
    QStringList keep;
    for(auto item:wall.s(field).split(';',Qt::SkipEmptyParts))
      if(item.section('|',0,0).toInt()!=side) keep<<item;
    if(!equal && field=="ma")
      for(int k=1;k+1<points.size();++k) keep<<key+"|"+QString::number(points[k],'f',4);
    if(keep.isEmpty())trial.S.remove(field);
    else trial.S[field]=keep.join(';');
  }
  trial.P["nb."+key]=equal?points.size()-1:1;
  trial.P["lay."+key]=0;
  trial.P["first."+key]=trial.P["last."+key]=0;
  const auto check=Build::curtainLayout(trial,model);
  if(check.sides.size()<=side || check.sides[side].pos.size()!=points.size()) return false;
  for(int k=0;k<points.size();++k) if(std::abs(check.sides[side].pos[k]-points[k])>.001)return false;
  wall=trial;
  return true;
}

bool bindWall(Model& m,int wall,int beam,QString& err) {
  for(int i=0;i<m.feats.size();++i){
    auto& f=m.feats[i];
    if(f.type!=FT::Curtain || f.off || (wall!=f.body && wall!=f.body2 && wall!=f.body3)) continue;
    if(!beam){f.P.remove("supportBody");return true;}
    Alu::Axis a;
    if(f.pts.size()!=2 || f.pl.n.Z()<.999999 || !beamFor(m,beam,i,a) || std::abs(a.d[0].Z())>1e-6) break;
    auto point=[&](int k){return f.pl.at(f.pts[k].x(),f.pts[k].y());};
    const gp_Vec d(point(0),point(1));
    if(d.Magnitude()<1 || !d.IsParallel(gp_Vec(a.d[0]),1e-6)) break;
    const bool flip=d.Dot(gp_Vec(a.d[0]))<0;
    const gp_Vec x=d.Normalized(), y=gp_Vec(0,0,1).Crossed(x);
    const gp_Vec da(a.path[flip],point(0)),db(a.path[!flip],point(1));
    f.P["supportBody"]=beam; f.P["supportFlip"]=flip;
    f.P["supportA"]=da.Dot(x); f.P["supportB"]=db.Dot(x);
    f.P["supportY"]=da.Dot(y); f.P["supportZ"]=da.Z();
    return true;
  }
  err="เลือกผนังตรงกับคานแนวนอนขนานกัน โดยสร้างคานก่อนผนัง";return false;
}

bool plate(Model& m,int id,int end,double rim,double thickness,double diameter,QString& err) {
  Alu::Axis a;
  if(!beamFor(m,id,m.feats.size(),a) || rim<diameter*2 || thickness<=0 || diameter<1 || end<0 || end>1) {
    err="เลือกท่อนตรง และเผื่อขอบอย่างน้อยสองเท่าของเส้นผ่านศูนย์กลาง"; return false;
  }
  Feature f;
  f.type=FT::Plate; f.id=m.newId();
  f.P["supportBody"]=id; f.P["supportEnd"]=end;
  f.P["w"]=a.env.width()+2*rim; f.P["h"]=a.env.height()+2*rim;
  f.P["t"]=thickness; f.P["e"]=rim/2; f.P["bd"]=diameter;
  f.P["bl"]=thickness+diameter*3;
  if(!follow(f,m,m.feats.size())) return false;
  f.body=m.addBody("เพลทปลาย · "+m.body(id)->name,"steel_galv");
  f.body2=m.addBody("น็อตเพลท · "+m.body(id)->name,"steel_galv");
  m.feats.push_back(f);
  return true;
}

QVector<Clash> clashes(const Model& m,const QVector<int>& ids,int& failed,const std::function<bool(int,int)>& progress) {
  struct Entry {int id; Bnd_Box box;};
  QVector<Entry> boxes;
  QSet<int> selected(ids.begin(),ids.end());
  failed=0;
  for(const Body& b:m.bodies) {
    if(!m.bodyShown(b) || !m.shape.contains(b.id) || (!selected.isEmpty() && !selected.contains(b.id))) continue;
    Bnd_Box box;
    BRepBndLib::Add(m.shape[b.id],box);
    if(!box.IsVoid()) boxes.push_back({b.id,box});
  }
  std::sort(boxes.begin(),boxes.end(),[](const Entry& a,const Entry& b){return a.box.CornerMin().X()<b.box.CornerMin().X();});
  QVector<Clash> out;
  for(int i=0;i<boxes.size();++i) {
    const auto& a=boxes[i];
    if(progress && !progress(i,boxes.size())) {failed=-1; return {};}
    for(int j=i+1;j<boxes.size();++j) {
      const auto& b=boxes[j];
      if(b.box.CornerMin().X()>a.box.CornerMax().X()) break;
      if(a.box.IsOut(b.box)) continue;
      try {
        BRepAlgoAPI_Common op(m.shape[a.id],m.shape[b.id]);
        if(!op.IsDone() || op.HasErrors()) {++failed;continue;}
        GProp_GProps g;
        BRepGProp::VolumeProperties(op.Shape(),g,true);
        if(std::abs(g.Mass())>.001) out.push_back({a.id,b.id,std::abs(g.Mass())});
      } catch(Standard_Failure&){++failed;}
    }
  }
  return out;
}
}
