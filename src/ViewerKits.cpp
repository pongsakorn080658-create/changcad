// ChangCAD - viewer tools for the ready-made kits: stairs and spiral stairs, door / window sets put into a wall,
// composite cladding round a part, aluminium notches and drilled holes.
#include "Viewer.h"
#include "Alu.h"
#include "Build.h"
#include "Kits.h"
#include "ViewerPrs.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <gp_Ax3.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Compound.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <QApplication>
#include <cmath>

namespace {
QString n0(double v) { return QString::number(v, 'f', v == std::floor(v) ? 0 : 1); }
}  // namespace

bool Viewer::kitTool() const {
  switch (cur) {
    case Tool::Stair:
    case Tool::Spiral:
    case Tool::DoorWin:
    case Tool::Clad:
    case Tool::Notch:
    case Tool::Drill:
    case Tool::Corner:
    case Tool::Stretch:
    case Tool::Section:
    case Tool::Roof:
    case Tool::Reinf:
    case Tool::Arm:
    case Tool::CutAround:
    case Tool::Angle:
    case Tool::Divide: return true;
    default: return false;
  }
}

Feature Viewer::stairFeature(const gp_Pnt& o, const gp_Dir& d) const {
  Feature f;
  f.type = FT::Stair;
  f.pl.o = o;
  f.pl.n = gp_Dir(0, 0, 1);
  f.pl.x = d;
  const bool sp = cur == Tool::Spiral;
  const QString pre = sp ? "sp." : "st.";
  f.P["kind"] = sp ? 3 : tp.value("st.kind", 2);
  for (const char* k : {"H", "rh", "turn", "par", "hp", "style"}) f.P[k] = tp.value(pre + k);
  if (sp) {
    for (const char* k : {"R", "rp", "sweep", "land"}) f.P[k] = tp.value(pre + k);
  } else {
    for (const char* k : {"w", "g", "t", "gap", "pt"}) f.P[k] = tp.value(pre + k);
  }
  return f;
}

// a roof on the rectangle with corners a and b (turned by roof.rot round a)
Feature Viewer::roofFeature(const gp_Pnt& a, const gp_Pnt& b) const {
  Feature f;
  f.type = FT::Roof;
  const double r = tp.value("roof.rot") * M_PI / 180;
  const gp_Dir X(std::cos(r), std::sin(r), 0), Y(-std::sin(r), std::cos(r), 0);
  const gp_Vec d(a, b);
  const double w = d.Dot(gp_Vec(X)), h = d.Dot(gp_Vec(Y));
  f.pl.o = a.Translated(gp_Vec(X) * std::min(0.0, w) + gp_Vec(Y) * std::min(0.0, h));
  f.pl.n = gp_Dir(0, 0, 1);
  f.pl.x = X;
  f.P["w"] = std::abs(w);
  f.P["d"] = std::abs(h);
  for (const char* k : {"kind", "sl", "ts", "pw", "ps", "oh", "og", "hd", "dir"}) f.P[k] = tp.value(QString("roof.") + k);
  for (const char* k : {"tc", "tw", "pu"}) f.S[k] = ts.value(QString("roof.") + k);
  return f;
}

// the face's extent in its own plane
static bool faceUV(const TopoDS_Face& face, const Plane3& pl, double& u0, double& u1, double& v0, double& v1) {
  u0 = v0 = 1e300;
  u1 = v1 = -1e300;
  for (TopExp_Explorer ex(face, TopAbs_VERTEX); ex.More(); ex.Next()) {
    QPointF q = pl.uv(BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())));
    u0 = std::min(u0, q.x()), u1 = std::max(u1, q.x()), v0 = std::min(v0, q.y()), v1 = std::max(v1, q.y());
  }
  return u1 > u0 && v1 > v0;
}

bool Viewer::kitPress(const Hit& h, const QPoint& pos) {
  switch (cur) {
    case Tool::Stair: {
      Plane3 pl = levelPlane(tp.value("st.z0"));
      gp_Pnt p = toolPoint(pos, pl);
      if (bpath.isEmpty()) {
        bpath = {p};
        bplane = pl;
        setStatus("คลิกจุดที่สอง = ทิศทางเดินขึ้นบันได (สแนปแนวแกนให้ · กด Shift ล็อคแนว)");
        return true;
      }
      gp_Vec d(bpath[0], p);
      d.SetZ(0);
      if (d.Magnitude() < 1) return true;
      Feature f = stairFeature(bpath[0], gp_Dir(d));
      bpath.clear();
      clearPreview();
      emit commit(f);
      setStatus("วางบันไดแล้ว · คลิกจุดเริ่มบันไดตัวต่อไปได้ · แก้ค่าทั้งหมดในแผงค่าทางขวา");
      return true;
    }
    case Tool::Roof: {
      Plane3 pl = levelPlane(tp.value("roof.z"));
      gp_Pnt p = toolPoint(pos, pl);
      if (bpath.isEmpty()) {
        bpath = {p};
        bplane = pl;
        setStatus("คลิกมุมตรงข้ามของหลังคา (ขอบนอกผนัง / แนวคาน) · Esc ยกเลิก");
        return true;
      }
      Feature f = roofFeature(bpath[0], p);
      if (f.p("w") < 500 || f.p("d") < 500) {
        setStatus("หลังคาเล็กเกินไป · คลิกมุมตรงข้ามให้ห่างกว่า 500 มม.");
        return true;
      }
      bpath.clear();
      clearPreview();
      QVector<Feature> fs{f};
      if (tp.value("roof.gut") > 0.5)
        for (Feature g : Build::roofGutters(f, *model)) {
          for (const char* k : {"gw", "gd", "bs"}) g.P[k] = tp.value(QString("roof.") + k);
          fs.push_back(g);
        }
      emit commitMany(fs, fs.size() > 1 ? QString("หลังคาโครงถัก + แป + แผ่นหลังคา + รางน้ำ") : QString("หลังคาโครงถัก + แป + แผ่นหลังคา"));
      setStatus("วางหลังคาแล้ว · คลิกหลังคาเพื่อแก้ความลาด ระยะโครงถัก ระยะแป ชายคา ได้ในแผงค่า");
      return true;
    }
    case Tool::Spiral: {
      gp_Pnt p = toolPoint(pos, levelPlane(tp.value("sp.z0")));
      const double a = tp.value("sp.rot") * M_PI / 180;
      emit commit(stairFeature(p, gp_Dir(std::cos(a), std::sin(a), 0)));
      setStatus("วางบันไดวนแล้ว · คลิกจุดศูนย์กลางต่อไปได้");
      return true;
    }
    case Tool::DoorWin: {
      Plane3 pl;
      if (!h.body || h.k != Hit::Face || !Model::facePlane(h.face, pl) || std::abs(pl.n.Z()) > 0.3 || !model->shape.contains(h.body)) {
        setStatus("คลิกบนผิวผนังด้านตั้ง ตรงที่จะใส่ประตู/หน้าต่าง");
        return true;
      }
      const TopoDS_Shape& wall = model->shape[h.body];
      gp_Pnt p = h.hasP ? h.p : Model::faceRef(h.face).c;
      SnapPt s;
      gp_Pnt q = toolPoint(pos, pl, &s);  // corner / middle snapping on the wall face
      if (s.k != SnapPt::None) p = q;
      Bnd_Box bb;
      BRepBndLib::Add(wall, bb);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      const int kind = int(tp.value("dw.kind"));
      Feature f;
      f.type = FT::Opening;
      f.src = h.body;
      f.pl.n = pl.n;
      f.pl.x = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(pl.n)));
      f.pl.o = gp_Pnt(p.X(), p.Y(), z0 + (Build::openingIsDoor(kind) ? 0 : tp.value("dw.sill")));
      f.P["kind"] = kind;
      for (const char* k : {"w", "h", "fw", "fd", "gl", "pos"}) f.P[k] = tp.value(QString("dw.") + k);
      if (Build::openingIsDoor(kind) && f.P["h"] < 1500) f.P["h"] = 2100;
      double wt = Build::thicknessAt(wall, p, pl.n);
      f.P["wt"] = wt > 1 && wt < 2000 ? wt : 200;
      emit commit(f);
      setStatus(QString("ใส่%1แล้ว (ผนังหนา %2 มม.) · คลิกตำแหน่งต่อไปได้").arg(Build::openingKinds().value(kind), n0(f.P["wt"])));
      return true;
    }
    case Tool::Clad: {
      if (!h.body) {
        setStatus("คลิกชิ้นที่จะหุ้มคอมโพสิต เช่น ผนังราวบันได เสา คาน");
        return true;
      }
      Feature f;
      f.type = FT::Clad;
      f.src = h.body;
      for (const char* k : {"t", "gap", "jw", "pw", "ph", "top", "bot"}) f.P[k] = tp.value(QString("clad.") + k);
      QApplication::setOverrideCursor(Qt::WaitCursor);
      emit commit(f);
      QApplication::restoreOverrideCursor();
      setStatus("หุ้มแล้ว · แก้ความหนา ระยะห่าง ร่องรอยต่อ ได้ในแผงค่า");
      return true;
    }
    case Tool::Notch:
    case Tool::Drill: {
      Plane3 pl;
      if (!h.body || h.k != Hit::Face || !Model::facePlane(h.face, pl)) {
        setStatus("คลิกบนหน้าเรียบของอลูมิเนียม/เหล็ก ที่จะ" + QString(cur == Tool::Notch ? "บาก" : "เจาะรู"));
        return true;
      }
      double u0, u1, v0, v1;
      if (!faceUV(h.face, pl, u0, u1, v0, v1)) return true;
      gp_Pnt p = h.hasP ? h.p : Model::faceRef(h.face).c;
      QPointF c = pl.uv(p);
      const bool alongU = (u1 - u0) >= (v1 - v0);
      // work in (s = along the part, r = across) and convert back
      const double s0 = alongU ? u0 : v0, s1 = alongU ? u1 : v1, r0 = alongU ? v0 : u0, r1 = alongU ? v1 : u1;
      const double cs = alongU ? c.x() : c.y(), cr = alongU ? c.y() : c.x();
      auto rect = [&](double sa, double sb, double ra, double rb) {
        SkShape r;
        r.t = "rect";
        r.v[0] = alongU ? sa : ra;
        r.v[1] = alongU ? ra : sa;
        r.v[2] = alongU ? sb - sa : rb - ra;
        r.v[3] = alongU ? rb - ra : sb - sa;
        return r;
      };
      auto circ = [&](double s, double r, double rad) {
        SkShape k;
        k.t = "circle";
        k.v[0] = alongU ? s : r;
        k.v[1] = alongU ? r : s;
        k.v[2] = rad;
        return k;
      };
      Feature base;
      base.type = FT::Cut;
      base.pl = pl;
      QString what;
      if (cur == Tool::Notch) {
        const double L = std::min(tp.value("notch.l"), (s1 - s0) * 0.9), W = tp.value("notch.w");
        const double ra = W > 0 ? cr - W / 2 : r0 - 1, rb = W > 0 ? cr + W / 2 : r1 + 1;
        const bool nearStart = cs - s0 < s1 - cs, both = tp.value("notch.both") > 0.5;
        if (both || nearStart) base.shapes.push_back(rect(s0 - 1, s0 + L, ra, rb));
        if (both || !nearStart) base.shapes.push_back(rect(s1 - L, s1 + 1, ra, rb));
        base.P["depth"] = tp.value("notch.d");
        what = QString("บาก %1×%2 ลึก %3").arg(n0(L), W > 0 ? n0(W) : QString("เต็มหน้า"), n0(tp.value("notch.d")));
      } else {
        const double rad = tp.value("drill.d") / 2, e = tp.value("drill.e"), sp = std::max(10.0, tp.value("drill.s"));
        const double r = tp.value("drill.mid", 1) > 0.5 ? (r0 + r1) / 2 : cr;
        if (tp.value("drill.mode") > 0.5) {
          base.shapes.push_back(circ(cs, r, rad));
        } else {
          for (double s = s0 + e; s <= s1 - e + 1e-6; s += sp) base.shapes.push_back(circ(s, r, rad));
          if (base.shapes.isEmpty()) base.shapes.push_back(circ((s0 + s1) / 2, r, rad));
        }
        base.P["depth"] = tp.value("drill.depth");
        what = QString("เจาะรู Ø%1 %2 รู").arg(n0(rad * 2)).arg(base.shapes.size());
      }
      QString err;
      QVector<Feature> fs = Build::cutPlan(*model, base, h.body, {h.body}, 0.5, &err);
      if (fs.isEmpty()) {
        setStatus(err.isEmpty() ? QString("ทำไม่ได้ตรงนี้") : err);
        return true;
      }
      emit commit(fs[0]);
      setStatus(what + " แล้ว · คลิกชิ้นต่อไปได้");
      return true;
    }
    case Tool::Corner: {
      if (!h.body) return false;
      if (!Alu::axisOf(*model, h.body).ok) {
        setStatus("ชิ้นนี้ต่อมุมไม่ได้ · ต่อมุมได้เฉพาะโปรไฟล์อลูมิเนียม / เหล็กที่วางเป็นท่อน");
        return true;
      }
      if (!weldFirst) {
        weldFirst = h.body;
        showAsmPick(model->shape.value(h.body));
        setStatus("ต่อไป: คลิกชิ้นที่มาชน (ชิ้นที่จะถูกตัดหัว)");
        return true;
      }
      if (h.body == weldFirst) return true;
      Feature f;
      f.type = FT::Corner;
      f.P["a"] = weldFirst;
      f.P["b"] = h.body;
      f.S["kind"] = Alu::cornerKindKey(int(tp.value("cor.kind")));
      f.P["cleat"] = tp.value("cor.cleat");
      weldFirst = 0;
      clearPicks();
      Alu::CornerGeo g = Alu::cornerGeo(*model, f, model->feats.size());
      if (!g.ok) {
        setStatus(g.err.isEmpty() ? QString("สองชิ้นนี้ไม่ได้มาชนกัน") : g.err);
        return true;
      }
      QApplication::setOverrideCursor(Qt::WaitCursor);
      emit commit(f);
      QApplication::restoreOverrideCursor();
      setStatus(QString("ต่อมุมแล้ว: ตัด %1° / %2°%3 · คลิกคู่ต่อไปได้")
                    .arg(n0(g.cutA.kind ? g.cutA.angle : 90), n0(g.cutB.kind ? g.cutB.angle : 90),
                         g.cleats ? QString(" · ฉากยึด %1 ตัว สกรู %2 ตัว").arg(g.cleats).arg(g.screws) : QString()));
      return true;
    }
    case Tool::Arm: {
      if (bpath.isEmpty()) {
        // where the arm starts: a corner / end / middle of the frame, else the point clicked on a part
        const Plane3 pl = levelPlane(0);
        const SnapPt sn = snapAt(pos, &pl, nullptr);
        gp_Pnt p;
        if (realSnap(sn)) p = sn.p;
        else if (h.hasP) p = h.p;
        else p = toolPoint(pos, pl);
        bpath = {p};
        bplane = pl;
        setStatus("คลิกหน้าผนัง / เสา / คาน ที่จะยึด · ขาเหล็กวิ่งตั้งฉากเข้าหน้านั้น · Esc ยกเลิก");
        return true;
      }
      Feature f;
      if (!armFeature(h, f)) {
        setStatus("คลิกบนหน้าเรียบของผนัง เสา หรือคาน ที่อยู่ห่างจากจุดแรก");
        return true;
      }
      bpath.clear();
      clearPreview();
      QApplication::setOverrideCursor(Qt::WaitCursor);
      emit commit(f);
      QApplication::restoreOverrideCursor();
      setStatus(QString("ใส่ขาเหล็กยาว %1 มม. + ฉากยึด + พุกแล้ว · คลิกจุดบนโครงจุดต่อไปได้ · แก้ขนาด รู พุก ได้ที่แผงค่า")
                    .arg(n0(std::round(f.p3[0].Distance(f.p3[1])))));
      return true;
    }
    case Tool::CutAround:
      return cutAroundPress(h);
    case Tool::Angle: {
      // a stocked steel angle on the mullion clicked, held to the slab / beam behind it (a pair: one each side)
      double cs = 0, cz = 0;
      const int cfId = curtainHit(pos, cs, cz);
      const Feature* cw = cfId ? model->feat(cfId) : nullptr;
      if (!cw) {
        setStatus("คลิกที่เสา (มัลเลียน) ของผนังกระจก");
        return true;
      }
      const Build::CwLayout L = Build::curtainLayout(*cw, *model);
      int side = -1, line = -1;
      if (!Build::mullionAt(L, cs, side, line)) {
        setStatus("ไม่พบเสาตรงที่คลิก · คลิกที่ตัวเสา");
        return true;
      }
      const int mode = std::clamp(int(std::lround(tp.value("ang.mode"))), 0, 2);
      const QVector<Build::AngleSize>& sizes = Build::angleSizes();
      const Build::AngleSize sz = sizes.value(std::clamp(int(std::lround(tp.value("ang.size", 10))), 0, int(sizes.size()) - 1));
      double h = tp.value("ang.h", 200), az = cz, ay = L.dM - tp.value("ang.ov", 80);
      double sup = 0, face = 0;
      const bool found = Build::angleSupport(*model, *cw, side, line, mode, cz, sup, face);
      if (found) az = sup;
      if (mode == 2) ay = found ? face : L.dM + 50;
      else if (found) h = std::max(h, face + 80 - ay);  // long enough to sit 80 mm on the slab / beam
      Feature g;
      g.type = FT::Part;
      g.S["kind"] = "angle";
      g.S["acw"] = QString::number(cw->id);
      g.S["asz"] = sz.name;
      g.P["a"] = sz.a, g.P["b"] = sz.b, g.P["t"] = sz.t, g.P["h"] = std::round(h);
      g.P["aside"] = side, g.P["aline"] = line, g.P["amode"] = mode, g.P["az"] = std::round(az), g.P["ay"] = std::round(ay);
      g.P["arot"] = tp.value("ang.rot");
      g.P["mdrill"] = tp.value("ang.drill", 1) > 0.5 ? 1 : 0;
      g.P["mdd"] = tp.value("ang.mdd", 14);
      // holes: anchors through the leg on the support (slots to take up the slab edge), a bolt through the mullion
      const double ov = std::max(30.0, L.dM - ay);
      g.P["na"] = 1, g.P["da"] = 14, g.P["sa"] = 30, g.P["va"] = 0;
      g.P["nb"] = 1, g.P["db"] = 14, g.P["sb"] = 0;
      if (mode == 2) {
        g.P["ca"] = h / 2, g.P["cb"] = h / 2;
        g.P["eb"] = std::clamp(ay - L.dM / 2, sz.t + 9, std::max(sz.t + 9, sz.b - 9));
      } else {
        g.P["cb"] = std::min(ov / 2, h / 2);
        g.P["ca"] = std::clamp((std::max(face, L.dM) - ay + h) / 2, ov + 10, h - 10);
      }
      const int pair = int(std::lround(tp.value("ang.pair")));
      QVector<Feature> fs;
      for (int sg : {-1, 1}) {
        if (pair != 0 && pair != sg) continue;
        Feature q = g;
        q.P["aface"] = sg;
        const QString why = Build::angleOnMullion(*model, q);
        if (!why.isEmpty()) {
          setStatus(why);
          return true;
        }
        fs.push_back(q);
      }
      emit commitMany(fs, "ใส่เหล็กฉาก");
      QString warn;
      if (mode == 2 && ay - sz.b > L.dM - 10) warn = QString(" · ขา %1 สั้นไป ไม่ถึงเสา (หน้าพื้นห่าง %2) เลือกขนาดขาใหญ่ขึ้น").arg(sz.b).arg(ay - L.dM);
      setStatus(QString("ใส่เหล็กฉาก %1 ยาว %2 %3 %4%5 · คลิกเหล็กฉากเพื่อเลื่อน หมุน เปลี่ยนขนาด หรือทำซ้ำไปทุกเสาชนิดเดียวกันระดับเดียวกัน%6")
                    .arg(sz.name).arg(n0(std::round(h))).arg(fs.size() == 2 ? QString("คู่หนีบเสา") : QString("1 ตัว"))
                    .arg(QStringList{"บนพื้น/คาน", "ใต้คาน/พื้น", "ที่หน้าตั้งพื้น/คาน"}.value(mode))
                    .arg(found ? QString(" ที่ระดับ %1").arg(Build::levelText(az + Build::curtainBase(*cw))) : QString(" (ไม่พบพื้น/คานหลังเสา: วางที่จุดคลิก)"), warn));
      return true;
    }
    case Tool::Reinf: {
      // steel inside the chamber of a mullion / transom / aluminium profile, sized to it with a clearance
      Build::ReinfOpt o;
      o.kind = int(std::lround(tp.value("rf.kind")));
      o.clr = tp.value("rf.clr", 2);
      o.ft = tp.value("rf.ft", 10);
      o.spec = ts.value("rf.spec");
      Feature r;
      QString why;
      double cs = 0, cz = 0;
      bool ok = false;
      if (const int cf = curtainHit(pos, cs, cz)) ok = Build::curtainReinf(*model->feat(cf), *model, cs, cz, o, r, &why);
      else if (h.body) ok = Alu::memberReinf(*model, h.body, o, r, &why);
      else return false;
      if (!ok) {
        setStatus(why);
        return true;
      }
      emit commit(r);
      setStatus(QString("ใส่เหล็กเสริม %1 ใน%2 แล้ว · แก้หน้าตัด ตำแหน่ง ความยาว ได้ที่แผงค่า · คลิกชิ้นต่อไปได้").arg(r.s("sec"), r.s("in")));
      return true;
    }
    case Tool::Stretch: {
      if (strEnd >= 0) {
        const int b = strBody, e = strEnd;
        const double len = strLen;
        strBody = 0;
        strEnd = -1;
        clearPreview();
        clearPicks();
        clearSnap();
        if (std::abs(len - strLen0) < 0.05) {
          setStatus("ความยาวเท่าเดิม · คลิกใกล้ปลายชิ้นอื่นได้");
          return true;
        }
        if (e == 2) emit stretchFace(b, strP, strD, len - strLen0);
        else emit stretchMember(b, e, len);
        return true;
      }
      if (!h.body) return false;
      const Alu::Axis a = Alu::axisOf(*model, h.body);
      if (!a.ok || a.closed) {
        // a panel / sheet / wall / piece: the face clicked is pulled out (longer) or pushed in (shorter), the part
        // made again that size (flanges, folds, holes kept as they are, not scaled)
        Plane3 fp;
        if (h.k == Hit::Face && Model::facePlane(h.face, fp)) {
          gp_Pnt o;
          gp_Dir eye(0, 0, -1);
          ray(pos, o, eye);
          gp_Dir n = fp.n;
          if (n.Dot(eye) > 0) n.Reverse();
          strEnd = 2;
          strBody = h.body;
          strP = h.hasP ? h.p : fp.o;
          strD = n;
          strX = gp_Dir(n.Crossed(std::abs(n.Z()) < 0.9 ? gp_Dir(0, 0, 1) : gp_Dir(1, 0, 0)));
          strY = n.Crossed(strX);
          strEnv = QRectF(-40, -40, 80, 80);
          strLen0 = strLen = 0;
          showAsmPick(model->shape.value(h.body));
          setStatus("ดึงหน้านี้: เลื่อนเมาส์ออก = ยืด เข้า = หด แล้วคลิก (สแนปได้) · หรือพิมพ์ระยะ เช่น 200 / -150 แล้ว Enter · ชิ้นยืดจริง ไม่เสียสัดส่วน");
          return true;
        }
        setStatus(a.ok ? QString("กรอบที่ปิดรอบยืด/หดไม่ได้") : QString("คลิกที่หน้า / ขอบของชิ้นที่จะยืด"));
        return true;
      }
      const gp_Pnt at = h.hasP ? h.p : a.path.first();
      strEnd = at.Distance(a.path.first()) <= at.Distance(a.path.last()) ? 0 : 1;
      strBody = h.body;
      const int seg = strEnd == 0 ? 0 : a.segs() - 1;
      strP = strEnd == 0 ? a.path.first() : a.path.last();
      strD = strEnd == 0 ? gp_Dir(-gp_Vec(a.d[seg])) : a.d[seg];
      strX = a.xs[seg];
      strY = a.ys[seg];
      strEnv = a.env;
      strLen0 = 0;
      for (int i = 0; i < a.segs(); ++i) strLen0 += a.segLen(i);
      strLen = strLen0;
      showAsmPick(model->shape.value(h.body));
      setStatus(QString("ยาว %1 มม. · เลื่อนเมาส์แล้วคลิกจุดใหม่ (สแนปได้) หรือพิมพ์ความยาวใหม่ / +ยืด / -หด แล้ว Enter").arg(n0(strLen0)));
      return true;
    }
    case Tool::Section: {
      if (secStage == 1) {  // the depth along the face is chosen
        secStage = 0;
        clearPreview();
        clearSnap();
        // keep the inside of the part (behind the face), so the cut opens it towards you
        setCustomSection(gp_Pln(secPln.Location(), secPln.Axis().Direction().Reversed()), false);
        setStatus("ตัดแล้ว · คลิกหน้าอื่นเพื่อตัดใหม่ · 'กลับด้าน' ในแผงค่าถ้าอยากเห็นอีกฝั่ง · 'ปิดการตัด' เมื่อเสร็จ");
        return true;
      }
      if (secStage == 2) {  // the second point of a section line drawn on the ground
        const Plane3 lv = levelPlane(secA.Z());
        SnapPt s = snapAt(pos, &lv, &secA, 0);
        gp_Vec d(secA, s.p);
        d.SetZ(0);
        if (d.Magnitude() < 1) {
          setStatus("คลิกจุดที่สองให้ห่างจากจุดแรก");
          return true;
        }
        secStage = 0;
        clearPreview();
        clearSnap();
        setCustomSection(gp_Pln(secA, gp_Dir(-d.Y(), d.X(), 0)), true);
        setStatus("ตัดตามแนวเส้นแล้ว (เห็นฝั่งที่อยู่ไกลตา) · 'กลับด้าน' ในแผงค่าเพื่อดูอีกฝั่ง");
        return true;
      }
      Plane3 fp;
      if (h.k == Hit::Face && h.body && Model::facePlane(h.face, fp)) {
        secFace = gp_Pln(h.hasP ? h.p : fp.o, fp.n);
        secPln = secFace;
        secOff = 0;
        secStage = 1;
        showSectionPlane(secPln);
        setStatus("เลื่อนเมาส์เข้าไปในชิ้นงานแล้วคลิก หรือพิมพ์ระยะลึกจากหน้านี้ เช่น 500 แล้ว Enter · Esc ยกเลิก");
        return true;
      }
      // not on a flat face: the first point of a section line (like a cut line on the plan)
      const Plane3 lv = levelPlane(0);
      SnapPt s = snapAt(pos, &lv, nullptr, 0);
      secA = s.p;
      secStage = 2;
      setStatus("คลิกจุดที่สองของแนวตัด (ลากเส้นผ่านอาคาร) · ตัดตั้งตามเส้นนี้");
      return true;
    }
    case Tool::Divide: {
      double cs = 0, cz = 0;
      int hitCw = curtainHit(pos, cs, cz);
      if (std::lround(tp.value("div.mode")) == 4) {
        // a transom along a CAD line: both points snap to the drawing's lines / ends, on or off the wall
        const int fid = cwFid ? cwFid : hitCw;
        if (const Feature* f = fid ? model->feat(fid) : nullptr) {
          if (!hitCw && cwFid) cs = cwS, cz = cwZ;
          cwSnapped = curtainSnap(*f, pos, cs, cz);
          hitCw = fid;
        }
      }
      if (const int cf = hitCw) {
        const Feature* f = model->feat(cf);
        if (std::lround(tp.value("div.mode")) == 2) {
          // a cell of a stick wall gets a window / door set (or fixed glass again)
          const QVector<Build::VentFamily> fams = Build::ventFamilies();
          const int fi = int(std::lround(tp.value("div.fam", 1)));
          if (fi < 0) {
            // an opening: the glass out (and the sill too: a way through)
            Feature g = *f;
            QString what;
            if (!Build::curtainOpenCell(g, *model, cs, cz, fi == -2, &what)) {
              setStatus(what);
              return true;
            }
            emit editFeature(g, what);
            return true;
          }
          const QString fam = fi >= 1 && fi <= fams.size() ? fams[fi - 1].name : QString();
          Feature g = *f;
          QString what;
          int sd = -1, bay = -1;
          double org = 0;
          if (!Build::curtainPutFamily(g, *model, cs, cz, fam, &what, &sd, &bay, &org, int(std::lround(tp.value("vent.rep", -1))),
                                       tp.value("vent.row", 1) > 0.5)) {
            setStatus(what);
            return true;
          }
          if (!fam.isEmpty()) cwSelF = cf, cwSelSide = sd, cwSelBay = bay, cwSelOrg = org, cwSelVent = true, cwSelPane = false, cwSelUp = false;
          emit editFeature(g, what);
          return true;
        }
        if (std::lround(tp.value("div.mode")) == 6 && tp.value("brk.move") > 0.5 && cwSelF == cf && cwBrkK >= 0) {
          // the picked bracket moved: its steel's middle to the level clicked (a round level from ±0.00)
          tp["brk.move"] = 0;
          const Build::CwLayout L = Build::curtainLayout(*f, *model);
          const QVector<Build::CwLayout::Brk> bs = L.bracketsAt(cwSelSide, cwBrkK);
          if (cwBrkLv < 0 || cwBrkLv >= bs.size()) return true;
          const double base = Build::curtainBase(*f), sn = tp.value("div.snap");
          double z = cz;
          if (sn > 0.5) z = std::round((z + base) / sn) * sn - base;
          const Build::CwLayout::Brk& b = bs[cwBrkLv];
          const double mid = (b.zMin + b.zMax) / 2;
          Build::CwLayout::BrkSet set;
          set.side = cwSelSide, set.k = cwBrkK, set.lv = cwBrkLv;
          for (const Build::CwLayout::BrkSet& o : L.brkSets)
            if (o.side == set.side && o.k == set.k && o.lv == set.lv) set = o;
          set.dz += z - mid;
          Feature g = *f;
          Build::curtainSetBracket(g, set);
          emit editFeature(g, QString("ย้ายเหล็กฉาก: กึ่งกลางเหล็กที่ %1").arg(Build::levelText(z + base)));
          return true;
        }
        if (std::lround(tp.value("div.mode")) == 6) {
          // Selecting an angle must not change the model. Edit either side in the panel.
          int sd = -1, k = -1, lv = -1;
          bool leftOne = false;
          if (!Build::curtainBracketAt(*f, *model, cs, cz, sd, k, lv, leftOne)) {
            setStatus("ผนังนี้ไม่มีเหล็กยึด (เปิด \"เหล็กฉากยึด\" ในแผงค่าก่อน)");
            return true;
          }
          cwSelF = cf;
          cwSelSide = sd;
          cwBrkK = k;
          cwBrkLv = lv;
          cwBrkSd = leftOne ? -1 : 1;
          cwSelUp = cwSelPane = cwSelVent = false;
          showCwSel();
          emit transomPicked();
          setStatus("เลือกฉากแล้ว · ปรับระยะและฝั่งที่ใช้ในแผงขวา แล้วกด ใช้");
          return true;
        }
        if (std::lround(tp.value("div.mode")) == 5) {
          // pick a transom to change: its profile and its level show in the panel
          int sd = -1, bay = -1;
          Build::CwCut cut;
          if (!Build::curtainTransomAt(*f, *model, cs, cz, sd, bay, cut)) {
            setStatus("ชี้ที่ทรานซัม (หรือคานบน / คานล่าง) ของช่องที่จะแก้ แล้วคลิก");
            return true;
          }
          cwSelF = cf, cwSelSide = sd, cwSelBay = bay, cwSelOrg = cut.org, cwSelVent = false, cwSelPane = false, cwSelUp = false;
          showCwSel();
          setStatus(QString("เลือกทรานซัมช่องนี้ที่ %1 แล้ว · เปลี่ยนโปรไฟล์ / ระดับในแผงค่าทางขวา").arg(Build::levelText((cut.zL + cut.zR) / 2 + Build::curtainBase(*f))));
          emit transomPicked();
          return true;
        }
        Feature g;
        double line[4];
        QString what;
        if (!curtainDivide(*f, cs, cz, g, line, what)) {
          if (!what.isEmpty()) setStatus(what);
          return true;
        }
        clearPreview();
        if (what.isEmpty()) return true;  // the first point of a two-point transom
        emit editFeature(g, what);
        return true;
      }
      const int fid = h.body ? Build::openingOf(*model, h.body) : 0;
      const Feature* f = fid ? model->feat(fid) : nullptr;
      if (!f || !h.hasP) {
        setStatus("คลิกบนวงกบหรือกระจกของชุดประตูหน้าต่าง ตรงที่จะแบ่งช่อง");
        return true;
      }
      if (std::lround(tp.value("div.mode")) >= 4) {
        setStatus("โหมดนี้ใช้กับผนังกระจก · กรอบประตูหน้าต่างใช้ เพิ่มคานกลาง / เปลี่ยนชนิดช่อง");
        return true;
      }
      double x, y;
      Build::openingXY(*model, *f, h.body, h.p, x, y);
      clearPreview();
      emit divideAt(fid, x, y);
      return true;
    }
    default: return false;
  }
}

// the curtain wall under the mouse (its step id) and where on it: s along the wall, z up
int Viewer::curtainHit(const QPoint& pos, double& s, double& z) {
  Hit h = hitTest(pos);
  if (!h.body || !h.hasP) return 0;
  for (const Feature& f : model->feats)
    if (f.type == FT::Curtain && !f.off && (f.body == h.body || f.body2 == h.body || f.body3 == h.body))
      return Build::curtainPoint(f, h.p, s, z) ? f.id : 0;
  return 0;
}

bool Viewer::curtainSnap(const Feature& f, const QPoint& pos, double& s, double& z) {
  const Build::CwLayout c = Build::curtainLayout(f, *model);
  if (c.sides.isEmpty()) return false;
  // the side at s: its plane through the wall line (the CAD line may stand in front of the glass: projected back)
  const Build::CwSide* S = &c.sides.first();
  for (const Build::CwSide& q : c.sides)
    if (s >= q.s - 1 && s <= q.s + q.L + 1) S = &q;
  Plane3 pl;
  pl.o = S->A.Translated(gp_Vec(S->d) * (s - S->s) + gp_Vec(f.pl.n) * z);
  pl.n = S->n;
  pl.x = S->d;
  const SnapPt sp = snapAt(pos, &pl, nullptr, 0);
  if (sp.k == SnapPt::None || sp.k == SnapPt::Grid || sp.k == SnapPt::Free) return false;
  double ss = 0, zz = 0;
  if (!Build::curtainPoint(f, sp.p, ss, zz)) return false;
  s = ss, z = zz;
  return true;
}

// what the divide tool does on a curtain wall at (s, z): the changed step and the transom line it adds or takes away.
// what stays empty for the first click of a two-point transom
bool Viewer::curtainDivide(const Feature& f, double s, double z, Feature& g, double line[4], QString& what) {
  const int mode = int(std::lround(tp.value("div.mode")));
  g = f;
  what.clear();
  if (mode == 0 && std::lround(tp.value("div.vfull")) == 2) {
    // an upright stretched over cells: the first click its first cell, the second its last (same bay, up or down)
    if (cwFid != f.id) {
      int sd = -1, bay = -1;
      Build::CwCut b, t;
      if (!Build::curtainCellAt(f, *model, s, z, sd, bay, b, t)) {
        what = "ชี้ในช่องของผนังกระจก ช่องแรกของเสายืด";
        return false;
      }
      cwFid = f.id, cwS = s, cwZ = z;
      setStatus("ช่องแรกแล้ว · คลิกช่องสุดท้าย (บนหรือล่าง แนวเดียวกัน) · คลิกช่องเดิม = ช่องเดียว · Esc ยกเลิก");
      return true;
    }
    cwFid = 0;
    double at = 0;
    if (!Build::curtainAddUprightSpan(g, *model, cwS, cwZ, z, int(std::lround(tp.value("div.vpos"))), tp.value("div.vx", 600), tp.value("div.snap"),
                                      &what, &at))
      return false;
    line[0] = line[2] = at, line[1] = 0, line[3] = 0;
    return true;
  }
  if (mode == 0) {
    // split left / right: a short upright in this cell, or a mullion the full height (the bay made two)
    double at = 0;
    if (!Build::curtainAddUpright(g, *model, s, z, tp.value("div.vfull") < 0.5, int(std::lround(tp.value("div.vpos"))), tp.value("div.vx", 600),
                                  tp.value("div.snap"), &what, &at))
      return false;
    line[0] = line[2] = at, line[1] = 0, line[3] = 0;
    return true;
  }
  if (mode == 2) {
    what = "ผนังกระจก: เลือกโหมด เพิ่มคานกลาง ลบเส้นแบ่ง หรือ ลากทรานซัม 2 จุด";
    return false;
  }
  if (mode == 4) {
    const double sn = tp.value("div.snap"), base = Build::curtainBase(f);
    if (sn > 0.5 && !cwSnapped) z = std::round((z + base) / sn) * sn - base;  // a round level from ±0.00 (a snapped point exact)
    if (cwFid != f.id) {
      cwFid = f.id, cwS = s, cwZ = z;
      setStatus(QString("จุดแรกที่ %1%2 · คลิกจุดที่สองบนเส้นแคด (หรือบนผนัง) · ทรานซัมวิ่งไปชนเสาเอง · Esc ยกเลิก")
                    .arg(Build::levelText(z + base), cwSnapped ? QString(" (สแนปเส้นแคด)") : QString()));
      return true;
    }
    cwFid = 0;
    if (std::abs(s - cwS) < 1) {
      what = "สองจุดอยู่แนวตั้งเดียวกัน · คลิกจุดที่สองไปทางซ้ายหรือขวา";
      return false;
    }
    if (tp.value("div.ext") > 0.5) {
      // the line run on to the wall's two ends (every bay it crosses gets it, mullion to mullion)
      const Build::CwLayout c = Build::curtainLayout(f, *model);
      const double total = c.sides.isEmpty() ? 0 : c.sides.last().s + c.sides.last().L;
      const double k = (z - cwZ) / (s - cwS);
      const double z0 = cwZ + k * (0 - cwS), z1 = cwZ + k * (total - cwS);
      cwS = 0, cwZ = z0, s = total, z = z1;
    }
    if (!Build::addTransomLine(g, cwS, cwZ, s, z)) {
      what = "สองจุดอยู่แนวตั้งเดียวกัน · คลิกจุดที่สองไปทางซ้ายหรือขวา";
      return false;
    }
    line[0] = cwS, line[1] = cwZ, line[2] = s, line[3] = z;
    const double ang = std::atan2(z - cwZ, s - cwS) * 180 / M_PI;
    what = std::abs(ang) > 0.05 ? QString("เพิ่มทรานซัมเอียง %1°").arg(QString::number(std::abs(ang), 'f', 1)) : QString("เพิ่มทรานซัม");
    return true;
  }
  // a level typed in the tool's settings (from ±0.00) instead of where the click is
  const bool typed = mode == 1 && tp.value("div.zm") > 0.5;
  if (typed) z = tp.value("div.z") - Build::curtainBase(f);
  return Build::curtainEdit(g, *model, mode, s, z, tp.value("div.ang"), tp.value("div.bay") > 0.5, typed ? 0 : tp.value("div.snap"), line, &what);
}

// the picked transom shown on its wall
void Viewer::showCwSel() {
  const Feature* f = cwSelF ? model->feat(cwSelF) : nullptr;
  if (f && std::lround(tp.value("div.mode")) == 6 && cwBrkK >= 0) {
    TopoDS_Shape b = Build::curtainBracketBox(*f, *model, cwSelSide, cwBrkK, cwBrkLv, cwBrkSd);
    if (!b.IsNull()) showPreview(b, true, rgb(ORANGE));
    else clearPreview();
    return;
  }
  if (!f || (cur != Tool::Select && std::lround(tp.value("div.mode")) != 5)) {
    clearPreview();
    return;
  }
  const Build::CwLayout c = Build::curtainLayout(*f, *model);
  if (cwSelSide < 0 || cwSelSide >= c.sides.size() || cwSelBay + 1 >= c.sides[cwSelSide].pos.size()) {
    clearPreview();
    return;
  }
  const Build::CwSide& S = c.sides[cwSelSide];
  if (cwSelPane) {
    TopoDS_Shape p = Build::curtainPaneShape(*f, *model, cwSelSide, cwSelBay, cwSelOrg);
    if (!p.IsNull()) showPreview(p, true, rgb(ORANGE));
    else clearPreview();
    return;
  }
  if (cwSelVent) {
    // the window / door: its frame's top and bottom lines
    for (const Build::CwLayout::VentGeo& g : c.ventGeos())
      if (g.v->side == cwSelSide && g.v->bay == cwSelBay && std::abs(g.v->z - cwSelOrg) < 1) {
        TopoDS_Compound cp;
        BRep_Builder bb;
        bb.MakeCompound(cp);
        for (double z : {g.zb + 20, g.zt - 20}) {
          TopoDS_Shape st = Build::curtainStrip(*f, *model, S.s + g.m0, z, S.s + g.m1, z);
          if (!st.IsNull()) bb.Add(cp, st);
        }
        showPreview(cp, true, rgb(ORANGE));
        return;
      }
    clearPreview();
    return;
  }
  for (int bnd = 0; bnd < c.bands(); ++bnd)
    for (const Build::CwCut& q : c.cuts(cwSelSide, cwSelBay, c.unit ? bnd : -1))
      if (std::abs(q.org - cwSelOrg) < 1 && q.kind < 2) {
        TopoDS_Shape st = Build::curtainStrip(*f, *model, S.s + S.pos[cwSelBay], q.zL, S.s + S.pos[cwSelBay + 1], q.zR);
        if (!st.IsNull()) showPreview(st, true, rgb(ORANGE));
        return;
      }
  clearPreview();
}

QString Viewer::cwFamilyName() const {
  const QVector<Build::VentFamily> fams = Build::ventFamilies();
  const int fi = int(std::lround(tp.value("div.fam", 1)));
  return fi >= 1 && fi <= fams.size() ? fams[fi - 1].name : QString("ช่องแสงติดตาย");
}

// the divide tool: what a click here would do, shown on the frame
void Viewer::divideHover(const QPoint& pos) {
  double cs = 0, cz = 0;
  if (std::lround(tp.value("div.mode")) == 2) {
    if (const int cf = curtainHit(pos, cs, cz)) {
      int sd = -1, bay = -1;
      Build::CwCut bot, top;
      if (Build::curtainCellAt(*model->feat(cf), *model, cs, cz, sd, bay, bot, top))
        setStatus(QString("ช่อง %1 ด้าน %2 · %3 ถึง %4 · คลิกเพื่อใส่ %5").arg(bay + 1).arg(sd + 1)
                      .arg(Build::levelText((bot.zL + bot.zR) / 2 + Build::curtainBase(*model->feat(cf))),
                           Build::levelText((top.zL + top.zR) / 2 + Build::curtainBase(*model->feat(cf))), cwFamilyName()));
      return;
    }
  }
  if (std::lround(tp.value("div.mode")) == 6) {
    const int cf = curtainHit(pos, cs, cz);
    const Feature* f = cf ? model->feat(cf) : nullptr;
    int sd = -1, k = -1, lv = -1;
    bool leftOne = false;
    if (f && Build::curtainBracketAt(*f, *model, cs, cz, sd, k, lv, leftOne)) {
      const Build::CwLayout L = Build::curtainLayout(*f, *model);
      const QVector<Build::CwLayout::Brk> bs = L.bracketsAt(sd, k);
      const bool on = lv < bs.size() && (leftOne ? bs[lv].left : bs[lv].right);
      TopoDS_Shape b = Build::curtainBracketBox(*f, *model, sd, k, lv, leftOne ? -1 : 1);
      if (!b.IsNull()) showPreview(b, true, rgb(on ? ORANGE : BLUE2));
      setStatus(QString("เหล็กยึด ด้าน %1 เสาเส้นที่ %2 ระดับที่ %3 ฝั่ง%4 · %5 · คลิกเพื่อแก้ไข")
                    .arg(sd + 1).arg(k + 1).arg(lv + 1).arg(leftOne ? "ซ้าย" : "ขวา").arg(on ? "มีฉาก" : "ไม่มีฉาก"));
    } else {
      showCwSel();
    }
    return;
  }
  if (std::lround(tp.value("div.mode")) == 5) {
    const int cf = curtainHit(pos, cs, cz);
    int sd = -1, bay = -1;
    Build::CwCut cut;
    const Feature* f = cf ? model->feat(cf) : nullptr;
    if (f && Build::curtainTransomAt(*f, *model, cs, cz, sd, bay, cut)) {
      const Build::CwLayout c = Build::curtainLayout(*f, *model);
      const Build::CwSide& S = c.sides[sd];
      TopoDS_Shape st = Build::curtainStrip(*f, *model, S.s + S.pos[bay], cut.zL, S.s + S.pos[bay + 1], cut.zR);
      if (!st.IsNull()) showPreview(st, true, rgb(BLUE2));
      setStatus(QString("ทรานซัม %1 · %2 · คลิกเพื่อเลือกแก้").arg(Build::levelText((cut.zL + cut.zR) / 2 + Build::curtainBase(*f)), cut.prof.isEmpty() ? f->s("t", "TR 65x100x2.2") : cut.prof));
    } else {
      showCwSel();
    }
    return;
  }
  int hoverCw = curtainHit(pos, cs, cz);
  bool hoverSnap = false;
  if (std::lround(tp.value("div.mode")) == 4) {
    const int fid = cwFid ? cwFid : hoverCw;
    if (const Feature* f = fid ? model->feat(fid) : nullptr) {
      if (!hoverCw && cwFid) cs = cwS, cz = cwZ;
      hoverSnap = curtainSnap(*f, pos, cs, cz);
      hoverCw = fid;
    }
  }
  if (const int cf = hoverCw) {
    const Feature* f = model->feat(cf);
    const int mode = int(std::lround(tp.value("div.mode")));
    double line[4];
    if (mode == 4) {
      const double sn = tp.value("div.snap"), base = Build::curtainBase(*f);
      const double z = sn > 0.5 && !hoverSnap ? std::round((cz + base) / sn) * sn - base : cz;
      if (cwFid == f->id) {
        TopoDS_Shape st = Build::curtainStrip(*f, *model, cwS, cwZ, cs, z);
        if (!st.IsNull()) showPreview(st, true, rgb(BLUE2));
        const double ang = std::atan2(z - cwZ, cs - cwS) * 180 / M_PI;
        setStatus(QString("ทรานซัมจาก %1 ถึง %2 · เอียง %3° · คลิกเพื่อทำ").arg(Build::levelText(cwZ + base), Build::levelText(z + base), QString::number(std::abs(ang), 'f', 1)));
      } else {
        clearPreview();
        setStatus(QString("ผนังกระจก ระดับ %1 · คลิกจุดแรกของทรานซัม").arg(Build::levelText(z + base)));
      }
      return;
    }
    Feature g;
    QString what;
    Feature probe = *f;
    if (mode == 0 && std::lround(tp.value("div.vfull")) == 2) {
      // a stretched upright: its cells so far shown (from the first cell to the one under the cursor)
      if (cwFid != f->id) {
        clearPreview();
        setStatus("เสายืด: คลิกช่องแรก แล้วคลิกช่องสุดท้าย (บนหรือล่าง) · ทรานซัมระหว่างทางขาดที่เสา");
        return;
      }
      double at = 0;
      if (!Build::curtainAddUprightSpan(probe, *model, cwS, cwZ, cz, int(std::lround(tp.value("div.vpos"))), tp.value("div.vx", 600),
                                        tp.value("div.snap"), &what, &at)) {
        clearPreview();
        setStatus(what);
        return;
      }
      TopoDS_Shape st;
      int sd = -1, bay = -1;
      Build::CwCut b0, t0, b1, t1;
      if (Build::curtainCellAt(*f, *model, cwS, std::min(cwZ, cz), sd, bay, b0, t0) && Build::curtainCellAt(*f, *model, cwS, std::max(cwZ, cz), sd, bay, b1, t1))
        st = Build::curtainUprightStrip(*f, *model, at, b0.zL + (b0.zR - b0.zL) / 2, t1.zL + (t1.zR - t1.zL) / 2);
      if (!st.IsNull()) showPreview(st, true, rgb(BLUE2));
      else clearPreview();
      setStatus(what + " · คลิกเพื่อทำ");
      return;
    }
    // the hover must not start a two-point line: only modes 1 and 3 change the step here
    if (mode != 1 && mode != 3) {
      clearPreview();
      const bool ok = curtainDivide(probe, cs, cz, g, line, what);
      setStatus(ok && mode == 0 ? what + " · คลิกเพื่อทำ" : what);
      return;
    }
    const bool typed = mode == 1 && tp.value("div.zm") > 0.5;
    if (typed) cz = tp.value("div.z") - Build::curtainBase(*f);
    if (!Build::curtainEdit(probe, *model, mode, cs, cz, tp.value("div.ang"), tp.value("div.bay") > 0.5, typed ? 0 : tp.value("div.snap"), line, &what)) {
      clearPreview();
      setStatus(what);
      return;
    }
    TopoDS_Shape st = Build::curtainStrip(*f, *model, line[0], line[1], line[2], line[3]);
    if (!st.IsNull()) showPreview(st, true, rgb(mode == 3 ? CUTC : BLUE2));
    else clearPreview();
    setStatus(what + " · คลิกเพื่อทำ");
    return;
  }
  Hit h = hitTest(pos);
  const int fid = h.body ? Build::openingOf(*model, h.body) : 0;
  const Feature* f = fid ? model->feat(fid) : nullptr;
  if (!f || !h.hasP) {
    clearPreview();
    return;
  }
  double x, y;
  Build::openingXY(*model, *f, h.body, h.p, x, y);
  const int mode = int(tp.value("div.mode"));
  if (mode == 4) {
    clearPreview();
    setStatus("ลากทรานซัม 2 จุด ใช้กับผนังกระจก · กรอบประตูหน้าต่างใช้ เพิ่มคานกลาง");
    return;
  }
  const QString cell = Alu::cellCodes().value(int(tp.value("div.cell")), "F");
  if (mode == 2) {
    int r, c;
    QRectF rc;
    if (!Alu::gridCellAt(*f, x, y, r, c, rc)) {
      clearPreview();
      return;
    }
    showPreview(Build::openingRect(*model, *f, h.body, rc, -2), true, rgb(BLUE2));
    setStatus(QString("ช่องกว้าง %1 สูง %2 · คลิก = เปลี่ยนเป็น%3").arg(n0(std::round(rc.width())), n0(std::round(rc.height())),
                                                                    Alu::cellNames().value(int(tp.value("div.cell")))));
    return;
  }
  Feature g = *f;
  QString what;
  if (!Alu::gridEdit(g, mode, x, y, cell, tp.value("div.equal") > 0.5, tp.value("div.snap"), &what)) {
    clearPreview();
    setStatus(what);
    return;
  }
  // the dividers that appear (or go)
  const Alu::GridLayout a = Alu::layoutOf(mode == 3 ? g : *f), b = Alu::layoutOf(mode == 3 ? *f : g);
  BRep_Builder bb;
  TopoDS_Compound comp;
  bb.MakeCompound(comp);
  int n = 0;
  for (const QRectF& r : b.bars) {
    bool seen = false;
    for (const QRectF& q : a.bars)
      seen |= std::abs(q.left() - r.left()) < 0.5 && std::abs(q.right() - r.right()) < 0.5 && std::abs(q.top() - r.top()) < 0.5 &&
              std::abs(q.bottom() - r.bottom()) < 0.5;
    if (seen) continue;
    TopoDS_Shape s = Build::openingRect(*model, *f, h.body, r, 1);
    if (!s.IsNull()) bb.Add(comp, s), ++n;
  }
  if (!n) {
    // sliding sashes share one opening (no bar between them): show the sashes that change instead
    for (const Alu::Bay& bay : b.bays) {
      bool seen = false;
      for (const Alu::Bay& q : a.bays) seen |= q.type == bay.type && std::abs(q.sash.left() - bay.sash.left()) < 0.5 && std::abs(q.sash.right() - bay.sash.right()) < 0.5 &&
                                          std::abs(q.sash.top() - bay.sash.top()) < 0.5 && std::abs(q.sash.bottom() - bay.sash.bottom()) < 0.5;
      if (seen) continue;
      const QRectF r = bay.sash;
      for (const QRectF& e : {QRectF(r.left(), r.top(), r.width(), 12), QRectF(r.left(), r.bottom() - 12, r.width(), 12), QRectF(r.left(), r.top(), 12, r.height()),
                              QRectF(r.right() - 12, r.top(), 12, r.height())}) {
        TopoDS_Shape s = Build::openingRect(*model, *f, h.body, e, 1);
        if (!s.IsNull()) bb.Add(comp, s), ++n;
      }
    }
  }
  if (n) showPreview(comp, true, rgb(mode == 3 ? CUTC : BLUE2));
  else clearPreview();
  setStatus(what + " · คลิกเพื่อทำ");
}

void Viewer::kitMove(const QPoint& pos) {
  if (cur == Tool::Stair && !bpath.isEmpty()) {
    gp_Pnt p = toolPoint(pos, bplane);
    gp_Vec d(bpath[0], p);
    d.SetZ(0);
    if (d.Magnitude() < 1) return;
    Feature f = stairFeature(bpath[0], gp_Dir(d));
    f.P["par"] = 0;  // quicker to draw while moving
    Build::Parts pr = Build::stair(f);
    if (!pr.a.IsNull()) showPreview(pr.a, true, rgb(BLUE2));
    double ang = std::fmod(std::atan2(d.Y(), d.X()) * 180 / M_PI + 360, 360);
    setStatus(QString("ทิศขึ้นบันได %1° · คลิกเพื่อวาง").arg(n0(std::round(ang))));
    return;
  }
  if (cur == Tool::Divide) {
    divideHover(pos);
    return;
  }
  if (cur == Tool::Roof && !bpath.isEmpty()) {
    const gp_Pnt p = toolPoint(pos, bplane);
    const Feature f = roofFeature(bpath[0], p);
    const Build::RoofLayout r = Build::roofLayout(f, *model);
    if (!r.ok) {
      clearPreview();
      return;
    }
    // the outline, the eaves and the ridge (the trusses are made on the click)
    BRep_Builder bb;
    TopoDS_Compound comp;
    bb.MakeCompound(comp);
    auto at = [&](double along, double x, double z) { return r.O.Translated(gp_Vec(r.v) * along + gp_Vec(r.u) * x + gp_Vec(r.Z) * z); };
    auto line = [&](const gp_Pnt& a, const gp_Pnt& b) {
      if (a.Distance(b) > 1) bb.Add(comp, BRepBuilderAPI_MakeEdge(a, b).Edge());
    };
    line(at(0, 0, 0), at(r.L, 0, 0));
    line(at(r.L, 0, 0), at(r.L, r.W, 0));
    line(at(r.L, r.W, 0), at(0, r.W, 0));
    line(at(0, r.W, 0), at(0, 0, 0));
    for (const auto& s : r.slopes) {
      line(at(-r.og, s.a.x(), s.a.y()), at(r.L + r.og, s.a.x(), s.a.y()));
      line(at(-r.og, s.b.x(), s.b.y()), at(r.L + r.og, s.b.x(), s.b.y()));
      for (double y : {-r.og, r.L + r.og}) line(at(y, s.a.x(), s.a.y()), at(y, s.b.x(), s.b.y()));
    }
    for (double a : r.trusses)
      for (const Build::RoofBar& b : r.bars) line(at(a, b.a.x(), b.a.y()), at(a, b.b.x(), b.b.y()));
    showPreview(comp, false, rgb(BLUE2));
    setStatus(QString("หลังคา %1 × %2 · ช่วงพาด %3 · โครงถัก %4 ตัว · คลิกเพื่อวาง").arg(n0(std::round(f.p("w"))), n0(std::round(f.p("d"))),
                                                                                       n0(std::round(r.W)))
                  .arg(r.trusses.size()));
    return;
  }
  if (cur == Tool::Arm && !bpath.isEmpty()) {
    const Hit h = hitTest(pos);
    Feature f;
    if (!armFeature(h, f)) {
      clearPreview();
      setStatus("ชี้ไปที่หน้าผนัง / เสา / คาน ที่จะยึดขาเหล็ก");
      return;
    }
    const Build::Parts pr = Build::make(f, *model);
    BRep_Builder bb;
    TopoDS_Compound comp;
    bb.MakeCompound(comp);
    for (const TopoDS_Shape& s : {pr.a, pr.b})
      if (!s.IsNull()) bb.Add(comp, s);
    showPreview(comp, true, rgb(BLUE2));
    setStatus(QString("ขาเหล็กยาว %1 มม. ตั้งฉากเข้าหน้านี้ · คลิกเพื่อใส่").arg(n0(std::round(f.p3[0].Distance(f.p3[1])))));
    return;
  }
  if (cur == Tool::Section) {
    sectionMove(pos);
    return;
  }
  if (cur == Tool::Stretch) {
    if (strEnd >= 0) {
      stretchMove(pos);
      return;
    }
    const Hit h = hitTest(pos);
    if (h.body && h.hasP) {
      const auto axis = Alu::axisOf(*model,h.body);
      if (axis.ok && !axis.closed && axis.path.size()>=2) {
        const bool start=h.p.Distance(axis.path.first())<=h.p.Distance(axis.path.last());
        SnapPt mark;
        mark.k=SnapPt::End;
        mark.body=h.body;
        mark.p=start?axis.path.first():axis.path.last();
        showSnap(mark,nullptr);
        setStatus(QString("ลากด้าน%1แล้วปล่อยเพื่อยืนยัน หรือคลิกแล้วพิมพ์ความยาว").arg(start?"ต้น":"ปลาย"));
        return;
      }
    }
    clearSnap();
    return;
  }
  hitTest(pos);
}

// the stretch tool while an end is picked: where the end goes (a snapped point, or along the member under the mouse)
void Viewer::stretchMove(const QPoint& pos) {
  double t = 0;
  SnapPt s = snapAt(pos, nullptr, &strP, strBody);
  if (s.k != SnapPt::None) {
    t = gp_Vec(strP, s.p).Dot(gp_Vec(strD));
    showSnap(s, &strP);
  } else {
    clearSnap();
    gp_Pnt o;
    gp_Dir d;
    if (!ray(pos, o, d)) return;
    // the point of the member's line nearest the mouse ray
    gp_Vec a(strD), b(d), w0(o, strP);
    const double ab = a.Dot(b), den = 1 - ab * ab;
    if (den < 1e-9) return;
    t = (ab * b.Dot(w0) - a.Dot(w0)) / den;
  }
  const double minT = strEnd == 2 ? -1e9 : 1 - strLen0;
  t = std::max(t, minT);
  if (tp.value("stretch.round", 1) > 0.5) t = std::round(t);
  strLen = strLen0 + t;
  // the piece added (blue) or taken off (red): the section's box from the old end to the new one
  const gp_Pnt q = strP.Translated(gp_Vec(strD) * t);
  BRep_Builder bb;
  TopoDS_Compound cc;
  bb.MakeCompound(cc);
  auto corner = [&](const gp_Pnt& at, double x, double y) { return at.Translated(gp_Vec(strX) * x + gp_Vec(strY) * y); };
  const QPointF cs[4] = {strEnv.topLeft(), strEnv.topRight(), strEnv.bottomRight(), strEnv.bottomLeft()};
  for (const gp_Pnt& at : {strP, q}) {
    BRepBuilderAPI_MakePolygon mp;
    for (const QPointF& c : cs) mp.Add(corner(at, c.x(), c.y()));
    mp.Close();
    if (mp.IsDone()) bb.Add(cc, mp.Wire());
  }
  if (std::abs(t) > 0.5)
    for (const QPointF& c : cs) bb.Add(cc, BRepBuilderAPI_MakeEdge(corner(strP, c.x(), c.y()), corner(q, c.x(), c.y())).Edge());
  showPreview(cc, false, t >= 0 ? rgb(BLUE) : rgb(CUTC));
  if (strEnd == 2)
    setStatus(QString("%1 %2 มม. · คลิกเพื่อยืนยัน หรือพิมพ์ระยะ Enter · Esc ยกเลิก").arg(t >= 0 ? "ยืด" : "หด", n0(std::abs(t))));
  else
    setStatus(QString("ยาว %1 มม. (เดิม %2 · %3%4) · คลิกเพื่อยืนยัน หรือพิมพ์ความยาว Enter · Esc ยกเลิก")
                  .arg(n0(strLen), n0(strLen0), t >= 0 ? "+" : "", n0(t)));
  redraw(false);
}

QString Viewer::kitHint() const {
  auto T = [&](const char* k) { return n0(tp.value(k)); };
  switch (cur) {
    case Tool::Stair: {
      static const char* kinds[] = {"ตรง", "หักฉาก (L)", "ตัวยู (U)"};
      return QString("คลิกจุดเริ่มบันได (ตีนบันไดขั้นแรก) แล้วคลิกทิศทางขึ้น · บันได%1 กว้าง %2 สูงรวม %3 มม. · เลือกแบบ ราว ผนังราวในแผงค่า")
          .arg(kinds[std::clamp(int(tp.value("st.kind")), 0, 2)], T("st.w"), T("st.H"));
    }
    case Tool::Spiral:
      return QString("คลิกจุดศูนย์กลางบันไดวน · รัศมี %1 หมุน %2° สูง %3 มม. · ตั้งทิศหมุน เสากลาง ราว ในแผงค่า").arg(T("sp.R"), T("sp.sweep"), T("sp.H"));
    case Tool::DoorWin:
      return QString("คลิกบนผนังตรงที่จะใส่ · %1 %2×%3 · เจาะช่องผนังให้เอง พร้อมวงกบ บาน กระจก · ขอบล่างสูง %4 จากโคนผนัง")
          .arg(Build::openingKinds().value(int(tp.value("dw.kind"))), T("dw.w"), T("dw.h"),
               Build::openingIsDoor(int(tp.value("dw.kind"))) ? QString("0") : T("dw.sill"));
    case Tool::Clad:
      return QString("คลิกชิ้นที่จะหุ้ม (โค้ง เอียง หลายแกนก็ได้) · แผ่นหนา %1 ห่างผิว %2 · แบ่งแผ่นทุก %3 ร่อง %4 มม.")
          .arg(T("clad.t"), T("clad.gap"), T("clad.pw"), T("clad.jw"));
    case Tool::Notch:
      return QString("คลิกหน้าอลูมิเนียมใกล้ปลายที่จะบาก · บากยาว %1 ลึก %2 กว้าง %3").arg(T("notch.l"), T("notch.d"),
                                                                                             tp.value("notch.w") > 0 ? T("notch.w") : QString("เต็มหน้า"));
    case Tool::Drill:
      return tp.value("drill.mode") > 0.5 ? QString("คลิกจุดที่จะเจาะรู Ø%1").arg(T("drill.d"))
                                          : QString("คลิกหน้าอลูมิเนียม เจาะรู Ø%1 เรียงตามยาว ห่างปลาย %2 ระยะรู %3 มม.").arg(T("drill.d"), T("drill.e"), T("drill.s"));
    case Tool::Roof:
      return QString("คลิกมุมหนึ่งของหลังคา แล้วคลิกมุมตรงข้าม (บนแนวผนัง / คาน ที่ระดับ +%1) · หลังคา%2 ลาด %3° · โครงถักทุก %4 แปทุก %5 ชายคา %6 มม.%7")
          .arg(T("roof.z"), Build::roofKinds().value(int(tp.value("roof.kind"))).section(' ', 0, 0), T("roof.sl"), T("roof.ts"), T("roof.ps"), T("roof.oh"),
               tp.value("roof.gut") > 0.5 ? QString(" · มีรางน้ำ") : QString());
    case Tool::Corner:
      return QString("คลิกชิ้นหลัก (ชิ้นที่วิ่งผ่าน) แล้วคลิกชิ้นที่มาชน · %1%2 · หรือกด 'ต่อมุมทุกจุดอัตโนมัติ' ในแผงค่า")
          .arg(Alu::cornerKinds().value(int(tp.value("cor.kind"))), tp.value("cor.cleat") > 0.5 ? QString(" + ฉากยึดและสกรู") : QString());
    case Tool::Arm:
      return bpath.isEmpty() ? QString("ขาเหล็ก %1 · คลิกจุดบนโครงเหล็กคอมโพสิต (สแนปปลาย / กึ่งกลาง / จุดตัด) แล้วคลิกหน้าผนังหรือเสา · ฉากยึด L%2×%3×%4 + พุก %5 ตัว%6")
                                   .arg(ts.value("arm.sec"), T("arm.a"), T("arm.b"), T("arm.t"), T("arm.na"),
                                        tp.value("arm.two") > 0.5 ? QString(" สองข้าง") : QString())
                             : QString("คลิกหน้าผนัง / เสา / คาน ที่จะยึด · ขาเหล็กวิ่งตั้งฉากเข้าหน้านั้น");
    case Tool::Angle:
      return QString("คลิกที่เสา (มัลเลียน) ตรงระดับพื้น / คาน · ได้เหล็กฉาก %1 ยาว %2 %3 %4 · หาพื้น/คานหลังเสาให้เอง")
          .arg(Build::angleSizes().value(int(tp.value("ang.size", 10))).name, T("ang.h"),
               tp.value("ang.pair") == 0 ? QString("คู่หนีบสองข้างเสา") : QString("ข้างเดียว"),
               QStringList{"วางบนหน้าพื้น/คาน", "ใต้ท้องคาน/พื้น", "ยึดหน้าตั้งพื้น/คาน"}.value(int(tp.value("ang.mode"))));
    case Tool::CutAround:
      return selMany.isEmpty() ? QString("คลิกแผ่น / ชิ้นที่จะถูกตัด (Ctrl+คลิก เพิ่มหลายชิ้น) แล้วคลิกเสา / ชิ้นที่มาชน · ส่วนที่โดนถูกตัดออก เผื่อระยะ %1 มม.").arg(T("ca.gap"))
                               : QString("เลือกไว้ %1 ชิ้น · คลิกเสา / ชิ้นที่มาชน เพื่อตัดหลบ (เผื่อ %2 มม.) · Ctrl+คลิก เพิ่มชิ้นที่จะตัด · คลิกที่ว่าง = เริ่มใหม่")
                                     .arg(selMany.size()).arg(T("ca.gap"));
    case Tool::Reinf:
      return QString("คลิกมัลเลียน ทรานซัม หรือโปรไฟล์อลูมิเนียมที่กลวง · ใส่เหล็กเสริม%1 ในช่อง เผื่อรอบตัว %2 มม. · แก้ขนาด/ตำแหน่ง/ความยาวทีหลังได้")
          .arg(tp.value("rf.kind") > 1.5 ? QString(" ") + ts.value("rf.spec") : tp.value("rf.kind") > 0.5 ? QString("แบน") : QString("กล่องเต็มช่อง"), T("rf.clr"));
    case Tool::Stretch:
      return strEnd < 0 ? QString("คลิกชิ้นใกล้ปลายที่จะยืด/หด (เหล็ก อลูมิเนียม เสา คาน) · ปลายนั้นจะขยับตามแนวชิ้น ปลายอีกข้างอยู่กับที่")
                        : QString("คลิกจุดใหม่ของปลาย (สแนปกับชิ้นอื่นได้) หรือพิมพ์ความยาวใหม่ เช่น 2400 / +200 / -150 แล้ว Enter");
    case Tool::Section:
      return secStage == 1   ? QString("เลื่อนเมาส์เข้าไปในชิ้นงานแล้วคลิก หรือพิมพ์ระยะลึกจากหน้า แล้ว Enter")
             : secStage == 2 ? QString("คลิกจุดที่สองของแนวตัด")
                             : QString("คลิกหน้าชิ้นงาน (ผนัง พื้น เสา) แล้วเลื่อนเข้าไปตัด · หรือคลิก 2 จุดบนพื้นเป็นแนวตัดตั้ง · "
                                       "หรือพิมพ์ความสูงเช่น 1200 แล้ว Enter = ตัดนอนดูแปลน");
    case Tool::Divide: {
      const int dm = int(std::lround(tp.value("div.mode")));
      if (dm == 4) return QString("ผนังกระจก: คลิกจุดต้นของทรานซัม แล้วคลิกจุดปลาย (เอียงได้)");
      if (dm == 5) return QString("ผนังกระจก: คลิกทรานซัมช่องไหนก็ได้ (คานบน / ล่างด้วย) แล้วเปลี่ยนโปรไฟล์ / ระดับในแผงค่าทางขวา");
      if (dm == 6) return QString("คลิกเลือกฉากยึดเสา · สีส้ม = มีฉาก · สีฟ้า = ไม่มีฉาก · แก้ตำแหน่งหรือเปิดปิดแต่ละฝั่งในแผงขวา");
      if (dm == 2 && cwFamilyName() != "ช่องแสงติดตาย")
        return QString("ผนังกระจก: คลิกกลางช่องที่จะใส่ %1 (ประตูลงช่องล่างสุดของแนวนั้นเอง) · กรอบประตูหน้าต่าง: คลิกช่องเพื่อเปลี่ยนเป็น%2")
            .arg(cwFamilyName(), Alu::cellNames().value(int(tp.value("div.cell"))));
      static const char* modes[] = {"เพิ่มเสากลาง (แบ่งแนวตั้ง)", "เพิ่มคานกลาง (แบ่งแนวนอน)", "เปลี่ยนชนิดช่อง", "ลบเส้นแบ่ง"};
      const int m = std::clamp(dm, 0, 3);
      return QString("คลิกบนกรอบประตูหน้าต่างตรงที่จะ%1%2 · เห็นตัวอย่างก่อนคลิก")
          .arg(modes[m], m == 2 ? QString(" เป็น") + Alu::cellNames().value(int(tp.value("div.cell"))) : QString());
    }
    default: return QString();
  }
}

// ---------------------------------------------------------------- section tool
// the point of a line (base, a) nearest the mouse's ray
static gp_Pnt nearestOnLine(const gp_Pnt& base, const gp_Dir& a, const gp_Pnt& o, const gp_Dir& v) {
  const gp_Vec w0(o, base);
  const double b = gp_Vec(a).Dot(gp_Vec(v)), d = gp_Vec(a).Dot(w0), e = gp_Vec(v).Dot(w0);
  const double den = 1 - b * b;
  if (den < 1e-9) return base;
  return base.Translated(gp_Vec(a) * ((b * e - d) / den));
}

// a see-through square on the cut plane, big enough to cover the parts
void Viewer::showSectionPlane(const gp_Pln& pln) {
  const gp_Dir n = pln.Axis().Direction();
  double d0 = 0, d1 = 0, size = 2000;
  gp_Pnt c;
  sectionRange(n, d0, d1, &c, &size);
  // the square's middle: the parts' middle carried onto the plane
  const gp_Pnt o = c.Translated(gp_Vec(n) * gp_Vec(c, pln.Location()).Dot(gp_Vec(n)));
  const gp_Pln at(gp_Ax3(o, n, pln.Position().XDirection()));
  const double h = size * 0.6;
  TopoDS_Face f = BRepBuilderAPI_MakeFace(at, -h, h, -h, h).Face();
  showPreview(f, true, rgb(BLUE));
}

void Viewer::sectionMove(const QPoint& pos) {
  if (secStage == 1) {
    // follow the mouse along the face's normal (stays on the face's own line through the clicked point)
    const gp_Pnt base = secFace.Location();
    const gp_Dir n = secFace.Axis().Direction();
    gp_Pnt ro;
    gp_Dir rv;
    if (!ray(pos, ro, rv)) return;
    double t = 0;
    if (std::abs(gp_Vec(n).Dot(gp_Vec(rv))) < 0.995) {
      const gp_Pnt q = nearestOnLine(base, n, ro, rv);
      t = gp_Vec(base, q).Dot(gp_Vec(n));
    }
    const double gs = gridSnap();
    if (gs > 0) t = std::round(t / gs) * gs;
    secOff = -t;  // positive = into the part
    secPln = gp_Pln(base.Translated(gp_Vec(n) * t), n);
    showSectionPlane(secPln);
    setStatus(QString("ลึกจากหน้า %1 มม. · คลิกเพื่อตัดตรงนี้ หรือพิมพ์ระยะแล้ว Enter").arg(n0(secOff)));
    return;
  }
  if (secStage == 2) {
    const Plane3 lv = levelPlane(secA.Z());
    SnapPt s = snapAt(pos, &lv, &secA, 0);
    showSnap(s, &secA);
    gp_Vec d(secA, s.p);
    d.SetZ(0);
    if (d.Magnitude() < 1) return;
    showSectionPlane(gp_Pln(gp_Ax3(secA, gp_Dir(-d.Y(), d.X(), 0), gp_Dir(d))));
    setStatus(QString("แนวตัดยาว %1 มม. · คลิกจุดที่สอง").arg(n0(d.Magnitude())));
    return;
  }
  // waiting: show the snap so the first point of a line lands on the plan
  const Plane3 lv = levelPlane(0);
  SnapPt s = snapAt(pos, &lv, nullptr, 0);
  showSnap(s, nullptr);
}

// ---- steel arm: from the point on the frame, square into the face clicked (a wall, column or beam), short of it by the gap
bool Viewer::armFeature(const Hit& h, Feature& f) const {
  if (bpath.isEmpty() || h.k != Hit::Face || h.face.IsNull()) return false;
  Plane3 pl;
  if (!Model::facePlane(h.face, pl)) return false;
  const gp_Pnt p0 = bpath[0];
  gp_Vec n(pl.n);
  double dist = gp_Vec(pl.o, p0).Dot(n);
  if (dist < 0) n.Reverse(), dist = -dist;  // the face's side the frame is on
  const double gap = std::max(0.0, tp.value("arm.gap", 10));
  if (dist < gap + 20) return false;
  const gp_Pnt end = p0.Translated(n * -(dist - gap));
  f = Feature();
  f.type = FT::Member;
  f.S["group"] = "steel";
  f.S["kind"] = "arm";
  f.S["sec"] = ts.value("arm.sec", "BOX 50x50x2.3");
  f.p3 = {p0, end};
  f.P["gap"] = gap;
  f.P["a"] = tp.value("arm.a", 75);
  f.P["b"] = tp.value("arm.b", 75);
  f.P["t"] = tp.value("arm.t", 6);
  f.P["h"] = tp.value("arm.h", 100);
  f.P["na"] = tp.value("arm.na", 2);
  f.P["da"] = tp.value("arm.da", 12);
  f.P["pa"] = std::max(10.0, tp.value("arm.h", 100) - 2 * std::max(20.0, tp.value("arm.da", 12)));
  f.P["nb"] = tp.value("arm.nb", 1);
  f.P["db"] = tp.value("arm.db", 12);
  f.P["pb"] = 50;
  f.P["two"] = tp.value("arm.two");
  return true;
}

// ---- cut around: the parts picked first are cut where the part clicked last passes through them (with a clearance)
bool Viewer::cutAroundPress(const Hit& h) {
  const bool gather = QApplication::keyboardModifiers() & (Qt::ControlModifier | Qt::ShiftModifier);
  if (!h.body) {
    if (!selMany.isEmpty()) emit pickMany({}, 0);
    setStatus("คลิกแผ่น / ชิ้นที่จะถูกตัดก่อน แล้วคลิกเสา / ชิ้นที่มาชน");
    return true;
  }
  if (selMany.isEmpty() || gather) {
    emit pickMany({h.body}, gather ? (QApplication::keyboardModifiers() & Qt::ShiftModifier ? 2 : 1) : 0);
    setStatus(QString("เลือกไว้ %1 ชิ้น · คลิกเสา / ชิ้นที่มาชน เพื่อตัดหลบ · Ctrl+คลิก เพิ่มชิ้นที่จะตัด").arg(selMany.size()));
    return true;
  }
  if (selMany.contains(h.body)) {
    setStatus("ชิ้นนี้เลือกไว้เป็นชิ้นที่จะถูกตัดแล้ว · คลิกเสา / ชิ้นที่มาชน (ชิ้นอื่น)");
    return true;
  }
  QVector<Feature> fs;
  for (int target : selMany) {
    Feature f;
    f.type = FT::Boolean;
    f.body = target;
    f.src = h.body;
    f.S["op"] = "subtract";
    f.S["kind"] = "around";
    f.P["keep"] = 1;
    f.P["gap"] = std::max(0.0, tp.value("ca.gap", 10));
    fs.push_back(f);
  }
  const int n = fs.size();
  emit pickMany({}, 0);
  QApplication::setOverrideCursor(Qt::WaitCursor);
  emit commitMany(fs, QString("ตัดหลบ %1 ชิ้น").arg(n));
  QApplication::restoreOverrideCursor();
  setStatus(QString("ตัดหลบแล้ว %1 ชิ้น (เผื่อ %2 มม.) · แผ่นคลี่มีรูตามที่ตัด · คลิกแผ่นต่อไปได้").arg(n).arg(n0(tp.value("ca.gap", 10))));
  return true;
}
