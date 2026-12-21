// ChangCAD - viewer tools for the ready-made kits: stairs and spiral stairs, door / window sets put into a wall,
// composite cladding round a part, aluminium notches and drilled holes.
#include "Viewer.h"
#include "Build.h"
#include "Kits.h"
#include "ViewerPrs.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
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
    case Tool::Drill: return true;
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
    default: return false;
  }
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
  hitTest(pos);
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
    default: return QString();
  }
}
