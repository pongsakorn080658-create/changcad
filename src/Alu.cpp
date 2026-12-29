// ChangCAD - aluminium fabrication (see Alu.h).
#include "Alu.h"
#include <TopLoc_Location.hxx>
#include <BRepAlgoAPI_Common.hxx>

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Lin.hxx>
#include <gp_Mat.hxx>

#include <QHash>
#include <QLineF>
#include <QSet>
#include <QMap>
#include <QRegularExpression>
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>

#include "Build.h"
#include "Kits.h"

namespace Alu {

namespace {

QString n0(double v) { return QString::number(v, 'f', std::abs(v - std::round(v)) < 1e-6 ? 0 : 1); }

SkShape movedS(SkShape s, double dx, double dy) {
  if (s.t == "rect" || s.t == "circle" || s.t == "poly") {
    s.v[0] += dx;
    s.v[1] += dy;
  } else {
    for (Seg& g : s.segs) {
      g.a[0] += dx;
      g.a[1] += dy;
      if (g.t == 'L') {
        g.a[2] += dx;
        g.a[3] += dy;
      }
    }
  }
  return s;
}

bool insidePoly(const QVector<QPointF>& p, const QPointF& q) {
  bool in = false;
  for (int i = 0, j = p.size() - 1; i < p.size(); j = i++)
    if (((p[i].y() > q.y()) != (p[j].y() > q.y())) && (q.x() < (p[j].x() - p[i].x()) * (q.y() - p[i].y()) / (p[j].y() - p[i].y()) + p[i].x()))
      in = !in;
  return in;
}

// the outlines that are not holes (for a filled outline of a section)
QVector<SkShape> outerLoops(const QVector<SkShape>& loops) {
  QVector<QVector<QPointF>> pts;
  for (const SkShape& s : loops) pts.push_back(Build::loopPoints(s));
  QVector<SkShape> out;
  for (int i = 0; i < loops.size(); ++i) {
    if (pts[i].isEmpty()) continue;
    bool hole = false;
    for (int j = 0; j < loops.size() && !hole; ++j)
      if (j != i && !pts[j].isEmpty() && insidePoly(pts[j], pts[i][0])) hole = true;
    if (!hole) out.push_back(loops[i]);
  }
  return out;
}

gp_Dir perpTo(const gp_Dir& n) {
  gp_Vec a = std::abs(n.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0);
  return gp_Dir(gp_Vec(n).Crossed(a));
}

// remove the part of s on the side (X - p) . n > 0
TopoDS_Shape halfCut(const TopoDS_Shape& s, const gp_Pnt& p, const gp_Dir& n, double big) {
  gp_Dir xx = perpTo(n);
  gp_Dir yy = n.Crossed(xx);
  gp_Pnt c = p.Translated(gp_Vec(xx) * -big + gp_Vec(yy) * -big);
  TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Ax2(c, n, xx), 2 * big, 2 * big, big).Shape();
  BRepAlgoAPI_Cut op(s, box);
  return op.HasErrors() ? s : op.Shape();
}

double volumeOf(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}

TopoDS_Shape compoundOf(const QVector<TopoDS_Shape>& v) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  int n = 0;
  for (const TopoDS_Shape& s : v)
    if (!s.IsNull()) {
      b.Add(c, s);
      ++n;
    }
  return n ? TopoDS_Shape(c) : TopoDS_Shape();
}

TopoDS_Shape biggestSolid(const TopoDS_Shape& s) {
  TopoDS_Shape best;
  double bv = -1;
  for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
    double v = std::abs(volumeOf(ex.Current()));
    if (v > bv) {
      bv = v;
      best = ex.Current();
    }
  }
  return best;
}

// a box spanned by a corner and three directions (a, b need not be unit-perpendicular to nn, only independent)
TopoDS_Shape slab(const gp_Pnt& c, const gp_Vec& a, const gp_Vec& b, const gp_Vec& w) {
  if (a.Magnitude() < 1e-6 || b.Magnitude() < 1e-6 || w.Magnitude() < 1e-6) return TopoDS_Shape();
  BRepBuilderAPI_MakePolygon mp(c, c.Translated(a), c.Translated(a + b), c.Translated(b), Standard_True);
  BRepBuilderAPI_MakeFace mf(mp.Wire(), Standard_True);
  if (!mf.IsDone()) return TopoDS_Shape();
  TopoDS_Shape s = BRepPrimAPI_MakePrism(mf.Face(), w).Shape();
  if (volumeOf(s) < 0) s.Reverse();
  return s;
}

QVector<double> numsOf(const QString& t) {
  QVector<double> v;
  static const QRegularExpression re("[-+]?\\d*\\.?\\d+");
  auto it = re.globalMatch(t);
  while (it.hasNext()) v.push_back(it.next().captured(0).toDouble());
  return v;
}

}  // namespace

// ---------------------------------------------------------------- profile library
const QVector<LibItem>& library() {
  static const QVector<LibItem> L = [] {
    QVector<LibItem> v;
    auto add = [&](const QString& cat, std::initializer_list<std::pair<const char*, const char*>> items) {
      for (const auto& it : items) v.push_back({QString::fromUtf8(it.first), QString::fromUtf8(it.second), cat});
    };
    add("กล่อง (ท่อเหลี่ยม)", {{"ALU 25.4x25.4x1.2", "กล่อง 1×1 นิ้ว"},
                                 {"ALU 25.4x50.8x1.2", "กล่อง 1×2 นิ้ว"},
                                 {"ALU 25.4x76.2x1.2", "กล่อง 1×3 นิ้ว"},
                                 {"ALU 25.4x101.6x1.2", "กล่อง 1×4 นิ้ว"},
                                 {"ALU 38.1x76.2x1.5", "กล่อง 1½×3 นิ้ว"},
                                 {"ALU 38.1x101.6x1.5", "กล่อง 1½×4 นิ้ว"},
                                 {"ALU 44.5x101.6x1.6", "กล่อง 1¾×4 นิ้ว"},
                                 {"ALU 50.8x50.8x1.5", "กล่อง 2×2 นิ้ว"},
                                 {"ALU 50.8x101.6x1.8", "กล่อง 2×4 นิ้ว"},
                                 {"ALU 50.8x152.4x2.0", "กล่อง 2×6 นิ้ว"},
                                 {"ALU 101.6x101.6x2.0", "กล่อง 4×4 นิ้ว"}});
    add("มัลเลียน / ทรานซัม", {{"MUL 65x150x2.5", "มัลเลียน 65×150"},
                                {"MUL 65x200x3", "มัลเลียน 65×200"},
                                {"MUL 65x250x3", "มัลเลียน 65×250"},
                                {"MUL 75x200x3", "มัลเลียน 75×200 (ยูนิไทซ์)"},
                                {"MUL 75x250x3.2", "มัลเลียน 75×250"},
                                {"TR 65x100x2.2", "ทรานซัม 65×100"},
                                {"TR 65x120x2.5", "ทรานซัม 65×120"},
                                {"TR 75x120x2.5", "ทรานซัม 75×120"}});
    add("ซีรีส์บานเลื่อน", {{"SLF 101.6x38x1.2", "วงกบบานเลื่อน 4 นิ้ว (รางคู่)"},
                            {"SLF 76.2x35x1.1", "วงกบบานเลื่อน 3 นิ้ว (รางคู่)"},
                            {"SLS 35x45x1.2", "บานเลื่อนหน้าต่าง 35×45"},
                            {"SLS 40x55x1.4", "บานเลื่อนประตู 40×55"}});
    add("ซีรีส์บานเปิด / บานกระทุ้ง", {{"CSF 101.6x44.5x1.5", "วงกบบานเปิด 1¾×4 นิ้ว"},
                                       {"CSF 76.2x44.5x1.3", "วงกบบานเปิด 1¾×3 นิ้ว"},
                                       {"CSS 45x50x1.4", "บานเปิด / กระทุ้ง 45×50"},
                                       {"CSS 45x60x1.5", "บานเปิดใหญ่ 45×60"}});
    add("ประตู", {{"DRF 101.6x50.8x1.8", "วงกบประตู 2×4 นิ้ว"},
                  {"DRS 44.5x101.6x2.0", "ขอบบานประตู 1¾×4 นิ้ว"},
                  {"DRS 44.5x152.4x2.2", "ขอบล่างบานประตู 1¾×6 นิ้ว"}});
    add("ฉาก / ราง / แผ่น / ท่อ", {{"L 25.4x25.4x1.5", "ฉากอลู 1×1 นิ้ว"},
                                    {"L 38.1x38.1x2", "ฉากอลู 1½×1½ นิ้ว"},
                                    {"L 50.8x50.8x3", "ฉากอลู 2×2 นิ้ว"},
                                    {"U 25.4x12.7x1.2x1.2", "รางยู 1×½ นิ้ว"},
                                    {"U 25.4x25.4x1.5x1.5", "รางยู 1×1 นิ้ว"},
                                    {"FLAT 25.4x3", "แผ่นแบน 1 นิ้ว × 3"},
                                    {"FLAT 50x3", "แผ่นแบน 50×3"},
                                    {"PIPE 25.4x1.2", "ท่อกลม 1 นิ้ว"},
                                    {"PIPE 50.8x1.5", "ท่อกลม 2 นิ้ว"}});
    return v;
  }();
  return L;
}

QStringList libCats() {
  QStringList c;
  for (const LibItem& it : library())
    if (!c.contains(it.cat)) c << it.cat;
  return c;
}

QString libLabel(const QString& spec) {
  for (const LibItem& it : library())
    if (it.spec == spec) return it.label;
  if (spec.startsWith("USER:")) return spec.mid(5);
  return spec;
}

double densityOf(const QString& spec, const QString& group) {
  Q_UNUSED(spec);
  if (group == "steel") return 7.85;
  if (group == "rc") return 2.4;
  return 2.70;
}

SecProps loopProps(const QVector<SkShape>& loops, double density) {
  SecProps p;
  if (loops.isEmpty()) return p;
  TopoDS_Shape face = Build::sectionFace(loops, Plane3::ground());
  if (face.IsNull()) return p;
  GProp_GProps g;
  BRepGProp::SurfaceProperties(face, g);
  p.area = std::abs(g.Mass());
  if (p.area < 1e-9) return p;
  gp_Pnt c = g.CentreOfMass();
  p.cx = c.X();
  p.cy = c.Y();
  gp_Mat I = g.MatrixOfInertia();
  p.ixx = std::abs(I(1, 1));
  p.iyy = std::abs(I(2, 2));
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  for (const SkShape& s : loops)
    for (const QPointF& q : Build::loopPoints(s)) {
      x0 = std::min(x0, q.x());
      y0 = std::min(y0, q.y());
      x1 = std::max(x1, q.x());
      y1 = std::max(y1, q.y());
    }
  p.box = QRectF(QPointF(x0, y0), QPointF(x1, y1));
  p.kgm = p.area * density * 1e-3;
  p.loops = loops;
  p.ok = true;
  return p;
}

SecProps secProps(const QString& spec, const Model& m, double density) {
  static QHash<QString, SecProps> cache;
  const QString key = spec + "|" + QString::number(density);
  const bool user = spec.startsWith("USER:");
  if (!user) {
    auto it = cache.find(key);
    if (it != cache.end()) return it.value();
  }
  QVector<SkShape> loops;
  QRectF box;
  Feature probe;
  if (!Build::section(spec, m, &probe, loops, box, nullptr)) return SecProps();
  SecProps p = loopProps(loops, density);
  if (!user) cache.insert(key, p);
  return p;
}

// ---------------------------------------------------------------- member axes
namespace {
void frameOf(const gp_Dir& d, double roll, gp_Dir& xs) {
  if (std::abs(d.Z()) < 0.999) xs = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(d)));
  else xs = gp_Dir(1, 0, 0);
  if (std::abs(roll) > 1e-12) xs.Rotate(gp_Ax1(gp_Pnt(0, 0, 0), d), roll);
}

// the member in its own coordinates (as Build::member makes it)
Axis memberLocal(const Model& m, const Feature& f) {
  Axis a;
  QVector<SkShape> loops;
  QRectF box;
  if (f.p3.size() < 2 || !Build::section(f.s("sec"), m, &f, loops, box, nullptr)) return a;
  double sx = 0, sy = 0;
  Build::sectionAnchor(f, box, sx, sy);
  for (const SkShape& s : loops) a.loops.push_back(movedS(s, sx, sy));
  a.env = box.translated(sx, sy);
  a.path = f.p3;
  a.closed = f.p("closed") > 0.5 && f.p3.size() >= 3;
  const double roll = f.p("roll") * M_PI / 180;
  const int N = a.path.size(), S = a.closed ? N : N - 1;
  for (int i = 0; i < S; ++i) {
    gp_Vec v(a.path[i], a.path[(i + 1) % N]);
    gp_Dir d = v.Magnitude() > 1e-9 ? gp_Dir(v) : gp_Dir(1, 0, 0);
    gp_Dir xs;
    frameOf(d, roll, xs);
    a.d.push_back(d);
    a.xs.push_back(xs);
    a.ys.push_back(d.Crossed(xs));
  }
  a.sec = f.s("sec");
  a.group = f.s("group");
  a.feat = f.id;
  a.ok = !a.d.isEmpty();
  return a;
}

bool resolveLocal(const Model& m, int body, int lim, Axis& out, gp_Trsf& T) {
  bool found = false;
  lim = std::min(lim, int(m.feats.size()));
  for (int i = 0; i < lim; ++i) {
    const Feature& f = m.feats[i];
    if (f.off) continue;
    if (f.type == FT::Member && f.body == body) {
      out = memberLocal(m, f);
      T = gp_Trsf();
      found = out.ok;
    } else if (f.type == FT::Copy && f.body == body) {
      Axis s;
      gp_Trsf ts;
      if (resolveLocal(m, f.src, i, s, ts)) {
        out = s;
        T = f.trsf * ts;
        found = true;
      } else {
        found = false;
      }
    } else if (f.type == FT::Move && f.body == body && found) {
      T = f.trsf * T;
    }
  }
  return found;
}
}  // namespace

Axis axisOf(const Model& m, int body, int before) {
  Axis a;
  gp_Trsf T;
  if (!resolveLocal(m, body, before < 0 ? int(m.feats.size()) : before, a, T)) return Axis();
  a.T = T;
  a.body = body;
  for (gp_Pnt& p : a.path) p.Transform(T);
  for (gp_Dir& d : a.d) d.Transform(T);
  for (gp_Dir& d : a.xs) d.Transform(T);
  for (gp_Dir& d : a.ys) d.Transform(T);
  return a;
}

bool memberReinf(const Model& m, int body, const Build::ReinfOpt& o, Feature& out, QString* why) {
  auto fail = [&](const QString& w) {
    if (why) *why = w;
    return false;
  };
  const Axis ax = axisOf(m, body);
  if (!ax.ok || ax.group != "alu" || ax.segs() < 1) return fail("คลิกที่มัลเลียน ทรานซัม หรือโปรไฟล์อลูมิเนียมที่วางเป็นท่อน");
  QRectF hole;
  if (!Build::hollowOf(ax.loops, hole)) return fail("หน้าตัดนี้ตัน ไม่มีช่องให้ใส่เหล็กเสริม");
  const QString spec = Build::reinfSpec(o, hole.width(), hole.height(), hole.height() >= hole.width());
  if (spec.isEmpty()) return fail("ช่องในโปรไฟล์เล็กเกินไปสำหรับระยะเผื่อนี้");
  // the steel's frame on the same axis as the profile's (its own roll may differ: copies turned in place)
  gp_Dir x0;
  frameOf(ax.d[0], 0, x0);
  const double roll = std::atan2(gp_Vec(x0).Crossed(gp_Vec(ax.xs[0])).Dot(gp_Vec(ax.d[0])), gp_Vec(x0).Dot(gp_Vec(ax.xs[0]))) * 180 / M_PI;
  QString name;
  for (const Body& b : m.bodies)
    if (b.id == body) name = b.name;
  out = Feature();
  out.type = FT::Member;
  out.S["group"] = "steel";
  out.S["kind"] = "reinf";
  out.S["sec"] = spec;
  out.S["in"] = name.isEmpty() ? QString("โปรไฟล์") : name;
  out.S["fit"] = QString("%1,%2,%3,%4").arg(hole.left()).arg(hole.top()).arg(hole.right()).arg(hole.bottom());
  out.P["roll"] = roll;
  out.P["ox"] = hole.center().x();
  out.P["oy"] = hole.center().y();
  if (ax.segs() == 1) {
    const gp_Pnt A = ax.path[0], B = ax.path[1];
    out.S["ax"] = QString("%1,%2,%3,%4,%5,%6").arg(A.X(), 0, 'f', 3).arg(A.Y(), 0, 'f', 3).arg(A.Z(), 0, 'f', 3).arg(B.X(), 0, 'f', 3).arg(B.Y(), 0, 'f', 3).arg(B.Z(), 0, 'f', 3);
    out.P["a0"] = 0;
    out.P["len"] = A.Distance(B);
    Build::reinfPlace(out);
  } else {
    out.p3 = ax.path;
    out.P["closed"] = ax.closed ? 1 : 0;
  }
  return true;
}

bool stretchPlan(const Model& m, int body, int end, double len, int& index, Feature& out, QString* what) {
  auto fail = [&](const QString& w) {
    if (what) *what = w;
    return false;
  };
  const Axis a = axisOf(m, body);
  if (!a.ok) return fail("ยืด/หดได้เฉพาะชิ้นที่วางเป็นท่อน (โปรไฟล์อลูมิเนียม เหล็ก เสา คาน)");
  if (a.closed) return fail("กรอบที่ปิดรอบยืด/หดไม่ได้ · แก้ขนาดในแผงค่าแทน");
  // the step that makes this part: the last member or copy on it
  int k = -1;
  for (int i = 0; i < m.feats.size(); ++i) {
    const Feature& f = m.feats[i];
    if (!f.off && f.body == body && (f.type == FT::Member || f.type == FT::Copy)) k = i;
  }
  if (k < 0) return fail("ไม่พบท่อนของชิ้นนี้");
  if (m.feats[k].type == FT::Member) {
    out = m.feats[k];
  } else {
    const Feature& c = m.feats[k];
    if (c.trsf.IsNegative()) return fail("ชิ้นที่สะท้อนมายืด/หดไม่ได้ · ยืดที่ชิ้นต้นแบบแทน");
    // the copy becomes a member of its own, where the copy put it: only when the original had nothing cut on it yet
    int src = -1;
    for (int i = 0; i < k; ++i) {
      const Feature& f = m.feats[i];
      if (!f.off && f.body == c.src && (f.type == FT::Member || f.type == FT::Copy)) src = i;
    }
    if (src < 0 || m.feats[src].type != FT::Member) return fail("ชิ้นนี้คัดลอกต่อกันมาหลายทอด · ยืดที่ชิ้นต้นแบบแทน");
    for (int i = src + 1; i < k; ++i) {
      const Feature& f = m.feats[i];
      if (f.off) continue;
      const bool touches = (f.body == c.src && f.type != FT::Move && f.type != FT::Copy) ||
                           (f.type == FT::Corner && (int(f.p("a")) == c.src || int(f.p("b")) == c.src));
      if (touches) return fail("ชิ้นนี้คัดลอกมาจากชิ้นที่บาก เจาะ หรือต่อมุมแล้ว · ยืดที่ชิ้นต้นแบบ แล้วค่อยคัดลอกใหม่");
    }
    const Axis at = axisOf(m, body, k + 1);
    if (!at.ok) return fail("ไม่พบท่อนของชิ้นนี้");
    out = m.feats[src];
    out.id = c.id;
    out.body = body;
    out.p3 = at.path;
  }
  QVector<gp_Pnt>& p = out.p3;
  if (p.size() < 2) return fail("ไม่พบท่อนของชิ้นนี้");
  double total = 0;
  for (int i = 0; i + 1 < p.size(); ++i) total += p[i].Distance(p[i + 1]);
  if (len < 1) return fail("ความยาวต้องมากกว่า 0");
  const double delta = len - total;
  const int i0 = end == 0 ? 1 : p.size() - 2, i1 = end == 0 ? 0 : p.size() - 1;  // the end segment: fixed point, moving end
  gp_Vec v(p[i0], p[i1]);
  const double segLen = v.Magnitude();
  if (segLen < 1e-9) return fail("ท่อนนี้ยาว 0");
  if (segLen + delta < 1) return fail(QString("สั้นเกินไป · ท่อนปลายนี้ยาว %1 มม. หดได้ไม่เกินนั้น").arg(QString::number(segLen, 'f', 0)));
  p[i1] = p[i0].Translated(v.Normalized() * (segLen + delta));
  index = k;
  if (what)
    *what = QString("%1จาก %2 เป็น %3 มม.").arg(delta >= 0 ? "ยืด" : "หด", QString::number(total, 'f', 0), QString::number(len, 'f', 0)) +
            (m.feats[k].type == FT::Copy ? " (ชิ้นนี้แยกเป็นท่อนของตัวเองแล้ว ไม่กระทบชิ้นต้นแบบ)" : "");
  return true;
}

// ---------------------------------------------------------------- corners
QStringList cornerKinds() { return {"ตัดชนมุม 45° (มุมเฉียง)", "ชนฉาก (ตัดตรง)", "บากตามรูปหน้าตัด"}; }
QString cornerKindKey(int i) { return i == 1 ? "butt" : i == 2 ? "cope" : "miter"; }
int cornerKindIndex(const QString& k) { return k == "butt" ? 1 : k == "cope" ? 2 : 0; }

namespace {
double sizeOf(const Axis& a) { return std::hypot(a.env.width(), a.env.height()); }

// extent of a member's section box along a direction (from its axis)
std::pair<double, double> extentAlong(const Axis& a, int seg, const gp_Vec& dir) {
  double lo = 1e300, hi = -1e300;
  const QRectF& e = a.env;
  for (QPointF c : {e.topLeft(), e.topRight(), e.bottomLeft(), e.bottomRight()}) {
    double v = dir.Dot(gp_Vec(a.xs[seg]) * c.x() + gp_Vec(a.ys[seg]) * c.y());
    lo = std::min(lo, v);
    hi = std::max(hi, v);
  }
  return {lo, hi};
}

// closest point of line (p1, v1) to line (p2, v2), on line 1
bool lineMeet(const gp_Pnt& p1, const gp_Vec& v1, const gp_Pnt& p2, const gp_Vec& v2, gp_Pnt& out) {
  gp_Vec a = v1.Normalized(), b = v2.Normalized();
  double bb = a.Dot(b), den = 1 - bb * bb;
  if (den < 1e-9) return false;
  gp_Vec w0(p2, p1);
  double d = a.Dot(w0), e = b.Dot(w0);
  double s = (bb * e - d) / den;
  out = p1.Translated(a * s);
  return true;
}

double sawAngle(const gp_Dir& n, const gp_Dir& u) {
  double c = std::min(1.0, std::abs(n.Dot(u)));
  return 90 - std::acos(c) * 180 / M_PI;
}
}  // namespace

CornerGeo cornerGeo(const Model& m, const Feature& f, int idx) {
  CornerGeo g;
  const int ba = int(f.p("a")), bb = int(f.p("b"));
  g.A = axisOf(m, ba, idx);
  g.B = axisOf(m, bb, idx);
  if (!g.A.ok || !g.B.ok) {
    g.err = "ต่อมุมได้เฉพาะชิ้นอลูมิเนียม / เหล็กที่วางเป็นท่อน";
    return g;
  }
  if (ba == bb) {
    g.err = "เลือกชิ้นเดียวกันสองครั้ง";
    return g;
  }
  const double sA = sizeOf(g.A), sB = sizeOf(g.B), tol = sA + sB + 50;
  double best = 1e300, bs = 0, br = 0;
  for (int i = 0; i < g.A.segs(); ++i)
    for (int j = 0; j < g.B.segs(); ++j) {
      const gp_Pnt a0 = g.A.path[i], b0 = g.B.path[j];
      const gp_Vec da(g.A.d[i]), db(g.B.d[j]);
      const double LA = g.A.segLen(i), LB = g.B.segLen(j);
      const double b = da.Dot(db), den = 1 - b * b;
      if (den < 1e-4) continue;  // parallel
      gp_Vec w0(b0, a0);
      const double d = da.Dot(w0), e = db.Dot(w0);
      const double s = (b * e - d) / den, r = (e - b * d) / den;
      const gp_Pnt P = a0.Translated(da * s), Q = b0.Translated(db * r);
      const double outA = s < 0 ? -s : s > LA ? s - LA : 0, outB = r < 0 ? -r : r > LB ? r - LB : 0;
      const double dist = P.Distance(Q);
      if (outA > tol || outB > tol || dist > tol) continue;
      const double score = dist + outA + outB;
      if (score < best) {
        best = score;
        g.segA = i, g.segB = j, bs = s, br = r;
        g.XA = P, g.XB = Q;
      }
    }
  if (best > 1e299) {
    g.err = "สองชิ้นไม่ได้มาชนกัน (หรือขนานกัน) · ลากปลายท่อนให้ถึงกันก่อน";
    return g;
  }
  auto endOf = [](const Axis& a, int seg, double s, double tolEnd) {
    if (a.closed) return -1;
    const double L = a.segLen(seg);
    const bool atStart = seg == 0 && s < tolEnd, atEnd = seg == a.segs() - 1 && s > L - tolEnd;
    if (atStart && atEnd) return s < L - s ? 0 : 1;
    return atStart ? 0 : atEnd ? 1 : -1;
  };
  g.endA = endOf(g.A, g.segA, bs, sB / 2 + 40);
  g.endB = endOf(g.B, g.segB, br, sA / 2 + 40);
  g.uA = g.endA == 1 ? gp_Dir(-gp_Vec(g.A.d[g.segA])) : g.A.d[g.segA];
  g.uB = g.endB == 1 ? gp_Dir(-gp_Vec(g.B.d[g.segB])) : g.B.d[g.segB];
  gp_Vec nv = gp_Vec(g.uA).Crossed(gp_Vec(g.uB));
  if (nv.Magnitude() < 1e-6) {
    g.err = "สองท่อนขนานกัน ต่อมุมไม่ได้";
    return g;
  }
  g.nn = gp_Dir(nv);
  if (g.endA < 0 && g.endB < 0) {
    g.err = "ทั้งสองท่อนวิ่งผ่านกัน ไม่มีปลายให้ต่อ · ลากปลายท่อนหนึ่งไปชนอีกท่อน";
    return g;
  }

  // cuts: M is cut against O
  auto cutIn = [&](const Axis& M, const gp_Dir& uM, const Axis& O, int segO, const gp_Pnt& XO, bool farSide, int end) {
    EndCut c;
    gp_Vec tO = gp_Vec(g.nn).Crossed(gp_Vec(O.d[segO]));
    tO.Normalize();
    if (tO.Dot(gp_Vec(uM)) < 0) tO.Reverse();
    auto [lo, hi] = extentAlong(O, segO, tO);
    c.kind = 1;
    c.end = end;
    c.p = farSide ? XO.Translated(tO * lo) : XO.Translated(tO * hi);
    c.n = gp_Dir(-tO);
    c.angle = sawAngle(c.n, uM);
    Q_UNUSED(M);
    return c;
  };
  auto miter = [&](const gp_Dir& uM, const gp_Dir& uO, int end) {
    EndCut c;
    c.kind = 1;
    c.end = end;
    c.p = gp_Pnt((g.XA.XYZ() + g.XB.XYZ()) / 2);
    c.n = gp_Dir(gp_Vec(uO) - gp_Vec(uM));
    c.angle = sawAngle(c.n, uM);
    return c;
  };
  const QString k = f.s("kind", "miter");
  const bool aEnds = g.endA >= 0, bEnds = g.endB >= 0;
  if (k == "miter" && aEnds && bEnds) {
    g.cutA = miter(g.uA, g.uB, g.endA);
    g.cutB = miter(g.uB, g.uA, g.endB);
  } else {
    // the part that stops against the other: b when it ends there, else a
    const bool bStops = bEnds;
    if (bStops) {
      g.cutB = cutIn(g.B, g.uB, g.A, g.segA, g.XA, false, g.endB);
      if (k == "cope") g.cutB.kind = 2, g.cutB.angle = 90;
      if (aEnds) g.cutA = cutIn(g.A, g.uA, g.B, g.segB, g.XB, true, g.endA);
    } else {
      g.cutA = cutIn(g.A, g.uA, g.B, g.segB, g.XB, false, g.endA);
      if (k == "cope") g.cutA.kind = 2, g.cutA.angle = 90;
    }
  }
  if (f.p("cleat", 1) > 0.5) {
    g.cleats = (aEnds && bEnds) ? 1 : 2;
    g.screws = 4 * g.cleats;
  }
  g.ok = true;
  return g;
}

namespace {
// lengthen a member past the corner and cut its end
TopoDS_Shape endWork(const TopoDS_Shape& shape, const Axis& M, int seg, const gp_Pnt& XM, const gp_Dir& uM, const EndCut& c,
                     const Axis& O, int segO, const gp_Pnt& XO, QString& err) {
  if (c.kind == 0 || shape.IsNull()) return shape;
  const gp_Pnt E = c.end == 0 ? M.path.first() : M.path.last();
  const double into = gp_Vec(XM, E).Dot(gp_Vec(uM));
  const double out = 1.5 * sizeOf(O) + 20;
  const double len = into + 5 + out;
  TopoDS_Shape s = shape;
  if (len > 1) {
    Plane3 pl;
    pl.o = XM.Translated(gp_Vec(uM) * (into + 5));
    pl.n = M.d[seg];
    pl.x = M.xs[seg];
    TopoDS_Shape face = Build::sectionFace(M.loops, pl);
    if (!face.IsNull()) {
      TopoDS_Shape stub = BRepPrimAPI_MakePrism(face, gp_Vec(uM) * -len).Shape();
      if (volumeOf(stub) < 0) stub.Reverse();
      BRepAlgoAPI_Fuse op(s, stub);
      if (!op.HasErrors()) s = Model::unified(op.Shape());
      else err = "ต่อปลายท่อนให้ถึงมุมไม่สำเร็จ";
    }
  }
  const double big = 10 * (sizeOf(M) + sizeOf(O)) + 5000;
  if (c.kind == 1) return halfCut(s, c.p, c.n, big);
  // cope: take away the other part's filled outline
  Plane3 po;
  po.o = XO.Translated(gp_Vec(O.d[segO]) * -big);
  po.n = O.d[segO];
  po.x = O.xs[segO];
  TopoDS_Shape of = Build::sectionFace(outerLoops(O.loops), po);
  if (of.IsNull()) return halfCut(s, c.p, c.n, big);
  TopoDS_Shape tool = BRepPrimAPI_MakePrism(of, gp_Vec(O.d[segO]) * (2 * big)).Shape();
  BRepAlgoAPI_Cut op(s, tool);
  if (op.HasErrors()) {
    err = "บากตามรูปหน้าตัดไม่สำเร็จ";
    return halfCut(s, c.p, c.n, big);
  }
  TopoDS_Shape keep = biggestSolid(op.Shape());
  return keep.IsNull() ? s : keep;
}
}  // namespace

CornerOut corner(const Model& m, const Feature& f, int idx) {
  CornerOut out;
  CornerGeo g = cornerGeo(m, f, idx);
  if (!g.ok) {
    out.err = g.err;
    return out;
  }
  const int ba = int(f.p("a")), bb = int(f.p("b"));
  out.a = endWork(m.shape.value(ba), g.A, g.segA, g.XA, g.uA, g.cutA, g.B, g.segB, g.XB, out.err);
  out.b = endWork(m.shape.value(bb), g.B, g.segB, g.XB, g.uB, g.cutB, g.A, g.segA, g.XA, out.err);
  if (g.cleats == 0) return out;

  // angle cleats in the inside corners, two screws in each leg
  const double Lc = std::clamp(0.6 * std::min(g.A.env.width(), g.A.env.height()) + 10, 25.0, 60.0), tc = 2.5;
  auto [alo, ahi] = extentAlong(g.A, g.segA, gp_Vec(g.nn));
  auto [blo, bhi] = extentAlong(g.B, g.segB, gp_Vec(g.nn));
  double w0 = std::max(alo, blo), w1 = std::min(ahi, bhi);
  if (w1 - w0 < 8) w0 = std::min(alo, blo), w1 = std::max(ahi, bhi);
  const double wc = std::max(8.0, w1 - w0 - 6), wm = (w0 + w1) / 2;
  QVector<TopoDS_Shape> cl, sc;
  auto place = [&](const gp_Pnt& I, const gp_Vec& a1, const gp_Vec& b1, const gp_Vec& a2, const gp_Vec& b2) {
    const gp_Vec N(g.nn);
    const gp_Pnt c = I.Translated(N * (wm - wc / 2));
    TopoDS_Shape l1 = slab(c, a1 * Lc, b1 * tc, N * wc), l2 = slab(c, a2 * Lc, b2 * tc, N * wc);
    if (l1.IsNull() || l2.IsNull()) return;
    BRepAlgoAPI_Fuse op(l1, l2);
    cl.push_back(op.HasErrors() ? compoundOf({l1, l2}) : Model::unified(op.Shape()));
    for (auto leg : {std::make_pair(a1, b1), std::make_pair(a2, b2)})
      for (double fr : {0.3, 0.7}) {
        gp_Pnt p = I.Translated(leg.first * (0.62 * Lc) + N * (wm - wc / 2 + fr * wc) + leg.second * tc);
        gp_Dir up(leg.second);
        sc.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(p, up), 3.8, 2.2).Shape());
        sc.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(p, gp_Dir(-leg.second)), 2.1, tc + 12).Shape());
      }
  };
  // the line along a member's face, offset to the side `t`
  auto faceLine = [&](const Axis& M, int seg, const gp_Pnt& X, const gp_Vec& t, gp_Pnt& p) {
    auto [lo, hi] = extentAlong(M, seg, t);
    p = X.Translated(t * hi);
  };
  auto inPlanePerp = [&](const gp_Dir& u) {
    gp_Vec t = gp_Vec(g.nn).Crossed(gp_Vec(u));
    return t.Normalized();
  };
  const bool both = g.endA >= 0 && g.endB >= 0;
  if (both) {
    gp_Vec tB = inPlanePerp(g.uB), tA = inPlanePerp(g.uA);
    if (tB.Dot(gp_Vec(g.uA)) < 0) tB.Reverse();
    if (tA.Dot(gp_Vec(g.uB)) < 0) tA.Reverse();
    gp_Pnt pA, pB, I;
    faceLine(g.A, g.segA, g.XA, tA, pA);
    faceLine(g.B, g.segB, g.XB, tB, pB);
    if (lineMeet(pB, gp_Vec(g.uB), pA, gp_Vec(g.uA), I)) place(I, gp_Vec(g.uB), tB, gp_Vec(g.uA), tA);
  } else {
    const bool bEnds = g.endB >= 0;
    const Axis& E = bEnds ? g.B : g.A;
    const Axis& R = bEnds ? g.A : g.B;
    const int segE = bEnds ? g.segB : g.segA, segR = bEnds ? g.segA : g.segB;
    const gp_Dir uE = bEnds ? g.uB : g.uA;
    const gp_Pnt XE = bEnds ? g.XB : g.XA, XR = bEnds ? g.XA : g.XB;
    const gp_Vec dR(R.d[segR]);
    gp_Vec tR = inPlanePerp(R.d[segR]);
    if (tR.Dot(gp_Vec(uE)) < 0) tR.Reverse();
    gp_Pnt pR;
    faceLine(R, segR, XR, tR, pR);
    for (double sg : {1.0, -1.0}) {
      gp_Vec tE = inPlanePerp(uE) * sg;
      gp_Pnt pE, I;
      faceLine(E, segE, XE, tE, pE);
      if (!lineMeet(pE, gp_Vec(uE), pR, dR, I)) continue;
      gp_Vec a2 = dR.Dot(tE) >= 0 ? dR : dR.Reversed();
      place(I, gp_Vec(uE), tE, a2, tR);
    }
  }
  out.cleats = compoundOf(cl);
  out.screws = compoundOf(sc);
  return out;
}

QVector<Feature> autoCorners(const Model& m, const QString& kind, bool cleat, QString* report) {
  QVector<int> ids;
  for (const Body& b : m.bodies) {
    if (!m.shape.contains(b.id)) continue;
    Axis a = axisOf(m, b.id);
    if (a.ok && (a.group == "alu" || a.group == "steel")) ids.push_back(b.id);
  }
  QSet<QPair<int, int>> done;
  for (const Feature& f : m.feats)
    if (f.type == FT::Corner && !f.off) {
      int a = int(f.p("a")), b = int(f.p("b"));
      done.insert({std::min(a, b), std::max(a, b)});
    }
  QVector<Feature> out;
  int nL = 0, nT = 0;
  for (int i = 0; i < ids.size(); ++i)
    for (int j = i + 1; j < ids.size(); ++j) {
      if (done.contains({std::min(ids[i], ids[j]), std::max(ids[i], ids[j])})) continue;
      Feature f;
      f.type = FT::Corner;
      f.P["a"] = ids[i];
      f.P["b"] = ids[j];
      f.S["kind"] = kind;
      f.P["cleat"] = cleat ? 1 : 0;
      CornerGeo g = cornerGeo(m, f, m.feats.size());
      if (!g.ok) continue;
      if (g.endA >= 0 && g.endB >= 0) {
        ++nL;
      } else {
        // a T: the part that runs through is the main one, the other is cut to it
        if (g.endA >= 0) std::swap(f.P["a"], f.P["b"]);
        if (kind == "miter") f.S["kind"] = "butt";
        ++nT;
      }
      out.push_back(f);
    }
  if (report) *report = QString("มุมฉาก/มุมเฉียง %1 จุด · ชนตัว T %2 จุด").arg(nL).arg(nT);
  return out;
}

void endCutsOf(const Model& m, int body, int before, EndCut& start, EndCut& end) {
  const int lim = before < 0 ? int(m.feats.size()) : std::min(before, int(m.feats.size()));
  for (int i = 0; i < lim; ++i) {
    const Feature& f = m.feats[i];
    if (f.off) continue;
    if (f.type == FT::Copy && f.body == body) endCutsOf(m, f.src, i, start, end);
    if (f.type != FT::Corner) continue;
    const bool isA = int(f.p("a")) == body, isB = int(f.p("b")) == body;
    if (!isA && !isB) continue;
    CornerGeo g = cornerGeo(m, f, i);
    if (!g.ok) continue;
    const EndCut& c = isA ? g.cutA : g.cutB;
    if (c.kind == 0) continue;
    if (c.end == 0) start = c;
    else if (c.end == 1) end = c;
  }
}

// ---------------------------------------------------------------- frames divided into bays
QStringList cellCodes() { return {"F", "S", "C", "A", "D"}; }
QStringList cellNames() { return {"ช่องแสงติดตาย", "บานเลื่อน", "บานเปิด", "บานกระทุ้ง", "บานประตู"}; }

bool hasGrid(const Feature& f) { return f.s("grid") == "1"; }

bool gridHasDoor(const Grid& g) { return !g.cells.isEmpty() && g.cells[0].contains("D"); }

Grid gridOf(const Feature& f) {
  Grid g;
  const double w = f.p("w", 900);
  if (hasGrid(f)) {
    for (double v : numsOf(f.s("rows"))) g.rows.push_back(v);
    std::sort(g.rows.begin(), g.rows.end());
    const QStringList cr = f.s("cols").split('|');
    const QStringList cc = f.s("cells").split('|');
    for (int r = 0; r <= g.rows.size(); ++r) {
      QVector<double> cols;
      if (r < cr.size())
        for (double v : numsOf(cr[r])) cols.push_back(v);
      std::sort(cols.begin(), cols.end());
      g.cols.push_back(cols);
      QStringList cells;
      if (r < cc.size())
        for (const QString& c : cc[r].split(',', Qt::SkipEmptyParts)) cells << (cellCodes().contains(c.trimmed()) ? c.trimmed() : QString("F"));
      while (cells.size() < cols.size() + 1) cells << "F";
      while (cells.size() > cols.size() + 1) cells.removeLast();
      g.cells.push_back(cells);
    }
    return g;
  }
  const int kind = int(f.p("kind"));
  QVector<double> mid{w / 2};
  switch (kind) {
    case 0: g.cols = {{}}, g.cells = {{"D"}}; break;
    case 1: g.cols = {mid}, g.cells = {{"D", "D"}}; break;
    case 2:
    case 3: g.cols = {mid}, g.cells = {{"S", "S"}}; break;
    case 4: g.cols = {mid}, g.cells = {{"C", "C"}}; break;
    case 5: g.cols = {{}}, g.cells = {{"A"}}; break;
    default: g.cols = {{}}, g.cells = {{"F"}}; break;
  }
  return g;
}

void setGrid(Feature& f, const Grid& g) {
  QStringList rows, cols, cells;
  for (double v : g.rows) rows << n0(v);
  for (const QVector<double>& r : g.cols) {
    QStringList c;
    for (double v : r) c << n0(v);
    cols << c.join(",");
  }
  for (const QStringList& r : g.cells) cells << r.join(",");
  f.S["grid"] = "1";
  f.S["rows"] = rows.join(",");
  f.S["cols"] = cols.join("|");
  f.S["cells"] = cells.join("|");
}

namespace {
struct GridDims {
  double w, h, fw, fb;
};
GridDims dimsOf(const Feature& f, const Grid& g) {
  GridDims d;
  d.w = std::max(200.0, f.p("w", 900));
  d.h = std::max(200.0, f.p("h", 2000));
  d.fw = std::clamp(f.p("fw", 50), 15.0, d.w / 4);
  const bool door = hasGrid(f) ? gridHasDoor(g) : Build::openingIsDoor(int(f.p("kind")));
  d.fb = door ? 15 : d.fw;
  return d;
}
// bottom and top of a row's clear opening
std::pair<double, double> rowBand(const Grid& g, const GridDims& d, int r) {
  double b = r == 0 ? d.fb : g.rows[r - 1] + d.fw / 2;
  double t = r == g.rows.size() ? d.h - d.fw : g.rows[r] + d.fw / 2 - d.fw;
  return {b, t};
}
// left and right of a cell's clear opening
std::pair<double, double> colBand(const Grid& g, const GridDims& d, int r, int c) {
  const QVector<double>& cols = g.cols[r];
  double l = c == 0 ? d.fw : cols[c - 1] + d.fw / 2;
  double rr = c == cols.size() ? d.w - d.fw : cols[c] - d.fw / 2;
  return {l, rr};
}
int rowAt(const Grid& g, double y) {
  int r = 0;
  while (r < g.rows.size() && y > g.rows[r]) ++r;
  return r;
}
int colAt(const Grid& g, int r, double x) {
  int c = 0;
  while (c < g.cols[r].size() && x > g.cols[r][c]) ++c;
  return c;
}
void spreadEqual(QVector<double>& v, double lo, double hi, double bar) {
  const int n = v.size();
  if (n == 0) return;
  const double cell = (hi - lo - n * bar) / (n + 1);
  for (int k = 0; k < n; ++k) v[k] = lo + (k + 1) * cell + k * bar + bar / 2;
}
}  // namespace

bool gridCellAt(const Feature& f, double x, double y, int& row, int& col, QRectF& rect) {
  Grid g = gridOf(f);
  GridDims d = dimsOf(f, g);
  if (x < 0 || x > d.w || y < 0 || y > d.h) return false;
  row = rowAt(g, y);
  col = colAt(g, row, x);
  auto [b, t] = rowBand(g, d, row);
  auto [l, r] = colBand(g, d, row, col);
  rect = QRectF(QPointF(l, b), QPointF(r, t));
  return true;
}

bool gridEdit(Feature& f, int mode, double x, double y, const QString& cell, bool equal, double snap, QString* what) {
  Grid g = gridOf(f);
  GridDims d = dimsOf(f, g);
  auto say = [&](const QString& s) {
    if (what) *what = s;
  };
  auto snapTo = [&](double v) { return snap > 0.5 ? std::round(v / snap) * snap : v; };
  const int r = rowAt(g, y);
  if (mode == 0) {
    const double xs = snapTo(x);
    if (xs < d.fw + 120 || xs > d.w - d.fw - 120) {
      say("ใกล้ขอบวงกบเกินไป");
      return false;
    }
    for (double c : g.cols[r])
      if (std::abs(c - xs) < d.fw + 120) {
        say("ใกล้เสากลางเดิมเกินไป");
        return false;
      }
    int at = colAt(g, r, xs);
    g.cols[r].insert(at, xs);
    g.cells[r].insert(at + 1, g.cells[r][at]);
    if (equal) spreadEqual(g.cols[r], d.fw, d.w - d.fw, d.fw);
    say(QString("แบ่งแนวตั้งที่ %1 มม. จากซ้าย").arg(n0(g.cols[r][std::min(at, int(g.cols[r].size()) - 1)])));
  } else if (mode == 1) {
    const double ys = snapTo(y);
    if (ys < d.fb + 150 || ys > d.h - d.fw - 150) {
      say("ใกล้ขอบวงกบเกินไป");
      return false;
    }
    for (double v : g.rows)
      if (std::abs(v - ys) < d.fw + 150) {
        say("ใกล้คานกลางเดิมเกินไป");
        return false;
      }
    g.rows.insert(r, ys);
    // above sliding sashes or door leaves: one fixed light across (a fanlight); else the same bays as below
    const bool keep = !g.cells[r].contains("S") && !g.cells[r].contains("D");
    g.cols.insert(r + 1, keep ? g.cols[r] : QVector<double>());
    g.cells.insert(r + 1, keep ? g.cells[r] : QStringList{"F"});
    if (equal) spreadEqual(g.rows, d.fb, d.h - d.fw, d.fw);
    say(QString("แบ่งแนวนอนที่ %1 มม. จากล่าง").arg(n0(ys)));
  } else if (mode == 2) {
    const int c = colAt(g, r, x);
    if (cell == "D" && r != 0) {
      say("ใส่บานประตูได้เฉพาะช่องแถวล่าง");
      return false;
    }
    if (g.cells[r][c] == cell) return false;
    g.cells[r][c] = cell;
    const int k = cellCodes().indexOf(cell);
    say("ช่องนี้เป็น" + cellNames().value(k < 0 ? 0 : k));
  } else {
    int bestV = -1, bestH = -1;
    double dv = 1e300, dh = 1e300;
    for (int k = 0; k < g.cols[r].size(); ++k)
      if (std::abs(g.cols[r][k] - x) < dv) dv = std::abs(g.cols[r][k] - x), bestV = k;
    for (int k = 0; k < g.rows.size(); ++k)
      if (std::abs(g.rows[k] - y) < dh) dh = std::abs(g.rows[k] - y), bestH = k;
    if (bestV >= 0 && dv <= dh && dv < 200) {
      g.cols[r].remove(bestV);
      g.cells[r].removeAt(bestV + 1);
      say("ลบเส้นแบ่งแนวตั้งแล้ว");
    } else if (bestH >= 0 && dh < 200) {
      g.rows.remove(bestH);
      g.cols.remove(bestH + 1);
      g.cells.removeAt(bestH + 1);
      say("ลบเส้นแบ่งแนวนอนแล้ว");
    } else {
      say("คลิกใกล้เส้นแบ่งที่จะลบ");
      return false;
    }
  }
  setGrid(f, g);
  return true;
}

void gridSpread(Feature& f) {
  Grid g = gridOf(f);
  GridDims d = dimsOf(f, g);
  spreadEqual(g.rows, d.fb, d.h - d.fw, d.fw);
  for (QVector<double>& c : g.cols) spreadEqual(c, d.fw, d.w - d.fw, d.fw);
  setGrid(f, g);
}

GridLayout layoutOf(const Feature& f) {
  GridLayout L;
  Grid g = gridOf(f);
  GridDims d = dimsOf(f, g);
  L.w = d.w, L.h = d.h, L.fw = d.fw, L.fb = d.fb;
  for (int r = 0; r < g.rows.size(); ++r) {
    L.bars.push_back(QRectF(QPointF(d.fw, g.rows[r] - d.fw / 2), QPointF(d.w - d.fw, g.rows[r] + d.fw / 2)));
    L.barVertical.push_back(false);
  }
  for (int r = 0; r <= g.rows.size(); ++r) {
    auto [b, t] = rowBand(g, d, r);
    const QStringList& cells = g.cells[r];
    for (int c = 0; c < g.cols[r].size(); ++c) {
      // two sliding sashes side by side share the opening: no mullion between them
      if (cells.value(c) == "S" && cells.value(c + 1) == "S") continue;
      L.bars.push_back(QRectF(QPointF(g.cols[r][c] - d.fw / 2, b), QPointF(g.cols[r][c] + d.fw / 2, t)));
      L.barVertical.push_back(true);
    }
    int sIndex = 0;
    for (int c = 0; c < cells.size(); ++c) {
      Bay bay;
      bay.row = r, bay.col = c, bay.type = cells[c];
      auto [l, rr] = colBand(g, d, r, c);
      const bool sL = c > 0 && cells[c - 1] == "S" && cells[c] == "S", sR = c + 1 < cells.size() && cells[c + 1] == "S" && cells[c] == "S";
      // sliding neighbours: the opening runs to the middle of where a mullion would be
      if (sL) l = g.cols[r][c - 1];
      if (sR) rr = g.cols[r][c];
      bay.clear = QRectF(QPointF(l, b), QPointF(rr, t));
      const QString& T = bay.type;
      if (T == "S") {
        bay.sash = QRectF(QPointF(l - (sL ? 25 : 0), b + 5), QPointF(rr + (sR ? 25 : 0), t - 5));
        bay.depth = (sIndex++ % 2 == 0) ? -22 : 22;
      } else if (T == "C" || T == "D") {
        const bool pairL = c > 0 && cells[c - 1] == T, pairR = c + 1 < cells.size() && cells[c + 1] == T;
        bay.hinge = (pairL && !pairR) ? 1 : 0;
        bay.sash = T == "D" ? QRectF(QPointF(l + 3, b + 8), QPointF(rr - 3, t - 3)) : QRectF(QPointF(l + 2, b + 2), QPointF(rr - 2, t - 2));
      } else if (T == "A") {
        bay.hinge = 2;
        bay.sash = QRectF(QPointF(l + 2, b + 2), QPointF(rr - 2, t - 2));
      } else {
        bay.sash = QRectF(QPointF(l - 8, b - 8), QPointF(rr + 8, t + 8));
      }
      L.bays.push_back(bay);
    }
  }
  return L;
}

// ---------------------------------------------------------------- hardware and glass
namespace {
// unitized: the halves of the mullion lines (the left unit's half is male, the right unit's female)
void unitHalves(const Build::CwLayout& c, int& male, int& female) {
  male = female = 0;
  for (const Build::CwSide& S : c.sides) {
    const int nb = S.pos.size() - 1;
    for (int k = 0; k <= nb; ++k) {
      if (!S.mull[k]) continue;
      if (k > 0) ++male;
      if (k < nb || (S.c1 && c.corner == 0)) ++female;
    }
  }
}
}  // namespace

QVector<HwRow> hardware(const Model& m) {
  std::map<QString, HwRow> rows;
  QStringList order;
  auto add = [&](const QString& group, const QString& item, const QString& spec, const QString& unit, double qty, const QString& from) {
    if (qty <= 0) return;
    const QString key = group + "|" + item + "|" + spec + "|" + unit;
    auto it = rows.find(key);
    if (it == rows.end()) {
      it = rows.emplace(key, HwRow{group, item, spec, unit, 0, QString()}).first;
      order << key;
    }
    it->second.qty += qty;
    if (!from.isEmpty() && !it->second.from.split(", ").contains(from)) it->second.from += (it->second.from.isEmpty() ? "" : ", ") + from;
  };
  auto nameOf = [&](int id, const QString& def) {
    for (const Body& b : m.bodies)
      if (b.id == id) return b.name;
    return def;
  };
  const QString G1 = "อุปกรณ์ประตูหน้าต่าง", G2 = "ยึดติดตั้ง", G3 = "ข้อต่อโครงอลูมิเนียม", G4 = "ยาง / ซิลิโคน", G5 = "กระจก";
  double glassArea = 0;
  auto pane = [&](double w, double h, const QString& what, const QString& from, const QString& note = QString(), double area = -1, double perim = -1) {
    if (w < 1 || h < 1) return;
    add(G5, what, QString("%1 × %2%3").arg(n0(std::round(w)), n0(std::round(h)), note), "แผ่น", 1, from);
    add(G4, "ยางอัดกระจก (สองด้าน)", "", "ม.", 2 * (perim > 0 ? perim : 2 * (w + h)) / 1000, from);
    glassArea += (area > 0 ? area : w * h) / 1e6;
  };
  for (int idx = 0; idx < m.feats.size(); ++idx) {
    const Feature& f = m.feats[idx];
    if (f.off) continue;
    if (f.type == FT::Part && f.s("kind") == "angle") {
      // a standalone angle: the anchors in leg A's holes, the bolts in leg B's (through the mullion when drilled)
      const Build::AngleBolts ab = Build::angleBolts(f);
      const QString who = nameOf(f.body, "เหล็กฉาก");
      if (ab.nA) add(G2, "พุกเหล็ก / พุกเคมี ยึดเหล็กฉาก (ขา A)", QString("M%1 × %2").arg(n0(ab.mA), n0(ab.lenA)), "ตัว", ab.nA, who);
      if (ab.nB)
        add(G2, ab.through ? "สลักเกลียว ทะลุเสา + แหวน + หัวน็อต 2 ตัว (ขา B)" : "สลักเกลียว + แหวน + หัวน็อต (ขา B)",
            QString("M%1 × %2").arg(n0(ab.mB), n0(ab.lenB)), "ชุด", ab.nB, who);
      continue;
    }
    if (f.type == FT::Member && f.s("kind") == "arm" && f.p3.size() == 2) {
      // steel arms: anchors through the angle into the wall, bolts through the angle and the arm
      const Build::ArmGeo g = Build::armGeo(f, f.p3[0], f.p3[1], 25);
      const QString who = nameOf(f.body, "ขาเหล็ก");
      if (g.ok) {
        if (!g.ha.isEmpty())
          add(G2, "พุกเหล็ก / พุกเคมี ยึดฉากขาเหล็กเข้าผนัง", QString("M%1").arg(n0(std::max(4.0, g.ha[0].d - 2))), "ตัว", g.ha.size() * g.sides, who);
        if (!g.hb.isEmpty())
          add(G2, "น็อต + แหวน ยึดฉากกับขาเหล็ก", QString("M%1").arg(n0(std::max(4.0, g.hb[0].d - 2))), "ชุด", g.hb.size() * g.sides, who);
      }
      continue;
    }
    if (f.type == FT::Opening) {
      const QString who = nameOf(f.body, "ประตูหน้าต่าง");
      GridLayout L = layoutOf(f);
      const QString gl = QString("กระจก %1 มม.").arg(n0(std::clamp(f.p("gl", 6), 3.0, 30.0)));
      const QVector<Bay>& bays = L.bays;
      for (int k = 0; k < bays.size(); ++k) {
        const Bay& b = bays[k];
        const QRectF& s = b.sash;
        if (b.type == "F") {
          pane(s.width(), s.height(), gl, who);
        } else if (b.type == "S") {
          add(G1, "ล้อบานเลื่อน", "", "ตัว", 2, who);
          add(G1, "มือจับบานเลื่อน", "", "ตัว", 1, who);
          add(G4, "ขนแปรงกันฝุ่น (wool pile)", "", "ม.", 2 * (s.width() + s.height()) / 1000, who);
          // one crescent lock where two sashes meet
          if (k + 1 < bays.size() && bays[k + 1].row == b.row && bays[k + 1].type == "S") add(G1, "กลอนเสี้ยวพระจันทร์", "", "ตัว", 1, who);
          pane(s.width() - 2 * 45 + 16, s.height() - 2 * 45 + 16, gl, who);
        } else if (b.type == "C") {
          add(G1, "บานพับวิทโก้ บานเปิด", QString("%1\"").arg(s.height() > 1000 ? 16 : 12), "คู่", 1, who);
          add(G1, "มือจับบานเปิด (ล็อคในตัว)", "", "ตัว", 1, who);
          add(G4, "ยางรอบบาน", "", "ม.", 2 * (s.width() + s.height()) / 1000, who);
          pane(s.width() - 2 * 50 + 16, s.height() - 2 * 50 + 16, gl, who);
        } else if (b.type == "A") {
          add(G1, "แขนค้ำวิทโก้ บานกระทุ้ง", QString("%1\"").arg(s.width() > 900 ? 12 : 10), "คู่", 1, who);
          add(G1, "มือจับบานกระทุ้ง", "", "ตัว", 1, who);
          add(G4, "ยางรอบบาน", "", "ม.", 2 * (s.width() + s.height()) / 1000, who);
          pane(s.width() - 2 * 50 + 16, s.height() - 2 * 50 + 16, gl, who);
        } else if (b.type == "D") {
          add(G1, "บานพับประตู 4\"", "สแตนเลส", "ตัว", 3, who);
          add(G1, "ชุดมือจับก้านโยก + กุญแจ", "", "ชุด", 1, who);
          add(G1, "โช้คอัพประตู", "", "ตัว", 1, who);
          if (k + 1 < bays.size() && bays[k + 1].row == b.row && bays[k + 1].type == "D") add(G1, "กลอนฝัง (บานคู่)", "", "ตัว", 2, who);
        }
      }
      // fixing the frame to the wall: an anchor + screw every 500 mm, two at least on each side
      int anchors = 0;
      for (double side : {L.w, L.w, L.h, L.h}) anchors += std::max(2, int(std::ceil(side / 500.0)) + 1);
      add(G2, "พุกพลาสติก + สกรูยึดวงกบ", "#8 × 1½\"", "ชุด", anchors, who);
      add(G3, "สกรูประกอบวงกบ", "#8 × ½\"", "ตัว", 8 + 4 * L.bars.size(), who);
      add(G4, "ซิลิโคนยาแนวรอบวงกบ (ใน + นอก)", "", "ม.", 2 * 2 * (L.w + L.h) / 1000, who);
    } else if (f.type == FT::Corner) {
      CornerGeo g = cornerGeo(m, f, idx);
      if (!g.ok || g.cleats == 0) continue;
      const QString who = nameOf(int(f.p("b")), "มุม");
      add(G3, "ฉากยึดมุม (อลูมิเนียม)", "หนา 2.5 มม.", "ตัว", g.cleats, who);
      add(G3, "สกรูปลายสว่าน", "#8 × ½\"", "ตัว", g.screws, who);
    } else if (f.type == FT::Curtain) {
      const QString who = nameOf(f.body, "ผนังกระจก");
      const bool unit = f.p("sys") > 0.5, brackets = f.p("br", 1) > 0.5;
      const Build::CwLayout c = Build::curtainLayout(f, m);
      Build::GlassSpec tempered = c.glass;
      tempered.treat = 2;  // a door leaf: always tempered
      const int lines = c.mullions() + c.posts(), floors = c.levels.size();
      int male = 0, female = 0;
      unitHalves(c, male, female);
      if (brackets) {
        if (!unit) {
          // every bracket as placed: angles on the mullions, bent plates on the corner posts (some left out by hand)
          // every bracket as placed, each with its own size and bolts (some set by hand): the same ones counted together
          QMap<QString, int> stand, lie, plate, bolt;
          int pieces = 0, anchors = 0;
          const QString slot = c.bsl > 0 ? QString(" รูสลอต") : QString();
          for (int i = 0; i < c.sides.size(); ++i)
            for (int k = 0; k < c.sides[i].pos.size(); ++k) {
              const bool post = c.corner == 2 && k == 0 && c.sides[i].c0;
              for (const Build::CwLayout::Brk& b : c.bracketsAt(i, k)) {
                const int n = (b.left ? 1 : 0) + (b.right ? 1 : 0);
                if (!n) continue;
                if (post && !b.lying) plate[QString("หนา %1 ขายึดคาน %2 ขาหนีบเสา %3 สูง %4").arg(n0(b.bt), n0(b.ba), n0(b.bb), n0(b.bh))] += n;
                else if (b.lying) lie[QString("L %1×%2×%3 ยาว %4%5").arg(n0(b.ba), n0(b.bb), n0(b.bt), n0(std::round(b.yB - b.yF)), slot)] += n;
                else stand[QString("L %1×%2×%3 ยาว %4%5").arg(n0(b.ba), n0(b.bb), n0(b.bt), n0(b.bh), slot)] += n;
                bolt[QString("M%1 × %2").arg(n0(c.bd)).arg(n0(std::ceil(((post ? 2 * c.sides[i].cpHalf : c.wM) + 2 * (c.bp + b.bt) + 30) / 10) * 10))] += b.nt;
                pieces += n;
                anchors += n * b.na;
              }
            }
          for (auto it = stand.begin(); it != stand.end(); ++it) add(G2, "เหล็กฉากยึดมัลเลียน ท่าตั้ง ยึดหน้าคาน (ชุบกัลวาไนซ์) คู่หนีบเสา", it.key(), "ตัว", it.value(), who);
          for (auto it = lie.begin(); it != lie.end(); ++it) add(G2, "เหล็กฉากยึดมัลเลียน ท่านอน วางบนพื้น (ชุบกัลวาไนซ์) คู่หนีบเสา", it.key(), "ตัว", it.value(), who);
          for (auto it = plate.begin(); it != plate.end(); ++it) add(G2, "เพลทเหล็กพับยึดเสามุม ยึดหน้าคานด้านละแผ่น (ชุบกัลวาไนซ์)", it.key(), "แผ่น", it.value(), who);
          for (auto it = bolt.begin(); it != bolt.end(); ++it) add(G2, "สลักเกลียวทะลุเสา + แหวน + น็อต", it.key(), "ชุด", it.value(), who);
          add(G2, "พุกเหล็ก / พุกเคมี ยึดหน้าคาน", QString("M%1").arg(n0(c.bad)), "ตัว", anchors, who);
          add(G2, "แผ่นรองกันกัดกร่อน (EPDM / PVC) ระหว่างเหล็กกับอลูมิเนียม", "", "แผ่น", pieces, who);
        } else {
          add(G2, "ชุดขาแขวนยูนิต (anchor) บนขอบพื้น", "", "ชุด", lines * floors, who);
          add(G2, "พุกเหล็ก / พุกเคมี ยึดพื้น", "M12", "ตัว", 2 * lines * floors, who);
          add(G2, "ตะขอแขวนยูนิต (hook) + สกรูปรับระดับ", "", "ตัว", (male + female) * floors, who);
        }
      }
      if (!unit && floors > 1) add(G2, "ปลอกต่อมัลเลียน (splice)", "", "ตัว", lines * (floors - 1), who);
      // transom ends: a shear block and two screws at each end (stick); units: corner keys at sill / gutter / transom ends
      int trEnds = 0;
      double stack = 0;
      for (int i = 0; i < c.sides.size(); ++i) {
        const Build::CwSide& S = c.sides[i];
        for (int k = 0; k + 1 < S.pos.size(); ++k) {
          if (S.pos[k + 1] - S.pos[k] - c.wM < 1) continue;
          for (int b = 0; b < c.bands(); ++b) trEnds += 2 * c.cuts(i, k, unit ? b : -1).size();
          stack += (S.pos[k + 1] - S.pos[k]) * floors;
        }
      }
      if (!unit) {
        add(G3, "ตัวยึดทรานซัม (shear block)", "", "ตัว", trEnds, who);
        add(G3, "สกรูปลายสว่าน", "#10 × 1\"", "ตัว", 2 * trEnds, who);
      } else {
        add(G3, "ฉากต่อมุมยูนิต (corner key)", "", "ตัว", trEnds, who);
        add(G4, "ยางรอยต่อยูนิต (stack + มัลเลียน)", "", "ม.", (stack + std::max(male, female) * c.H) / 1000, who);
      }
      // glass, pane by pane (a sloped transom makes it a trapezoid: cut from the box around it)
      for (const Build::CwLayout::Pane& p : c.panes()) {
        double s0 = 1e18, s1 = -1e18, z0 = 1e18, z1 = -1e18, area = 0, perim = 0;
        for (int q = 0; q < p.sz.size(); ++q) {
          const QPointF a = p.sz[q], b = p.sz[(q + 1) % p.sz.size()];
          s0 = std::min(s0, a.x()), s1 = std::max(s1, a.x()), z0 = std::min(z0, a.y()), z1 = std::max(z1, a.y());
          area += a.x() * b.y() - b.x() * a.y();
          perim += QLineF(a, b).length();
        }
        area = std::abs(area) / 2;
        const bool sloped = std::abs(p.sz[0].y() - p.sz[1].y()) > 1 || std::abs(p.sz[2].y() - p.sz[3].y()) > 1;
        pane(s1 - s0, z1 - z0, p.glass.label(), who, sloped ? " (ตัดเอียง)" : QString(), area, perim);
        add(G4, "ซิลิโคนกันซึม (weather seal)", "", "ม.", perim / 1000, who);
        if (!unit && c.sty == 0) {
          add(G4, "ซิลิโคนโครงสร้าง (structural silicone) ยึดกระจกกับจมูกกรอบ", "", "ม.", perim / 1000, who);
          add(G4, "เทปรองกระจก (spacer tape)", "10×6", "ม.", perim / 1000, who);
        } else if (!unit) {
          add(G4, "ยางอัดกระจกด้านนอก (ใต้เพรสเชอร์เพลท)", "", "ม.", perim / 1000, who);
          add(G4, "ยางรองกระจกด้านใน", "", "ม.", perim / 1000, who);
        }
      }
      if (!unit && c.sty == 1) {
        // the plate screwed into the nose every 250
        double run = 0;
        for (const Build::CwSide& S : c.sides)
          for (int k = 0; k < S.pos.size(); ++k) run += S.mull[k] ? c.H : 0;
        for (int i = 0; i < c.sides.size(); ++i)
          for (int k = 0; k + 1 < c.sides[i].pos.size(); ++k) run += c.cuts(i, k, -1).size() * (c.sides[i].pos[k + 1] - c.sides[i].pos[k] - c.ppW);
        add(G3, "สกรูยึดเพรสเชอร์เพลท (สแตนเลส) ทุก 250", "M6", "ตัว", int(std::ceil(run / 250)), who);
      }
      // windows in cells: their glass, stays or hinges, handles, the gasket round the sash
      if (!unit)
        for (const Build::CwLayout::VentGeo& g : c.ventGeos()) {
          if (!g.why.isEmpty()) continue;
          if (g.v->door()) {
            // a door: tempered glass in each leaf, its hinges / floor springs, handles, lock, seals
            const Build::CwLayout::Vent& v = *g.v;
            const int nl = g.leaf.size();
            for (const auto& l : g.leaf)
              pane(l.second - l.first - 2 * g.ssw + 20, g.c1 - g.c0 - g.stw - g.sbw + 20, tempered.label(), who, " (บานประตู)");
            if (v.hw == 1) {
              add(G3, "ฟลอร์สปริง (floor spring) + แกนหมุนบน (top pivot)", "", "ชุด", nl, who);
            } else {
              add(G3, "บานพับประตู สแตนเลส (ball bearing)", "4\"", "ตัว", 3 * nl, who);
              add(G3, "โช้คอัพประตู (door closer)", "", "ตัว", nl, who);
            }
            add(G3, "มือจับประตู (pull handle) ใน-นอก", "ยาว 600", "คู่", nl, who);
            add(G3, "กุญแจประตู (มอร์ทิสล็อค + ไส้กุญแจ)", "", "ชุด", 1, who);
            if (nl == 2) add(G3, "กลอนฝังบานรอง (flush bolt) บน-ล่าง", "", "ตัว", 2, who);
            add(G4, "ยางกันกระแทกรอบวงกบ", "", "ม.", (2 * (g.zt - g.zb) + (g.m1 - g.m0)) / 1000, who);
            add(G4, "แปรงกันฝุ่นใต้บาน (door bottom seal)", "", "ม.", (g.a1 - g.a0) / 1000, who);
            add(G4, "ซิลิโคนกันซึม (weather seal)", "", "ม.", (2 * (g.zt - g.zb) + (g.m1 - g.m0)) / 1000, who);
            continue;
          }
          const bool awning = g.v->kind == 1;
          const double w = g.glass.width(), h = g.glass.height();
          const Build::GlassSpec vgs = g.v->gls.isEmpty() ? c.glass : Build::GlassSpec::read(g.v->gls, c.gt);
          pane(w, h, vgs.label(), who, awning ? QString(" (บานกระทุ้ง)") : QString(" (บานเปิด)"));
          // the glass held on the sash: structural silicone on spacer tape, or gaskets and a glazing bead
          if (g.v->glz == 0) {
            add(G4, "ซิลิโคนโครงสร้าง (structural silicone) ยึดกระจกกับกรอบบาน", "", "ม.", 2 * (w + h) / 1000, who);
            add(G4, "เทปรองกระจก (spacer tape)", "", "ม.", 2 * (w + h) / 1000, who);
          } else {
            add(G3, "คิ้วธรณีกดกระจก (glazing bead)", "", "ม.", 2 * (w + h) / 1000, who);
          }
          add(G4, "ซิลิโคนกันซึม (weather seal)", "", "ม.", 2 * (w + h) / 1000, who);
          const double sh = awning ? g.a1 - g.a0 : g.c1 - g.c0;  // the stays / hinges run along the hinged side
          const QString len = QString("ยาว %1\"").arg(std::clamp(int(std::lround(sh * 0.4 / 25.4 / 2) * 2), 8, 24));
          if (awning) {
            add(G3, "แขนค้ำบานกระทุ้ง (friction stay)", len, "คู่", 1, who);
            add(G3, "มือจับบานกระทุ้ง + ล็อค", "", "ชุด", std::max(1, g.v->hd), who);
          } else {
            add(G3, "บานพับบานเปิด (friction hinge)", len, "คู่", 1, who);
            add(G3, "มือจับบานเปิด + ล็อค", "", "ชุด", std::max(1, g.v->hd), who);
          }
          add(G4, "ยาง EPDM รอบบาน", "", "ม.", 2 * ((g.a1 - g.a0) + (g.c1 - g.c0)) / 1000, who);
        }
    }
  }
  // roofs and gutters
  const QString G6 = "หลังคา / รางน้ำ";
  for (const Feature& f : m.feats) {
    if (f.off) continue;
    if (f.type == FT::Roof) {
      const Build::RoofLayout r = Build::roofLayout(f, m);
      if (!r.ok) continue;
      const QString who = nameOf(f.body3 ? f.body3 : f.body, "หลังคา");
      const int nt = r.trusses.size();
      const double cover = std::max(300.0, f.p("cw", 760));  // the sheet's cover width
      double area = 0;
      for (int sd = 0; sd < r.slopes.size(); ++sd) {
        const double Ls = QLineF(r.slopes[sd].a, r.slopes[sd].b).length();
        const int sheets = int(std::ceil(r.run() / cover - 1e-9));
        int purl = 0;
        for (const auto& p : r.purlins) purl += p.side == sd ? 1 : 0;
        add(G6, "แผ่นหลังคาเมทัลชีท", QString("ยาว %1 มม. หนา %2").arg(n0(std::ceil((Ls + 50) / 10) * 10), QString::number(r.sheetT, 'g', 3)), "แผ่น", sheets, who);
        add(G6, "สกรูยึดแผ่นหลังคา + แหวนยาง", "#12 × 45", "ตัว", sheets * purl * 4, who);
        area += r.run() * Ls / 1e6;
      }
      add(G6, "พื้นที่หลังคารวม", "", "ตร.ม.", area, who);
      if (r.kind == 0) add(G6, "ครอบสันหลังคา", "", "ม.", r.run() / 1000, who);
      add(G6, "ตัวยึดแป (cleat)", "", "ตัว", nt * int(r.purlins.size()), who);
      add(G6, "สกรูยึดโครงถัก (ปลายสว่าน)", "#12 × 20", "ตัว", nt * int(r.bars.size()) * 2 * 3, who);
      add(G2, "ฉากยึดโครงถักกับคาน / ผนัง + พุก", "", "ชุด", nt * 2, who);
    } else if (f.type == FT::Gutter) {
      if (f.pts.size() < 2) continue;
      const QString who = nameOf(f.body2 ? f.body2 : f.body, "รางน้ำ");
      const double L = QLineF(f.pts[0], f.pts[1]).length();
      const double gw = std::max(60.0, f.p("gw", 150)), gd = std::max(60.0, f.p("gd", 150));
      add(G6, "รางน้ำเหล็กชุบกัลวาไนซ์", QString("%1 × %2 หนา %3").arg(n0(gw), n0(gd), QString::number(f.p("gt", 1.2), 'g', 3)), "ม.", L / 1000, who);
      add(G6, "ฝาปิดปลายราง", "", "ชิ้น", 2, who);
      add(G6, "ช่องน้ำลง + ท่อลง", "Ø 3\"", "ชุด", std::max(1.0, std::ceil(L / 8000)), who);
      add(G4, "ซิลิโคนรอยต่อราง", "", "ม.", 2 * (gw + 2 * gd) / 1000 * std::max(0.0, std::ceil(L / 3000) - 1), who);
    }
  }
  if (glassArea > 0) add(G5, "พื้นที่กระจกรวม", "", "ตร.ม.", glassArea, "");
  // silicone tubes from the metres of joints
  double sil = 0;
  for (auto& kv : rows)
    if (kv.second.item.startsWith("ซิลิโคน")) sil += kv.second.qty;
  if (sil > 0) add(G4, "ซิลิโคน (หลอด 300 มล. ~7 ม. ต่อหลอด)", "", "หลอด", std::ceil(sil / 7.0), "");
  QVector<HwRow> out;
  for (const QString& k : order) out.push_back(rows[k]);
  std::stable_sort(out.begin(), out.end(), [](const HwRow& a, const HwRow& b) { return a.group < b.group; });
  return out;
}

// ---------------------------------------------------------------- pieces
namespace {
struct LocalCut {
  gp_Pnt c;     // centre, member coordinates
  gp_Dir n;     // face normal, member coordinates
  double dia = 0, w = 0, h = 0;
  gp_Dir u;     // the cut's own x direction (member coordinates)
};
// holes and openings cut into a part (and into the part it was copied from, before the copy)
void cutsOf(const Model& m, int body, int before, QVector<LocalCut>& out) {
  const int lim = before < 0 ? int(m.feats.size()) : std::min(before, int(m.feats.size()));
  for (int i = 0; i < lim; ++i) {
    const Feature& f = m.feats[i];
    if (f.off) continue;
    if (f.type == FT::Copy && f.body == body) cutsOf(m, f.src, i, out);
    if (f.type != FT::Cut || f.body != body || f.s("kind") == "line" || f.shapes.size() != 1) continue;
    Axis ax = axisOf(m, body, i);
    if (!ax.ok) continue;
    const gp_Trsf inv = ax.T.Inverted();
    const SkShape& s = f.shapes[0];
    LocalCut c;
    if (s.t == "circle") {
      c.c = f.pl.at(s.v[0], s.v[1]);
      c.dia = 2 * s.v[2];
    } else if (s.t == "rect") {
      c.c = f.pl.at(s.v[0] + s.v[2] / 2, s.v[1] + s.v[3] / 2);
      c.w = std::abs(s.v[2]);
      c.h = std::abs(s.v[3]);
    } else {
      continue;
    }
    c.c.Transform(inv);
    c.n = f.pl.n.Transformed(inv);
    c.u = f.pl.x.Transformed(inv);
    out.push_back(c);
  }
}
QString angText(double a) { return std::abs(a - 90) < 0.05 ? QString("90°") : QString("%1°").arg(n0(std::round(a * 10) / 10)); }
}  // namespace

QVector<Piece> pieces(const Model& m) {
  QVector<Piece> raw;
  auto nameOf = [&](int id, const QString& def) {
    for (const Body& b : m.bodies)
      if (b.id == id) return b.name;
    return def;
  };
  // a part's middle (for pieces that are a whole part)
  auto boxLoc = [&](int body) {
    Loc l;
    l.body = body;
    if (m.shape.contains(body) && !m.shape[body].IsNull()) {
      Bnd_Box b;
      BRepBndLib::Add(m.shape[body], b);
      if (!b.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        b.Get(x0, y0, z0, x1, y1, z1);
        l.a = l.b = gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
      }
    }
    return l;
  };
  // standalone steel angle brackets: a length of angle with its holes / slots on each leg
  for (const Feature& f : m.feats) {
    if (f.type != FT::Part || f.off || f.s("kind") != "angle" || !f.body || !m.shape.contains(f.body) || m.shape[f.body].IsNull()) continue;
    const double t = std::max(1.0, f.p("t", 8));
    const double a = std::max(t + 5, f.p("a", 100)), b = std::max(t + 5, f.p("b", 100)), h = std::max(10.0, f.p("h", 150));
    Piece p;
    p.spec = QString("L %1x%2x%3").arg(a).arg(b).arg(t);
    p.sec = QString("เหล็กฉากยึด L %1×%2×%3").arg(a).arg(b).arg(t);
    p.len = h;
    p.qty = 1;
    p.from << nameOf(f.body, "เหล็กฉาก");
    p.kgm = secProps(p.spec, m, 7.85).kgm;
    QVector<Build::AngleHole> ha, hb;
    Build::angleHoles(f, ha, hb);
    for (int leg = 0; leg < 2; ++leg)
      for (const Build::AngleHole& q : leg == 0 ? ha : hb) {
        Hole k;
        k.at = q.z;
        k.off = q.x - (leg == 0 ? a : b) / 2;
        k.dia = q.d;
        k.slot = q.slot;
        k.slotAlong = q.vertical;
        k.front = leg == 0;
        k.face = QString("ขา %1 (ห่างมุม %2)").arg(leg == 0 ? "A" : "B").arg(q.x);
        p.holes.push_back(k);
      }
    std::sort(p.holes.begin(), p.holes.end(), [](const Hole& x, const Hole& y) { return x.at < y.at; });
    p.locs << boxLoc(f.body);
    raw.push_back(p);
  }
  // the angle at the wall end of each steel arm (one or both sides)
  for (const Feature& f : m.feats) {
    if (f.type != FT::Member || f.off || f.s("kind") != "arm" || f.p3.size() != 2 || !f.body2) continue;
    const Build::ArmGeo g = Build::armGeo(f, f.p3[0], f.p3[1], 25);
    if (!g.ok) continue;
    Piece p;
    p.spec = QString("L %1x%2x%3").arg(g.a).arg(g.b).arg(g.t);
    p.sec = QString("ฉากยึดขาเหล็ก L %1×%2×%3").arg(g.a).arg(g.b).arg(g.t);
    p.len = g.h;
    p.qty = g.sides;
    p.from << nameOf(f.body2, "ฉากยึดขาเหล็ก");
    p.kgm = secProps(p.spec, m, 7.85).kgm;
    for (int leg = 0; leg < 2; ++leg)
      for (const Build::AngleHole& q : leg == 0 ? g.ha : g.hb) {
        Hole k;
        k.at = q.z;
        k.off = q.x - (leg == 0 ? g.a : g.b) / 2;
        k.dia = q.d;
        k.slot = q.slot;
        k.slotAlong = q.vertical;
        k.face = QString("ขา %1 (ห่างมุม %2)").arg(leg == 0 ? "ติดผนัง" : "ยึดขาเหล็ก").arg(q.x);
        p.holes.push_back(k);
      }
    std::sort(p.holes.begin(), p.holes.end(), [](const Hole& x, const Hole& y) { return x.at < y.at; });
    p.locs << boxLoc(f.body2);
    raw.push_back(p);
  }
  // the steel frame behind composite panels drawn by their section: uprights and rails, by length
  for (const Feature& f : m.feats) {
    if (f.type != FT::Panel || f.off || f.p("frame") < 0.5 || !f.body2) continue;
    QString spec;
    const QVector<Build::FrameBar> bars = Build::acpFrameBars(f, &spec);
    const double kgm = secProps(spec, m, 7.85).kgm;
    for (const Build::FrameBar& b : bars) {
      Piece p;
      p.spec = spec;
      p.sec = QString("โครงเหล็กคอมโพสิต %1 (%2)").arg(spec, b.vertical ? "ตั้ง" : "นอน");
      p.len = std::round(b.len);
      p.qty = 1;
      p.from << nameOf(f.body2, "โครงเหล็กคอมโพสิต");
      p.kgm = kgm;
      p.locs << boxLoc(f.body2);
      raw.push_back(p);
    }
  }
  // members (and copies of them)
  for (const Body& b : m.bodies) {
    if (!m.shape.contains(b.id) || m.shape[b.id].IsNull()) continue;
    Axis ax = axisOf(m, b.id);
    if (!ax.ok || (ax.group != "alu" && ax.group != "steel")) continue;
    const Feature* mf = m.feat(ax.feat);
    if (!mf) continue;
    EndCut s0, s1;
    endCutsOf(m, b.id, -1, s0, s1);
    const double kgm = secProps(ax.sec, m, densityOf(ax.sec, ax.group)).kgm;
    if (ax.segs() == 1) {
      // long point to long point, measured on the finished part in member coordinates
      const gp_Trsf inv = ax.T.Inverted();
      const gp_Pnt p0 = mf->p3[0];
      gp_Vec d(mf->p3[0], mf->p3[1]);
      d.Normalize();
      double lo = 1e300, hi = -1e300;
      for (TopExp_Explorer ex(m.shape[b.id], TopAbs_VERTEX); ex.More(); ex.Next()) {
        gp_Pnt q = BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())).Transformed(inv);
        const double t = gp_Vec(p0, q).Dot(d);
        lo = std::min(lo, t);
        hi = std::max(hi, t);
      }
      if (hi <= lo) lo = 0, hi = mf->p3[0].Distance(mf->p3[1]);
      Piece p;
      p.spec = ax.sec;
      p.sec = libLabel(ax.sec);
      p.len = hi - lo;
      p.angA = s0.kind == 1 ? s0.angle : 90;
      p.angB = s1.kind == 1 ? s1.angle : 90;
      p.qty = 1;
      p.from << b.name;
      p.kgm = kgm;
      QVector<LocalCut> cuts;
      cutsOf(m, b.id, -1, cuts);
      gp_Dir xs;
      frameOf(gp_Dir(d), mf->p("roll") * M_PI / 180, xs);
      const gp_Dir ys = gp_Dir(d).Crossed(xs);
      for (const LocalCut& c : cuts) {
        Hole h;
        h.at = gp_Vec(p0, c.c).Dot(d) - lo;
        const double ny = c.n.Dot(ys), nx = c.n.Dot(xs);
        const gp_Dir across = std::abs(ny) >= std::abs(nx) ? xs : ys;
        h.face = std::abs(ny) >= std::abs(nx) ? (ny > 0 ? "หน้าบน" : "หน้าล่าง") : (nx > 0 ? "หน้าขวา" : "หน้าซ้าย");
        const gp_Pnt onAxis = p0.Translated(d * gp_Vec(p0, c.c).Dot(d));
        h.off = gp_Vec(onAxis, c.c).Dot(gp_Vec(across));
        h.dia = c.dia;
        h.front = std::abs(ny) >= std::abs(nx);  // through the top / bottom: seen as a circle from the front
        if (c.dia <= 0) {
          const double cu = std::abs(c.u.Dot(d));
          h.w = cu > 0.7 ? c.w : c.h;
          h.h = cu > 0.7 ? c.h : c.w;
        }
        p.holes.push_back(h);
      }
      std::sort(p.holes.begin(), p.holes.end(), [](const Hole& a, const Hole& b) { return a.at < b.at; });
      if (ax.path.size() >= 2) p.locs << Loc{b.id, ax.path[0], ax.path[1], true};
      raw.push_back(p);
    } else {
      for (int i = 0; i < ax.segs(); ++i) {
        Piece p;
        p.spec = ax.sec;
        p.sec = libLabel(ax.sec);
        p.len = ax.segLen(i);
        const bool joinA = i > 0 || ax.closed, joinB = i + 1 < ax.segs() || ax.closed;
        p.angA = joinA ? 45 : (s0.kind == 1 ? s0.angle : 90);
        p.angB = joinB ? 45 : (s1.kind == 1 ? s1.angle : 90);
        p.qty = 1;
        p.from << b.name;
        p.kgm = kgm;
        p.locs << Loc{b.id, ax.path[i], ax.path[(i + 1) % ax.path.size()], true};
        raw.push_back(p);
      }
    }
  }
  // door / window frames, mullions, transoms and sashes
  for (const Feature& f : m.feats) {
    if (f.off) continue;
    if (f.type == FT::Opening) {
      const QString who = nameOf(f.body, "ประตูหน้าต่าง");
      GridLayout L = layoutOf(f);
      const double fd = std::clamp(f.p("fd", 100), 20.0, std::max(50.0, f.p("wt", 200)));
      const QString fspec = QString("ALU %1x%2x1.6").arg(n0(L.fw), n0(fd));
      const double fk = secProps(fspec, m).kgm;
      auto piece = [&](const QString& name, const QString& spec, double kgm, double len, double a, double b, int qty) {
        Piece p;
        p.sec = name;
        p.spec = spec;
        p.kgm = kgm;
        p.len = len;
        p.angA = a;
        p.angB = b;
        p.qty = qty;
        p.from << who;
        p.locs << boxLoc(f.body);
        raw.push_back(p);
      };
      const QString frame = QString("วงกบ %1×%2").arg(n0(L.fw), n0(fd));
      piece(frame, fspec, fk, L.h, 45, 45, 2);
      piece(frame, fspec, fk, L.w, 45, 45, 1);
      if (L.fb < L.fw) piece(QString("ธรณีประตู %1×%2").arg(n0(fd), n0(L.fb)), QString("FLAT %1x%2").arg(n0(fd), n0(L.fb)),
                              secProps(QString("FLAT %1x%2").arg(n0(fd), n0(L.fb)), m).kgm, L.w - 2 * L.fw, 90, 90, 1);
      else piece(frame, fspec, fk, L.w, 45, 45, 1);
      for (int k = 0; k < L.bars.size(); ++k) {
        const QRectF& r = L.bars[k];
        piece(L.barVertical[k] ? QString("เสากลาง %1×%2").arg(n0(L.fw), n0(fd)) : QString("คานกลาง %1×%2").arg(n0(L.fw), n0(fd)), fspec, fk,
              L.barVertical[k] ? r.height() : r.width(), 90, 90, 1);
      }
      for (const Bay& b : L.bays) {
        if (b.type == "F" || b.type == "D") continue;
        const bool sl = b.type == "S";
        const QString spec = sl ? "SLS 35x45x1.2" : "CSS 45x50x1.4";
        const QString name = sl ? "บานเลื่อน 35×45" : b.type == "A" ? "บานกระทุ้ง 45×50" : "บานเปิด 45×50";
        const double k = secProps(spec, m).kgm;
        piece(name, spec, k, b.sash.height(), 45, 45, 2);
        piece(name, spec, k, b.sash.width(), 45, 45, 2);
      }
    } else if (f.type == FT::Curtain) {
      const QString who = nameOf(f.body, "ผนังกระจก");
      const bool unit = f.p("sys") > 0.5, mf = f.p("mf", 1) > 0.5;
      const QString ms = f.s("m", unit ? "MUL 75x200x3" : "MUL 65x150x2.5"), ts = f.s("t", "TR 65x100x2.2");
      SecProps pm = secProps(ms, m), pt = secProps(ts, m);
      const Build::CwLayout cl0 = Build::curtainLayout(f, m);
      // stick cover: a flat pressure plate and a U cap over it on every mullion and transom
      const QString ppSpec = QString("FLAT %1x%2").arg(n0(cl0.ppW), QString::number(cl0.ppT));
      const QString capSpec = QString("U %1x%2x2x2").arg(n0(cl0.capD), n0(cl0.ppW + 4));
      const Build::CwLayout c = Build::curtainLayout(f, m);
      // where the next pieces are (on side i: s along it, y back from the wall line, z up), for pointing at them
      Loc here;
      bool useHere = false;
      const gp_Dir Zw = f.pl.n;
      auto P = [&](int i, double sAt, double y, double z) {
        const Build::CwSide& S = c.sides[i];
        return S.A.Translated(gp_Vec(S.d) * sAt + gp_Vec(S.n) * y + gp_Vec(Zw) * z);
      };
      auto at = [&](const gp_Pnt& a, const gp_Pnt& b) {
        here = Loc{f.body, a, b, false};
        useHere = true;
      };
      auto piece = [&](const QString& name, const QString& spec, double kgm, double len, int qty, double ang = 90) {
        if (len < 1 || qty <= 0) return;
        Piece p;
        p.sec = name.isEmpty() ? libLabel(spec) : name;
        p.spec = spec;
        p.kgm = kgm;
        p.len = len;
        p.angA = p.angB = ang;
        p.qty = qty;
        p.from << who;
        if (useHere) p.locs << here;
        raw.push_back(p);
      };
      int male = 0, female = 0;
      unitHalves(c, male, female);
      const bool brk = f.p("br", 1) > 0.5 && !unit;
      // holes for the bracket bolts through one mullion where its brackets are put
      auto boltHoles = [&](int side, int line, double z0, double z1, double y0, double y1) {
        QVector<Hole> hs;
        const double mid = (y0 + y1) / 2;
        if (!brk) return hs;
        for (const Build::CwLayout::Brk& b : c.bracketsAt(side, line)) {
          if (!b.left && !b.right) continue;
          for (const QPointF& bp : b.bolts) {
            if (bp.x() < y0 + 3 || bp.x() > y1 - 3) continue;
            const double zc = bp.y();
            if (zc < z0 || zc >= z1) continue;
            Hole h;
            h.at = zc - z0;
            h.off = bp.x() - mid;
            h.dia = c.bd + 2;
            h.face = "ข้าง (ทะลุซ้าย-ขวา)";
            hs.push_back(h);
          }
        }
        return hs;
      };
      // the angles placed on its mullions drill them for their bolts (when set to)
      QVector<Build::MullHole> angH;
      for (const Feature& g : m.feats)
        if (g.type == FT::Part && !g.off && g.s("acw").toInt() == f.id) angH += Build::angleMullHoles(g, m);
      auto angleHolesIn = [&](int side, int line, double z0, double z1, QVector<Hole>& hs) {
        for (const Build::MullHole& a : angH) {
          if (a.side != side || a.line != line || a.z < z0 || a.z >= z1) continue;
          Hole h;
          h.at = std::round((a.z - z0) * 10) / 10;
          h.off = std::round((a.y - c.dM / 2) * 10) / 10;
          h.dia = a.dia;
          h.face = "ข้าง (ทะลุซ้าย-ขวา) · น็อตเหล็กฉาก";
          bool there = false;
          for (const Hole& o : hs) there |= std::abs(o.at - h.at) < 1 && std::abs(o.off - h.off) < 1 && !o.front;
          if (!there) hs.push_back(h);
        }
        std::sort(hs.begin(), hs.end(), [](const Hole& x, const Hole& y) { return x.at < y.at; });
      };
      const int nl = c.levels.size();
      for (int k = 0; k < nl; ++k) {
        double z0 = c.levels[k], z1 = k + 1 < nl ? c.levels[k + 1] : c.H;
        if (!unit) {
          const double l0 = z0, l1 = z1;
          // each mullion on its own (its bracket holes may differ); the same ones come together in the list
          for (int i = 0; i < c.sides.size(); ++i)
            for (int q = 0; q < c.sides[i].pos.size(); ++q) {
              if (!c.sides[i].mull[q]) continue;
              // the bottom / top piece runs on past the end transoms when set; a mullion's own ends (cut to sit on a
              // beam) cut its pieces short, and a piece it no longer reaches is not made
              const double mLo = c.mullLo(i, q), mHi = c.mullHi(i, q);
              z0 = k == 0 ? mLo : std::max(l0, mLo);
              z1 = k + 1 == nl ? mHi : std::min(l1, mHi);
              if (z1 - z0 < 1) continue;
              at(P(i, c.sides[i].pos[q], c.dM / 2, z0), P(i, c.sides[i].pos[q], c.dM / 2, z1));
              piece("", ms, pm.kgm, z1 - z0, 1);
              raw.last().holes = boltHoles(i, q, z0, z1, 0, c.dM);
              angleHolesIn(i, q, z0, z1, raw.last().holes);
              // the transoms coming in at its sides on this piece (both bays), drawn on its fab sheet
              for (int bay : {q - 1, q}) {
                if (bay < 0 || bay + 1 >= c.sides[i].pos.size()) continue;
                for (const Build::CwCut& cut : c.cuts(i, bay, -1)) {
                  if (cut.byVent || cut.gone || cut.kind > 1) continue;
                  const double z = bay == q ? cut.zL : cut.zR;
                  if (z < z0 - 0.5 || z > z1 + 0.5) continue;
                  const QString spec = cut.prof.isEmpty() ? ts : cut.prof;
                  const int sd = bay == q ? 1 : -1;
                  bool merged = false;
                  for (Butt& o : raw.last().butts)
                    if (!o.end && o.spec == spec && std::abs(o.at - (z - z0)) < 0.5 && o.side != sd) o.side = 0, merged = true;
                  if (merged) continue;
                  Butt b;
                  b.at = std::round((z - z0) * 10) / 10;
                  b.spec = spec;
                  b.name = "ทรานซัม";
                  b.side = sd;
                  raw.last().butts.push_back(b);
                }
              }
              std::sort(raw.last().butts.begin(), raw.last().butts.end(), [](const Butt& a, const Butt& b) { return a.at < b.at; });
              if (c.sty == 1) {
                const double g0 = c.levels[k], g1 = k + 1 < nl ? c.levels[k + 1] : c.H;
                useHere = false;
                piece("เพรสเชอร์เพลท (มัลเลียน)", ppSpec, secProps(ppSpec, m).kgm, g1 - g0, 1);
                piece("ฝาครอบ cover cap (มัลเลียน)", capSpec, secProps(capSpec, m).kgm, g1 - g0, 1);
              }
            }
          // the wall's ends again (for the corner posts below)
          z0 = k == 0 ? l0 - c.me0 : l0;
          z1 = k + 1 == nl ? l1 + c.me1 : l1;
        } else if (mf) {
          useHere = false;
          piece("มัลเลียนยูนิต ตัวผู้ · " + libLabel(ms), ms, pm.kgm / 2, z1 - z0 - c.ug, male);
          piece("มัลเลียนยูนิต ตัวเมีย · " + libLabel(ms), ms, pm.kgm / 2, z1 - z0 - c.ug, female);
        } else {
          useHere = false;
          piece("ครึ่งมัลเลียนยูนิต · " + libLabel(ms), ms, pm.kgm / 2, z1 - z0 - c.ug, male + female);
        }
        // corner posts (one section per corner, its turn in the name): a hole across for the bracket bolt
        if (c.corner == 2)
          for (int si = 0; si < c.sides.size(); ++si) {
            const Build::CwSide& S = c.sides[si];
            if (!S.c0 || S.cpSpec.isEmpty()) continue;
            const double zz0 = z0, zz1 = z1;
            const int before = raw.size();
            at(S.A.Translated(gp_Vec(S.pb) * (S.cpDepth / 2) + gp_Vec(Zw) * zz0), S.A.Translated(gp_Vec(S.pb) * (S.cpDepth / 2) + gp_Vec(Zw) * zz1));
            piece("เสามุม · " + (c.post.isEmpty() ? QString("มัลเลียนมุม %1×%2 (หักมุม %3°)").arg(n0(S.cpHalf * 2), n0(S.cpDepth), n0(S.cpTurn))
                                                      : libLabel(S.cpSpec)),
                  S.cpSpec, secProps(S.cpSpec, m).kgm, unit ? zz1 - zz0 - c.ug : zz1 - zz0, 1);
            if (raw.size() == before || !brk) continue;
            for (const Build::CwLayout::Brk& b : c.bracketsAt(si, 0)) {
              if (!b.left && !b.right) continue;
              for (const QPointF& bp : b.bolts) {
                const double zc = bp.y();
                if (zc < zz0 || zc >= zz1) continue;
                Hole h;
                h.at = zc - zz0;
                h.off = bp.x() - S.cpDepth / 2;
                h.dia = c.bd + 2;
                h.face = "ข้าง (ทะลุซ้าย-ขวา ตั้งฉากแนวมุม)";
                raw.last().holes.push_back(h);
              }
            }
          }
      }
      // horizontal members bay by bay: transoms (sloped ones longer, cut at an angle), unit sills and gutters
      // short uprights splitting a cell left / right (the wall's transom section): from transom to transom
      if (!unit)
        for (int i = 0; i < c.sides.size(); ++i) {
          const Build::CwSide& S = c.sides[i];
          for (int k = 0; k + 1 < S.pos.size(); ++k) {
            const QVector<Build::CwCut> cc = c.cuts(i, k, -1);
            const double s0 = S.pos[k], s1 = S.pos[k + 1];
            for (const Build::CwLayout::SubRun& r : c.subRuns(i, k, cc)) {
              const double x = r.s;
              auto zAt = [&](const Build::CwCut& q) { return q.zL + (q.zR - q.zL) * (x - s0) / (s1 - s0); };
              const Build::CwCut &b = cc[r.j0], &t = cc[r.j1 + 1];
              const double len = zAt(t) - (t.gone ? -t.half : t.half) - zAt(b) - (b.gone ? -b.half : b.half);
              at(P(i, x, c.dT / 2, zAt(b)), P(i, x, c.dT / 2, zAt(t)));
              if (len > 20) piece(r.j1 > r.j0 ? QString("เสายืดผ่าน %1 ช่อง").arg(r.j1 - r.j0 + 1) : QString("เสาย่อยแบ่งช่อง"), ts, pt.kgm, len, 1);
            }
          }
        }
      const QString sill = QString("ALU %1x%2x2.5").arg(n0(c.sillH), n0(std::round(c.dM * 0.8)));
      const QString gut = QString("ALU %1x%2x2.5").arg(n0(c.gutH), n0(std::round(c.dM * 0.8)));
      const SecProps ps = unit ? secProps(sill, m) : SecProps(), pg = unit ? secProps(gut, m) : SecProps();
      for (int i = 0; i < c.sides.size(); ++i) {
        const Build::CwSide& S = c.sides[i];
        for (int k = 0; k + 1 < S.pos.size(); ++k) {
          const double run = S.pos[k + 1] - S.pos[k], span = c.transomTo(S, k) - c.transomFrom(S, k);
          if (span < 1) continue;
          for (int b = 0; b < c.bands(); ++b) {
            const QVector<Build::CwCut> bayCuts = c.cuts(i, k, unit ? b : -1);
            for (int ci = 0; ci < bayCuts.size(); ++ci) {
              const Build::CwCut& cut = bayCuts[ci];
              // the bay's bottom / top one: the wall's bottom / top transom
              const int endOf = unit ? 0 : ci == 0 ? -1 : ci + 1 == bayCuts.size() ? 1 : 0;
              if (cut.byVent || cut.gone) continue;  // a window's outer frame stands there / taken out (an opening)
              {
                const double a0 = c.transomFrom(S, k), a1 = c.transomTo(S, k), sl = (cut.zR - cut.zL) / run;
                at(P(i, a0, c.dT / 2, cut.zL + sl * (a0 - S.pos[k])), P(i, a1, c.dT / 2, cut.zL + sl * (a1 - S.pos[k])));
              }
              if (cut.kind == 2) {
                piece("ซิลยูนิต (คานล่าง)", sill, ps.kgm, span, 1);
              } else if (cut.kind == 3) {
                piece("รางน้ำยูนิต (คานบน / stack)", gut, pg.kgm, span, 1);
              } else {
                const double slope = (cut.zR - cut.zL) / run;
                const double ang = 90 - std::atan(std::abs(slope)) * 180 / M_PI;
                const QString spec = cut.prof.isEmpty() ? ts : cut.prof;
                // notched: cut to the nose's length (its own, or one added), the body cut back at each end to the mullion's side
                bool own = c.noseT > 0.5;
                if (!cut.prof.isEmpty()) {
                  Build::CwSec cs;
                  own = Build::cwSection(cut.prof, m, f, f.p("trot"), f.p("tflip") > 0.5, f.p("nauto", 1) > 0.5, true, cs) && cs.nose > 0.5;
                }
                const bool nosed = (own || c.nose > 0.5) && cut.opt.gl != 1;  // glass past it: the bar alone
                double e0 = nosed ? c.noseFrom(S, k) : c.transomFrom(S, k), e1 = nosed ? c.noseTo(S, k) : c.transomTo(S, k);
                const double nA = c.transomFrom(S, k) - e0, nB = e1 - c.transomTo(S, k);
                // ending on a corner post with the mitre: to the corner line at its longest (nose or back)
                double r0 = 0, r1 = 0, aA = 90, aB = 90;
                bool mt0 = false, mt1 = false;
                if (c.corner == 2) {
                  Build::CwSec cs;
                  double nz = c.noseT, dz = c.secSize.value(spec).height();
                  if (Build::cwSection(spec, m, f, f.p("trot"), f.p("tflip") > 0.5, f.p("nauto", 1) > 0.5, true, cs)) nz = cs.nose, dz = cs.d;
                  const double ylo = -std::max(nz, c.nose), yhi = dz;
                  mt0 = c.mitreReach(i, k, true, ylo, yhi, r0, &aA);
                  mt1 = c.mitreReach(i, k, false, ylo, yhi, r1, &aB);
                  if (mt0) e0 = std::min(e0, r0);
                  if (mt1) e1 = std::max(e1, r1);
                }
                // a stretched upright runs through it: cut in pieces at the upright's sides
                const QVector<double> thr = c.subsThrough(i, k, cut.org);
                if (!thr.isEmpty()) {
                  double from = e0;
                  for (int q = 0; q <= thr.size(); ++q) {
                    const double to = q < thr.size() ? thr[q] - c.wT / 2 : e1;
                    if (to - from > 1) {
                      at(P(i, from, c.dT / 2, cut.zL + slope * (from - S.pos[k])), P(i, to, c.dT / 2, cut.zL + slope * (to - S.pos[k])));
                      piece("", spec, cut.prof.isEmpty() ? pt.kgm : secProps(spec, m).kgm, (to - from) * std::sqrt(1 + slope * slope), 1,
                            std::abs(ang - 90) < 0.05 ? 90 : std::round(ang * 10) / 10);
                      raw.last().sec = libLabel(spec) + " (ทรานซัมขาดที่เสายืด)";
                    }
                    if (q < thr.size()) from = thr[q] + c.wT / 2;
                  }
                } else {
                  piece("", spec, cut.prof.isEmpty() ? pt.kgm : secProps(spec, m).kgm, (e1 - e0) * std::sqrt(1 + slope * slope), 1,
                        std::abs(ang - 90) < 0.05 ? 90 : std::round(ang * 10) / 10);
                  // the mullions (or corner posts) it butts into at its ends, drawn on its fab sheet
                  for (int e = 0; e < 2; ++e) {
                    Butt b;
                    b.end = true;
                    b.at = e ? raw.last().len : 0;
                    const bool post = c.corner == 2 && (e ? k + 2 == S.pos.size() && S.c1 : k == 0 && S.c0);
                    b.spec = post && !S.cpSpec.isEmpty() ? S.cpSpec : ms;
                    b.name = post ? "เสามุม" : "มัลเลียน";
                    raw.last().butts.push_back(b);
                  }
                }
                if (thr.isEmpty() && (nA > 0.5 || nB > 0.5))
                  raw.last().sec = libLabel(spec) + QString(" (บากจมูกชนจมูกเสา: ตัดตัวทรานซัมออกปลายละ %1 เหลือจมูก)").arg(n0(std::max(nA, nB)));
                // the top / bottom transom's notch on a face: at each end or its whole length, on its fab sheet as in the
                // profile as drawn (the wall may have turned it)
                if (thr.isEmpty() && endOf != 0 && cut.opt.gl != 1 && cut.kind == 0) {
                  Build::CwSec cs;
                  if (Build::cwSection(spec, m, f, f.p("trot") + cut.opt.rot, (f.p("tflip") > 0.5) != cut.opt.flip, f.p("nauto", 1) > 0.5, true, cs)) {
                    Build::shiftSec(cs, c.trShift(cs.nose, cut.opt.off));
                    QRectF nr;
                    bool full = false, bottom = true;
                    const SecProps sp = secProps(spec, m);
                    if (sp.ok && c.endNotch(cs, endOf > 0, f.p("side", 1) >= 0 ? 1 : -1, nr, &full, &bottom)) {
                      const QRectF rr = QRectF(cs.toRaw(nr.topLeft()), cs.toRaw(nr.bottomRight())).normalized();
                      const QPointF nx = cs.toRaw(QPointF(1, 0)) - cs.toRaw(QPointF(0, 0));  // into the face, as drawn
                      const QRectF& bx = sp.box;
                      Hole h;
                      h.front = std::abs(nx.y()) > 0.5;  // the face is the profile's front / back as drawn
                      if (h.front) {
                        h.off = rr.center().x() - bx.center().x(), h.h = rr.width(), h.deep = rr.height() - 1;
                        h.fromMax = rr.bottom() > bx.bottom() + 0.5;
                      } else {
                        h.off = rr.center().y() - bx.center().y(), h.h = rr.height(), h.deep = rr.width() - 1;
                        h.fromMax = rr.right() > bx.right() + 0.5;
                      }
                      const double sk = std::sqrt(1 + slope * slope), len = raw.last().len;
                      const QString fc = bottom ? "หน้าล่าง" : "หน้าบน";
                      h.face = QString("%1 ลึก %2").arg(fc, QString::number(h.deep, 'f', 1));
                      if (full) {
                        h.at = len / 2, h.w = len;
                        raw.last().holes.push_back(h);
                      } else {
                        const double L = std::min(c.enl, (c.transomTo(S, k) - c.transomFrom(S, k)) / 2) * sk;
                        h.w = L;
                        h.at = (c.transomFrom(S, k) - e0) * sk + L / 2;
                        raw.last().holes.push_back(h);
                        h.at = (c.transomTo(S, k) - e0) * sk - L / 2;
                        raw.last().holes.push_back(h);
                      }
                      raw.last().sec += full ? QString(" · โกรก%1ตลอดเส้น กว้าง %2 ลึก %3").arg(fc, n0(nr.height()), QString::number(h.deep, 'f', 1))
                                             : QString(" · บาก%1ปลายละ %2 กว้าง %3 ลึก %4").arg(fc, n0(std::min(c.enl, (c.transomTo(S, k) - c.transomFrom(S, k)) / 2)),
                                                                                             n0(nr.height()), QString::number(h.deep, 'f', 1));
                    }
                  }
                }
                if (mt0 || mt1) {
                  if (mt0) raw.last().angA = std::round(aA * 10) / 10;
                  if (mt1) raw.last().angB = std::round(aB * 10) / 10;
                  raw.last().sec = libLabel(spec) + QString(" (ตัดเฉียง %1° ชนกันที่มุม บากหลบเสามุม)").arg(QString::number(std::round((mt0 ? aA : aB) * 10) / 10));
                }
                if (c.sty == 1) {
                  // its pressure plate and cap, between the mullions' caps
                  const double e = c.ppW / 2 + 2;
                  const double a0 = k == 0 && S.c0 && c.corner != 1 ? c.transomFrom(S, k) : std::max(c.transomFrom(S, k), S.pos[k] + e);
                  const double a1 = k + 2 == S.pos.size() && S.c1 && c.corner != 1 ? c.transomTo(S, k) : std::min(c.transomTo(S, k), S.pos[k + 1] - e);
                  const double cl = (a1 - a0) * std::sqrt(1 + slope * slope);
                  const bool was = useHere;
                  useHere = false;
                  piece("เพรสเชอร์เพลท (ทรานซัม)", ppSpec, secProps(ppSpec, m).kgm, cl, 1);
                  piece("ฝาครอบ cover cap (ทรานซัม)", capSpec, secProps(capSpec, m).kgm, cl, 1);
                  useHere = was;
                }
                // ending on a corner post: that end is cut along the post's side (in plan)
                if (c.corner == 2 && !mt0 && !mt1) {
                  const double sl = k == 0 && S.c0 ? S.cpSlope0 : k + 2 == S.pos.size() && S.c1 ? -S.cpSlope1 : 0;
                  if (std::abs(sl) > 1e-3) {
                    const double a = std::round((90 - std::atan(std::abs(sl)) * 180 / M_PI) * 10) / 10;
                    if (k == 0 && S.c0) raw.last().angA = a;
                    else raw.last().angB = a;
                    raw.last().sec = libLabel(spec) + " (ปลายเฉียงชนเสามุม)";
                  }
                }
              }
            }
          }
        }
      }
      // windows in cells: outer frame sides full height, top and bottom between them; the sash the same way
      if (!unit)
        for (const Build::CwLayout::VentGeo& g : c.ventGeos()) {
          if (!g.why.isEmpty()) continue;
          const Build::CwLayout::Vent& v = *g.v;
          const QString kn = v.door() ? (v.kind == 6 ? "ประตูบานคู่" : "ประตูบานเดี่ยว") : v.kind == 1 ? "บานกระทุ้ง" : "บานเปิด";
          auto put = [&](const QString& what, const QString& spec, double len, int qty) {
            piece(QString("%1 %2 · %3").arg(kn, what, libLabel(spec)), spec, secProps(spec, m).kgm, len, qty);
          };
          if (v.door()) {
            const int nl = g.leaf.size();
            const double lw = g.leaf[0].second - g.leaf[0].first;
            put("วงกบข้าง", v.fs, g.zt - g.zb, 2);
            put("วงกบบน", v.ft, g.m1 - g.m0 - 2 * g.fsw, 1);
            put("ขอบบานข้าง", v.ss, g.c1 - g.c0, 2 * nl);
            put("ขอบบานบน", v.st, lw - 2 * g.ssw, nl);
            put("ขอบบานล่าง", v.sb, lw - 2 * g.ssw, nl);
            continue;
          }
          // mitred corners: every member its full outside length, both ends cut at 45°
          auto put4 = [&](const QString& what, const QString& sS, const QString& sT, const QString& sB, double w, double h, double wS, bool mit) {
            const double a = mit ? 45 : 90;
            const QString j = mit ? " (ตัดบาก 45°)" : "";
            put(what + "ข้าง" + j, sS, h, 2);
            if (mit) raw.last().angA = raw.last().angB = a;
            put(what + "บน" + j, sT, mit ? w : w - 2 * wS, 1);
            if (mit) raw.last().angA = raw.last().angB = a;
            put(what + "ล่าง" + j, sB, mit ? w : w - 2 * wS, 1);
            if (mit) raw.last().angA = raw.last().angB = a;
          };
          put4("กรอบนอก", v.fs, v.ft, v.fb, g.m1 - g.m0, g.zt - g.zb, g.fsw, v.joint & 1);
          put4("กรอบบาน", v.ss, v.st, v.sb, g.a1 - g.a0, g.c1 - g.c0, g.ssw, v.joint & 2);
        }
    }
  }
  // roofs: every truss member (all trusses alike), purlins in lengths that fit the stock between trusses; gutter frames
  for (const Feature& f : m.feats) {
    if (f.off) continue;
    auto put = [&](const QString& name, const QString& spec, double len, int qty, const QString& who, double angA = 90, double angB = 90) {
      if (len < 1 || qty <= 0) return;
      Piece p;
      p.sec = name.isEmpty() ? libLabel(spec) : name;
      p.spec = spec;
      p.kgm = secProps(spec, m).kgm;
      p.len = std::round(len);
      p.angA = angA, p.angB = angB;
      p.qty = qty;
      p.from << who;
      raw.push_back(p);
    };
    if (f.type == FT::Roof) {
      const Build::RoofLayout r = Build::roofLayout(f, m);
      if (!r.ok) continue;
      const QString who = nameOf(f.body, "โครงหลังคา");
      const int nt = r.trusses.size();
      for (const Build::RoofBar& b : r.bars) {
        const double L = QLineF(b.a, b.b).length();
        // a sloped member meets the level / upright ones at the slope's angle
        const double ang = b.kind == 0 ? 90 - std::atan(r.t) * 180 / M_PI : b.kind == 3 ? std::abs(std::atan2(b.b.y() - b.a.y(), b.b.x() - b.a.x())) * 180 / M_PI : 90;
        const double a = std::abs(ang - 90) < 0.05 ? 90 : std::round(std::min(ang, 180 - ang) * 10) / 10;
        put(b.kind <= 1 ? QString("คอร์ดโครงถัก · %1").arg(libLabel(r.chord)) : QString("เสาค้ำ / ค้ำยัน · %1").arg(libLabel(r.web)), b.kind <= 1 ? r.chord : r.web, L, nt,
            who, a, a);
      }
      const int parts = std::max(1, int(std::ceil(r.run() / 6000 - 1e-9)));
      put(QString("แป · %1").arg(libLabel(r.purlin)), r.purlin, r.run() / parts, int(r.purlins.size()) * parts, nameOf(f.body2, "แป"));
    } else if (f.type == FT::Gutter) {
      if (f.pts.size() < 2) continue;
      const QString who = nameOf(f.body, "โครงรางน้ำ"), fs = f.s("fs", "BOX 40x40x2");
      QVector<SkShape> l;
      QRectF b;
      const double a = Build::section(fs, m, &f, l, b, nullptr) ? std::max(b.width(), b.height()) : 40;
      const double L = QLineF(f.pts[0], f.pts[1]).length(), gw = std::max(60.0, f.p("gw", 150)), gd = std::max(60.0, f.p("gd", 150));
      const int n = std::max(1, int(std::ceil(L / std::max(300.0, f.p("bs", 1000)) - 1e-9))) + 1;
      put("โครงรับราง · ตัวล่าง", fs, gw + 2 * a, n, who);
      put("โครงรับราง · ขาตั้ง", fs, gd + a, n, who);
      put("โครงรับราง · ขาตั้งนอก", fs, gd + a - 20, n, who);
      const int parts = std::max(1, int(std::ceil(L / 6000 - 1e-9)));
      put("โครงรับราง · ราวยาว", fs, L / parts, 2 * parts, who);
    }
  }
  // the same pieces together, marked by section (A, B, ...) and number
  QVector<Piece> out;
  auto sig = [](const Piece& p) {
    QString s = p.sec + "|" + p.spec + "|" + QString::number(std::lround(p.len)) + "|" + angText(p.angA) + "|" + angText(p.angB);
    for (const Hole& h : p.holes)
      s += QString("|%1,%2,%3,%4,%5,%6").arg(std::lround(h.at)).arg(std::lround(h.off)).arg(h.dia, 0, 'f', 1).arg(std::lround(h.w)).arg(std::lround(h.h)).arg(h.face);
    for (const Butt& b : p.butts) s += QString("|B%1,%2,%3,%4").arg(std::lround(b.at)).arg(b.spec).arg(b.side).arg(b.end);
    return s;
  };
  QMap<QString, int> at;
  for (const Piece& p : raw) {
    const QString k = sig(p);
    auto it = at.find(k);
    if (it == at.end()) {
      at.insert(k, out.size());
      out.push_back(p);
    } else {
      Piece& q = out[it.value()];
      q.qty += p.qty;
      q.locs += p.locs;
      for (const QString& w : p.from)
        if (!q.from.contains(w)) q.from << w;
    }
  }
  // the places in each part's own frame put where the part is
  for (Piece& p : out)
    for (Loc& l : p.locs) {
      if (l.world) continue;
      for (const Body& bd : m.bodies)
        if (bd.id == l.body && bd.place.Form() != gp_Identity) {
          l.a.Transform(bd.place);
          l.b.Transform(bd.place);
        }
      l.world = true;
    }
  std::sort(out.begin(), out.end(), [](const Piece& a, const Piece& b) { return a.sec != b.sec ? a.sec < b.sec : a.len > b.len; });
  QMap<QString, QChar> letter;
  QMap<QString, int> count;
  for (Piece& p : out) {
    if (!letter.contains(p.sec)) {
      int n = letter.size();
      letter[p.sec] = n < 26 ? QChar('A' + n) : QChar('a' + (n - 26) % 26);
    }
    p.mark = QString(letter[p.sec]) + QString::number(++count[p.sec]);
  }
  return out;
}

// every copy of a piece type as solids where they stand (the whole solid, or this piece's length of a longer one)
QVector<TopoDS_Shape> pieceShapes(const Piece& p, const Model& model) {
  QVector<TopoDS_Shape> out;
  const Alu::SecProps sp = secProps(p.spec, model);
  const double R = sp.ok ? std::max(sp.box.width(), sp.box.height()) : 200;
  QHash<int, QVector<QPair<TopoDS_Shape, Bnd_Box>>> solids;  // each part's solids where they are
  int n = 0;
  for (const Loc& l : p.locs) {
    if (++n > 400) break;
    const Body* b = nullptr;
    for (const Body& x : model.bodies)
      if (x.id == l.body) b = &x;
    if (!b || !model.shape.contains(l.body) || model.shape[l.body].IsNull()) continue;
    if (!solids.contains(l.body)) {
      QVector<QPair<TopoDS_Shape, Bnd_Box>>& v = solids[l.body];
      for (TopExp_Explorer e(model.shape[l.body], TopAbs_SOLID); e.More(); e.Next()) {
        TopoDS_Shape s = e.Current();
        if (b->place.Form() != gp_Identity) s = s.Moved(TopLoc_Location(b->place));
        Bnd_Box bx;
        BRepBndLib::Add(s, bx);
        if (!bx.IsVoid()) v.push_back({s, bx});
      }
    }
    const double L = l.a.Distance(l.b);
    if (L < 1) {
      // a whole part (its middle): every solid of it
      for (const auto& q : solids[l.body]) out << q.first;
      continue;
    }
    const gp_Dir u(gp_Vec(l.a, l.b));
    for (const auto& q : solids[l.body]) {
      double x0, y0, z0, x1, y1, z1;
      q.second.Get(x0, y0, z0, x1, y1, z1);
      const gp_Pnt c((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
      const gp_Vec ac(l.a, c);
      const double along = ac.Dot(gp_Vec(u));
      if ((ac - gp_Vec(u) * along).Magnitude() > R) continue;  // not on this piece's axis
      double t0 = 1e300, t1 = -1e300;
      for (int k = 0; k < 8; ++k) {
        const gp_Pnt cn(k & 1 ? x1 : x0, k & 2 ? y1 : y0, k & 4 ? z1 : z0);
        const double t = gp_Vec(l.a, cn).Dot(gp_Vec(u));
        t0 = std::min(t0, t), t1 = std::max(t1, t);
      }
      if (t1 < 5 || t0 > L - 5) continue;
      if (t0 >= -R && t1 <= L + R) {
        out << q.first;  // the solid is this piece
        continue;
      }
      // a longer solid (a mullion through several floors): only this piece's length of it
      try {
        const gp_Dir v1 = std::abs(u.Z()) < 0.9 ? gp_Dir(gp_Vec(u).Crossed(gp_Vec(0, 0, 1))) : gp_Dir(1, 0, 0);
        const gp_Dir v2(gp_Vec(u).Crossed(gp_Vec(v1)));
        const double w = R + 50;
        const gp_Pnt o = l.a.Translated(-gp_Vec(v1) * w - gp_Vec(v2) * w);
        const TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Ax2(o, u, v1), 2 * w, 2 * w, L).Shape();
        BRepAlgoAPI_Common cm(q.first, box);
        if (cm.IsDone() && !cm.Shape().IsNull()) out << cm.Shape();
      } catch (...) {
      }
    }
  }
  return out;
}

int pieceAt(const QVector<Piece>& ps, int body, const gp_Pnt& p, QVector<int>* alike) {
  double best = 1e300;
  int bi = -1;
  QVector<QPair<double, int>> all;
  for (int i = 0; i < ps.size(); ++i)
    for (const Loc& l : ps[i].locs) {
      if (l.body != body) continue;
      const gp_Vec ab(l.a, l.b), ap(l.a, p);
      const double L2 = ab.SquareMagnitude();
      const double t = L2 > 1e-9 ? std::clamp(ap.Dot(ab) / L2, 0.0, 1.0) : 0.0;
      const double d = p.Distance(l.a.Translated(ab * t));
      all.push_back({d, i});
      if (d < best) best = d, bi = i;
    }
  if (alike) {
    alike->clear();
    for (const auto& q : all)
      if (q.first < best + 1 && !alike->contains(q.second)) alike->push_back(q.second);
  }
  return bi;
}

QVector<Bar> barPlan(const QVector<Piece>& ps, double stock, double kerf) {
  QMap<QString, QVector<QPair<QString, double>>> bySec;
  for (const Piece& p : ps)
    for (int k = 0; k < p.qty; ++k) bySec[p.sec].push_back({p.mark, p.len});
  QVector<Bar> out;
  for (auto it = bySec.begin(); it != bySec.end(); ++it) {
    QVector<QPair<QString, double>> v = it.value();
    std::stable_sort(v.begin(), v.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    QVector<Bar> bars;
    for (const auto& c : v) {
      bool put = false;
      for (Bar& b : bars)
        if (b.left >= c.second + (b.cuts.isEmpty() ? 0 : kerf)) {
          b.left -= c.second + (b.cuts.isEmpty() ? 0 : kerf);
          b.cuts.push_back(c);
          put = true;
          break;
        }
      if (!put) {
        Bar b;
        b.sec = it.key();
        b.stock = stock;
        b.cuts.push_back(c);
        b.left = stock - c.second;
        bars.push_back(b);
      }
    }
    out += bars;
  }
  return out;
}

// MaxRects, best short side fit, with 90° turns
QVector<Sheet> nest(const QVector<QSizeF>& sizes, double W, double H, double gap, QVector<int>* tooBig) {
  struct Free {
    double x, y, w, h;
  };
  QVector<int> order;
  for (int i = 0; i < sizes.size(); ++i) order.push_back(i);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return sizes[a].width() * sizes[a].height() > sizes[b].width() * sizes[b].height(); });
  QVector<Sheet> sheets;
  QVector<QVector<Free>> free;
  auto fits = [&](double w, double h) { return (w <= W + 1e-6 && h <= H + 1e-6) || (h <= W + 1e-6 && w <= H + 1e-6); };
  for (int idx : order) {
    const double w0 = sizes[idx].width(), h0 = sizes[idx].height();
    if (!fits(w0, h0)) {
      if (tooBig) tooBig->push_back(idx);
      continue;
    }
    const double w = w0 + gap, h = h0 + gap;
    int bs = -1, bf = -1;
    bool brot = false;
    double bestShort = 1e300, bestLong = 1e300;
    auto tryIn = [&](int s) {
      for (int k = 0; k < free[s].size(); ++k) {
        const Free& fr = free[s][k];
        for (int r = 0; r < 2; ++r) {
          const double ww = r ? h : w, hh = r ? w : h;
          // the last gap may run past the sheet edge
          if (ww > fr.w + gap + 1e-6 || hh > fr.h + gap + 1e-6) continue;
          if (fr.x + ww - gap > W + 1e-6 || fr.y + hh - gap > H + 1e-6) continue;
          const double ls = std::min(std::abs(fr.w - ww), std::abs(fr.h - hh)), ll = std::max(std::abs(fr.w - ww), std::abs(fr.h - hh));
          if (ls < bestShort || (ls == bestShort && ll < bestLong)) bestShort = ls, bestLong = ll, bs = s, bf = k, brot = r;
        }
      }
    };
    for (int s = 0; s < sheets.size() && bs < 0; ++s) tryIn(s);
    if (bs < 0) {
      Sheet sh;
      sh.W = W, sh.H = H;
      sheets.push_back(sh);
      free.push_back({{0, 0, W + gap, H + gap}});
      tryIn(sheets.size() - 1);
      if (bs < 0) continue;
    }
    const Free fr = free[bs][bf];
    const double ww = brot ? h : w, hh = brot ? w : h;
    Placed p;
    p.idx = idx, p.x = fr.x, p.y = fr.y, p.w = brot ? h0 : w0, p.h = brot ? w0 : h0, p.rot = brot;
    sheets[bs].items.push_back(p);
    sheets[bs].used += w0 * h0 / (W * H);
    // split every free rectangle the new one overlaps
    QVector<Free> nf;
    for (const Free& f : free[bs]) {
      if (p.x >= f.x + f.w || p.x + ww <= f.x || p.y >= f.y + f.h || p.y + hh <= f.y) {
        nf.push_back(f);
        continue;
      }
      if (p.x > f.x) nf.push_back({f.x, f.y, p.x - f.x, f.h});
      if (p.x + ww < f.x + f.w) nf.push_back({p.x + ww, f.y, f.x + f.w - p.x - ww, f.h});
      if (p.y > f.y) nf.push_back({f.x, f.y, f.w, p.y - f.y});
      if (p.y + hh < f.y + f.h) nf.push_back({f.x, p.y + hh, f.w, f.y + f.h - p.y - hh});
    }
    QVector<Free> pruned;
    for (int i = 0; i < nf.size(); ++i) {
      bool inside = false;
      for (int j = 0; j < nf.size() && !inside; ++j) {
        if (i == j) continue;
        const Free &a = nf[i], &b = nf[j];
        if (a.x >= b.x - 1e-9 && a.y >= b.y - 1e-9 && a.x + a.w <= b.x + b.w + 1e-9 && a.y + a.h <= b.y + b.h + 1e-9)
          inside = !(std::abs(a.x - b.x) < 1e-9 && std::abs(a.y - b.y) < 1e-9 && std::abs(a.w - b.w) < 1e-9 && std::abs(a.h - b.h) < 1e-9) || j < i;
      }
      if (!inside && nf[i].w > 1e-6 && nf[i].h > 1e-6) pruned.push_back(nf[i]);
    }
    free[bs] = pruned;
  }
  return sheets;
}

// ---------------------------------------------------------------- wind check
QVector<WindRow> windCheck(const Model& m, double q, int lim, double fy, double tribMember) {
  QVector<WindRow> out;
  const double E = 70000;           // MPa, aluminium
  const double allow = fy / 1.65;   // allowable bending stress
  const double qq = q * 1e-3;       // kPa -> N/mm²
  auto limitOf = [&](double L) {
    if (lim == 1) return L / 240;
    if (lim == 2) return L / 360;
    return L <= 4115 ? std::min(L / 175, 19.05) : L / 240 + 6.35;
  };
  // I about the axis along the facade for a section turned by quarter turns
  auto bendProps = [&](const QString& spec, int quarter, double& I, double& c) {
    SecProps p = secProps(spec, m);
    if (!p.ok) return false;
    const bool turned = (std::abs(quarter) % 2) == 1;
    I = turned ? p.iyy : p.ixx;
    c = turned ? std::max(p.box.right() - p.cx, p.cx - p.box.left()) : std::max(p.box.bottom() - p.cy, p.cy - p.box.top());
    return I > 0;
  };
  const double Es = 200000, allowS = 0.6 * 245;  // steel inside (SS400 / STKR400)
  auto check = [&](WindRow r, const QString& cat) {
    r.w = qq * r.trib;
    // aluminium and the steel inside bend together: the stiffness adds, the moment is shared by stiffness
    r.EI = E * r.I + (r.steel.isEmpty() ? 0 : Es * r.Is);
    r.delta = 5 * r.w * std::pow(r.L, 4) / (384 * r.EI);
    r.lim = limitOf(r.L);
    const double M = r.w * r.L * r.L / 8;
    r.sigma = M * (E * r.I / r.EI) * r.c / r.I;
    r.allow = allow;
    if (!r.steel.isEmpty() && r.Is > 0) {
      r.sigmaS = M * (Es * r.Is / r.EI) * r.cs / r.Is;
      r.allowS = allowS;
    }
    r.reaction = r.w * r.L / 2;
    r.okD = r.delta <= r.lim;
    r.okS = r.sigma <= r.allow && (r.steel.isEmpty() || r.sigmaS <= r.allowS);
    if (!r.okD || !r.okS) {
      // the lightest library section of the same kind that passes
      const double needI = 5 * r.w * std::pow(r.L, 4) / (384 * E * r.lim);
      double bestKg = 1e300;
      for (const LibItem& it : library()) {
        if (!cat.isEmpty() && it.cat != cat) continue;
        double I = 0, c = 0;
        if (!bendProps(it.spec, 0, I, c)) continue;
        const double sig = r.w * r.L * r.L / 8 * c / I;
        const double kg = secProps(it.spec, m).kgm;
        if (I >= needI && sig <= allow && kg < bestKg) bestKg = kg, r.better = it.label;
      }
      if (!r.steel.isEmpty())
        r.better = QString("ต้องการ I รวม (เทียบอลูมิเนียม) ≥ %1 ซม⁴ ตอนนี้ %2 · ขยายเหล็กเสริม หรือลดระยะช่วง")
                       .arg(n0(std::round(needI / 1e4)), n0(std::round(r.EI / E / 1e4)));
      else if (r.better.isEmpty())
        r.better = QString("ต้องการ I ≥ %1 ซม⁴ (เพิ่มเหล็กเสริมในมัลเลียน หรือลดระยะช่วง)").arg(n0(std::round(needI / 1e4)));
    }
    out.push_back(r);
  };
  // the steel put inside members (reinforce tool): by the curtain wall and place it was put in, or by its axis
  struct Steel {
    int host = 0;
    QString at, spec;
    gp_Pnt a, b;
    double len = 0;
  };
  QVector<Steel> steels;
  for (const Feature& f : m.feats) {
    if (f.off || f.type != FT::Member || f.s("kind") != "reinf" || f.p3.size() != 2) continue;
    Steel st;
    st.host = int(std::lround(f.p("host"))), st.at = f.s("at"), st.spec = f.s("sec");
    st.a = f.p3[0], st.b = f.p3[1], st.len = st.a.Distance(st.b);
    steels.push_back(st);
  }
  // the steel's I the same way as the aluminium's (its spec is drawn in the profile's own placed axes)
  auto steelIn = [&](WindRow& r, const Steel* st, bool weak) {
    if (!st) return;
    SecProps p = secProps(st->spec, m);
    if (!p.ok) return;
    const bool useY = weak ? p.iyy < p.ixx : false;
    r.steel = st->spec;
    r.Is = useY ? p.iyy : p.ixx;
    r.cs = useY ? std::max(p.box.right() - p.cx, p.cx - p.box.left()) : std::max(p.box.bottom() - p.cy, p.cy - p.box.top());
  };
  // steel too short for the span does not count
  auto steelAt = [&](int host, const QString& at, double L) -> const Steel* {
    for (const Steel& st : steels)
      if (st.host == host && st.at == at && st.len >= 0.9 * L) return &st;
    return nullptr;
  };
  for (const Feature& f : m.feats) {
    if (f.off) continue;
    if (f.type == FT::Curtain) {
      const bool unit = f.p("sys") > 0.5;
      const QString ms = f.s("m", unit ? "MUL 75x200x3" : "MUL 65x150x2.5"), ts = f.s("t", "TR 65x100x2.2");
      const Build::CwLayout c = Build::curtainLayout(f, m);
      double bay = 0, span = 0, band = 0;
      for (int i = 0; i < c.sides.size(); ++i) {
        const Build::CwSide& S = c.sides[i];
        for (int k = 0; k + 1 < S.pos.size(); ++k) {
          const double run = S.pos[k + 1] - S.pos[k];
          if (run - c.wM < 1) continue;
          bay = std::max(bay, run);
          // each transom carries half the glass below it and half above it (sloped: its run along the slope)
          for (int b = 0; b < c.bands(); ++b) {
            const QVector<Build::CwCut> cuts = c.cuts(i, k, unit ? b : -1);
            for (int j = 0; j < cuts.size(); ++j) {
              if (cuts[j].kind >= 2) continue;
              auto mid = [&](int q) { return (cuts[q].zL + cuts[q].zR) / 2; };
              const double below = j > 0 ? mid(j) - mid(j - 1) : 0, above = j + 1 < cuts.size() ? mid(j + 1) - mid(j) : 0;
              const double slope = (cuts[j].zR - cuts[j].zL) / run;
              if ((below + above) / 2 > band) {
                band = (below + above) / 2;
                span = (run - c.wM) * std::sqrt(1 + slope * slope);
              } else if (std::abs((below + above) / 2 - band) < 1) {
                span = std::max(span, (run - c.wM) * std::sqrt(1 + slope * slope));
              }
            }
          }
        }
      }
      double floor = 0;
      for (int k = 0; k < c.levels.size(); ++k) floor = std::max(floor, (k + 1 < c.levels.size() ? c.levels[k + 1] : c.H) - c.levels[k]);
      const double Lm = unit ? floor - c.ug : floor;
      // each mullion carries half the bay either side of it; the ones with steel inside apart, by their steel
      QMap<QString, double> tribBy;  // steel spec ("" = none) -> the widest glass any such mullion carries
      for (int i = 0; i < c.sides.size(); ++i) {
        const Build::CwSide& S = c.sides[i];
        for (int k = 0; k < S.pos.size(); ++k) {
          if (!S.mull[k]) continue;
          double tr = 0;
          if (k > 0) tr += (S.pos[k] - S.pos[k - 1]) / 2;
          else if (S.c0 && i > 0) tr += (c.sides[i - 1].pos.last() - c.sides[i - 1].pos.value(c.sides[i - 1].pos.size() - 2)) / 2;
          if (k + 1 < S.pos.size()) tr += (S.pos[k + 1] - S.pos[k]) / 2;
          else if (S.c1 && i + 1 < c.sides.size() && c.sides[i + 1].pos.size() > 1) tr += c.sides[i + 1].pos[1] / 2;
          const Steel* st = unit ? nullptr : steelAt(f.id, QString("m:%1:%2").arg(i).arg(k), Lm);
          const QString key = st ? st->spec : QString();
          tribBy[key] = std::max(tribBy.value(key), tr);
        }
      }
      if (tribBy.isEmpty()) tribBy[QString()] = bay;
      for (auto it = tribBy.begin(); it != tribBy.end(); ++it) {
        WindRow r;
        r.what = QString("มัลเลียน ผนังกระจก%1 · ช่วงชั้น%2").arg(unit ? "ยูนิไทซ์" : "", it.key().isEmpty() ? QString() : QString(" · มีเหล็กเสริม"));
        r.sec = libLabel(ms) + (it.key().isEmpty() ? QString() : " + เหล็กเสริม " + it.key());
        r.L = Lm;
        r.trib = it.value();
        Steel tmp;
        tmp.spec = it.key();
        if (!it.key().isEmpty()) steelIn(r, &tmp, false);
        // unitized: the two halves together work about like the whole box
        if (bendProps(ms, int(std::lround(f.p("mrot") / 90)), r.I, r.c)) check(r, "มัลเลียน / ทรานซัม");
      }
      if (c.posts() > 0) {
        for (int i = 0; i < c.sides.size(); ++i) {
          const Build::CwSide& S = c.sides[i];
          if (!S.c0 || S.cpSpec.isEmpty()) continue;
          WindRow p;
          p.what = QString("เสามุม ผนังกระจก · ช่วงชั้น (ด้าน %1/%2)").arg(i).arg(i + 1);
          p.sec = "เสามุม · " + libLabel(S.cpSpec);
          p.L = Lm;
          // half a bay on each side, at an angle: about one bay
          p.trib = (S.pos.size() > 1 ? S.pos[1] / 2 : bay / 2) + (i > 0 && c.sides[i - 1].pos.size() > 1 ? (c.sides[i - 1].L - c.sides[i - 1].pos.value(c.sides[i - 1].pos.size() - 2)) / 2 : bay / 2);
          if (const Steel* st = steelAt(f.id, QString("p:%1").arg(i), Lm)) {
            steelIn(p, st, false);
            p.sec += " + เหล็กเสริม " + st->spec;
          }
          if (bendProps(S.cpSpec, 0, p.I, p.c)) check(p, "มัลเลียน / ทรานซัม");
        }
      }
      // transoms: the one that bends most (glass band × span⁴), and apart any with steel inside
      struct TrG {
        double band = 0, span = 0;
      };
      QMap<QString, TrG> trBy;
      for (int i = 0; i < c.sides.size(); ++i) {
        const Build::CwSide& S = c.sides[i];
        for (int k = 0; k + 1 < S.pos.size(); ++k) {
          const double run = S.pos[k + 1] - S.pos[k];
          if (run - c.wM < 1) continue;
          for (int b = 0; b < c.bands(); ++b) {
            const QVector<Build::CwCut> cuts = c.cuts(i, k, unit ? b : -1);
            for (int j = 0; j < cuts.size(); ++j) {
              if (cuts[j].kind >= 2) continue;
              auto mid = [&](int q) { return (cuts[q].zL + cuts[q].zR) / 2; };
              const double below = j > 0 ? mid(j) - mid(j - 1) : 0, above = j + 1 < cuts.size() ? mid(j + 1) - mid(j) : 0;
              const double slope = (cuts[j].zR - cuts[j].zL) / run;
              const double bd = (below + above) / 2, sp = (run - c.wM) * std::sqrt(1 + slope * slope);
              const Steel* st = unit ? nullptr : steelAt(f.id, QString("t:%1:%2:%3").arg(i).arg(k).arg(cuts[j].org, 0, 'f', 1), sp);
              TrG& g = trBy[st ? st->spec : QString()];
              if (bd * std::pow(sp, 4) > g.band * std::pow(g.span, 4)) g.band = bd, g.span = sp;
            }
          }
        }
      }
      (void)band;
      (void)span;
      for (auto it = trBy.begin(); it != trBy.end(); ++it) {
        if (it.value().band <= 0) continue;
        WindRow t;
        t.what = QString("ทรานซัม ผนังกระจก · ช่องที่แอ่นมากสุด%1").arg(it.key().isEmpty() ? QString() : QString(" · มีเหล็กเสริม"));
        t.sec = libLabel(ts) + (it.key().isEmpty() ? QString() : " + เหล็กเสริม " + it.key());
        t.L = it.value().span;
        t.trib = it.value().band;
        Steel tmp;
        tmp.spec = it.key();
        if (!it.key().isEmpty()) steelIn(t, &tmp, false);
        if (bendProps(ts, int(std::lround(f.p("trot") / 90)), t.I, t.c)) check(t, "มัลเลียน / ทรานซัม");
      }
    } else if (f.type == FT::Opening && hasGrid(f)) {
      GridLayout L = layoutOf(f);
      const double fd = std::clamp(f.p("fd", 100), 20.0, std::max(50.0, f.p("wt", 200)));
      const QString spec = QString("ALU %1x%2x1.6").arg(n0(L.fw), n0(fd));
      double I = 0, cc = 0;
      if (!bendProps(spec, 0, I, cc)) continue;
      for (int k = 0; k < L.bars.size(); ++k) {
        const QRectF& b = L.bars[k];
        WindRow r;
        r.sec = QString("%1×%2").arg(n0(L.fw), n0(fd));
        r.I = I, r.c = cc;
        double nearW = 0;
        if (L.barVertical[k]) {
          r.what = "เสากลางประตูหน้าต่าง";
          r.L = b.height();
          for (const Bay& bay : L.bays)
            if (bay.clear.top() < b.bottom() && bay.clear.bottom() > b.top() && (std::abs(bay.clear.right() - b.left()) < 1 || std::abs(bay.clear.left() - b.right()) < 1))
              nearW += bay.clear.width() / 2;
        } else {
          r.what = "คานกลางประตูหน้าต่าง";
          r.L = b.width();
          for (const Bay& bay : L.bays)
            if (std::abs(bay.clear.bottom() - b.top()) < 1 || std::abs(bay.clear.top() - b.bottom()) < 1) nearW = std::max(nearW, bay.clear.height() / 2);
          nearW *= 2;
        }
        r.trib = std::max(nearW, 100.0);
        check(r, "กล่อง (ท่อเหลี่ยม)");
      }
    } else if (f.type == FT::Member && f.s("group") == "alu" && f.p3.size() == 2) {
      const gp_Vec d(f.p3[0], f.p3[1]);
      if (d.Magnitude() < 1 || std::abs(d.Z()) / d.Magnitude() < 0.9) continue;  // standing members only
      SecProps p = secProps(f.s("sec"), m);
      if (!p.ok) continue;
      WindRow r;
      r.what = "เสาอลูมิเนียม (รับลมกว้าง " + n0(tribMember) + " มม.)";
      r.sec = libLabel(f.s("sec"));
      r.L = d.Magnitude();
      r.trib = tribMember;
      // which way the wind takes it is not known: the weaker way
      r.I = std::min(p.ixx, p.iyy);
      r.c = p.ixx <= p.iyy ? std::max(p.box.bottom() - p.cy, p.cy - p.box.top()) : std::max(p.box.right() - p.cx, p.cx - p.box.left());
      // steel inside it: on its axis, most of its length
      for (const Steel& st : steels) {
        const gp_Lin ln(f.p3[0], gp_Dir(d));
        if (st.len < 0.9 * r.L || ln.Distance(st.a) > 5 || ln.Distance(st.b) > 5) continue;
        SecProps q = secProps(st.spec, m);
        if (!q.ok) continue;
        const bool useY = !(p.ixx <= p.iyy);
        r.steel = st.spec;
        r.Is = useY ? q.iyy : q.ixx;
        r.cs = useY ? std::max(q.box.right() - q.cx, q.cx - q.box.left()) : std::max(q.box.bottom() - q.cy, q.cy - q.box.top());
        r.sec += " + เหล็กเสริม " + st.spec;
        break;
      }
      check(r, "กล่อง (ท่อเหลี่ยม)");
    }
  }
  return out;
}

}  // namespace Alu
