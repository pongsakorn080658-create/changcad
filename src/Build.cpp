// ChangCAD - building, aluminium and sheet parts.
#include "Build.h"

#include <QFile>
#include <QPainterPath>
#include <QPolygonF>
#include <QRegularExpression>
#include <QTextStream>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRep_Tool.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Face.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Pln.hxx>
#include <gp_Quaternion.hxx>

#include <algorithm>
#include <cmath>

#include "Plan.h"
#include "Kits.h"
#include "Alu.h"

namespace Build {

// ---------------------------------------------------------------- small helpers
static QVector<double> nums(const QString& t) {
  QVector<double> v;
  static const QRegularExpression re("[-+]?\\d*\\.?\\d+");
  auto it = re.globalMatch(t);
  while (it.hasNext()) v.push_back(it.next().captured(0).toDouble());
  return v;
}

static SkShape rectS(double x, double y, double w, double h, double r = 0) {
  SkShape s;
  s.t = "rect";
  s.v[0] = x;
  s.v[1] = y;
  s.v[2] = w;
  s.v[3] = h;
  s.v[4] = r;
  return s;
}
static SkShape circleS(double cx, double cy, double r) {
  SkShape s;
  s.t = "circle";
  s.v[0] = cx;
  s.v[1] = cy;
  s.v[2] = r;
  return s;
}
static SkShape polyS(const QVector<QPointF>& p) {
  SkShape s;
  s.t = "path";
  for (int i = 0; i < p.size(); ++i) {
    Seg g;
    g.t = 'L';
    g.a[0] = p[i].x();
    g.a[1] = p[i].y();
    g.a[2] = p[(i + 1) % p.size()].x();
    g.a[3] = p[(i + 1) % p.size()].y();
    s.segs.push_back(g);
  }
  return s;
}

static QVector<QPointF> skPoints(const SkShape& s);
QVector<QPointF> loopPoints(const SkShape& s) { return skPoints(s); }
static QVector<QPointF> skPoints(const SkShape& s) {
  if (s.t == "rect") {
    double x = s.v[0], y = s.v[1], w = s.v[2], h = s.v[3];
    return {{x, y}, {x + w, y}, {x + w, y + h}, {x, y + h}};
  }
  if (s.t == "circle") {
    QVector<QPointF> p;
    for (int k = 0; k < 24; ++k) p.push_back({s.v[0] + s.v[2] * std::cos(k * M_PI / 12), s.v[1] + s.v[2] * std::sin(k * M_PI / 12)});
    return p;
  }
  if (s.t == "poly") {
    QVector<QPointF> p;
    int n = std::max(3, int(s.v[3]));
    for (int i = 0; i < n; ++i) {
      double a = s.v[4] + 2 * M_PI * i / n;
      p.push_back({s.v[0] + s.v[2] * std::cos(a), s.v[1] + s.v[2] * std::sin(a)});
    }
    return p;
  }
  return Plan::loopPoints(s.segs);
}

static bool inside(const QVector<QPointF>& p, const QPointF& q) {
  bool in = false;
  for (int i = 0, j = p.size() - 1; i < p.size(); j = i++)
    if (((p[i].y() > q.y()) != (p[j].y() > q.y())) && (q.x() < (p[j].x() - p[i].x()) * (q.y() - p[i].y()) / (p[j].y() - p[i].y()) + p[i].x()))
      in = !in;
  return in;
}

static SkShape moved(SkShape s, double dx, double dy) {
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

// a section turned by quarter turns (counter-clockwise) and/or flipped left-right (x -> -x, done first)
static SkShape turnFlip(SkShape s, int quarter, bool flip) {
  quarter = ((quarter % 4) + 4) % 4;
  auto T = [&](double x, double y) {
    if (flip) x = -x;
    for (int k = 0; k < quarter; ++k) {
      double nx = -y, ny = x;
      x = nx, y = ny;
    }
    return QPointF(x, y);
  };
  auto angle = [&](double a) {
    if (flip) a = M_PI - a;
    return a + quarter * M_PI / 2;
  };
  if (s.t == "rect") {
    QPointF a = T(s.v[0], s.v[1]), b = T(s.v[0] + s.v[2], s.v[1] + s.v[3]);
    s.v[0] = std::min(a.x(), b.x()), s.v[1] = std::min(a.y(), b.y());
    s.v[2] = std::abs(a.x() - b.x()), s.v[3] = std::abs(a.y() - b.y());
  } else if (s.t == "circle" || s.t == "poly") {
    QPointF c = T(s.v[0], s.v[1]);
    s.v[0] = c.x(), s.v[1] = c.y();
    if (s.t == "poly") s.v[4] = angle(s.v[4]);
  } else {
    for (Seg& g : s.segs) {
      if (g.t == 'L') {
        QPointF a = T(g.a[0], g.a[1]), b = T(g.a[2], g.a[3]);
        g.a[0] = a.x(), g.a[1] = a.y(), g.a[2] = b.x(), g.a[3] = b.y();
      } else {
        QPointF c = T(g.a[0], g.a[1]);
        double a0 = angle(g.a[3]), a1 = angle(g.a[4]);
        g.a[0] = c.x(), g.a[1] = c.y();
        if (flip) std::swap(a0, a1);  // the arc keeps running counter-clockwise
        g.a[3] = a0, g.a[4] = a1;
      }
    }
  }
  return s;
}

// moved, turned or mirrored: a mirror cannot be a shape location, so the shape is rebuilt for it
static TopoDS_Shape placedBy(const TopoDS_Shape& s, const gp_Trsf& t) {
  if (s.IsNull()) return s;
  if (t.IsNegative() || std::abs(std::abs(t.ScaleFactor()) - 1) > 1e-9) {
    BRepBuilderAPI_Transform tr(s, t, Standard_True);
    return tr.IsDone() ? tr.Shape() : s;
  }
  return s.Moved(TopLoc_Location(t));
}

static TopoDS_Face polyFace(const Plane3& pl, const QVector<QPointF>& p) {
  BRepBuilderAPI_MakePolygon mp;
  for (const QPointF& q : p) mp.Add(pl.at(q.x(), q.y()));
  mp.Close();
  if (!mp.IsDone()) return TopoDS_Face();
  return Model::planeFace(pl, mp.Wire());
}

// a block spanned by three directions from a corner
static TopoDS_Shape block(const gp_Pnt& c, const gp_Dir& u, const gp_Dir& v, const gp_Dir& w, double du, double dv, double dw) {
  if (du <= 1e-6 || dv <= 1e-6 || dw <= 1e-6) return TopoDS_Shape();
  BRepBuilderAPI_MakePolygon mp(c, c.Translated(gp_Vec(u) * du), c.Translated(gp_Vec(u) * du + gp_Vec(v) * dv), c.Translated(gp_Vec(v) * dv), Standard_True);
  BRepBuilderAPI_MakeFace mf(mp.Wire(), Standard_True);
  if (!mf.IsDone()) return TopoDS_Shape();
  return BRepPrimAPI_MakePrism(mf.Face(), gp_Vec(w) * dw).Shape();
}

static gp_Dir perp(const gp_Dir& n) {
  gp_Vec a = std::abs(n.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0);
  return gp_Dir(gp_Vec(n).Crossed(a));
}

// remove the part of s on the side (X - p) . n > 0
static TopoDS_Shape halfCut(const TopoDS_Shape& s, const gp_Pnt& p, const gp_Dir& n, double big) {
  gp_Dir xx = perp(n);
  gp_Dir yy = n.Crossed(xx);
  gp_Pnt c = p.Translated(gp_Vec(xx) * -big + gp_Vec(yy) * -big);
  TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Ax2(c, n, xx), 2 * big, 2 * big, big).Shape();
  BRepAlgoAPI_Cut op(s, box);
  return op.HasErrors() ? s : op.Shape();
}

static TopoDS_Shape fuseAll(const QVector<TopoDS_Shape>& v) {
  TopoDS_Shape out;
  for (const TopoDS_Shape& s : v) {
    if (s.IsNull()) continue;
    if (out.IsNull()) {
      out = s;
      continue;
    }
    BRepAlgoAPI_Fuse op(out, s);
    if (!op.HasErrors()) out = op.Shape();
  }
  return out.IsNull() ? out : Model::unified(out);
}

static TopoDS_Shape compound(const QVector<TopoDS_Shape>& v) {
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

static double faceArea(const TopoDS_Shape& f) {
  GProp_GProps g;
  BRepGProp::SurfaceProperties(f, g);
  return std::abs(g.Mass());
}

// ---------------------------------------------------------------- sections
QVector<Preset> presets(const QString& group) {
  if (group == "steel")
    return {{"H 100x100x6x8", "H 100×100 (เหล็กเอช)"},     {"H 150x150x7x10", "H 150×150"},       {"H 200x200x8x12", "H 200×200"},
            {"H 250x250x9x14", "H 250×250"},               {"H 300x300x10x15", "H 300×300"},      {"H 150x75x5x7", "I 150×75 (ไวด์แฟลงก์)"},
            {"H 200x100x5.5x8", "I 200×100"},               {"H 250x125x6x9", "I 250×125"},         {"H 300x150x6.5x9", "I 300×150"},
            {"H 350x175x7x11", "I 350×175"},                {"H 400x200x8x13", "I 400×200"},        {"BOX 50x50x2.3", "กล่อง 50×50×2.3"},
            {"BOX 75x75x3.2", "กล่อง 75×75×3.2"},           {"BOX 100x100x3.2", "กล่อง 100×100×3.2"}, {"BOX 100x100x4.5", "กล่อง 100×100×4.5"},
            {"BOX 150x150x4.5", "กล่อง 150×150×4.5"},       {"BOX 200x200x6", "กล่อง 200×200×6"},   {"BOX 50x100x2.3", "กล่อง 50×100×2.3"},
            {"BOX 50x100x3.2", "กล่อง 50×100×3.2"},         {"BOX 100x150x4.5", "กล่อง 100×150×4.5"}, {"C 100x50x20x2.3", "ตัวซี 100×50×20×2.3"},
            {"C 150x50x20x3.2", "ตัวซี 150×50×20×3.2"},     {"U 100x50x5x7.5", "รางน้ำ 100×50"},   {"U 150x75x6.5x10", "รางน้ำ 150×75"},
            {"L 50x50x5", "เหล็กฉาก 50×50×5"},              {"L 65x65x6", "เหล็กฉาก 65×65×6"},     {"L 100x100x10", "เหล็กฉาก 100×100×10"},
            {"PIPE 60.5x3.2", "ท่อกลม 2\" (60.5×3.2)"},     {"PIPE 114.3x4.5", "ท่อกลม 4\" (114.3×4.5)"}, {"FLAT 50x6", "แบน 50×6"},
            {"T 100x100x6x8", "ตัวที 100×100"}};
  if (group == "concrete")
    return {{"RECT 200x200", "200×200"}, {"RECT 200x400", "200×400"}, {"RECT 200x500", "200×500"}, {"RECT 250x500", "250×500"},
            {"RECT 300x300", "300×300"}, {"RECT 300x600", "300×600"}, {"RECT 400x400", "400×400"}, {"ROUND 300", "กลม Ø300"}};
  // aluminium profiles: the profile library (with series for sliding, casement and door frames)
  QVector<Preset> out;
  for (const Alu::LibItem& it : Alu::library()) {
    if (group == "mullion" && !(it.spec.startsWith("MUL") || it.spec.startsWith("ALU 50.8x101.6") || it.spec.startsWith("ALU 44.5x101.6") ||
                                it.spec.startsWith("ALU 50.8x152.4")))
      continue;
    if (group == "transom" && !(it.spec.startsWith("TR") || it.spec.startsWith("ALU 50.8x101.6") || it.spec.startsWith("ALU 44.5x101.6")))
      continue;
    out.push_back({it.spec, it.label});
  }
  return out;
}

bool section(const QString& nameIn, const Model& m, const Feature* f, QVector<SkShape>& loops, QRectF& box, QString* err) {
  loops.clear();
  QString name = nameIn.trimmed();
  QString up = name.toUpper();
  QVector<double> v = nums(name);
  auto need = [&](int n) {
    if (v.size() >= n) return true;
    if (err) *err = QString("ขนาดหน้าตัดไม่ครบ ต้องมี %1 ค่า เช่น %2").arg(n).arg(n == 4 ? "H 200x100x5.5x8" : n == 3 ? "BOX 100x100x3.2" : "RECT 200x400");
    return false;
  };
  // window / door series (x = across, y = up as drawn in a section): sliding frame and sash, casement frame and sash,
  // door frame and stile
  auto series = [&](const QString& k) -> bool {
    if (!up.startsWith(k + " ")) return false;
    return true;
  };
  if (series("SLF") || series("SLS") || series("CSF") || series("CSS") || series("DRF") || series("DRS")) {
    if (!need(3)) return false;
    const double X = v[0], Y = v[1], t = v[2];
    if (2 * t >= std::min(X, Y) || X < 10 || Y < 10) {
      if (err) *err = "ขนาดหน้าตัดไม่ถูกต้อง";
      return false;
    }
    const QString k = up.left(3);
    if (k == "SLF") {
      // track frame: hollow base with two sliding rails and side lips
      const double y1 = -Y / 2 + 0.5 * Y, r = std::max(t, 1.2) * 1.6, top = Y / 2 - 2;
      loops = {polyS({{-X / 2, -Y / 2}, {X / 2, -Y / 2}, {X / 2, Y / 2}, {X / 2 - t, Y / 2}, {X / 2 - t, y1}, {X / 6 + r / 2, y1},
                      {X / 6 + r / 2, top}, {X / 6 - r / 2, top}, {X / 6 - r / 2, y1}, {-X / 6 + r / 2, y1}, {-X / 6 + r / 2, top},
                      {-X / 6 - r / 2, top}, {-X / 6 - r / 2, y1}, {-X / 2 + t, y1}, {-X / 2 + t, Y / 2}, {-X / 2, Y / 2}}),
               rectS(-X / 2 + t, -Y / 2 + t, X - 2 * t, y1 - t - (-Y / 2 + t))};
    } else if (k == "SLS" || k == "DRS") {
      // sash / stile: hollow box with a glazing groove on top
      const double gw = std::min(X * 0.4, 14.0), gd = std::min(Y * 0.3, 16.0);
      loops = {polyS({{-X / 2, -Y / 2}, {X / 2, -Y / 2}, {X / 2, Y / 2}, {gw / 2, Y / 2}, {gw / 2, Y / 2 - gd}, {-gw / 2, Y / 2 - gd},
                      {-gw / 2, Y / 2}, {-X / 2, Y / 2}}),
               rectS(-X / 2 + t, -Y / 2 + t, X - 2 * t, Y - gd - 2 * t)};
    } else if (k == "CSF" || k == "DRF") {
      // frame with a stop lip on the outer side for the sash / leaf to close against
      const double L = std::min(12.0, Y * 0.3), lx = -X / 2 + X * 0.3;
      loops = {polyS({{-X / 2, -Y / 2}, {X / 2, -Y / 2}, {X / 2, Y / 2 - L}, {lx, Y / 2 - L}, {lx, Y / 2}, {-X / 2, Y / 2}}),
               rectS(-X / 2 + t, -Y / 2 + t, X - 2 * t, Y - L - 2 * t)};
    } else {  // CSS
      // casement / awning sash: lap below on the outer side, glazing groove on top
      const double L = std::min(10.0, Y * 0.25), lx = -X / 2 + X * 0.3, gw = std::min(X * 0.4, 14.0), gd = std::min(Y * 0.3, 14.0);
      loops = {polyS({{-X / 2, -Y / 2}, {lx, -Y / 2}, {lx, -Y / 2 + L}, {X / 2, -Y / 2 + L}, {X / 2, Y / 2}, {gw / 2, Y / 2},
                      {gw / 2, Y / 2 - gd}, {-gw / 2, Y / 2 - gd}, {-gw / 2, Y / 2}, {-X / 2, Y / 2}}),
               rectS(-X / 2 + t, -Y / 2 + L + t, X - 2 * t, Y - L - gd - 2 * t)};
    }
  } else if (up.startsWith("USER:")) {
    const ProfileDef* p = m.profile(name.mid(5));
    if (!p) {
      if (err) *err = "ไม่พบหน้าตัด \"" + name.mid(5) + "\"";
      return false;
    }
    loops = p->loops;
  } else if (up == "LOOP") {
    if (!f || f->shapes.isEmpty()) {
      if (err) *err = "ไม่มีรูปหน้าตัด";
      return false;
    }
    loops = f->shapes;
  } else if (up.startsWith("H") || up.startsWith("I ")) {
    if (!need(4)) return false;
    double h = v[0], b = v[1], tw = v[2], tf = v[3], B = b / 2, Hh = h / 2;
    loops = {polyS({{-B, -Hh}, {B, -Hh}, {B, -Hh + tf}, {tw / 2, -Hh + tf}, {tw / 2, Hh - tf}, {B, Hh - tf}, {B, Hh}, {-B, Hh},
                    {-B, Hh - tf}, {-tw / 2, Hh - tf}, {-tw / 2, -Hh + tf}, {-B, -Hh + tf}})};
  } else if (up.startsWith("BOX") || up.startsWith("RHS") || up.startsWith("SHS") || up.startsWith("ALU") || up.startsWith("TR")) {
    if (!need(3)) return false;
    double a = v[0], b = v[1], t = v[2];
    bool steel = up.startsWith("BOX") || up.startsWith("RHS") || up.startsWith("SHS");
    double ro = steel ? 1.5 * t : 0.6, ri = steel ? 0.5 * t : 0.3;
    if (2 * t >= std::min(a, b)) {
      if (err) *err = "ผนังหนาเกินขนาดหน้าตัด";
      return false;
    }
    loops = {rectS(-a / 2, -b / 2, a, b, ro), rectS(-a / 2 + t, -b / 2 + t, a - 2 * t, b - 2 * t, ri)};
  } else if (up.startsWith("MUL")) {
    if (!need(3)) return false;
    double a = v[0], b = v[1], t = v[2];
    // two chambers and a screw port at the front, like curtain wall mullions
    double yw = -b / 2 + b * 0.38;
    loops = {rectS(-a / 2, -b / 2, a, b, 0.6), rectS(-a / 2 + t, -b / 2 + t, a - 2 * t, yw - t / 2 - (-b / 2 + t), 0.3),
             rectS(-a / 2 + t, yw + t / 2, a - 2 * t, b / 2 - t - (yw + t / 2), 0.3)};
  } else if (up.startsWith("U")) {
    if (!need(4)) return false;
    double h = v[0], b = v[1], tw = v[2], tf = v[3];
    loops = {polyS({{-b / 2, -h / 2}, {b / 2, -h / 2}, {b / 2, -h / 2 + tf}, {-b / 2 + tw, -h / 2 + tf}, {-b / 2 + tw, h / 2 - tf},
                    {b / 2, h / 2 - tf}, {b / 2, h / 2}, {-b / 2, h / 2}})};
  } else if (up.startsWith("C")) {
    if (!need(4)) return false;
    double h = v[0], b = v[1], c = v[2], t = v[3];
    loops = {polyS({{-b / 2, -h / 2}, {b / 2, -h / 2}, {b / 2, -h / 2 + c}, {b / 2 - t, -h / 2 + c}, {b / 2 - t, -h / 2 + t}, {-b / 2 + t, -h / 2 + t},
                    {-b / 2 + t, h / 2 - t}, {b / 2 - t, h / 2 - t}, {b / 2 - t, h / 2 - c}, {b / 2, h / 2 - c}, {b / 2, h / 2}, {-b / 2, h / 2}})};
  } else if (up.startsWith("L")) {
    if (!need(3)) return false;
    double a = v[0], b = v[1], t = v[2];
    loops = {polyS({{-a / 2, -b / 2}, {a / 2, -b / 2}, {a / 2, -b / 2 + t}, {-a / 2 + t, -b / 2 + t}, {-a / 2 + t, b / 2}, {-a / 2, b / 2}})};
  } else if (up.startsWith("T")) {
    if (!need(4)) return false;
    double h = v[0], b = v[1], tw = v[2], tf = v[3];
    loops = {polyS({{-tw / 2, -h / 2}, {tw / 2, -h / 2}, {tw / 2, h / 2 - tf}, {b / 2, h / 2 - tf}, {b / 2, h / 2}, {-b / 2, h / 2},
                    {-b / 2, h / 2 - tf}, {-tw / 2, h / 2 - tf}})};
  } else if (up.startsWith("PIPE")) {
    if (!need(2)) return false;
    loops = {circleS(0, 0, v[0] / 2), circleS(0, 0, v[0] / 2 - v[1])};
  } else if (up.startsWith("ROUND")) {
    if (!need(1)) return false;
    loops = {circleS(0, 0, v[0] / 2)};
  } else if (up.startsWith("RECT") || up.startsWith("FLAT")) {
    if (!need(2)) return false;
    loops = {rectS(-v[0] / 2, -v[1] / 2, v[0], v[1])};
  } else {
    if (err) *err = "ไม่รู้จักหน้าตัด \"" + name + "\" ใช้แบบ H, BOX, C, U, L, T, PIPE, RECT, ROUND, FLAT, ALU, MUL, TR, SLF, SLS, CSF, CSS, DRF, DRS";
    return false;
  }
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  for (const SkShape& s : loops)
    for (const QPointF& p : skPoints(s)) {
      x0 = std::min(x0, p.x());
      y0 = std::min(y0, p.y());
      x1 = std::max(x1, p.x());
      y1 = std::max(y1, p.y());
    }
  if (x1 <= x0 || y1 <= y0) {
    if (err) *err = "หน้าตัดว่าง";
    return false;
  }
  // user outlines: centre them on their bounding box
  if (up.startsWith("USER:") || up == "LOOP") {
    double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    if (up != "LOOP")
      for (SkShape& s : loops) s = moved(s, -cx, -cy);
    if (up != "LOOP") {
      x0 -= cx;
      x1 -= cx;
      y0 -= cy;
      y1 -= cy;
    }
  }
  box = QRectF(QPointF(x0, y0), QPointF(x1, y1));
  return true;
}

TopoDS_Shape sectionFace(const QVector<SkShape>& loops, const Plane3& pl) {
  int n = loops.size();
  QVector<QVector<QPointF>> pts(n);
  for (int i = 0; i < n; ++i) pts[i] = skPoints(loops[i]);
  QVector<int> depth(n, 0);
  QVector<double> area(n, 0);
  for (int i = 0; i < n; ++i) {
    const QVector<QPointF>& p = pts[i];
    double a = 0;
    for (int k = 0; k < p.size(); ++k) a += p[k].x() * p[(k + 1) % p.size()].y() - p[(k + 1) % p.size()].x() * p[k].y();
    area[i] = std::abs(a) / 2;
    if (p.isEmpty()) continue;
    for (int j = 0; j < n; ++j)
      if (j != i && !pts[j].isEmpty() && area[i] >= 0 && inside(pts[j], p[0])) ++depth[i];
  }
  QVector<TopoDS_Shape> faces;
  for (int i = 0; i < n; ++i) {
    if (depth[i] % 2 != 0) continue;
    TopoDS_Wire ow = Model::skWire(pl, loops[i]);
    if (ow.IsNull()) continue;
    BRepBuilderAPI_MakeFace mf(gp_Pln(pl.ax3()), ow, Standard_True);
    if (!mf.IsDone()) continue;
    for (int j = 0; j < n; ++j) {
      if (depth[j] != depth[i] + 1 || pts[j].isEmpty() || !inside(pts[i], pts[j][0])) continue;
      TopoDS_Wire iw = Model::skWire(pl, loops[j]);
      if (!iw.IsNull()) mf.Add(iw);
    }
    ShapeFix_Face fix(mf.Face());
    fix.FixOrientation();
    fix.Perform();
    faces.push_back(fix.Face());
  }
  if (faces.size() == 1) return faces[0];
  return compound(faces);
}

// ---------------------------------------------------------------- members
static void memberFrame(const gp_Dir& d, double roll, gp_Dir& xs) {
  if (std::abs(d.Z()) < 0.999) {
    xs = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(d)));  // horizontal; the section's y then points up
  } else {
    xs = gp_Dir(1, 0, 0);
  }
  if (std::abs(roll) > 1e-12) xs.Rotate(gp_Ax1(gp_Pnt(0, 0, 0), d), roll);
}

static Parts member(const Feature& f, const Model& m) {
  Parts out;
  QVector<gp_Pnt> path = f.p3;
  if (path.size() < 2) {
    out.err = "ท่อนต้องมีอย่างน้อย 2 จุด";
    return out;
  }
  QVector<SkShape> loops;
  QRectF box;
  if (!section(f.s("sec"), m, &f, loops, box, &out.err)) return out;
  int anchor = int(f.p("anchor", 0));
  double sx = -box.center().x() + f.p("ox"), sy = -box.center().y() + f.p("oy");
  if (anchor == 1) sy = -box.bottom() + f.p("oy");       // top of the section on the line (beams)
  else if (anchor == 2) sy = -box.top() + f.p("oy");     // bottom on the line
  QVector<SkShape> sec;
  for (const SkShape& s : loops) sec.push_back(moved(s, sx, sy));
  QVector<SkShape> env{rectS(box.left() + sx, box.top() + sy, box.width(), box.height())};
  double roll = f.p("roll") * M_PI / 180;
  double ext = 3 * std::hypot(box.width(), box.height()) + 10;
  double big = 20 * ext + 10000;
  bool closed = f.p("closed") > 0.5 && path.size() >= 3;
  int N = path.size(), segs = closed ? N : N - 1;
  QVector<gp_Dir> dirs;
  for (int i = 0; i < segs; ++i) {
    gp_Vec v(path[i], path[(i + 1) % N]);
    dirs.push_back(v.Magnitude() > 1e-9 ? gp_Dir(v) : gp_Dir(1, 0, 0));
  }
  QVector<TopoDS_Shape> parts, envs;
  for (int i = 0; i < segs; ++i) {
    gp_Pnt A = path[i], B = path[(i + 1) % N];
    double L = A.Distance(B);
    if (L < 1e-6) continue;
    gp_Dir d = dirs[i];
    bool hasPrev = closed || i > 0, hasNext = closed || i < segs - 1;
    gp_Dir dp = dirs[(i - 1 + segs) % segs], dn = dirs[(i + 1) % segs];
    double e0 = hasPrev ? ext : 0, e1 = hasNext ? ext : 0;
    gp_Dir xs;
    memberFrame(d, roll, xs);
    Plane3 pl;
    pl.o = A.Translated(gp_Vec(d) * -e0);
    pl.n = d;
    pl.x = xs;
    for (int pass = 0; pass < 2; ++pass) {
      TopoDS_Shape face = sectionFace(pass == 0 ? sec : env, pl);
      if (face.IsNull()) {
        out.err = "สร้างหน้าตัดไม่สำเร็จ";
        return out;
      }
      TopoDS_Shape s = BRepPrimAPI_MakePrism(face, gp_Vec(d) * (L + e0 + e1)).Shape();
      // mitre cuts where the path turns
      if (hasPrev) {
        gp_Vec bis = gp_Vec(dp) + gp_Vec(d);
        if (bis.Magnitude() > 1e-6) s = halfCut(s, A, gp_Dir(-bis), big);
      }
      if (hasNext) {
        gp_Vec bis = gp_Vec(d) + gp_Vec(dn);
        if (bis.Magnitude() > 1e-6) s = halfCut(s, B, gp_Dir(bis), big);
      }
      (pass == 0 ? parts : envs).push_back(s);
    }
  }
  out.a = parts.size() == 1 ? parts[0] : fuseAll(parts);
  out.env = envs.size() == 1 ? envs[0] : compound(envs);
  if (out.a.IsNull()) out.err = "สร้างท่อนไม่สำเร็จ";
  return out;
}

// ---------------------------------------------------------------- plate + bolts
static TopoDS_Shape hexPrism(const gp_Pnt& c, const gp_Dir& n, const gp_Dir& x, double acrossFlats, double h) {
  Plane3 pl;
  pl.o = c;
  pl.n = n;
  pl.x = x;
  double R = acrossFlats / std::sqrt(3.0);
  QVector<QPointF> p;
  for (int k = 0; k < 6; ++k) p.push_back({R * std::cos(k * M_PI / 3), R * std::sin(k * M_PI / 3)});
  TopoDS_Face f = polyFace(pl, p);
  if (f.IsNull()) return TopoDS_Shape();
  return BRepPrimAPI_MakePrism(f, gp_Vec(n) * h).Shape();
}

static Parts plate(const Feature& f) {
  Parts out;
  double w = f.p("w", 300), h = f.p("h", 300), t = f.p("t", 12), e = f.p("e", 50), bd = f.p("bd", 16), bl = f.p("bl", 300);
  int nx = std::max(0, int(f.p("nx", 2))), ny = std::max(0, int(f.p("ny", 2)));
  double rot = f.p("rot") * M_PI / 180;
  gp_Dir n = f.pl.n, x = f.pl.x;
  if (std::abs(rot) > 1e-12) x.Rotate(gp_Ax1(f.pl.o, n), rot);
  gp_Dir y = n.Crossed(x);
  gp_Pnt c0 = f.pl.o.Translated(gp_Vec(x) * (-w / 2) + gp_Vec(y) * (-h / 2));
  TopoDS_Shape pl = block(c0, x, y, n, w, h, t);
  if (pl.IsNull()) {
    out.err = "ขนาดแผ่นเหล็กไม่ถูกต้อง";
    return out;
  }
  QVector<gp_Pnt> holes;
  for (int i = 0; i < nx; ++i)
    for (int j = 0; j < ny; ++j) {
      double px = nx == 1 ? 0 : -w / 2 + e + i * (w - 2 * e) / (nx - 1);
      double py = ny == 1 ? 0 : -h / 2 + e + j * (h - 2 * e) / (ny - 1);
      holes.push_back(f.pl.o.Translated(gp_Vec(x) * px + gp_Vec(y) * py));
    }
  QVector<TopoDS_Shape> bolts;
  double hole = bd + 2;
  for (const gp_Pnt& c : holes) {
    TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(c.Translated(gp_Vec(n) * -1), n), hole / 2, t + 2).Shape();
    BRepAlgoAPI_Cut op(pl, cyl);
    if (!op.HasErrors()) pl = op.Shape();
    if (f.p("bolts", 1) < 0.5) continue;
    double wt = std::max(3.0, 0.2 * bd), nh = 0.8 * bd, proj = 0.5 * bd;
    TopoDS_Shape rod = BRepPrimAPI_MakeCylinder(gp_Ax2(c.Translated(gp_Vec(n) * -bl), n), bd / 2, bl + t + wt + nh + proj).Shape();
    TopoDS_Shape washer = BRepPrimAPI_MakeCylinder(gp_Ax2(c.Translated(gp_Vec(n) * t), n), bd * 1.1, wt).Shape();
    TopoDS_Shape nut = hexPrism(c.Translated(gp_Vec(n) * (t + wt)), n, x, 1.5 * bd, nh);
    bolts << rod << washer << nut;
  }
  out.a = Model::unified(pl);
  out.b = compound(bolts);
  return out;
}

// ---------------------------------------------------------------- slab
static TopoDS_Face outlineFace(const Feature& f, const Plane3& pl) {
  if (!f.shapes.isEmpty()) {
    TopoDS_Wire w = Model::skWire(pl, f.shapes[0]);
    if (!w.IsNull()) return Model::planeFace(pl, w);
  }
  if (f.pts.size() >= 3) return polyFace(pl, f.pts);
  return TopoDS_Face();
}

static TopoDS_Shape offsetFace(const TopoDS_Face& face, double d, const Plane3& pl) {
  // d > 0 grows the outline, d < 0 shrinks it
  double a0 = faceArea(face);
  for (double s : {d, -d}) {
    try {
      BRepOffsetAPI_MakeOffset mk(face, GeomAbs_Intersection);
      mk.Perform(s);
      if (!mk.IsDone()) continue;
      TopoDS_Shape w = mk.Shape();
      TopExp_Explorer ex(w, TopAbs_WIRE);
      if (!ex.More()) continue;
      TopoDS_Face f2 = Model::planeFace(pl, TopoDS::Wire(ex.Current()));
      if (f2.IsNull()) continue;
      double a = faceArea(f2);
      if ((d > 0 && a > a0) || (d < 0 && a < a0)) return f2;
    } catch (...) {
    }
  }
  return TopoDS_Shape();
}

static Parts slab(const Feature& f) {
  Parts out;
  double th = std::max(1.0, f.th);
  Plane3 low = f.pl;
  low.o = f.pl.o.Translated(gp_Vec(f.pl.n) * -th);
  TopoDS_Face face = outlineFace(f, low);
  if (face.IsNull()) {
    out.err = "ขอบเขตพื้นไม่ถูกต้อง ต้องเป็นรูปปิด";
    return out;
  }
  TopoDS_Shape s = BRepPrimAPI_MakePrism(face, gp_Vec(f.pl.n) * th).Shape();
  double bw = f.p("bw"), bd = f.p("bd");
  if (bw > 0 && bd > th) {
    Plane3 bot = f.pl;
    bot.o = f.pl.o.Translated(gp_Vec(f.pl.n) * -bd);
    TopoDS_Face fb = outlineFace(f, bot);
    TopoDS_Shape inner = offsetFace(fb, -bw, bot);
    if (!fb.IsNull() && !inner.IsNull()) {
      BRepAlgoAPI_Cut ring(fb, inner);
      if (!ring.HasErrors()) {
        TopoDS_Shape beam = BRepPrimAPI_MakePrism(ring.Shape(), gp_Vec(f.pl.n) * (bd - th)).Shape();
        s = fuseAll({s, beam});
      }
    } else {
      out.err = "ทำคานขอบไม่ได้ ลองลดความกว้างคาน";
    }
  }
  out.a = s;
  return out;
}

// ---------------------------------------------------------------- curtain wall
static Parts curtain(const Feature& f, const Model& m) {
  Parts out;
  if (f.pts.size() < 2) {
    out.err = "ผนังกระจกต้องมีอย่างน้อย 2 จุด";
    return out;
  }
  const bool unit = f.p("sys") > 0.5;
  const double H = std::max(300.0, f.h), sp = std::max(200.0, f.p("sp", 1500)), fh = std::max(500.0, f.p("fh", 3500));
  const double gt = std::max(1.0, f.p("gt", 10)), side = f.p("side", 1) >= 0 ? 1 : -1;
  const double gs = f.p("gs", unit ? 250 : 200), ug = std::max(2.0, f.p("ug", 12));
  const bool brackets = f.p("br", 1) > 0.5, glass = f.p("glass", 1) > 0.5;
  QVector<SkShape> lm, lt;
  QRectF bm, bt;
  QString e1, e2;
  if (!section(f.s("m", unit ? "MUL 75x200x3" : "MUL 65x150x2.5"), m, &f, lm, bm, &e1)) {
    out.err = "เสา: " + e1;
    return out;
  }
  if (!section(f.s("t", "TR 65x100x2.2"), m, &f, lt, bt, &e2)) {
    out.err = "ทรานซัม: " + e2;
    return out;
  }
  // sections turned / flipped as set by the user (e.g. a profile drawn on its side, or for the other hand)
  auto turnAll = [&](QVector<SkShape>& loops, QRectF& box, double deg, bool flip) {
    int q = int(std::lround(deg / 90.0));
    if ((q % 4 == 0) && !flip) return;
    QRectF nb;
    for (SkShape& sh : loops) {
      sh = turnFlip(sh, q, flip);
      for (const QPointF& p : skPoints(sh)) nb = nb.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : nb.united(QRectF(p, QSizeF(1e-9, 1e-9)));
    }
    box = nb;
  };
  turnAll(lm, bm, f.p("mrot"), f.p("mflip") > 0.5);
  turnAll(lt, bt, f.p("trot"), f.p("tflip") > 0.5);
  const double wM = bm.width(), dM = bm.height(), wT = bt.width();
  QVector<SkShape> secM, secT;
  for (const SkShape& s : lm) secM.push_back(moved(s, -bm.center().x(), -bm.top()));  // front face on the line
  for (const SkShape& s : lt) secT.push_back(moved(s, -bt.center().x(), -bt.top()));
  QVector<double> trs;
  for (double z : nums(f.s("tr", "1200")))
    if (z > wT && z < H - wT) trs.push_back(z);
  std::sort(trs.begin(), trs.end());
  QVector<double> levels;
  for (double z = 0; z < H - 1; z += fh) levels.push_back(z);
  const gp_Dir Z = f.pl.n;
  auto P3 = [&](QPointF q, double z) { return f.pl.at(q.x(), q.y()).Translated(gp_Vec(Z) * z); };

  QVector<TopoDS_Shape> frame, panes, brk;
  // a hollow box tube between two heights, at a point along the facade
  auto tube = [&](const gp_Pnt& base, const gp_Dir& dd, const gp_Dir& nn, double xc, double w, double d, double z0, double z1, double t) {
    gp_Pnt c = base.Translated(gp_Vec(dd) * (xc - w / 2) + gp_Vec(Z) * z0);
    TopoDS_Shape o = block(c, dd, nn, Z, w, d, z1 - z0);
    TopoDS_Shape i = block(c.Translated(gp_Vec(dd) * t + gp_Vec(nn) * t + gp_Vec(Z) * -1), dd, nn, Z, w - 2 * t, d - 2 * t, z1 - z0 + 2);
    if (o.IsNull()) return o;
    if (i.IsNull()) return o;
    BRepAlgoAPI_Cut op(o, i);
    return op.HasErrors() ? o : op.Shape();
  };
  auto boxAt = [&](const gp_Pnt& base, const gp_Dir& dd, const gp_Dir& nn, double s0, double s1, double y0, double y1, double z0, double z1) {
    return block(base.Translated(gp_Vec(dd) * s0 + gp_Vec(nn) * y0 + gp_Vec(Z) * z0), dd, nn, Z, s1 - s0, y1 - y0, z1 - z0);
  };

  for (int i = 0; i + 1 < f.pts.size(); ++i) {
    QPointF a = f.pts[i], b = f.pts[i + 1];
    gp_Pnt A = P3(a, 0), B = P3(b, 0);
    double L = A.Distance(B);
    if (L < 1) continue;
    gp_Dir dd(gp_Vec(A, B));
    gp_Dir nn(gp_Vec(Z).Crossed(gp_Vec(dd)) * side);  // towards the building
    // bays: a set number or as many as the spacing needs; the last bay may have its own width,
    // the others share the rest equally
    const int want = std::max(0, int(std::lround(f.p("nb", 0))));
    const double last = f.p("last", 0);
    int nb;
    QVector<double> pos;
    if (last > 1 && last < L - 1 && want != 1) {
      nb = want >= 2 ? want : 1 + std::max(1, int(std::ceil((L - last) / sp - 1e-9)));
      const double bay = (L - last) / (nb - 1);
      for (int k = 0; k < nb; ++k) pos.push_back(k * bay);
      pos.push_back(L);
    } else {
      nb = want >= 1 ? want : std::max(1, int(std::ceil(L / sp - 1e-9)));
      const double bay = L / nb;
      for (int k = 0; k <= nb; ++k) pos.push_back(k * bay);
    }
    gp_Dir xM = side > 0 ? dd : gp_Dir(-gp_Vec(dd));
    gp_Dir xT = side > 0 ? gp_Dir(-gp_Vec(Z)) : Z;
    // ---- mullions
    for (int k = 0; k <= nb; ++k) {
      if (k == 0 && i > 0) continue;  // the corner mullion was made with the previous side
      gp_Pnt at = A.Translated(gp_Vec(dd) * pos[k]);
      if (!unit) {
        Plane3 pl;
        pl.o = at;
        pl.n = Z;
        pl.x = xM;
        TopoDS_Shape face = sectionFace(secM, pl);
        if (!face.IsNull()) frame.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(Z) * H).Shape());
      } else {
        // each unit has its own half mullion; the halves meet with a gap
        double hw = (wM - ug) / 2, t = std::max(2.0, std::min(4.0, hw / 8));
        for (int bnd = 0; bnd < levels.size(); ++bnd) {
          double z0 = levels[bnd] + ug / 2, z1 = (bnd + 1 < levels.size() ? levels[bnd + 1] : H) - ug / 2;
          if (k > 0) frame.push_back(tube(at, dd, nn, -(ug / 2 + hw / 2), hw, dM, z0, z1, t));
          if (k < nb || (i + 2 < f.pts.size())) frame.push_back(tube(at, dd, nn, ug / 2 + hw / 2, hw, dM, z0, z1, t));
        }
      }
      // ---- supports at each floor
      if (brackets)
        for (double zl : levels) {
          if (!unit) {
            double ta = 8;
            for (int sd : {-1, 1}) {
              double s0 = sd > 0 ? wM / 2 : -wM / 2 - ta, s1 = s0 + ta;
              double h0 = sd > 0 ? wM / 2 : -wM / 2 - 100, h1 = h0 + 100;
              brk.push_back(boxAt(at, dd, nn, s0, s1, dM * 0.35, gs + 150, zl, zl + 150));  // leg on the mullion side
              brk.push_back(boxAt(at, dd, nn, h0, h1, gs, gs + 150, zl, zl + ta));          // leg on the slab
              // anchor bolt M12 into the slab, with a washer and nut on the leg
              const gp_Pnt ab = at.Translated(gp_Vec(dd) * (h0 + 50) + gp_Vec(nn) * (gs + 100) + gp_Vec(Z) * (zl - 90));
              brk.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(ab, Z), 6, 90 + ta + 14).Shape());
              brk.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(ab.Translated(gp_Vec(Z) * (90 + ta)), Z), 12, 9).Shape());
            }
            gp_Pnt bc = at.Translated(gp_Vec(dd) * (-wM / 2 - 25) + gp_Vec(nn) * ((dM * 0.35 + dM) / 2) + gp_Vec(Z) * (zl + 75));
            brk.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(bc, dd), 6, wM + 50).Shape());
          }
        }
      if (brackets && unit) {
        QVector<double> hang = levels.mid(1);
        hang.push_back(H);
        for (double zl : hang) {
          // anchor on the slab edge (steel)
          brk.push_back(boxAt(at, dd, nn, -75, 75, gs + 10, gs + 160, zl, zl + 10));
          brk.push_back(boxAt(at, dd, nn, -75, 75, gs + 20, gs + 32, zl, zl + 70));
          // two anchor bolts M12 through the plate into the slab
          for (double sx : {-50.0, 50.0}) {
            const gp_Pnt ab = at.Translated(gp_Vec(dd) * sx + gp_Vec(nn) * (gs + 115) + gp_Vec(Z) * (zl - 90));
            brk.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(ab, Z), 6, 90 + 10 + 14).Shape());
            brk.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(ab.Translated(gp_Vec(Z) * 100), Z), 12, 9).Shape());
          }
          // hooks on each half mullion, hooked over the anchor (aluminium, part of the units)
          double hw = (wM - ug) / 2;
          for (int sd : {-1, 1}) {
            if ((sd < 0 && k == 0) || (sd > 0 && k == nb && i + 2 >= f.pts.size())) continue;
            double c = sd * (ug / 2 + hw / 2);
            frame.push_back(boxAt(at, dd, nn, c - 30, c + 30, dM, dM + 10, zl - ug / 2 - 150, zl + 85));
            frame.push_back(boxAt(at, dd, nn, c - 30, c + 30, dM, gs + 50, zl + 73, zl + 85));
            frame.push_back(boxAt(at, dd, nn, c - 30, c + 30, gs + 38, gs + 50, zl + 40, zl + 85));
          }
        }
      }
    }
    // ---- transoms and glass, bay by bay
    for (int k = 0; k < nb; ++k) {
      double s0 = pos[k], s1 = pos[k + 1];
      QVector<QPair<double, double>> bands;  // glass bands between transom centres
      auto transom = [&](double zc) {
        Plane3 pl;
        pl.o = A.Translated(gp_Vec(dd) * (s0 + wM / 2) + gp_Vec(Z) * zc);
        pl.n = dd;
        pl.x = xT;
        TopoDS_Shape face = sectionFace(secT, pl);
        if (!face.IsNull() && s1 - s0 - wM > 1) frame.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(dd) * (s1 - s0 - wM)).Shape());
      };
      QVector<double> zs;
      if (!unit) {
        zs.push_back(wT / 2);
        zs += trs;
        zs.push_back(H - wT / 2);
      } else {
        for (int bnd = 0; bnd < levels.size(); ++bnd) {
          double zb = levels[bnd], zt = bnd + 1 < levels.size() ? levels[bnd + 1] : H;
          QVector<double> u{zb + ug / 2 + wT / 2};
          for (double z : trs)
            if (z > zb + wT && z < zt - wT) u.push_back(z);
          u.push_back(zt - ug / 2 - wT / 2);
          for (double z : u) transom(z);
          for (int j = 0; j + 1 < u.size(); ++j) bands.push_back({u[j], u[j + 1]});
        }
      }
      if (!unit) {
        for (double z : zs) transom(z);
        for (int j = 0; j + 1 < zs.size(); ++j) bands.push_back({zs[j], zs[j + 1]});
      }
      if (glass)
        for (const auto& bd : bands) {
          double g0 = unit ? s0 + ug / 2 + 6 : s0 + 10, g1 = unit ? s1 - ug / 2 - 6 : s1 - 10;
          if (k == 0 && i == 0) g0 = s0 - (unit ? 0 : wM / 2 - 10);
          if (k == nb - 1 && i + 2 == f.pts.size()) g1 = s1 + (unit ? 0 : wM / 2 - 10);
          panes.push_back(boxAt(A, dd, nn, g0, g1, -(15 + gt), -15, bd.first + 10, bd.second - 10));
        }
    }
  }
  out.a = compound(frame);
  out.b = compound(panes);
  out.c = compound(brk);
  if (out.a.IsNull()) out.err = "สร้างผนังกระจกไม่สำเร็จ";
  return out;
}

// ---------------------------------------------------------------- folded panels
QVector<Fold> parseFolds(const QString& spec) {
  QVector<Fold> out;
  for (QString part : spec.split(QRegularExpression("[,;/]+"), Qt::SkipEmptyParts)) {
    part = part.trimmed();
    if (part.isEmpty()) continue;
    QStringList ab = part.split('@');
    bool ok;
    double len = ab[0].trimmed().toDouble(&ok);
    if (!ok || len <= 0) continue;
    double ang = 90;
    if (ab.size() > 1) {
      bool ok2;
      double a = ab[1].trimmed().replace("°", "").toDouble(&ok2);
      if (ok2) ang = a;
    }
    out.push_back({len, std::clamp(ang, -179.0, 179.0)});
  }
  return out;
}

namespace {
struct PanelGeo {
  double W, H, t, r, K, kf;
  QVector<Fold> e[4];       // bottom, right, top, left
  double sb[4] = {0, 0, 0, 0};  // set back of the first bend on each edge
  double flat[4] = {0, 0, 0, 0};  // flat length of each flange
  QVector<double> bendAt[4];      // bend centres, measured from the face edge (flat)
};

PanelGeo panelGeo(const Feature& f) {
  PanelGeo g;
  g.W = std::max(1.0, f.p("w", 600));
  g.H = std::max(1.0, f.p("h", 1200));
  g.t = std::max(0.1, f.p("t", 4));
  g.r = std::max(0.0, f.p("r", f.s("kind") == "sheet" ? f.p("t", 1.5) : 0.5));
  g.K = std::clamp(f.p("k", f.s("kind") == "sheet" ? 0.33 : 0.5), 0.0, 1.0);
  g.kf = std::clamp(f.p("fold", 1), 0.0, 1.0);
  static const char* keys[4] = {"e0", "e1", "e2", "e3"};
  for (int i = 0; i < 4; ++i) {
    g.e[i] = parseFolds(f.s(keys[i], "25"));
    const QVector<Fold>& fl = g.e[i];
    if (fl.isEmpty()) continue;
    double over = f.p("bd", -1);  // user's own deduction per bend (mm)
    QVector<double> sb, ba;
    for (const Fold& k : fl) {
      double th = std::abs(k.ang) * M_PI / 180;
      double s = (g.r + g.t) * std::tan(th / 2);
      double a = th * (g.r + g.K * g.t);
      if (over >= 0) a = 2 * s - over * (th / (M_PI / 2));  // deduction given for 90°, scaled by angle
      sb.push_back(s);
      ba.push_back(std::max(0.0, a));
    }
    g.sb[i] = sb[0];
    double acc = 0;
    for (int j = 0; j < fl.size(); ++j) {
      double straight = fl[j].len - sb[j] - (j + 1 < fl.size() ? sb[j + 1] : 0);
      g.bendAt[i].push_back(acc + ba[j] / 2);
      acc += ba[j] + std::max(0.0, straight);
    }
    g.flat[i] = acc;
  }
  return g;
}
}  // namespace

static void addCuts(Flat& out, const Feature& pf, const Model& m);
Flat flatPattern(const Feature& f, const Model* m) {
  PanelGeo g = panelGeo(f);
  Flat out;
  double x0 = g.sb[3], x1 = g.W - g.sb[1], y0 = g.sb[0], y1 = g.H - g.sb[2];
  double B = g.flat[0], R = g.flat[1], T = g.flat[2], L = g.flat[3];
  QVector<QPointF> p{{x0, y0 - B}, {x1, y0 - B}, {x1, y0}, {x1 + R, y0}, {x1 + R, y1}, {x1, y1},
                     {x1, y1 + T}, {x0, y1 + T}, {x0, y1}, {x0 - L, y1}, {x0 - L, y0}, {x0, y0}};
  for (const QPointF& q : p)
    if (out.outline.isEmpty() || QLineF(out.outline.last(), q).length() > 1e-6) out.outline.push_back(q);
  if (out.outline.size() > 1 && QLineF(out.outline.first(), out.outline.last()).length() < 1e-6) out.outline.pop_back();
  for (double s : g.bendAt[0]) out.bends.push_back(QLineF(x0, y0 - s, x1, y0 - s));
  for (double s : g.bendAt[1]) out.bends.push_back(QLineF(x1 + s, y0, x1 + s, y1));
  for (double s : g.bendAt[2]) out.bends.push_back(QLineF(x0, y1 + s, x1, y1 + s));
  for (double s : g.bendAt[3]) out.bends.push_back(QLineF(x0 - s, y0, x0 - s, y1));
  out.box = QRectF(QPointF(x0 - L, y0 - B), QPointF(x1 + R, y1 + T));
  double th = M_PI / 2;
  out.bendDeduction = 2 * (g.r + g.t) * std::tan(th / 2) - th * (g.r + g.K * g.t);
  if (f.p("bd", -1) >= 0) out.bendDeduction = f.p("bd", -1);
  if (m && f.body) addCuts(out, f, *m);
  return out;
}

// cross-section of one flange, folded by g.kf, in (u: outwards, w: towards the back)
static TopoDS_Shape flange(const PanelGeo& g, const QVector<Fold>& fl, const gp_Pnt& org, const gp_Dir& U, const gp_Dir& Wd,
                           const gp_Dir& E, double span, double over) {
  if (fl.isEmpty() || span <= 1e-6) return TopoDS_Shape();
  // turtle on the front skin; the sheet lies on the N side
  struct P2 {
    double u, w;
  };
  auto rot = [](P2 v, double a) { return P2{v.u * std::cos(a) - v.w * std::sin(a), v.u * std::sin(a) + v.w * std::cos(a)}; };
  P2 P{0, 0}, D{1, 0}, N{0, 1};
  struct Piece {
    bool arc;
    P2 a, m, b;
  };
  QVector<Piece> front, back;
  auto add = [&](P2 a, P2 b) { return P2{a.u + b.u, a.w + b.w}; };
  auto mul = [&](P2 a, double s) { return P2{a.u * s, a.w * s}; };
  for (int j = 0; j < fl.size(); ++j) {
    double th = std::abs(fl[j].ang) * M_PI / 180, sgnA = fl[j].ang >= 0 ? 1 : -1;
    double s = (g.r + g.t) * std::tan(th / 2);
    double ba = th * (g.r + g.K * g.t);
    if (over >= 0) ba = std::max(0.0, 2 * s - over * (th / (M_PI / 2)));
    double al = th * g.kf;  // folded so far
    if (al < 1e-4 || ba < 1e-9) {
      P2 q = add(P, mul(D, ba));
      if (ba > 1e-9) {
        front.push_back({false, P, P, q});
        back.push_back({false, add(P, mul(N, g.t)), P, add(q, mul(N, g.t))});
      }
      P = q;
    } else {
      double rho = ba / al, ri = std::max(0.0, rho - g.K * g.t);
      // turning towards the back (N side): centre on the N side
      double rf = sgnA > 0 ? ri + g.t : ri;  // radius of the front skin
      P2 C = sgnA > 0 ? add(P, mul(N, rf)) : add(P, mul(N, -rf));
      double turn = sgnA * al;
      // rotation that turns D towards N is +a when N is D rotated +90°
      double dir = (D.u * N.w - D.w * N.u) > 0 ? 1 : -1;
      double a = turn * dir;
      P2 vf{P.u - C.u, P.w - C.w};
      P2 pb = add(P, mul(N, g.t));
      P2 vb{pb.u - C.u, pb.w - C.w};
      P2 fm = add(C, rot(vf, a / 2)), fe = add(C, rot(vf, a));
      P2 bm = add(C, rot(vb, a / 2)), be = add(C, rot(vb, a));
      if (ri > 1e-6 || sgnA < 0) back.push_back({true, pb, bm, be});
      else back.push_back({false, pb, pb, be});
      front.push_back({true, P, fm, fe});
      if (sgnA < 0 && ri <= 1e-6) front.last() = {false, P, P, fe};
      P = fe;
      D = rot(D, a);
      N = rot(N, a);
    }
    double straight = fl[j].len - s - (j + 1 < fl.size() ? (g.r + g.t) * std::tan(std::abs(fl[j + 1].ang) * M_PI / 360) : 0);
    straight = std::max(0.0, straight);
    if (straight > 1e-9) {
      P2 q = add(P, mul(D, straight));
      front.push_back({false, P, P, q});
      back.push_back({false, add(P, mul(N, g.t)), P, add(q, mul(N, g.t))});
      P = q;
    }
  }
  auto to3 = [&](P2 p) { return org.Translated(gp_Vec(U) * p.u + gp_Vec(Wd) * p.w); };
  BRepBuilderAPI_MakeWire mw;
  auto edge = [&](const Piece& pc, bool reverse) {
    gp_Pnt a = to3(reverse ? pc.b : pc.a), b = to3(reverse ? pc.a : pc.b);
    if (a.Distance(b) < 1e-7) return;
    if (pc.arc) {
      try {
        GC_MakeArcOfCircle mk(a, to3(pc.m), b);
        if (mk.IsDone()) {
          mw.Add(BRepBuilderAPI_MakeEdge(mk.Value()).Edge());
          return;
        }
      } catch (...) {
      }
    }
    mw.Add(BRepBuilderAPI_MakeEdge(a, b).Edge());
  };
  if (front.isEmpty()) return TopoDS_Shape();
  for (const Piece& pc : front) edge(pc, false);
  Piece cap{false, front.last().b, front.last().b, back.last().b};
  edge(cap, false);
  for (int i = back.size() - 1; i >= 0; --i) edge(back[i], true);
  Piece cap0{false, back.first().a, back.first().a, front.first().a};
  edge(cap0, false);
  if (!mw.IsDone()) return TopoDS_Shape();
  BRepBuilderAPI_MakeFace mf(mw.Wire(), Standard_True);
  if (!mf.IsDone()) return TopoDS_Shape();
  return BRepPrimAPI_MakePrism(mf.Face(), gp_Vec(E) * span).Shape();
}

static Parts panel(const Feature& f) {
  Parts out;
  PanelGeo g = panelGeo(f);
  double x0 = g.sb[3], x1 = g.W - g.sb[1], y0 = g.sb[0], y1 = g.H - g.sb[2];
  if (x1 - x0 < 1 || y1 - y0 < 1) {
    out.err = "ปีกพับยาวเกินขนาดแผ่น";
    return out;
  }
  const Plane3& pl = f.pl;
  gp_Dir n = pl.n, X = pl.x, Y = pl.y();
  gp_Dir back(-gp_Vec(n));
  // the face: front skin on the plane, sheet behind it
  TopoDS_Shape face = block(pl.at(x0, y0), X, Y, back, x1 - x0, y1 - y0, g.t);
  QVector<TopoDS_Shape> parts{face};
  double over = f.p("bd", -1);
  parts << flange(g, g.e[0], pl.at(x0, y0), gp_Dir(-gp_Vec(Y)), back, X, x1 - x0, over)
        << flange(g, g.e[1], pl.at(x1, y0), X, back, Y, y1 - y0, over)
        << flange(g, g.e[2], pl.at(x0, y1), Y, back, X, x1 - x0, over)
        << flange(g, g.e[3], pl.at(x0, y0), gp_Dir(-gp_Vec(X)), back, Y, y1 - y0, over);
  out.a = fuseAll(parts);
  if (out.a.IsNull()) out.err = "สร้างแผ่นพับไม่สำเร็จ";
  return out;
}

bool writeFlatDxf(const QString& path, const QVector<QPair<QString, Flat>>& flats, bool acp, QString* err) {
  QFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    if (err) *err = "เขียนไฟล์ไม่ได้: " + file.errorString();
    return false;
  }
  QTextStream o(&file);
  o.setRealNumberPrecision(6);
  o.setRealNumberNotation(QTextStream::FixedNotation);
  QString bendLayer = acp ? "GROOVE" : "BEND";
  o << "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n";
  o << "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n3\n";
  for (auto [name, col] : QVector<QPair<QString, int>>{{"CUT", 7}, {bendLayer, 1}, {"TEXT", 3}})
    o << "0\nLAYER\n2\n" << name << "\n70\n0\n62\n" << col << "\n6\n" << (name == bendLayer ? "DASHED" : "CONTINUOUS") << "\n";
  o << "0\nENDTAB\n0\nENDSEC\n";
  o << "0\nSECTION\n2\nENTITIES\n";
  auto line = [&](const QString& layer, QPointF a, QPointF b) {
    o << "0\nLINE\n8\n" << layer << "\n10\n" << a.x() << "\n20\n" << a.y() << "\n30\n0.0\n11\n" << b.x() << "\n21\n" << b.y() << "\n31\n0.0\n";
  };
  double xoff = 0;
  for (const auto& [name, fl] : flats) {
    QPointF sh(xoff - fl.box.left(), -fl.box.top());
    for (int i = 0; i < fl.outline.size(); ++i) line("CUT", fl.outline[i] + sh, fl.outline[(i + 1) % fl.outline.size()] + sh);
    for (const QLineF& b : fl.bends) line(bendLayer, b.p1() + sh, b.p2() + sh);
    for (const QVector<QPointF>& h : fl.holes)
      for (int i = 0; i < h.size(); ++i) line("CUT", h[i] + sh, h[(i + 1) % h.size()] + sh);
    for (const auto& [c, r] : fl.circles)
      o << "0\nCIRCLE\n8\nCUT\n10\n" << (c + sh).x() << "\n20\n" << (c + sh).y() << "\n30\n0.0\n40\n" << r << "\n";
    o << "0\nTEXT\n8\nTEXT\n10\n" << xoff << "\n20\n" << (fl.box.height() + 20) << "\n30\n0.0\n40\n" << 15.0 << "\n1\n"
      << QString("%1  %2 x %3").arg(name).arg(fl.box.width(), 0, 'f', 1).arg(fl.box.height(), 0, 'f', 1) << "\n";
    xoff += fl.box.width() + 100;
  }
  o << "0\nENDSEC\n0\nEOF\n";
  return true;
}

TopoDS_Face outlineFaceOf(const Feature& f, const Plane3& pl) { return outlineFace(f, pl); }
TopoDS_Shape offsetOf(const TopoDS_Face& face, double d, const Plane3& pl) { return offsetFace(face, d, pl); }
TopoDS_Shape fuseShapes(const QVector<TopoDS_Shape>& v) { return fuseAll(v); }

// ---------------------------------------------------------------- openings (ตัดเจาะ)
TopoDS_Shape cutTool(const Feature& f, double front, double back) {
  if (f.shapes.isEmpty() || front + back <= 1e-6) return TopoDS_Shape();
  Plane3 pl = f.pl;
  pl.o = pl.o.Translated(gp_Vec(pl.n) * front);
  TopoDS_Shape face = sectionFace(f.shapes, pl);
  if (face.IsNull()) return TopoDS_Shape();
  return BRepPrimAPI_MakePrism(face, gp_Vec(pl.n) * -(front + back)).Shape();
}

// the cutting plane of a line cut through A-B: its normal, pointing to the side that goes (where S is)
static bool linePlane(const gp_Pnt& A, const gp_Pnt& B, const gp_Pnt& S, const gp_Dir& n, double bevelDeg, gp_Vec& mm) {
  gp_Vec ab(A, B);
  if (ab.Magnitude() < 1e-6) return false;
  gp_Dir u(ab);
  gp_Vec w(n);
  const double bev = bevelDeg * M_PI / 180;
  if (std::abs(bev) > 1e-12) w.Rotate(gp_Ax1(A, u), bev);
  mm = gp_Vec(u).Crossed(w);
  if (mm.Magnitude() < 1e-9) return false;
  mm.Normalize();
  gp_Vec side = gp_Vec(n).Crossed(gp_Vec(u));
  if (side.Dot(gp_Vec(A, S)) < 0) side.Reverse();
  if (mm.Dot(side) < 0) mm.Reverse();
  return true;
}

// A line cut: everything on one side of a plane through the line A-B (p3[0], p3[1]) is cut off, the side where
// p3[2] is. The plane goes straight into the face, or tilted about the line by P bevel (degrees).
TopoDS_Shape lineCutTool(const Feature& f, const TopoDS_Shape& target) {
  if (f.p3.size() < 3) return TopoDS_Shape();
  const gp_Pnt A = f.p3[0], B = f.p3[1];
  gp_Vec mm;
  if (!linePlane(A, B, f.p3[2], f.pl.n, f.p("bevel"), mm)) return TopoDS_Shape();
  gp_Dir u(gp_Vec(A, B));
  double D = 1e5;
  Bnd_Box bb;
  if (!target.IsNull()) BRepBndLib::Add(target, bb);
  if (!bb.IsVoid()) {
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    D = std::sqrt(bb.SquareExtent()) + A.Distance(gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)) + 10;
  }
  gp_Dir N(mm), X(u);
  gp_Vec Y = gp_Vec(N).Crossed(gp_Vec(X));
  gp_Pnt o = A.Translated(gp_Vec(X) * -D + Y * -D);
  return BRepPrimAPI_MakeBox(gp_Ax2(o, N, X), 2 * D, 2 * D, D).Shape();
}

// One Cut step per part the opening goes through. "Through" (depth 0) goes through the clicked part and the parts
// stacked on it (wall + frame + ACP) with gaps up to `gap`, but not on to a part further away (the far wall of the
// same room, even when it is the same part).
QVector<Feature> cutPlan(const Model& m, const Feature& base, int clicked, QVector<int> cand, double gap, QString* err) {
  QVector<Feature> out;
  auto fail = [&](const QString& e) {
    if (err) *err = e;
    return QVector<Feature>();
  };
  if (!m.shape.contains(clicked) || m.shape[clicked].IsNull()) return fail("ไม่พบชิ้นงานที่คลิก");
  if (!cand.contains(clicked)) cand.push_back(clicked);
  const double dep = std::max(0.0, base.p("depth"));
  Bnd_Box all;
  for (int id : cand)
    if (m.shape.contains(id) && !m.shape[id].IsNull()) BRepBndLib::Add(m.shape[id], all);
  const double L = all.IsVoid() ? 1e4 : std::sqrt(all.SquareExtent()) + 10;
  TopoDS_Shape cutter = cutTool(base, dep > 0 ? 0.5 : L, dep > 0 ? dep : L);
  if (cutter.IsNull()) return fail("รูปช่องที่จะตัดไม่ถูกต้อง");
  Bnd_Box cb;
  BRepBndLib::Add(cutter, cb);
  struct Piece {
    int body;
    double lo, hi;
  };
  QVector<Piece> pcs;
  for (int id : cand) {
    if (!m.shape.contains(id) || m.shape[id].IsNull()) continue;
    const TopoDS_Shape& sh = m.shape[id];
    Bnd_Box bb;
    BRepBndLib::Add(sh, bb);
    if (bb.IsVoid() || bb.IsOut(cb)) continue;
    try {
      BRepAlgoAPI_Common op(sh, cutter);
      if (op.HasErrors()) continue;
      for (TopExp_Explorer ex(op.Shape(), TopAbs_SOLID); ex.More(); ex.Next()) {
        GProp_GProps g;
        BRepGProp::VolumeProperties(ex.Current(), g);
        if (std::abs(g.Mass()) < 1) continue;  // only touching
        double lo = 0, hi = 0;
        bool first = true;
        for (TopExp_Explorer v(ex.Current(), TopAbs_VERTEX); v.More(); v.Next()) {
          double d = gp_Vec(base.pl.o, BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))).Dot(gp_Vec(base.pl.n));
          if (first || d < lo) lo = d;
          if (first || d > hi) hi = d;
          first = false;
        }
        if (!first) pcs.push_back({id, lo, hi});
      }
    } catch (...) {
    }
  }
  // start from the clicked part at its face, then take in what is stacked on it
  double lo = 1e18, hi = -1e18;
  QVector<bool> used(pcs.size(), false);
  for (int i = 0; i < pcs.size(); ++i)
    if (pcs[i].body == clicked && pcs[i].lo <= 1 && pcs[i].hi >= -1 - dep) {
      used[i] = true;
      lo = std::min(lo, pcs[i].lo);
      hi = std::max(hi, pcs[i].hi);
    }
  if (lo > hi) {
    // drawn on another part's face (the cladding in front): start from this part's piece nearest to the face
    int best = -1;
    double bd = 1e18;
    for (int i = 0; i < pcs.size(); ++i) {
      if (pcs[i].body != clicked) continue;
      double d = pcs[i].lo > 0 ? pcs[i].lo : pcs[i].hi < 0 ? -pcs[i].hi : 0;
      if (d < bd) bd = d, best = i;
    }
    if (best < 0) return fail("ช่องที่วาดไม่โดนเนื้อชิ้นงาน");
    used[best] = true;
    lo = pcs[best].lo, hi = pcs[best].hi;
  }
  for (bool grew = true; grew;) {
    grew = false;
    for (int i = 0; i < pcs.size(); ++i)
      if (!used[i] && pcs[i].lo <= hi + gap && pcs[i].hi >= lo - gap) {
        used[i] = true;
        lo = std::min(lo, pcs[i].lo);
        hi = std::max(hi, pcs[i].hi);
        grew = true;
      }
  }
  QVector<int> done;
  for (int i = 0; i < pcs.size(); ++i) {
    if (!used[i] || done.contains(pcs[i].body)) continue;
    done.push_back(pcs[i].body);
    Feature f = base;
    f.body = pcs[i].body;
    f.P.remove("tf");
    f.P.remove("tb");
    if (dep <= 0) {
      f.P["tf"] = std::max(0.5, hi + 1);  // through: how far in front of the face and behind it
      f.P["tb"] = std::max(0.5, -lo + 1);
    }
    out.push_back(f);
  }
  return out;
}

// cut-outs on the panel's face, in flat pattern coordinates (the face keeps the panel plane's x, y)
static void clipFlat(Flat& out, const Feature& pf, const QVector<QPair<gp_Pnt, gp_Vec>>& halves);
static void addCuts(Flat& out, const Feature& pf, const Model& m) {
  QVector<QPair<gp_Pnt, gp_Vec>> halves;  // line cuts: a point on the plane, normal towards the part cut off
  gp_Trsf T;  // panel as built -> where it is when the cut is made
  bool after = false;
  const double t = std::max(0.1, pf.p("t", 4));
  for (const Feature& g : m.feats) {
    if (g.id == pf.id) {
      after = true;
      continue;
    }
    if (!after || g.off || g.body != pf.body) continue;
    if (g.type == FT::Move) {
      T = g.trsf * T;
      continue;
    }
    if (g.type != FT::Cut) continue;
    const double dep = g.p("depth");
    const gp_Trsf inv = T.Inverted();
    if (g.s("kind") == "line") {
      gp_Vec mm;
      if (g.p3.size() >= 3 &&
          linePlane(g.p3[0].Transformed(inv), g.p3[1].Transformed(inv), g.p3[2].Transformed(inv), g.pl.n.Transformed(inv), g.p("bevel"), mm))
        halves.push_back({g.p3[0].Transformed(inv), mm});
      continue;
    }
    gp_Dir n = g.pl.n.Transformed(inv);
    if (std::abs(n.Dot(pf.pl.n)) < 1 - 1e-6 || (dep > 0 && dep < t - 1e-6)) {
      ++out.skipped;  // on a flange, or only a groove: not a hole in the flat sheet
      continue;
    }
    for (const SkShape& sh : g.shapes) {
      if (sh.t == "circle") {
        out.circles.push_back({pf.pl.uv(g.pl.at(sh.v[0], sh.v[1]).Transformed(inv)), std::abs(sh.v[2])});
        continue;
      }
      QVector<QPointF> q;
      for (const QPointF& k : skPoints(sh)) q.push_back(pf.pl.uv(g.pl.at(k.x(), k.y()).Transformed(inv)));
      if (q.size() >= 3) out.holes.push_back(q);
    }
  }
  if (!halves.isEmpty()) clipFlat(out, pf, halves);
}

// the front skin of a flange, unrolled: pieces along the flat length s, each a straight run in (u outwards, w back)
struct Run {
  double s0, s1, u0, w0, u1, w1;
};
static QVector<Run> flangeRuns(const PanelGeo& g, const QVector<Fold>& fl, double over) {
  QVector<Run> out;
  double Pu = 0, Pw = 0, Du = 1, Dw = 0, Nu = 0, Nw = 1, s = 0;
  auto rot = [](double& a, double& b, double t) {
    double c = std::cos(t), sn = std::sin(t), x = a * c - b * sn, y = a * sn + b * c;
    a = x, b = y;
  };
  for (int j = 0; j < fl.size(); ++j) {
    double th = std::abs(fl[j].ang) * M_PI / 180, sgnA = fl[j].ang >= 0 ? 1 : -1;
    double sb = (g.r + g.t) * std::tan(th / 2);
    double ba = th * (g.r + g.K * g.t);
    if (over >= 0) ba = std::max(0.0, 2 * sb - over * (th / (M_PI / 2)));
    double al = th * g.kf;
    double qu = Pu + Du * ba, qw = Pw + Dw * ba;
    if (al >= 1e-4 && ba >= 1e-9) {
      double rho = ba / al, ri = std::max(0.0, rho - g.K * g.t), rf = sgnA > 0 ? ri + g.t : ri;
      double Cu = Pu + Nu * rf * sgnA, Cw = Pw + Nw * rf * sgnA;
      double dir = (Du * Nw - Dw * Nu) > 0 ? 1 : -1, a = sgnA * al * dir;
      double vu = Pu - Cu, vw = Pw - Cw;
      rot(vu, vw, a);
      qu = Cu + vu, qw = Cw + vw;
      rot(Du, Dw, a);
      rot(Nu, Nw, a);
    }
    if (ba > 1e-9) out.push_back({s, s + ba, Pu, Pw, qu, qw});
    s += ba, Pu = qu, Pw = qw;
    double straight = fl[j].len - sb - (j + 1 < fl.size() ? (g.r + g.t) * std::tan(std::abs(fl[j + 1].ang) * M_PI / 360) : 0);
    straight = std::max(0.0, straight);
    if (straight > 1e-9) out.push_back({s, s + straight, Pu, Pw, Pu + Du * straight, Pw + Dw * straight});
    s += straight, Pu += Du * straight, Pw += Dw * straight;
  }
  return out;
}

// line cuts on a folded panel: each flat piece (the face, every straight run and bend of every flange) maps to
// the 3D panel by an affine map, so its part on the kept side of each cutting plane is a straight clip in the flat
static void clipFlat(Flat& out, const Feature& pf, const QVector<QPair<gp_Pnt, gp_Vec>>& halves) {
  PanelGeo g = panelGeo(pf);
  const double x0 = g.sb[3], x1 = g.W - g.sb[1], y0 = g.sb[0], y1 = g.H - g.sb[2];
  const Plane3& pl = pf.pl;
  const gp_Vec X(pl.x), Y(pl.y()), back(-gp_Vec(pl.n));
  const double over = pf.p("bd", -1);
  struct Piece {
    QPointF c[4];   // flat corners: c0, c1 = c0 + a, c3 = c0 + b
    gp_Pnt p[4];    // the same corners on the panel
  };
  QVector<Piece> pcs;
  pcs.push_back({{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, {pl.at(x0, y0), pl.at(x1, y0), pl.at(x1, y1), pl.at(x0, y1)}});
  // per edge: where it starts and runs along (flat and 3D), and which way is out (flat and 3D)
  struct Edge {
    QPointF a, b, out2;
    gp_Pnt A, B;
    gp_Vec U;
  };
  const Edge E[4] = {{{x0, y0}, {x1, y0}, {0, -1}, pl.at(x0, y0), pl.at(x1, y0), -Y},
                     {{x1, y0}, {x1, y1}, {1, 0}, pl.at(x1, y0), pl.at(x1, y1), X},
                     {{x0, y1}, {x1, y1}, {0, 1}, pl.at(x0, y1), pl.at(x1, y1), Y},
                     {{x0, y0}, {x0, y1}, {-1, 0}, pl.at(x0, y0), pl.at(x0, y1), -X}};
  QVector<QVector<Run>> runs(4);
  for (int i = 0; i < 4; ++i) {
    runs[i] = flangeRuns(g, g.e[i], over);
    for (const Run& r : runs[i]) {
      const Edge& e = E[i];
      gp_Vec o0 = e.U * r.u0 + back * r.w0, o1 = e.U * r.u1 + back * r.w1;
      pcs.push_back({{e.a + e.out2 * r.s0, e.b + e.out2 * r.s0, e.b + e.out2 * r.s1, e.a + e.out2 * r.s1},
                     {e.A.Translated(o0), e.B.Translated(o0), e.B.Translated(o1), e.A.Translated(o1)}});
    }
  }
  // the signed distance to a cutting plane is affine over a piece: from three corners
  auto distFn = [&](const Piece& pc, const QPair<gp_Pnt, gp_Vec>& h) {
    double d0 = gp_Vec(h.first, pc.p[0]).Dot(h.second), d1 = gp_Vec(h.first, pc.p[1]).Dot(h.second),
           d3 = gp_Vec(h.first, pc.p[3]).Dot(h.second);
    QPointF a = pc.c[1] - pc.c[0], b = pc.c[3] - pc.c[0];
    double det = a.x() * b.y() - a.y() * b.x();
    QPointF c0 = pc.c[0];
    return [=](const QPointF& q) {
      if (std::abs(det) < 1e-12) return d0;
      QPointF v = q - c0;
      double al = (v.x() * b.y() - v.y() * b.x()) / det, be = (a.x() * v.y() - a.y() * v.x()) / det;
      return d0 + (d1 - d0) * al + (d3 - d0) * be;
    };
  };
  QPainterPath kept;
  kept.setFillRule(Qt::WindingFill);
  bool any = false;
  for (const Piece& pc : pcs) {
    QVector<QPointF> poly{pc.c[0], pc.c[1], pc.c[2], pc.c[3]};
    for (const auto& h : halves) {
      auto d = distFn(pc, h);
      QVector<QPointF> nx;
      for (int k = 0; k < poly.size(); ++k) {
        QPointF P = poly[k], Q = poly[(k + 1) % poly.size()];
        double dp = d(P), dq = d(Q);
        if (dp <= 1e-9) nx.push_back(P);
        if ((dp < -1e-9 && dq > 1e-9) || (dp > 1e-9 && dq < -1e-9)) nx.push_back(P + (Q - P) * (dp / (dp - dq)));
      }
      poly = nx;
      if (poly.size() < 3) break;
    }
    if (poly.size() < 3) continue;
    QPainterPath pp;
    pp.addPolygon(QPolygonF(poly));
    pp.closeSubpath();
    kept = any ? kept.united(pp) : pp;
    any = true;
  }
  QPolygonF best;
  double bestA = 0;
  if (any)
    for (const QPolygonF& q : kept.simplified().toFillPolygons()) {
      double a = 0;
      for (int k = 0; k + 1 < q.size(); ++k) a += q[k].x() * q[k + 1].y() - q[k + 1].x() * q[k].y();
      if (std::abs(a) / 2 > bestA) bestA = std::abs(a) / 2, best = q;
    }
  if (best.size() < 4) {
    ++out.skipped;  // nothing left, or something went wrong: keep the uncut pattern
    return;
  }
  // clean: no closing point, no repeated or straight-through points
  QVector<QPointF> o;
  for (const QPointF& q : best)
    if (o.isEmpty() || QLineF(o.last(), q).length() > 1e-6) o.push_back(q);
  if (o.size() > 1 && QLineF(o.first(), o.last()).length() < 1e-6) o.pop_back();
  for (bool again = true; again && o.size() > 3;) {
    again = false;
    for (int k = 0; k < o.size(); ++k) {
      QPointF a = o[(k + o.size() - 1) % o.size()], b = o[k], c = o[(k + 1) % o.size()];
      double cr = (b.x() - a.x()) * (c.y() - b.y()) - (b.y() - a.y()) * (c.x() - b.x());
      if (std::abs(cr) < 1e-6 * std::max(1.0, QLineF(a, c).length())) {
        o.remove(k);
        again = true;
        break;
      }
    }
  }
  out.outline = o;
  out.box = QPolygonF(o).boundingRect();
  // bend lines: the part on the kept side
  out.bends.clear();
  for (int i = 0; i < 4; ++i)
    for (double s : g.bendAt[i]) {
      const Edge& e = E[i];
      for (const Run& r : runs[i]) {
        if (s < r.s0 - 1e-9 || s > r.s1 + 1e-9) continue;
        double f = r.s1 - r.s0 > 1e-12 ? (s - r.s0) / (r.s1 - r.s0) : 0;
        gp_Vec off = e.U * (r.u0 + (r.u1 - r.u0) * f) + back * (r.w0 + (r.w1 - r.w0) * f);
        gp_Pnt P = e.A.Translated(off), Q = e.B.Translated(off);
        double t0 = 0, t1 = 1;
        for (const auto& h : halves) {
          double dp = gp_Vec(h.first, P).Dot(h.second), dq = gp_Vec(h.first, Q).Dot(h.second);
          if (dp > 0 && dq > 0) t0 = 1, t1 = 0;
          else if (dp > 0) t0 = std::max(t0, dp / (dp - dq));
          else if (dq > 0) t1 = std::min(t1, dp / (dp - dq));
        }
        if (t1 - t0 > 1e-9) {
          QPointF fa = e.a + e.out2 * s, fb = e.b + e.out2 * s;
          out.bends.push_back(QLineF(fa + (fb - fa) * t0, fa + (fb - fa) * t1));
        }
        break;
      }
    }
  // openings now in the part that was cut off go with it
  auto keptOnFace = [&](const QPointF& q) {
    for (const auto& h : halves)
      if (gp_Vec(h.first, pl.at(q.x(), q.y())).Dot(h.second) > 1e-6) return false;
    return true;
  };
  QVector<QVector<QPointF>> holes;
  for (const auto& hl : out.holes) {
    bool k = false;
    for (const QPointF& q : hl) k = k || keptOnFace(q);
    if (k) holes.push_back(hl);
  }
  out.holes = holes;
  QVector<QPair<QPointF, double>> circles;
  for (const auto& c : out.circles)
    if (keptOnFace(c.first)) circles.push_back(c);
  out.circles = circles;
}


// ---------------------------------------------------------------- quick parametric parts (yellow toolbar)
static Parts quickPart(const Feature& f) {
  Parts out;
  const QString k = f.s("kind", "shaft");
  const Plane3& pl = f.pl;
  const gp_Dir Z = pl.n, X = pl.x, Y = pl.y();
  auto cyl = [&](double z0, double r, double h) {
    if (r <= 1e-4 || h <= 1e-4) return TopoDS_Shape();
    return BRepPrimAPI_MakeCylinder(gp_Ax2(pl.o.Translated(gp_Vec(Z) * z0), Z, X), r, h).Shape();
  };
  if (k == "shaft") {
    double d1 = std::max(2.0, f.p("d1", 20)), l1 = std::max(2.0, f.p("l1", 40));
    double d2 = std::max(2.0, f.p("d2", 30)), l2 = std::max(2.0, f.p("l2", 60));
    double d3 = std::max(2.0, f.p("d3", 20)), l3 = std::max(2.0, f.p("l3", 40));
    out.a = fuseAll({cyl(0, d1 / 2, l1), cyl(l1, d2 / 2, l2), cyl(l1 + l2, d3 / 2, l3)});
  } else if (k == "bolt") {
    double d = std::max(2.0, f.p("d", 10)), len = std::max(5.0, f.p("len", 40));
    double headH = std::max(2.0, d * 0.7), af = d * 1.6;
    TopoDS_Shape head = hexPrism(pl.o, Z, X, af, headH);
    TopoDS_Shape shank = cyl(headH, d / 2, len);
    out.a = fuseAll({head, shank});
  } else if (k == "bearing") {
    double id = std::max(4.0, f.p("id", 20)), od = std::max(id + 6.0, f.p("od", 47)), w = std::max(4.0, f.p("w", 14));
    double midR = (id + od) / 4.0, ballR = std::max(1.5, (od - id) * 0.16);
    TopoDS_Shape outer = BRepAlgoAPI_Cut(cyl(0, od / 2, w), cyl(-1, midR + ballR * 0.55, w + 2)).Shape();
    TopoDS_Shape inner = BRepAlgoAPI_Cut(cyl(0, midR - ballR * 0.55, w), cyl(-1, id / 2, w + 2)).Shape();
    QVector<TopoDS_Shape> parts{outer, inner};
    int nb = 8;
    for (int i = 0; i < nb; ++i) {
      double a = 2 * M_PI * i / nb;
      gp_Pnt c = pl.at(midR * std::cos(a), midR * std::sin(a)).Translated(gp_Vec(Z) * (w / 2));
      parts.push_back(BRepPrimAPI_MakeSphere(c, ballR).Shape());
    }
    out.a = compound(parts);
  } else if (k == "spring") {
    double r = std::max(3.0, f.p("r", 15)), wire = std::max(0.5, f.p("wire", 2.5));
    double pitch = std::max(wire * 2.2, f.p("pitch", 8));
    int turns = std::clamp(int(std::lround(f.p("turns", 6))), 1, 30);
    QVector<TopoDS_Shape> coils;
    for (int i = 0; i < turns; ++i) {
      gp_Ax2 ax(pl.o.Translated(gp_Vec(Z) * (i * pitch + wire)), Z, X);
      coils.push_back(BRepPrimAPI_MakeTorus(ax, r, wire / 2).Shape());
    }
    out.a = compound(coils);
  } else if (k == "handle") {
    double span = std::max(20.0, f.p("span", 100)), h = std::max(10.0, f.p("h", 35)), d = std::max(4.0, f.p("d", 12));
    TopoDS_Shape p1 = BRepPrimAPI_MakeCylinder(gp_Ax2(pl.at(-span / 2, 0), Z, X), d / 2, h).Shape();
    TopoDS_Shape p2 = BRepPrimAPI_MakeCylinder(gp_Ax2(pl.at(span / 2, 0), Z, X), d / 2, h).Shape();
    TopoDS_Shape bar = BRepPrimAPI_MakeCylinder(gp_Ax2(pl.at(-span / 2, 0).Translated(gp_Vec(Z) * h), X, Z), d / 2, span).Shape();
    out.a = fuseAll({p1, p2, bar});
  } else if (k == "lid") {
    double d = std::max(10.0, f.p("d", 80)), t = std::max(1.0, f.p("t", 4)), lip = std::max(2.0, f.p("lip", 8));
    TopoDS_Shape top = cyl(lip, d / 2, t);
    TopoDS_Shape rim = BRepAlgoAPI_Cut(cyl(0, d / 2 - t, lip), cyl(-1, std::max(2.0, d / 2 - 2 * t), lip + 2)).Shape();
    out.a = fuseAll({top, rim});
  } else if (k == "text") {
    double w = std::max(10.0, f.p("w", 80)), h = std::max(10.0, f.p("h", 28)), t = std::max(1.0, f.p("t", 4));
    TopoDS_Shape base = block(pl.at(-w / 2, -h / 2), X, Y, Z, w, h, t);
    TopoDS_Shape bar1 = block(pl.at(-w * 0.35, -h * 0.15).Translated(gp_Vec(Z) * t), X, Y, Z, w * 0.7, h * 0.3, t * 0.8);
    out.a = fuseAll({base, bar1});
  } else if (k == "loft") {
    double r1 = std::max(2.0, f.p("r1", 30)), r2 = std::max(2.0, f.p("r2", 18)), h = std::max(5.0, f.p("h", 60));
    Plane3 topPl = pl;
    topPl.o = pl.o.Translated(gp_Vec(Z) * h);
    TopoDS_Wire w1 = Model::skWire(pl, circleS(0, 0, r1));
    TopoDS_Wire w2 = Model::skWire(topPl, rectS(-r2, -r2, 2 * r2, 2 * r2, r2 * 0.25));
    BRepOffsetAPI_ThruSections mk(Standard_True, Standard_False);
    mk.AddWire(w1);
    mk.AddWire(w2);
    mk.Build();
    if (mk.IsDone()) out.a = mk.Shape();
  } else if (k == "divider") {
    double w = std::max(20.0, f.p("w", 120)), d = std::max(20.0, f.p("d", 80)), h = std::max(10.0, f.p("h", 40));
    double t = std::max(1.0, f.p("t", 3));
    int nx = std::clamp(int(std::lround(f.p("nx", 3))), 1, 10), ny = std::clamp(int(std::lround(f.p("ny", 2))), 1, 10);
    TopoDS_Shape outer = block(pl.at(-w / 2, -d / 2), X, Y, Z, w, d, h);
    TopoDS_Shape cav = block(pl.at(-w / 2 + t, -d / 2 + t).Translated(gp_Vec(Z) * t), X, Y, Z, w - 2 * t, d - 2 * t, h);
    TopoDS_Shape box = BRepAlgoAPI_Cut(outer, cav).Shape();
    QVector<TopoDS_Shape> parts{box};
    for (int i = 1; i < nx; ++i)
      parts.push_back(block(pl.at(-w / 2 + i * w / nx - t / 2, -d / 2 + t).Translated(gp_Vec(Z) * t), X, Y, Z, t, d - 2 * t, h - t));
    for (int j = 1; j < ny; ++j)
      parts.push_back(block(pl.at(-w / 2 + t, -d / 2 + j * d / ny - t / 2).Translated(gp_Vec(Z) * t), X, Y, Z, w - 2 * t, t, h - t));
    out.a = fuseAll(parts);
  } else if (k == "wheel") {
    double d = std::max(10.0, f.p("d", 40)), w = std::max(4.0, f.p("w", 14)), axle = std::max(2.0, f.p("axle", 6));
    TopoDS_Shape tire = BRepAlgoAPI_Cut(cyl(0, d / 2, w), cyl(-1, axle / 2 + 0.4, w + 2)).Shape();
    TopoDS_Shape pin = cyl(-w * 0.6, axle / 2, w * 2.2);
    out.a = compound({tire, pin});
  } else if (k == "joint") {
    double w = std::max(10.0, f.p("w", 30)), d = std::max(6.0, f.p("d", 10));
    TopoDS_Shape leaf1 = block(pl.at(-w, -d / 2), X, Y, Z, w, d, 4);
    TopoDS_Shape leaf2 = block(pl.at(0, -d / 2), X, Y, Z, w, d, 4);
    TopoDS_Shape knuckle = BRepPrimAPI_MakeCylinder(gp_Ax2(pl.at(0, -d / 2).Translated(gp_Vec(Z) * 4), Y, X), 4, d).Shape();
    out.a = fuseAll({leaf1, leaf2, knuckle});
  } else if (k == "snap") {
    double l = std::max(8.0, f.p("l", 20)), w = std::max(3.0, f.p("w", 8)), t = std::max(1.0, f.p("t", 2.5));
    TopoDS_Shape arm = block(pl.at(0, -w / 2), X, Y, Z, t, w, l);
    TopoDS_Shape hook = block(pl.at(t, -w / 2).Translated(gp_Vec(Z) * (l - 3.5)), X, Y, Z, 3.0, w, 3.5);
    out.a = fuseAll({arm, hook});
  } else if (k == "pip") {
    double d = std::max(12.0, f.p("d", 30)), gap = std::max(0.3, f.p("gap", 0.5));
    TopoDS_Shape r1 = BRepPrimAPI_MakeTorus(gp_Ax2(pl.o.Translated(gp_Vec(Z) * 5), Z, X), d / 2, 4).Shape();
    TopoDS_Shape r2 = BRepPrimAPI_MakeTorus(gp_Ax2(pl.at(d * 0.65, 0).Translated(gp_Vec(Z) * 5), Y, X), d / 2 - gap, 4).Shape();
    out.a = compound({r1, r2});
  }
  if (out.a.IsNull()) out.err = "สร้างชิ้นส่วนไม่สำเร็จ";
  return out;
}

// ---------------------------------------------------------------- dispatch
Parts make(const Feature& f, const Model& m) {
  switch (f.type) {
    case FT::Member: return member(f, m);
    case FT::Plate: return plate(f);
    case FT::Slab: return slab(f);
    case FT::Curtain: return curtain(f, m);
    case FT::Panel: return panel(f);
    case FT::Stair: return stair(f);
    case FT::Opening: return opening(f);
    case FT::Part: return quickPart(f);
    default: return Parts();
  }
}

}  // namespace Build

// ---------------------------------------------------------------- the steps in the model
bool Model::applyBuild(Feature& f) {
  switch (f.type) {
    case FT::Member:
    case FT::Plate:
    case FT::Slab:
    case FT::Curtain:
    case FT::Panel:
    case FT::Stair:
    case FT::Opening:
    case FT::Part: {
      QByteArray key = genKey(f);
      Gen g;
      auto it = genCache.find(key);
      if (it != genCache.end()) {
        g = it.value();
      } else {
        Build::Parts p = Build::make(f, *this);
        g.a = p.a;
        g.b = p.b;
        g.c = p.c;
        g.env = p.env;
        g.err = p.err;
        genCache.insert(key, g);
      }
      f.err = g.err;
      if (g.a.IsNull()) return true;
      if (f.body) {
        shape[f.body] = g.a;
        bodyOwner[f.body] = f.id;
        if (!g.env.IsNull()) envelope[f.body] = g.env;
        else envelope.remove(f.body);
      }
      if (f.body2 && !g.b.IsNull()) {
        shape[f.body2] = g.b;
        bodyOwner[f.body2] = f.id;
      }
      if (f.body3 && !g.c.IsNull()) {
        shape[f.body3] = g.c;
        bodyOwner[f.body3] = f.id;
      }
      // a door / window set makes its hole in the wall it was put in
      if (f.type == FT::Opening && f.src && shape.contains(f.src)) {
        TopoDS_Shape cutter = Build::openingCutter(f);
        if (!cutter.IsNull()) {
          BRepAlgoAPI_Cut op(shape[f.src], cutter);
          if (!op.HasErrors()) {
            shape[f.src] = op.Shape();
            bodyOwner[f.src] = f.id;
          } else if (f.err.isEmpty()) {
            f.err = "เจาะช่องในผนังไม่สำเร็จ";
          }
        }
      }
      return true;
    }
    case FT::Clad: {
      if (!f.src || !shape.contains(f.src)) {
        f.err = "ไม่พบชิ้นที่จะหุ้ม";
        return true;
      }
      // the result depends on the part's current shape: same settings + same shape = reuse
      const TopoDS_Shape& tg = shape[f.src];
      QByteArray key = genKey(f) + QByteArray::number(quintptr(tg.TShape().get()));
      {
        const gp_Trsf lt = tg.Location().Transformation();
        const gp_Quaternion q = lt.GetRotation();
        for (double v : {lt.TranslationPart().X(), lt.TranslationPart().Y(), lt.TranslationPart().Z(), q.X(), q.Y(), q.Z(), q.W()})
          key += "," + QByteArray::number(v, 'g', 12);
      }
      Gen g;
      auto it = genCache.find(key);
      if (it != genCache.end()) {
        g = it.value();
      } else {
        Build::Parts p = Build::clad(f, tg);
        g.a = p.a;
        g.err = p.err;
        genCache.insert(key, g);
      }
      f.err = g.err;
      if (!g.a.IsNull() && f.body) {
        shape[f.body] = g.a;
        bodyOwner[f.body] = f.id;
      }
      return true;
    }
    case FT::Corner: {
      const int a = int(f.p("a")), b = int(f.p("b"));
      if (!shape.contains(a) || !shape.contains(b)) {
        f.err = "ไม่พบชิ้นที่จะต่อมุม";
        return true;
      }
      // the result depends on both parts as they are now: same settings + same shapes = reuse
      QByteArray key = genKey(f);
      for (int id : {a, b}) {
        const TopoDS_Shape& s = shape[id];
        key += "|" + QByteArray::number(quintptr(s.TShape().get()));
        const gp_Trsf lt = s.Location().Transformation();
        const gp_Quaternion q = lt.GetRotation();
        for (double v : {lt.TranslationPart().X(), lt.TranslationPart().Y(), lt.TranslationPart().Z(), q.X(), q.Y(), q.Z(), q.W()})
          key += "," + QByteArray::number(v, 'g', 12);
      }
      // where the parts were moved to before this step also counts
      for (const Feature& g : feats) {
        if (g.id == f.id) break;
        if ((g.type == FT::Move || g.type == FT::Copy || g.type == FT::Member) && (g.body == a || g.body == b) && !g.off)
          key += "|" + genKey(g);
      }
      Gen g;
      auto it = genCache.find(key);
      if (it != genCache.end()) {
        g = it.value();
      } else {
        Alu::CornerOut o = Alu::corner(*this, f, indexOf(f.id));
        g.a = o.a;
        g.b = o.b;
        g.c = o.cleats;
        g.env = o.screws;
        g.err = o.err;
        genCache.insert(key, g);
      }
      f.err = g.err;
      if (!g.a.IsNull()) {
        shape[a] = g.a;
        bodyOwner[a] = f.id;
      }
      if (!g.b.IsNull()) {
        shape[b] = g.b;
        bodyOwner[b] = f.id;
      }
      if (f.body && !g.c.IsNull()) {
        shape[f.body] = g.c;
        bodyOwner[f.body] = f.id;
      }
      if (f.body2 && !g.env.IsNull()) {
        shape[f.body2] = g.env;
        bodyOwner[f.body2] = f.id;
      }
      return true;
    }
    case FT::Weld: {
      if (!shape.contains(f.body) || !shape.contains(f.src)) {
        f.err = "ไม่พบชิ้นที่จะเชื่อม";
        return true;
      }
      TopoDS_Shape cutter = envelope.contains(f.body) ? envelope[f.body] : shape[f.body];
      BRepAlgoAPI_Cut op(shape[f.src], cutter);
      if (op.HasErrors()) {
        f.err = "ตัดชิ้นให้ชนกันไม่สำเร็จ";
        return true;
      }
      // keep the biggest piece (the rest is the part that went into the other member)
      TopoDS_Shape best;
      double bv = -1;
      for (TopExp_Explorer ex(op.Shape(), TopAbs_SOLID); ex.More(); ex.Next()) {
        GProp_GProps gp;
        BRepGProp::VolumeProperties(ex.Current(), gp);
        if (std::abs(gp.Mass()) > bv) {
          bv = std::abs(gp.Mass());
          best = ex.Current();
        }
      }
      if (best.IsNull()) {
        f.err = "ชิ้นที่ตัดแล้วไม่เหลือเนื้อ";
        return true;
      }
      shape[f.src] = best;
      bodyOwner[f.src] = f.id;
      if (envelope.contains(f.src)) {
        BRepAlgoAPI_Cut e2(envelope[f.src], cutter);
        if (!e2.HasErrors()) envelope[f.src] = e2.Shape();
      }
      return true;
    }
    case FT::Drop: {
      if (!shape.contains(f.body)) {
        f.err = "ไม่พบพื้นที่จะดรอป";
        return true;
      }
      double d = f.p("d", 50), t = std::max(1.0, f.p("t", 100));
      if (d <= 0) return true;
      const gp_Dir n = f.pl.n;
      auto faceAt = [&](double dz) {
        Plane3 p = f.pl;
        p.o = f.pl.o.Translated(gp_Vec(n) * dz);
        return std::make_pair(Build::outlineFaceOf(f, p), p);
      };
      auto [fc, pc] = faceAt(-t);
      if (fc.IsNull()) {
        f.err = "ขอบเขตดรอปไม่ถูกต้อง";
        return true;
      }
      TopoDS_Shape cutter = BRepPrimAPI_MakePrism(fc, gp_Vec(n) * (t + 1)).Shape();
      auto [fl, pl2] = faceAt(-d - t);
      TopoDS_Shape low = BRepPrimAPI_MakePrism(fl, gp_Vec(n) * t).Shape();
      TopoDS_Shape grown = Build::offsetOf(fl, t, pl2);
      TopoDS_Shape s = shape[f.body];
      BRepAlgoAPI_Cut c1(s, cutter);
      if (!c1.HasErrors()) s = c1.Shape();
      QVector<TopoDS_Shape> add{s, low};
      if (!grown.IsNull()) {
        BRepAlgoAPI_Cut band(grown, fl);
        if (!band.HasErrors()) add.push_back(BRepPrimAPI_MakePrism(band.Shape(), gp_Vec(n) * (d + t)).Shape());
      }
      shape[f.body] = Build::fuseShapes(add);
      bodyOwner[f.body] = f.id;
      return true;
    }
    case FT::Move: {
      if (!shape.contains(f.body)) {
        f.err = "ไม่พบชิ้นงาน";
        return true;
      }
      shape[f.body] = Build::placedBy(shape[f.body], f.trsf);
      if (envelope.contains(f.body)) envelope[f.body] = Build::placedBy(envelope[f.body], f.trsf);
      bodyOwner[f.body] = f.id;
      return true;
    }
    case FT::Cut: {
      if (!shape.contains(f.body) || shape[f.body].IsNull()) {
        f.err = "ไม่พบชิ้นงานที่จะตัด";
        return true;
      }
      if (f.s("kind") == "line") {
        TopoDS_Shape t = Build::lineCutTool(f, shape[f.body]);
        if (t.IsNull()) {
          f.err = "เส้นตัดไม่ถูกต้อง";
          return true;
        }
        combine(f, M_CUT, t);
        if (envelope.contains(f.body)) {
          BRepAlgoAPI_Cut op(envelope[f.body], t);
          if (!op.HasErrors()) envelope[f.body] = op.Shape();
        }
        return true;
      }
      if (f.shapes.isEmpty()) {
        f.err = "ยังไม่ได้วาดช่องที่จะตัด";
        return true;
      }
      const double dep = f.p("depth");
      double front = 0.5, back = dep;
      if (dep <= 0) {
        // through: as far as it went when it was made (the stack of parts), else through this part where it was drawn
        front = f.p("tf"), back = f.p("tb");
        if (back <= 0) {
          QVector<Feature> pl = Build::cutPlan(*this, f, f.body, {f.body}, 0.5);
          if (pl.isEmpty()) {
            f.err = "ช่องที่วาดไม่โดนเนื้อชิ้นงาน";
            return true;
          }
          front = pl[0].p("tf"), back = pl[0].p("tb");
        }
      }
      TopoDS_Shape t = Build::cutTool(f, front, back);
      if (t.IsNull()) {
        f.err = "รูปช่องที่จะตัดไม่ถูกต้อง";
        return true;
      }
      combine(f, M_CUT, t);
      if (envelope.contains(f.body)) {
        BRepAlgoAPI_Cut op(envelope[f.body], t);
        if (!op.HasErrors()) envelope[f.body] = op.Shape();
      }
      return true;
    }
    case FT::Copy: {
      if (!shape.contains(f.src)) {
        f.err = "ไม่พบชิ้นต้นแบบ";
        return true;
      }
      shape[f.body] = Build::placedBy(shape[f.src], f.trsf);
      if (envelope.contains(f.src)) envelope[f.body] = Build::placedBy(envelope[f.src], f.trsf);
      bodyOwner[f.body] = f.id;
      return true;
    }
    case FT::Boolean: {
      if (!shape.contains(f.body) || !shape.contains(f.src)) {
        f.err = "ไม่พบชิ้นงานที่จะทำ Boolean";
        return true;
      }
      const TopoDS_Shape& a = shape[f.body];
      const TopoDS_Shape& b = shape[f.src];
      QString op = f.s("op", "union");
      TopoDS_Shape res;
      if (op == "subtract") {
        BRepAlgoAPI_Cut algo(a, b);
        if (!algo.HasErrors()) res = algo.Shape();
      } else if (op == "intersect") {
        BRepAlgoAPI_Common algo(a, b);
        if (!algo.HasErrors()) res = algo.Shape();
      } else {
        BRepAlgoAPI_Fuse algo(a, b);
        if (!algo.HasErrors()) res = algo.Shape();
      }
      if (res.IsNull()) {
        f.err = "ทำ Boolean ไม่สำเร็จ (ชิ้นงานอาจไม่ซ้อนทับกัน)";
        return true;
      }
      shape[f.body] = Model::unified(res);
      bodyOwner[f.body] = f.id;
      if (f.p("keep", 0) < 0.5) shape.remove(f.src);
      return true;
    }
    case FT::Pattern: {
      if (!shape.contains(f.body) || shape[f.body].IsNull()) {
        f.err = "ไม่พบชิ้นงานที่จะทำซ้ำ";
        return true;
      }
      const TopoDS_Shape base = shape[f.body];
      const int n = std::clamp(int(std::lround(f.p("n", 4))), 1, 200);
      const int ax = std::clamp(int(std::lround(f.p("axis", 0))), 0, 2);
      const gp_Dir dir = ax == 0 ? gp_Dir(1, 0, 0) : ax == 1 ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1);
      const QString kind = f.s("kind", "linear");
      QVector<TopoDS_Shape> items{base};
      for (int i = 1; i < n; ++i) {
        gp_Trsf tr;
        if (kind == "circular") {
          double ang = f.p("ang", 45) * i * M_PI / 180.0;
          tr.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), dir), ang);
        } else if (kind == "helical") {
          double ang = f.p("ang", 30) * i * M_PI / 180.0;
          double dz = f.p("pitch", 20) * i;
          gp_Trsf rot, mov;
          rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), dir), ang);
          mov.SetTranslation(gp_Vec(dir) * dz);
          tr = mov * rot;
        } else {
          tr.SetTranslation(gp_Vec(dir) * (f.p("step", 100) * i));
        }
        items.push_back(Build::placedBy(base, tr));
      }
      shape[f.body] = Build::compound(items);
      bodyOwner[f.body] = f.id;
      return true;
    }
    default:
      return false;
  }
}
