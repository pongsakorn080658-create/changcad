// ChangCAD - building, aluminium and sheet parts.
#include "Build.h"
#include "ToyKit.h"

#include <QElapsedTimer>
#include <QLocale>
#include <functional>
#include <QHash>
#include <QMutex>

#include <QFile>
#include <QPainterPath>
#include <QPolygonF>
#include <QRegularExpression>
#include <QSettings>
#include <QTextStream>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <Standard_Failure.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRep_Tool.hxx>
#include <BRepBndLib.hxx>
#include <QSet>
#include <IntCurvesFace_ShapeIntersector.hxx>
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
#include <BRepAdaptor_Surface.hxx>
#include <gp_Circ.hxx>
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

// ---- pieces made once and placed: a piece is made in its first frame (o, x, y, z) and kept under a key naming all
// that shapes it there; the same key in another frame (same hand) is that piece moved, so its copies share their
// geometry: made, meshed and drawn once (brackets, mullions, transoms of a curtain wall alike)
namespace {
struct Inst {
  TopoDS_Shape s;
  gp_Trsf toLocal;  // from the frame it was made in to the world's axes
};
QMutex instLock;
QHash<QByteArray, Inst> instCache;

bool frameOf(const gp_Pnt& o, const gp_Dir& x, const gp_Dir& y, const gp_Dir& z, gp_Trsf& t, int& hand) {
  if (std::abs(gp_Vec(x).Dot(gp_Vec(y))) > 1e-9 || std::abs(gp_Vec(x).Dot(gp_Vec(z))) > 1e-9 || std::abs(gp_Vec(y).Dot(gp_Vec(z))) > 1e-9) return false;
  hand = gp_Vec(x).Crossed(gp_Vec(y)).Dot(gp_Vec(z)) > 0 ? 1 : -1;
  // a frame turned to its hand: x, y * hand, z (a turn and a shift, never a mirror)
  const gp_Vec yy = gp_Vec(y) * hand;
  try {
    t.SetValues(x.X(), yy.X(), z.X(), o.X(), x.Y(), yy.Y(), z.Y(), o.Y(), x.Z(), yy.Z(), z.Z(), o.Z());
  } catch (Standard_Failure&) {
    return false;
  }
  return true;
}
}  // namespace

QByteArray numKey(std::initializer_list<double> v) {
  QByteArray k;
  for (double d : v) k += QByteArray::number(std::abs(d) < 5e-7 ? 0.0 : d, 'f', 6) + ",";
  return k;
}

QByteArray loopsKey(const QVector<SkShape>& loops) {
  QByteArray k;
  for (const SkShape& sh : loops) {
    k += "|" + sh.t.toUtf8() + ":" + numKey({sh.v[0], sh.v[1], sh.v[2], sh.v[3], sh.v[4], sh.v[5]});
    for (const Seg& g : sh.segs) k += QByteArray(1, g.t) + numKey({g.a[0], g.a[1], g.a[2], g.a[3], g.a[4]});
  }
  return k;
}

TopoDS_Shape instanced(const QByteArray& key, const gp_Pnt& o, const gp_Dir& x, const gp_Dir& y, const gp_Dir& z,
                       const std::function<TopoDS_Shape()>& make) {
  gp_Trsf frame;
  int hand = 1;
  if (!frameOf(o, x, y, z, frame, hand)) return make();
  const QByteArray k = key + (hand > 0 ? "+" : "-");
  {
    QMutexLocker lk(&instLock);
    auto it = instCache.find(k);
    if (it != instCache.end()) {
      if (it->s.IsNull()) return TopoDS_Shape();
      return it->s.Moved(TopLoc_Location(frame * it->toLocal));
    }
  }
  TopoDS_Shape s = make();
  QMutexLocker lk(&instLock);
  if (instCache.size() > 20000) instCache.clear();
  instCache.insert(k, Inst{s, frame.Inverted()});
  return s;
}

static gp_Dir perp(const gp_Dir& n);

// a round bar / bolt / nut: made once per size, placed (shared geometry, meshed once)
static TopoDS_Shape cylAt(const gp_Pnt& p, const gp_Dir& d, double r, double h) {
  const gp_Dir x = perp(d);
  return instanced("cyl:" + numKey({r, h}), p, x, gp_Dir(gp_Vec(d).Crossed(gp_Vec(x))), d,
                   [&] { return BRepPrimAPI_MakeCylinder(gp_Ax2(p, d, x), r, h).Shape(); });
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

// solids made one after another, each with what it is (a kind key, see Kind:: in FileIO): pushed while `now` says
// what is being made. tags(): the middle of each solid's box with its kind; a bracket list (now empty) tells its bolts,
// nuts and anchors (a plain cylinder) from the steel brackets
struct KindList {
  QVector<TopoDS_Shape> v;
  QVector<const char*> k;
  const char* now = "";
  void push_back(const TopoDS_Shape& s) {
    v.push_back(s);
    k.push_back(now);
  }
  QVector<SolidTag> tags() const {
    QVector<SolidTag> out;
    for (int i = 0; i < v.size(); ++i) {
      if (v[i].IsNull()) continue;
      for (TopExp_Explorer e(v[i], TopAbs_SOLID); e.More(); e.Next()) {
        Bnd_Box b;
        BRepBndLib::Add(e.Current(), b, Standard_False);
        if (b.IsVoid()) continue;
        double x0, y0, z0, x1, y1, z1;
        b.Get(x0, y0, z0, x1, y1, z1);
        QString kind = k[i];
        if (kind.isEmpty()) {
          int faces = 0;
          bool round = false;
          for (TopExp_Explorer fx(e.Current(), TopAbs_FACE); fx.More(); fx.Next()) {
            ++faces;
            if (BRepAdaptor_Surface(TopoDS::Face(fx.Current()), Standard_False).GetType() == GeomAbs_Cylinder) round = true;
          }
          kind = round && faces <= 3 ? "fastener" : "bracket";
        }
        out.push_back({gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), kind});
      }
    }
    return out;
  }
};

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
            {"PIPE 34x2.3", "ท่อกลม 1\" (34×2.3)"},        {"PIPE 42.7x2.3", "ท่อกลม 1¼\" (42.7×2.3)"}, {"PIPE 48.6x2.3", "ท่อกลม 1½\" (48.6×2.3)"},
            {"PIPE 60.5x3.2", "ท่อกลม 2\" (60.5×3.2)"},     {"PIPE 76.3x3.2", "ท่อกลม 2½\" (76.3×3.2)"}, {"PIPE 89.1x3.2", "ท่อกลม 3\" (89.1×3.2)"},
            {"PIPE 114.3x4.5", "ท่อกลม 4\" (114.3×4.5)"}, {"FLAT 50x6", "แบน 50×6"},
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

// a convex polygon moved in by t all round (each side moved along its normal into the polygon)
static QVector<QPointF> insetConvex(const QVector<QPointF>& p, double t) {
  const int n = p.size();
  double a = 0;
  for (int i = 0; i < n; ++i) a += p[i].x() * p[(i + 1) % n].y() - p[(i + 1) % n].x() * p[i].y();
  const double sg = a > 0 ? 1 : -1;  // counter-clockwise: the inside is on the left
  QVector<QLineF> ls;
  for (int i = 0; i < n; ++i) {
    const QPointF a0 = p[i], a1 = p[(i + 1) % n];
    const double l = QLineF(a0, a1).length();
    const QPointF nv = l > 1e-9 ? QPointF(-(a1.y() - a0.y()) / l, (a1.x() - a0.x()) / l) * (sg * t) : QPointF();
    ls.push_back(QLineF(a0 + nv, a1 + nv));
  }
  QVector<QPointF> out;
  for (int i = 0; i < n; ++i) {
    QPointF x;
    if (ls[(i + n - 1) % n].intersects(ls[i], &x) == QLineF::NoIntersection) x = ls[i].p1();
    out.push_back(x);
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
  if (up.startsWith("CPOST")) {
    // a curtain wall corner mullion standing on the corner's bisector: its front is a corner behind the two glass
    // planes (turn = the wall's turn there, 90 for a square corner), the sides run back along the bisector to the back
    if (!need(4)) return false;
    const double w = v[0], d = v[1], t = v[2], k = std::tan(std::clamp(v[3], 10.0, 170.0) * M_PI / 360);
    if (w < 10 || 2 * t >= w || d < w / 2 * k + 3 * t) {
      if (err) *err = "ขนาดเสามุมไม่ถูกต้อง";
      return false;
    }
    const QVector<QPointF> o{{0, 0}, {w / 2, w / 2 * k}, {w / 2, d}, {-w / 2, d}, {-w / 2, w / 2 * k}};
    loops = {polyS(o), polyS(insetConvex(o, t))};
  } else if (series("SLF") || series("SLS") || series("CSF") || series("CSS") || series("DRF") || series("DRS")) {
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

static void armParts(const Feature& f, const gp_Pnt& A, const gp_Pnt& B, double halfW, Parts& out);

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
  double sx = 0, sy = 0;
  sectionAnchor(f, box, sx, sy);  // which point of the section is on the line (top middle for beams, ...)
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
  else if (f.s("kind") == "arm" && path.size() == 2) armParts(f, path[0], path[1], box.width() / 2, out);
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

// ---------------------------------------------------------------- steel arm from a frame to the wall
ArmGeo armGeo(const Feature& f, const gp_Pnt& A, const gp_Pnt& B, double halfW) {
  ArmGeo g;
  const gp_Vec dv(A, B);
  if (dv.Magnitude() < 1) return g;
  const gp_Dir d(dv), n(-dv);  // the arm runs square into the wall: the wall faces back along it
  gp_Dir xs;
  memberFrame(d, f.p("roll") * M_PI / 180, xs);
  g.s = f.p("bside", 1) >= 0 ? xs : gp_Dir(-gp_Vec(xs));
  g.n = n;
  g.w = n.Crossed(g.s);
  g.wall = B.Translated(gp_Vec(d) * std::max(0.0, f.p("gap", 10)));
  g.halfW = halfW;
  g.t = std::max(1.0, f.p("t", 6));
  g.a = std::max(g.t + 5, f.p("a", 75));
  g.b = std::max(g.t + 5, f.p("b", 75));
  g.h = std::max(10.0, f.p("h", 100));
  g.sides = f.p("two") > 0.5 ? 2 : 1;
  angleHoles(f, g.ha, g.hb);
  g.ok = true;
  return g;
}

static void armParts(const Feature& f, const gp_Pnt& A, const gp_Pnt& B, double halfW, Parts& out) {
  const ArmGeo g = armGeo(f, A, B, halfW);
  if (!g.ok) return;
  QVector<TopoDS_Shape> brackets, bolts;
  TopTools_ListOfShape drill;
  const double anchorL = std::max(20.0, f.p("al", 80));
  for (int side = 0; side < g.sides; ++side) {
    const gp_Dir s = side == 0 ? g.s : gp_Dir(-gp_Vec(g.s));
    const gp_Dir w = g.n.Crossed(s);
    // the heel where the wall meets the side of the arm, the angle centred on the arm
    const gp_Pnt heel = g.wall.Translated(gp_Vec(s) * g.halfW + gp_Vec(w) * (-g.h / 2));
    brackets.push_back(angleBracket(heel, s, g.n, w, g.a, g.b, g.t, g.h, g.ha, g.hb));
    auto at = [&](double x1, double x2, double z) { return heel.Translated(gp_Vec(s) * x1 + gp_Vec(g.n) * x2 + gp_Vec(w) * z); };
    // anchors into the wall through leg A, a nut on the leg
    for (const AngleHole& q : g.ha) {
      const double db = std::max(4.0, q.d - 2);
      const gp_Pnt c = at(q.x, 0, q.z);
      bolts.push_back(cylAt(c.Translated(gp_Vec(g.n) * -anchorL), g.n, db / 2, anchorL + g.t + db));
      bolts.push_back(hexPrism(c.Translated(gp_Vec(g.n) * g.t), g.n, s, db * 1.6, db * 0.8));
    }
    // bolts through leg B and the arm: head on the far side, nut on the leg
    for (const AngleHole& q : g.hb) {
      const double db = std::max(4.0, q.d - 2);
      const gp_Pnt c = at(0, q.x, q.z), farEnd = c.Translated(gp_Vec(s) * (-2 * g.halfW));
      const gp_Dir back(-gp_Vec(s));
      bolts.push_back(hexPrism(farEnd, back, g.n, db * 1.6, db * 0.7));
      bolts.push_back(cylAt(farEnd, s, db / 2, 2 * g.halfW + g.t + db * 1.2));
      bolts.push_back(hexPrism(c.Translated(gp_Vec(s) * g.t), s, g.n, db * 1.6, db * 0.8));
      if (side == 0) drill.Append(cylAt(farEnd.Translated(gp_Vec(s) * -2), s, q.d / 2, 2 * g.halfW + 4));
    }
  }
  // the arm drilled for the bolts
  if (!drill.IsEmpty()) {
    BRepAlgoAPI_Cut op;
    TopTools_ListOfShape args;
    args.Append(out.a);
    op.SetArguments(args);
    op.SetTools(drill);
    op.Build();
    if (op.IsDone() && !op.HasErrors()) out.a = op.Shape();
  }
  out.b = compound(brackets);
  out.c = compound(bolts);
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
    TopoDS_Shape cyl = cylAt(c.Translated(gp_Vec(n) * -1), n, hole / 2, t + 2);
    BRepAlgoAPI_Cut op(pl, cyl);
    if (!op.HasErrors()) pl = op.Shape();
    if (f.p("bolts", 1) < 0.5) continue;
    double wt = std::max(3.0, 0.2 * bd), nh = 0.8 * bd, proj = 0.5 * bd;
    TopoDS_Shape rod = cylAt(c.Translated(gp_Vec(n) * -bl), n, bd / 2, bl + t + wt + nh + proj);
    TopoDS_Shape washer = cylAt(c.Translated(gp_Vec(n) * t), n, bd * 1.1, wt);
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
QStringList cornerKinds() {
  return {"เสามุมตัวเดียว", "เสาคู่ชนกันที่มุม (กระจกชนมุม)", "เสามุมตามแนวมุม กระจกชนมุม (corner post)"};
}

static QVector<QVector<double>> transomLines(const QString& t) {
  QVector<QVector<double>> out;
  for (const QString& part : t.split(';', Qt::SkipEmptyParts)) {
    QVector<double> v = nums(part);
    if (v.size() < 4 || std::abs(v[2] - v[0]) < 1) continue;
    if (v[2] < v[0]) {
      std::swap(v[0], v[2]);
      std::swap(v[1], v[3]);
    }
    out.push_back(v.mid(0, 4));
  }
  return out;
}

static QString transomText(const QVector<QVector<double>>& v) {
  QStringList parts;
  for (const auto& l : v)
    parts << QString("%1 %2 %3 %4").arg(l[0], 0, 'f', 1).arg(l[1], 0, 'f', 1).arg(l[2], 0, 'f', 1).arg(l[3], 0, 'f', 1);
  return parts.join("; ");
}

// a corner post between side P (ending at the corner) and side S (starting there): on the bisector, its front corner on
// the corner point; the transoms and glass of both sides end on it, the glass meets glass in front of it
QVector<double> bayWidths(double Le, double sp, int want, int lay, double last, double first) {
  QVector<double> w;
  sp = std::max(200.0, sp);
  const double minW = 100;
  auto equal = [&](int nb) {
    nb = std::max(1, nb);
    for (int k = 0; k < nb; ++k) w.push_back(Le / nb);
    return w;
  };
  if (Le < 1) return equal(1);
  // end bays of a set width (the first on the left, the last on the right): the rest between them divided as set
  const double f0 = first > 1 ? first : 0, f1 = last > 1 ? last : 0;
  const int nfix = (f0 > 0) + (f1 > 0);
  if (nfix && want != 1 && (want == 0 || want > nfix) && Le - f0 - f1 >= minW) {
    if (f0 > 0) w.push_back(f0);
    for (double x : bayWidths(Le - f0 - f1, sp, want > 0 ? want - nfix : 0, lay, 0, 0)) w.push_back(x);
    if (f1 > 0) w.push_back(f1);
    return w;
  }
  if (lay == 0) return equal(want >= 1 ? want : int(std::ceil(Le / sp - 1e-9)));
  // full bays of the spacing, the rest in the bays that vary: both ends, the first or the last
  int full = 0;
  double rest = 0;
  const int vary = lay == 1 ? 2 : 1;
  if (want >= vary + 1) {
    full = want - vary;
    rest = Le - full * sp;
    if (rest < vary * minW) return equal(want);
  } else {
    full = int(std::floor(Le / sp + 1e-9));
    rest = Le - full * sp;
    if (rest < 1) return equal(std::max(1, full));
    if (full == 0) return equal(1);
    // a sliver: one full bay goes with it (both ends: each end between half and one spacing)
    if (lay == 1 || rest < 0.25 * sp) --full, rest += sp;
  }
  if (lay == 1) {
    w.push_back(rest / 2);
    for (int k = 0; k < full; ++k) w.push_back(sp);
    w.push_back(rest / 2);
  } else if (lay == 2) {
    w.push_back(rest);
    for (int k = 0; k < full; ++k) w.push_back(sp);
  } else {
    for (int k = 0; k < full; ++k) w.push_back(sp);
    w.push_back(rest);
  }
  return w;
}

static void cornerPost(CwLayout& c, const Feature& f, const Model& m, CwSide& P, CwSide& S, double glassOut) {
  const gp_Dir Z = f.pl.n;
  gp_Vec bv = gp_Vec(S.n) + gp_Vec(P.n);
  S.pb = bv.Magnitude() > 1e-6 ? gp_Dir(bv) : S.n;
  S.px = gp_Dir(gp_Vec(S.pb).Crossed(gp_Vec(Z)));
  const double turnDeg = std::acos(std::clamp(gp_Vec(P.d).Dot(gp_Vec(S.d)), -1.0, 1.0)) * 180 / M_PI;
  S.cpSpec = !c.post.isEmpty() ? c.post
                               : QString("CPOST %1x%2x%3x%4").arg(QString::number(std::round(c.cpw)), QString::number(std::round(c.cpd)),
                                                                  QString::number(c.cpt), QString::number(std::round(turnDeg)));
  S.cpHalf = c.cpw / 2, S.cpDepth = c.cpd, S.cpTurn = turnDeg;
  {
    QVector<SkShape> l;
    QRectF b;
    if (section(S.cpSpec, m, &f, l, b) && b.width() > 1 && b.height() > 1) {
      const bool q = (int(std::lround(f.p("cprot") / 90.0)) % 2) != 0;
      S.cpHalf = (q ? b.height() : b.width()) / 2;
      S.cpDepth = q ? b.width() : b.height();
    }
  }
  // its front along each side's line, and how its side runs back from there (ds per mm into the building)
  const double ui = std::abs(gp_Vec(S.d).Dot(gp_Vec(S.px))), up = std::abs(gp_Vec(P.d).Dot(gp_Vec(S.px)));
  S.cp0 = ui > 0.05 ? S.cpHalf / ui : S.cpHalf;
  P.cp1 = up > 0.05 ? S.cpHalf / up : S.cpHalf;
  const double bi = gp_Vec(S.pb).Dot(gp_Vec(S.n)), bp = gp_Vec(S.pb).Dot(gp_Vec(P.n));
  S.cpSlope0 = bi > 0.05 ? gp_Vec(S.pb).Dot(gp_Vec(S.d)) / bi : 0;
  P.cpSlope1 = bp > 0.05 ? gp_Vec(S.pb).Dot(gp_Vec(P.d)) / bp : 0;
  // glass: the side before runs out to the outer corner, this side's glass meets the back of it with a joint
  const double dn = gp_Vec(S.d).Dot(gp_Vec(P.n)), nnp = gp_Vec(S.n).Dot(gp_Vec(P.n));
  if (S.convex0 && dn > 0.05) {
    double g0 = -1e18;
    for (double y : {-glassOut, -c.gy}) g0 = std::max(g0, (-c.gy - y * nnp) / dn);
    S.g0c = g0 + c.gc;
    P.g1c = P.L + glassOut * S.k0;
  } else {
    S.g0c = S.cp0 + c.gc;
    P.g1c = P.L - P.cp1 - c.gc;
  }
  S.hasG0 = P.hasG1 = true;
  // the bracket bolt: across the post where the bent plates from the two slab faces lie along its sides
  double sum = 0;
  int n = 0;
  for (int sg : {-1, 1}) {
    const double uo = sg * (S.cpHalf + c.bp);
    double vEnd = -1e18;
    for (const gp_Dir& nF : {S.n, P.n}) {
      const double bn = gp_Vec(S.pb).Dot(gp_Vec(nF));
      if (bn > 1e-6) vEnd = std::max(vEnd, (c.gs - gp_Vec(S.px).Dot(gp_Vec(nF)) * uo) / bn);
    }
    if (vEnd < -1e17) continue;
    const double vStart = std::min(vEnd - c.bb, S.cpDepth - (2 * c.bd + 30));
    const double a = std::max(vStart, S.cpHalf * std::abs(S.cpSlope0) + c.bd), b = std::min(vEnd, S.cpDepth - c.bd);
    sum += b > a ? (a + b) / 2 : S.cpDepth - 2 * c.bd;
    ++n;
  }
  S.cpBolt = n ? sum / n : S.cpDepth / 2;
}

// the width of a section across at depth y (outermost crossings of all its loops)
static double widthAt(const QVector<QVector<QPointF>>& polys, double y, double* lo = nullptr, double* hi = nullptr) {
  double a = 1e300, b = -1e300;
  for (const QVector<QPointF>& p : polys)
    for (int i = 0, j = p.size() - 1; i < p.size(); j = i++) {
      const QPointF& u = p[j];
      const QPointF& v = p[i];
      if (std::abs(u.y() - v.y()) < 1e-12) {
        if (std::abs(u.y() - y) < 1e-9) a = std::min({a, u.x(), v.x()}), b = std::max({b, u.x(), v.x()});
        continue;
      }
      if ((u.y() - y) * (v.y() - y) > 0) continue;
      const double x = u.x() + (v.x() - u.x()) * (y - u.y()) / (v.y() - u.y());
      a = std::min(a, x), b = std::max(b, x);
    }
  if (lo) *lo = a;
  if (hi) *hi = b;
  return b > a ? b - a : 0;
}

void shiftSec(CwSec& s, double dy) {
  if (std::abs(dy) < 1e-6) return;
  for (SkShape& sh : s.loops) sh = moved(sh, 0, dy);
  s.dy += dy;
  s.ty += dy;
}

void CwSec::turn(int q, bool flip) {
  // as turnFlip: x mirrored first, then turned a quarter (x, y) -> (-y, x) q times
  if (flip) mx[0] = -mx[0], mx[1] = -mx[1];
  q = ((q % 4) + 4) % 4;
  for (int k = 0; k < q; ++k) {
    const int a = mx[0], b = mx[1];
    mx[0] = -mx[2], mx[1] = -mx[3], mx[2] = a, mx[3] = b;
  }
}

QPointF CwSec::toRaw(const QPointF& p) const {
  // the map is a turn / mirror: its inverse is its transpose
  const double x = p.x() - tx, y = p.y() - ty;
  return {mx[0] * x + mx[2] * y, mx[1] * x + mx[3] * y};
}

// the points where a line across (y fixed) meets the section's outlines, in order
static QVector<double> crossings(const QVector<SkShape>& loops, double y) {
  QVector<double> xs;
  for (const SkShape& sh : loops) {
    const QVector<QPointF> p = skPoints(sh);
    for (int i = 0, j = p.size() - 1; i < p.size(); j = i++) {
      const QPointF& u = p[j];
      const QPointF& v = p[i];
      if ((u.y() > y) == (v.y() > y)) continue;
      xs << u.x() + (v.x() - u.x()) * (y - u.y()) / (v.y() - u.y());
    }
  }
  std::sort(xs.begin(), xs.end());
  return xs;
}

bool CwLayout::endNotch(const CwSec& s, bool topEnd, double sideSign, QRectF& r, bool* full, bool* bottomFace) const {
  if (unit || en <= 0 || (en == 2 && topEnd) || (en == 3 && !topEnd) || s.loops.isEmpty()) return false;
  QRectF bx;
  for (const SkShape& sh : s.loops)
    for (const QPointF& p : skPoints(sh)) bx = bx.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : bx.united(QRectF(p, QSizeF(1e-9, 1e-9)));
  const double ya = bx.top() + ena, yb = bx.bottom() - enb;
  if (yb - ya < 1) return false;
  // which face: the section's x runs down the bar when the wall's side is + (its x is -Z)
  const bool bottom = enf == 0 || (enf == 2 && !topEnd);
  const bool fromMax = bottom == (sideSign > 0);
  double h = enh;
  if (h <= 0) {
    // through that face's wall: from the face in to the wall's inner side, the middle of what is found across
    QVector<double> d;
    for (int k = 0; k < 9; ++k) {
      const QVector<double> xs = crossings(s.loops, ya + (k + 0.5) * (yb - ya) / 9);
      if (xs.size() < 2) continue;
      d << (fromMax ? bx.right() - xs[xs.size() - 2] : xs[1] - bx.left());
    }
    std::sort(d.begin(), d.end());
    h = d.isEmpty() ? 3 : d[d.size() / 2] + 0.5;
  }
  h = std::clamp(h, 0.5, bx.width());
  r = fromMax ? QRectF(QPointF(bx.right() - h, ya), QPointF(bx.right() + 1, yb)) : QRectF(QPointF(bx.left() - 1, ya), QPointF(bx.left() + h, yb));
  if (full) *full = enp == 1;
  if (bottomFace) *bottomFace = bottom;
  return true;
}

double CwLayout::trShift(double secNose, double own) const {
  const double a = talign && !unit && secNose > 0.5 && nose > 0.5 ? secNose - nose : 0;
  return a + toff + own;
}

bool cwSection(const QString& name, const Model& m, const Feature& f, double rot, bool flip, bool toGlass, bool detect, CwSec& out,
               QString* err) {
  out = CwSec();
  QVector<SkShape> l;
  QRectF b;
  if (!section(name, m, &f, l, b, err)) return false;
  auto boxOf = [](const QVector<SkShape>& ls) {
    QRectF nb;
    for (const SkShape& sh : ls)
      for (const QPointF& p : skPoints(sh)) nb = nb.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : nb.united(QRectF(p, QSizeF(1e-9, 1e-9)));
    return nb;
  };
  const int q = int(std::lround(rot / 90.0));
  if ((q % 4 != 0) || flip) {
    for (SkShape& sh : l) sh = turnFlip(sh, q, flip);
    b = boxOf(l);
    out.turn(q, flip);
  }
  // a nose: the part at the front (or back) narrower than the body, from its tip to where the section gets full width
  // (wF / wB: the nose's widest over the body's width - a real nose is narrow)
  auto noses = [&](const QVector<SkShape>& ls, const QRectF& bx, double& front, double& back, double* wF = nullptr, double* wB = nullptr) {
    front = back = 0;
    if (wF) *wF = 1;
    if (wB) *wB = 1;
    if (bx.height() <= 6 || bx.width() <= 1) return;
    QVector<QVector<QPointF>> ps;
    for (const SkShape& sh : ls) ps.push_back(skPoints(sh));
    const double W = bx.width(), full = 0.8 * W, H = bx.height();
    const int n = std::clamp(int(H / 0.25), 40, 2400);
    auto depth = [&](bool fr) {
      auto yAt = [&](double t) { return fr ? bx.top() + t : bx.bottom() - t; };
      double t0 = 0;
      for (int k = 0; k < n; ++k) {
        const double t = (k + 0.5) * H / n;
        if (widthAt(ps, yAt(t)) >= full) {
          double a = t0, c = t;  // narrow at a, full at c: find the step
          for (int it = 0; it < 30; ++it) {
            const double mid = (a + c) / 2;
            (widthAt(ps, yAt(mid)) >= full ? c : a) = mid;
          }
          return c;
        }
        t0 = t;
      }
      return 0.0;
    };
    auto widest = [&](bool fr, double d) {
      double w = 0;
      for (int k = 0; k < 40; ++k) w = std::max(w, widthAt(ps, fr ? bx.top() + (k + 0.5) * d / 40 : bx.bottom() - (k + 0.5) * d / 40));
      return w / W;
    };
    front = depth(true);
    back = depth(false);
    if (front > H * 0.6) front = 0;  // not a nose: a narrow profile all through
    if (back > H * 0.6) back = 0;
    if (wF && front > 0) *wF = widest(true, front);
    if (wB && back > 0) *wB = widest(false, back);
  };
  double dF = 0, dB = 0;
  if (detect && b.height() > 6 && b.width() > 1) {
    double wF = 1, wB = 1;
    noses(l, b, dF, dB, &wF, &wB);
    // the glass side found first: a profile drawn on its side (no narrow nose at its front or back, one at a side) is
    // turned a quarter, the way that puts its nose to the glass
    auto strong = [](double d, double w) { return d >= 3 && w <= 0.6; };
    if (toGlass && !strong(dF, wF) && !strong(dB, wB)) {
      int best = 0;
      double bF = 0, bB = 0;
      QVector<SkShape> bl;
      QRectF bb;
      for (int qq : {1, 3}) {
        QVector<SkShape> t = l;
        for (SkShape& sh : t) sh = turnFlip(sh, qq, false);
        const QRectF tb = boxOf(t);
        double f2 = 0, b2 = 0, w2f = 1, w2b = 1;
        noses(t, tb, f2, b2, &w2f, &w2b);
        const bool front = strong(f2, w2f) && f2 > b2 + 2;
        if (front || (!best && strong(b2, w2b) && b2 > f2 + 2)) best = qq, bF = f2, bB = b2, bl = t, bb = tb;
        if (front) break;
      }
      if (best) {
        l = bl, b = bb, dF = bF, dB = bB;
        out.quarter = best;
        out.turn(best, false);
      }
    }
    QVector<QVector<QPointF>> polys;
    for (const SkShape& sh : l) polys.push_back(skPoints(sh));
    if (toGlass && dB >= 3 && dB > dF + 2) {
      // drawn the other way round: turn it so its nose faces the glass
      for (SkShape& sh : l) sh = turnFlip(sh, 2, true);  // y -> -y
      b = boxOf(l);
      out.turn(2, true);
      std::swap(dF, dB);
      polys.clear();
      for (const SkShape& sh : l) polys.push_back(skPoints(sh));
      out.turned = true;
    }
    if (dF >= 3) {
      out.nose = dF;
      for (int k = 0; k < 40; ++k) out.noseW = std::max(out.noseW, widthAt(polys, b.top() + (k + 0.5) * dF / 40));
    }
  }
  const double dx = -b.center().x(), dy = -(b.top() + out.nose);
  for (const SkShape& sh : l) out.loops.push_back(moved(sh, dx, dy));
  out.tx = dx, out.ty = dy;
  out.w = b.width();
  out.d = b.height() - out.nose;
  return true;
}

CwLayout curtainLayout(const Feature& f, const Model& m) {
  CwLayout c;
  c.unit = f.p("sys") > 0.5;
  {
    // the sections as the wall sets them (turned / flipped), a nose drawn in the profile facing the glass
    const bool toGlass = f.p("nauto", 1) > 0.5;
    CwSec s;
    if (cwSection(f.s("m", c.unit ? "MUL 75x200x3" : "MUL 65x150x2.5"), m, f, f.p("mrot"), f.p("mflip") > 0.5, toGlass, !c.unit, s)) {
      c.wM = s.w;
      c.dM = s.d;
      c.noseM = s.nose;
      c.turnM = s.turned;
      c.quarterM = s.quarter;
      if (s.nose > 0) c.gb = s.noseW;  // the glass edge and the transoms' notch go by the nose drawn
    }
    c.wallT = f.s("t", "TR 65x100x2.2");
    if (cwSection(c.wallT, m, f, f.p("trot"), f.p("tflip") > 0.5, toGlass, !c.unit, s)) {
      c.wT = s.w;
      c.dT = s.d;
      c.noseT = s.nose;
      c.turnT = s.turned;
      c.quarterT = s.quarter;
    }
  }
  const double sp = std::max(200.0, f.p("sp", 1500)), fh = std::max(500.0, f.p("fh", 3500));
  c.H = std::max(300.0, f.h);
  c.gt = std::max(1.0, f.p("gt", 10));
  c.glass = GlassSpec::read(f.s("gls"), c.gt);
  c.gt = c.glass.total();
  for (const QString& part : f.s("gsp").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() < 5) continue;
    CwLayout::PaneGlass pg;
    pg.side = q[0].toInt(), pg.bay = q[1].toInt(), pg.org = q[2].toDouble();
    pg.g = GlassSpec::make(q[3].toInt(), q[4], q.value(5).toInt());
    c.paneGlass.push_back(pg);
  }
  c.ug = std::max(2.0, f.p("ug", 12));
  c.sillH = std::max(30.0, f.p("sh", 70));
  c.gutH = std::max(30.0, f.p("gh", 90));
  (void)fh;
  c.levels = curtainFloors(f);
  for (double z : nums(f.s("tr", "1200")))
    if (z > c.wT && z < c.H - c.wT) c.trs.push_back(z);
  std::sort(c.trs.begin(), c.trs.end());
  c.lines = transomLines(f.s("tl"));
  for (const QString& part : f.s("ng").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 3) c.noGlass.push_back({q[0].toDouble(), q[1].toDouble(), q[2].toDouble()});
  }
  for (const QString& part : f.s("sm").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 3) c.subs.push_back({q[0].toInt(), q[1].toDouble(), q[2].toDouble(), q.size() >= 4 ? std::max(q[2].toDouble(), q[3].toDouble()) : q[2].toDouble()});
  }
  for (const QString& part : f.s("to").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() < 4) continue;
    CwLayout::TrChange ch;
    ch.side = q[0].trimmed().toInt();
    ch.bay = q[1].trimmed().toInt();
    ch.z0 = q[2].trimmed().toDouble();
    ch.z1 = q[3].trimmed().toDouble();
    ch.prof = q.size() > 4 ? q[4].trimmed() : QString();
    if (q.size() > 8) {
      ch.opt.rot = q[5].trimmed().toDouble();
      ch.opt.flip = q[6].trimmed().toInt() != 0;
      ch.opt.gl = std::clamp(q[7].trimmed().toInt(), 0, 2);
      ch.opt.bite = std::max(0.0, q[8].trimmed().toDouble());
      if (q.size() > 9) ch.opt.off = std::clamp(q[9].trimmed().toDouble(), -500.0, 500.0);
    }
    c.changes.push_back(ch);
    const QString name = ch.prof.isEmpty() ? c.wallT : ch.prof;
    const QString key = CwLayout::trKey(name, ch.opt.rot, ch.opt.flip);
    if (ch.prof != "-" && !c.trSecs.contains(key)) {
      CwSec s;
      CwLayout::TrSec t;
      t.half = c.wT / 2;
      if (cwSection(name, m, f, f.p("trot") + ch.opt.rot, (f.p("tflip") > 0.5) != ch.opt.flip, f.p("nauto", 1) > 0.5, !c.unit, s)) {
        t.half = s.w / 2;
        t.noseW = s.nose > 0 ? s.noseW : 0;
      }
      c.trSecs[key] = t;
    }
  }
  for (const QString& part : f.s("vent").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() < 12) continue;
    CwLayout::Vent v;
    v.side = q[0].trimmed().toInt();
    v.bay = q[1].trimmed().toInt();
    v.z = q[2].trimmed().toDouble();
    v.kind = std::clamp(q[3].trimmed().toInt(), 1, 6);
    v.rep = std::clamp(q[4].trimmed().toInt(), 0, 3);
    v.open = std::clamp(q[5].trimmed().toDouble(), 0.0, 80.0);
    v.fs = q[6].trimmed(), v.ft = q[7].trimmed(), v.fb = q[8].trimmed();
    v.ss = q[9].trimmed(), v.st = q[10].trimmed(), v.sb = q[11].trimmed();
    if (q.size() > 12) v.hw = std::clamp(q[12].trimmed().toInt(), 0, 1);
    if (q.size() > 13) v.fam = q[13].trimmed();
    if (q.size() > 19) {
      v.al = std::clamp(q[14].trimmed().toInt(), 0, 2);
      v.joint = std::clamp(q[15].trimmed().toInt(), 0, 3);
      v.gap = std::clamp(q[16].trimmed().toDouble(), 0.0, 50.0);
      v.gls = q[17].trimmed().replace('/', '|');
      v.glz = std::clamp(q[18].trimmed().toInt(), 0, 1);
      v.hd = std::clamp(q[19].trimmed().toInt(), 0, 4);
    }
    if (v.door()) v.fb = v.fs;  // no bottom frame: keep a real section there
    c.vents.push_back(v);
    for (const QString& sp : {v.fs, v.ft, v.fb, v.ss, v.st, v.sb}) {
      if (c.secSize.contains(sp)) continue;
      QVector<SkShape> l;
      QRectF b;
      c.secSize[sp] = section(sp, m, &f, l, b) ? b.size() : QSizeF(45, 100);
    }
  }
  c.corner = std::clamp(int(std::lround(f.p("corner", 0))), 0, 2);
  c.post = f.s("cp").trimmed();
  c.cpw = std::max(20.0, f.p("cpw", c.wM));
  c.cpd = std::max(40.0, f.p("cpd", c.dM));
  c.cpt = std::clamp(f.p("cpt", 3), 1.0, 12.0);
  c.cpMitre = f.p("cpj", 0) < 0.5;
  if (!c.unit) {
    c.me0 = std::max(0.0, f.p("me0", 0));
    c.me1 = std::max(0.0, f.p("me1", 0));
    for (const QString& part : f.s("mend").split(';', Qt::SkipEmptyParts)) {
      const QStringList q = part.split('|');
      if (q.size() < 4) continue;
      CwLayout::MEnd e;
      e.side = q[0].toInt();
      e.x = q[1].toDouble();
      e.lo = q[2] == "-" ? NAN : q[2].toDouble();
      e.hi = q[3] == "-" ? NAN : q[3].toDouble();
      c.mends.push_back(e);
    }
  }
  c.gy = f.p("gy", 15);
  c.gc = std::max(0.0, f.p("gc", 6));
  if (c.noseM <= 0) c.gb = std::max(0.0, f.p("gb", 12));
  c.sty = std::clamp(int(std::lround(f.p("sty", 0))), 0, 1);
  c.notch = f.p("notch", c.sty == 0 ? 1 : 0) > 0.5;
  c.ppW = std::max(c.gb + 10, f.p("ppw", 50));
  c.ppT = std::clamp(f.p("ppt", 3), 1.0, 20.0);
  c.capD = std::clamp(f.p("capd", 15), 3.0, 200.0);
  c.gk = std::clamp(f.p("gk", 3), 0.0, 30.0);
  // the nose: up to the glass's back (four-sided), through the joint to the pressure plate (cover)
  // (a mullion with its own nose: the transoms without one get one as deep)
  c.nose = c.unit || c.gb < 1 ? 0 : c.noseM > 0 ? c.noseM : c.sty == 1 ? c.gy + c.gt + c.gk : std::max(0.0, c.gy);
  // the transoms in / out: their glass face (own nose's tip) on the mullions' (auto), then moved by hand
  c.en = std::clamp(int(std::lround(f.p("en", 0))), 0, 3);
  c.enf = std::clamp(int(std::lround(f.p("enf", 0))), 0, 2);
  c.enp = std::clamp(int(std::lround(f.p("enp", 0))), 0, 1);
  c.ena = std::max(0.0, f.p("ena", 11));
  c.enb = std::max(0.0, f.p("enb", 16));
  c.enl = std::max(1.0, f.p("enl", 90));
  c.enh = std::max(0.0, f.p("enh", 0));
  c.talign = f.p("talign", 1) > 0.5;
  c.toff = std::clamp(f.p("toff", 0), -500.0, 500.0);
  c.dyT = c.trShift(c.noseT, 0);
  c.gs = f.p("gs", c.unit ? 250 : 200);
  c.ba = std::max(30.0, f.p("ba", 100));
  c.bt = std::clamp(f.p("bt", 8), 2.0, 40.0);
  c.bh = std::max(40.0, f.p("bh", 150));
  c.bo = std::max(10.0, f.p("bo", 85));
  c.bd = std::clamp(f.p("bd", 12), 4.0, 48.0);
  c.bb = std::max({f.p("bb", 120), c.bo + c.bd, c.bt + 10});
  c.bp = std::max(0.0, f.p("bp", 2));
  c.bae = std::clamp(f.p("bae", 60), c.bt + 5, c.ba - 5);
  c.bad = std::clamp(f.p("bad", 10), 4.0, 40.0);
  c.bsl = std::max(0.0, f.p("bsl", 30));
  c.bsa = std::max(0.0, f.p("bsa", 0));
  c.bz = f.p("bz", -25);
  c.bn = std::clamp(int(std::lround(f.p("bn", 1))), 1, 4);
  c.bnt = std::clamp(int(std::lround(f.p("bnt", 1))), 1, 4);
  c.bnp = std::clamp(f.p("bnp", 70), 20.0, 500.0);
  c.bpose = f.p("bpose", 0) > 0.5 ? 1 : 0;
  c.bly = std::clamp(f.p("bly", 120), 40.0, 2000.0);
  c.bdy = std::clamp(f.p("bdy", 0), -2000.0, 2000.0);
  // each floor's bracket and one at the top: its top bz from the floor (the beam / slab face), kept on the mullion
  // the top one mirrors the bottom: on the mullion's extension over the head when it has one, else under the head
  for (double zl : c.levels) {
    double z0 = zl + c.bz - c.bh;
    z0 = std::max(z0, -c.me0);
    z0 = std::min(z0, c.H + c.me1 - c.bh);
    c.brkZ.push_back(z0);
    c.brkF.push_back(zl);
    c.brkKind.push_back(c.brkKind.isEmpty() ? 0 : 1);
  }
  if (!c.unit && (c.levels.isEmpty() || c.H - c.levels.last() > 2 * c.bh)) {
    c.brkZ.push_back(std::max(-c.me0, std::min(c.H - c.bz, c.H + c.me1 - c.bh)));
    c.brkF.push_back(c.H);
    c.brkKind.push_back(2);
  }
  // rows added by hand (a beam between the floors): heights from the wall's foot, each like a floor's
  for (double zl : nums(f.s("bxz"))) {
    if (zl < -c.me0 - 1 || zl > c.H + c.me1 + 1) continue;
    c.brkZ.push_back(std::clamp(zl + c.bz - c.bh, -c.me0, c.H + c.me1 - c.bh));
    c.brkF.push_back(zl);
    c.brkKind.push_back(3);
  }
  for (const QString& part : f.s("brk").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() < 6) continue;
    CwLayout::BrkSet b;
    b.side = q[0].trimmed().toInt(), b.k = q[1].trimmed().toInt(), b.lv = q[2].trimmed().toInt();
    b.left = q[3].trimmed().toInt(), b.right = q[4].trimmed().toInt(), b.dz = q[5].trimmed().toDouble();
    if (q.size() >= 7) b.pose = q[6].trimmed().toInt();
    if (q.size() >= 14) {
      b.ba = q[7].trimmed().toDouble(), b.bb = q[8].trimmed().toDouble(), b.bt = q[9].trimmed().toDouble(), b.bh = q[10].trimmed().toDouble();
      b.na = q[11].trimmed().toInt(), b.nt = q[12].trimmed().toInt(), b.dir = q[13].trimmed().toInt();
    }
    if (q.size() >= 17) b.slide = q[16].toDouble();
    if (q.size() >= 16) b.dy = q[14].trimmed().toDouble(), b.ly = q[15].trimmed().toDouble();
    c.brkSets.push_back(b);
  }
  const double side = f.p("side", 1) >= 0 ? 1 : -1;
  const gp_Dir Z = f.pl.n;
  const int np = f.pts.size();
  auto dir2 = [&](int i) {
    QPointF v = f.pts[i + 1] - f.pts[i];
    const double l = std::hypot(v.x(), v.y());
    return l > 1e-9 ? v / l : QPointF(1, 0);
  };
  // the turn at a corner: tan of half its angle, and whether the corner points out of the building
  auto turn = [&](int v, bool& convex) {
    const QPointF a = dir2(v - 1), b = dir2(v);
    const double cr = a.x() * b.y() - a.y() * b.x(), dt = a.x() * b.x() + a.y() * b.y();
    convex = cr * side > 0;
    return std::tan(std::min(std::atan2(std::abs(cr), dt), 170 * M_PI / 180) / 2);
  };
  const double glassOut = c.gy + c.gt;  // the glass's outer face in front of the mullion line
  double run = 0;
  for (int i = 0; i + 1 < np; ++i) {
    CwSide S;
    const gp_Pnt A = f.pl.at(f.pts[i].x(), f.pts[i].y()), B = f.pl.at(f.pts[i + 1].x(), f.pts[i + 1].y());
    S.A = A;
    S.L = A.Distance(B);
    S.s = run;
    run += S.L;
    if (S.L < 1) {
      c.sides.push_back(S);
      continue;
    }
    S.d = gp_Dir(gp_Vec(A, B));
    S.n = gp_Dir(gp_Vec(Z).Crossed(gp_Vec(S.d)) * side);
    S.c0 = i > 0;
    S.c1 = i + 2 < np;
    double S0 = 0, S1 = 0;
    if (S.c0) {
      S.k0 = turn(i, S.convex0);
      S0 = c.corner == 1 ? c.wM / 2 + c.dM * S.k0 : 0;
    }
    if (S.c1) {
      S.k1 = turn(i + 1, S.convex1);
      S1 = c.corner == 1 ? c.wM / 2 : 0;
    }
    if (S.c0 && c.corner == 2 && !c.sides.isEmpty() && c.sides.back().L >= 1) cornerPost(c, f, m, c.sides.back(), S, glassOut);
    if (S.L - S0 - S1 < 100) S0 = S1 = 0;
    const double Le = S.L - S0 - S1;
    // bays: this side's own spacing / number / way of dividing, else the wall's
    const QString si = QString::number(i);
    const double spi = f.p("sp." + si, 0) >= 200 ? f.p("sp." + si) : sp;
    const int want = std::max(0, int(std::lround(f.p("nb." + si, -1) >= 0 ? f.p("nb." + si) : f.p("nb", 0))));
    const int lay = std::clamp(int(std::lround(f.p("lay." + si, -1) >= 0 ? f.p("lay." + si) : f.p("lay", 0))), 0, 3);
    S.pos.push_back(S0);
    for (double w : bayWidths(Le, spi, want, lay, f.p("last." + si, f.p("last", 0)), f.p("first." + si, f.p("first", 0))))
      S.pos.push_back(S.pos.last() + w);
    S.pos.last() = S0 + Le;
    // mullions added by hand (a bay split in two) and taken out (two bays made one), s from the side's start
    for (const QString& part : f.s("ma").split(';', Qt::SkipEmptyParts)) {
      const QStringList q = part.split('|');
      if (q.size() < 2 || q[0].toInt() != i) continue;
      const double x = q[1].toDouble();
      if (x <= S.pos.first() + c.wM + 20 || x >= S.pos.last() - c.wM - 20) continue;
      bool hit = false;
      for (double p : S.pos) hit = hit || std::abs(p - x) < c.wM + 20;
      if (!hit) S.pos.insert(std::upper_bound(S.pos.begin(), S.pos.end(), x), x);
    }
    for (const QString& part : f.s("mx").split(';', Qt::SkipEmptyParts)) {
      const QStringList q = part.split('|');
      if (q.size() < 2 || q[0].toInt() != i) continue;
      const double x = q[1].toDouble();
      for (int k = S.pos.size() - 2; k >= 1; --k)
        if (std::abs(S.pos[k] - x) < 3) S.pos.remove(k);
    }
    S.mull.fill(true, S.pos.size());
    if (S.c0 && c.corner != 1) S.mull[0] = false;                 // made by the side before, or a corner post
    if (S.c1 && c.corner == 2) S.mull[S.pos.size() - 1] = false;  // the corner post holds the glass
    c.sides.push_back(S);
  }
  return c;
}

double CwLayout::transomFrom(const CwSide& S, int k) const {
  const double s0 = S.pos[k];
  if (k == 0 && S.c0 && corner == 2) return S.cp0;
  if (k == 0 && S.c0 && corner == 0 && S.convex0) {
    // the side before ends on one mullion at the corner: it stands across the start of this side
    const double th = 2 * std::atan(S.k0);
    return s0 + std::max(wM / 2, wM / 2 * std::abs(std::cos(th)) + dM * std::sin(th));
  }
  return s0 + wM / 2;
}

double CwLayout::noseFrom(const CwSide& S, int k) const {
  const double m0 = transomFrom(S, k);
  if (unit || !notch || (k == 0 && S.c0 && corner != 1)) return m0;
  return std::min(m0, S.pos[k] + gb / 2);
}

double CwLayout::noseTo(const CwSide& S, int k) const {
  const double m1 = transomTo(S, k);
  if (unit || !notch || (k + 2 == S.pos.size() && S.c1 && corner != 1)) return m1;
  return std::max(m1, S.pos[k + 1] - gb / 2);
}

bool CwLayout::mitreReach(int side, int k, bool start, double ylo, double yhi, double& s, double* ang) const {
  if (corner != 2 || !cpMitre || unit || side < 0 || side >= sides.size()) return false;
  const CwSide& S = sides[side];
  if (S.pos.size() < 2) return false;
  // the side whose start holds the post, and where that is along this side
  if (start ? (k != 0 || !S.c0) : (k + 2 != S.pos.size() || !S.c1 || side + 1 >= sides.size())) return false;
  const CwSide& Q = start ? S : sides[side + 1];
  if (Q.cpSpec.isEmpty()) return false;
  const double L0 = start ? 0 : S.L;
  // the corner line: through the corner point along the bisector (square to the post's width)
  const double dp = gp_Vec(S.d).Dot(gp_Vec(Q.px)), np = gp_Vec(S.n).Dot(gp_Vec(Q.px));
  if (std::abs(dp) < 0.05) return false;
  const double a = L0 - ylo * np / dp, b = L0 - yhi * np / dp;
  s = start ? std::min(a, b) : std::max(a, b);
  if (ang) *ang = 90 - std::atan(std::abs(np / dp)) * 180 / M_PI;
  return true;
}

double CwLayout::transomTo(const CwSide& S, int k) const {
  const double s1 = S.pos[k + 1];
  return k + 2 == S.pos.size() && S.c1 && corner == 2 ? S.L - S.cp1 : s1 - wM / 2;
}

const CwLayout::MEnd* CwLayout::mendAt(int side, int k) const {
  if (side < 0 || side >= sides.size() || k < 0 || k >= sides[side].pos.size()) return nullptr;
  for (const MEnd& e : mends)
    if (e.side == side && std::abs(e.x - sides[side].pos[k]) < 3) return &e;
  return nullptr;
}
double CwLayout::mullLo(int side, int k) const {
  const MEnd* e = mendAt(side, k);
  return e && !std::isnan(e->lo) ? e->lo : -me0;
}
double CwLayout::mullHi(int side, int k) const {
  const MEnd* e = mendAt(side, k);
  return e && !std::isnan(e->hi) ? e->hi : H + me1;
}

QVector<CwLayout::Brk> CwLayout::bracketsAt(int side, int k) const {
  QVector<Brk> out;
  if (unit || side < 0 || side >= sides.size()) return out;
  const CwSide& S = sides[side];
  if (k < 0 || k >= S.pos.size()) return out;
  const bool post = corner == 2 && k == 0 && S.c0;
  if (!post && !S.mull[k]) return out;
  // the members meeting the line there: transoms (at their height on this line), a little room kept clear
  QVector<QPair<double, double>> busy;
  auto take = [&](int sd, int bay, bool right) {
    for (const CwCut& cu : cuts(sd, bay, -1)) {
      const double z = right ? cu.zR : cu.zL;
      busy.push_back({z - cu.half - 5, z + cu.half + 5});
    }
  };
  if (k > 0) take(side, k - 1, true);
  else if (post && side > 0 && sides[side - 1].pos.size() >= 2) take(side - 1, sides[side - 1].pos.size() - 2, true);
  if (k + 1 < S.pos.size()) take(side, k, false);
  // the changes by hand that reach this line, the widest first (the most particular one wins)
  QVector<const BrkSet*> sets;
  for (const BrkSet& o : brkSets)
    if ((o.side < 0 || o.side == side) && (o.k < 0 || o.k == k)) sets.push_back(&o);
  std::stable_sort(sets.begin(), sets.end(), [](const BrkSet* a, const BrkSet* b) { return a->specific() < b->specific(); });
  for (int lv = 0; lv < brkZ.size(); ++lv) {
    Brk b;
    b.lv = lv;
    b.kind = lv < brkKind.size() ? brkKind[lv] : 1;
    // the end mullion of a straight run: only the angle on the inside
    b.left = !(k == 0 && !S.c0);
    b.right = !(k + 1 == S.pos.size() && !S.c1);
    // a corner mullion: a lying angle would run into the next side's transoms, so it stands unless set by hand; a
    // corner post lies as the wall does (plain angles either side of it)
    const bool atCorner = (k == 0 && S.c0) || (k + 1 == S.pos.size() && S.c1);
    int pose = atCorner && !post ? 0 : bpose, dir = -1;
    double dz = 0, dyHand = 0, lyHand = -1;
    bool bbSet = false;
    b.ba = ba, b.bb = bb, b.bt = bt, b.bh = bh, b.na = bn, b.nt = bnt;
    for (const BrkSet* o : sets) {
      if (!o->covers(side, k, lv, b.kind)) continue;
      if (o->left >= 0) b.left = o->left > 0;
      if (o->right >= 0) b.right = o->right > 0;
      if (o->pose >= 0) pose = o->pose;
      if (o->dir >= 0) dir = o->dir;
      if (o->ba > 0) b.ba = o->ba;
      if (o->bb > 0) b.bb = o->bb;
      if (o->bt > 0) b.bt = o->bt;
      if (o->bh > 0) b.bh = o->bh;
      if (o->na > 0) b.na = o->na;
      if (o->nt > 0) b.nt = o->nt;
      if (o->ly > 0) lyHand = o->ly;
      bbSet = bbSet || o->bb > 0;
      dz += o->dz;
      dyHand += o->dy;
      b.slide += o->slide;
    }
    b.bt = std::clamp(b.bt, 2.0, 40.0);
    b.ba = std::max({30.0, b.ba, b.bt + 10});
    b.bh = std::max(40.0, b.bh);
    b.bb = std::max({b.bb, bo + bd, b.bt + 10});
    b.na = std::clamp(b.na, 1, 6), b.nt = std::clamp(b.nt, 1, 4);
    const double h = b.bh;
    const double mLo = post ? -me0 : mullLo(side, k), mHi = post ? H + me1 : mullHi(side, k);
    const double lo = mLo, hi = std::max(lo, mHi - h);
    auto clear = [&](double z) {
      for (const auto& r : busy)
        if (z < r.second && z + h > r.first) return false;
      return true;
    };
    // where it is wanted: hung under the floor level (its top bz from it), or standing up over it; the top one
    // mirrors the bottom (over the head on the mullions' extension)
    const double zl = lv < brkF.size() ? brkF[lv] : 0;
    double want = dir == 0 ? zl + bz - h : dir == 1 ? zl - bz : b.kind == 2 ? brkZ[lv] : brkZ[lv] + bh - h;
    // a mullion cut short (set by hand): the brackets of the levels it no longer reaches go
    if (!post && mendAt(side, k) && (want + h < mLo - 50 || want > mHi + 50)) continue;
    want = std::clamp(want, lo, hi);
    double best = want;
    if (!clear(want)) {
      double bd = 1e18;
      QVector<double> cand;
      for (const auto& r : busy) cand << r.second << r.first - h;
      for (double z : cand) {
        if (z < lo - 1e-6 || z > hi + 1e-6 || !clear(z)) continue;
        if (std::abs(z - want) < bd) bd = std::abs(z - want), best = z;
      }
    }
    b.z0 = std::clamp(best, lo, hi);
    b.moved = std::abs(b.z0 - want) > 0.5;
    b.z0 += dz;
    b.zb = b.z0 + h / 2;
    b.zMin = b.z0, b.zMax = b.z0 + h;
    b.dy = bdy + dyHand;
    // the member clamped: the mullion's body from the wall line back, or a corner post's straight sides along its
    // bisector; a bolt through it needs the clamping leg over it by ov at least
    const double mF = post ? std::max(0.0, S.cpHalf * std::abs(S.cpSlope0)) : 0.0, mB = post ? S.cpDepth : dM;
    const double ov = std::min(std::max(40.0, 2 * bd + 16), 0.8 * std::max(1.0, mB - mF));
    // the bolts one behind the other from `want`, kept in lo..hi (the leg over the member) when they fit
    auto boltsAlong = [&](double want, double lo, double hi, double zc) {
      b.bolts.clear();
      double py = b.nt > 1 ? bnp : 0;
      if (lo > hi) {
        b.miss = true;
      } else {
        if (b.nt > 1) py = std::min(bnp, (hi - lo) / (b.nt - 1));
        want = std::clamp(want, lo, std::max(lo, hi - (b.nt - 1) * py));
      }
      b.yb = want;
      for (int q = 0; q < b.nt; ++q) b.bolts.push_back(QPointF(want + q * py, zc));
    };
    if (post) {
      b.yb = S.cpBolt;  // the bent plates: one bolt line across the post
    } else {
      // the clamping leg from the slab / beam face out over the mullion (longer when it would not reach it, unless its
      // size was set by hand); moved in / out: the leg longer / shorter, the bolt along its slot
      if (!bbSet) b.bb = std::max(b.bb, gs - mB + ov);
      b.bb = std::max({b.bt + 10, 30.0, b.bb + b.dy});
      double yb = boltY() - b.dy;
      const double lo = std::max(gs - b.bb + bd / 2 + 8, mF + bd / 2 + 4), hi = std::min(gs - b.bt - bd / 2 - 4, mB - bd / 2 - 4);
      if (lo <= hi) yb = std::clamp(yb, lo, hi);
      else b.miss = true;
      b.yb = yb;
    }
    if (pose != 1 && std::abs(b.slide) > 1e-6) {
      b.yb -= b.slide;
      if (b.yb < mF + bd/2 + 4 || b.yb > mB - bd/2 - 4) b.miss = true;
    }
    // its through bolts along the clamping leg, about its middle
    const double pz = b.nt > 1 ? std::min(bnp, (h - 40) / (b.nt - 1)) : 0;
    for (int q = 0; q < b.nt; ++q) b.bolts.push_back(QPointF(b.yb, b.zb + (q - (b.nt - 1) / 2.0) * pz));
    // lying on the slab top: where the slab is, not moved off the transoms
    if (pose == 1 && lv < brkF.size() && (!post || side > 0)) {
      b.lying = true;
      b.zf = brkF[lv] + dz;
      b.down = dir >= 0 ? dir == 0 : lv + 1 == brkF.size() && brkF[lv] >= H - 1 && me1 < b.bb + 10;  // the head: hung under it
      b.moved = false;
      b.miss = false;
      const double sg = b.down ? -1 : 1;
      b.zb = b.zf + sg * (b.bt + (b.bb - b.bt) / 2);
      b.zMin = std::min(b.zf, b.zf + sg * b.bb), b.zMax = std::max(b.zf, b.zf + sg * b.bb);
      const double len = lyHand > 0 ? lyHand : bly;
      double want = 0;
      if (!post) {
        // from in front of the slab edge over the mullion: behind the transoms when a bolt through the mullion still
        // fits there, else over the mullion's back part (a transom at that height would meet it: told)
        double yF = lyFront();
        if (yF > mB - ov) yF = std::max(2.0, mB - ov);
        b.ySlab = gs;
        b.yF = yF - b.dy, b.yB = gs + len - b.dy;
        want = std::max(boltY(), yF + bd / 2 + 10) - b.dy;
        for (const auto& r : busy)
          if (b.zMin < r.second && b.zMax > r.first && b.yF < dT - 1) b.hitsTr = true;
      } else {
        // a corner post: a plain angle either side of it along the bisector, its flat leg on the slab behind both
        // slab edges, a bolt across the post
        const CwSide& P = sides[side - 1];
        double vS = -1e18;
        for (int sgn : {-1, 1}) {
          const double u0 = sgn * (S.cpHalf + bp);
          for (double u : {u0, u0 + sgn * b.ba})
            for (const gp_Dir& nF : {S.n, P.n}) {
              const double bn = gp_Vec(S.pb).Dot(gp_Vec(nF));
              if (bn > 1e-6) vS = std::max(vS, (gs - gp_Vec(S.px).Dot(gp_Vec(nF)) * u) / bn);
            }
        }
        if (vS < -1e17) vS = mB + 50;
        // over the back of the post only (its flat leg reaching out sideways stays as far from the glass as it can)
        const double vF = std::max(mF + 2, mB - ov);
        b.ySlab = vS;
        b.yF = vF - b.dy, b.yB = std::max(vS, vF) + len - b.dy;
        want = (std::max(b.yF, mF) + std::min(b.yB, mB)) / 2;
        // its flat leg's front corners in front of the transoms of either side (or of the glass) at that height: told
        bool tooClose = false;
        for (int sgn : {-1, 1}) {
          const double u0 = sgn * (S.cpHalf + bp);
          for (double u : {u0, u0 + sgn * b.ba})
            for (const gp_Dir& nF : {S.n, P.n})
              tooClose = tooClose || gp_Vec(S.px).Dot(gp_Vec(nF)) * u + gp_Vec(S.pb).Dot(gp_Vec(nF)) * b.yF < dT + 3;
        }
        for (const auto& r : busy)
          if (tooClose && b.zMin < r.second && b.zMax > r.first) b.hitsTr = true;
      }
      // the bolts one behind the other, into the building, through the member where the leg is over it
      boltsAlong(want, std::max(b.yF, mF) + bd / 2 + 8, std::min(b.yB, mB) - bd / 2 - 8, b.zb);
    }
    out.push_back(b);
  }
  return out;
}

void curtainSetBracket(Feature& f, const CwLayout::BrkSet& b) {
  QStringList keep;
  for (const QString& part : f.s("brk").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 3 && q[0].trimmed().toInt() == b.side && q[1].trimmed().toInt() == b.k && q[2].trimmed().toInt() == b.lv) continue;
    keep << part;
  }
  if (b.any())
    keep << QString("%1|%2|%3|%4|%5|%6|%7|%8|%9|%10|%11|%12|%13|%14")
                    .arg(b.side).arg(b.k).arg(b.lv).arg(b.left).arg(b.right).arg(b.dz, 0, 'f', 1).arg(b.pose)
                    .arg(b.ba, 0, 'f', 1).arg(b.bb, 0, 'f', 1).arg(b.bt, 0, 'f', 1).arg(b.bh, 0, 'f', 1).arg(b.na).arg(b.nt).arg(b.dir) +
                QString("|%1|%2").arg(b.dy, 0, 'f', 1).arg(b.ly, 0, 'f', 1) + QString("|%1").arg(b.slide, 0, 'f', 1);
  if (keep.isEmpty()) f.S.remove("brk");
  else f.S["brk"] = keep.join(";");
}

TopoDS_Shape curtainBracketBox(const Feature& f, const Model& m, int side, int k, int lv, int sd) {
  const CwLayout c = curtainLayout(f, m);
  if (side < 0 || side >= c.sides.size()) return TopoDS_Shape();
  const CwSide& S = c.sides[side];
  if (k < 0 || k >= S.pos.size()) return TopoDS_Shape();
  const QVector<CwLayout::Brk> bs = c.bracketsAt(side, k);
  if (lv < 0 || lv >= bs.size()) return TopoDS_Shape();
  const gp_Dir Z = f.pl.n;
  const double z0 = bs[lv].z0 - 4, h = bs[lv].bh + 8;
  if (c.corner == 2 && k == 0 && S.c0) {
    if (bs[lv].lying) {
      // the angle along the post's side: its flat leg out from it on the slab
      const CwLayout::Brk& b = bs[lv];
      const double u0 = sd * (S.cpHalf + c.bp - 4), u1 = u0 + sd * (b.ba + 8);
      const gp_Pnt o = S.A.Translated(gp_Vec(S.px) * std::min(u0, u1) + gp_Vec(S.pb) * (b.yF - 4) + gp_Vec(Z) * (b.zMin - 4));
      return block(o, S.px, S.pb, Z, std::abs(u1 - u0), b.yB - b.yF + 8, b.zMax - b.zMin + 8);
    }
    // the plate's leg along the post's side, its leg on the face
    const double u0 = sd * (S.cpHalf + c.bp), u1 = u0 + sd * (c.bt + 8);
    const gp_Pnt o = S.A.Translated(gp_Vec(S.px) * std::min(u0, u1) + gp_Vec(S.pb) * (S.cpBolt - bs[lv].slide - bs[lv].bb / 2) + gp_Vec(Z) * z0);
    return block(o, S.px, S.pb, Z, std::abs(u1 - u0), bs[lv].bb, h);
  }
  const double a = S.pos[k] + sd * (c.wM / 2 + c.bp - 4), b = a + sd * (bs[lv].ba + 8);
  if (bs[lv].lying) {
    const double y0 = bs[lv].yF - 4, y1 = bs[lv].yB + 4;
    const gp_Pnt o = S.A.Translated(gp_Vec(S.d) * std::min(a, b) + gp_Vec(S.n) * y0 + gp_Vec(Z) * (bs[lv].zMin - 4));
    return block(o, S.d, S.n, Z, std::abs(b - a), y1 - y0, bs[lv].zMax - bs[lv].zMin + 8);
  }
  const gp_Pnt o = S.A.Translated(gp_Vec(S.d) * std::min(a, b) + gp_Vec(S.n) * (c.gs - bs[lv].slide - bs[lv].bb - 4) + gp_Vec(Z) * z0);  // standing
  return block(o, S.d, S.n, Z, std::abs(b - a), bs[lv].bb + bs[lv].bt + 8, h);
}

bool curtainBracketAt(const Feature& f, const Model& m, double s, double z, int& side, int& k, int& lv, bool& leftOne) {
  const CwLayout c = curtainLayout(f, m);
  double best = 1e18;
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    for (int q = 0; q < S.pos.size(); ++q) {
      const double ds = s - (S.s + S.pos[q]);
      if (std::abs(ds) > c.wM / 2 + c.bp + c.ba + 150) continue;
      for (const CwLayout::Brk& b : c.bracketsAt(i, q)) {
        const double dz = z < b.zMin ? b.zMin - z : z > b.zMax ? z - b.zMax : 0;
        const double d = std::abs(ds) + 2 * dz;
        if (d < best) best = d, side = i, k = q, lv = b.lv, leftOne = ds < 0;
      }
    }
  }
  return best < 1e17;
}

int CwLayout::mullions() const {
  int n = 0;
  for (const CwSide& S : sides)
    for (bool b : S.mull) n += b ? 1 : 0;
  return n;
}

int CwLayout::posts() const {
  if (corner != 2) return 0;
  int n = 0;
  for (const CwSide& S : sides) n += S.c0 && !S.pos.isEmpty() ? 1 : 0;
  return n;
}

QVector<double> CwLayout::subsIn(int side, int bay, double org) const {
  QVector<double> out;
  if (side < 0 || side >= sides.size()) return out;
  const CwSide& S = sides[side];
  if (bay < 0 || bay + 1 >= S.pos.size()) return out;
  for (const SubM& q : subs)
    if (q.side == side && org > q.org - 1 && org < q.top + 1 && q.s > S.pos[bay] + wM / 2 + 20 && q.s < S.pos[bay + 1] - wM / 2 - 20) out.push_back(q.s);
  std::sort(out.begin(), out.end());
  return out;
}

QVector<CwLayout::SubRun> CwLayout::subRuns(int side, int bay, const QVector<CwCut>& cc) const {
  QVector<SubRun> out;
  if (side < 0 || side >= sides.size()) return out;
  const CwSide& S = sides[side];
  if (bay < 0 || bay + 1 >= S.pos.size()) return out;
  for (const SubM& q : subs) {
    if (q.side != side || q.s <= S.pos[bay] + wM / 2 + 20 || q.s >= S.pos[bay + 1] - wM / 2 - 20) continue;
    int j0 = -1, j1 = -1;
    for (int j = 0; j + 1 < cc.size(); ++j) {
      if (std::abs(cc[j].org - q.org) < 1) j0 = j;
      if (std::abs(cc[j].org - q.top) < 1) j1 = j;
    }
    if (j0 < 0) continue;
    out.push_back({q.s, j0, std::max(j0, j1)});
  }
  return out;
}

QVector<double> CwLayout::subsThrough(int side, int bay, double org) const {
  QVector<double> out;
  if (side < 0 || side >= sides.size()) return out;
  const CwSide& S = sides[side];
  if (bay < 0 || bay + 1 >= S.pos.size()) return out;
  for (const SubM& q : subs)
    if (q.side == side && org > q.org + 1 && org < q.top + 1 && q.s > S.pos[bay] + wM / 2 + 20 && q.s < S.pos[bay + 1] - wM / 2 - 20) out.push_back(q.s);
  std::sort(out.begin(), out.end());
  return out;
}

QVector<CwCut> CwLayout::cuts(int side, int bay, int band) const {
  QVector<CwCut> out;
  if (side < 0 || side >= sides.size()) return out;
  const CwSide& S = sides[side];
  if (bay < 0 || bay + 1 >= S.pos.size()) return out;
  double zb = 0, zt = H;
  if (unit) {
    if (band < 0 || band >= levels.size()) return out;
    zb = levels[band];
    zt = band + 1 < levels.size() ? levels[band + 1] : H;
  }
  auto flat = [](double z, double half, int kind) {
    CwCut c;
    c.zL = c.zR = z;
    c.half = half;
    c.kind = kind;
    return c;
  };
  const double lo = unit ? zb + ug / 2 + sillH : wT, hi = unit ? zt - ug / 2 - gutH : H - wT;
  if (unit) out.push_back(flat(zb + ug / 2 + sillH / 2, sillH / 2, 2));
  else out.push_back(flat(wT / 2, wT / 2, 0));
  for (double z : trs)
    if (z - wT / 2 > lo + 20 && z + wT / 2 < hi - 20) out.push_back(flat(z, wT / 2, 0));
  // drawn transoms: the line's height at the bay's two lines (a line that only touches the bay still crosses it whole)
  const double b0 = S.s + S.pos[bay], b1 = S.s + S.pos[bay + 1];
  for (const auto& l : lines) {
    if (std::min(b1, l[2]) - std::max(b0, l[0]) < 1) continue;
    const double m = (l[3] - l[1]) / (l[2] - l[0]);
    CwCut c;
    c.zL = l[1] + m * (b0 - l[0]);
    c.zR = l[1] + m * (b1 - l[0]);
    c.half = wT / 2;
    c.kind = 1;
    if (std::min(c.zL, c.zR) - wT / 2 > lo + 20 && std::max(c.zL, c.zR) + wT / 2 < hi - 20) out.push_back(c);
  }
  if (unit) out.push_back(flat(zt - ug / 2 - gutH / 2, gutH / 2, 3));
  else out.push_back(flat(H - wT / 2, wT / 2, 0));
  // transoms moved or given their own profile: this bay's change first, then one for the level in every bay
  for (CwCut& c : out) {
    c.org = (c.zL + c.zR) / 2;
    if (c.kind >= 2) continue;
    const TrChange* best = nullptr;
    for (const TrChange& ch : changes) {
      if (std::abs(ch.z0 - c.org) > 1) continue;
      if (ch.side == side && ch.bay == bay) {
        best = &ch;
        break;
      }
      if (ch.side < 0 && !best) best = &ch;
    }
    if (!best) continue;
    const double dz = best->z1 - best->z0;
    c.zL += dz;
    c.zR += dz;
    c.prof = best->prof == "-" ? QString() : best->prof;
    c.opt = best->opt;
    if (unit) c.opt.gl = 0;
    const bool own = !c.prof.isEmpty() || std::abs(c.opt.rot) > 0.01 || c.opt.flip;
    const TrSec ts = trSecs.value(trKey(c.prof.isEmpty() ? wallT : c.prof, c.opt.rot, c.opt.flip), TrSec{c.half, 0});
    if (own) c.half = ts.half;
    // the glass edge by its section: in its pocket, at its own nose, else the wall's
    if (c.opt.gl == 2) c.ge = std::max(2.0, c.half - c.opt.bite);
    else if (own && ts.noseW > 0) c.ge = ts.noseW / 2 + gc;
    c.changed = true;
    c.gone = best->prof == "-";
  }
  std::sort(out.begin(), out.end(), [](const CwCut& a, const CwCut& b) { return a.zL + a.zR < b.zL + b.zR; });
  // taken out in this bay (or the whole level): the cells either side become one. The sill and the head taken out
  // stay in the list (gone: not made, not listed) so the cell still ends there - an opening down to the floor
  for (int j = out.size() - 2; j >= 1; --j)
    if (out[j].gone) out.remove(j);
  for (int j = 0; j + 1 < out.size(); ++j)
    if (const Vent* v = ventAt(side, bay, out[j].org); v && ventGeo(*v, out[j], out[j + 1]).why.isEmpty()) {
      if ((v->rep & 1 || v->door()) && out[j].kind < 2) out[j].byVent = true;  // a door: the sill goes
      if ((v->rep & 2) && out[j + 1].kind < 2) out[j + 1].byVent = true;
    }
  return out;
}

// a window's frame bottom / top from its cell's transom (centre z, half its height): in the cell, or standing in for the
// transom (on its centre line, or a face flush with the transom's) - and back
static double ventZb(const CwLayout::Vent& v, double zB, double half, double fbw) {
  if (!(v.rep & 1)) return zB + half;
  return v.al == 1 ? zB + half - fbw : v.al == 2 ? zB - half : zB - fbw / 2;
}
static double ventZt(const CwLayout::Vent& v, double zT, double half, double ftw) {
  if (!(v.rep & 2)) return zT - half;
  return v.al == 1 ? zT + half : v.al == 2 ? zT - half + ftw : zT + ftw / 2;
}
static double ventZB(const CwLayout::Vent& v, double zb, double half, double fbw) {
  if (!(v.rep & 1)) return zb - half;
  return v.al == 1 ? zb - half + fbw : v.al == 2 ? zb + half : zb + fbw / 2;
}
static double ventZT(const CwLayout::Vent& v, double zt, double half, double ftw) {
  if (!(v.rep & 2)) return zt + half;
  return v.al == 1 ? zt - half : v.al == 2 ? zt + half - ftw : zt - ftw / 2;
}

const CwLayout::Vent* CwLayout::ventAt(int side, int bay, double z) const {
  for (const Vent& v : vents)
    if (v.side == side && v.bay == bay && std::abs(v.z - z) < 1) return &v;
  return nullptr;
}

QVector<CwLayout::VentGeo> CwLayout::ventGeos() const {
  QVector<VentGeo> out;
  for (const Vent& v : vents) {
    if (v.side < 0 || v.side >= sides.size()) continue;
    const CwSide& S = sides[v.side];
    if (v.bay < 0 || v.bay + 1 >= S.pos.size()) continue;
    const QVector<CwCut> cc = cuts(v.side, v.bay, -1);
    int j = -1;
    for (int q = 0; q + 1 < cc.size(); ++q)
      if (std::abs(cc[q].org - v.z) < 1) j = q;
    if (j < 0) continue;
    out.push_back(ventGeo(v, cc[j], cc[j + 1]));
  }
  return out;
}

CwLayout::VentGeo CwLayout::ventGeo(const Vent& v, const CwCut& B, const CwCut& T) const {
  const CwSide& S = sides[v.side];
  {
    VentGeo g;
    g.v = &v;
    const double zB = (B.zL + B.zR) / 2, zT = (T.zL + T.zR) / 2;
    g.fsw = secSize.value(v.fs).width(), g.ftw = secSize.value(v.ft).width(), g.fbw = secSize.value(v.fb).width();
    g.ssw = secSize.value(v.ss).width(), g.stw = secSize.value(v.st).width(), g.sbw = secSize.value(v.sb).width();
    g.m0 = transomFrom(S, v.bay), g.m1 = transomTo(S, v.bay);
    // next to a corner post its side runs back at an angle: keep the frame clear of it over the frame's depth
    if (corner == 2 && v.bay == 0 && S.c0) g.m0 += std::max(0.0, S.cpSlope0) * secSize.value(v.fs).height();
    if (corner == 2 && v.bay + 2 == S.pos.size() && S.c1) g.m1 -= std::max(0.0, -S.cpSlope1) * secSize.value(v.fs).height();
    g.zb = ventZb(v, zB, B.half, g.fbw);
    g.zt = ventZt(v, zT, T.half, g.ftw);
    const double gap = v.gap;  // between the frame and the sash
    g.a0 = g.m0 + g.fsw + gap, g.a1 = g.m1 - g.fsw - gap;
    g.c0 = g.zb + g.fbw + gap, g.c1 = g.zt - g.ftw - gap;
    // the glass lines up with the fixed glass around it, in front of the sash (held on it, outside)
    const double e = edge();
    g.glass = QRectF(QPointF(S.pos[v.bay] + e, zB + e), QPointF(S.pos[v.bay + 1] - e, zT - e));
    if (v.door()) {
      // on the floor: no bottom frame, the sill of this bay goes; the leaves clear the floor by 8
      g.fbw = 0;
      g.zb = zB - B.half;
      g.c0 = g.zb + 8;
      g.c1 = g.zt - g.ftw - gap;
      if (v.kind == 6) {
        const double mid = (g.a0 + g.a1) / 2;
        g.leaf = {{g.a0, mid - 1.5}, {mid + 1.5, g.a1}};
        g.hingeAtStart = {true, false};
      } else {
        g.leaf = {{g.a0, g.a1}};
        g.hingeAtStart = {v.kind == 4};
      }
      g.glass = QRectF(QPointF(g.a0, g.c0), QPointF(g.a1, g.c1));
      const double lw = g.leaf[0].second - g.leaf[0].first;
      if (std::abs(B.org - wT / 2) > 1 || B.kind != 0) g.why = "ประตูต้องอยู่ช่องล่างสุดของผนัง (ติดพื้น)";
      else if (std::abs(B.zL - B.zR) > 1 || std::abs(T.zL - T.zR) > 1) g.why = "ช่องที่มีทรานซัมเอียงใส่ประตูไม่ได้";
      else if (lw < 2 * g.ssw + 250) g.why = "ช่องแคบเกินไปสำหรับประตูนี้";
      else if (g.c1 - g.c0 < 1700) g.why = "ช่องเตี้ยเกินไปสำหรับประตู (บานสูงไม่ถึง 1,700)";
      return g;
    }
    if (std::abs(B.zL - B.zR) > 1 || std::abs(T.zL - T.zR) > 1) g.why = "ช่องที่มีทรานซัมเอียงใส่บานไม่ได้";
    else if (g.a1 - g.a0 < 2 * g.ssw + 60 || g.c1 - g.c0 < g.stw + g.sbw + 60) g.why = "ช่องเล็กเกินไปสำหรับกรอบบานนี้";
    return g;
  }
}

QStringList ventKinds() {
  return {"บานกระทุ้ง (แขวนบน เปิดออก)", "บานเปิด บานพับซ้าย", "บานเปิด บานพับขวา", "ประตูบานเปิดเดี่ยว บานพับซ้าย", "ประตูบานเปิดเดี่ยว บานพับขวา",
          "ประตูบานเปิดคู่"};
}

// a set as one line of text: name|kind|rep|hw|h|fs|ft|fb|ss|st|sb|al|joint|gap|glass|glazing|handles|sill
static QString familyLine(const VentFamily& x) {
  QString name = x.name, gls = x.v.gls;
  name.replace('|', '/').replace(';', ',').replace('\n', ' ');
  gls.replace('|', '/');
  return QStringList{name, QString::number(x.v.kind), QString::number(x.v.rep), QString::number(x.v.hw), QString::number(x.h, 'f', 0), x.v.fs, x.v.ft,
                     x.v.fb, x.v.ss, x.v.st, x.v.sb, QString::number(x.v.al), QString::number(x.v.joint), QString::number(x.v.gap, 'f', 1), gls,
                     QString::number(x.v.glz), QString::number(x.v.hd), QString::number(x.sill, 'f', 0)}
      .join('|');
}

static bool familyFrom(const QString& line, VentFamily& x) {
  const QStringList q = line.split('|');
  if (q.size() < 11 || q[0].trimmed().isEmpty()) return false;
  x = VentFamily();
  x.name = q[0].trimmed();
  x.v.kind = std::clamp(q[1].toInt(), 1, 6), x.v.rep = std::clamp(q[2].toInt(), 0, 3), x.v.hw = std::clamp(q[3].toInt(), 0, 1);
  x.h = std::max(0.0, q[4].toDouble());
  x.v.fs = q[5].trimmed(), x.v.ft = q[6].trimmed(), x.v.fb = q[7].trimmed(), x.v.ss = q[8].trimmed(), x.v.st = q[9].trimmed(), x.v.sb = q[10].trimmed();
  if (q.size() >= 18) {
    x.v.al = std::clamp(q[11].toInt(), 0, 2), x.v.joint = std::clamp(q[12].toInt(), 0, 3), x.v.gap = std::clamp(q[13].toDouble(), 0.0, 50.0);
    x.v.gls = QString(q[14]).trimmed().replace('/', '|');
    x.v.glz = std::clamp(q[15].toInt(), 0, 1), x.v.hd = std::clamp(q[16].toInt(), 0, 4);
    x.sill = q[17].toDouble() < -0.5 ? -1 : q[17].toDouble();
  }
  x.v.fam = x.name;
  return true;
}

QVector<VentFamily> ventFamilies() {
  auto make = [](const QString& name, int kind, int rep, int hw, double h, const QString& f, const QString& ft, const QString& s, const QString& st,
                 const QString& sb) {
    VentFamily x;
    x.name = name;
    x.v.kind = kind, x.v.rep = rep, x.v.hw = hw;
    x.v.fs = x.v.fb = f, x.v.ft = ft;
    x.v.ss = s, x.v.st = st, x.v.sb = sb;
    x.v.fam = name;
    x.v.joint = kind <= 3 ? 3 : 0;  // a window's frame and sash mitred at the corners, a door's butt jointed
    x.h = h;
    return x;
  };
  QVector<VentFamily> out{
      make("บานกระทุ้ง 4\" (วงกบ 1¾×4 · บาน 1½×3)", 1, 0, 0, 0, "ALU 44.5x101.6x1.6", "ALU 44.5x101.6x1.6", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5",
           "ALU 38.1x76.2x1.5"),
      make("บานกระทุ้ง กรอบแทนทรานซัม (วงกบ 1¾×4)", 1, 3, 0, 0, "ALU 44.5x101.6x1.6", "ALU 44.5x101.6x1.6", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5",
           "ALU 38.1x76.2x1.5"),
      make("บานกระทุ้ง ซีรีส์บานเปิด (CSF / CSS)", 1, 0, 0, 0, "CSF 76.2x44.5x1.3", "CSF 76.2x44.5x1.3", "CSS 45x60x1.5", "CSS 45x60x1.5", "CSS 45x60x1.5"),
      make("บานเปิด บานพับซ้าย 4\"", 2, 0, 0, 0, "ALU 44.5x101.6x1.6", "ALU 44.5x101.6x1.6", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5"),
      make("บานเปิด บานพับขวา 4\"", 3, 0, 0, 0, "ALU 44.5x101.6x1.6", "ALU 44.5x101.6x1.6", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5", "ALU 38.1x76.2x1.5"),
      make("ประตูบานเปิดเดี่ยว บานพับซ้าย + โช้ค (สูง 2,400)", 4, 0, 0, 2400, "DRF 50.8x101.6x1.8", "DRF 50.8x101.6x1.8", "DRS 101.6x44.5x2",
           "DRS 101.6x44.5x2", "DRS 152.4x44.5x2.2"),
      make("ประตูบานเปิดเดี่ยว บานพับขวา + โช้ค (สูง 2,400)", 5, 0, 0, 2400, "DRF 50.8x101.6x1.8", "DRF 50.8x101.6x1.8", "DRS 101.6x44.5x2",
           "DRS 101.6x44.5x2", "DRS 152.4x44.5x2.2"),
      make("ประตูบานเปิดเดี่ยว ฟลอร์สปริง (สูง 2,400)", 4, 0, 1, 2400, "DRF 50.8x101.6x1.8", "DRF 50.8x101.6x1.8", "DRS 101.6x44.5x2",
           "DRS 101.6x44.5x2", "DRS 152.4x44.5x2.2"),
      make("ประตูบานเปิดคู่ ฟลอร์สปริง (สูง 2,400)", 6, 0, 1, 2400, "DRF 50.8x101.6x1.8", "DRF 50.8x101.6x1.8", "DRS 101.6x44.5x2",
           "DRS 101.6x44.5x2", "DRS 152.4x44.5x2.2"),
      make("ประตูบานเปิดคู่ บานพับ + โช้ค (สูง 2,400)", 6, 0, 0, 2400, "DRF 50.8x101.6x1.8", "DRF 50.8x101.6x1.8", "DRS 101.6x44.5x2",
           "DRS 101.6x44.5x2", "DRS 152.4x44.5x2.2"),
  };
  QSettings st;
  for (const QString& line : st.value("cw/families").toStringList()) {
    VentFamily x;
    if (!familyFrom(line, x)) continue;
    x.own = true;
    out.push_back(x);
  }
  // the sizes remembered from a set stretched by hand
  for (const QString& line : st.value("cw/famkeys").toStringList()) {
    const QStringList q = line.split('|');
    if (q.size() < 3) continue;
    for (VentFamily& x : out)
      if (x.name == q[0]) {
        if (q[1].toDouble() > 0) x.h = q[1].toDouble();
        if (!x.v.door()) x.sill = q[2].toDouble() < -0.5 ? x.sill : q[2].toDouble();
        x.kept = true;
      }
  }
  return out;
}

void saveVentFamily(const VentFamily& x) {
  QSettings st;
  QStringList keep;
  QString name = x.name;
  name.replace('|', '/').replace(';', ',');
  for (const QString& line : st.value("cw/families").toStringList())
    if (line.section('|', 0, 0) != name) keep << line;
  keep << familyLine(x);
  st.setValue("cw/families", keep);
  forgetFamilyKeys(name);  // its sizes as saved now
}

void removeVentFamily(const QString& name) {
  QSettings st;
  QStringList keep;
  for (const QString& line : st.value("cw/families").toStringList())
    if (line.section('|', 0, 0) != name) keep << line;
  st.setValue("cw/families", keep);
  forgetFamilyKeys(name);
}

void rememberFamilyKeys(const QString& name, double h, double sill) {
  if (name.trimmed().isEmpty()) return;
  QSettings st;
  QStringList keep;
  for (const QString& line : st.value("cw/famkeys").toStringList())
    if (line.section('|', 0, 0) != name) keep << line;
  keep << QString("%1|%2|%3").arg(name).arg(h, 0, 'f', 0).arg(sill, 0, 'f', 0);
  st.setValue("cw/famkeys", keep);
}

void forgetFamilyKeys(const QString& name) {
  QSettings st;
  QStringList keep;
  for (const QString& line : st.value("cw/famkeys").toStringList())
    if (line.section('|', 0, 0) != name) keep << line;
  st.setValue("cw/famkeys", keep);
}

QString familiesText() {
  QStringList out{"# ChangCAD window / door sets"};
  for (const VentFamily& x : ventFamilies())
    if (x.own) out << familyLine(x);
  return out.join('\n') + '\n';
}

int readFamiliesText(const QString& text) {
  int n = 0;
  for (const QString& line : text.split('\n', Qt::SkipEmptyParts)) {
    if (line.trimmed().startsWith('#')) continue;
    VentFamily x;
    if (!familyFrom(line.trimmed(), x)) continue;
    saveVentFamily(x);
    ++n;
  }
  return n;
}

double curtainFloorBelow(const CwLayout& c, double z) {
  double best = 0;
  for (double l : c.levels)
    if (l <= z + 1 && l > best) best = l;
  return best;
}

bool curtainFitVent(Feature& f, const Model& m, int side, int bay, double org, double zb, double zt, bool row, QString* what, double* orgOut) {
  if (orgOut) *orgOut = org;
  CwLayout c = curtainLayout(f, m);
  const CwLayout::Vent* vp = c.ventAt(side, bay, org);
  if (!vp || side < 0 || side >= c.sides.size()) return false;
  CwLayout::Vent v = *vp;
  const CwSide& S = c.sides[side];
  const double sMid = S.s + (S.pos[bay] + S.pos[bay + 1]) / 2;
  QStringList said;
  // one transom moved: in this bay, or the whole line at its level (its changes in single bays moved along with it)
  auto moveCut = [&](const CwCut& cut, double z) {
    if (!row || cut.kind == 1) {
      curtainSetTransom(f, side, bay, cut.org, z, cut.prof, cut.opt);
      return;
    }
    CwTrOpt rowOpt;
    QString rowProf;
    for (const CwLayout::TrChange& ch : c.changes)
      if (std::abs(ch.z0 - cut.org) <= 1) {
        if (ch.side < 0) rowOpt = ch.opt, rowProf = ch.prof;
        else curtainSetTransom(f, ch.side, ch.bay, ch.z0, z, ch.prof, ch.opt);
      }
    curtainSetTransom(f, -1, -1, cut.org, z, rowProf, rowOpt);
  };
  auto cell = [&](const CwLayout& L, double o, CwCut& B, CwCut& T, bool& atSill, bool& atHead) {
    const QVector<CwCut> cc = L.cuts(side, bay, -1);
    for (int j = 0; j + 1 < cc.size(); ++j)
      if (std::abs(cc[j].org - o) < 1) {
        B = cc[j], T = cc[j + 1], atSill = j == 0, atHead = j + 2 == cc.size();
        return true;
      }
    return false;
  };
  CwCut B, T;
  bool atSill = false, atHead = false;
  if (!cell(c, org, B, T, atSill, atHead)) return false;
  const QSizeF fb = c.secSize.value(v.fb), ft = c.secSize.value(v.ft);
  if (!std::isnan(zt)) {
    const double zT = ventZT(v, zt, T.half, ft.width()), now = (T.zL + T.zR) / 2;
    if (std::abs(zT - now) > 0.5) {
      if (atHead) {
        double line[4];
        QString w;
        if (curtainEdit(f, m, 1, sMid, zT, 0, !row, 0, line, &w)) said << "เพิ่มทรานซัมเหนือบาน" + QString(row ? "ทั้งแนว" : "ช่องนี้");
      } else {
        moveCut(T, zT);
        said << QString("เลื่อนทรานซัมบน%1").arg(row ? "ทั้งแนว" : "ช่องนี้");
      }
    }
  }
  if (!std::isnan(zb) && !v.door()) {
    c = curtainLayout(f, m);
    if (!cell(c, org, B, T, atSill, atHead)) return false;
    const double zB = ventZB(v, zb, B.half, fb.width()), now = (B.zL + B.zR) / 2;
    if (std::abs(zB - now) > 0.5) {
      if (atSill) {
        double line[4];
        QString w;
        if (curtainEdit(f, m, 1, sMid, zB, 0, !row, 0, line, &w)) {
          // the window moves up into the new cell over that transom
          const CwLayout L1 = curtainLayout(f, m);
          double nOrg = zB, best = 1e18;
          for (const CwCut& q : L1.cuts(side, bay, -1))
            if (std::abs((q.zL + q.zR) / 2 - zB) < best) best = std::abs((q.zL + q.zR) / 2 - zB), nOrg = q.org;
          CwLayout::Vent gone = v;
          gone.kind = 0;
          curtainSetVent(f, gone);
          v.z = nOrg;
          curtainSetVent(f, v);
          if (orgOut) *orgOut = nOrg;
          said << "เพิ่มทรานซัมใต้บาน" + QString(row ? "ทั้งแนว" : "ช่องนี้");
        }
      } else {
        moveCut(B, zB);
        said << QString("เลื่อนทรานซัมล่าง%1").arg(row ? "ทั้งแนว" : "ช่องนี้");
      }
    }
  }
  if (what) *what = said.join(" · ");
  return true;
}

bool curtainCellAt(const Feature& f, const Model& m, double s, double z, int& side, int& bay, CwCut& bottom, CwCut& top) {
  const CwLayout c = curtainLayout(f, m);
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    for (int k = 0; k + 1 < S.pos.size(); ++k) {
      const double b0 = S.s + S.pos[k], b1 = S.s + S.pos[k + 1];
      if (s < b0 || s > b1) continue;
      const QVector<CwCut> cc = c.cuts(i, k, -1);
      for (int j = 0; j + 1 < cc.size(); ++j) {
        const double t = (s - b0) / (b1 - b0);
        const double lo = cc[j].zL + (cc[j].zR - cc[j].zL) * t, hi = cc[j + 1].zL + (cc[j + 1].zR - cc[j + 1].zL) * t;
        if (z >= lo && z <= hi) {
          side = i, bay = k, bottom = cc[j], top = cc[j + 1];
          return true;
        }
      }
    }
  }
  return false;
}

// ---- glass make-ups
static QString gNum(double v) { return QString::number(std::round(v * 100) / 100, 'g', 6); }

// a market laminated thickness (6.38, 10.76, 13.52 ...): the film and the two equal lites
static bool lamSplit(double v, double& glass, double& film) {
  const double fr = v - std::floor(v + 1e-6);
  for (double fm : {0.38, 0.76, 1.14, 1.52, 2.28})
    if (std::abs(fr - (fm - std::floor(fm))) < 0.006 && v - fm >= 4 - 1e-6) {
      glass = v - fm, film = fm;
      return true;
    }
  return false;
}

double GlassSpec::total() const {
  double t = 0;
  for (double v : lay) t += v;
  return std::max(1.0, t);
}

QString GlassSpec::layers() const {
  QStringList q;
  for (double v : lay) q << gNum(v);
  return q.join("+");
}

QString glassKindName(int kind) {
  static const char* n[] = {"กระจกธรรมดา (ชั้นเดียว)", "กระจกลามิเนต", "กระจกอินซูเลท (2 ชั้น มีช่องอากาศ)"};
  return QString::fromUtf8(n[std::clamp(kind, 0, 2)]);
}

QString glassTreatName(int treat) {
  static const char* n[] = {"ไม่อบ (float)", "ฮีทสเตรงเท่น", "เทมเปอร์"};
  return QString::fromUtf8(n[std::clamp(treat, 0, 2)]);
}

QString GlassSpec::label() const {
  const QString tr = treat == 1 ? " ฮีทสเตรงเท่น" : treat == 2 ? " เทมเปอร์" : "";
  if (kind == 1) return QString("กระจกลามิเนต %1 มม. (%2)%3").arg(gNum(total()), layers(), tr);
  if (kind == 2) return QString("กระจกอินซูเลท %1 (%2 มม.)%3").arg(layers(), gNum(total()), tr);
  return QString("กระจก %1 มม.%2").arg(gNum(total()), tr);
}

QString GlassSpec::store() const { return QString("%1|%2|%3").arg(kind).arg(layers()).arg(treat); }

QVector<QPair<double, double>> GlassSpec::slabs() const {
  QVector<QPair<double, double>> out;
  double y = 0;
  for (int i = 0; i < lay.size(); ++i) {
    const double t = lay[i];
    const bool gap = kind == 2 && i % 2 == 1;
    if (!gap) {
      double g = 0, fm = 0;
      if (kind == 2 && lamSplit(t, g, fm)) {  // a laminated pane in an insulated unit
        out.push_back({y, g / 2});
        out.push_back({y + g / 2, fm});
        out.push_back({y + g / 2 + fm, g / 2});
      } else out.push_back({y, t});
    }
    y += t;
  }
  return out;
}

GlassSpec GlassSpec::make(int kind, const QString& typed, int treat) {
  GlassSpec g;
  g.kind = std::clamp(kind, 0, 2);
  g.treat = std::clamp(treat, 0, 2);
  QVector<double> v;
  for (const QString& t : QString(typed).replace(QRegularExpression("[xX×,]"), "+").split('+', Qt::SkipEmptyParts)) {
    bool ok = false;
    const double d = t.trimmed().remove(QRegularExpression("[^0-9.]")).toDouble(&ok);
    if (ok && d > 0) v.push_back(d);
  }
  if (v.isEmpty()) v = {g.kind == 2 ? 24.0 : g.kind == 1 ? 10.76 : 10.0};
  // layers typed in full say what they are: a thin middle is a film, a wide one an air gap
  if (v.size() >= 3) g.kind = v[1] >= 3.5 ? 2 : 1;
  else if (v.size() == 2) v = {v[0] + v[1]};
  if (g.kind == 0) g.lay = {std::clamp(v[0], 2.0, 50.0)};
  else if (g.kind == 1) {
    if (v.size() >= 3) g.lay = {std::clamp(v[0], 2.0, 25.0), std::clamp(v[1], 0.38, 3.0), std::clamp(v[2], 2.0, 25.0)};
    else {
      double gl = 0, fm = 0;
      if (!lamSplit(v[0], gl, fm)) gl = v[0], fm = 0.76;  // a plain number: that much glass, two lites, the usual film
      gl = std::max(4.0, gl);
      g.lay = {gl / 2, fm, gl / 2};
    }
  } else {
    if (v.size() >= 3) {
      if (v.size() % 2 == 0) v.removeLast();
      for (int i = 0; i < v.size(); ++i) g.lay.push_back(i % 2 ? std::clamp(v[i], 4.0, 30.0) : std::clamp(v[i], 3.0, 25.0));
    } else {
      const double pane = std::clamp(std::round((v[0] - 12) / 2), 4.0, 10.0);
      g.lay = {pane, std::clamp(v[0] - 2 * pane, 6.0, 30.0), pane};
    }
  }
  return g;
}

GlassSpec GlassSpec::read(const QString& stored, double t) {
  const QStringList q = stored.split('|');
  if (q.size() >= 2) return make(q[0].toInt(), q[1], q.value(2).toInt());
  GlassSpec g;
  g.lay = {std::max(1.0, t)};
  return g;
}

QStringList glassMarket(int kind) {
  if (kind == 1) return {"6.38", "8.38", "8.76", "10.38", "10.76", "12.38", "12.76", "13.52", "16.76", "17.52", "20.76", "21.52"};
  if (kind == 2) return {"5+12+5", "6+9+6", "6+12+6", "6+16+6", "8+12+8", "10+12+10", "6+12+6.38", "6.38+12+6.38", "8+12+8.76", "6+12+6+12+6"};
  return {"3", "4", "5", "6", "8", "10", "12", "15", "19"};
}

void curtainSetPaneGlass(Feature& f, int side, int bay, double org, const GlassSpec* g) {
  QStringList keep;
  if (side >= 0)
    for (const QString& part : f.s("gsp").split(';', Qt::SkipEmptyParts)) {
      const QStringList q = part.split('|');
      if (q.size() >= 3 && q[0].toInt() == side && q[1].toInt() == bay && std::abs(q[2].toDouble() - org) < 1) continue;
      keep << part.trimmed();
    }
  if (g && side >= 0) keep << QString("%1|%2|%3|%4").arg(side).arg(bay).arg(org, 0, 'f', 1).arg(g->store());
  if (keep.isEmpty()) f.S.remove("gsp");
  else f.S["gsp"] = keep.join(";");
}

void curtainSetPane(Feature& f, int side, int bay, double org, bool on) {
  QStringList keep;
  if (side >= 0)
    for (const QString& part : f.s("ng").split(';', Qt::SkipEmptyParts)) {
      const QStringList q = part.split('|');
      if (q.size() >= 3 && q[0].toInt() == side && q[1].toInt() == bay && std::abs(q[2].toDouble() - org) < 1) continue;
      keep << part.trimmed();
    }
  if (!on && side >= 0) keep << QString("%1|%2|%3").arg(side).arg(bay).arg(org, 0, 'f', 1);
  if (keep.isEmpty()) f.S.remove("ng");
  else f.S["ng"] = keep.join(";");
}

TopoDS_Shape curtainPaneShape(const Feature& f, const Model& m, int side, int bay, double org) {
  const CwLayout c = curtainLayout(f, m);
  for (const CwLayout::Pane& p : c.panes(true)) {
    if (p.side != side || p.bay != bay || std::abs(p.org - org) > 1 || p.sz.size() < 4) continue;
    const CwSide& S = c.sides[p.side];
    const gp_Dir Z = f.pl.n;
    const double y0 = -(c.gy + std::max(c.gt, p.glass.total())) - 4, y1 = -c.gy + 4;
    BRepBuilderAPI_MakePolygon mp;
    for (const QPointF& q : p.sz) mp.Add(S.A.Translated(gp_Vec(S.d) * q.x() + gp_Vec(Z) * q.y() + gp_Vec(S.n) * y0));
    mp.Close();
    if (!mp.IsDone()) return TopoDS_Shape();
    BRepBuilderAPI_MakeFace mf(mp.Wire(), Standard_True);
    if (!mf.IsDone()) return TopoDS_Shape();
    return BRepPrimAPI_MakePrism(mf.Face(), gp_Vec(S.n) * (y1 - y0)).Shape();
  }
  return TopoDS_Shape();
}

void curtainSetVent(Feature& f, const CwLayout::Vent& v) {
  QStringList keep;
  for (const QString& part : f.s("vent").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 3 && q[0].trimmed().toInt() == v.side && q[1].trimmed().toInt() == v.bay && std::abs(q[2].trimmed().toDouble() - v.z) < 1) continue;
    keep << part.trimmed();
  }
  if (v.kind >= 1 && v.kind <= 6) {
    QString fam = v.fam;
    fam.replace('|', '/').replace(';', ',');
    QString gls = v.gls;
    gls.replace('|', '/');
    keep << QStringList{QString::number(v.side), QString::number(v.bay), QString::number(v.z, 'f', 1), QString::number(v.kind), QString::number(v.rep),
                        QString::number(v.open), v.fs, v.ft, v.fb, v.ss, v.st, v.sb, QString::number(v.hw), fam, QString::number(v.al),
                        QString::number(v.joint), QString::number(v.gap, 'f', 1), gls, QString::number(v.glz), QString::number(v.hd)}
                .join('|');
  }
  if (keep.isEmpty()) f.S.remove("vent");
  else f.S["vent"] = keep.join("; ");
}

bool curtainPutFamily(Feature& f, const Model& m, double s, double z, const QString& family, QString* what, int* sideOut, int* bayOut, double* orgOut, int rep,
                      bool row) {
  int sd = -1, bay = -1;
  CwCut bot, top;
  if (!curtainCellAt(f, m, s, z, sd, bay, bot, top)) {
    if (what) *what = "คลิกกลางช่องกระจกที่จะใส่";
    return false;
  }
  const CwLayout L0 = curtainLayout(f, m);
  if (L0.unit) {
    if (what) *what = "ใส่บาน / ประตูในช่องได้กับผนังกระจกแบบสติก";
    return false;
  }
  if (family.isEmpty()) {
    // back to fixed glass: whatever window or door is in this cell (a door sits on the sill's level)
    QVector<CwCut> cc = L0.cuts(sd, bay, -1);
    CwLayout::Vent v;
    v.side = sd, v.bay = bay, v.kind = 0;
    v.z = L0.ventAt(sd, bay, bot.org) || cc.isEmpty() ? bot.org : cc[0].org;
    curtainSetVent(f, v);
    if (what) *what = "ช่องนี้เป็นกระจกติดตายแล้ว";
    if (sideOut) *sideOut = sd;
    if (bayOut) *bayOut = bay;
    if (orgOut) *orgOut = v.z;
    return true;
  }
  VentFamily fam;
  bool found = false;
  for (const VentFamily& x : ventFamilies())
    if (x.name == family) fam = x, found = true;
  if (!found) {
    if (what) *what = "ไม่พบชุด \"" + family + "\"";
    return false;
  }
  CwLayout::Vent v = fam.v;
  v.side = sd, v.bay = bay, v.fam = fam.name;
  if (rep >= 0 && !v.door()) v.rep = std::clamp(rep, 0, 3);
  else if (rep >= 0) v.rep = rep & 2;
  if (v.door()) {
    // a door: the bay's bottom cell; its top transom set to the door's height (others under it in this bay taken out)
    QVector<CwCut> cc = L0.cuts(sd, bay, -1);
    v.z = cc[0].org;
    if (fam.h > 0 && cc.size() >= 2) {
      const double zT = fam.h + L0.wT / 2;  // the transom's centre over the door frame
      int keep = -1;                        // the first transom (not the head) to move up / down to the door's head
      for (int j = 1; j + 1 < cc.size(); ++j)
        if ((cc[j].zL + cc[j].zR) / 2 < zT + L0.wT + 150) {
          if (keep < 0) keep = j;
          else curtainSetTransom(f, sd, bay, cc[j].org, cc[j].org, "-");
        }
      const double head = (cc.last().zL + cc.last().zR) / 2;
      if (keep >= 0) {
        if (std::abs((cc[keep].zL + cc[keep].zR) / 2 - zT) > 0.5) curtainSetTransom(f, sd, bay, cc[keep].org, zT, cc[keep].prof, cc[keep].opt);
      } else if (head - zT > L0.wT + 150) {
        // up to the head now: a transom of this bay over the door (fixed glass above)
        double line[4];
        QString w;
        const CwSide& S = L0.sides[sd];
        curtainEdit(f, m, 1, S.s + (S.pos[bay] + S.pos[bay + 1]) / 2, zT, 0, true, 0, line, &w);
      }
    }
  } else {
    v.z = bot.org;
  }
  curtainSetVent(f, v);
  QString fitted;
  if (!v.door() && (fam.h > 0 || fam.sill >= 0)) {
    // the set's own size (as made, or as remembered from one stretched by hand): the cell's transoms moved to fit it
    const CwLayout L = curtainLayout(f, m);
    for (const CwLayout::VentGeo& g : L.ventGeos())
      if (g.v->side == sd && g.v->bay == bay && std::abs(g.v->z - v.z) < 1 && g.why.isEmpty()) {
        const double floor = curtainFloorBelow(L, (bot.zL + bot.zR) / 2 + 1);
        const double zb = fam.sill >= 0 ? floor + fam.sill : g.zb, zt = fam.h > 0 ? zb + fam.h : g.zt;
        double o = v.z;
        if (curtainFitVent(f, m, sd, bay, v.z, zb, zt, row, &fitted, &o)) v.z = o;
        break;
      }
  }
  const CwLayout L1 = curtainLayout(f, m);
  QString why;
  for (const CwLayout::VentGeo& g : L1.ventGeos())
    if (g.v->side == sd && g.v->bay == bay && std::abs(g.v->z - v.z) < 1) why = g.why;
  if (what)
    *what = why.isEmpty() ? QString("ใส่ %1 แล้ว%2 · แก้โปรไฟล์ ความสูง ระดับ ได้ที่แผงค่า").arg(fam.name, fitted.isEmpty() ? QString() : " · " + fitted)
                          : QString("ใส่ %1 แล้ว แต่ %2").arg(fam.name, why);
  if (sideOut) *sideOut = sd;
  if (bayOut) *bayOut = bay;
  if (orgOut) *orgOut = v.z;
  return true;
}

bool curtainTransomAt(const Feature& f, const Model& m, double s, double z, int& side, int& bay, CwCut& cut) {
  const CwLayout c = curtainLayout(f, m);
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    for (int k = 0; k + 1 < S.pos.size(); ++k) {
      const double b0 = S.s + S.pos[k], b1 = S.s + S.pos[k + 1];
      if (s < b0 - 1 || s > b1 + 1) continue;
      double best = 1e18;
      for (int bnd = 0; bnd < c.bands(); ++bnd)
        for (const CwCut& q : c.cuts(i, k, c.unit ? bnd : -1)) {
          if (q.kind >= 2) continue;
          const double zz = q.zL + (q.zR - q.zL) * (s - b0) / (b1 - b0);
          const double d = std::abs(zz - z);
          if (d < std::max(60.0, q.half + 20) && d < best) {
            best = d;
            cut = q;
            side = i;
            bay = k;
          }
        }
      if (best < 1e17) return true;
    }
  }
  return false;
}

// the roll that turns a member's own frame (as Build::member sets it) onto the wanted x direction of its section
static double rollFor(const gp_Dir& d, const gp_Dir& want) {
  gp_Dir xs;
  memberFrame(d, 0, xs);
  return std::atan2(gp_Vec(xs).Crossed(gp_Vec(want)).Dot(gp_Vec(d)), gp_Vec(xs).Dot(gp_Vec(want))) * 180 / M_PI;
}

bool curtainReinf(const Feature& f, const Model& m, double s, double z, const ReinfOpt& o, Feature& out, QString* why) {
  auto fail = [&](const QString& w) {
    if (why) *why = w;
    return false;
  };
  const CwLayout c = curtainLayout(f, m);
  // the sections as the wall sets them (turned, flipped, a nose drawn in a mullion / transom facing the glass), the
  // body's front face on the line
  auto placed = [&](const QString& name, double rot, bool flip, QVector<SkShape>& l, QRectF& b, bool member = true, double trOff = NAN) {
    if (member) {
      CwSec s;
      if (!cwSection(name, m, f, rot, flip, f.p("nauto", 1) > 0.5, !c.unit, s)) return false;
      if (!std::isnan(trOff)) shiftSec(s, c.trShift(s.nose, trOff));  // a transom: moved in / out as the wall sets it
      l = s.loops;
      b = QRectF();
      for (const SkShape& sh : l)
        for (const QPointF& p : skPoints(sh)) b = b.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : b.united(QRectF(p, QSizeF(1e-9, 1e-9)));
      return true;
    }
    if (!section(name, m, &f, l, b)) return false;
    const int q = int(std::lround(rot / 90.0));
    if ((q % 4 != 0) || flip) {
      QRectF nb;
      for (SkShape& sh : l) {
        sh = turnFlip(sh, q, flip);
        for (const QPointF& p : skPoints(sh)) nb = nb.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : nb.united(QRectF(p, QSizeF(1e-9, 1e-9)));
      }
      b = nb;
    }
    const double dx = -b.center().x(), dy = -b.top();
    for (SkShape& sh : l) sh = moved(sh, dx, dy);
    b.translate(dx, dy);
    return true;
  };
  const gp_Dir Z = f.pl.n;
  const double side = f.p("side", 1) >= 0 ? 1 : -1;
  QVector<SkShape> lm;
  QRectF bm;
  if (!placed(f.s("m", "MUL 65x150x2.5"), f.p("mrot"), f.p("mflip") > 0.5, lm, bm)) return fail("อ่านหน้าตัดมัลเลียนไม่ได้");
  const double wM = bm.width();
  // a corner post: the steel stands up its middle, its long side along the bisector
  if (c.corner == 2)
    for (int i = 1; i < c.sides.size(); ++i) {
      const CwSide& S = c.sides[i];
      if (!S.c0 || S.cpSpec.isEmpty() || std::abs(s - S.s) > std::max(S.cp0, c.sides[i - 1].cp1) + 10) continue;
      QVector<SkShape> lp;
      QRectF bp, hole;
      if (!placed(S.cpSpec, f.p("cprot"), f.p("cpflip") > 0.5, lp, bp, false)) return fail("อ่านหน้าตัดเสามุมไม่ได้");
      if (c.post.isEmpty()) {
        // the corner mullion's chamber: full width once its front corner has opened out, to its back wall
        const double t = c.cpt, wi = 2 * S.cpHalf - 2 * t, k = std::tan(S.cpTurn * M_PI / 360);
        const double y0 = S.cpHalf * k + t * std::sqrt(1 + k * k) - t * k + 0.5, y1 = S.cpDepth - t;
        hole = QRectF(QPointF(-wi / 2, y0), QPointF(wi / 2, y1));
        if (hole.height() < 4) return fail("เสามุมตื้นเกินไปสำหรับเหล็กเสริม");
      } else if (!hollowOf(lp, hole)) {
        return fail("หน้าตัดเสามุมนี้ตัน ไม่มีช่องให้ใส่เหล็กเสริม");
      }
      const QString spec = reinfSpec(o, hole.width(), hole.height(), true);
      if (spec.isEmpty()) return fail("ช่องในเสามุมเล็กเกินไปสำหรับระยะเผื่อนี้");
      const double zLo = c.unit ? 0 : -c.me0, zHi = c.unit ? c.H : c.H + c.me1;
      const gp_Pnt A = S.A.Translated(gp_Vec(Z) * zLo), B = A.Translated(gp_Vec(Z) * (zHi - zLo));
      out = Feature();
      out.type = FT::Member;
      out.S["group"] = "steel";
      out.S["kind"] = "reinf";
      out.S["sec"] = spec;
      out.S["in"] = QString("เสามุม ระหว่างด้านที่ %1 กับ %2").arg(i).arg(i + 1);
      out.P["host"] = f.id;
      out.S["at"] = QString("p:%1").arg(i);
      out.S["ax"] = QString("%1,%2,%3,%4,%5,%6").arg(A.X(), 0, 'f', 3).arg(A.Y(), 0, 'f', 3).arg(A.Z(), 0, 'f', 3).arg(B.X(), 0, 'f', 3).arg(B.Y(), 0, 'f', 3).arg(B.Z(), 0, 'f', 3);
      out.S["fit"] = QString("%1,%2,%3,%4").arg(hole.left()).arg(hole.top()).arg(hole.right()).arg(hole.bottom());
      out.P["roll"] = rollFor(Z, S.px);
      out.P["ox"] = hole.center().x();
      out.P["oy"] = hole.center().y();
      out.P["a0"] = 0;
      out.P["len"] = zHi - zLo;
      reinfPlace(out);
      return true;
    }
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    if (s < S.s - wM || s > S.s + S.L + wM) continue;
    const gp_Dir xM = side > 0 ? S.d : gp_Dir(-gp_Vec(S.d));
    // a mullion: the one nearest, when the point is on it
    for (int k = 0; k < S.pos.size(); ++k) {
      if (!S.mull[k] || std::abs(s - (S.s + S.pos[k])) > wM / 2 + 8) continue;
      QRectF hole;
      if (!hollowOf(lm, hole)) return fail("หน้าตัดมัลเลียนนี้ตัน ไม่มีช่องให้ใส่เหล็กเสริม");
      const QString spec = reinfSpec(o, hole.width(), hole.height(), true);
      if (spec.isEmpty()) return fail("ช่องในมัลเลียนเล็กเกินไปสำหรับระยะเผื่อนี้");
      const double zLo = c.unit ? 0 : c.mullLo(i, k), zHi = c.unit ? c.H : c.mullHi(i, k);
      const gp_Pnt A = S.A.Translated(gp_Vec(S.d) * S.pos[k] + gp_Vec(Z) * zLo), B = A.Translated(gp_Vec(Z) * (zHi - zLo));
      out = Feature();
      out.type = FT::Member;
      out.S["group"] = "steel";
      out.S["kind"] = "reinf";
      out.S["sec"] = spec;
      out.S["in"] = QString("มัลเลียน ด้านที่ %1 เส้นที่ %2").arg(i + 1).arg(k + 1);
      out.P["host"] = f.id;
      out.S["at"] = QString("m:%1:%2").arg(i).arg(k);
      out.S["ax"] = QString("%1,%2,%3,%4,%5,%6").arg(A.X(), 0, 'f', 3).arg(A.Y(), 0, 'f', 3).arg(A.Z(), 0, 'f', 3).arg(B.X(), 0, 'f', 3).arg(B.Y(), 0, 'f', 3).arg(B.Z(), 0, 'f', 3);
      out.S["fit"] = QString("%1,%2,%3,%4").arg(hole.left()).arg(hole.top()).arg(hole.right()).arg(hole.bottom());
      out.P["roll"] = rollFor(Z, xM);
      out.P["ox"] = hole.center().x();
      out.P["oy"] = hole.center().y();
      out.P["a0"] = 0;
      out.P["len"] = zHi - zLo;
      reinfPlace(out);
      return true;
    }
    // a transom of the bay
    int sd = -1, bay = -1;
    CwCut cut;
    if (!curtainTransomAt(f, m, s, z, sd, bay, cut) || sd != i) continue;
    QVector<SkShape> lt;
    QRectF bt;
    if (!placed(cut.prof.isEmpty() ? f.s("t", "TR 65x100x2.2") : cut.prof, f.p("trot") + cut.opt.rot, (f.p("tflip") > 0.5) != cut.opt.flip, lt, bt, true,
                cut.opt.off))
      return fail("อ่านหน้าตัดทรานซัมไม่ได้");
    QRectF hole;
    if (!hollowOf(lt, hole)) return fail("หน้าตัดทรานซัมนี้ตัน ไม่มีช่องให้ใส่เหล็กเสริม");
    const QString spec = reinfSpec(o, hole.width(), hole.height(), false);
    if (spec.isEmpty()) return fail("ช่องในทรานซัมเล็กเกินไปสำหรับระยะเผื่อนี้");
    const double s0 = S.pos[bay], s1 = S.pos[bay + 1], m0 = c.transomFrom(S, bay), m1 = c.transomTo(S, bay);
    const double slope = (cut.zR - cut.zL) / (s1 - s0);
    const gp_Pnt A = S.A.Translated(gp_Vec(S.d) * m0 + gp_Vec(Z) * (cut.zL + slope * (m0 - s0)));
    const gp_Pnt B = S.A.Translated(gp_Vec(S.d) * m1 + gp_Vec(Z) * (cut.zL + slope * (m1 - s0)));
    if (A.Distance(B) < 10) return fail("ทรานซัมสั้นเกินไป");
    const gp_Dir ax(gp_Vec(A, B));
    const gp_Dir xT = side > 0 ? gp_Dir(-gp_Vec(Z)) : Z;
    gp_Vec xv = gp_Vec(xT) - gp_Vec(ax) * gp_Vec(xT).Dot(gp_Vec(ax));
    out = Feature();
    out.type = FT::Member;
    out.S["group"] = "steel";
    out.S["kind"] = "reinf";
    out.S["sec"] = spec;
    out.S["in"] = QString("ทรานซัม ด้านที่ %1 ช่องที่ %2 ที่ +%3").arg(i + 1).arg(bay + 1).arg(std::round((cut.zL + cut.zR) / 2));
    out.P["host"] = f.id;
    out.S["at"] = QString("t:%1:%2:%3").arg(i).arg(bay).arg(cut.org, 0, 'f', 1);
    out.S["ax"] = QString("%1,%2,%3,%4,%5,%6").arg(A.X(), 0, 'f', 3).arg(A.Y(), 0, 'f', 3).arg(A.Z(), 0, 'f', 3).arg(B.X(), 0, 'f', 3).arg(B.Y(), 0, 'f', 3).arg(B.Z(), 0, 'f', 3);
    out.S["fit"] = QString("%1,%2,%3,%4").arg(hole.left()).arg(hole.top()).arg(hole.right()).arg(hole.bottom());
    out.P["roll"] = rollFor(ax, gp_Dir(xv));
    out.P["ox"] = hole.center().x();
    out.P["oy"] = hole.center().y();
    // short of the mullions by the clearance at each end
    out.P["a0"] = std::min(o.clr, A.Distance(B) / 4);
    out.P["len"] = A.Distance(B) - 2 * out.p("a0");
    reinfPlace(out);
    return true;
  }
  return fail("คลิกที่มัลเลียน (เสา) หรือทรานซัมของผนังกระจก");
}

void curtainSetTransom(Feature& f, int side, int bay, double org, double z1, const QString& prof, const CwTrOpt& opt) {
  QStringList keep;
  for (const QString& part : f.s("to").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 4 && q[0].trimmed().toInt() == side && q[1].trimmed().toInt() == bay && std::abs(q[2].trimmed().toDouble() - org) < 1) continue;
    keep << part.trimmed();
  }
  if (std::abs(z1 - org) > 0.05 || !prof.trimmed().isEmpty() || opt.any()) {
    QString e = QString("%1|%2|%3|%4|%5").arg(side).arg(bay).arg(QString::number(org, 'f', 1), QString::number(z1, 'f', 1), prof.trimmed());
    if (opt.any()) {
      e += QString("|%1|%2|%3|%4").arg(QString::number(opt.rot, 'f', 0)).arg(opt.flip ? 1 : 0).arg(opt.gl).arg(QString::number(opt.bite, 'f', 1));
      if (std::abs(opt.off) > 0.01) e += "|" + QString::number(opt.off, 'f', 1);
    }
    keep << e;
  }
  if (keep.isEmpty()) f.S.remove("to");
  else f.S["to"] = keep.join("; ");
}

QVector<CwLayout::Pane> CwLayout::panes(bool all) const {
  QVector<Pane> out;
  const double gOut = gy + gt, e = edge();
  for (int i = 0; i < sides.size(); ++i) {
    const CwSide& S = sides[i];
    const int nb = S.pos.size() - 1;
    for (int k = 0; k < nb; ++k) {
      const double s0 = S.pos[k], s1 = S.pos[k + 1];
      if (s1 - s0 - wM < 1) continue;
      // inside the frame: the set gap from the members' middle web all round (end mullions too)
      double g0 = unit ? s0 + ug / 2 + gc : s0 + e, g1 = unit ? s1 - ug / 2 - gc : s1 - e;
      // at a corner: glass to glass (two mullions), up to the post, or as before (one mullion)
      if (k == 0 && S.c0 && corner == 1) g0 = S.convex0 ? -gOut * S.k0 : gy * S.k0;
      // one mullion at an outside corner stands across this side's glass plane (it is wider than the glass is out):
      // the glass starts behind it
      if (k == 0 && S.c0 && corner == 0 && S.convex0 && gy < wM / 2) g0 = std::max(g0, transomFrom(S, 0));
      if (k == nb - 1 && S.c1 && corner == 1) g1 = S.convex1 ? S.L + gy * S.k1 - 2 : S.L - gOut * S.k1;
      if (k == 0 && S.c0 && corner == 2 && S.hasG0) g0 = S.g0c;
      if (k == nb - 1 && S.c1 && corner == 2 && S.hasG1) g1 = S.g1c;
      auto zAt = [&](const CwCut& cut, double s) { return cut.zL + (cut.zR - cut.zL) * (s - s0) / (s1 - s0); };
      for (int bnd = 0; bnd < bands(); ++bnd) {
        const QVector<CwCut> cc = cuts(i, k, unit ? bnd : -1);
        for (int j = 0; j + 1 < cc.size(); ++j) {
          if (const Vent* v = unit ? nullptr : ventAt(i, k, cc[j].org); v && ventGeo(*v, cc[j], cc[j + 1]).why.isEmpty()) continue;  // a window's own glass
          // the glass runs on past a transom set so: one pane up to the next transom it stops at
          int t = j + 1;
          while (!unit && t + 1 < cc.size() && cc[t].opt.gl == 1 && !cc[t].byVent) ++t;
          // the glass stops the set gap short of the members' middle web (held at the front), or as the transom's own
          // section says
          auto eOf = [&](const CwCut& q) { return unit ? 10.0 : q.gone ? gc - q.half : q.ge >= 0 ? q.ge : e; };
          const double bl = zAt(cc[j], g0) + eOf(cc[j]), br = zAt(cc[j], g1) + eOf(cc[j]);
          const double tl = zAt(cc[t], g0) - eOf(cc[t]), tr = zAt(cc[t], g1) - eOf(cc[t]);
          const int j0 = j;
          j = t - 1;
          if (tl - bl < 20 || tr - br < 20) continue;
          if (!all && !unit && paneGone(i, k, cc[j0].org)) continue;  // taken out by hand
          // split left / right by short uprights: a pane each side, the set gap from each upright's middle web
          QVector<double> cutsAt{g0};
          for (double x : unit ? QVector<double>() : subsIn(i, k, cc[j0].org)) cutsAt << x - e << x + e;
          cutsAt << g1;
          for (int q = 0; q + 1 < cutsAt.size(); q += 2) {
            const double a = cutsAt[q], b = cutsAt[q + 1];
            if (b - a < 20) continue;
            auto lin = [&](double v0, double v1, double x) { return v0 + (v1 - v0) * (x - g0) / (g1 - g0); };
            out.push_back({i, {{a, lin(bl, br, a)}, {b, lin(bl, br, b)}, {b, lin(tl, tr, b)}, {a, lin(tl, tr, a)}}, k, cc[j0].org, glassAt(i, k, cc[j0].org)});
          }
        }
      }
    }
  }
  return out;
}

QVector<TrussBar> trussBars(const gp_Pnt& A, const gp_Pnt& B, double depth, double panel, int web, bool endPosts, bool down) {
  QVector<TrussBar> out;
  const gp_Vec ab(A, B);
  const double L = ab.Magnitude();
  if (L < 100 || depth < 10) return out;
  const gp_Dir d(ab);
  // up in the upright plane through the chord, square to it
  gp_Vec up = gp_Vec(0, 0, 1) - gp_Vec(d) * d.Z();
  if (up.Magnitude() < 1e-6) up = gp_Vec(1, 0, 0) - gp_Vec(d) * d.X();
  up.Normalize();
  if (down) up.Reverse();
  const gp_Vec h = up * depth;
  const int n = std::max(1, int(std::lround(L / std::max(100.0, panel))));
  auto bot = [&](int i) { return gp_Pnt(A.XYZ() + ab.XYZ() * (double(i) / n)); };
  auto top = [&](int i) { return bot(i).Translated(h); };
  out.push_back({A, B, 0});
  out.push_back({A.Translated(h), B.Translated(h), 1});
  QSet<int> uprights;
  if (endPosts) uprights << 0 << n;
  switch (web) {
    case 0:
    case 1:
      // zigzag: bottom and top nodes in turn
      for (int i = 0; i < n; ++i) {
        const bool fromBottom = i % 2 == 0;
        out.push_back({fromBottom ? bot(i) : top(i), fromBottom ? top(i + 1) : bot(i + 1), 2});
        if (web == 1 && i > 0) uprights << i;
      }
      break;
    case 2:
    case 3:
      // Pratt: diagonals falling to the middle (pulled) · Howe: rising to it (pushed); uprights at every node
      for (int i = 0; i < n; ++i) {
        const bool left = (i + 0.5) < n / 2.0;
        const bool fallIn = web == 2;
        // left half: Pratt top(i) -> bot(i+1); Howe bot(i) -> top(i+1); the right half mirrored
        const bool topFirst = left == fallIn;
        out.push_back({topFirst ? top(i) : bot(i), topFirst ? bot(i + 1) : top(i + 1), 2});
      }
      for (int i = 1; i < n; ++i) uprights << i;
      break;
    default:
      for (int i = 1; i < n; ++i) uprights << i;
      break;
  }
  QList<int> us = uprights.values();
  std::sort(us.begin(), us.end());
  for (int i : us) out.push_back({bot(i), top(i), 3});
  return out;
}

double memberLength(const Feature& f) {
  double L = 0;
  for (int i = 1; i < f.p3.size(); ++i) L += f.p3[i - 1].Distance(f.p3[i]);
  if (f.p("closed") > 0.5 && f.p3.size() >= 3) L += f.p3.last().Distance(f.p3.first());
  return L;
}

gp_Pnt memberPointAt(const Feature& f, double s) {
  QVector<gp_Pnt> p = f.p3;
  if (f.p("closed") > 0.5 && p.size() >= 3) p << p.first();
  if (p.isEmpty()) return gp_Pnt();
  for (int i = 1; i < p.size(); ++i) {
    const double L = p[i - 1].Distance(p[i]);
    if (s <= L || i + 1 == p.size()) {
      const double t = L < 1e-9 ? 0 : std::clamp(s / L, 0.0, 1.0);
      return gp_Pnt(p[i - 1].XYZ() + (p[i].XYZ() - p[i - 1].XYZ()) * t);
    }
    s -= L;
  }
  return p.last();
}

bool memberSplit(const Feature& f, const gp_Pnt& at, Feature& first, Feature& second, QString* why) {
  const bool ring = f.p("closed") > 0.5 && f.p3.size() >= 3;
  QVector<gp_Pnt> p = f.p3;
  if (ring) p << p.first();
  if (p.size() < 2) {
    if (why) *why = "ท่อนนี้ไม่มีแนว";
    return false;
  }
  // the nearest point on the path
  int seg = -1;
  double best = 1e300, tBest = 0, along = 0, s = 0;
  for (int i = 1; i < p.size(); ++i) {
    const gp_Vec d(p[i - 1], p[i]);
    const double L2 = d.SquareMagnitude();
    if (L2 < 1e-12) continue;
    const double t = std::clamp(gp_Vec(p[i - 1], at).Dot(d) / L2, 0.0, 1.0);
    const gp_Pnt q(p[i - 1].XYZ() + d.XYZ() * t);
    if (q.Distance(at) < best) best = q.Distance(at), seg = i, tBest = t, along = s + std::sqrt(L2) * t;
    s += std::sqrt(L2);
  }
  if (seg < 0) return false;
  const gp_Pnt P(p[seg - 1].XYZ() + (p[seg].XYZ() - p[seg - 1].XYZ()) * tBest);
  // what comes before and after the cut (a point on a corner belongs to both)
  QVector<gp_Pnt> a = p.mid(0, seg), b = p.mid(seg);
  if (a.last().Distance(P) > 0.5) a << P;
  if (b.first().Distance(P) > 0.5) b.prepend(P);
  first = f;
  first.P.remove("closed");
  if (ring) {
    // a ring opens where it is cut: one piece from the cut round to the cut
    QVector<gp_Pnt> o = b;
    for (int i = 1; i < a.size(); ++i) o << a[i];
    first.p3 = o;
    second = Feature();
    if (why) *why = QString("เปิดวงที่จุดตัด · ยาว %1 มม. (ตัดอีกครั้งเพื่อแบ่งเป็น 2 ท่อน)").arg(memberLength(first), 0, 'f', 0);
    return true;
  }
  if (along < 5 || s - along < 5) {
    if (why) *why = "ตรงปลายท่อนพอดี: ไม่มีอะไรให้ตัด";
    return false;
  }
  first.p3 = a;
  second = f;
  second.id = 0, second.body = 0, second.body2 = 0, second.body3 = 0;
  second.err.clear();
  second.p3 = b;
  if (why) *why = QString("ตัดแล้ว: ท่อน 1 ยาว %1 · ท่อน 2 ยาว %2 มม.").arg(memberLength(first), 0, 'f', 0).arg(memberLength(second), 0, 'f', 0);
  return true;
}

bool memberJoin(const Feature& a, const Feature& b, Feature& out, QString* why) {
  if (a.type != FT::Member || b.type != FT::Member || a.p3.size() < 2 || b.p3.size() < 2) return false;
  if (a.p("closed") > 0.5 || b.p("closed") > 0.5) {
    if (why) *why = "ท่อนที่เป็นวงปิดต่อไม่ได้";
    return false;
  }
  if (a.s("sec") != b.s("sec")) {
    if (why) *why = QString("หน้าตัดไม่เหมือนกัน (%1 กับ %2)").arg(a.s("sec"), b.s("sec"));
    return false;
  }
  QVector<gp_Pnt> pa = a.p3, pb = b.p3;
  // ends that meet: the pair closest together, turned so a runs into b
  struct Way {
    bool ra, rb;
    double d;
  };
  QVector<Way> ways{{false, false, pa.last().Distance(pb.first())},
                    {false, true, pa.last().Distance(pb.last())},
                    {true, false, pa.first().Distance(pb.first())},
                    {true, true, pa.first().Distance(pb.last())}};
  std::sort(ways.begin(), ways.end(), [](const Way& x, const Way& y) { return x.d < y.d; });
  const Way w = ways.first();
  if (w.ra) std::reverse(pa.begin(), pa.end());
  if (w.rb) std::reverse(pb.begin(), pb.end());
  if (w.d > 1) {
    // apart: only when both lie on one straight line (the gap filled)
    const gp_Vec da(pa[pa.size() - 2], pa.last()), db(pb.first(), pb[1]), gap(pa.last(), pb.first());
    const bool inLine = da.Magnitude() > 1e-9 && db.Magnitude() > 1e-9 && da.IsParallel(db, 1e-4) && da.Dot(db) > 0 &&
                        gap.Dot(da) > 0 && gap.Crossed(da).Magnitude() / da.Magnitude() < 1;
    if (!inLine) {
      if (why) *why = QString("ปลายไม่ชนกัน (ห่าง %1 มม.) และไม่อยู่แนวเดียวกัน").arg(w.d, 0, 'f', 0);
      return false;
    }
  }
  QVector<gp_Pnt> p = pa;
  for (int i = w.d > 1 ? 0 : 1; i < pb.size(); ++i) p << pb[i];
  // a point where the line runs straight on is dropped: one straight piece, not two
  QVector<gp_Pnt> q;
  for (const gp_Pnt& x : p) {
    if (q.size() >= 2) {
      const gp_Vec u(q[q.size() - 2], q.last()), v(q.last(), x);
      if (u.Magnitude() > 1e-9 && v.Magnitude() > 1e-9 && u.IsParallel(v, 1e-6) && u.Dot(v) > 0) {
        q.last() = x;
        continue;
      }
    }
    if (!q.isEmpty() && q.last().Distance(x) < 0.5) continue;
    q << x;
  }
  out = a;
  out.p3 = q;
  if (why) *why = QString("ต่อเป็นท่อนเดียว ยาว %1 มม.").arg(memberLength(out), 0, 'f', 0);
  return true;
}

QVector<double> curtainFloors(const Feature& f) {
  const double H = std::max(300.0, f.h);
  QVector<double> v{0};
  if (f.p("lvlset") > 0.5) {
    // floor levels set one by one (from the wall's base), for walls of many floors that are not all alike
    QVector<double> z = nums(f.s("lvls"));
    std::sort(z.begin(), z.end());
    for (double x : z)
      if (x > 100 && x < H - 100 && x - v.last() > 50) v << x;
  } else {
    const double fh = std::max(500.0, f.p("fh", 3500));
    for (double z = fh; z < H - 1; z += fh) v << z;
  }
  return v;
}

double curtainBase(const Feature& f) {
  if (f.pts.isEmpty()) return 0;
  const gp_Pnt A = f.pl.at(f.pts[0].x(), f.pts[0].y());
  return std::abs(f.pl.n.Z()) > 0.99 ? A.Z() : 0;
}

QString levelText(double z) {
  const double r = std::round(z);
  if (std::abs(r) < 0.5) return QString::fromUtf8("±0");
  return (r > 0 ? QString("+") : QString("-")) + QLocale(QLocale::English).toString(std::abs(r), 'f', 0);
}

bool curtainPoint(const Feature& f, const gp_Pnt& p, double& s, double& z) {
  double best = 1e18, run = 0;
  bool ok = false;
  for (int i = 0; i + 1 < f.pts.size(); ++i) {
    const gp_Pnt A = f.pl.at(f.pts[i].x(), f.pts[i].y()), B = f.pl.at(f.pts[i + 1].x(), f.pts[i + 1].y());
    const double L = A.Distance(B);
    if (L < 1) continue;
    const gp_Vec d(A, B);
    const gp_Vec w(A, p);
    const double h = w.Dot(gp_Vec(f.pl.n));
    double t = w.Dot(d) / (L * L);
    t = std::clamp(t, 0.0, 1.0);
    const gp_Pnt q = A.Translated(d * t).Translated(gp_Vec(f.pl.n) * h);
    const double dist = q.Distance(p);
    if (dist < best) {
      best = dist;
      s = run + t * L;
      z = h;
      ok = true;
    }
    run += L;
  }
  return ok;
}

bool addTransomLine(Feature& f, double s0, double z0, double s1, double z1) {
  QVector<QVector<double>> v = transomLines(f.s("tl"));
  if (std::abs(s1 - s0) < 1) return false;
  if (s1 < s0) {
    std::swap(s0, s1);
    std::swap(z0, z1);
  }
  v.push_back({s0, z0, s1, z1});
  f.S["tl"] = transomText(v);
  return true;
}

bool removeTransomNear(Feature& f, const Model& m, double s, double z, double tol, double* line) {
  // a drawn line first, then a level transom (every bay)
  QVector<QVector<double>> v = transomLines(f.s("tl"));
  int best = -1;
  double bd = tol;
  for (int i = 0; i < v.size(); ++i) {
    if (s < v[i][0] - tol || s > v[i][2] + tol) continue;
    const double zz = v[i][1] + (v[i][3] - v[i][1]) * (std::clamp(s, v[i][0], v[i][2]) - v[i][0]) / (v[i][2] - v[i][0]);
    if (std::abs(zz - z) < bd) {
      bd = std::abs(zz - z);
      best = i;
    }
  }
  if (best >= 0) {
    if (line)
      for (int k = 0; k < 4; ++k) line[k] = v[best][k];
    v.remove(best);
    f.S["tl"] = transomText(v);
    return true;
  }
  (void)m;
  QVector<double> keep;
  bool gone = false;
  for (double t : nums(f.s("tr", "1200"))) {
    if (!gone && std::abs(t - z) < tol) {
      gone = true;
      if (line) {
        double total = 0;
        for (int i = 0; i + 1 < f.pts.size(); ++i) total += QLineF(f.pts[i], f.pts[i + 1]).length();
        line[0] = 0, line[1] = t, line[2] = total, line[3] = t;
      }
      continue;
    }
    keep.push_back(t);
  }
  if (!gone) return false;
  QStringList parts;
  for (double t : keep) parts << QString::number(t, 'f', 0);
  f.S["tr"] = parts.isEmpty() ? QString("0") : parts.join(", ");
  return true;
}

bool curtainEdit(Feature& f, const Model& m, int mode, double s, double z, double ang, bool bayOnly, double snap, double line[4], QString* what) {
  const CwLayout c = curtainLayout(f, m);
  if (c.sides.isEmpty()) return false;
  const double total = c.sides.last().s + c.sides.last().L;
  auto say = [&](const QString& t) {
    if (what) *what = t;
  };
  if (mode == 3) {
    // on a mullion / short upright (not on a transom): that upright goes, the cells either side become one
    {
      int sd = -1, bay = -1;
      CwCut cut;
      if (!curtainTransomAt(f, m, s, z, sd, bay, cut)) {
        Feature g = f;
        QString w;
        double at = 0;
        if (curtainRemoveUpright(g, m, s, z, &w, &at)) {
          f = g;
          line[0] = line[2] = at, line[1] = 0, line[3] = c.H;
          say(w);
          return true;
        }
        if (!w.isEmpty()) {
          say(w);
          return false;
        }
      }
    }
    if (!removeTransomNear(f, m, s, z, std::max(60.0, c.wT), line)) {
      say("ไม่มีทรานซัมตรงนี้ · ชี้ที่ทรานซัมที่จะลบ");
      return false;
    }
    say("ลบทรานซัม");
    return true;
  }
  if (mode != 1) return false;
  const double base = curtainBase(f);
  if (snap > 0.5) z = std::round((z + base) / snap) * snap - base;  // a round level from ±0.00
  double s0 = 0, s1 = total;
  if (bayOnly) {
    bool found = false;
    for (const CwSide& S : c.sides)
      for (int k = 0; k + 1 < S.pos.size() && !found; ++k)
        if (s >= S.s + S.pos[k] - 1 && s <= S.s + S.pos[k + 1] + 1) {
          s0 = S.s + S.pos[k], s1 = S.s + S.pos[k + 1];
          found = true;
        }
    if (!found) return false;
  }
  const double t = std::tan(std::clamp(ang, -75.0, 75.0) * M_PI / 180);
  const double z0 = z + t * (s0 - s), z1 = z + t * (s1 - s);
  if (std::min(z0, z1) < c.wT * 1.5 || std::max(z0, z1) > c.H - c.wT * 1.5) {
    say("ทรานซัมเลยขอบผนัง · ลดมุมเอียง หรือคลิกให้ห่างขอบบน / ล่าง");
    return false;
  }
  line[0] = s0, line[1] = z0, line[2] = s1, line[3] = z1;
  const QString at = QString(" ที่ระดับ %1").arg(levelText(z + base));
  const QString sl = std::abs(ang) > 0.01 ? QString(" เอียง %1°").arg(QString::number(ang, 'g', 3)) : QString();
  if (!bayOnly && std::abs(ang) < 0.01) {
    QVector<double> trs = nums(f.s("tr", "1200"));
    for (double q : trs)
      if (std::abs(q - z) < c.wT) {
        say("มีทรานซัมที่ระดับนี้แล้ว");
        return false;
      }
    trs.push_back(z);
    std::sort(trs.begin(), trs.end());
    QStringList parts;
    for (double q : trs)
      if (q > 0.5) parts << QString::number(q, 'f', 0);
    f.S["tr"] = parts.join(", ");
    say("เพิ่มทรานซัมทั้งแนว" + at);
    return true;
  }
  if (!addTransomLine(f, s0, z0, s1, z1)) return false;
  say((bayOnly ? "เพิ่มทรานซัมช่องนี้" : "เพิ่มทรานซัมทั้งแนว") + sl + at);
  return true;
}

// per-bay settings of one side when a bay line is added inside bay k (both halves keep bay k's transoms and glass, a
// window stays in the left half) or line k is taken out (bay k's own settings go, bay k-1 spans both); the brackets
// are kept by mullion line
static void remapBays(Feature& f, int side, int k, bool added) {
  for (const char* key : {"to", "ng", "gsp", "vent"}) {
    QStringList out;
    for (const QString& part : f.s(key).split(';', Qt::SkipEmptyParts)) {
      QStringList q = part.split('|');
      if (q.size() < 2 || q[0].trimmed().toInt() != side || q[1].trimmed().toInt() < 0) {
        out << part;
        continue;
      }
      const int b = q[1].trimmed().toInt();
      QVector<int> to;
      if (added) to = b < k ? QVector<int>{b} : b == k ? QVector<int>{k, k + 1} : QVector<int>{b + 1};
      else if (b < k) to = {b};
      else if (b > k) to = {b - 1};
      for (int nb : to) {
        if (QString(key) == "vent" && added && nb == k + 1) continue;
        q[1] = QString::number(nb);
        out << q.join('|');
      }
    }
    if (out.isEmpty()) f.S.remove(key);
    else f.S[key] = out.join(';');
  }
  QStringList out;
  for (const QString& part : f.s("brk").split(';', Qt::SkipEmptyParts)) {
    QStringList q = part.split('|');
    if (q.size() < 2 || q[0].trimmed().toInt() != side || q[1].trimmed().toInt() < 0) {
      out << part;
      continue;
    }
    int l = q[1].trimmed().toInt();
    if (added) {
      if (l > k) ++l;
    } else {
      if (l == k) continue;
      if (l > k) --l;
    }
    q[1] = QString::number(l);
    out << q.join('|');
  }
  if (out.isEmpty()) f.S.remove("brk");
  else f.S["brk"] = out.join(';');
}

// an upright in one cell, over cells from the one at z to the one at z2 (span), or a mullion the full height
static bool addUpright(Feature& f, const Model& m, double s, double z, double z2, bool span, bool cellOnly, int how, double typed, double snap,
                       QString* what, double* at) {
  auto say = [&](const QString& t) {
    if (what) *what = t;
  };
  const CwLayout c = curtainLayout(f, m);
  if (c.unit) {
    say("ผนังยูนิไทซ์: แบ่งช่องด้วยระยะเสา / จำนวนช่องในแผงค่าของผนัง");
    return false;
  }
  int sd = -1, bay = -1;
  CwCut bot, top;
  if (!curtainCellAt(f, m, s, z, sd, bay, bot, top)) {
    say("ชี้ในช่องของผนังกระจก ตรงที่จะแบ่งซ้าย-ขวา");
    return false;
  }
  const CwSide& S = c.sides[sd];
  const double a = S.pos[bay], b = S.pos[bay + 1];
  // the cells it stands in (one, or from the cell at z to the one at z2)
  double org0 = bot.org, org1 = bot.org;
  QVector<double> orgs{bot.org};
  if (span) {
    int sd2 = -1, bay2 = -1;
    CwCut bot2, top2;
    if (!curtainCellAt(f, m, s, z2, sd2, bay2, bot2, top2) || sd2 != sd || bay2 != bay) {
      say("ช่องบน-ล่างต้องอยู่ในช่องเสาเดียวกัน (แนวตั้งเดียวกัน)");
      return false;
    }
    const QVector<CwCut> cc = c.cuts(sd, bay, -1);
    int j0 = -1, j1 = -1;
    for (int j = 0; j + 1 < cc.size(); ++j) {
      if (std::abs(cc[j].org - bot.org) < 1) j0 = j;
      if (std::abs(cc[j].org - bot2.org) < 1) j1 = j;
    }
    if (j0 < 0 || j1 < 0) return false;
    if (j1 < j0) std::swap(j0, j1);
    orgs.clear();
    for (int j = j0; j <= j1; ++j) {
      if (c.ventAt(sd, bay, cc[j].org)) {
        say("มีหน้าต่าง / ประตูในช่องที่เสาผ่าน · เลือกช่วงอื่น");
        return false;
      }
      orgs << cc[j].org;
    }
    org0 = cc[j0].org, org1 = cc[j1].org;
  }
  double lo = a, hi = b;
  double x = s - S.s;
  if (cellOnly)
    for (double o : orgs)
      for (double q : c.subsIn(sd, bay, o)) (q < x ? lo : hi) = q < x ? std::max(lo, q) : std::min(hi, q);
  if (how == 0) x = (lo + hi) / 2;
  else if (how == 2) x = lo + typed;
  else if (snap > 0.5) x = lo + std::round((x - lo) / snap) * snap;
  const double clear = cellOnly ? c.wM / 2 + c.wT / 2 + 40 : c.wM + 40;
  if (x - lo < clear || hi - x < clear) {
    say(QString("ห่างเสาข้างๆ น้อยเกินไป (ช่องกว้าง %1 มม.)").arg(hi - lo, 0, 'f', 0));
    return false;
  }
  if (at) *at = S.s + x;
  if (cellOnly) {
    QStringList parts = f.s("sm").split(';', Qt::SkipEmptyParts);
    if (org1 > org0 + 1) parts << QString("%1|%2|%3|%4").arg(sd).arg(x, 0, 'f', 1).arg(org0, 0, 'f', 1).arg(org1, 0, 'f', 1);
    else parts << QString("%1|%2|%3").arg(sd).arg(x, 0, 'f', 1).arg(org0, 0, 'f', 1);
    f.S["sm"] = parts.join(';');
    if (orgs.size() > 1)
      say(QString("เสายืด %1 ผ่าน %2 ช่อง (ทรานซัมระหว่างทางขาดที่เสา) ห่างเสาซ้าย %3 มม. · คลิกเสาด้วยเลือก เพื่อยืด / หด")
              .arg(f.s("t", "TR 65x100x2.2"))
              .arg(orgs.size())
              .arg(x - lo, 0, 'f', 0));
    else
      say(QString("แบ่งช่องนี้ซ้าย-ขวา (เสาย่อย %1 ห่างเสาซ้าย %2 มม.) · กระจกแยกเป็น 2 บาน").arg(f.s("t", "TR 65x100x2.2")).arg(x - lo, 0, 'f', 0));
    return true;
  }
  // a line taken out here before comes back; else a new one
  QStringList mx = f.s("mx").split(';', Qt::SkipEmptyParts), keep;
  bool back = false;
  for (const QString& part : mx) {
    const QStringList q = part.split('|');
    if (q.size() >= 2 && q[0].toInt() == sd && std::abs(q[1].toDouble() - x) < c.wM) back = true;
    else keep << part;
  }
  if (back) {
    if (keep.isEmpty()) f.S.remove("mx");
    else f.S["mx"] = keep.join(';');
  } else {
    QStringList ma = f.s("ma").split(';', Qt::SkipEmptyParts);
    ma << QString("%1|%2").arg(sd).arg(x, 0, 'f', 1);
    f.S["ma"] = ma.join(';');
  }
  remapBays(f, sd, bay, true);
  say(back ? QString("ใส่เสาคืนแล้ว") : QString("เพิ่มเสาเต็มความสูง ห่างเสาซ้าย %1 มม. · ช่องนี้แบ่งเป็น 2 ช่อง").arg(x - a, 0, 'f', 0));
  return true;
}

bool curtainAddUpright(Feature& f, const Model& m, double s, double z, bool cellOnly, int how, double typed, double snap, QString* what, double* at) {
  return addUpright(f, m, s, z, z, false, cellOnly, how, typed, snap, what, at);
}

bool curtainAddUprightSpan(Feature& f, const Model& m, double s, double z0, double z1, int how, double typed, double snap, QString* what, double* at) {
  return addUpright(f, m, s, z0, z1, true, true, how, typed, snap, what, at);
}

// the short upright entry of "sm" at (s, z): its index, side, cell span and the bay's cuts
namespace {
struct SubHit {
  int idx = -1, side = -1, bay = -1, j0 = 0, j1 = 0;
  double x = 0;
  QVector<CwCut> cc;
};
}  // namespace
static SubHit subAt(const Feature& f, const Model& m, const CwLayout& c, double s, double z) {
  SubHit h;
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    const double x = s - S.s;
    for (int k = 0; k + 1 < S.pos.size(); ++k) {
      if (x < S.pos[k] || x > S.pos[k + 1]) continue;
      const QVector<CwCut> cc = c.cuts(i, k, -1);
      const double t = (x - S.pos[k]) / std::max(1.0, S.pos[k + 1] - S.pos[k]);
      auto zAt = [&](const CwCut& q) { return q.zL + (q.zR - q.zL) * t; };
      const QStringList sm = f.s("sm").split(';', Qt::SkipEmptyParts);
      for (int n = 0; n < sm.size(); ++n) {
        const QStringList q = sm[n].split('|');
        if (q.size() < 3 || q[0].toInt() != i || std::abs(q[1].toDouble() - x) > c.wT / 2 + 30) continue;
        const double o0 = q[2].toDouble(), o1 = q.size() >= 4 ? std::max(o0, q[3].toDouble()) : o0;
        int j0 = -1, j1 = -1;
        for (int j = 0; j + 1 < cc.size(); ++j) {
          if (std::abs(cc[j].org - o0) < 1) j0 = j;
          if (std::abs(cc[j].org - o1) < 1) j1 = j;
        }
        if (j0 < 0) continue;
        j1 = std::max(j0, j1);
        // anywhere from its bottom transom to its top one (through the transoms between)
        if (z < zAt(cc[j0]) - cc[j0].half - 5 || z > zAt(cc[j1 + 1]) + cc[j1 + 1].half + 5) continue;
        h.idx = n, h.side = i, h.bay = k, h.j0 = j0, h.j1 = j1, h.x = q[1].toDouble(), h.cc = cc;
        return h;
      }
    }
  }
  return h;
}

int curtainUprightCells(const Feature& f, const Model& m, double s, double z, int* cellsInBay) {
  const CwLayout c = curtainLayout(f, m);
  const SubHit h = subAt(f, m, c, s, z);
  if (h.idx < 0) return 0;
  if (cellsInBay) *cellsInBay = int(h.cc.size()) - 1;
  return h.j1 - h.j0 + 1;
}

bool curtainStretchUpright(Feature& f, const Model& m, double s, double z, int down, int up, QString* what) {
  auto say = [&](const QString& t) {
    if (what) *what = t;
  };
  const CwLayout c = curtainLayout(f, m);
  const SubHit h = subAt(f, m, c, s, z);
  if (h.idx < 0) {
    say("ไม่พบเสาย่อยตรงนี้");
    return false;
  }
  const int n = int(h.cc.size()) - 1;
  const int j0 = std::max(0, h.j0 - down), j1 = std::min(n - 1, h.j1 + up);
  if (j0 == h.j0 && j1 == h.j1) {
    say(down > 0 ? QString("ล่างสุดแล้ว (ถึงคานล่างของผนัง)") : up > 0 ? QString("บนสุดแล้ว (ถึงคานบนของผนัง)") : QString("ไม่มีอะไรเปลี่ยน"));
    return false;
  }
  if (j1 < j0) {
    say("เหลือช่องเดียวแล้ว หดอีกไม่ได้ (ลบเสาได้ด้วย Delete)");
    return false;
  }
  // nothing else in the cells it now reaches: a window, or another upright too near
  for (int j = j0; j <= j1; ++j) {
    if (j >= h.j0 && j <= h.j1) continue;
    if (c.ventAt(h.side, h.bay, h.cc[j].org)) {
      say("มีหน้าต่าง / ประตูในช่องที่จะยืดไป");
      return false;
    }
    for (double q : c.subsIn(h.side, h.bay, h.cc[j].org))
      if (std::abs(q - h.x) < c.wT + 40) {
        say("มีเสาย่อยอื่นอยู่ใกล้ในช่องที่จะยืดไป");
        return false;
      }
  }
  QStringList sm = f.s("sm").split(';', Qt::SkipEmptyParts);
  const double o0 = h.cc[j0].org, o1 = h.cc[j1].org;
  sm[h.idx] = j1 > j0 ? QString("%1|%2|%3|%4").arg(h.side).arg(h.x, 0, 'f', 1).arg(o0, 0, 'f', 1).arg(o1, 0, 'f', 1)
                      : QString("%1|%2|%3").arg(h.side).arg(h.x, 0, 'f', 1).arg(o0, 0, 'f', 1);
  f.S["sm"] = sm.join(';');
  say(QString("เสาย่อยผ่าน %1 ช่อง%2").arg(j1 - j0 + 1).arg(j1 > j0 ? QString(" (ทรานซัมระหว่างทางขาดที่เสา)") : QString()));
  return true;
}

bool curtainUprightFull(Feature& f, const Model& m, double s, double z, QString* what) {
  const CwLayout c = curtainLayout(f, m);
  const SubHit h = subAt(f, m, c, s, z);
  if (h.idx < 0) {
    if (what) *what = "ไม่พบเสาย่อยตรงนี้";
    return false;
  }
  Feature g = f;
  QStringList sm = g.s("sm").split(';', Qt::SkipEmptyParts);
  sm.removeAt(h.idx);
  if (sm.isEmpty()) g.S.remove("sm");
  else g.S["sm"] = sm.join(';');
  // a point in its lowest cell, at the upright
  const CwSide& S = c.sides[h.side];
  const double t = (h.x - S.pos[h.bay]) / std::max(1.0, S.pos[h.bay + 1] - S.pos[h.bay]);
  auto zAt = [&](const CwCut& q) { return q.zL + (q.zR - q.zL) * t; };
  const double zc = (zAt(h.cc[h.j0]) + zAt(h.cc[h.j0 + 1])) / 2;
  if (!addUpright(g, m, S.s + h.x, zc, zc, false, false, 1, 0, 0, what, nullptr)) return false;
  f = g;
  if (what) *what = "เป็นเสาเต็มความสูงแล้ว · ช่องนี้แบ่งเป็น 2 ช่องตลอดแนว";
  return true;
}

bool curtainUprightToCell(Feature& f, const Model& m, double s, double z, QString* what) {
  Feature g = f;
  double at = s;
  if (!curtainRemoveUpright(g, m, s, z, what, &at)) return false;
  if (!addUpright(g, m, at, z, z, false, true, 1, 0, 0, what, nullptr)) return false;
  f = g;
  if (what) *what = "เป็นเสาย่อยเฉพาะช่องนี้แล้ว · ช่องอื่นในแนวนี้รวมเป็นช่องเดียว · คลิกเสาเพื่อยืด / หด";
  return true;
}

bool curtainRemoveUpright(Feature& f, const Model& m, double s, double z, QString* what, double* at) {
  auto say = [&](const QString& t) {
    if (what) *what = t;
  };
  const CwLayout c = curtainLayout(f, m);
  int sd = -1, bay = -1;
  CwCut bot, top;
  if (!curtainCellAt(f, m, s, z, sd, bay, bot, top)) {
    // on a mullion the point may be just outside both cells: try a little to each side
    for (double d : {c.wM / 2 + 5, -(c.wM / 2 + 5)})
      if (curtainCellAt(f, m, s + d, z, sd, bay, bot, top)) break;
    if (sd < 0) return false;
  }
  const CwSide& S = c.sides[sd];
  const double x = s - S.s;
  // a short upright in this cell
  QStringList sm = f.s("sm").split(';', Qt::SkipEmptyParts);
  for (int i = 0; i < sm.size(); ++i) {
    const QStringList q = sm[i].split('|');
    if (q.size() < 3 || q[0].toInt() != sd) continue;
    const double o0 = q[2].toDouble(), o1 = q.size() >= 4 ? std::max(o0, q[3].toDouble()) : o0;
    if (bot.org < o0 - 1 || bot.org > o1 + 1) continue;
    if (std::abs(q[1].toDouble() - x) > c.wT / 2 + 30) continue;
    if (at) *at = S.s + q[1].toDouble();
    sm.removeAt(i);
    if (sm.isEmpty()) f.S.remove("sm");
    else f.S["sm"] = sm.join(';');
    say("ลบเสาย่อยแล้ว · กระจกช่องนี้กลับเป็นบานเดียว");
    return true;
  }
  // a mullion: the nearest line
  int k = -1;
  for (int q = 0; q < S.pos.size(); ++q)
    if (std::abs(S.pos[q] - x) < c.wM / 2 + 30 && (k < 0 || std::abs(S.pos[q] - x) < std::abs(S.pos[k] - x))) k = q;
  if (k < 0) return false;
  if (at) *at = S.s + S.pos[k];
  if (k == 0 || k + 1 == S.pos.size()) {
    say("เสาริม / เสามุม ลบไม่ได้ (แก้แนวผนังแทน) · ลบได้เฉพาะเสากลาง");
    return false;
  }
  QStringList ma = f.s("ma").split(';', Qt::SkipEmptyParts), keep;
  bool mine = false;
  for (const QString& part : ma) {
    const QStringList q = part.split('|');
    if (q.size() >= 2 && q[0].toInt() == sd && std::abs(q[1].toDouble() - S.pos[k]) < 3) mine = true;
    else keep << part;
  }
  if (mine) {
    if (keep.isEmpty()) f.S.remove("ma");
    else f.S["ma"] = keep.join(';');
  } else {
    QStringList mx = f.s("mx").split(';', Qt::SkipEmptyParts);
    mx << QString("%1|%2").arg(sd).arg(S.pos[k], 0, 'f', 3);
    f.S["mx"] = mx.join(';');
  }
  remapBays(f, sd, k, false);
  say(QString("ลบเสาแล้ว · ช่องซ้ายและขวารวมเป็นช่องเดียว กว้าง %1 มม.").arg(S.pos[k + 1] - S.pos[k - 1], 0, 'f', 0));
  return true;
}

bool curtainOpenCell(Feature& f, const Model& m, double s, double z, bool sillToo, QString* what) {
  int sd = -1, bay = -1;
  CwCut bot, top;
  if (!curtainCellAt(f, m, s, z, sd, bay, bot, top)) {
    if (what) *what = "ชี้ในช่องที่จะเปิด";
    return false;
  }
  curtainSetPane(f, sd, bay, bot.org, false);
  const CwLayout c = curtainLayout(f, m);
  const QVector<CwCut> cc = c.cuts(sd, bay, -1);
  const bool sill = !cc.isEmpty() && std::abs(cc.first().org - bot.org) < 1;
  if (sillToo && sill) curtainSetTransom(f, sd, bay, bot.org, bot.org, "-");
  if (what)
    *what = sillToo && sill ? QString("เปิดช่องโล่งแล้ว (ไม่มีกระจก ไม่มีคานล่าง เดินผ่านได้)") : QString("เปิดช่องโล่งแล้ว (เอากระจกออก โครงอยู่ครบ)");
  return true;
}

double modelRay(const Model& m, const gp_Pnt& p, const gp_Dir& d, double reach, int glass, bool farthest) {
  Bnd_Box rb;
  rb.Add(p);
  rb.Add(p.Translated(gp_Vec(d) * reach));
  const gp_Lin L(p, d);
  double best = farthest ? -1 : reach;
  for (auto it = m.shape.constBegin(); it != m.shape.constEnd(); ++it) {
    if (it.value().IsNull()) continue;
    const Body* bd = nullptr;
    for (const Body& q : m.bodies)
      if (q.id == it.key()) bd = &q;
    if (bd && !bd->visible) continue;
    const bool isGlass = bd && bd->mat.contains("glass");
    if ((glass > 0 && !isGlass) || (glass < 0 && isGlass)) continue;
    TopoDS_Shape s = it.value();
    if (bd && bd->place.Form() != gp_Identity) s = s.Moved(TopLoc_Location(bd->place));
    Bnd_Box b;
    BRepBndLib::Add(s, b);
    if (b.IsVoid() || b.IsOut(rb)) continue;
    IntCurvesFace_ShapeIntersector x;
    x.Load(s, 0.01);
    x.Perform(L, 0.0, reach);
    if (!x.IsDone()) continue;
    for (int i = 1; i <= x.NbPnt(); ++i) best = farthest ? std::max(best, x.WParameter(i)) : std::min(best, x.WParameter(i));
  }
  return farthest ? (best < 0 ? reach : best) : best;
}

TopoDS_Shape stretchShape(const TopoDS_Shape& s, const gp_Pnt& P, const gp_Dir& D, double d) {
  if (s.IsNull() || std::abs(d) < 1e-6) return s;
  Bnd_Box bb;
  BRepBndLib::Add(s, bb);
  if (bb.IsVoid()) return s;
  const double R = std::sqrt(bb.SquareExtent()) + std::abs(d) + 100;
  gp_Dir u = perp(D), v = D.Crossed(u);
  // everything beyond the plane through q along D (or before it)
  auto half = [&](const gp_Pnt& q, bool beyond) {
    const gp_Pnt c = q.Translated(gp_Vec(u) * -R + gp_Vec(v) * -R + (beyond ? gp_Vec(0, 0, 0) : gp_Vec(D) * -2 * R));
    return block(c, u, v, D, 2 * R, 2 * R, 2 * R);
  };
  auto common = [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
    BRepAlgoAPI_Common op(a, b);
    return op.HasErrors() ? TopoDS_Shape() : op.Shape();
  };
  const TopoDS_Shape farPart = common(s, half(P, true));
  if (farPart.IsNull()) return s;
  QVector<TopoDS_Shape> parts;
  if (d > 0) {
    const TopoDS_Shape nearPart = common(s, half(P, false));
    if (nearPart.IsNull()) return s;
    parts << nearPart << farPart;
    gp_Trsf t;
    t.SetTranslation(gp_Vec(D) * d);
    parts.last() = farPart.Moved(TopLoc_Location(t));
    // the filling: the farPart part's faces on the cut, pushed back over the gap
    const gp_Pln pl(P, D);
    for (TopExp_Explorer e(farPart, TopAbs_FACE); e.More(); e.Next()) {
      const TopoDS_Face fc = TopoDS::Face(e.Current());
      Plane3 fp;
      if (!Model::facePlane(fc, fp) || std::abs(fp.n.Dot(D)) < 0.999 || pl.Distance(fp.o) > 1e-3) continue;
      parts << BRepPrimAPI_MakePrism(fc, gp_Vec(D) * d).Shape();
    }
  } else {
    const double e = -d;
    const TopoDS_Shape nearPart = common(s, half(P.Translated(gp_Vec(D) * -e), false));
    if (nearPart.IsNull()) return s;
    gp_Trsf t;
    t.SetTranslation(gp_Vec(D) * -e);
    parts << nearPart << farPart.Moved(TopLoc_Location(t));
  }
  // one solid where they fuse, else kept side by side
  TopoDS_Shape out = parts[0];
  for (int i = 1; i < parts.size(); ++i) {
    BRepAlgoAPI_Fuse op(out, parts[i]);
    if (op.HasErrors()) return compound(parts);
    out = op.Shape();
  }
  return out;
}

bool stretchByFace(const Model& m, int body, gp_Pnt P, gp_Dir D, double d, int& idx, Feature& nf, QString* what) {
  auto fail = [&](const QString& w) {
    if (what) *what = w;
    return false;
  };
  if (std::abs(d) < 0.05) return fail("ระยะเท่าเดิม");
  for (const Body& b : m.bodies)
    if (b.id == body && b.place.Form() != gp_Identity) {
      const gp_Trsf inv = b.place.Inverted();
      P.Transform(inv);
      D.Transform(inv);
    }
  idx = -1;
  for (int i = 0; i < m.feats.size() && idx < 0; ++i)
    if (!m.feats[i].off && m.feats[i].body == body && m.feats[i].type != FT::Cut && m.feats[i].type != FT::Move) idx = i;
  if (idx < 0) return fail("หาขั้นตอนที่สร้างชิ้นนี้ไม่พบ");
  nf = m.feats[idx];
  Feature& f = nf;
  const QString by = d > 0 ? QString("ยืด %1 มม.").arg(d, 0, 'f', 0) : QString("หด %1 มม.").arg(-d, 0, 'f', 0);
  switch (f.type) {
    case FT::Panel: {
      if (f.S.contains("sec")) {
        const gp_Vec E = gp_Vec(f.pl.n) * (f.p("dir", 1) >= 0 ? 1 : -1);
        const double de = gp_Vec(D).Dot(E);
        if (std::abs(de) > 0.9) {
          const double len = f.p("len", 3000) + d;
          if (len < 5) return fail("หดจนไม่เหลือความยาว");
          f.P["len"] = len;
          if (de < 0) f.pl.o.Translate(E * -d);
          if (what) *what = QString("แผ่น%1 ยาว %2 มม.").arg(by).arg(len, 0, 'f', 0);
          return true;
        }
        // a run of the section at an end of the line: that end moved along its run
        QVector<QPointF> pts = panelSection(f);
        if (pts.size() < 2 || f.p("closed") > 0.5) return fail("หน้าตัดปิดรอบ: แก้ความยาวแต่ละช่วงในแผงค่า");
        const QPointF uv = f.pl.uv(P);
        const bool first = QLineF(uv, pts.first()).length() < QLineF(uv, pts.last()).length();
        const QPointF a = first ? pts[0] : pts.last(), b = first ? pts[1] : pts[pts.size() - 2];
        QPointF run = a - b;
        const double rl = std::hypot(run.x(), run.y());
        if (rl < 1e-6) return fail("ช่วงปลายสั้นเกินไป");
        run /= rl;
        const gp_Vec run3 = gp_Vec(f.pl.x) * run.x() + gp_Vec(f.pl.y()) * run.y();
        if (std::abs(run3.Dot(gp_Vec(D))) < 0.7) return fail("คลิกหน้าที่ปลายแผ่น (ตามแนวเส้น) หรือขอบบน / ล่าง (ตามความยาว)");
        if (rl + d < 5) return fail("หดจนช่วงปลายไม่เหลือ");
        (first ? pts[0] : pts.last()) = a + run * d;
        f.S["sec"] = panelSectionText(pts);
        if (what) *what = QString("แผ่น%1 (ช่วงปลายยาว %2 มม.)").arg(by).arg(rl + d, 0, 'f', 0);
        return true;
      }
      const double dx = gp_Vec(D).Dot(gp_Vec(f.pl.x)), dy = gp_Vec(D).Dot(gp_Vec(f.pl.y()));
      if (std::abs(dx) > 0.9) {
        const double w = f.p("w", 600) + d;
        if (w < 5) return fail("หดจนไม่เหลือความกว้าง");
        f.P["w"] = w;
        if (dx < 0) f.pl.o.Translate(gp_Vec(f.pl.x) * -d);
        if (what) *what = QString("แผ่น%1 กว้าง %2 มม. (ปีกพับเท่าเดิม)").arg(by).arg(w, 0, 'f', 0);
        return true;
      }
      if (std::abs(dy) > 0.9) {
        const double h = f.p("h", 1200) + d;
        if (h < 5) return fail("หดจนไม่เหลือความสูง");
        f.P["h"] = h;
        if (dy < 0) f.pl.o.Translate(gp_Vec(f.pl.y()) * -d);
        if (what) *what = QString("แผ่น%1 สูง %2 มม. (ปีกพับเท่าเดิม)").arg(by).arg(h, 0, 'f', 0);
        return true;
      }
      return fail("หน้าแผ่น: เปลี่ยนความหนาในแผงค่า · คลิกขอบแผ่นเพื่อยืด");
    }
    case FT::Curtain:
    case FT::Wall: {
      if (f.pts.size() < 2) return fail("ไม่มีแนว");
      if (std::abs(D.Dot(f.pl.n)) > 0.9) {
        if (D.Dot(f.pl.n) < 0) return fail("ยืดลง: แก้ระดับฐานในแผงค่า · ยืดขึ้นคลิกหน้าบน");
        f.h = std::max(10.0, f.h + d);
        if (what) *what = QString("%1 สูง %2 มม.").arg(by).arg(f.h, 0, 'f', 0);
        return true;
      }
      const QPointF uv = f.pl.uv(P);
      const bool first = QLineF(uv, f.pts.first()).length() < QLineF(uv, f.pts.last()).length();
      const QPointF a = first ? f.pts[0] : f.pts.last(), b = first ? f.pts[1] : f.pts[f.pts.size() - 2];
      QPointF run = a - b;
      const double rl = std::hypot(run.x(), run.y());
      if (rl < 1e-6) return fail("ช่วงปลายสั้นเกินไป");
      run /= rl;
      const gp_Vec run3 = gp_Vec(f.pl.x) * run.x() + gp_Vec(f.pl.y()) * run.y();
      if (std::abs(run3.Dot(gp_Vec(D))) < 0.7) return fail("คลิกหน้าที่ปลายแนว (ยืดตามแนว) หรือหน้าบน (ยืดขึ้น)");
      if (rl + d < 50) return fail("หดจนช่วงปลายไม่เหลือ");
      (first ? f.pts[0] : f.pts.last()) = a + run * d;
      if (what) *what = QString("%1 (ช่วงปลายยาว %2 มม.)").arg(by).arg(rl + d, 0, 'f', 0);
      return true;
    }
    case FT::Import: {
      TopoDS_Shape s = Model::textToShape(f.data);
      if (s.IsNull()) return fail("อ่านชิ้นนี้ไม่ได้");
      if (f.trsf.Form() != gp_Identity) {
        const gp_Trsf inv = f.trsf.Inverted();
        P.Transform(inv);
        D.Transform(inv);
      }
      // cut across its middle (what is near either end stays as far from that end)
      {
        Bnd_Box bb;
        BRepBndLib::Add(s, bb);
        double x0, y0, z0, x1, y1, z1, lo = 1e300, hi = -1e300;
        bb.Get(x0, y0, z0, x1, y1, z1);
        for (double x : {x0, x1})
          for (double y : {y0, y1})
            for (double z : {z0, z1}) {
              const double q = gp_Vec(gp_Pnt(0, 0, 0), gp_Pnt(x, y, z)).Dot(gp_Vec(D));
              lo = std::min(lo, q), hi = std::max(hi, q);
            }
        const double at = gp_Vec(gp_Pnt(0, 0, 0), P).Dot(gp_Vec(D));
        P.Translate(gp_Vec(D) * ((lo + hi) / 2 - at));
      }
      const TopoDS_Shape out = stretchShape(s, P, D, d);
      if (out.IsNull() || out.IsSame(s)) return fail("ยืดชิ้นนี้ไม่สำเร็จ");
      f.data = Model::shapeToText(out);
      if (what) *what = QString("ชิ้นงาน%1 (ยืดจริง ไม่ขยายสัดส่วน)").arg(by);
      return true;
    }
    default: return fail("ชิ้นนี้ยืด/หดด้วยค่าในแผงค่า (ความยาว / ขนาด)");
  }
}

bool curtainClampEnds(Feature& f, const Model& m, QString* what) {
  const CwLayout c = curtainLayout(f, m);
  if (c.unit || c.sides.isEmpty()) {
    if (what) *what = "ใช้กับผนังสติ๊กเท่านั้น";
    return false;
  }
  const gp_Dir Z = f.pl.n;
  // the other parts near the wall (its own frame, glass and brackets left out)
  Bnd_Box wb;
  for (const CwSide& S : c.sides) {
    for (double z : {-c.me0 - 3000, c.H + c.me1 + 3000}) {
      wb.Add(S.A.Translated(gp_Vec(Z) * z));
      wb.Add(S.A.Translated(gp_Vec(S.d) * S.L + gp_Vec(Z) * z));
      wb.Add(S.A.Translated(gp_Vec(S.n) * (c.gs + 1500) + gp_Vec(Z) * z));
    }
  }
  struct Cand {
    TopoDS_Shape s;
    Bnd_Box b;
    std::shared_ptr<IntCurvesFace_ShapeIntersector> x;
  };
  QVector<Cand> cs;
  for (auto it = m.shape.constBegin(); it != m.shape.constEnd(); ++it) {
    if (it.key() == f.body || it.key() == f.body2 || it.key() == f.body3 || it.value().IsNull()) continue;
    const Body* bd = nullptr;
    for (const Body& q : m.bodies)
      if (q.id == it.key()) bd = &q;
    if (bd && !bd->visible) continue;
    TopoDS_Shape s = it.value();
    if (bd && bd->place.Form() != gp_Identity) s = s.Moved(TopLoc_Location(bd->place));
    Bnd_Box b;
    BRepBndLib::Add(s, b);
    if (b.IsVoid() || b.IsOut(wb)) continue;
    cs.push_back({s, b, nullptr});
  }
  // the nearest hit along a ray (within reach)
  auto ray = [&](const gp_Pnt& p, const gp_Dir& d, double reach) {
    double best = reach;
    const gp_Lin L(p, d);
    Bnd_Box rb;
    rb.Add(p);
    rb.Add(p.Translated(gp_Vec(d) * reach));
    for (Cand& q : cs) {
      if (q.b.IsOut(rb)) continue;
      if (!q.x) {
        q.x = std::make_shared<IntCurvesFace_ShapeIntersector>();
        q.x->Load(q.s, 0.01);
      }
      q.x->Perform(L, 0.0, best);
      if (q.x->IsDone())
        for (int i = 1; i <= q.x->NbPnt(); ++i) best = std::min(best, q.x->WParameter(i));
    }
    return best;
  };
  const double reach = 3000;
  double up = reach, dn = reach;
  // behind the tops: the beam's face (its distance in) and how high it reaches there
  double backY = 1e18, backLo = 1e18, backHi = -1e18;
  int lines = 0;
  for (const CwSide& S : c.sides)
    for (int k = 0; k < S.pos.size(); ++k) {
      if (!S.mull[k]) continue;
      ++lines;
      const gp_Pnt base = S.A.Translated(gp_Vec(S.d) * S.pos[k]);
      for (double y : {c.dM * 0.5, c.gs * 0.5 + c.dM * 0.25}) {
        up = std::min(up, ray(base.Translated(gp_Vec(S.n) * y + gp_Vec(Z) * (c.H + c.me1 + 0.5)), Z, reach));
        dn = std::min(dn, ray(base.Translated(gp_Vec(S.n) * y + gp_Vec(Z) * (-c.me0 - 0.5)), Z.Reversed(), reach));
      }
      for (double z = c.H + c.me1 - 10; z > c.H + c.me1 - 1200 && z > c.H * 0.5; z -= 20) {
        const double y = ray(base.Translated(gp_Vec(Z) * z), S.n, c.gs + 1500);
        if (y < c.gs + 1500) {
          backY = std::min(backY, y);
          backLo = std::min(backLo, z), backHi = std::max(backHi, z);
        }
      }
    }
  if (!lines) {
    if (what) *what = "ไม่มีเสา";
    return false;
  }
  QStringList done;
  // the top: a beam over the mullion tops (the mullions run up to it, the angles hung under it) or behind them (the
  // angles stand against its face, at its middle)
  CwLayout::BrkSet top;
  top.side = -1, top.k = -1, top.lv = -2 - 2;
  CwLayout::BrkSet bot;
  bot.side = -1, bot.k = -1, bot.lv = -2 - 0;
  if (up < reach - 1) {
    f.P["me1"] = c.me1 + up;
    top.pose = 1, top.dir = 0, top.dz = c.me1 + up;
    done << QString("ฉากบนห้อยใต้คานเหนือเสา (ยืดเสาขึ้น %1 มม. ถึงท้องคาน)").arg(up, 0, 'f', 0);
  } else if (backHi > -1e17) {
    const double mid = std::min((backLo + backHi) / 2, c.H + c.me1 - c.bh / 2);
    const double z0 = std::max(-c.me0, std::min(c.H - c.bz, c.H + c.me1 - c.bh));
    top.pose = 0, top.dir = -1, top.dz = mid - c.bh / 2 - z0;
    done << QString("ฉากบนแนบหน้าคานหลังเสา (คานห่าง %1 มม. · กึ่งกลางเหล็กที่กลางคาน)").arg(backY, 0, 'f', 0);
  }
  if (dn < reach - 1) {
    f.P["me0"] = c.me0 + dn;
    const double zl = c.levels.isEmpty() ? 0 : c.levels.first();
    bot.pose = 1, bot.dir = 1, bot.dz = -(c.me0 + dn) - zl;
    done << QString("ฉากล่างวางบนคานใต้เสา (ยืดเสาลง %1 มม.)").arg(dn, 0, 'f', 0);
  }
  if (done.isEmpty()) {
    if (what) *what = "ไม่พบคานเหนือ / ใต้ / หลังปลายเสาในระยะ 3 ม. · วางคานก่อน หรือพิมพ์ระดับเหล็กฉากเอง";
    return false;
  }
  f.P["bend"] = 1;
  if (top.pose >= 0) curtainSetBracket(f, top);
  if (bot.pose >= 0) curtainSetBracket(f, bot);
  if (what) *what = "ฉากหัวท้ายหนีบเสากับคาน: " + done.join(" · ");
  return true;
}

TopoDS_Shape curtainStrip(const Feature& f, const Model& m, double s0, double z0, double s1, double z1) {
  const CwLayout c = curtainLayout(f, m);
  if (s1 < s0) {
    std::swap(s0, s1);
    std::swap(z0, z1);
  }
  if (s1 - s0 < 1) return TopoDS_Shape();
  const gp_Dir Z = f.pl.n;
  const double w = std::max(20.0, c.wT), y0 = std::min(0.0, -(c.gy + c.gt)) - 3, y1 = c.dM * 0.7;
  BRep_Builder bb;
  TopoDS_Compound comp;
  bb.MakeCompound(comp);
  int n = 0;
  for (const CwSide& S : c.sides) {
    const double a = std::max(s0, S.s), b = std::min(s1, S.s + S.L);
    if (b - a < 1) continue;
    auto zAt = [&](double q) { return z0 + (z1 - z0) * (q - s0) / (s1 - s0); };
    auto P = [&](double q, double zz) { return S.A.Translated(gp_Vec(S.d) * (q - S.s) + gp_Vec(Z) * zz + gp_Vec(S.n) * y0); };
    BRepBuilderAPI_MakePolygon mp;
    mp.Add(P(a, zAt(a) - w / 2));
    mp.Add(P(b, zAt(b) - w / 2));
    mp.Add(P(b, zAt(b) + w / 2));
    mp.Add(P(a, zAt(a) + w / 2));
    mp.Close();
    if (!mp.IsDone()) continue;
    BRepBuilderAPI_MakeFace mk(mp.Wire(), Standard_True);
    if (!mk.IsDone()) continue;
    bb.Add(comp, BRepPrimAPI_MakePrism(mk.Face(), gp_Vec(S.n) * (y1 - y0)).Shape());
    ++n;
  }
  return n ? TopoDS_Shape(comp) : TopoDS_Shape();
}

TopoDS_Shape curtainUprightStrip(const Feature& f, const Model& m, double s, double z0, double z1) {
  const CwLayout c = curtainLayout(f, m);
  if (z1 < z0) std::swap(z0, z1);
  if (z1 - z0 < 1) return TopoDS_Shape();
  const gp_Dir Z = f.pl.n;
  const double w = std::max(20.0, c.wT), y0 = std::min(0.0, -(c.gy + c.gt)) - 3, y1 = c.dM * 0.7;
  for (const CwSide& S : c.sides) {
    if (s < S.s - 1 || s > S.s + S.L + 1) continue;
    return block(S.A.Translated(gp_Vec(S.d) * (s - S.s - w / 2) + gp_Vec(S.n) * y0 + gp_Vec(Z) * z0), S.d, S.n, Z, w, y1 - y0, z1 - z0);
  }
  return TopoDS_Shape();
}

static TopoDS_Shape angleBracketMade(const gp_Pnt& heel, const gp_Dir& u1, const gp_Dir& u2, const gp_Dir& w, double a, double b, double t,
                                     double h, const QVector<AngleHole>& h1, const QVector<AngleHole>& h2);

TopoDS_Shape angleBracket(const gp_Pnt& heel, const gp_Dir& u1, const gp_Dir& u2, const gp_Dir& w, double a, double b, double t, double h,
                          const QVector<AngleHole>& h1, const QVector<AngleHole>& h2) {
  QByteArray key = "ang:" + numKey({a, b, t, h});
  for (const QVector<AngleHole>* hs : {&h1, &h2}) {
    key += "/";
    for (const AngleHole& q : *hs) key += numKey({q.x, q.z, q.d, q.slot, q.vertical ? 1.0 : 0.0});
  }
  return instanced(key, heel, u1, u2, w, [&] { return angleBracketMade(heel, u1, u2, w, a, b, t, h, h1, h2); });
}

static TopoDS_Shape angleBracketMade(const gp_Pnt& heel, const gp_Dir& u1, const gp_Dir& u2, const gp_Dir& w, double a, double b, double t,
                                     double h, const QVector<AngleHole>& h1, const QVector<AngleHole>& h2) {
  auto P = [&](double x, double y, double z) { return heel.Translated(gp_Vec(u1) * x + gp_Vec(u2) * y + gp_Vec(w) * z); };
  BRepBuilderAPI_MakePolygon mp;
  for (const QPointF& q : QVector<QPointF>{{0, 0}, {a, 0}, {a, t}, {t, t}, {t, b}, {0, b}}) mp.Add(P(q.x(), q.y(), 0));
  mp.Close();
  if (!mp.IsDone()) return TopoDS_Shape();
  BRepBuilderAPI_MakeFace mk(mp.Wire(), Standard_True);
  if (!mk.IsDone()) return TopoDS_Shape();
  TopoDS_Shape body = BRepPrimAPI_MakePrism(mk.Face(), gp_Vec(w) * h).Shape();
  // a round hole or a slot (two half circles and the strip between) through a leg
  TopTools_ListOfShape tools;
  auto hole = [&](const gp_Pnt& c, const gp_Dir& through, const gp_Dir& along, const AngleHole& q) {
    const double r = q.d / 2, half = q.slot / 2;
    const gp_Pnt c0 = c.Translated(gp_Vec(through) * -1);
    for (double sgn : {-1.0, 1.0}) {
      tools.Append(BRepPrimAPI_MakeCylinder(gp_Ax2(c0.Translated(gp_Vec(along) * (sgn * half)), through), r, t + 2).Shape());
      if (half < 1e-6) break;
    }
    if (half > 1e-6) {
      const gp_Dir side = through.Crossed(along);
      tools.Append(block(c0.Translated(gp_Vec(along) * -half + gp_Vec(side) * -r), along, side, through, 2 * half, 2 * r, t + 2));
    }
  };
  for (const AngleHole& q : h1) hole(P(q.x, 0, q.z), u2, q.vertical ? w : u1, q);  // leg 1: through along u2
  for (const AngleHole& q : h2) hole(P(0, q.x, q.z), u1, q.vertical ? w : u2, q);  // leg 2: through along u1
  if (tools.IsEmpty()) return body;
  BRepAlgoAPI_Cut op;
  TopTools_ListOfShape args;
  args.Append(body);
  op.SetArguments(args);
  op.SetTools(tools);
  op.Build();
  return op.IsDone() && !op.HasErrors() ? op.Shape() : body;
}

void sectionAnchor(const Feature& f, const QRectF& box, double& sx, double& sy) {
  const int av = int(std::lround(f.p("anchor", 0))), ah = int(std::lround(f.p("ah", 0)));
  sy = (av == 1 ? -box.bottom() : av == 2 ? -box.top() : -box.center().y()) + f.p("oy");
  // the section's x runs to the left of the line looking along it (a post: x is east, looking down on the plan)
  bool post = false;
  if (f.p3.size() >= 2) {
    const gp_Vec d(f.p3[0], f.p3[1]);
    post = d.Magnitude() > 1e-9 && std::abs(d.Z()) / d.Magnitude() > 0.999;
  }
  const double leftEdge = post ? -box.left() : -box.right(), rightEdge = post ? -box.right() : -box.left();
  sx = (ah == 1 ? leftEdge : ah == 2 ? rightEdge : -box.center().x()) + f.p("ox");
}

double boltForHole(double holeD) {
  static const double M[] = {24, 20, 16, 14, 12, 10, 8, 6, 5, 4};
  for (double m : M)
    if (m <= holeD - (m >= 12 ? 2 : 1) + 1e-6) return m;
  return 4;
}

AngleBolts angleBolts(const Feature& f) {
  AngleBolts r;
  if (f.p("bolts", 1) < 0.5) return r;
  QVector<AngleHole> ha, hb;
  angleHoles(f, ha, hb);
  const double t = std::max(1.0, f.p("t", 8));
  auto up10 = [](double v) { return std::ceil(v / 10 - 1e-9) * 10; };
  if (!ha.isEmpty()) {
    r.nA = ha.size();
    r.mA = f.p("ma") > 0.5 ? f.p("ma") : boltForHole(ha[0].d);
    r.lenA = up10(std::max(40.0, f.p("la", std::max(60.0, 8 * r.mA))) + t + 3 + 1.3 * r.mA);
  }
  const bool onMullion = f.S.contains("acw"), drilled = onMullion && f.p("mdrill", 1) > 0.5 && f.p("mw") > 1;
  if (!hb.isEmpty() && (!onMullion || drilled)) {
    r.nB = hb.size();
    r.mB = f.p("mb") > 0.5 ? f.p("mb") : boltForHole(hb[0].d);
    if (drilled) r.mB = std::min(r.mB, boltForHole(f.p("mdd", hb[0].d)));
    r.through = drilled;
    const double grip = drilled ? f.p("mw") + 2 * t : t + std::max(1.0, f.p("lg", 10));
    r.lenB = up10(grip + 0.2 * r.mB + 0.8 * r.mB + 0.5 * r.mB + (drilled ? 0.2 * r.mB + 0.8 * r.mB : 0));
  }
  return r;
}

void angleHolesPlaced(const Feature& f, QVector<AngleHole>& legA, QVector<AngleHole>& legB) {
  angleHoles(f, legA, legB);
  if (f.p("aflip") < 0.5) return;
  const double h = std::max(10.0, f.p("h", 150));
  for (QVector<AngleHole>* v : {&legA, &legB})
    for (AngleHole& q : *v) q.z = h - q.z;
}

void angleHoles(const Feature& f, QVector<AngleHole>& legA, QVector<AngleHole>& legB) {
  const double t = std::max(1.0, f.p("t", 8)), h = std::max(10.0, f.p("h", 150));
  auto leg = [&](const QString& k, double width, QVector<AngleHole>& out) {
    const int n = std::clamp(int(std::lround(f.p("n" + k, 1))), 0, 50);
    const double d = std::max(1.0, f.p("d" + k, 14)), sl = std::max(0.0, f.p("s" + k, 0));
    const bool along = f.p("v" + k, 0) > 0.5;  // the slot along the length (else across the leg)
    const double pitch = std::max(d + 2, f.p("p" + k, 80));
    const double e = std::clamp(f.p("e" + k, width * 0.6), t + d / 2, std::max(t + d / 2, width - d / 2));
    for (int i = 0; i < n; ++i) {
      AngleHole q;
      q.x = e;
      q.z = std::clamp(f.p("c" + k, h / 2) + (i - (n - 1) / 2.0) * pitch, d / 2, h - d / 2);  // c: the holes' middle along the length
      q.d = d;
      q.slot = sl;
      q.vertical = along;
      out.push_back(q);
    }
  };
  leg("a", std::max(10.0, f.p("a", 100)), legA);
  leg("b", std::max(10.0, f.p("b", 100)), legB);
}

// ---------------------------------------------------------------- steel angles on mullions
const QVector<AngleSize>& angleSizes() {
  // equal and unequal angles in the sizes stocked (TIS 1227 / JIS G3192), legs x legs x thickness, mm
  static const QVector<AngleSize> L = [] {
    QVector<AngleSize> v;
    const double eq[][2] = {{40, 3}, {40, 4}, {40, 5}, {50, 4}, {50, 5}, {50, 6}, {60, 5}, {60, 6}, {65, 6}, {65, 8}, {75, 6}, {75, 9},
                            {80, 6}, {80, 8}, {90, 7}, {90, 10}, {100, 7}, {100, 10}, {125, 10}, {150, 12}};
    for (const auto& e : eq) v.push_back({QString("L %1x%1x%2").arg(e[0]).arg(e[1]), e[0], e[0], e[1]});
    const double un[][3] = {{75, 50, 6}, {100, 75, 7}, {125, 75, 7}, {150, 90, 9}};
    for (const auto& e : un) v.push_back({QString("L %1x%2x%3").arg(e[0]).arg(e[1]).arg(e[2]), e[0], e[1], e[2]});
    return v;
  }();
  return L;
}

int mullionKind(const CwLayout& L, int side, int line) {
  if (side < 0 || side >= L.sides.size()) return 0;
  const CwSide& S = L.sides[side];
  const int last = S.pos.size() - 1;
  if ((line == 0 && S.c0) || (line == last && S.c1)) return 2;
  if ((side == 0 && line == 0) || (side == L.sides.size() - 1 && line == last)) return 1;
  return 0;
}

// ---- one mullion's own ends: stored by side and place along it ("side|x|lo|hi", "-" = as the wall)
static bool setMullEnds(Feature& f, const CwLayout& c, int sd, int k, double lo, double hi) {
  const double x = c.sides[sd].pos[k];
  QStringList keep;
  for (const QString& part : f.s("mend").split(';', Qt::SkipEmptyParts)) {
    const QStringList q = part.split('|');
    if (q.size() >= 4 && q[0].toInt() == sd && std::abs(q[1].toDouble() - x) < 3) continue;
    keep << part;
  }
  auto num = [](double v) { return std::isnan(v) ? QString("-") : QString::number(v, 'f', 1); };
  if (!std::isnan(lo) || !std::isnan(hi)) keep << QString("%1|%2|%3|%4").arg(sd).arg(x, 0, 'f', 3).arg(num(lo), num(hi));
  if (keep.isEmpty()) f.S.remove("mend");
  else f.S["mend"] = keep.join(';');
  return true;
}

bool curtainMullEnds(Feature& f, const Model& m, double s, double lo, double hi, QString* what) {
  auto fail = [&](const QString& w) {
    if (what) *what = w;
    return false;
  };
  const CwLayout c = curtainLayout(f, m);
  if (c.unit) return fail("ตั้งปลายเสาทีละต้นได้กับผนังสติ๊กเท่านั้น");
  int sd = -1, k = -1;
  if (!mullionAt(c, s, sd, k) || std::abs(s - (c.sides[sd].s + c.sides[sd].pos[k])) > c.wM / 2 + 8) return fail("ไม่พบมัลเลียนตรงนี้");
  // one end given: the other stays as it is; neither: both back to the wall's
  const CwLayout::MEnd* old = c.mendAt(sd, k);
  if (old && !(std::isnan(lo) && std::isnan(hi))) {
    if (std::isnan(lo)) lo = old->lo;
    if (std::isnan(hi)) hi = old->hi;
  }
  const double l = std::isnan(lo) ? -c.me0 : lo, h = std::isnan(hi) ? c.H + c.me1 : hi;
  if (h - l < 100) return fail("ปลายบนต้องสูงกว่าปลายล่างอย่างน้อย 100 มม.");
  // the same as the wall's: nothing kept for that end
  if (!std::isnan(lo) && std::abs(lo + c.me0) < 0.05) lo = NAN;
  if (!std::isnan(hi) && std::abs(hi - c.H - c.me1) < 0.05) hi = NAN;
  setMullEnds(f, c, sd, k, lo, hi);
  if (what)
    *what = QString("มัลเลียนด้าน %1 เส้นที่ %2: ปลายล่าง %3 · ปลายบน %4 · ยาว %5 มม.")
                .arg(sd + 1)
                .arg(k + 1)
                .arg(levelText(l + curtainBase(f)), levelText(h + curtainBase(f)))
                .arg(h - l, 0, 'f', 0);
  return true;
}

bool curtainMullToSupport(Feature& f, const Model& m, double s, double z, bool bottom, QString* what) {
  auto fail = [&](const QString& w) {
    if (what) *what = w;
    return false;
  };
  const CwLayout c = curtainLayout(f, m);
  if (c.unit) return fail("ตั้งปลายเสาทีละต้นได้กับผนังสติ๊กเท่านั้น");
  int sd = -1, k = -1;
  if (!mullionAt(c, s, sd, k) || std::abs(s - (c.sides[sd].s + c.sides[sd].pos[k])) > c.wM / 2 + 8) return fail("ไม่พบมัลเลียนตรงนี้");
  const CwSide& S = c.sides[sd];
  const gp_Dir Z = f.pl.n;
  const gp_Dir up = bottom ? gp_Dir(-gp_Vec(Z)) : Z;
  const double reach = 8000;
  const gp_Pnt at = S.A.Translated(gp_Vec(S.d) * S.pos[k]);
  // the wall's own parts, the angles clamping it and the steel inside it are not what it sits on
  QSet<int> mine{f.body, f.body2, f.body3};
  for (const Feature& g : m.feats)
    if (g.s("acw").toInt() == f.id || std::lround(g.p("host", 0)) == f.id) mine.insert(g.body);
  Bnd_Box col;
  for (double zz : {z, z + (bottom ? -reach : reach)})
    for (double u : {-c.wM, c.wM})
      for (double y : {-50.0, c.dM + 50})
        col.Add(at.Translated(gp_Vec(S.d) * u + gp_Vec(S.n) * y + gp_Vec(Z) * zz));
  double best = reach;
  QString hitName;
  for (auto it = m.shape.constBegin(); it != m.shape.constEnd(); ++it) {
    if (mine.contains(it.key()) || it.value().IsNull()) continue;
    const Body* bd = nullptr;
    for (const Body& q : m.bodies)
      if (q.id == it.key()) bd = &q;
    if (bd && (!bd->visible || !m.bodyShown(*bd))) continue;
    TopoDS_Shape sh = it.value();
    if (bd && bd->place.Form() != gp_Identity) sh = sh.Moved(TopLoc_Location(bd->place));
    Bnd_Box b;
    BRepBndLib::Add(sh, b);
    if (b.IsVoid() || b.IsOut(col)) continue;
    IntCurvesFace_ShapeIntersector x;
    x.Load(sh, 0.01);
    // a few lines along the mullion through its footprint (its width across, its depth back from the wall line)
    for (double u : {-0.35, 0.0, 0.35})
      for (double y : {0.12, 0.5, 0.88}) {
        const gp_Pnt p = at.Translated(gp_Vec(S.d) * (u * c.wM) + gp_Vec(S.n) * (y * c.dM) + gp_Vec(Z) * z);
        x.Perform(gp_Lin(p, up), 0.0, best);
        if (!x.IsDone()) continue;
        for (int i = 1; i <= x.NbPnt(); ++i)
          if (x.WParameter(i) < best) best = x.WParameter(i), hitName = bd ? bd->name : QString();
      }
  }
  if (best >= reach)
    return fail(bottom ? QString("ไม่พบคาน / พื้นใต้เสาตรงที่คลิก (ภายใน 8 ม.) · คลิกเสาตรงเหนือคาน แล้วกดอีกครั้ง")
                       : QString("ไม่พบคาน / พื้นเหนือเสาตรงที่คลิก (ภายใน 8 ม.) · คลิกเสาตรงใต้คาน แล้วกดอีกครั้ง"));
  const double e = bottom ? z - best : z + best;
  const CwLayout::MEnd* old = c.mendAt(sd, k);
  double lo = old ? old->lo : NAN, hi = old ? old->hi : NAN;
  (bottom ? lo : hi) = e;
  const double l = std::isnan(lo) ? -c.me0 : lo, h = std::isnan(hi) ? c.H + c.me1 : hi;
  if (h - l < 100) return fail("ตัดแล้วเสาสั้นเกินไป (ต่ำกว่า 100 มม.)");
  setMullEnds(f, c, sd, k, lo, hi);
  if (what)
    *what = QString("มัลเลียนด้าน %1 เส้นที่ %2 %3 %4 ที่ระดับ %5 · ยาว %6 มม.")
                .arg(sd + 1)
                .arg(k + 1)
                .arg(bottom ? "นั่งบน" : "ชนใต้", hitName.isEmpty() ? QString("ชิ้นที่พบ") : hitName, levelText(e + curtainBase(f)))
                .arg(h - l, 0, 'f', 0);
  return true;
}

bool mullionAt(const CwLayout& L, double s, int& side, int& line) {
  double best = 1e18;
  side = line = -1;
  for (int i = 0; i < L.sides.size(); ++i) {
    const CwSide& S = L.sides[i];
    for (int j = 0; j < S.pos.size(); ++j) {
      if (j < S.mull.size() && !S.mull[j]) continue;
      const double d = std::abs(s - (S.s + S.pos[j]));
      if (d < best) best = d, side = i, line = j;
    }
  }
  return side >= 0 && best < std::max(300.0, L.wM * 3);
}

static const Feature* wallOf(const Model& m, const Feature& g) {
  const int id = g.s("acw").toInt();
  const Feature* cw = m.feat(id);
  return cw && cw->type == FT::Curtain ? cw : nullptr;
}

bool angleSupport(const Model& m, const Feature& cw, int side, int line, int mode, double z, double& az, double& ay) {
  const CwLayout L = curtainLayout(cw, m);
  if (side < 0 || side >= L.sides.size() || line < 0 || line >= L.sides[side].pos.size()) return false;
  const CwSide& S = L.sides[side];
  const gp_Dir up = cw.pl.n, in = S.n;
  const gp_Pnt base = S.A.Translated(gp_Vec(S.d) * S.pos[line]);
  // what stands behind the mullion within 1.5 m: slabs, beams (not the wall's own parts, not glass)
  struct Cand { double lo, hi, y; };
  QVector<Cand> cs;
  const gp_Pnt p0 = base.Translated(gp_Vec(in) * (L.dM - 5)), p1 = base.Translated(gp_Vec(in) * (L.dM + 1500));
  for (const Body& b : m.bodies) {
    if (!b.visible || b.id == cw.body || b.id == cw.body2 || b.id == cw.body3 || b.mat.contains("glass")) continue;
    if (!m.shape.contains(b.id) || m.shape[b.id].IsNull()) continue;
    bool isAngle = false;
    for (const Feature& f : m.feats)
      if (f.type == FT::Part && f.body == b.id) isAngle = true;
    if (isAngle) continue;
    TopoDS_Shape sh = m.shape[b.id];
    if (b.place.Form() != gp_Identity) sh = sh.Moved(TopLoc_Location(b.place));
    Bnd_Box bb;
    BRepBndLib::Add(sh, bb);
    if (bb.IsVoid()) continue;
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    // the line behind the mullion (its plan only) through the box: where it goes in (slab-type boxes along the axes)
    double t0 = 0, t1 = 1;
    const double P[2] = {p0.X(), p0.Y()}, D[2] = {p1.X() - p0.X(), p1.Y() - p0.Y()}, lo[2] = {x0, y0}, hi[2] = {x1, y1};
    bool hit = true;
    for (int k = 0; k < 2 && hit; ++k) {
      if (std::abs(D[k]) < 1e-9) {
        if (P[k] < lo[k] - 1 || P[k] > hi[k] + 1) hit = false;
        continue;
      }
      double a = (lo[k] - P[k]) / D[k], c = (hi[k] - P[k]) / D[k];
      if (a > c) std::swap(a, c);
      t0 = std::max(t0, a), t1 = std::min(t1, c);
      if (t0 > t1) hit = false;
    }
    if (!hit) continue;
    const double baseUp = gp_Vec(gp_Pnt(0, 0, 0), base).Dot(gp_Vec(up));
    cs.push_back({z0 - baseUp, z1 - baseUp, L.dM - 5 + t0 * 1505});
  }
  if (cs.isEmpty()) return false;
  const Cand* best = nullptr;
  double bd = 1e18;
  for (const Cand& c : cs) {
    const double d = mode == 0 ? std::abs(c.hi - z) : mode == 1 ? std::abs(c.lo - z) : (z >= c.lo && z <= c.hi ? 0 : std::min(std::abs(c.lo - z), std::abs(c.hi - z)));
    if (d < bd - 1e-6 || (std::abs(d - bd) < 1e-6 && best && c.y < best->y)) bd = d, best = &c;
  }
  if (!best || bd > 1500) return false;
  az = mode == 0 ? best->hi : mode == 1 ? best->lo : (best->lo + best->hi) / 2;
  ay = best->y;
  return true;
}

QString angleOnMullion(const Model& m, Feature& g) {
  const Feature* cw = wallOf(m, g);
  if (!cw) return "ไม่พบผนังกระจกของเหล็กฉากนี้";
  const CwLayout L = curtainLayout(*cw, m);
  const int side = int(std::lround(g.p("aside"))), line = int(std::lround(g.p("aline")));
  if (side < 0 || side >= L.sides.size() || line < 0 || line >= L.sides[side].pos.size()) return "เสาที่เหล็กฉากยึดไม่อยู่แล้ว";
  const CwSide& S = L.sides[side];
  const gp_Dir up = cw->pl.n, d = S.d, in = S.n;
  const int mode = std::clamp(int(std::lround(g.p("amode"))), 0, 2);
  const double sg = g.p("aface", 1) >= 0 ? 1 : -1;
  const double h = std::max(10.0, g.p("h", 200)), half = (mullionKind(L, side, line) == 2 ? std::max(L.wM, L.cpw) : L.wM) / 2;
  const double az = g.p("az"), ay = g.p("ay", L.dM - 80);
  const gp_Pnt C = S.A.Translated(gp_Vec(d) * S.pos[line] + gp_Vec(up) * az);
  gp_Pnt heel = C.Translated(gp_Vec(d) * (sg * half) + gp_Vec(in) * ay);
  gp_Dir u1 = sg > 0 ? d : d.Reversed(), u2 = up, w = in;
  if (mode == 1) u2 = up.Reversed();
  if (mode == 2) {
    heel.Translate(gp_Vec(up) * (-h / 2));
    u2 = in.Reversed();
    w = up;
  }
  // turned about the up line through the mullion's middle at that depth
  const double rot = g.p("arot");
  if (std::abs(rot) > 1e-9) {
    gp_Trsf r;
    r.SetRotation(gp_Ax1(C.Translated(gp_Vec(in) * ay), up), rot * M_PI / 180);
    heel.Transform(r);
    u1.Transform(r), u2.Transform(r), w.Transform(r);
  }
  // the part is made with its length along x × y: the other way, start from the far end
  const gp_Vec w0 = gp_Vec(u1).Crossed(gp_Vec(u2));
  g.P["aflip"] = 0;
  if (w0.Dot(gp_Vec(w)) < 0) {
    heel.Translate(gp_Vec(w) * h);
    w.Reverse();
    g.P["aflip"] = 1;  // its holes are set from the start (the mullion end): measured from the other end here
  }
  g.pl.o = heel;
  g.pl.x = u1;
  g.pl.n = w;
  g.P["mw"] = 2 * half;  // the mullion's width (the through bolt's reach)
  return QString();
}

bool angleAt(const Model& m, const Feature& g, const gp_Trsf& t, Feature& out) {
  const Feature* cw = wallOf(m, g);
  if (!cw) return false;
  const CwLayout L = curtainLayout(*cw, m);
  const int side = int(std::lround(g.p("aside"))), line = int(std::lround(g.p("aline")));
  if (side < 0 || side >= L.sides.size() || line < 0 || line >= L.sides[side].pos.size()) return false;
  const CwSide& S = L.sides[side];
  const gp_Dir up = cw->pl.n;
  const double az = g.p("az"), ay = g.p("ay", L.dM - 80);
  // the point it turns about (the mullion's middle at its level and depth), moved
  gp_Pnt Q = S.A.Translated(gp_Vec(S.d) * S.pos[line] + gp_Vec(up) * az + gp_Vec(S.n) * ay);
  Q.Transform(t);
  // the mullion nearest where it went, along the whole wall
  int s2 = -1, l2 = -1;
  double best = 1e18;
  for (int i = 0; i < L.sides.size(); ++i) {
    const CwSide& T = L.sides[i];
    const gp_Vec r(T.A, Q);
    const double along = r.Dot(gp_Vec(T.d)), off = std::abs(r.Dot(gp_Vec(T.n)) - ay);
    for (int j = 0; j < T.pos.size(); ++j) {
      if (j < T.mull.size() && !T.mull[j]) continue;
      const double d = std::hypot(along - T.pos[j], off);
      if (d < best) best = d, s2 = i, l2 = j;
    }
  }
  if (s2 < 0 || best > std::max(300.0, L.wM * 3)) return false;
  const CwSide& T = L.sides[s2];
  const gp_Vec r(T.A, Q);
  out = g;
  out.P["aside"] = s2, out.P["aline"] = l2;
  out.P["az"] = std::round(r.Dot(gp_Vec(up)) * 10) / 10;
  out.P["ay"] = std::round(r.Dot(gp_Vec(T.n)) * 10) / 10;
  // turned about the up line: the turn added (a side of its own wall side changes nothing)
  gp_Vec d0(S.d), d1(S.d);
  d1.Transform(t);
  double turn = std::atan2(d0.Crossed(d1).Dot(gp_Vec(up)), d0.Dot(d1)) * 180 / M_PI;
  turn -= std::atan2(gp_Vec(S.d).Crossed(gp_Vec(T.d)).Dot(gp_Vec(up)), gp_Vec(S.d).Dot(gp_Vec(T.d))) * 180 / M_PI;
  double rot = g.p("arot") + turn;
  while (rot > 180) rot -= 360;
  while (rot <= -180) rot += 360;
  out.P["arot"] = std::abs(rot) < 0.05 ? 0 : std::round(rot * 10) / 10;
  return angleOnMullion(m, out).isEmpty();
}

QVector<MullHole> angleMullHoles(const Feature& g, const Model& m) {
  QVector<MullHole> out;
  if (g.type != FT::Part || g.off || g.s("kind") != "angle" || g.p("mdrill", 1) < 0.5) return out;
  const Feature* cw = wallOf(m, g);
  if (!cw) return out;
  const CwLayout L = curtainLayout(*cw, m);
  const int side = int(std::lround(g.p("aside"))), line = int(std::lround(g.p("aline")));
  if (side < 0 || side >= L.sides.size() || line < 0 || line >= L.sides[side].pos.size()) return out;
  const CwSide& S = L.sides[side];
  QVector<AngleHole> ha, hb;
  angleHolesPlaced(g, ha, hb);
  const gp_Dir X = g.pl.x, Z = g.pl.n, Y(gp_Vec(Z).Crossed(gp_Vec(X)));
  for (const AngleHole& q : hb) {
    const gp_Pnt c = g.pl.o.Translated(gp_Vec(Y) * q.x + gp_Vec(Z) * q.z);
    const gp_Vec r(S.A, c);
    MullHole h;
    h.side = side, h.line = line;
    h.z = r.Dot(gp_Vec(cw->pl.n));
    h.y = r.Dot(gp_Vec(S.n));
    h.dia = std::max(1.0, g.p("mdd", q.d));
    if (h.y > 3 && h.y < L.dM - 3) out.push_back(h);
  }
  return out;
}

bool hollowOf(const QVector<SkShape>& loops, QRectF& hole) {
  QVector<QRectF> boxes;
  for (const SkShape& sh : loops) {
    QRectF b;
    for (const QPointF& p : skPoints(sh)) b = b.isNull() ? QRectF(p, QSizeF(1e-9, 1e-9)) : b.united(QRectF(p, QSizeF(1e-9, 1e-9)));
    boxes.push_back(b);
  }
  int outer = -1;
  for (int i = 0; i < boxes.size(); ++i)
    if (outer < 0 || boxes[i].width() * boxes[i].height() > boxes[outer].width() * boxes[outer].height()) outer = i;
  int best = -1;
  for (int i = 0; i < boxes.size(); ++i) {
    if (i == outer || !boxes[outer].contains(boxes[i])) continue;
    if (best < 0 || boxes[i].width() * boxes[i].height() > boxes[best].width() * boxes[best].height()) best = i;
  }
  if (best < 0 || boxes[best].width() < 4 || boxes[best].height() < 4) return false;
  hole = boxes[best];
  return true;
}

QString reinfSpec(const ReinfOpt& o, double w, double h, bool alongH) {
  if (o.kind == 2 && !o.spec.trimmed().isEmpty()) return o.spec.trimmed();
  const double W = std::floor(w - 2 * o.clr), Hh = std::floor(h - 2 * o.clr);
  if (W < 4 || Hh < 4) return QString();
  if (o.kind == 1) {
    const double t = std::min(o.ft, alongH ? W : Hh);
    return alongH ? QString("FLAT %1x%2").arg(t).arg(Hh) : QString("FLAT %1x%2").arg(W).arg(t);
  }
  const double t = std::min(W, Hh) >= 50 ? 3.2 : 2.3;
  if (2 * t >= std::min(W, Hh)) return QString("FLAT %1x%2").arg(W).arg(Hh);
  return QString("BOX %1x%2x%3").arg(W).arg(Hh).arg(t);
}

void reinfPlace(Feature& r) {
  const QStringList v = r.s("ax").split(',');
  if (v.size() < 6) return;
  const gp_Pnt A(v[0].toDouble(), v[1].toDouble(), v[2].toDouble()), B(v[3].toDouble(), v[4].toDouble(), v[5].toDouble());
  const double L = A.Distance(B);
  if (L < 1) return;
  const gp_Vec u = gp_Vec(A, B) / L;
  const double a0 = std::clamp(r.p("a0"), 0.0, L - 1), len = std::clamp(r.p("len", L), 1.0, L - a0);
  r.p3 = {A.Translated(u * a0), A.Translated(u * (a0 + len))};
}

bool reinfFit(const Feature& r, const Model& m, double room[4]) {
  const QStringList v = r.s("fit").split(',');
  QVector<SkShape> l;
  QRectF b;
  if (v.size() < 4 || !section(r.s("sec"), m, &r, l, b)) return false;
  const QRectF hole(QPointF(v[0].toDouble(), v[1].toDouble()), QPointF(v[2].toDouble(), v[3].toDouble()));
  const QRectF at(r.p("ox") - b.width() / 2, r.p("oy") - b.height() / 2, b.width(), b.height());
  room[0] = at.left() - hole.left();
  room[1] = hole.right() - at.right();
  room[2] = at.top() - hole.top();
  room[3] = hole.bottom() - at.bottom();
  return room[0] >= -0.01 && room[1] >= -0.01 && room[2] >= -0.01 && room[3] >= -0.01;
}

static Parts curtain(const Feature& f, const Model& m) {
  Parts out;
  if (f.pts.size() < 2) {
    out.err = "ผนังกระจกต้องมีอย่างน้อย 2 จุด";
    return out;
  }
  static const bool prof = qEnvironmentVariableIsSet("CHANGCAD_PROF");
  QElapsedTimer pt;
  pt.start();
  qint64 tMull = 0, tTr = 0, tNose = 0, tBrk = 0, tBar = 0, tPost = 0, tCuts = 0;
  int nBar = 0;
  auto lap = [&](const char* w) {
    if (prof) fprintf(stderr, "PROF cw %s %lld ms\n", w, pt.restart());
  };
  const CwLayout c = curtainLayout(f, m);
  lap("layout");
  const bool unit = c.unit;
  const double H = c.H, gt = c.gt, ug = c.ug;
  const double gs = f.p("gs", unit ? 250 : 200);
  const double hk = f.p("hk", 85), bk = f.p("bk", 0);  // hook top and anchor level above each floor
  const bool brackets = f.p("br", 1) > 0.5, glass = f.p("glass", 1) > 0.5, mf = f.p("mf", 1) > 0.5;
  // the sections turned / flipped as set by the user (e.g. a profile drawn on its side, or for the other hand), a nose
  // drawn in the profile turned to the glass, the body's front face on the line and that nose in front of it
  const bool toGlass = f.p("nauto", 1) > 0.5;
  CwSec cm, ct;
  QString e1, e2;
  if (!cwSection(f.s("m", unit ? "MUL 75x200x3" : "MUL 65x150x2.5"), m, f, f.p("mrot"), f.p("mflip") > 0.5, toGlass, !unit, cm, &e1)) {
    out.err = "เสา: " + e1;
    return out;
  }
  if (!cwSection(f.s("t", "TR 65x100x2.2"), m, f, f.p("trot"), f.p("tflip") > 0.5, toGlass, !unit, ct, &e2)) {
    out.err = "ทรานซัม: " + e2;
    return out;
  }
  const CwSec ct0 = ct;
  shiftSec(ct, c.trShift(ct.nose, 0));  // in / out: its glass face on the mullions', then as moved by hand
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
  const double wM = cm.w, dM = cm.d;
  const QVector<SkShape>& secM = cm.loops;
  // a profile given to one transom: its section as the wall's transom is set (turned, flipped), front face on the line
  QMap<QString, CwSec> secCache;
  auto secOf = [&](const QString& name, double rot = 0, bool flip = false, double off = 0) -> const CwSec& {
    const QString key = CwLayout::trKey(name, rot, flip) + QString("|o%1").arg(off, 0, 'f', 1);
    auto it = secCache.find(key);
    if (it != secCache.end()) return it.value();
    CwSec s;
    if (!cwSection(name, m, f, f.p("trot") + rot, (f.p("tflip") > 0.5) != flip, toGlass, !unit, s)) s = ct0;
    shiftSec(s, c.trShift(s.nose, off));
    return secCache.insert(key, s).value();
  };
  const gp_Dir Z = f.pl.n;
  const double side = f.p("side", 1) >= 0 ? 1 : -1;
  const double gOut = c.gy + gt;
  const double zLo = -c.me0, zHi = H + c.me1;  // the mullions' ends
  KindList frame, panes, brk;  // every solid with what it is (exports: a group and layer per kind)
  panes.now = "glass";
  // ---- corner posts on the corners' bisectors, front corner on the corner point behind the glass; a solid of each
  // one's outline trims the transoms ending on it. Bracket: a bent steel plate from each slab face along a side of the
  // post, clamped through it with one bolt across the bisector
  QVector<TopoDS_Shape> postCut(c.sides.size());
  frame.now = "post";
  if (c.corner == 2)
    for (int i = 1; i < c.sides.size(); ++i) {
      const CwSide& S = c.sides[i];
      const CwSide& P = c.sides[i - 1];
      if (!S.c0 || S.pos.isEmpty() || S.cpSpec.isEmpty()) continue;
      QVector<SkShape> l;
      QRectF b;
      if (!section(S.cpSpec, m, &f, l, b)) continue;
      turnAll(l, b, f.p("cprot"), f.p("cpflip") > 0.5);
      QVector<SkShape> sec, outer;
      double big = -1;
      for (const SkShape& sh : l) {
        const SkShape mv = moved(sh, -b.center().x(), -b.top());
        sec.push_back(mv);
        QRectF bb;
        for (const QPointF& q : skPoints(mv)) bb = bb.isNull() ? QRectF(q, QSizeF(1e-9, 1e-9)) : bb.united(QRectF(q, QSizeF(1e-9, 1e-9)));
        if (bb.width() * bb.height() > big) {
          big = bb.width() * bb.height();
          outer = {mv};
        }
      }
      Plane3 pl;
      pl.o = S.A.Translated(gp_Vec(Z) * zLo);
      pl.n = Z;
      pl.x = S.px;
      TopoDS_Shape face = sectionFace(sec, pl);
      if (!face.IsNull()) frame.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(Z) * (zHi - zLo)).Shape());
      pl.o = S.A.Translated(gp_Vec(Z) * (zLo - 50));
      TopoDS_Shape of = sectionFace(outer, pl);
      postCut[i] = of;  // its outline, made into a short solid at each transom
      if (!brackets || unit) continue;
      auto at3 = [&](const QPointF& q, double z) { return S.A.Translated(gp_Vec(S.px) * q.x() + gp_Vec(S.pb) * q.y() + gp_Vec(Z) * z); };
      auto to2 = [&](const gp_Vec& v) { return QPointF(v.Dot(gp_Vec(S.px)), v.Dot(gp_Vec(S.pb))); };
      for (const CwLayout::Brk& bk : c.bracketsAt(i, 0)) {
        if (!bk.left && !bk.right) continue;
        const double z0 = bk.z0;
        const double reach = S.cpHalf + c.bp + bk.bt;
        auto throughBolts = [&] {
          // the through bolts across the post (and any steel inside it), a nut each end
          for (const QPointF& bp : bk.bolts) {
            const gp_Pnt bc = at3(QPointF(-(reach + 14), bp.x()), bp.y());
            brk.push_back(cylAt(bc, S.px, c.bd / 2, 2 * reach + 28));
            for (double e : {0.0, 2 * reach + 18})
              brk.push_back(cylAt(bc.Translated(gp_Vec(S.px) * e), S.px, c.bd * 0.9, 10));
          }
        };
        if (bk.lying) {
          // lying on the slab: a plain 90° angle either side of the post along its bisector, the upright leg against
          // the post's side (bolted across it), the flat leg out from it anchored down into the slab
          const double len = bk.yB - bk.yF;
          const gp_Dir up = bk.down ? gp_Dir(-gp_Vec(Z)) : Z;
          const double on1 = len - 20, on0 = std::min(std::max(bk.ySlab - bk.yF + 20, 15.0), on1);
          const double ae = std::clamp(c.bae, bk.bt + 5, bk.ba - 5);
          QVector<AngleHole> h1, h2;
          if (bk.na <= 1) h1.push_back({ae, (on0 + on1) / 2, c.bad + 2, c.bsa, true});
          else
            for (int q = 0; q < bk.na; ++q) h1.push_back({ae, on0 + q * (on1 - on0) / (bk.na - 1), c.bad + 2, c.bsa, true});
          for (const QPointF& bp : bk.bolts) h2.push_back({bk.bt + (bk.bb - bk.bt) / 2, bp.x() - bk.yF, c.bd + 2, c.bsl, true});
          for (int sg : {-1, 1}) {
            if ((sg < 0 && !bk.left) || (sg > 0 && !bk.right)) continue;
            const gp_Dir u1 = sg > 0 ? S.px : gp_Dir(-gp_Vec(S.px));
            const gp_Pnt heel = at3(QPointF(sg * (S.cpHalf + c.bp), bk.yF), bk.zf);
            TopoDS_Shape ang = angleBracket(heel, u1, up, S.pb, bk.ba, bk.bb, bk.bt, len, h1, h2);
            if (!ang.IsNull()) brk.push_back(ang);
            for (const AngleHole& q : h1) {
              const gp_Pnt ac = heel.Translated(gp_Vec(u1) * q.x + gp_Vec(S.pb) * q.z);
              const gp_Dir dn(-gp_Vec(up));
              brk.push_back(cylAt(ac.Translated(gp_Vec(up) * (bk.bt + 12)), dn, c.bad / 2, bk.bt + 12 + 90));
              brk.push_back(cylAt(ac.Translated(gp_Vec(up) * (bk.bt + 10)), dn, c.bad, 10));
            }
          }
          throughBolts();
          continue;
        }
        for (int sg : {-1, 1}) {
          if ((sg < 0 && !bk.left) || (sg > 0 && !bk.right)) continue;
          const double uo = sg * (S.cpHalf + c.bp);
          const gp_Dir nF2[2] = {S.n, P.n}, dF2[2] = {S.d, P.d};
          double vEnd = -1e18;
          int fc = -1;
          for (int q = 0; q < 2; ++q) {
            const double bn = gp_Vec(S.pb).Dot(gp_Vec(nF2[q]));
            if (bn < 1e-6) continue;
            const double v = (c.gs - gp_Vec(S.px).Dot(gp_Vec(nF2[q])) * uo) / bn;
            if (v > vEnd) vEnd = v, fc = q;
          }
          if (fc < 0) continue;
          gp_Vec dF(dF2[fc]);
          const double dx = dF.Dot(gp_Vec(S.px));
          if (std::abs(dx) < 1e-6) continue;
          if (dx * sg < 0) dF.Reverse();
          const double vStart = std::min(vEnd - bk.bb, S.cpDepth - (2 * c.bd + 30)) - bk.slide;
          vEnd -= bk.slide;
          const QPointF d2 = to2(dF), n2 = to2(gp_Vec(nF2[fc]));
          const QPointF q1(uo, vStart), q2(uo, vEnd), q3 = q2 + d2 * bk.ba;
          const QPointF o1(sg * bk.bt, 0), o3 = -n2 * bk.bt;
          QPointF q2o = q2 + o1 + o3;
          QLineF(q1 + o1, q2 + o1).intersects(QLineF(q3 + o3, q3 + o3 + d2), &q2o);
          BRepBuilderAPI_MakePolygon mp;
          for (const QPointF& q : {q1, q2, q3, q3 + o3, q2o, q1 + o1}) mp.Add(at3(q, z0));
          mp.Close();
          if (mp.IsDone()) {
            BRepBuilderAPI_MakeFace mk(mp.Wire(), Standard_True);
            if (mk.IsDone()) brk.push_back(BRepPrimAPI_MakePrism(mk.Face(), gp_Vec(Z) * bk.bh).Shape());
          }
          // anchors through the leg on the face, a washer and nut in front of it
          for (int a = 0; a < bk.na; ++a) {
            const double za = bk.na <= 1 ? bk.bh / 2 : 35 + a * (bk.bh - 70) / (bk.na - 1);
            const gp_Pnt ac = at3(q2 + d2 * c.bae, z0 + za);
            const gp_Vec nv(nF2[fc]);
            brk.push_back(cylAt(ac.Translated(nv * -(bk.bt + 12)), nF2[fc], c.bad / 2, bk.bt + 12 + 90));
            brk.push_back(cylAt(ac.Translated(nv * -(bk.bt + 10)), nF2[fc], c.bad, 10));
          }
        }
        throughBolts();
      }
    }
  // a hollow box tube between two heights, at a point along the facade
  auto tube = [&](const gp_Pnt& base, const gp_Dir& dd, const gp_Dir& nn, double xc, double w, double d, double z0, double z1, double t) {
    gp_Pnt c0 = base.Translated(gp_Vec(dd) * (xc - w / 2) + gp_Vec(Z) * z0);
    TopoDS_Shape o = block(c0, dd, nn, Z, w, d, z1 - z0);
    TopoDS_Shape i = block(c0.Translated(gp_Vec(dd) * t + gp_Vec(nn) * t + gp_Vec(Z) * -1), dd, nn, Z, w - 2 * t, d - 2 * t, z1 - z0 + 2);
    if (o.IsNull() || i.IsNull()) return o;
    BRepAlgoAPI_Cut op(o, i);
    return op.HasErrors() ? o : op.Shape();
  };
  auto boxAt = [&](const gp_Pnt& base, const gp_Dir& dd, const gp_Dir& nn, double s0, double s1, double y0, double y1, double z0, double z1) {
    return block(base.Translated(gp_Vec(dd) * s0 + gp_Vec(nn) * y0 + gp_Vec(Z) * z0), dd, nn, Z, s1 - s0, y1 - y0, z1 - z0);
  };
  // a flat piece in the facade (glass): corners given as (s, z), y0..y1 across
  auto quad = [&](const gp_Pnt& base, const gp_Dir& dd, const gp_Dir& nn, const QVector<QPointF>& sz, double y0, double y1) {
    BRepBuilderAPI_MakePolygon mp;
    for (const QPointF& q : sz) mp.Add(base.Translated(gp_Vec(dd) * q.x() + gp_Vec(Z) * q.y() + gp_Vec(nn) * y0));
    mp.Close();
    if (!mp.IsDone()) return TopoDS_Shape();
    BRepBuilderAPI_MakeFace mk(mp.Wire(), Standard_True);
    if (!mk.IsDone()) return TopoDS_Shape();
    return BRepPrimAPI_MakePrism(mk.Face(), gp_Vec(nn) * (y1 - y0)).Shape();
  };

  lap("posts");
  for (int i = 0; i < c.sides.size(); ++i) {
    const CwSide& S = c.sides[i];
    if (S.pos.size() < 2) continue;
    QElapsedTimer st;
    st.start();
    const gp_Pnt A = S.A;
    const gp_Dir dd = S.d, nn = S.n;
    const int nb = S.pos.size() - 1;
    const gp_Dir xM = side > 0 ? dd : gp_Dir(-gp_Vec(dd));
    const gp_Dir xT = side > 0 ? gp_Dir(-gp_Vec(Z)) : Z;
    // ---- the nose: a web gb wide standing out of the member's face (to the glass's back, or through the joint to the
    // pressure plate), part of the member
    auto rectPrism = [&](const Plane3& pl, const gp_Vec& run, double x0, double x1, double y0, double y1) {
      TopoDS_Shape face = sectionFace({rectS(x0, y0, x1 - x0, y1 - y0, 0)}, pl);
      return face.IsNull() ? TopoDS_Shape() : BRepPrimAPI_MakePrism(face, run).Shape();
    };
    // (back: where the bar's body starts, moved in / out: the nose runs from the glass to it)
    auto withNose = [&](const TopoDS_Shape& bar, const Plane3& pl, const gp_Vec& run, double back = 0) {
      if (c.nose < 0.5 || bar.IsNull() || back <= -c.nose + 0.5) return bar;
      QElapsedTimer nt;
      nt.start();
      struct Acc { QElapsedTimer& t; qint64& a; ~Acc() { a += t.elapsed(); } } acc{nt, tNose};
      TopoDS_Shape n = rectPrism(pl, run, -c.gb / 2, c.gb / 2, -c.nose, std::max(0.0, back));
      if (n.IsNull()) return bar;
      BRepAlgoAPI_Fuse op(bar, n);
      return op.HasErrors() ? bar : op.Shape();
    };
    // stick cover: a pressure plate over the joint and a cap (a U open to the building) over the plate
    auto coverOn = [&](const Plane3& pl, const gp_Vec& run) {
      if (run.Magnitude() < 1) return;
      const double yB = -(gOut + c.gk), yP = yB - c.ppT, yF = -c.capFront(), a = c.ppW / 2 + 2, ai = c.ppW / 2 + 0.5;
      TopoDS_Shape plate = rectPrism(pl, run, -c.ppW / 2, c.ppW / 2, yP, yB);
      const char* was = frame.now;
      frame.now = "pplate";
      if (!plate.IsNull()) frame.push_back(plate);
      frame.now = "cap";
      TopoDS_Shape face = sectionFace({polyS({{-a, yB}, {-a, yF}, {a, yF}, {a, yB}, {ai, yB}, {ai, yF + 2}, {-ai, yF + 2}, {-ai, yB}})}, pl);
      if (!face.IsNull()) frame.push_back(BRepPrimAPI_MakePrism(face, run).Shape());
      frame.now = was;
    };
    // ---- stick brackets: two steel angles on the slab / beam face either side of a mullion (or post), clamping it
    // with a through bolt (slotted for in / out), each angle fixed to the face with anchors
    auto bracketsAt = [&](int k, double sc, double w) {
      if (!brackets || unit) return;
      QElapsedTimer bt;
      bt.start();
      struct Acc { QElapsedTimer& t; qint64& a; ~Acc() { a += t.elapsed(); } } acc{bt, tBrk};
      for (const CwLayout::Brk& bk : c.bracketsAt(i, k)) {
        if (!bk.left && !bk.right) continue;
        const double z0 = bk.z0;
        const double zc = bk.zb;
        QVector<AngleHole> h1, h2;
        if (bk.lying) {
          // lying on the slab top: the long side into the building, the flat leg anchored down into the slab, the
          // upright leg against the mullion's side with the through bolt (slotted in / out)
          const double yF = bk.yF, yB = bk.yB, len = yB - yF;
          const gp_Dir up = bk.down ? gp_Dir(-gp_Vec(Z)) : Z;
          const double on1 = len - 20, on0 = std::min(std::max(bk.ySlab - yF + 20, 15.0), on1);
          const double ae = std::clamp(c.bae, bk.bt + 5, bk.ba - 5);
          if (bk.na <= 1) h1.push_back({ae, (on0 + on1) / 2, c.bad + 2, c.bsa, true});
          else
            for (int q = 0; q < bk.na; ++q) h1.push_back({ae, on0 + q * (on1 - on0) / (bk.na - 1), c.bad + 2, c.bsa, true});
          for (const QPointF& bp : bk.bolts) h2.push_back({bk.bt + (bk.bb - bk.bt) / 2, bp.x() - yF, c.bd + 2, c.bsl, true});
          for (int sd : {-1, 1}) {
            if ((sd < 0 && !bk.left) || (sd > 0 && !bk.right)) continue;
            const gp_Dir u1 = sd > 0 ? dd : gp_Dir(-gp_Vec(dd));
            const gp_Pnt heel = A.Translated(gp_Vec(dd) * (sc + sd * (w / 2 + c.bp)) + gp_Vec(nn) * yF + gp_Vec(Z) * bk.zf);
            TopoDS_Shape ang = angleBracket(heel, u1, up, nn, bk.ba, bk.bb, bk.bt, len, h1, h2);
            if (!ang.IsNull()) brk.push_back(ang);
            for (const AngleHole& q : h1) {
              const gp_Pnt ac = heel.Translated(gp_Vec(u1) * q.x + gp_Vec(nn) * q.z);
              const gp_Dir dn(-gp_Vec(up));
              brk.push_back(cylAt(ac.Translated(gp_Vec(up) * (bk.bt + 12)), dn, c.bad / 2, bk.bt + 12 + 90));
              brk.push_back(cylAt(ac.Translated(gp_Vec(up) * (bk.bt + 10)), dn, c.bad, 10));
            }
          }
          const double reach = w / 2 + c.bp + bk.bt;
          for (const QPointF& bp : bk.bolts) {
            const gp_Pnt bc = A.Translated(gp_Vec(dd) * (sc - reach - 14) + gp_Vec(nn) * bp.x() + gp_Vec(Z) * bp.y());
            brk.push_back(cylAt(bc, dd, c.bd / 2, 2 * reach + 28));
            for (double e : {0.0, 2 * reach + 18})
              brk.push_back(cylAt(bc.Translated(gp_Vec(dd) * e), dd, c.bd * 0.9, 10));
          }
          continue;
        }
        const double ae = std::clamp(c.bae, bk.bt + 5, bk.ba - 5);
        if (bk.na <= 1) h1.push_back({ae, bk.bh / 2, c.bad + 2, c.bsa, true});
        else
          for (int q = 0; q < bk.na; ++q) h1.push_back({ae, 35 + q * (bk.bh - 70) / (bk.na - 1), c.bad + 2, c.bsa, true});
        for (const QPointF& bp : bk.bolts) h2.push_back({c.gs - bk.slide - bp.x(), bp.y() - z0, c.bd + 2, c.bsl, false});
        for (int sd : {-1, 1}) {
          if ((sd < 0 && !bk.left) || (sd > 0 && !bk.right)) continue;
          const gp_Dir u1 = sd > 0 ? dd : gp_Dir(-gp_Vec(dd));
          const gp_Pnt heel = A.Translated(gp_Vec(dd) * (sc + sd * (w / 2 + c.bp)) + gp_Vec(nn) * (c.gs - bk.slide) + gp_Vec(Z) * z0);
          TopoDS_Shape ang = angleBracket(heel, u1, gp_Dir(-gp_Vec(nn)), Z, bk.ba, bk.bb, bk.bt, bk.bh, h1, h2);
          if (!ang.IsNull()) brk.push_back(ang);
          // anchors into the face, a washer and nut in front of the leg
          for (const AngleHole& q : h1) {
            const gp_Pnt ac = heel.Translated(gp_Vec(u1) * q.x + gp_Vec(Z) * q.z);
            brk.push_back(cylAt(ac.Translated(gp_Vec(nn) * -(bk.bt + 12)), nn, c.bad / 2, bk.bt + 12 + 90));
            brk.push_back(cylAt(ac.Translated(gp_Vec(nn) * -(bk.bt + 10)), nn, c.bad, 10));
          }
        }
        // the through bolts with a nut each end
        const double reach = w / 2 + c.bp + bk.bt;
        (void)zc;
        for (const QPointF& bp : bk.bolts) {
          const gp_Pnt bc = A.Translated(gp_Vec(dd) * (sc - reach - 14) + gp_Vec(nn) * bp.x() + gp_Vec(Z) * bp.y());
          brk.push_back(cylAt(bc, dd, c.bd / 2, 2 * reach + 28));
          for (double e : {0.0, 2 * reach + 18})
            brk.push_back(cylAt(bc.Translated(gp_Vec(dd) * e), dd, c.bd * 0.9, 10));
        }
      }
    };
    // ---- mullions
    for (int k = 0; k <= nb; ++k) {
      if (!S.mull[k]) continue;
      frame.now = "mullion";
      const gp_Pnt at = A.Translated(gp_Vec(dd) * S.pos[k]);
      if (!unit) {
        Plane3 pl;
        pl.o = at;
        pl.n = Z;
        pl.x = xM;
        // its own ends (cut to sit on a beam by hand) or the wall's
        const double mLo = c.mullLo(i, k), mHi = c.mullHi(i, k);
        pl.o = at.Translated(gp_Vec(Z) * mLo);
        // made once, placed at each mullion (its own nose, or one added)
        const TopoDS_Shape bar = mHi - mLo < 1 ? TopoDS_Shape() : instanced("mul:" + loopsKey(secM) + numKey({mHi - mLo, cm.nose, c.nose, c.gb}), pl.o, pl.x, gp_Dir(gp_Vec(Z).Crossed(gp_Vec(pl.x))), Z, [&] {
          TopoDS_Shape face = sectionFace(secM, pl);
          if (face.IsNull()) return TopoDS_Shape();
          TopoDS_Shape b = BRepPrimAPI_MakePrism(face, gp_Vec(Z) * (mHi - mLo)).Shape();
          return cm.nose > 0.5 ? b : withNose(b, pl, gp_Vec(Z) * (mHi - mLo));
        });
        if (!bar.IsNull()) frame.push_back(bar);
        // stick cover: the pressure plate and the cap over it, along the glass
        if (c.sty == 1) {
          Plane3 pc = pl;
          pc.o = at;
          coverOn(pc, gp_Vec(Z) * H);
        }
      } else {
        // each unit has its own half mullion: the left unit's is male (a fin into the joint), the right unit's
        // female (two lips the fin slides between); the halves meet with a gap
        const double hw = (wM - ug) / 2, t = std::max(2.0, std::min(4.0, hw / 8));
        const bool left = k > 0, right = k < nb || (S.c1 && c.corner == 0);
        for (int bnd = 0; bnd < c.levels.size(); ++bnd) {
          const double z0 = c.levels[bnd] + ug / 2, z1 = (bnd + 1 < c.levels.size() ? c.levels[bnd + 1] : H) - ug / 2;
          if (left) {
            frame.push_back(tube(at, dd, nn, -(ug / 2 + hw / 2), hw, dM, z0, z1, t));
            if (mf) frame.push_back(boxAt(at, dd, nn, -ug / 2, ug / 2 - 1, dM / 2 - 3, dM / 2 + 3, z0, z1));  // male fin
          }
          if (right) {
            frame.push_back(tube(at, dd, nn, ug / 2 + hw / 2, hw, dM, z0, z1, t));
            if (mf)
              for (double y : {dM / 2 - 8, dM / 2 + 4})  // female lips either side of the fin
                frame.push_back(boxAt(at, dd, nn, -ug / 2 + 2, ug / 2, y, y + 4, z0, z1));
          }
        }
      }
      // ---- supports at each floor
      bracketsAt(k, S.pos[k], wM);
      if (brackets && unit) {
        QVector<double> hang = c.levels.mid(1);
        hang.push_back(H);
        const double hw = (wM - ug) / 2;
        for (double zl : hang) {
          // anchor on the slab edge (steel) at the bracket level, two anchor bolts M12 into the slab
          const double za = zl + bk;
          brk.push_back(boxAt(at, dd, nn, -75, 75, gs + 10, gs + 160, za, za + 10));
          brk.push_back(boxAt(at, dd, nn, -75, 75, gs + 20, gs + 32, za, za + 70));
          for (double sx : {-50.0, 50.0}) {
            const gp_Pnt ab = at.Translated(gp_Vec(dd) * sx + gp_Vec(nn) * (gs + 115) + gp_Vec(Z) * (za - 90));
            brk.push_back(cylAt(ab, Z, 6, 90 + 10 + 14));
            brk.push_back(cylAt(ab.Translated(gp_Vec(Z) * 100), Z, 12, 9));
          }
          // hooks on each half mullion of the unit above, hooked over the anchor at the hook level
          const double zh = zl + hk;
          for (int sd : {-1, 1}) {
            if ((sd < 0 && k == 0) || (sd > 0 && k == nb && !(S.c1 && c.corner == 0))) continue;
            const double cc = sd * (ug / 2 + hw / 2);
            frame.now = "unit";
            frame.push_back(boxAt(at, dd, nn, cc - 30, cc + 30, dM, dM + 10, std::min(zh - 150, zl - ug / 2 - 150), zh));
            frame.push_back(boxAt(at, dd, nn, cc - 30, cc + 30, dM, gs + 50, zh - 12, zh));
            frame.push_back(boxAt(at, dd, nn, cc - 30, cc + 30, gs + 38, gs + 50, zh - 45, zh));
          }
        }
      }
    }
    tMull += st.restart();
    // ---- horizontal members and glass, bay by bay (and unit by unit)
    for (int k = 0; k < nb; ++k) {
      const double s0 = S.pos[k], s1 = S.pos[k + 1];
      frame.now = "transom";
      // clear span between the mullions (a corner post's face is the bay line itself)
      const double this_m0 = c.transomFrom(S, k), this_m1 = c.transomTo(S, k);
      if (this_m1 - this_m0 < 1) continue;
      // a straight or sloped member from mullion to mullion, centred at zL / zR on the bay lines
      auto member = [&](const CwCut& cut, int endOf) {
        if (cut.byVent || cut.gone) return;  // the window's outer frame is there / taken out (an opening)
        const bool turned = std::abs(cut.opt.rot) > 0.01 || cut.opt.flip || std::abs(cut.opt.off) > 0.01;
        const CwSec& cs = cut.prof.isEmpty() && !turned ? ct : secOf(cut.prof.isEmpty() ? f.s("t", "TR 65x100x2.2") : cut.prof, cut.opt.rot, cut.opt.flip, cut.opt.off);
        const QVector<SkShape>& sec = cs.loops;
        const double slope = (cut.zR - cut.zL) / (s1 - s0);
        // ending on a corner post with the mitre: the bar (nose and all) runs on to the corner line, cut there to meet
        // the other side's transom, and notched round the post
        double r0 = 0, r1 = 0;
        const double ylo = std::min(cs.dy - cs.nose, -c.nose) - 2, yhi = cs.dy + cs.d + 2;
        const bool mt0 = cut.kind < 2 && c.mitreReach(i, k, true, ylo, yhi, r0), mt1 = cut.kind < 2 && c.mitreReach(i, k, false, ylo, yhi, r1);
        const double m0 = mt0 ? std::min(this_m0, r0 - 2) : this_m0, m1 = mt1 ? std::max(this_m1, r1 + 2) : this_m1;
        const double za = cut.zL + slope * (m0 - s0), zb = cut.zL + slope * (m1 - s0);
        if (cut.kind == 2 || cut.kind == 3) {  // unit sill / gutter (stack joint)
          const double z0 = cut.zL - cut.half, z1 = cut.zL + cut.half;
          frame.push_back(boxAt(A, dd, nn, m0, m1, 0, dM * 0.8, z0, z1));
          if (cut.kind == 2) {
            frame.push_back(boxAt(A, dd, nn, m0, m1, dM * 0.33, dM * 0.33 + 5, z0 - 15, z0));  // leg down into the gutter below
          } else {
            for (double y : {dM * 0.15, dM * 0.55}) frame.push_back(boxAt(A, dd, nn, m0, m1, y, y + 4, z1, z1 + 15));  // gutter lips
          }
          return;
        }
        const gp_Pnt p0 = A.Translated(gp_Vec(dd) * m0 + gp_Vec(Z) * za), p1 = A.Translated(gp_Vec(dd) * m1 + gp_Vec(Z) * zb);
        const gp_Vec run(p0, p1);
        if (run.Magnitude() < 1) return;
        const gp_Dir ax(run);
        gp_Vec xv = gp_Vec(xT) - gp_Vec(ax) * gp_Vec(xT).Dot(gp_Vec(ax));
        if (xv.Magnitude() < 1e-9) return;
        Plane3 pl;
        pl.o = p0;
        pl.n = ax;
        pl.x = gp_Dir(xv);
        // made once for every bay alike (same section, length, slope and notches), placed in each
        const double nE0 = mt0 ? m0 : c.noseFrom(S, k), nE1 = mt1 ? m1 : c.noseTo(S, k);
        // the glass runs on past it (in front): the bar is its profile only, mullion side to mullion side - nothing
        // added, no nose run on (the glass is not held on it)
        const bool behind = cut.opt.gl == 1 && !c.unit;
        const QByteArray key = "tr:" + loopsKey(sec) +
                               numKey({cs.nose, cs.d, cs.w, c.nose, c.gb, side, slope, m1 - m0, nE0 - m0, nE1 - m0, xT.Z(), ax.Z(), behind ? 1.0 : 0.0, cs.dy});
        QElapsedTimer bt;
        bt.start();
        ++nBar;
        TopoDS_Shape bar = instanced(key, p0, dd, nn, Z, [&]() -> TopoDS_Shape {
        TopoDS_Shape face = sectionFace(sec, pl);
        if (face.IsNull()) return TopoDS_Shape();
        TopoDS_Shape bar = BRepPrimAPI_MakePrism(face, run).Shape();
        if (behind) return bar;
        if (cs.nose > 0.5) {
          // its own nose (drawn in the profile), notched: the bar runs on to the mullions' noses and its body is cut
          // back at each end to the mullion's side, so the nose meets the mullion's nose
          const double n0 = mt0 ? m0 : c.noseFrom(S, k), n1 = mt1 ? m1 : c.noseTo(S, k);
          if (n0 < m0 - 0.05 || n1 > m1 + 0.05) {
            const double zn0 = cut.zL + slope * (n0 - s0), zn1 = cut.zL + slope * (n1 - s0);
            const gp_Pnt q0 = A.Translated(gp_Vec(dd) * n0 + gp_Vec(Z) * zn0), q1 = A.Translated(gp_Vec(dd) * n1 + gp_Vec(Z) * zn1);
            Plane3 pn = pl;
            pn.o = q0;
            TopoDS_Shape fn = sectionFace(sec, pn);
            if (!fn.IsNull()) {
              TopoDS_Shape longBar = BRepPrimAPI_MakePrism(fn, gp_Vec(q0, q1)).Shape();
              const double zr = cs.w + cs.d + std::abs(zn1 - zn0) + 200, zc = (zn0 + zn1) / 2;
              TopTools_ListOfShape tools;
              if (n0 < m0 - 0.05) tools.Append(boxAt(A, dd, nn, n0 - 5, m0, cs.dy, cs.dy + cs.d + 50, zc - zr, zc + zr));
              if (n1 > m1 + 0.05) tools.Append(boxAt(A, dd, nn, m1, n1 + 5, cs.dy, cs.dy + cs.d + 50, zc - zr, zc + zr));
              TopTools_ListOfShape args;
              args.Append(longBar);
              BRepAlgoAPI_Cut op;
              op.SetArguments(args);
              op.SetTools(tools);
              op.Build();
              if (op.IsDone() && !op.HasErrors()) bar = op.Shape();
            }
          }
        } else if (c.nose > 0.5) {
          // no nose in its profile: one added, notched to the mullions' noses (four-sided) or between their sides
          const double n0 = mt0 ? m0 : c.noseFrom(S, k), n1 = mt1 ? m1 : c.noseTo(S, k);
          const gp_Pnt q0 = A.Translated(gp_Vec(dd) * n0 + gp_Vec(Z) * (cut.zL + slope * (n0 - s0)));
          const gp_Pnt q1 = A.Translated(gp_Vec(dd) * n1 + gp_Vec(Z) * (cut.zL + slope * (n1 - s0)));
          Plane3 pn = pl;
          pn.o = q0;
          bar = withNose(bar, pn, gp_Vec(q0, q1), cs.dy);
        }
        return bar;
        });
        tBar += bt.restart();
        if (bar.IsNull()) return;
        // the top / bottom transom: notched on a face at each end (dropped onto the cleats), or a leg routed off its
        // whole length
        QRectF nr;
        bool nFull = false;
        if (endOf != 0 && cut.kind == 0 && !behind && c.endNotch(cs, endOf > 0, side, nr, &nFull)) {
          const TopoDS_Shape uncut = bar;
          const double L = std::min(c.enl, (m1 - m0) / 2);
          bar = instanced(key + "|en:" + numKey({nr.left(), nr.top(), nr.right(), nr.bottom(), nFull ? 1.0 : 0.0, L}), p0, dd, nn, Z, [&] {
            auto sweep = [&](double a0, double a1) {
              Plane3 pb = pl;
              pb.o = A.Translated(gp_Vec(dd) * a0 + gp_Vec(Z) * (cut.zL + slope * (a0 - s0)));
              return rectPrism(pb, gp_Vec(dd) * (a1 - a0) + gp_Vec(Z) * (slope * (a1 - a0)), nr.left(), nr.right(), nr.top(), nr.bottom());
            };
            TopTools_ListOfShape args, tools;
            args.Append(uncut);
            if (nFull) {
              tools.Append(sweep(std::min(m0, nE0) - 2, std::max(m1, nE1) + 2));
            } else {
              tools.Append(sweep(m0 - 2, m0 + L));
              tools.Append(sweep(m1 - L, m1 + 2));
            }
            BRepAlgoAPI_Cut op;
            op.SetArguments(args);
            op.SetTools(tools);
            op.Build();
            return op.IsDone() && !op.HasErrors() ? op.Shape() : uncut;
          });
        }
        // stick cover: plate and cap between the mullions' caps (not where the glass runs on past)
        if (c.sty == 1 && cut.opt.gl != 1) {
          const double e = c.ppW / 2 + 2;
          const double n0 = k == 0 && S.c0 && c.corner != 1 ? m0 : std::max(m0, s0 + e), n1 = k == nb - 1 && S.c1 && c.corner != 1 ? m1 : std::min(m1, s1 - e);
          const gp_Pnt q0 = A.Translated(gp_Vec(dd) * n0 + gp_Vec(Z) * (cut.zL + slope * (n0 - s0)));
          const gp_Pnt q1 = A.Translated(gp_Vec(dd) * n1 + gp_Vec(Z) * (cut.zL + slope * (n1 - s0)));
          Plane3 pc = pl;
          pc.o = q0;
          coverOn(pc, gp_Vec(q0, q1));
        }
        // ending on a corner post: notched round it (the post's outline cut out); with the mitre also cut on the
        // corner line, where it meets the other side's transom (else it ends on the post's side: a bevel)
        if (c.corner == 2) {
          TopTools_ListOfShape tools;
          const double zr = cs.w + cs.d + std::abs(zb - za) + 400, zc = (za + zb) / 2;
          QByteArray pkey;
          for (int e = 0; e < 2; ++e) {
            const int pi = e == 0 ? (k == 0 && S.c0 ? i : -1) : (k == nb - 1 && S.c1 ? i + 1 : -1);
            if (pi < 0 || pi >= postCut.size() || postCut[pi].IsNull()) continue;
            // the post's outline over the transom's height only
            const TopoDS_Shape of = postCut[pi].Moved(TopLoc_Location(gp_Trsf(gp_Trsf()) * [&] {
              gp_Trsf t;
              t.SetTranslation(gp_Vec(Z) * (zc - zr - (zLo - 50)));
              return t;
            }()));
            tools.Append(BRepPrimAPI_MakePrism(of, gp_Vec(Z) * (2 * zr)).Shape());
            {
              // where the post stands from this transom's start, its turn, and its outline
              const CwSide& Q = c.sides[pi];
              const gp_Vec rel(p0, Q.A);
              pkey += c.sides[pi].cpSpec.toUtf8() +
                      numKey({double(e), e == 0 ? (mt0 ? 1.0 : 0.0) : (mt1 ? 1.0 : 0.0), rel.Dot(gp_Vec(dd)), rel.Dot(gp_Vec(nn)), gp_Vec(Q.px).Dot(gp_Vec(dd)),
                              gp_Vec(Q.px).Dot(gp_Vec(nn)), f.p("cprot"), f.p("cpflip"), zc - za});
            }
            if (!(e == 0 ? mt0 : mt1)) continue;
            // the far side of the corner line: everything across it from this transom
            const CwSide& Q = c.sides[pi];
            const double dp = gp_Vec(dd).Dot(gp_Vec(Q.px));
            const double sg = e == 0 ? (dp > 0 ? 1 : -1) : (dp > 0 ? -1 : 1);
            const double big = 3 * (cs.w + cs.d + std::max(cs.nose, c.nose)) + 2000;
            tools.Append(block(Q.A.Translated(gp_Vec(Q.px) * (sg > 0 ? -big : 0) + gp_Vec(Q.pb) * -big + gp_Vec(Z) * (zc - zr)), Q.px, Q.pb, Z, big,
                               2 * big, 2 * zr));
          }
          if (!tools.IsEmpty()) {
            QElapsedTimer ct;
            ct.start();
            struct Acc { QElapsedTimer& t; qint64& a; ~Acc() { a += t.elapsed(); } } acc{ct, tPost};
            // the same cut at every level of this bay (only the height differs): made once, placed at each
            const TopoDS_Shape uncut = bar;
            bar = instanced(key + "|post:" + pkey + numKey({zr}), p0, dd, nn, Z, [&] {
              TopTools_ListOfShape args;
              args.Append(uncut);
              BRepAlgoAPI_Cut op;
              op.SetArguments(args);
              op.SetTools(tools);
              op.SetRunParallel(Standard_True);
              op.SetUseOBB(Standard_True);
              op.Build();
              return op.IsDone() && !op.HasErrors() ? op.Shape() : uncut;
            });
          }
        }
        // a stretched upright runs through it here: the bar cut back to the upright's sides
        if (!unit)
          if (const QVector<double> xs = c.subsThrough(i, k, cut.org); !xs.isEmpty()) {
            TopTools_ListOfShape tools, args;
            for (double x : xs) {
              const double zc = cut.zL + slope * (x - s0), zr = cs.w + cs.d + 100;
              tools.Append(boxAt(A, dd, nn, x - c.wT / 2, x + c.wT / 2, ylo - 20, yhi + 20, zc - zr, zc + zr));
            }
            args.Append(bar);
            BRepAlgoAPI_Cut op;
            op.SetArguments(args);
            op.SetTools(tools);
            op.Build();
            if (op.IsDone() && !op.HasErrors()) bar = op.Shape();
          }
        frame.push_back(bar);
      };
      QElapsedTimer cu;
      cu.start();
      for (int bnd = 0; bnd < c.bands(); ++bnd) {
        const QVector<CwCut> cs = c.cuts(i, k, unit ? bnd : -1);
        tCuts += cu.restart();
        // (the bottom one and the top one of the bay: the wall's bottom / top transoms)
        for (int j = 0; j < cs.size(); ++j) member(cs[j], unit ? 0 : j == 0 ? -1 : j + 1 == cs.size() ? 1 : 0);
        cu.restart();
      }
      // short uprights splitting a cell left / right: the transom's section standing between the cell's transoms (one
      // stretched over cells from its lowest cell's bottom transom to its highest one's top transom, in one piece)
      frame.now = "mullion";
      if (!unit) {
        const QVector<CwCut> cs = c.cuts(i, k, -1);
        for (const CwLayout::SubRun& r : c.subRuns(i, k, cs)) {
            const double x = r.s;
            auto zAt = [&](const CwCut& q) { return q.zL + (q.zR - q.zL) * (x - s0) / (s1 - s0); };
            const double z0 = zAt(cs[r.j0]) + (cs[r.j0].gone ? -cs[r.j0].half : cs[r.j0].half);
            const double z1 = zAt(cs[r.j1 + 1]) - (cs[r.j1 + 1].gone ? -cs[r.j1 + 1].half : cs[r.j1 + 1].half);
            if (z1 - z0 < 20) continue;
            Plane3 pu;
            pu.o = A.Translated(gp_Vec(dd) * x + gp_Vec(Z) * z0);
            pu.n = Z;
            pu.x = xM;
            TopoDS_Shape face = sectionFace(ct.loops, pu);
            if (!face.IsNull()) frame.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(Z) * (z1 - z0)).Shape());
          }
      }
    }
  }
  (void)tTr;
  if (prof)
    fprintf(stderr, "PROF cw mullions %lld ms (nose fuse %lld, brackets %lld), transom bars %d %lld ms, post cuts %lld, layout cuts %lld\n", tMull,
            tNose, tBrk, nBar, tBar, tPost, tCuts);
  lap("sides");
  if (glass)
    for (const CwLayout::Pane& p : c.panes()) {
      const CwSide& S = c.sides[p.side];
      // layer by layer (a laminated one's film, an insulated unit's panes with the air between), the back on the set line
      const double y0 = -(c.gy + p.glass.total());
      for (const auto& sl : p.glass.slabs()) panes.push_back(quad(S.A, S.d, S.n, p.sz, y0 + sl.first, y0 + sl.first + sl.second));
    }
  // windows in cells: outer frame and sash (butt jointed, front face on the line), glass in front held on the sash;
  // shown open about the hinge line at the glass's outer face
  frame.now = "vent";
  if (!unit) {
    QMap<QString, QVector<SkShape>> plain;
    auto secPlain = [&](const QString& name) -> const QVector<SkShape>& {
      auto it = plain.find(name);
      if (it != plain.end()) return it.value();
      QVector<SkShape> l, o;
      QRectF b;
      if (section(name, m, &f, l, b))
        for (const SkShape& sh : l) o.push_back(moved(sh, -b.center().x(), -b.top()));
      return plain.insert(name, o).value();
    };
    QStringList bad;
    for (const CwLayout::VentGeo& g : c.ventGeos()) {
      if (!g.why.isEmpty()) {
        bad << g.why;
        continue;
      }
      const CwSide& S = c.sides[g.v->side];
      const gp_Pnt A = S.A;
      const gp_Dir dd = S.d, nn = S.n;
      const gp_Dir xM = side > 0 ? dd : gp_Dir(-gp_Vec(dd));
      const gp_Dir xT = side > 0 ? gp_Dir(-gp_Vec(Z)) : Z;
      QVector<TopoDS_Shape> parts;
      // a member: up (s at its centre, z0..z1) or along (z at its centre, s0..s1)
      auto up = [&](const QString& sp, double s, double z0, double z1) {
        Plane3 pl;
        pl.o = A.Translated(gp_Vec(dd) * s + gp_Vec(Z) * z0);
        pl.n = Z;
        pl.x = xM;
        TopoDS_Shape face = sectionFace(secPlain(sp), pl);
        if (!face.IsNull() && z1 - z0 > 1) parts.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(Z) * (z1 - z0)).Shape());
      };
      auto along = [&](const QString& sp, double z, double s0, double s1) {
        Plane3 pl;
        pl.o = A.Translated(gp_Vec(dd) * s0 + gp_Vec(Z) * z);
        pl.n = dd;
        pl.x = xT;
        TopoDS_Shape face = sectionFace(secPlain(sp), pl);
        if (!face.IsNull() && s1 - s0 > 1) parts.push_back(BRepPrimAPI_MakePrism(face, gp_Vec(dd) * (s1 - s0)).Shape());
      };
      const CwLayout::Vent& v = *g.v;
      // its own glass (or the wall's)
      const GlassSpec vgs = v.gls.isEmpty() ? c.glass : GlassSpec::read(v.gls, c.gt);
      // four members round s0..s1 × z0..z1 (their face widths): the sides full length and top / bottom between them,
      // or all four cut at the corners (mitred: each member kept inside its own trapezoid)
      auto frame4 = [&](const QString& sS, const QString& sT, const QString& sB, double s0, double s1, double z0, double z1, double wS, double wT,
                        double wB, bool mit) {
        auto cut = [&](int before, const QVector<QPointF>& trap) {
          if (!mit || parts.size() <= before) return;
          BRepAlgoAPI_Common op(parts.last(), quad(A, dd, nn, trap, -3000, 3000));
          if (op.IsDone() && !op.HasErrors()) parts.last() = op.Shape();
        };
        int n = parts.size();
        up(sS, s0 + wS / 2, z0, z1);
        cut(n, {{s0, z0}, {s0 + wS, z0 + wB}, {s0 + wS, z1 - wT}, {s0, z1}});
        n = parts.size();
        up(sS, s1 - wS / 2, z0, z1);
        cut(n, {{s1, z0}, {s1, z1}, {s1 - wS, z1 - wT}, {s1 - wS, z0 + wB}});
        n = parts.size();
        if (wB > 0) {
          along(sB, z0 + wB / 2, mit ? s0 : s0 + wS, mit ? s1 : s1 - wS);
          cut(n, {{s0, z0}, {s1, z0}, {s1 - wS, z0 + wB}, {s0 + wS, z0 + wB}});
        }
        n = parts.size();
        along(sT, z1 - wT / 2, mit ? s0 : s0 + wS, mit ? s1 : s1 - wS);
        cut(n, {{s0 + wS, z1 - wT}, {s1 - wS, z1 - wT}, {s1, z1}, {s0, z1}});
      };
      if (v.door()) {
        // the door frame (two jambs from the floor and a head), then each leaf with its glass, pull handles both faces
        up(v.fs, g.m0 + g.fsw / 2, g.zb, g.zt);
        up(v.fs, g.m1 - g.fsw / 2, g.zb, g.zt);
        along(v.ft, g.zt - g.ftw / 2, g.m0 + g.fsw, g.m1 - g.fsw);
        for (const TopoDS_Shape& p : parts) frame.push_back(p);
        const double ld = c.secSize.value(v.ss).height();
        for (int li = 0; li < g.leaf.size(); ++li) {
          parts.clear();
          const double l0 = g.leaf[li].first, l1 = g.leaf[li].second;
          up(v.ss, l0 + g.ssw / 2, g.c0, g.c1);
          up(v.ss, l1 - g.ssw / 2, g.c0, g.c1);
          along(v.sb, g.c0 + g.sbw / 2, l0 + g.ssw, l1 - g.ssw);
          along(v.st, g.c1 - g.stw / 2, l0 + g.ssw, l1 - g.ssw);
          const bool atStart = g.hingeAtStart[li];
          const double hs = atStart ? l1 - g.ssw / 2 : l0 + g.ssw / 2;
          const double hz0 = g.c0 + 750, hz1 = std::min(g.c1 - 100, g.c0 + 1350);
          parts.push_back(boxAt(A, dd, nn, hs - 12, hs + 12, ld + 10, ld + 50, hz0, hz1));
          parts.push_back(boxAt(A, dd, nn, hs - 12, hs + 12, -50, -10, hz0, hz1));
          QVector<QPointF> sz{{l0 + g.ssw - 10, g.c0 + g.sbw - 10}, {l1 - g.ssw + 10, g.c0 + g.sbw - 10}, {l1 - g.ssw + 10, g.c1 - g.stw + 10},
                              {l0 + g.ssw - 10, g.c1 - g.stw + 10}};
          TopoDS_Shape gl;
          if (glass) {
            TopoDS_Compound gc;
            BRep_Builder bb;
            bb.MakeCompound(gc);
            for (const auto& sl : vgs.slabs()) bb.Add(gc, quad(A, dd, nn, sz, ld / 2 - vgs.total() / 2 + sl.first, ld / 2 - vgs.total() / 2 + sl.first + sl.second));
            gl = gc;
          }
          if (v.open > 0.5) {
            // swing out about the hinge side's outer face
            const gp_Pnt hp = A.Translated(gp_Vec(dd) * (atStart ? l0 : l1));
            const gp_Pnt free = A.Translated(gp_Vec(dd) * ((l0 + l1) / 2) + gp_Vec(Z) * ((g.c0 + g.c1) / 2));
            gp_Trsf t;
            t.SetRotation(gp_Ax1(hp, Z), v.open * M_PI / 180);
            const double sg = gp_Vec(A, free.Transformed(t)).Dot(gp_Vec(nn)) < gp_Vec(A, free).Dot(gp_Vec(nn)) ? 1 : -1;
            t.SetRotation(gp_Ax1(hp, Z), sg * v.open * M_PI / 180);
            for (TopoDS_Shape& p : parts) p = BRepBuilderAPI_Transform(p, t, true).Shape();
            if (!gl.IsNull()) gl = BRepBuilderAPI_Transform(gl, t, true).Shape();
          }
          for (const TopoDS_Shape& p : parts) frame.push_back(p);
          if (!gl.IsNull()) panes.push_back(gl);
        }
        continue;
      }
      frame4(v.fs, v.ft, v.fb, g.m0, g.m1, g.zb, g.zt, g.fsw, g.ftw, g.fbw, v.joint & 1);
      for (const TopoDS_Shape& p : parts) frame.push_back(p);
      parts.clear();
      // the sash and its glass (moved together when shown open)
      frame4(v.ss, v.st, v.sb, g.a0, g.a1, g.c0, g.c1, g.ssw, g.stw, g.sbw, v.joint & 2);
      // a handle on the inside face: at the bottom (awning) or the side away from the hinges (casement)
      const double hd = c.secSize.value(v.sb).height();
      const double hs = v.kind == 1 ? (g.a0 + g.a1) / 2 : v.kind == 2 ? g.a1 - g.ssw / 2 : g.a0 + g.ssw / 2;
      const double hz = v.kind == 1 ? g.c0 + g.sbw / 2 : (g.c0 + g.c1) / 2;
      // two handles: a quarter in from each end
      for (int q = 0; q < std::max(1, v.hd); ++q) {
        const double hq = v.hd >= 2 && v.kind == 1 ? g.a0 + (g.a1 - g.a0) * (q == 0 ? 0.25 : 0.75) : hs;
        const double zq = v.hd >= 2 && v.kind != 1 ? g.c0 + (g.c1 - g.c0) * (q == 0 ? 0.3 : 0.7) : hz;
        parts.push_back(boxAt(A, dd, nn, hq - (v.kind == 1 ? 60 : 12), hq + (v.kind == 1 ? 60 : 12), hd, hd + 30, zq - (v.kind == 1 ? 12 : 60),
                              zq + (v.kind == 1 ? 12 : 60)));
        if (v.hd < 2) break;
      }
      QVector<QPointF> sz{g.glass.topLeft(), g.glass.topRight(), g.glass.bottomRight(), g.glass.bottomLeft()};
      TopoDS_Shape gl;
      if (glass) {
        TopoDS_Compound gc;
        BRep_Builder bb;
        bb.MakeCompound(gc);
        const double y0 = -(c.gy + vgs.total());
        for (const auto& sl : vgs.slabs()) bb.Add(gc, quad(A, dd, nn, sz, y0 + sl.first, y0 + sl.first + sl.second));
        gl = gc;
      }
      if (v.open > 0.5) {
        // turn outwards about the hinge: the glass's top edge (awning) or its hinge side (casement), at its outer face
        const gp_Pnt hp = A.Translated(gp_Vec(nn) * -gOut + gp_Vec(dd) * (v.kind == 3 ? g.glass.right() : g.glass.left()) +
                                       gp_Vec(Z) * (v.kind == 1 ? g.glass.bottom() : g.glass.top()));
        const gp_Dir axis = v.kind == 1 ? dd : Z;
        // the sign that sends the free edge out of the building (against nn)
        const gp_Pnt free = A.Translated(gp_Vec(dd) * g.glass.center().x() + gp_Vec(Z) * g.glass.center().y());
        gp_Trsf t;
        t.SetRotation(gp_Ax1(hp, axis), v.open * M_PI / 180);
        const double sg = gp_Vec(A, free.Transformed(t)).Dot(gp_Vec(nn)) < gp_Vec(A, free).Dot(gp_Vec(nn)) ? 1 : -1;
        t.SetRotation(gp_Ax1(hp, axis), sg * v.open * M_PI / 180);
        for (TopoDS_Shape& p : parts) p = BRepBuilderAPI_Transform(p, t, true).Shape();
        if (!gl.IsNull()) gl = BRepBuilderAPI_Transform(gl, t, true).Shape();
      }
      for (const TopoDS_Shape& p : parts) frame.push_back(p);
      if (!gl.IsNull()) panes.push_back(gl);
    }
    Q_UNUSED(bad);  // the window panel says why a window does not fit
  }
  lap("glass+vents");
  out.a = compound(frame.v);
  out.b = compound(panes.v);
  out.c = compound(brk.v);
  out.ta = frame.tags();
  out.tb = panes.tags();
  out.tc = brk.tags();
  lap("compound");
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
  Flat out;
  if (sectionInPieces(f)) {
    const QVector<Flat> all = flatPieces(f, m);
    return all.isEmpty() ? out : all[0];
  }
  if (f.S.contains("sec")) {
    // unrolled: the drawn face's runs side by side (sheet: less the bend deduction at each fold), grooves / bends between
    const QVector<QPointF> pts = panelSection(f);
    const bool closed = f.p("closed") > 0.5 && pts.size() >= 3;
    QVector<double> lens, turns;
    sectionRuns(pts, closed, lens, turns);
    const bool sheet = f.s("kind") == "sheet";
    const double t = std::max(0.1, f.p("t", sheet ? 1.5 : 4)), r = std::max(0.0, f.p("r", sheet ? t : 0.5));
    const double K = std::clamp(f.p("k", sheet ? 0.33 : 0.5), 0.0, 1.0), len = std::max(1.0, f.p("len", 3000));
    auto deduct = [&](double deg) {
      if (!sheet) return 0.0;
      const double th = std::abs(deg) * M_PI / 180;
      if (f.p("bd", -1) >= 0) return f.p("bd", -1) * (th / (M_PI / 2));
      return 2 * (r + t) * std::tan(th / 2) - th * (r + K * t);
    };
    double x = 0;
    for (int i = 0; i < lens.size(); ++i) {
      x += lens[i];
      if (i < turns.size() && (closed ? i + 1 < lens.size() : true) && std::abs(turns[i]) > 0.5) {
        const double dd = deduct(turns[i]);
        x -= dd / 2;
        out.bends.push_back(QLineF(x, 0, x, len));
        x -= dd / 2;
      }
    }
    out.outline = {{0, 0}, {x, 0}, {x, len}, {0, len}};
    out.box = QRectF(0, 0, x, len);
    out.bendDeduction = deduct(90);
    return out;
  }
  PanelGeo g = panelGeo(f);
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

// ---- a panel drawn by its section: the drawn line is the face, the sheet t thick on one side, pushed along the normal
QVector<QPointF> panelSection(const Feature& f) {
  QVector<QPointF> out;
  const QVector<double> v = nums(f.s("sec"));
  for (int i = 0; i + 1 < v.size(); i += 2) {
    const QPointF q(v[i], v[i + 1]);
    if (out.isEmpty() || QLineF(out.last(), q).length() > 1e-6) out.push_back(q);
  }
  if (f.p("closed") > 0.5 && out.size() > 2 && QLineF(out.first(), out.last()).length() < 1e-6) out.pop_back();
  return out;
}

QString panelSectionText(const QVector<QPointF>& pts) {
  QStringList parts;
  for (const QPointF& q : pts) parts << QString("%1,%2").arg(QString::number(q.x(), 'f', 1), QString::number(q.y(), 'f', 1));
  return parts.join("; ");
}

void sectionRuns(const QVector<QPointF>& pts, bool closed, QVector<double>& lens, QVector<double>& turns) {
  lens.clear();
  turns.clear();
  const int n = pts.size();
  const int segs = closed ? n : n - 1;
  for (int i = 0; i < segs; ++i) lens.push_back(QLineF(pts[i], pts[(i + 1) % n]).length());
  // the turn at each point between two runs (closed: the last one is at the first point, the seam)
  const int nt = closed ? n : n - 2;
  for (int i = 0; i < nt; ++i) {
    const QPointF a = pts[i % n], b = pts[(i + 1) % n], c = pts[(i + 2) % n];
    const double a1 = std::atan2(b.y() - a.y(), b.x() - a.x()), a2 = std::atan2(c.y() - b.y(), c.x() - b.x());
    double d = (a2 - a1) * 180 / M_PI;
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    turns.push_back(d);
  }
}

QVector<QPointF> sectionFromRuns(const QPointF& start, double dirDeg, const QVector<double>& lens, const QVector<double>& turns) {
  QVector<QPointF> out{start};
  double a = dirDeg * M_PI / 180;
  QPointF p = start;
  for (int i = 0; i < lens.size(); ++i) {
    if (i > 0) a += (i - 1 < turns.size() ? turns[i - 1] : 0) * M_PI / 180;
    p += QPointF(std::cos(a), std::sin(a)) * lens[i];
    out.push_back(p);
  }
  return out;
}

// the drawn line moved d to its left (mitred corners)
static QVector<QPointF> offsetLine(const QVector<QPointF>& p, double d, bool closed) {
  const int n = p.size();
  QVector<QPointF> out;
  if (n < 2) return out;
  auto nrm = [&](int i) {
    const QPointF a = p[i % n], b = p[(i + 1) % n];
    const double l = QLineF(a, b).length();
    return l > 1e-9 ? QPointF(-(b.y() - a.y()) / l, (b.x() - a.x()) / l) : QPointF(0, 0);
  };
  for (int j = 0; j < n; ++j) {
    const bool end0 = !closed && j == 0, end1 = !closed && j == n - 1;
    if (end0) {
      out.push_back(p[0] + nrm(0) * d);
      continue;
    }
    if (end1) {
      out.push_back(p[n - 1] + nrm(n - 2) * d);
      continue;
    }
    const QPointF n0 = nrm(j - 1 + (j == 0 ? n : 0)), n1 = nrm(j);
    const QPointF m = n0 + n1;
    const double c = (n0.x() * n1.x() + n0.y() * n1.y());
    if (c < -0.95 || (m.x() * m.x() + m.y() * m.y()) < 1e-9) {
      out.push_back(p[j] + n1 * d);
      continue;
    }
    // mitre: along the bisector, d / cos(half the turn)
    const double k = d * 2 / (1 + c);
    out.push_back(p[j] + m * (k / 2));
  }
  return out;
}

static double polyArea(const QVector<QPointF>& p) {
  double a = 0;
  for (int i = 0; i < p.size(); ++i) a += p[i].x() * p[(i + 1) % p.size()].y() - p[(i + 1) % p.size()].x() * p[i].y();
  return a / 2;
}

QString openingFromFaces(const QVector<gp_Pnt>& pts, const QVector<gp_Dir>& ns, const gp_Dir& eye, gp_Dir& N, gp_Dir& x, gp_Dir& y,
                         QVector<QPointF>& cs, double& cx, double& cy) {
  cs.clear();
  cx = cy = 0;
  if (pts.size() != 4 || ns.size() != 4) return "ต้องคลิก 4 ผิว";
  // square to the faces clicked (two of them across each other), towards the viewer
  gp_Vec nv;
  double best = 0;
  for (int i = 0; i < 4; ++i)
    for (int j = i + 1; j < 4; ++j) {
      const gp_Vec c = gp_Vec(ns[i]).Crossed(gp_Vec(ns[j]));
      if (c.Magnitude() > best) best = c.Magnitude(), nv = c;
    }
  if (best < 0.5) return "ผิวที่คลิกขนานกันหมด · คลิกผิวข้างเสาสองข้าง และผิวทรานซัม / คานบน-ล่าง";
  N = gp_Dir(nv);
  if (N.Dot(eye) > 0) N.Reverse();
  if (std::abs(N.Z()) < 0.9) {
    y = gp_Dir(gp_Vec(0, 0, 1) - gp_Vec(N) * N.Z());
    x = y.Crossed(N);
  } else {
    x = gp_Dir(gp_Vec(1, 0, 0) - gp_Vec(N) * N.X());
    y = N.Crossed(x);
  }
  const gp_Pnt O = pts[0];
  struct L2 { double nx, ny, c, a; };  // n·q = c, n into the opening; a: n's angle
  QVector<L2> ls;
  QVector<QPointF> q2;
  for (const gp_Pnt& p : pts) {
    const gp_Vec d(O, p);
    q2.push_back(QPointF(d.Dot(gp_Vec(x)), d.Dot(gp_Vec(y))));
    cx += q2.last().x() / 4, cy += q2.last().y() / 4;
  }
  for (int i = 0; i < 4; ++i) {
    double nx = gp_Vec(ns[i]).Dot(gp_Vec(x)), ny = gp_Vec(ns[i]).Dot(gp_Vec(y));
    const double m = std::hypot(nx, ny);
    if (m < 0.3) return "ผิวที่คลิกเป็นผิวหน้า (ขนานกับแผ่น) · คลิกผิวด้านข้างที่ล้อมช่อง";
    nx /= m, ny /= m;
    double c = nx * q2[i].x() + ny * q2[i].y();
    if (nx * cx + ny * cy < c) nx = -nx, ny = -ny, c = -c;  // the opening's middle on the inner side
    ls.push_back({nx, ny, c, std::atan2(ny, nx)});
  }
  std::sort(ls.begin(), ls.end(), [](const L2& a, const L2& b) { return a.a < b.a; });
  for (int i = 0; i < 4; ++i) {
    const L2 &a = ls[i], &b = ls[(i + 1) % 4];
    const double det = a.nx * b.ny - a.ny * b.nx;
    if (std::abs(det) < 0.2) return "ต้องเป็นผิว 4 ด้านที่ล้อมช่อง (ซ้าย ล่าง ขวา บน) · คลิกใหม่";
    cs.push_back(QPointF((a.c * b.ny - b.c * a.ny) / det, (a.nx * b.c - b.nx * a.c) / det));
  }
  for (const QPointF& c : cs)
    for (const L2& l : ls)
      if (l.nx * c.x() + l.ny * c.y() < l.c - 1) return "ผิวที่คลิกไม่ได้ล้อมช่องเดียวกัน · คลิกใหม่ 4 ด้านของช่องเดียว";
  return QString();
}

bool panelInFrame(const QVector<gp_Pnt>& pts, const gp_Dir& fallback, const gp_Dir& eye, double gap, double inset, Plane3& pl, double& W, double& H) {
  if (pts.size() < 2) return false;
  // the plane of the corners, facing the viewer
  gp_Vec nv;
  if (pts.size() >= 4) nv = gp_Vec(pts[0], pts[2]).Crossed(gp_Vec(pts[1], pts[3]));
  else if (pts.size() == 3) nv = gp_Vec(pts[0], pts[1]).Crossed(gp_Vec(pts[0], pts[2]));
  if (nv.Magnitude() < 1e-3) nv = gp_Vec(fallback);
  gp_Dir n(nv);
  if (n.Dot(eye) > 0) n.Reverse();
  gp_Dir x, y;
  if (std::abs(n.Z()) < 0.9) {
    y = gp_Dir(gp_Vec(0, 0, 1) - gp_Vec(n) * n.Z());
    x = y.Crossed(n);
  } else {
    gp_Vec e(pts[0], pts[1]);
    e -= gp_Vec(n) * e.Dot(gp_Vec(n));
    if (e.Magnitude() < 1e-6) e = gp_Vec(1, 0, 0) - gp_Vec(n) * n.X();
    x = gp_Dir(e);
    y = n.Crossed(x);
  }
  gp_XYZ cs(0, 0, 0);
  for (const gp_Pnt& p : pts) cs += p.XYZ();
  const gp_Pnt c(cs / pts.size());
  QVector<double> us, vs;
  double depth = 0;
  for (const gp_Pnt& p : pts) {
    const gp_Vec d(c, p);
    us.push_back(d.Dot(gp_Vec(x)));
    vs.push_back(d.Dot(gp_Vec(y)));
    depth += d.Dot(gp_Vec(n)) / pts.size();
  }
  std::sort(us.begin(), us.end());
  std::sort(vs.begin(), vs.end());
  // four corners: the rectangle inside them all (two smallest / largest of each); fewer: their box
  const int k = us.size();
  const double l = k >= 4 ? us[1] : us[0], r = k >= 4 ? us[k - 2] : us[k - 1];
  const double b = k >= 4 ? vs[1] : vs[0], t = k >= 4 ? vs[k - 2] : vs[k - 1];
  W = r - l - 2 * gap;
  H = t - b - 2 * gap;
  if (W < 5 || H < 5) return false;
  pl.o = c.Translated(gp_Vec(x) * (l + gap) + gp_Vec(y) * (b + gap) + gp_Vec(n) * (depth - inset));
  pl.n = n;
  pl.x = x;
  return true;
}

// ---- the drawn section as a line one can walk along (unrolled length s)
namespace {
struct SecLine {
  QVector<QPointF> p;
  bool closed = false;
  QVector<double> at;  // unrolled length at each point, plus the end (closed: back at the first point)
  double L = 0;
  int segs() const { return closed ? p.size() : p.size() - 1; }
  QPointF pt(int i) const { return p[i % p.size()]; }
  QPointF pointAt(double s, QPointF* dir = nullptr) const {
    s = std::clamp(s, 0.0, L);
    int i = 0;
    while (i + 1 < segs() && at[i + 1] < s) ++i;
    const QPointF a = pt(i), b = pt(i + 1);
    const double l = at[i + 1] - at[i];
    const QPointF d = l > 1e-9 ? (b - a) / l : QPointF(1, 0);
    if (dir) *dir = d;
    return a + d * (s - at[i]);
  }
  // from s0 to s1 with the folds between
  QVector<QPointF> sub(double s0, double s1) const {
    QVector<QPointF> out{pointAt(s0)};
    for (int i = 1; i < segs(); ++i)
      if (at[i] > s0 + 1e-6 && at[i] < s1 - 1e-6) out.push_back(pt(i));
    out.push_back(pointAt(s1));
    return out;
  }
};
SecLine secLine(const Feature& f) {
  SecLine l;
  l.p = panelSection(f);
  l.closed = f.p("closed") > 0.5 && l.p.size() >= 3;
  l.at = {0};
  for (int i = 0; i < l.segs(); ++i) l.at.push_back(l.at.last() + QLineF(l.pt(i), l.pt(i + 1)).length());
  l.L = l.at.last();
  return l;
}
QPointF leftOf(const QPointF& d) { return QPointF(-d.y(), d.x()); }
// equal panels no wider than w with joints j between (closed: a joint after every panel)
QVector<QPair<double, double>> divideRun(double L, double w, double j, bool closed) {
  QVector<QPair<double, double>> out;
  if (L <= 1e-6) return out;
  if (w <= 1e-6) {
    if (!closed) out.push_back({0, L});
    return out;
  }
  const int n = closed ? std::max(1, int(std::ceil(L / (w + j) - 1e-9))) : std::max(1, int(std::ceil((L + j) / (w + j) - 1e-9)));
  const double pw = closed ? L / n - j : (L - (n - 1) * j) / n;
  if (pw <= 1) return {{0, L}};
  for (int i = 0; i < n; ++i) out.push_back({i * (pw + j), i * (pw + j) + pw});
  return out;
}
}  // namespace

bool sectionInPieces(const Feature& f) {
  return f.S.contains("sec") && (f.p("pw") > 0 || f.p("ph") > 0 || f.p("fe") > 0);
}

QVector<SecPiece> sectionPieces(const Feature& f) {
  QVector<SecPiece> out;
  const SecLine l = secLine(f);
  if (l.p.size() < 2) return out;
  const double jw = std::max(0.0, f.p("jw", 10)), len = std::max(1.0, f.p("len", 3000));
  const auto cols = divideRun(l.L, std::max(0.0, f.p("pw")), jw, l.closed);
  const auto rows = divideRun(len, std::max(0.0, f.p("ph")), jw, false);
  for (int r = 0; r < rows.size(); ++r)
    for (int c = 0; c < cols.size(); ++c) out.push_back({cols[c].first, cols[c].second, rows[r].first, rows[r].second, c, r});
  return out;
}

void frameTube(const QString& spec, double& W, double& D, double& th) {
  const QVector<double> v = nums(spec);
  W = 38, D = 38, th = 1.6;
  if (v.size() >= 3) W = v[0], D = v[1], th = v[2];
  else if (v.size() == 2) W = D = v[0], th = v[1];
  else if (v.size() == 1) W = D = v[0];
  W = std::max(5.0, W), D = std::max(5.0, D), th = std::clamp(th, 0.3, std::min(W, D) / 2 - 0.1);
}

// a rectangular tube from a to b, W across along wd, D across the other way
static TopoDS_Shape tubeBar(const gp_Pnt& a, const gp_Pnt& b, const gp_Dir& wd, double W, double D, double th) {
  const gp_Vec ax(a, b);
  if (ax.Magnitude() < 1) return TopoDS_Shape();
  const gp_Dir z(ax);
  gp_Vec xv = gp_Vec(wd) - gp_Vec(z) * gp_Vec(wd).Dot(gp_Vec(z));
  if (xv.Magnitude() < 1e-6) xv = gp_Vec(perp(z));
  const gp_Dir x(xv), y = z.Crossed(x);
  auto rect = [&](double w, double d) {
    BRepBuilderAPI_MakePolygon mp;
    for (const QPointF& q : QVector<QPointF>{{-w / 2, -d / 2}, {w / 2, -d / 2}, {w / 2, d / 2}, {-w / 2, d / 2}})
      mp.Add(a.Translated(gp_Vec(x) * q.x() + gp_Vec(y) * q.y()));
    mp.Close();
    return mp.Wire();
  };
  BRepBuilderAPI_MakeFace mf(rect(W, D), Standard_True);
  if (!mf.IsDone()) return TopoDS_Shape();
  if (W - 2 * th > 0.5 && D - 2 * th > 0.5) mf.Add(TopoDS::Wire(rect(W - 2 * th, D - 2 * th).Reversed()));
  if (!mf.IsDone()) return TopoDS_Shape();
  return BRepPrimAPI_MakePrism(mf.Face(), ax).Shape();
}

QVector<FrameBar> acpFrameBars(const Feature& f, QString* specOut) {
  QVector<FrameBar> out;
  if (!f.S.contains("sec") || f.p("frame") < 0.5) return out;
  const SecLine l = secLine(f);
  if (l.p.size() < 2 || l.L < 10) return out;
  const QString spec = f.s("fsec", "BOX 38x38x1.6");
  if (specOut) *specOut = spec;
  double W, D, th;
  frameTube(spec, W, D, th);
  const double t = std::max(0.1, f.p("t", f.s("kind") == "sheet" ? 1.5 : 4)), fe = std::max(0.0, f.p("fe"));
  const double side = f.p("tside", 1) >= 0 ? 1 : -1, len = std::max(1.0, f.p("len", 3000));
  const double depth = std::max(t, fe) + D / 2;  // the tubes sit behind the flanges
  const gp_Vec E = gp_Vec(f.pl.n) * (f.p("dir", 1) >= 0 ? 1 : -1);
  const double sp = std::max(0.0, f.p("fsp"));
  const QVector<SecPiece> ps = sectionPieces(f);
  // where the uprights go: panel edges (behind the end flanges), joints, folds, then no farther apart than sp
  struct Up {
    double s;
    bool fold;
    int idx;
  };
  QVector<Up> ups;
  auto addUp = [&](double s, bool fold, int idx) {
    for (Up& u : ups)
      if (std::abs(u.s - s) < W) {
        if (fold) u = {s, true, idx};
        return;
      }
    ups.push_back({s, fold, idx});
  };
  for (int i = 1; i < l.segs(); ++i) addUp(l.at[i], true, i);
  if (l.closed) addUp(0, true, 0);
  QVector<double> cuts;
  for (const SecPiece& p : ps)
    if (p.row == 0) cuts << p.s1;
  if (!l.closed) {
    addUp(W / 2, false, -1);
    addUp(l.L - W / 2, false, -1);
  }
  const double jw = std::max(0.0, f.p("jw", 10));
  for (double c : cuts)
    if (l.closed || c < l.L - 1) addUp(std::min(l.L, c + jw / 2), false, -1);
  std::sort(ups.begin(), ups.end(), [](const Up& a, const Up& b) { return a.s < b.s; });
  if (sp > W) {
    QVector<Up> more;
    const int n = ups.size();
    for (int i = 0; i < (l.closed ? n : n - 1); ++i) {
      const double a = ups[i].s, b = i + 1 < n ? ups[i + 1].s : ups[0].s + l.L;
      const int k = int(std::ceil((b - a) / sp - 1e-9));
      for (int j = 1; j < k; ++j) more.push_back({std::fmod(a + (b - a) * j / k, l.L), false, -1});
    }
    for (const Up& u : more) addUp(u.s, false, -1);
    std::sort(ups.begin(), ups.end(), [](const Up& a, const Up& b) { return a.s < b.s; });
  }
  const QVector<QPointF> back = offsetLine(l.p, depth * side, l.closed);
  auto backAt = [&](const Up& u, QPointF& dir) {
    if (u.fold && u.idx >= 0 && u.idx < back.size()) {
      QPointF d0, d1;
      l.pointAt(std::max(0.0, l.at[u.idx] - 1), &d0);
      l.pointAt(std::min(l.L, l.at[u.idx] + 1), &d1);
      if (u.idx == 0 && l.closed) l.pointAt(l.L - 1, &d0);
      const QPointF m = d0 + d1;
      const double ml = std::hypot(m.x(), m.y());
      dir = ml > 1e-9 ? m / ml : d1;
      return back[u.idx];
    }
    const QPointF q = l.pointAt(u.s, &dir);
    return q + leftOf(dir) * (depth * side);
  };
  auto P3 = [&](const QPointF& q, double z) { return f.pl.at(q.x(), q.y()).Translated(E * z); };
  auto V3 = [&](const QPointF& d) {
    const gp_Vec v = gp_Vec(f.pl.x) * d.x() + gp_Vec(f.pl.y()) * d.y();
    return v.Magnitude() > 1e-9 ? gp_Dir(v) : gp_Dir(f.pl.x);
  };
  QVector<QPointF> at2;
  QVector<QPointF> dirs;
  for (const Up& u : ups) {
    QPointF d;
    const QPointF q = backAt(u, d);
    at2 << q;
    dirs << d;
    out.push_back({P3(q, 0), P3(q, len), V3(d), true, len});
  }
  // rails: along the bottom and top edges, every horizontal joint, no farther apart than sp, between the uprights
  QVector<double> zs{W / 2, len - W / 2};
  QVector<double> rowEnds;
  for (const SecPiece& p : ps)
    if (p.col == 0 && p.z1 < len - 1) rowEnds << p.z1;
  for (double z : rowEnds) zs << z + jw / 2;
  std::sort(zs.begin(), zs.end());
  if (sp > W) {
    QVector<double> more;
    for (int i = 0; i + 1 < zs.size(); ++i) {
      const int k = int(std::ceil((zs[i + 1] - zs[i]) / sp - 1e-9));
      for (int j = 1; j < k; ++j) more << zs[i] + (zs[i + 1] - zs[i]) * j / k;
    }
    zs << more;
    std::sort(zs.begin(), zs.end());
  }
  const int n = at2.size();
  for (double z : zs)
    for (int i = 0; i < (l.closed ? n : n - 1); ++i) {
      const QPointF a = at2[i], b = at2[(i + 1) % n];
      QPointF d = b - a;
      const double dl = std::hypot(d.x(), d.y());
      if (dl < W + 5) continue;
      d /= dl;
      const QPointF a2 = a + d * (W / 2), b2 = b - d * (W / 2);
      out.push_back({P3(a2, z), P3(b2, z), gp_Dir(E), false, dl - W});
    }
  return out;
}

static Parts sectionPanel(const Feature& f) {
  Parts out;
  const QVector<QPointF> pts = panelSection(f);
  const bool closed = f.p("closed") > 0.5 && pts.size() >= 3;
  if (pts.size() < 2) {
    out.err = "หน้าตัดต้องมีอย่างน้อย 2 จุด";
    return out;
  }
  const double t = std::max(0.1, f.p("t", f.s("kind") == "sheet" ? 1.5 : 4));
  const double side = f.p("tside", 1) >= 0 ? 1 : -1;
  const double len = std::max(1.0, f.p("len", 3000));
  const gp_Vec E = gp_Vec(f.pl.n) * (f.p("dir", 1) >= 0 ? 1 : -1);
  const gp_Vec push = E * len;
  const QVector<SecPiece> pieces = sectionInPieces(f) ? sectionPieces(f) : QVector<SecPiece>();
  if (!pieces.isEmpty()) {
    // panel by panel: the face, its thickness, and a flange on each edge folded to the back
    const SecLine l = secLine(f);
    const double fe = std::max(0.0, f.p("fe"));
    QVector<TopoDS_Shape> all;
    auto prism = [&](const QVector<QPointF>& poly, double z, double h) {
      Plane3 pl = f.pl;
      pl.o = f.pl.o.Translated(E * z);
      TopoDS_Face face = polyFace(pl, poly);
      return !face.IsNull() && h > 1e-6 ? BRepPrimAPI_MakePrism(face, E * h).Shape() : TopoDS_Shape();
    };
    auto band = [&](const QVector<QPointF>& line, double d0, double d1) {
      QVector<QPointF> a = d0 == 0 ? line : offsetLine(line, d0, false), poly = a;
      const QVector<QPointF> b = offsetLine(line, d1, false);
      for (int i = b.size() - 1; i >= 0; --i) poly.push_back(b[i]);
      return poly;
    };
    for (const SecPiece& pc : pieces) {
      const QVector<QPointF> sub = l.sub(pc.s0, pc.s1);
      if (sub.size() < 2) continue;
      if (fe <= t + 1e-6 || pc.s1 - pc.s0 <= 2 * t + 1 || pc.z1 - pc.z0 <= 2 * t + 1) {
        all.push_back(prism(band(sub, 0, t * side), pc.z0, pc.z1 - pc.z0));
        continue;
      }
      // one solid per panel: a tray as deep as the flange, its inside taken out; at the two ends of an open line no
      // flange unless asked (the line drawn does not turn there)
      const bool endFl = f.p("fend") > 0.5 || l.closed;
      const bool atStart = !endFl && pc.s0 < 1e-6, atEnd = !endFl && pc.s1 > l.L - 1e-6;
      const TopoDS_Shape tray = prism(band(sub, 0, fe * side), pc.z0, pc.z1 - pc.z0);
      QVector<QPointF> inl = l.sub(pc.s0 + (atStart ? 0 : t), pc.s1 - (atEnd ? 0 : t));
      auto stretchEnd = [](QVector<QPointF>& q, bool first) {
        if (q.size() < 2) return;
        const QPointF a = first ? q[0] : q.last(), b = first ? q[1] : q[q.size() - 2];
        const double d = QLineF(a, b).length();
        if (d > 1e-9) (first ? q[0] : q.last()) = a + (a - b) / d * 2;
      };
      if (atStart) stretchEnd(inl, true);
      if (atEnd) stretchEnd(inl, false);
      const TopoDS_Shape in = prism(band(inl, t * side, (fe + 1) * side), pc.z0 + t, pc.z1 - pc.z0 - 2 * t);
      if (tray.IsNull()) continue;
      TopoDS_Shape one = tray;
      if (!in.IsNull()) {
        BRepAlgoAPI_Cut op(tray, in);
        if (!op.HasErrors()) one = op.Shape();
      }
      all.push_back(one);
    }
    out.a = compound(all);
  } else if (!closed) {
    const QVector<QPointF> off = offsetLine(pts, t * side, closed);
    QVector<QPointF> poly = pts;
    for (int i = off.size() - 1; i >= 0; --i) poly.push_back(off[i]);
    TopoDS_Face face = polyFace(f.pl, poly);
    if (!face.IsNull()) out.a = BRepPrimAPI_MakePrism(face, push).Shape();
  } else {
    const QVector<QPointF> off = offsetLine(pts, t * side, closed);
    const bool offOut = std::abs(polyArea(off)) > std::abs(polyArea(pts));
    TopoDS_Face fo = polyFace(f.pl, offOut ? off : pts), fi = polyFace(f.pl, offOut ? pts : off);
    if (!fo.IsNull() && !fi.IsNull()) {
      TopoDS_Shape so = BRepPrimAPI_MakePrism(fo, push).Shape(), si = BRepPrimAPI_MakePrism(fi, push).Shape();
      BRepAlgoAPI_Cut op(so, si);
      out.a = op.HasErrors() ? so : op.Shape();
    }
  }
  if (out.a.IsNull()) out.err = "สร้างแผ่นจากหน้าตัดไม่สำเร็จ (เส้นตัดกันเอง?)";
  // the steel frame behind the joints
  QString spec;
  const QVector<FrameBar> bars = acpFrameBars(f, &spec);
  if (!bars.isEmpty()) {
    double W, D, th;
    frameTube(spec, W, D, th);
    QVector<TopoDS_Shape> ts;
    for (const FrameBar& b : bars) {
      // an upright: W along the panel, D into the depth · a rail: W along the length, D into the depth
      const TopoDS_Shape s = tubeBar(b.a, b.b, b.wd, W, D, th);
      if (!s.IsNull()) ts.push_back(s);
    }
    out.b = compound(ts);
  }
  if (out.b.IsNull()) {  // no frame: an empty part, so a frame turned off goes away
    BRep_Builder bb;
    TopoDS_Compound c;
    bb.MakeCompound(c);
    out.b = c;
  }
  return out;
}

static Parts panel(const Feature& f) {
  if (f.S.contains("sec")) return sectionPanel(f);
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
TopoDS_Shape cutterWithGap(const TopoDS_Shape& tool, double gap) {
  if (gap <= 0.01 || tool.IsNull()) return tool;
  try {
    QVector<TopoDS_Shape> grown;
    for (TopExp_Explorer sx(tool, TopAbs_SOLID); sx.More(); sx.Next()) {
      BRepOffsetAPI_MakeOffsetShape off;
      off.PerformByJoin(sx.Current(), gap, 1e-4, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection);
      if (!off.IsDone()) return tool;
      grown.push_back(off.Shape());
    }
    if (!grown.isEmpty()) return compound(grown);
  } catch (const Standard_Failure&) {
  }
  return tool;
}

QVector<QVector<gp_Pnt>> planeLoops(const TopoDS_Shape& s, const gp_Pln& pln) {
  QVector<QVector<gp_Pnt>> out;
  if (s.IsNull()) return out;
  try {
    BRepAlgoAPI_Section sec(s, pln, Standard_False);
    sec.Approximation(Standard_True);
    sec.Build();
    if (!sec.IsDone()) return out;
    Handle(TopTools_HSequenceOfShape) edges = new TopTools_HSequenceOfShape, wires;
    for (TopExp_Explorer ex(sec.Shape(), TopAbs_EDGE); ex.More(); ex.Next()) edges->Append(ex.Current());
    if (edges->IsEmpty()) return out;
    ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, 1e-3, Standard_False, wires);
    for (int i = 1; i <= wires->Length(); ++i) {
      QVector<gp_Pnt> loop;
      for (BRepTools_WireExplorer we(TopoDS::Wire(wires->Value(i))); we.More(); we.Next()) {
        BRepAdaptor_Curve c(we.Current());
        QVector<gp_Pnt> q;
        if (c.GetType() == GeomAbs_Line) {
          q = {c.Value(c.FirstParameter()), c.Value(c.LastParameter())};
        } else {
          GCPnts_TangentialDeflection d(c, 0.15, 0.3);
          for (int k = 1; k <= d.NbPoints(); ++k) q.push_back(d.Value(k));
        }
        if (we.Current().Orientation() == TopAbs_REVERSED) std::reverse(q.begin(), q.end());
        for (int k = 0; k + 1 < q.size(); ++k) loop.push_back(q[k]);
      }
      if (loop.size() >= 3) out.push_back(loop);
    }
  } catch (const Standard_Failure&) {
  }
  return out;
}

// the parts cut out of a panel later ("cut around" a column): their outline on the plane, in the panel as built
static QVector<QVector<gp_Pnt>> boolHoles(const Feature& pf, const Model& m, const gp_Pln& pln) {
  QVector<QVector<gp_Pnt>> out;
  gp_Trsf T;
  bool after = false;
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
    if (g.type != FT::Boolean || g.s("op") != "subtract" || !m.shape.contains(g.src)) continue;
    const TopoDS_Shape tool = placedBy(cutterWithGap(m.shape[g.src], g.p("gap")), T.Inverted());
    out += planeLoops(tool, pln);
  }
  return out;
}

static void addCuts(Flat& out, const Feature& pf, const Model& m) {
  // cut around a column: where it passes the face
  for (const QVector<gp_Pnt>& loop : boolHoles(pf, m, gp_Pln(pf.pl.o, pf.pl.n))) {
    QVector<QPointF> q;
    for (const gp_Pnt& p : loop) q.push_back(pf.pl.uv(p));
    if (q.size() >= 3) out.holes.push_back(q);
  }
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

// every panel of a section panel, unrolled: the face (folds as bend lines) with its four flanges, and the holes cut later
QVector<Flat> flatPieces(const Feature& f, const Model* m) {
  QVector<Flat> out;
  if (!sectionInPieces(f)) {
    Flat one = flatPattern(f, m);
    if (one.outline.size() >= 3) out.push_back(one);
    return out;
  }
  const SecLine l = secLine(f);
  const QVector<SecPiece> ps = sectionPieces(f);
  const bool sheet = f.s("kind") == "sheet";
  const double t = std::max(0.1, f.p("t", sheet ? 1.5 : 4)), r = std::max(0.0, f.p("r", sheet ? t : 0.5));
  const double K = std::clamp(f.p("k", sheet ? 0.33 : 0.5), 0.0, 1.0), fe = std::max(0.0, f.p("fe"));
  const gp_Vec E = gp_Vec(f.pl.n) * (f.p("dir", 1) >= 0 ? 1 : -1);
  auto deduct = [&](double deg) {
    if (!sheet) return 0.0;
    const double th = std::abs(deg) * M_PI / 180;
    if (f.p("bd", -1) >= 0) return f.p("bd", -1) * (th / (M_PI / 2));
    return 2 * (r + t) * std::tan(th / 2) - th * (r + K * t);
  };
  QVector<double> lens, turns;
  sectionRuns(l.p, l.closed, lens, turns);
  // a point of the panel as built -> (s along the section, z along the length)
  auto unroll = [&](const gp_Pnt& P) {
    const QPointF uv = f.pl.uv(P);
    double best = 1e300, s = 0;
    for (int i = 0; i < l.segs(); ++i) {
      const QPointF a = l.pt(i), b = l.pt(i + 1), d = b - a;
      const double dl = std::hypot(d.x(), d.y());
      if (dl < 1e-9) continue;
      const double u = std::clamp(((uv.x() - a.x()) * d.x() + (uv.y() - a.y()) * d.y()) / dl, 0.0, dl);
      const QPointF q = a + d / dl * u;
      const double dist = std::hypot(uv.x() - q.x(), uv.y() - q.y());
      if (dist < best) best = dist, s = l.at[i] + u;
    }
    return QPointF(s, gp_Vec(f.pl.o, P).Dot(E));
  };
  // holes in unrolled coordinates: openings cut later (through) and parts cut around
  QVector<QVector<QPointF>> holes;
  QVector<QPair<QPointF, double>> circles;
  int skipped = 0;
  if (m && f.body) {
    gp_Trsf T;
    bool after = false;
    for (const Feature& g : m->feats) {
      if (g.id == f.id) {
        after = true;
        continue;
      }
      if (!after || g.off || g.body != f.body) continue;
      if (g.type == FT::Move) {
        T = g.trsf * T;
        continue;
      }
      if (g.type != FT::Cut) continue;
      if (g.s("kind") == "line" || (g.p("depth") > 0 && g.p("depth") < t - 1e-6)) {
        ++skipped;
        continue;
      }
      const gp_Trsf inv = T.Inverted();
      for (const SkShape& sh : g.shapes) {
        if (sh.t == "circle") {
          circles.push_back({unroll(g.pl.at(sh.v[0], sh.v[1]).Transformed(inv)), std::abs(sh.v[2])});
          continue;
        }
        QVector<QPointF> q;
        for (const QPointF& k : skPoints(sh)) q.push_back(unroll(g.pl.at(k.x(), k.y()).Transformed(inv)));
        if (q.size() >= 3) holes.push_back(q);
      }
    }
    // cut around: on the plane of each straight run of the face, kept where it lies on that run
    for (int i = 0; i < l.segs(); ++i) {
      const QPointF a = l.pt(i), b = l.pt(i + 1);
      QPointF d = b - a;
      const double dl = std::hypot(d.x(), d.y());
      if (dl < 1) continue;
      d /= dl;
      const QPointF nl = leftOf(d);
      const gp_Vec n3 = gp_Vec(f.pl.x) * nl.x() + gp_Vec(f.pl.y()) * nl.y();
      for (const QVector<gp_Pnt>& loop : boolHoles(f, *m, gp_Pln(f.pl.at(a.x(), a.y()), gp_Dir(n3)))) {
        QVector<QPointF> q;
        double mid = 0;
        for (const gp_Pnt& P : loop) {
          q.push_back(unroll(P));
          mid += q.last().x() / loop.size();
        }
        if (mid >= l.at[i] - 1 && mid <= l.at[i + 1] + 1) holes.push_back(q);
      }
    }
  }
  const double BD = fe > t ? deduct(90) : 0, fb = fe > t ? std::max(0.0, fe - BD / 2) : 0;
  for (const SecPiece& pc : ps) {
    Flat fl;
    fl.skipped = skipped;
    // no flange at the two ends of an open line (unless asked): the face runs to the end there
    const bool endFl = f.p("fend") > 0.5 || l.closed;
    const bool noL = !endFl && pc.s0 < 1e-6, noR = !endFl && pc.s1 > l.L - 1e-6;
    const double offL = noL ? 0 : BD / 2;
    // folds inside this panel, with what each takes off the flat width
    QVector<double> foldAt;
    double cut = 0;
    for (int i = 1; i < l.segs() + (l.closed ? 1 : 0); ++i) {
      const double sAt = i < l.at.size() ? l.at[i] : l.L;
      if (sAt <= pc.s0 + 1e-6 || sAt >= pc.s1 - 1e-6) continue;
      const double dd = (i - 1) < turns.size() ? deduct(turns[i - 1]) : 0;
      foldAt << (sAt - pc.s0) - offL - cut - dd / 2;
      cut += dd;
    }
    const double w = pc.s1 - pc.s0 - cut - BD + (noL ? BD / 2 : 0) + (noR ? BD / 2 : 0), h = pc.z1 - pc.z0 - BD;
    // the face from (0,0) to (w,h), flanges fb wide round it, corners left open
    if (fb > 0) {
      const double fl0 = noL ? 0 : fb, fr = noR ? 0 : fb;
      fl.outline = {{0, -fb}, {w, -fb}, {w, 0}, {w + fr, 0}, {w + fr, h}, {w, h}, {w, h + fb}, {0, h + fb}, {0, h}, {-fl0, h}, {-fl0, 0}, {0, 0}};
      fl.bends << QLineF(0, 0, w, 0) << QLineF(0, h, w, h);
      if (!noR) fl.bends << QLineF(w, 0, w, h);
      if (!noL) fl.bends << QLineF(0, 0, 0, h);
      fl.box = QRectF(-fl0, -fb, w + fl0 + fr, h + 2 * fb);
    } else {
      fl.outline = {{0, 0}, {w, 0}, {w, h}, {0, h}};
      fl.box = QRectF(0, 0, w, h);
    }
    for (double x : foldAt) fl.bends << QLineF(x, 0, x, h);
    fl.bendDeduction = deduct(90);
    // holes of this panel, moved to its corner (s0, z0) and clipped to it
    const QRectF area(pc.s0 - fb, pc.z0 - fb, pc.s1 - pc.s0 + 2 * fb, pc.z1 - pc.z0 + 2 * fb);
    for (const QVector<QPointF>& hq : holes) {
      QPolygonF poly;
      for (const QPointF& q : hq) poly << q;
      if (!poly.boundingRect().intersects(area)) continue;
      const QPolygonF clipped = poly.intersected(QPolygonF(area));
      if (clipped.size() < 3) continue;
      QVector<QPointF> loc;
      for (const QPointF& q : clipped) loc.push_back(QPointF(q.x() - pc.s0 - offL, q.y() - pc.z0 - BD / 2));
      if (loc.size() > 3 && QLineF(loc.first(), loc.last()).length() < 1e-6) loc.pop_back();
      fl.holes.push_back(loc);
    }
    for (const auto& c : circles)
      if (area.contains(c.first)) fl.circles.push_back({QPointF(c.first.x() - pc.s0 - offL, c.first.y() - pc.z0 - BD / 2), c.second});
    out.push_back(fl);
  }
  return out;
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


// ---------------------------------------------------------------- ball: whole, or two flat halves with pin holes
QStringList filaments() { return {"PLA", "PETG", "ABS", "ASA", "TPU (ยาง)", "Nylon"}; }
double filamentDensity(int i) {
  static const double d[] = {1.24, 1.27, 1.04, 1.07, 1.21, 1.14};
  return d[std::clamp(i, 0, 5)];
}
QStringList nozzles() { return {"0.2 มม.", "0.4 มม. (มาตรฐาน)", "0.6 มม."}; }

double BallWeight::infillFor(double g) const {
  if (inner <= 1e-9 || rho <= 0) return -1;
  const double p = (g / rho - shell) / inner * 100;
  return p < 0 || p > 100 ? -1 : p;
}

BallWeight ballWeight(const Feature& f) {
  BallWeight w;
  const double r = std::max(1.0, f.p("d", 30)) / 2 / 10;  // cm
  const double line = (0.02 + 0.2 * (1 + std::clamp(int(std::lround(f.p("noz", 1))), 0, 2))) / 10;  // a wall line, cm
  const double tw = std::min(r, std::clamp(f.p("walls", 3), 1.0, 20.0) * line);
  w.rho = filamentDensity(int(std::lround(f.p("fil", 0))));
  const double v = 4.0 / 3 * M_PI * r * r * r;
  w.inner = 4.0 / 3 * M_PI * std::pow(r - tw, 3);
  w.shell = v - w.inner;
  w.solid = v * w.rho;
  w.grams = w.rho * (w.shell + std::clamp(f.p("infill", 80), 0.0, 100.0) / 100 * w.inner);
  return w;
}

static Parts ballPart(const Feature& f) {
  Parts out;
  const Plane3& pl = f.pl;
  const gp_Dir Z = pl.n, X = pl.x;
  const double d = std::max(2.0, f.p("d", 30)), r = d / 2;
  if (f.p("halves") < 0.5) {
    out.a = BRepPrimAPI_MakeSphere(gp_Ax2(pl.o.Translated(gp_Vec(Z) * r), Z, X), r).Shape();
    return out;
  }
  // two domes, flat side down (no supports), side by side; holes for short bits of filament that line them up
  const int pins = std::clamp(int(std::lround(f.p("pins", 2))), 0, 4);
  const double pin = std::clamp(f.p("pin", 1.9), 0.5, r * 0.5), depth = std::clamp(f.p("pdepth", 4), 1.0, r * 0.7);
  QVector<QPointF> at;
  const double o = r * 0.45;
  if (pins == 1) at = {{0, 0}};
  else if (pins == 2) at = {{-o, 0}, {o, 0}};
  else if (pins >= 3) at = {{-o, 0}, {o, 0}, {0, -o}, {0, o}};  // symmetric, so the halves meet whichever way round
  QVector<TopoDS_Shape> halves;
  for (double cx : {-(r + 3), r + 3}) {
    TopoDS_Shape s = BRepPrimAPI_MakeSphere(gp_Ax2(pl.at(cx, 0), Z, X), r).Shape();
    s = halfCut(s, pl.at(cx, 0), Z.Reversed(), d * 2);
    for (const QPointF& p : at) {
      TopoDS_Shape hole = BRepPrimAPI_MakeCylinder(gp_Ax2(pl.at(cx + p.x(), p.y()).Translated(gp_Vec(Z) * -1), Z, X), pin / 2, depth + 1).Shape();
      BRepAlgoAPI_Cut c(s, hole);
      if (!c.HasErrors()) s = c.Shape();
    }
    halves.push_back(s);
  }
  out.a = compound(halves);
  return out;
}

// ---------------------------------------------------------------- grille: frame + mesh of holes, lying flat
QStringList grillePatterns() { return {"รังผึ้ง (หกเหลี่ยม)", "ข้าวหลามตัด (ตาข่ายซิ่ง)", "รูกลม", "ร่องยาว"}; }

static Parts grillePart(const Feature& f) {
  Parts out;
  const Plane3& pl = f.pl;
  const gp_Dir Z = pl.n;
  const double w = std::max(20.0, f.p("w", 200)), h = std::max(20.0, f.p("h", 80));
  const double t = std::max(1.0, f.p("t", 5)), mt = std::clamp(f.p("mt", 3), 0.6, t);
  const double fw = std::clamp(f.p("fw", 8), 1.0, std::min(w, h) / 2 - 3);
  const double rc = std::clamp(f.p("rc", 6), 0.0, std::min(w, h) / 2 - 0.5);
  const int pat = std::clamp(int(std::lround(f.p("pat", 0))), 0, 3);
  const double c = std::max(2.0, f.p("c", 10)), rib = std::clamp(f.p("rib", 1.6), 0.4, c * 0.8);
  auto face = [&](const SkShape& s) { return BRepBuilderAPI_MakeFace(Model::skWire(pl, s)).Face(); };
  const TopoDS_Face outer = face(rectS(-w / 2, -h / 2, w, h, rc));
  const double iw = w - 2 * fw, ih = h - 2 * fw;
  const TopoDS_Face inner = face(rectS(-iw / 2, -ih / 2, iw, ih, std::max(0.0, rc - fw)));
  // every hole's wire runs anticlockwise about the plane's normal
  auto polyW = [&](const QVector<QPointF>& p) {
    BRepBuilderAPI_MakePolygon mp;
    for (const QPointF& q : p) mp.Add(pl.at(q.x(), q.y()));
    mp.Close();
    return mp.Wire();
  };
  auto circleW = [&](double x, double y, double r) {
    return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(pl.at(x, y), Z, pl.x), r)).Edge()).Wire();
  };
  auto slotW = [&](double x, double y, double L, double s) {
    const double a = L / 2 - s / 2, r = s / 2;
    BRepBuilderAPI_MakeWire mw;
    mw.Add(BRepBuilderAPI_MakeEdge(pl.at(x - a, y - r), pl.at(x + a, y - r)).Edge());
    mw.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(pl.at(x + a, y - r), pl.at(x + L / 2, y), pl.at(x + a, y + r)).Value()).Edge());
    mw.Add(BRepBuilderAPI_MakeEdge(pl.at(x + a, y + r), pl.at(x - a, y + r)).Edge());
    mw.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(pl.at(x - a, y + r), pl.at(x - L / 2, y), pl.at(x - a, y - r)).Value()).Edge());
    return mw.Wire();
  };
  // the holes: a lattice that covers the inside of the frame, each cell shrunk by half a rib. Holes wholly inside
  // go straight into the mesh face (fast); only those crossing the frame's edge are cut away
  TopTools_ListOfShape holes;
  QVector<TopoDS_Wire> clear;
  int n = 0;
  const int most = 6000;
  const double rci = std::max(0.0, rc - fw);
  auto inside = [&](double x, double y, double rx, double ry) { return std::abs(x) - rx < iw / 2 && std::abs(y) - ry < ih / 2; };
  auto add = [&](const TopoDS_Wire& wr, double x, double y, double rx, double ry) {
    const double ax = std::abs(x) + rx, ay = std::abs(y) + ry, m = 0.05;
    const bool in = ax < iw / 2 - m && ay < ih / 2 - m && !(ax > iw / 2 - rci - m && ay > ih / 2 - rci - m);
    if (in) clear.push_back(wr);
    else holes.Append(BRepBuilderAPI_MakeFace(wr).Face());
    ++n;
  };
  if (pat == 0 || pat == 2) {
    const double py = c * std::sqrt(3.0) / 2, R = (c - rib) / std::sqrt(3.0);
    for (int j = -int(ih / 2 / py) - 1; j <= int(ih / 2 / py) + 1 && n < most; ++j)
      for (int i = -int(iw / 2 / c) - 2; i <= int(iw / 2 / c) + 2 && n < most; ++i) {
        const double x = i * c + ((j & 1) ? c / 2 : 0), y = j * py;
        if (!inside(x, y, c, c)) continue;
        if (pat == 2) {
          add(circleW(x, y, (c - rib) / 2), x, y, (c - rib) / 2, (c - rib) / 2);
        } else {
          QVector<QPointF> p;
          for (int k = 0; k < 6; ++k) p.push_back({x + R * std::cos(M_PI / 2 + k * M_PI / 3), y + R * std::sin(M_PI / 2 + k * M_PI / 3)});
          add(polyW(p), x, y, (c - rib) / 2, R);
        }
      }
  } else if (pat == 1) {
    const double cw = c, ch = std::max(2.0, f.p("dh", 6));
    const double P = cw / 2, Q = ch / 2, edge = P * Q / std::hypot(P, Q), k = 1 - rib / 2 / edge;
    if (k > 0.1)
      for (int j = -int(ih / ch) - 2; j <= int(ih / ch) + 2 && n < most; ++j)
        for (int i = -int(iw / cw) - 2; i <= int(iw / cw) + 2 && n < most; ++i) {
          const double x = i * cw / 2, y = j * ch / 2;
          if (((i + j) & 1) || !inside(x, y, cw, ch)) continue;
          add(polyW({{x - P * k, y}, {x, y - Q * k}, {x + P * k, y}, {x, y + Q * k}}), x, y, P * k, Q * k);
        }
  } else {
    const double L = std::max(c, f.p("sl", 30)), s = c - rib;
    for (int j = -int(ih / 2 / c) - 1; j <= int(ih / 2 / c) + 1 && n < most; ++j)
      for (int i = -int(iw / 2 / (L + rib)) - 2; i <= int(iw / 2 / (L + rib)) + 2 && n < most; ++i) {
        const double x = i * (L + rib) + ((j & 1) ? (L + rib) / 2 : 0), y = j * c;
        if (!inside(x, y, L, c)) continue;
        add(slotW(x, y, L, s), x, y, L / 2, s / 2);
      }
  }
  if (n >= most) {
    out.err = "ช่องตะแกรงเล็กเกินไปสำหรับขนาดนี้ · เพิ่มขนาดช่อง";
    return out;
  }
  auto cutFaces = [](const TopoDS_Shape& a, const TopTools_ListOfShape& tools) {
    if (tools.IsEmpty()) return a;
    BRepAlgoAPI_Cut op;
    TopTools_ListOfShape args;
    args.Append(a);
    op.SetArguments(args);
    op.SetTools(tools);
    op.SetRunParallel(Standard_True);
    op.Build();
    return op.HasErrors() ? a : op.Shape();
  };
  // a hole wire must run against the face's own outer wire
  TopoDS_Face meshFace = inner;
  if (!clear.isEmpty()) {
    BRepAdaptor_Surface su(inner);
    gp_Dir fn = su.Plane().Axis().Direction();
    if (inner.Orientation() == TopAbs_REVERSED) fn.Reverse();
    const bool flip = fn.Dot(Z) > 0;
    BRepBuilderAPI_MakeFace mf(inner);
    for (const TopoDS_Wire& wr : clear) mf.Add(flip ? TopoDS::Wire(wr.Reversed()) : wr);
    if (mf.IsDone()) meshFace = mf.Face();
  }
  const TopoDS_Shape mesh = cutFaces(meshFace, holes);
  TopTools_ListOfShape in1;
  in1.Append(inner);
  // screw holes in the frame's corners
  const double hd = f.p("hd", 0);
  if (hd > 0.5 && hd < fw - 1) {
    const double ex = w / 2 - fw / 2, ey = h / 2 - fw / 2;
    for (double sx : {-1.0, 1.0})
      for (double sy : {-1.0, 1.0}) in1.Append(face(circleS(sx * ex, sy * ey, hd / 2)));
  }
  const TopoDS_Shape frame = cutFaces(outer, in1);
  const TopoDS_Shape a = BRepPrimAPI_MakePrism(frame, gp_Vec(Z) * t).Shape();
  const TopoDS_Shape b = BRepPrimAPI_MakePrism(mesh, gp_Vec(Z) * mt).Shape();
  BRepAlgoAPI_Fuse fu(a, b);
  out.a = fu.HasErrors() ? compound({a, b}) : Model::unified(fu.Shape());
  return out;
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
  } else if (k == "angle") {
    // a steel angle bracket: leg A along x, leg B up (y), length along the plane's normal, holes or slots on each leg
    const double t = std::max(1.0, f.p("t", 8));
    const double a = std::max(t + 5, f.p("a", 100)), b = std::max(t + 5, f.p("b", 100)), h = std::max(10.0, f.p("h", 150));
    QVector<AngleHole> ha, hb;
    angleHolesPlaced(f, ha, hb);
    out.a = angleBracket(pl.o, X, Y, Z, a, b, t, h, ha, hb);
    // the bolts in its holes (a part of their own): anchors down through leg A into what it sits on, a washer and
    // nut on top · bolts through leg B and what it holds (the mullion when drilled: a nut each side), head beyond it
    const AngleBolts ab = angleBolts(f);
    if (!out.a.IsNull() && (ab.nA || ab.nB)) {
      QVector<TopoDS_Shape> v;
      auto washerNut = [&](const gp_Pnt& c, const gp_Dir& n, const gp_Dir& x, double M) {
        const double w = std::max(1.5, 0.2 * M);
        v << cylAt(c, n, M, w) << hexPrism(c.Translated(gp_Vec(n) * w), n, x, 1.6 * M, 0.8 * M);
        return w + 0.8 * M;
      };
      if (ab.nA)
        for (const AngleHole& q : ha) {
          const double M = ab.mA, emb = std::max(40.0, f.p("la", std::max(60.0, 8 * M)));
          const gp_Pnt top = pl.o.Translated(gp_Vec(X) * q.x + gp_Vec(Z) * q.z + gp_Vec(Y) * t);
          const double over = washerNut(top, Y, X, M);
          v << cylAt(top.Translated(gp_Vec(Y) * -(t + emb)), Y, M / 2, t + emb + over + 0.5 * M);
        }
      if (ab.nB)
        for (const AngleHole& q : hb) {
          const double M = ab.mB;
          const double grip = ab.through ? f.p("mw") + 2 * t : t + std::max(1.0, f.p("lg", 10));
          const gp_Pnt in = pl.o.Translated(gp_Vec(Y) * q.x + gp_Vec(Z) * q.z + gp_Vec(X) * t);  // leg B's inner face
          const gp_Dir out_{gp_Vec(X)}, back{-gp_Vec(X)};
          const double over = washerNut(in, out_, Y, M);
          const gp_Pnt far_ = in.Translated(gp_Vec(back) * grip);  // beyond what it holds
          double tail = 0;
          if (ab.through) tail = washerNut(far_, back, Y, M);
          else v << hexPrism(far_, back, Y, 1.6 * M, 0.7 * M), tail = 0.7 * M;
          v << cylAt(far_.Translated(gp_Vec(back) * (ab.through ? tail + 0.5 * M : 0)), out_, M / 2,
                     grip + over + 0.5 * M + (ab.through ? tail + 0.5 * M : 0));
        }
      out.b = compound(v);
    }
  } else if (k == "pip") {
    double d = std::max(12.0, f.p("d", 30)), gap = std::max(0.3, f.p("gap", 0.5));
    TopoDS_Shape r1 = BRepPrimAPI_MakeTorus(gp_Ax2(pl.o.Translated(gp_Vec(Z) * 5), Z, X), d / 2, 4).Shape();
    TopoDS_Shape r2 = BRepPrimAPI_MakeTorus(gp_Ax2(pl.at(d * 0.65, 0).Translated(gp_Vec(Z) * 5), Y, X), d / 2 - gap, 4).Shape();
    out.a = compound({r1, r2});
  } else if (k == "ball") {
    out = ballPart(f);
  } else if (k == "grille") {
    out = grillePart(f);
  }
  if (out.a.IsNull() && out.err.isEmpty()) out.err = "สร้างชิ้นส่วนไม่สำเร็จ";
  return out;
}

// ---------------------------------------------------------------- roofs
QStringList roofKinds() { return {"จั่ว (ลาดสองด้าน)", "เพิงหมาแหงน (ลาดด้านเดียว)"}; }

double RoofLayout::topAt(double x) const { return zb + hd + t * (kind == 0 ? std::min(x, W - x) : x); }

RoofLayout roofLayout(const Feature& f, const Model& m) {
  RoofLayout r;
  const double w = f.p("w", 8000), d = f.p("d", 12000);
  if (w < 500 || d < 500) return r;
  const int dir = int(std::lround(f.p("dir", 0)));
  const bool alongX = dir == 1 || (dir == 0 && w >= d);  // the ridge runs along the long side unless told
  r.Z = f.pl.n;
  r.v = alongX ? f.pl.x : f.pl.y();
  r.u = alongX ? f.pl.y() : f.pl.x;
  r.L = alongX ? w : d;
  r.W = alongX ? d : w;
  r.O = f.pl.o;
  r.kind = std::clamp(int(std::lround(f.p("kind"))), 0, 1);
  r.t = std::tan(std::clamp(f.p("sl", 15), 2.0, 60.0) * M_PI / 180);
  r.hd = std::max(0.0, f.p("hd", 200));
  r.oh = std::max(0.0, f.p("oh", 600));
  r.og = std::max(0.0, f.p("og", 300));
  r.chord = f.s("tc", "C 100x50x20x2.3");
  r.web = f.s("tw", "C 75x45x15x2.3");
  r.purlin = f.s("pu", "C 100x50x20x2.3");
  QVector<SkShape> l;
  QRectF b;
  if (section(r.chord, m, &f, l, b)) r.chordH = b.height();
  if (section(r.purlin, m, &f, l, b)) r.purlinH = b.height();
  r.sheetT = std::clamp(f.p("st", 0.5), 0.3, 5.0);
  r.zb = r.chordH / 2;
  const bool gable = r.kind == 0;
  const double W = r.W, hx = gable ? W / 2 : W;  // the ridge / the high end
  const double ts = std::max(500.0, f.p("ts", 3000));
  const int nt = std::max(1, int(std::ceil(r.L / ts - 1e-9)));
  for (int k = 0; k <= nt; ++k) r.trusses.push_back(k * r.L / nt);
  // one truss: chords, a post at every panel point, diagonals running down towards the middle
  const double pw = std::max(400.0, f.p("pw", 1200));
  const int np = gable ? std::max(2, 2 * int(std::ceil(W / 2 / pw - 1e-9))) : std::max(1, int(std::ceil(W / pw - 1e-9)));
  auto top = [&](double x) { return r.topAt(x); };
  r.bars.push_back({QPointF(-r.oh, top(-r.oh)), QPointF(hx, top(hx)), 0});
  if (gable) r.bars.push_back({QPointF(hx, top(hx)), QPointF(W + r.oh, top(W + r.oh)), 0});
  r.bars.push_back({QPointF(0, r.zb), QPointF(W, r.zb), 1});
  for (int i = 0; i <= np; ++i) {
    const double x = i * W / np;
    if (top(x) - r.zb > 30) r.bars.push_back({QPointF(x, r.zb), QPointF(x, top(x)), 2});
  }
  for (int i = 0; i < np; ++i) {
    const double x0 = i * W / np, x1 = (i + 1) * W / np;
    if (!gable || x1 <= hx + 1) r.bars.push_back({QPointF(x0, top(x0)), QPointF(x1, r.zb), 3});
    else r.bars.push_back({QPointF(x0, r.zb), QPointF(x1, top(x1)), 3});
  }
  // purlins along each slope, from near the eave tip to near the ridge
  const double ps = std::max(300.0, f.p("ps", 1000));
  auto slope = [&](double xa, double xb, int side) {
    const QPointF a(xa, top(xa)), e(xb, top(xb));
    r.slopes.push_back({a, e});
    const double Ls = QLineF(a, e).length();
    if (Ls < 1) return;
    const QPointF dd = (e - a) / Ls;
    QPointF up(-dd.y(), dd.x());
    if (up.y() < 0) up = -up;
    QVector<double> at;
    for (double s = 100; s < Ls - 150; s += ps) at.push_back(s);
    if (at.isEmpty() || Ls - 100 - at.last() > 200) at.push_back(Ls - 100);
    for (double s : at) r.purlins.push_back({a + dd * s, up, side});
  };
  slope(-r.oh, hx, 0);
  if (gable) slope(W + r.oh, hx, 1);
  r.ok = true;
  return r;
}

// a straight member: the section across it (centred on the line), its width along xs
static TopoDS_Shape barAlong(const QVector<SkShape>& sec, const gp_Pnt& p0, const gp_Pnt& p1, const gp_Dir& xs) {
  const gp_Vec run(p0, p1);
  if (run.Magnitude() < 1) return TopoDS_Shape();
  const gp_Dir ax(run);
  const gp_Vec xv = gp_Vec(xs) - gp_Vec(ax) * gp_Vec(xs).Dot(gp_Vec(ax));
  if (xv.Magnitude() < 1e-9) return TopoDS_Shape();
  Plane3 pl;
  pl.o = p0;
  pl.n = ax;
  pl.x = gp_Dir(xv);
  TopoDS_Shape face = sectionFace(sec, pl);
  return face.IsNull() ? TopoDS_Shape() : BRepPrimAPI_MakePrism(face, run).Shape();
}

static bool centredSection(const QString& name, const Model& m, const Feature& f, QVector<SkShape>& out, QRectF& box) {
  QVector<SkShape> l;
  if (!section(name, m, &f, l, box)) return false;
  out.clear();
  for (const SkShape& s : l) out.push_back(moved(s, -box.center().x(), -box.center().y()));
  return true;
}

static Parts roof(const Feature& f, const Model& m) {
  Parts out;
  const RoofLayout r = roofLayout(f, m);
  if (!r.ok) {
    out.err = "หลังคาต้องกว้างและยาวอย่างน้อย 500 มม.";
    return out;
  }
  QVector<SkShape> lc, lw, lp;
  QRectF bc, bw, bp;
  if (!centredSection(r.chord, m, f, lc, bc) || !centredSection(r.web, m, f, lw, bw) || !centredSection(r.purlin, m, f, lp, bp)) {
    out.err = "ไม่รู้จักหน้าตัดโครงหลังคา (ใช้แบบ C 100x50x20x2.3, BOX 50x100x2.3 ...)";
    return out;
  }
  auto P = [&](double along, const QPointF& q) { return r.O.Translated(gp_Vec(r.v) * along + gp_Vec(r.u) * q.x() + gp_Vec(r.Z) * q.y()); };
  auto D = [&](const QPointF& q) { return gp_Vec(r.u) * q.x() + gp_Vec(r.Z) * q.y(); };
  QVector<TopoDS_Shape> tr, pu, sh;
  for (double a : r.trusses)
    for (const RoofBar& b : r.bars) tr.push_back(barAlong(b.kind <= 1 ? lc : lw, P(a, b.a), P(a, b.b), r.v));
  for (const auto& p : r.purlins) {
    const QPointF c = p.at + p.up * (r.chordH / 2 + r.purlinH / 2);
    const gp_Dir sx(D(QPointF(p.up.y(), -p.up.x())));  // the flange lies on the slope
    pu.push_back(barAlong(lp, P(-r.og, c), P(r.L + r.og, c), sx));
  }
  // the sheet on the purlins, with its ribs; a ridge cap where two slopes meet
  const double off = r.chordH / 2 + r.purlinH, rib = 25, rs = std::max(100.0, f.p("rs", 250));
  const bool ribs = f.p("rib", 1) > 0.5;
  for (const auto& s : r.slopes) {
    const double Ls = QLineF(s.a, s.b).length();
    if (Ls < 1) continue;
    const QPointF dd = (s.b - s.a) / Ls;
    QPointF up(-dd.y(), dd.x());
    if (up.y() < 0) up = -up;
    const QPointF a = s.a + up * off;
    const gp_Dir sd(D(dd)), un(D(up));
    sh.push_back(block(P(-r.og, a), sd, r.v, un, Ls, r.run(), r.sheetT));
    if (ribs)
      for (double y = -r.og + rs / 2; y < r.L + r.og - 10; y += rs) sh.push_back(block(P(y - 10, a + up * r.sheetT), sd, r.v, un, Ls, 20, rib));
    if (r.kind == 0) sh.push_back(block(P(-r.og, a + dd * (Ls - 200) + up * (r.sheetT + rib)), sd, r.v, un, 200, r.run(), 0.6));
  }
  out.a = compound(tr);
  out.b = compound(pu);
  out.c = compound(sh);
  if (out.a.IsNull()) out.err = "สร้างโครงหลังคาไม่สำเร็จ";
  return out;
}

QVector<Feature> roofGutters(const Feature& rf, const Model& m) {
  QVector<Feature> out;
  const RoofLayout r = roofLayout(rf, m);
  if (!r.ok) return out;
  const double k = std::sqrt(1 + r.t * r.t), off = (r.chordH / 2 + r.purlinH + r.sheetT) * k;
  for (int e = 0; e < (r.kind == 0 ? 2 : 1); ++e) {
    const double xt = e == 0 ? -r.oh : r.W + r.oh, sgn = e == 0 ? -1 : 1;  // the eave tip; outwards along u
    const double xi = xt - sgn * 60;                                       // the gutter's inner edge, under the sheet
    const double zg = r.topAt(xt) + off - 40;
    Feature g;
    g.type = FT::Gutter;
    g.pl.o = r.O.Translated(gp_Vec(r.u) * xi + gp_Vec(r.Z) * zg + gp_Vec(r.v) * -r.og);
    g.pl.n = r.Z;
    g.pl.x = r.v;
    g.pts = {QPointF(0, 0), QPointF(r.run(), 0)};
    const gp_Vec outward = gp_Vec(r.u) * sgn;
    g.P["side"] = gp_Vec(r.Z).Crossed(gp_Vec(r.v)).Dot(outward) >= 0 ? 1 : -1;
    for (const char* key : {"gw", "gd", "bs"})
      if (rf.P.contains(QString("g") + key)) g.P[key] = rf.p(QString("g") + key);
    out.push_back(g);
  }
  return out;
}

static Parts gutter(const Feature& f, const Model& m) {
  Parts out;
  if (f.pts.size() < 2) {
    out.err = "รางน้ำต้องมีจุดต้นและจุดปลาย";
    return out;
  }
  const gp_Pnt A = f.pl.at(f.pts[0].x(), f.pts[0].y()), B = f.pl.at(f.pts[1].x(), f.pts[1].y());
  const double L = A.Distance(B);
  if (L < 10) {
    out.err = "รางน้ำสั้นเกินไป";
    return out;
  }
  const gp_Dir d(gp_Vec(A, B)), Z = f.pl.n;
  const gp_Dir o(gp_Vec(Z).Crossed(gp_Vec(d)) * (f.p("side", 1) >= 0 ? 1 : -1));
  const double gw = std::max(60.0, f.p("gw", 150)), gd = std::max(60.0, f.p("gd", 150)), gt = std::clamp(f.p("gt", 1.2), 0.4, 5.0);
  const double bs = std::max(300.0, f.p("bs", 1000));
  QVector<SkShape> fs;
  QRectF fb;
  if (!centredSection(f.s("fs", "BOX 40x40x2"), m, f, fs, fb)) {
    out.err = "ไม่รู้จักหน้าตัดโครงรางน้ำ";
    return out;
  }
  const double a = std::max(fb.width(), fb.height());
  auto P = [&](double s, double y, double z) { return A.Translated(gp_Vec(d) * s + gp_Vec(o) * y + gp_Vec(Z) * z); };
  QVector<TopoDS_Shape> fr, gu;
  // the gutter: a U of galvanised sheet with a rolled lip on the outer edge
  gu.push_back(block(P(0, 0, -gd), d, o, Z, L, gw, gt));
  gu.push_back(block(P(0, 0, -gd), d, o, Z, L, gt, gd));
  gu.push_back(block(P(0, gw - gt, -gd), d, o, Z, L, gt, gd - 20));
  gu.push_back(block(P(0, gw - gt - 12, -20 - gt), d, o, Z, L, 12, gt));
  // the frame: a cradle every bracket spacing, rails along the top edges
  const int n = std::max(1, int(std::ceil(L / bs - 1e-9)));
  for (int k = 0; k <= n; ++k) {
    const double s = std::clamp(k * L / n, a / 2, L - a / 2);
    fr.push_back(barAlong(fs, P(s, -a, -gd - a / 2), P(s, gw + a, -gd - a / 2), d));
    fr.push_back(barAlong(fs, P(s, -a / 2, -gd - a), P(s, -a / 2, 0), d));
    fr.push_back(barAlong(fs, P(s, gw + a / 2, -gd - a), P(s, gw + a / 2, -20), d));
  }
  fr.push_back(barAlong(fs, P(0, -a / 2, -a / 2), P(L, -a / 2, -a / 2), Z));
  fr.push_back(barAlong(fs, P(0, gw + a / 2, -20 - a / 2), P(L, gw + a / 2, -20 - a / 2), Z));
  out.a = compound(fr);
  out.b = compound(gu);
  if (out.a.IsNull()) out.err = "สร้างโครงรางน้ำไม่สำเร็จ";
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
    case FT::Roof: return roof(f, m);
    case FT::Gutter: return gutter(f, m);
    case FT::Opening: return opening(f);
    case FT::Part: {
      if (f.s("kind") == "rc") {  // a part of a toy vehicle kit
        Parts p;
        p.a = Kit::shape(f, &p.err);
        return p;
      }
      return quickPart(f);
    }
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
    case FT::Roof:
    case FT::Gutter:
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
        g.ta = p.ta, g.tb = p.tb, g.tc = p.tc;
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
      if (f.body) {
        if (g.ta.isEmpty()) tags.remove(f.body);
        else tags[f.body] = g.ta;
      }
      if (f.body2 && !g.b.IsNull()) {
        if (g.tb.isEmpty()) tags.remove(f.body2);
        else tags[f.body2] = g.tb;
        shape[f.body2] = g.b;
        bodyOwner[f.body2] = f.id;
      }
      if (f.body3 && !g.c.IsNull()) {
        if (g.tc.isEmpty()) tags.remove(f.body3);
        else tags[f.body3] = g.tc;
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
      QString op = f.s("op", "union");
      // cut around: the part cutting is grown by the clearance first
      const TopoDS_Shape b = op == "subtract" ? Build::cutterWithGap(shape[f.src], f.p("gap")) : shape[f.src];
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
