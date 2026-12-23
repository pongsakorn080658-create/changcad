// ChangCAD - toy vehicle kits: shapes shared by the vehicles, bought parts, settings, report and code.
#include "ToyKitIn.h"

#include <QElapsedTimer>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopLoc_Location.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>

#include <QHash>
#include <QMutex>
#include <QSet>
#include <QWaitCondition>
#include <OSD_Parallel.hxx>
#include <vector>
#include <atomic>
#include <chrono>
#include <thread>
#include <QPointF>
#include <QRegularExpression>

#include <algorithm>
#include <cmath>

namespace Kit {

// ================================================================== shapes

Sh box(double x0, double y0, double z0, double x1, double y1, double z1) {
  if (x1 < x0) std::swap(x0, x1);
  if (y1 < y0) std::swap(y0, y1);
  if (z1 < z0) std::swap(z0, z1);
  x1 = std::max(x1, x0 + 1e-3);
  y1 = std::max(y1, y0 + 1e-3);
  z1 = std::max(z1, z0 + 1e-3);
  return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape();
}

static Sh cylAt(const gp_Pnt& p, const gp_Dir& d, double r, double h) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(p, d), std::max(0.05, r), std::max(1e-3, h)).Shape();
}
Sh cylX(double y, double z, double r, double x0, double x1) { return cylAt(gp_Pnt(std::min(x0, x1), y, z), gp::DX(), r, std::abs(x1 - x0)); }
Sh cylY(double x, double z, double r, double y0, double y1) { return cylAt(gp_Pnt(x, std::min(y0, y1), z), gp::DY(), r, std::abs(y1 - y0)); }
Sh cylZ(double x, double y, double r, double z0, double z1) { return cylAt(gp_Pnt(x, y, std::min(z0, z1)), gp::DZ(), r, std::abs(z1 - z0)); }

// merging faces after a boolean tidies flat parts, but on curved (lofted) faces it can take minutes: skipped there
static bool hasFreeform(const Sh& s) {
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
    const GeomAbs_SurfaceType t = BRepAdaptor_Surface(TopoDS::Face(e.Current()), Standard_False).GetType();
    if (t == GeomAbs_BSplineSurface || t == GeomAbs_BezierSurface || t == GeomAbs_OtherSurface) return true;
  }
  return false;
}

Sh fuse(const QVector<Sh>& v0) {
  QVector<Sh> v;
  for (const Sh& s : v0)
    if (!s.IsNull()) v.push_back(s);
  if (v.isEmpty()) return Sh();
  if (v.size() == 1) return v[0];
  try {
    BRepAlgoAPI_Fuse f;
    TopTools_ListOfShape a, t;
    a.Append(v[0]);
    for (int i = 1; i < v.size(); ++i) t.Append(v[i]);
    f.SetArguments(a);
    f.SetTools(t);
    f.SetNonDestructive(Standard_True);  // inputs may be cached shapes used by other threads
    f.SetUseOBB(Standard_True);
    f.SetRunParallel(Standard_True);
    f.Build();
    if (f.IsDone()) {
      bool freeform = false;
      for (const Sh& x : v) freeform = freeform || hasFreeform(x);
      if (!freeform) f.SimplifyResult();
      return f.Shape();
    }
  } catch (const Standard_Failure&) {
  }
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const Sh& s : v) b.Add(c, s);
  return c;
}

Sh cut(const Sh& a, const QVector<Sh>& tools0) {
  if (a.IsNull()) return a;
  TopTools_ListOfShape aa, t;
  for (const Sh& s : tools0)
    if (!s.IsNull()) t.Append(s);
  if (t.IsEmpty()) return a;
  try {
    BRepAlgoAPI_Cut c;
    aa.Append(a);
    c.SetArguments(aa);
    c.SetTools(t);
    c.SetNonDestructive(Standard_True);
    c.SetUseOBB(Standard_True);
    c.SetRunParallel(Standard_True);
    c.Build();
    if (c.IsDone()) {
      bool freeform = hasFreeform(a);
      for (const Sh& x : tools0) freeform = freeform || (!x.IsNull() && hasFreeform(x));
      if (!freeform) c.SimplifyResult();
      return c.Shape();
    }
  } catch (const Standard_Failure&) {
  }
  return a;
}

Sh common(const Sh& a, const Sh& b) {
  if (a.IsNull() || b.IsNull()) return Sh();
  try {
    BRepAlgoAPI_Common c;
    TopTools_ListOfShape aa, bb;
    aa.Append(a);
    bb.Append(b);
    c.SetArguments(aa);
    c.SetTools(bb);
    c.SetNonDestructive(Standard_True);
    c.SetUseOBB(Standard_True);
    c.SetRunParallel(Standard_True);
    c.Build();
    if (c.IsDone()) return c.Shape();
  } catch (const Standard_Failure&) {
  }
  return Sh();
}

Sh xf(const Sh& s, const gp_Trsf& t) {
  if (s.IsNull()) return s;
  return BRepBuilderAPI_Transform(s, t, Standard_True).Shape();
}

gp_Trsf mv(double x, double y, double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return t;
}
gp_Trsf rotAbout(const gp_Pnt& o, const gp_Dir& d, double deg) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(o, d), deg * M_PI / 180.0);
  return t;
}
gp_Trsf frame(const gp_Pnt& o, const gp_Dir& x, const gp_Dir& z) {
  const gp_Dir y = z.Crossed(x);
  gp_Trsf t;
  t.SetValues(x.X(), y.X(), z.X(), o.X(), x.Y(), y.Y(), z.Y(), o.Y(), x.Z(), y.Z(), z.Z(), o.Z());
  return t;
}
gp_Trsf rotX(double deg) { return rotAbout(gp::Origin(), gp::DX(), deg); }
gp_Trsf rotY(double deg) { return rotAbout(gp::Origin(), gp::DY(), deg); }
gp_Trsf rotZ(double deg) { return rotAbout(gp::Origin(), gp::DZ(), deg); }

static double len(const QPointF& p) { return std::hypot(p.x(), p.y()); }

static TopoDS_Face faceOf(const QVector<P2>& p, const std::function<gp_Pnt(double, double)>& at) {
  const int n = p.size();
  struct C {
    QPointF a, b, m;
    bool arc = false;
  };
  QVector<C> c(n);
  for (int i = 0; i < n; ++i) {
    QPointF P(p[i].x, p[i].y), A(p[(i + n - 1) % n].x, p[(i + n - 1) % n].y), B(p[(i + 1) % n].x, p[(i + 1) % n].y);
    c[i].a = c[i].b = c[i].m = P;
    QPointF d1 = A - P, d2 = B - P;
    double l1 = len(d1), l2 = len(d2);
    if (p[i].r <= 0.01 || l1 < 1e-6 || l2 < 1e-6) continue;
    d1 /= l1;
    d2 /= l2;
    double ang = std::acos(std::clamp(d1.x() * d2.x() + d1.y() * d2.y(), -1.0, 1.0));
    if (ang < 0.03 || ang > M_PI - 0.03) continue;
    double t = std::min(p[i].r / std::tan(ang / 2), 0.5 * std::min(l1, l2));
    double r = t * std::tan(ang / 2);
    QPointF bis = d1 + d2;
    bis /= len(bis);
    QPointF ctr = P + bis * (r / std::sin(ang / 2));
    c[i].a = P + d1 * t;
    c[i].b = P + d2 * t;
    c[i].m = ctr - bis * r;
    c[i].arc = true;
  }
  BRepBuilderAPI_MakeWire mw;
  auto P3 = [&](const QPointF& q) { return at(q.x(), q.y()); };
  for (int i = 0; i < n; ++i) {
    if (c[i].arc) {
      Handle(Geom_TrimmedCurve) arc = GC_MakeArcOfCircle(P3(c[i].a), P3(c[i].m), P3(c[i].b));
      mw.Add(BRepBuilderAPI_MakeEdge(arc).Edge());
    }
    QPointF from = c[i].b, to = c[(i + 1) % n].a;
    if (len(to - from) > 1e-4) mw.Add(BRepBuilderAPI_MakeEdge(P3(from), P3(to)).Edge());
  }
  return BRepBuilderAPI_MakeFace(mw.Wire(), Standard_True).Face();
}

Sh prism(const QVector<P2>& pts, int plane, double a, double b) {
  if (pts.size() < 3) return Sh();
  if (b < a) std::swap(a, b);
  try {
    std::function<gp_Pnt(double, double)> at;
    gp_Vec dir;
    if (plane == 0) {
      at = [a](double u, double v) { return gp_Pnt(u, a, v); };
      dir = gp_Vec(0, b - a, 0);
    } else if (plane == 1) {
      at = [a](double u, double v) { return gp_Pnt(a, u, v); };
      dir = gp_Vec(b - a, 0, 0);
    } else {
      at = [a](double u, double v) { return gp_Pnt(u, v, a); };
      dir = gp_Vec(0, 0, b - a);
    }
    return BRepPrimAPI_MakePrism(faceOf(pts, at), dir).Shape();
  } catch (const Standard_Failure&) {
    return Sh();
  }
}

QVector<P2> inset(const QVector<P2>& p, double d) {
  const int n = p.size();
  if (std::abs(d) < 1e-9 || n < 3) return p;
  double area = 0;
  for (int i = 0; i < n; ++i) area += p[i].x * p[(i + 1) % n].y - p[(i + 1) % n].x * p[i].y;
  const double sg = area > 0 ? 1 : -1;
  auto edge = [&](int i, QPointF& o, QPointF& e) {
    QPointF a(p[i].x, p[i].y), b(p[(i + 1) % n].x, p[(i + 1) % n].y);
    e = b - a;
    double l = len(e);
    e = l > 1e-9 ? e / l : QPointF(1, 0);
    QPointF nn(-e.y() * sg, e.x() * sg);  // inward
    o = a + nn * d;
  };
  QVector<P2> q(n);
  for (int i = 0; i < n; ++i) {
    QPointF o0, e0, o1, e1;
    edge((i + n - 1) % n, o0, e0);
    edge(i, o1, e1);
    double den = e0.x() * e1.y() - e0.y() * e1.x();
    QPointF v;
    if (std::abs(den) < 1e-9) {
      v = o1;
    } else {
      QPointF w = o1 - o0;
      double t = (w.x() * e1.y() - w.y() * e1.x()) / den;
      v = o0 + e0 * t;
    }
    q[i] = {v.x(), v.y(), std::max(0.0, p[i].r - d)};
  }
  return q;
}

QVector<P2> scaled(QVector<P2> pts, double s) {
  for (P2& p : pts) {
    p.x *= s;
    p.y *= s;
    p.r *= s;
  }
  return pts;
}

Sh revolveY(const QVector<P2>& rz) {
  try {
    TopoDS_Face f = faceOf(rz, [](double u, double v) { return gp_Pnt(u, v, 0); });
    return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp::Origin(), gp::DY()), 2 * M_PI).Shape();
  } catch (const Standard_Failure&) {
    return Sh();
  }
}

static QString keyOf(const QVector<P2>& v) {
  QString k;
  for (const P2& q : v) k += QString::number(q.x, 'f', 3) + "," + QString::number(q.y, 'f', 3) + "," + QString::number(q.r, 'f', 2) + ";";
  return k;
}
static QString keyOf(const Outline& o) { return keyOf(o.side) + "|" + keyOf(o.front) + "|" + keyOf(o.plan); }
Sh outlineSolid(const Outline& o, double d) {
  return memo("ol|" + QString::number(d, 'f', 3) + "|" + keyOf(o), [&] {
    Sh a = prism(inset(o.side, d), 0, -2000, 2000);
    Sh b = prism(inset(o.front, d), 1, -2000, 2000);
    Sh c = prism(inset(o.plan, d), 2, -2000, 2000);
    return common(common(a, b), c);
  });
}
Sh shellOf(const Outline& o, double wall, double zBottom) {
  return memo(QString("sh|%1|%2|").arg(wall).arg(zBottom) + keyOf(o), [&] {
  Sh outer = outlineSolid(o, 0);
  Sh inner = outlineSolid(o, wall);
  Sh low = common(common(box(-2000, -2000, zBottom - 5, 2000, 2000, zBottom + wall + 3), prism(inset(o.front, wall), 1, -2000, 2000)),
                  prism(inset(o.plan, wall), 2, -2000, 2000));
  return cut(outer, {inner, low});
  });
}

// ================================================================== wheels

Sh rim(double dRim, double w, int hub, double tol, double hubIn, int spokes, int seats, int design) {
  if (design > 0) return cut(rimDesign(dRim, w, hubIn, design, seats), rimBore(w, hub, tol, hubIn));
  const double R = dRim / 2, h = w / 2;
  QVector<Sh> parts;
  parts << cut(cylY(0, 0, R, -h, h), {cylY(0, 0, R - 2, -h - 1, h + 1)});
  // bead lips at both sides (and between the seats of a dual wheel) keep the tyre on
  parts << cut(cylY(0, 0, R + 1.6, -h, -h + 1.4), {cylY(0, 0, R - 1, -h - 1, h + 1)});
  parts << cut(cylY(0, 0, R + 1.6, h - 1.4, h), {cylY(0, 0, R - 1, -h - 1, h + 1)});
  if (seats == 2) parts << cut(cylY(0, 0, R + 1.6, -1, 1), {cylY(0, 0, R - 1, -h - 1, h + 1)});
  // the face (spokes) near the outer side
  Sh disc = cylY(0, 0, R - 1, h - 3.2, h - 0.6);
  QVector<Sh> holes;
  const double hr = std::clamp(R * 0.28, 5.0, 8.0);
  for (int k = 0; k < spokes; ++k) {
    double a = 2 * M_PI * k / spokes + M_PI / 2;
    double rr = (R - 1 + hr) / 2;
    double rh = std::max(1.5, std::min((R - 1 - hr) / 2 - 1.2, rr * std::sin(M_PI / spokes) - 1.6));
    holes << cylY(rr * std::cos(a), rr * std::sin(a), rh, h - 5, h + 1);
  }
  parts << cut(disc, holes);
  parts << cylY(0, 0, hr, -h - hubIn, h - 0.6);
  Sh r = fuse(parts);
  return cut(r, rimBore(w, hub, tol, hubIn));
}

Sh tire(double dRim, double d, double w, int style) {
  const double ri = dRim / 2 - 0.3, R = d / 2, h = w / 2;
  const double rr = std::min(0.28 * w, (R - ri) * 0.6);
  // the shoulders are rounded with short straight pieces (cones): cutting the tread into cones and planes is
  // exact and quick, while a true round shoulder (a torus) makes every groove a slow approximated cut
  QVector<P2> prof = {{ri, -h + 0.2, 0}};
  for (int k = 0; k <= 3; ++k) {
    const double a = M_PI / 2 * k / 3;
    prof.push_back({R - rr + rr * std::sin(a), -h + rr - rr * std::cos(a), 0});
  }
  for (int k = 0; k <= 3; ++k) {
    const double a = M_PI / 2 * k / 3;
    prof.push_back({R - rr * (1 - std::cos(a)), h - rr + rr * std::sin(a), 0});
  }
  prof.push_back({ri, h - 0.2, 0});
  Sh t = revolveY(prof);
  if (t.IsNull()) return t;
  // tread: grooves across the tyre, staggered left and right. Each half is one notched prism round the axle,
  // so the tread takes a single boolean instead of one cut per groove.
  const int n = std::max(12, int(std::round(M_PI * d / (style == 1 ? 8.0 : 6.5))));
  const double pitch = 2 * M_PI * R / n, gw = pitch * (style == 1 ? 0.45 : 0.32), depth = style == 2 ? 0.9 : 1.4;
  const double ga = gw / R, ro = R + 2, rg = R - depth;
  auto gear = [&](double phase) {
    QVector<P2> pts;
    for (int k = 0; k < n; ++k) {
      const double c = 2 * M_PI * k / n + phase;
      for (auto [a, r] : {std::pair{c - ga / 2, ro}, std::pair{c - ga / 2, rg}, std::pair{c + ga / 2, rg}, std::pair{c + ga / 2, ro}})
        pts.push_back({r * std::cos(a), r * std::sin(a), 0});
    }
    return pts;
  };
  const double g0 = (style == 1 ? 0.12 : 0.08) * w;
  QVector<Sh> tool;
  tool << prism(gear(0), 0, -h - 1, -g0) << prism(gear(M_PI / n), 0, g0, h + 1);
  tool << cylY(0, 0, style == 1 ? ro : rg, -g0, g0);
  return common(t, fuse(tool));
}

Sh wheelPin(double d, double w) {
  Sh t = revolveY({{1.7, -w / 2, 0}, {d / 2, -w / 2, 1.2}, {d / 2, w / 2, 1.2}, {1.7, w / 2, 0}});
  return cut(t, {cylY(0, 0, 2.6, w / 2 - 1.2, w / 2 + 1), cylY(0, 0, 2.6, -w / 2 - 1, -w / 2 + 1.2)});
}

// ================================================================== bought parts

Sh ttMotor() {
  return memo("ttMotor", [] {
    Sh gear = box(-11, -9.4, -11.25, 35, 9.4, 11.25);
    Sh can = common(cylX(0, 0, 10, 35, 57), box(35, -7.6, -11, 57, 7.6, 11));
    Sh cap = box(57, -4, -6, 59, 4, 6);
    Sh shaft = common(cylY(0, 0, 2.7, -18.4, 18.4), box(-1.85, -19, -3, 1.85, 19, 3));
    Sh boss = cylY(0, 0, 4.5, -10.4, 10.4);
    Sh m = fuse({gear, can, cap, shaft, boss});
    return cut(m, {cylY(20, 8.75, 1.6, -12, 12), cylY(20, -8.75, 1.6, -12, 12)});
  });
}

Sh n20Motor() {
  return memo("n20", [] {
    Sh gear = box(-6, -9, -5, 6, 0, 5);
    Sh can = common(cylY(0, 0, 6, -24, -9), box(-6, -24, -5, 6, -9, 5));
    Sh cap = box(-4, -26, -3, 4, -24, 3);
    Sh shaft = common(cylY(0, 0, 1.5, 0, 10), box(-2, 0, -2, 1.0, 10, 2));
    return fuse({gear, can, cap, shaft, cylY(0, 0, 2, 0, 1)});
  });
}

Sh servo() {
  return memo("sg90", [] {
    Sh body = box(-5.9, -6.1, -22.7, 16.9, 6.1, 0);
    Sh tabs = cut(box(-10.6, -6.1, -6.8, 21.6, 6.1, -4.3), {cylZ(-8.4, 0, 1, -8, -3), cylZ(19.4, 0, 1, -8, -3)});
    Sh tower = cylZ(0, 0, 5.9, -0.01, 4);
    Sh bump = cylZ(8, 0, 2.8, -0.01, 2.5);
    Sh spline = cylZ(0, 0, 2.4, 3.9, 7);
    return fuse({body, tabs, tower, bump, spline});
  });
}

Sh servoHorn(double l) {
  return memo(QString("horn%1").arg(l), [l] {
    Sh arm = prism({{0, -3.6, 3.6}, {l, -2.2, 2.2}, {l, 2.2, 2.2}, {0, 3.6, 3.6}, {-3.6, 3.6, 3.6}, {-3.6, -3.6, 3.6}}, 2, 7, 8.5);
    Sh hub = cylZ(0, 0, 3.6, 5.5, 8.5);
    return cut(fuse({arm, hub}), {cylZ(l - 1, 0, 0.8, 0, 10), cylZ(0, 0, 1.1, 0, 10)});
  });
}

Sh battery18650() {
  return memo("bat18650", [] {
    Sh b = box(-38.5, -20.5, 0, 38.5, 20.5, 21);
    return cut(b, {cylX(10, 12, 9.6, -35, 35), cylX(-10, 12, 9.6, -35, 35), box(-35, -19.5, 12, 35, 19.5, 22)});
  });
}

Sh cells18650() {
  return memo("cells18650", [] { return fuse({cylX(10, 12, 9.2, -32.5, 32.5), cylX(-10, 12, 9.2, -32.5, 32.5)}); });
}

Sh lipo2s() {
  return memo("lipo", [] { return fuse({box(-22.5, -9, 0, 22.5, 9, 14), box(22.5, -4, 4, 26, 4, 8)}); });
}

Sh slideSwitch() {
  return memo("switch", [] { return fuse({box(-4.3, -1.8, 0, 4.3, 1.8, 3.5), box(-1, -1, 3.5, 1, 1, 6.5)}); });
}

QVector<Board> boardsFor(const Cfg& c, int motorCh, int servos) {
  QVector<Board> b;
  if (c.ctl == 1) {
    if (servos > 2) b << Board{"rx", "รีซีฟเวอร์ 2.4GHz 6 ช่อง", "pcb_black", 47, 26, 15};
    else b << Board{"rx", "รีซีฟเวอร์ 2.4GHz", "pcb_black", 37, 22, 9};
    b << Board{"esc", motorCh > 1 ? "ESC แปรงถ่าน 2 ช่อง (ซ้าย-ขวา)" : "ESC แปรงถ่าน", "pcb_blue", motorCh > 1 ? 35.0 : 30.0, motorCh > 1 ? 25.0 : 20.0, 9};
  } else if (c.ctl == 2) {
    b << Board{"mcu", "ESP32-C3 SuperMini", "pcb_black", 22.5, 18, 4.5};
    b << Board{"drv", "บอร์ดขับมอเตอร์ MX1508", "pcb_red", 24.7, 21.5, 5};
    b << Board{"buck", "บอร์ดลดไฟ Mini360 (5V)", "pcb_green", 22, 17, 4.5};
  } else if (c.ctl == 3) {
    b << Board{"mcu", "Arduino Nano", "pcb_blue", 43, 18, 6};
    b << Board{"bt", "บลูทูธ HC-05", "pcb_blue", 37, 16, 4};
    b << Board{"drv", "บอร์ดขับมอเตอร์ MX1508", "pcb_red", 24.7, 21.5, 5};
    b << Board{"buck", "บอร์ดลดไฟ Mini360 (5V)", "pcb_green", 22, 17, 4.5};
  }
  return b;
}

Sh boardShape(const Board& b) {
  return memo("board:" + b.role + b.title, [b] {
    const double l = b.l / 2, w = b.w / 2;
    if (b.role == "rx" || b.role == "esc") {
      Sh body = box(-l, -w, 0, l, w, b.h);
      Sh pins = box(l - 8, -w + 2, b.h, l - 1, w - 2, b.h + 2.5);
      return fuse({body, pins});
    }
    QVector<Sh> v;
    v << box(-l, -w, 0, l, w, 1.6);
    if (b.role == "mcu") {
      v << box(-l + 3, -w + 4, 1.6, -l + 3 + std::min(12.0, b.l * 0.4), w - 4, 3.2);
      v << box(l - 7, -4, 1.6, l + 0.5, 4, 4.5);
      v << box(-l + 1, -w, -2.5, l - 1, -w + 2.5, 0);
      v << box(-l + 1, w - 2.5, -2.5, l - 1, w, 0);
    } else if (b.role == "bt") {
      v << box(-l, -w + 1, 1.6, l - 8, w - 1, 3.6);
    } else if (b.role == "drv") {
      v << box(-3, -3, 1.6, 3, 3, 3.1) << box(-l + 1, -w + 1, 1.6, -l + 4, w - 1, 4.5);
    } else if (b.role == "buck") {
      v << box(-3, -3, 1.6, 3, 3, 4.5) << cylZ(l - 4, 0, 1.6, 1.6, 4);
    }
    return fuse(v);
  });
}

Sh pegHoles(const QVector<P2>& plan, double z0, double z1, double margin) {
  Sh inside = prism(inset(plan, margin), 2, z0 - 1, z1 + 1);
  Bnd_Box bb;
  BRepBndLib::Add(inside, bb);
  if (bb.IsVoid()) return Sh();
  double x0, y0, zz0, x1, y1, zz1;
  bb.Get(x0, y0, zz0, x1, y1, zz1);
  TopoDS_Compound c;
  BRep_Builder bld;
  bld.MakeCompound(c);
  for (double x = std::ceil(x0 / 10) * 10; x <= x1; x += 10)
    for (double y = std::ceil(y0 / 10) * 10 - 5; y <= y1; y += 10) bld.Add(c, cylZ(x, y, 1.6, z0 - 1, z1 + 1));
  return common(c, inside);
}

void placeBoards(Plan& p, const QVector<Board>& boards0, const QVector<Slot>& slots0, const gp_Vec& exp,
                 const QString& baseRole, int baseI) {
  QVector<Board> boards = boards0;
  std::stable_sort(boards.begin(), boards.end(), [](const Board& a, const Board& b) { return a.l * a.w > b.l * b.w; });
  // shelf packing: boards go along the slot's long side in rows; a new row starts beside the last one
  struct Free {
    Slot s;
    bool alongX = true;
    double used = 0;   // along the current row
    double row0 = 0;   // where the current row starts, across
    double rowW = 0;   // how wide the current row is
  };
  QVector<Free> fr;
  for (const Slot& s : slots0) fr.push_back({s, s.r.width() >= s.r.height()});
  const double edge = 0.5, gap = 1.5;
  QHash<QString, int> n;
  for (const Board& b : boards) {
    bool done = false;
    for (Free& f : fr) {
      const double L = f.alongX ? f.s.r.width() : f.s.r.height(), Wd = f.alongX ? f.s.r.height() : f.s.r.width();
      // the board's short side across first, then its long side; in this row, else in a new row
      for (int tryNo = 0; tryNo < 4 && !done; ++tryNo) {
        const bool turn = tryNo % 2, newRow = tryNo >= 2;
        const double across = turn ? b.l : b.w, along = turn ? b.w : b.l;
        double used = f.used, row0 = f.row0, rowW = f.rowW;
        if (newRow) {
          if (f.rowW <= 0) continue;
          row0 += rowW + gap;
          used = 0;
          rowW = 0;
        }
        if (used + edge + along > L - edge || row0 + edge + across > Wd - edge) continue;
        const double c0 = used + edge + along / 2, c1 = row0 + edge + across / 2;
        double cx, cy;
        bool boardAlongX;
        if (f.alongX) {
          cx = f.s.r.left() + c0;
          cy = f.s.r.top() + c1;
          boardAlongX = !turn;
        } else {
          cx = f.s.r.left() + c1;
          cy = f.s.r.top() + c0;
          boardAlongX = turn;
        }
        f.used = used + along + gap;
        f.row0 = row0;
        f.rowW = std::max(rowW, across);
        const double z = f.s.z + (b.role == "mcu" ? 2.5 : 0);
        gp_Trsf t = mv(cx, cy, z) * (boardAlongX ? gp_Trsf() : rotZ(90));
        const int i = n[b.role]++;
        Board bb = b;
        add(p, b.role, i, b.title, b.mat, false, [bb, t] { return xf(boardShape(bb), t); }, exp);
        if (!baseRole.isEmpty()) fixTo(p, b.role, i, baseRole, baseI);
        done = true;
      }
      if (done) break;
    }
    if (!done) p.notes << QString("วาง %1 ไม่พอที่ — ติดด้วยเทปกาวสองหน้าในที่ว่าง").arg(b.title);
  }
}

void buy(Plan& p, const QString& what, int qty) {
  if (qty <= 0) return;
  for (QString& l : p.buy) {
    QStringList a = l.split('|');
    if (a.size() == 2 && a[0] == what) {
      l = what + "|" + QString::number(a[1].toInt() + qty);
      return;
    }
  }
  p.buy << what + "|" + QString::number(qty);
}

// ================================================================== cache

static QMutex memoLock;
static QWaitCondition memoDone;
static QHash<QString, Sh> memoCache;
static QSet<QString> memoBusy;  // being made by some thread right now

Sh memo(const QString& key, const std::function<Sh()>& make) {
  {
    QMutexLocker lk(&memoLock);
    for (;;) {
      auto it = memoCache.find(key);
      if (it != memoCache.end()) return it.value();
      if (!memoBusy.contains(key)) break;
      memoDone.wait(&memoLock);  // another thread makes the same shape (a wheel shared by four parts): wait for it
    }
    memoBusy.insert(key);
  }
  Sh s;
  try {
    s = make();
  } catch (...) {
    s.Nullify();
  }
  QMutexLocker lk(&memoLock);
  if (memoCache.size() > 1500) memoCache.clear();
  memoCache.insert(key, s);
  memoBusy.remove(key);
  memoDone.wakeAll();
  return s;
}
static bool memoHas(const QString& key) {
  QMutexLocker lk(&memoLock);
  return memoCache.contains(key);
}

// ================================================================== kit settings

QStringList vehicleIds() { return {"car", "pickup", "truck", "bike", "moto", "digger"}; }

QString vehicleName(const QString& id) {
  if (id == "pickup") return "รถกระบะ 4 ประตู";
  if (id == "truck") return "รถบรรทุกสิบล้อ";
  if (id == "bike") return "บิ๊กไบค์สปอร์ต";
  if (id == "moto") return "รถมอเตอร์ไซค์ (สกูตเตอร์)";
  if (id == "digger") return "รถแมคโคร (รถขุด)";
  return "รถยนต์";
}

QString mainMat(const QString& veh) {
  if (veh == "truck" || veh == "digger") return "abs_yellow";
  if (veh == "pickup") return "pla_bronze";
  if (veh == "bike") return "pla_gunmetal";
  return "abs_red";
}

QString colourOf(const Feature& f) {
  const QString slot = f.s("slot");
  const QString key = slot == "body" ? "paint" : slot == "trim" ? "trim" : slot == "rim" ? "rimc" : QString();
  const QString v = key.isEmpty() ? QString() : f.s(key);
  return v.isEmpty() ? f.s("mat", "abs_white") : v;
}

QStringList controlNames() {
  return {"ไม่ใส่วงจร (เข็นเล่น)", "รีโมทวิทยุ 2.4GHz", "ESP32 คุมด้วยมือถือ (Wi-Fi)", "Arduino Nano + บลูทูธ"};
}

QStringList keys() { return {"veh", "ctl", "sc", "tol", "bed", "exp", "dump", "trainer", "style", "kit"}; }

Feature defaults(const QString& veh) {
  Feature f;
  f.type = FT::Part;
  f.S["kind"] = "rc";
  f.S["veh"] = vehicleIds().contains(veh) ? veh : "car";
  f.P["ctl"] = 1;
  f.P["sc"] = 100;
  f.P["tol"] = 0.2;
  f.P["bed"] = 220;
  f.P["exp"] = 0;
  f.P["dump"] = 1;
  f.P["trainer"] = 1;
  f.P["style"] = 0;
  return f;
}

Cfg cfgOf(const Feature& f) {
  Cfg c;
  c.veh = f.s("veh", "car");
  if (!vehicleIds().contains(c.veh)) c.veh = "car";
  c.ctl = std::clamp(int(std::lround(f.p("ctl", 1))), 0, 3);
  c.s = std::clamp(f.p("sc", 100), 100.0, 150.0) / 100.0;
  c.tol = std::clamp(f.p("tol", 0.2), 0.0, 0.8);
  c.bed = std::clamp(f.p("bed", 220), 100.0, 1000.0);
  c.exp = f.p("exp") > 0.5;
  c.dump = f.p("dump", 1) > 0.5;
  c.trainer = f.p("trainer", 1) > 0.5;
  c.style = std::clamp(int(std::lround(f.p("style", 0))), 0, 2);
  c.key = QString("%1|%2|%3|%4|%5|%6|%7").arg(c.veh).arg(c.ctl).arg(c.s, 0, 'f', 4).arg(c.tol, 0, 'f', 3).arg(c.dump).arg(c.trainer).arg(c.style);
  return c;
}

Part& add(Plan& p, const QString& role, int i, const QString& title, const QString& mat, bool printed,
          const std::function<Sh()>& make, const gp_Vec& exp, const gp_Trsf& print, const QString& note) {
  Part pt;
  pt.it.role = role;
  pt.it.i = i;
  pt.it.title = title;
  pt.it.mat = mat;
  pt.it.printed = printed;
  pt.it.note = note;
  // the vehicle's own colour follows the body colour picked in the kit panel (lamps keep theirs)
  if (printed && mat == mainMat(p.c.veh) && !role.startsWith("lamp")) pt.it.slot = "body";
  const QString key = p.c.key + "|" + role + "|" + QString::number(i);
  pt.key = key;
  pt.make = [key, make] { return memo(key, make); };
  pt.exp = exp;
  pt.print = print;
  p.parts.push_back(pt);
  return p.parts.last();
}

JointSpec& joint(Plan& p, const QString& role, int i, int type, const gp_Pnt& o, const gp_Dir& d) {
  JointSpec j;
  j.role = role;
  j.i = i;
  j.type = type;
  j.o = o;
  j.d = d;
  p.joints.push_back(j);
  return p.joints.last();
}

void fixTo(Plan& p, const QString& role, int i, const QString& baseRole, int baseI) {
  JointSpec& j = joint(p, role, i, Joint::Fixed, gp::Origin(), gp::DZ());
  j.baseRole = baseRole;
  j.baseI = baseI;
}

Plan plan(const Feature& kit) {
  Plan p;
  p.c = cfgOf(kit);
  if (p.c.veh == "pickup") pickup(p);
  else if (p.c.veh == "truck") truck(p);
  else if (p.c.veh == "moto") moto(p);
  else if (p.c.veh == "bike") bike(p);
  else if (p.c.veh == "digger") digger(p);
  else car(p);
  return p;
}

QVector<Item> items(const Feature& kit) {
  QVector<Item> v;
  for (const Part& p : plan(kit).parts) v.push_back(p.it);
  return v;
}

QVector<JointSpec> joints(const Feature& kit) {
  Plan p = plan(kit);
  if (!p.c.exp) return p.joints;
  // exploded: the axes move out with their parts
  QHash<QString, gp_Vec> ex;
  for (const Part& pt : p.parts) ex[pt.it.role + "#" + QString::number(pt.it.i)] = pt.exp;
  for (JointSpec& j : p.joints) j.o.Translate(ex.value(j.role + "#" + QString::number(j.i)));
  return p.joints;
}

static const Part* partOf(const Plan& p, const Feature& f) {
  const QString role = f.s("role");
  const int i = int(std::lround(f.p("i")));
  for (const Part& pt : p.parts)
    if (pt.it.role == role && pt.it.i == i) return &pt;
  return nullptr;
}

gp_Vec explodeOf(const Feature& f) {
  Plan p = plan(f);
  const Part* pt = partOf(p, f);
  return pt && p.c.exp ? pt->exp : gp_Vec();
}

gp_Trsf placeOf(const Feature& f) { return frame(f.pl.o, f.pl.x, f.pl.n); }
void warm(const QVector<Feature>& fs, const std::function<void(int, int)>& tick) {
  std::vector<Plan> plans;
  QHash<QString, int> byKey;
  struct Job {
    int plan, part;
  };
  std::vector<Job> jobs;
  QSet<QString> queued;
  for (const Feature& f : fs) {
    if (f.type != FT::Part || f.s("kind") != "rc" || f.off) continue;
    const Cfg c = cfgOf(f);
    int pi = byKey.value(c.key, -1);
    if (pi < 0) {
      pi = int(plans.size());
      byKey.insert(c.key, pi);
      plans.push_back(plan(f));
    }
    const Plan& p = plans[pi];
    for (int k = 0; k < p.parts.size(); ++k) {
      const Part& pt = p.parts[k];
      if (pt.it.role != f.s("role") || pt.it.i != int(std::lround(f.p("i")))) continue;
      if (!queued.contains(pt.key) && !memoHas(pt.key)) {
        queued.insert(pt.key);
        jobs.push_back({pi, k});
      }
      break;
    }
  }
  if (jobs.size() < 2) return;
  // own worker threads, not OCCT's shared pool: booleans run parallel loops of their own, and a pool thread
  // waiting inside one may pick up another part that waits for the part it is making (a deadlock)
  std::atomic<int> done{0}, next{0};
  auto run = [&] {
    const int n = std::max(1, std::min<int>(int(jobs.size()), int(std::thread::hardware_concurrency())));
    std::vector<std::thread> ws;
    for (int w = 0; w < n; ++w)
      ws.emplace_back([&] {
        for (int j = next++; j < int(jobs.size()); j = next++) {
          try {
            plans[jobs[j].plan].parts[jobs[j].part].make();
          } catch (...) {
          }
          ++done;
        }
      });
    for (std::thread& t : ws) t.join();
  };
  if (!tick) {
    run();
    return;
  }
  // the window keeps drawing (and says how far it got) while the parts are made on other threads
  std::atomic<bool> fin{false};
  std::thread th([&] {
    run();
    fin = true;
  });
  auto last = std::chrono::steady_clock::now();
  while (!fin) {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    if (std::chrono::steady_clock::now() - last > std::chrono::milliseconds(120)) {
      tick(done, int(jobs.size()));
      last = std::chrono::steady_clock::now();
    }
  }
  th.join();
  tick(int(jobs.size()), int(jobs.size()));
}
TopoDS_Shape shape(const Feature& f, QString* err) {
  Plan p = plan(f);
  const Part* pt = partOf(p, f);
  if (!pt) {
    if (err) *err = "ชิ้นนี้ไม่มีในชุดรถแบบนี้แล้ว";
    return Sh();
  }
  Sh s;
  try {
    s = pt->make();
  } catch (const Standard_Failure&) {
    s.Nullify();
  }
  if (s.IsNull()) {
    if (err) *err = "สร้างชิ้น " + pt->it.title + " ไม่สำเร็จ";
    return s;
  }
  const gp_Trsf place = frame(f.pl.o, f.pl.x, f.pl.n);
  gp_Trsf t = place;
  if (p.c.exp) t = place * mv(pt->exp.X(), pt->exp.Y(), pt->exp.Z());
  return s.Moved(TopLoc_Location(t));
}

// a close box quickly: flat and round faces give it exactly; for curved bodies (lofts) the control points reach
// further out, so those are measured on a coarse mesh instead (an exact box of a loft takes seconds)
static Bnd_Box tightBox(const Sh& s) {
  Bnd_Box bb;
  BRepBndLib::Add(s, bb, Standard_False);
  bool curved = false;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More() && !curved; e.Next()) {
    const GeomAbs_SurfaceType t = BRepAdaptor_Surface(TopoDS::Face(e.Current()), Standard_False).GetType();
    curved = t == GeomAbs_BSplineSurface || t == GeomAbs_BezierSurface || t == GeomAbs_OtherSurface;
  }
  if (!curved) return bb;
  BRepMesh_IncrementalMesh(s, 0.15, Standard_False, 0.5, Standard_False);
  // box of the mesh nodes themselves: BRepBndLib pads every face by its tolerance, which after
  // booleans on curved bodies can be a few millimetres
  Bnd_Box m;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(TopoDS::Face(e.Current()), loc);
    if (t.IsNull()) {
      BRepBndLib::Add(e.Current(), m, Standard_False);
      continue;
    }
    const gp_Trsf tr = loc.Transformation();
    for (int i = 1; i <= t->NbNodes(); ++i) m.Add(t->Node(i).Transformed(tr));
  }
  if (qEnvironmentVariableIsSet("CHANG_KIT_TRACE")) {
    double tmax = 0;
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) tmax = std::max(tmax, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
    fprintf(stderr, " [max edge tol %.3f]", tmax);
  }
  return m.IsVoid() ? bb : m;
}

TopoDS_Shape printShape(const Feature& f) {
  Plan p = plan(f);
  const Part* pt = partOf(p, f);
  if (!pt) return Sh();
  Sh s = pt->make();
  if (s.IsNull()) return s;
  s = s.Moved(TopLoc_Location(pt->print));  // placed, not copied (a copy of a curved body is slow)
  const Bnd_Box bb = tightBox(s);
  if (bb.IsVoid()) return s;
  double x0, y0, z0, x1, y1, z1;
  bb.Get(x0, y0, z0, x1, y1, z1);
  return s.Moved(TopLoc_Location(mv(-(x0 + x1) / 2, -(y0 + y1) / 2, -z0)));
}

QStringList problems(const Feature& kit) {
  Plan p = plan(kit);
  // the same kit asked again (the panel is drawn often): the answer is kept
  static QMutex mx;
  static QHash<QString, QStringList> done;
  const QString key = p.c.key + QString("|bed%1").arg(p.c.bed, 0, 'f', 1);
  {
    QMutexLocker l(&mx);
    if (done.contains(key)) return done[key];
  }
  QStringList out = p.notes;
  for (const Part& pt : p.parts) {
    if (!pt.it.printed) continue;
    Feature g = kit;
    g.S["role"] = pt.it.role;
    g.P["i"] = pt.it.i;
    Sh s = printShape(g);
    if (s.IsNull()) {
      out << pt.it.title + ": สร้างไม่สำเร็จ";
      continue;
    }
    const Bnd_Box bb = tightBox(s);
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    double a = x1 - x0, b = y1 - y0;
    // does the footprint fit the bed square at some angle? (5 mm kept clear at the edge)
    auto fitsAt = [&](double deg) {
      const double t = deg * M_PI / 180, c = std::cos(t), s = std::sin(t), S = p.c.bed - 5;
      return a * c + b * s <= S && a * s + b * c <= S;
    };
    bool fits = false;
    for (int deg = 0; deg <= 90 && !fits; ++deg) fits = fitsAt(deg);
    if (!fits)
      out << QString("%1 ใหญ่ %2 × %3 มม. เกินฐานพิมพ์ %4 มม.").arg(pt.it.title).arg(qRound(a)).arg(qRound(b)).arg(qRound(p.c.bed));
    else if (std::max(a, b) > p.c.bed)
      out << QString("%1 ยาว %2 มม. — วางแนวทแยงบนฐานพิมพ์").arg(pt.it.title).arg(qRound(std::max(a, b)));
  }
  QMutexLocker l(&mx);
  if (done.size() > 200) done.clear();
  done[key] = out;
  return out;
}

// ================================================================== report

static QString esc(const QString& s) { return s.toHtmlEscaped(); }

static double volumeOf(const Sh& s) {
  if (s.IsNull()) return 0;
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return std::abs(g.Mass());
}

// "ล้อคู่หลัง เพลา 2 ซ้าย" -> "ล้อคู่หลัง เพลา": the same part on each side counts as one row
static QString baseTitle(QString t) {
  static const QRegularExpression re("\\s+(ซ้าย|ขวา|หน้า|หลัง|ที่ \\d+|\\d+)$");
  for (int guard = 0; guard < 4; ++guard) {
    const QString u = QString(t).remove(re);
    if (u == t) break;
    t = u;
  }
  return t;
}
QString report(const Feature& kit) {
  Plan p = plan(kit);
  QString h;
  h += "<h2>" + esc(vehicleName(p.c.veh)) + " · ชุดประกอบเอง</h2>";
  h += "<p>วงจร: <b>" + esc(controlNames().value(p.c.ctl)) + "</b> · ขนาด " + QString::number(qRound(p.c.s * 100)) +
       "% · ระยะเผื่อสวม " + QString::number(p.c.tol, 'f', 2) + " มม.</p>";
  // printed parts
  h += "<h3>1. ชิ้นที่พิมพ์ 3 มิติ</h3><table border=1 cellspacing=0 cellpadding=3><tr><th>ชิ้น</th><th>จำนวน</th><th>วัสดุ</th><th>ประมาณ (กรัม)</th><th>หมายเหตุ</th></tr>";
  struct Row {
    QString title, mat, note;
    int n = 0;
    double g = 0;
  };
  QVector<Row> rows;
  double total = 0;
  for (const Part& pt : p.parts) {
    if (!pt.it.printed) continue;
    QString t = pt.it.title;
    t = baseTitle(t);
    const bool tpu = pt.it.mat == "tpu_black";
    const bool clear = pt.it.mat == "smoke_clear";
    QString mat = tpu ? "TPU (ยางนิ่ม)" : clear ? "PETG ใส / แผ่นใสตัด" : "PLA หรือ PETG";
    // grams at 25 % infill with walls: about 45 % of solid
    double g = volumeOf(pt.make()) / 1000.0 * (tpu ? 1.21 : 1.24) * 0.45;
    total += g;
    bool found = false;
    for (Row& r : rows)
      if (r.title == t && r.mat == mat) {
        r.n++;
        r.g += g;
        found = true;
      }
    if (!found) rows.push_back({t, mat, pt.it.note, 1, g});
  }
  for (const Row& r : rows)
    h += QString("<tr><td>%1</td><td align=center>%2</td><td>%3</td><td align=right>%4</td><td>%5</td></tr>")
             .arg(esc(r.title)).arg(r.n).arg(esc(r.mat)).arg(r.g < 1 ? QString("&lt;1") : QString::number(qRound(r.g))).arg(esc(r.note));
  h += QString("<tr><td colspan=3><b>รวมเส้นพลาสติก</b></td><td align=right><b>%1</b></td><td></td></tr></table>").arg(qRound(total));
  // bought
  h += "<h3>2. ของที่ต้องซื้อ</h3><table border=1 cellspacing=0 cellpadding=3><tr><th>รายการ</th><th>จำนวน</th></tr>";
  QMap<QString, int> bought;
  QStringList order;
  for (const Part& pt : p.parts)
    if (!pt.it.printed) {
      QString t = pt.it.title;
      t = baseTitle(t);
      if (!bought.contains(t)) order << t;
      bought[t]++;
    }
  for (const QString& t : order) h += QString("<tr><td>%1</td><td align=center>%2</td></tr>").arg(esc(t)).arg(bought[t]);
  for (const QString& l : p.buy) {
    QStringList a = l.split('|');
    if (a.size() == 2) h += QString("<tr><td>%1</td><td align=center>%2</td></tr>").arg(esc(a[0]), a[1]);
  }
  h += "</table>";
  // wiring
  if (p.c.ctl > 0) {
    h += "<h3>3. ต่อสายไฟ</h3><ul>";
    const QString bat = p.c.veh == "moto" ? "แบต LiPo 2S (7.4V)" : "รางถ่าน 18650 สองก้อน (7.4V)";
    h += "<li>" + bat + " สายแดง → สวิตช์ → ไฟเข้าวงจร (+) · สายดำ → กราวด์ (−) ร่วมกันทุกบอร์ด</li>";
    if (p.c.ctl == 1) {
      h += "<li>ESC: สายไฟใหญ่รับไฟจากถ่าน, สายมอเตอร์ → " + esc(p.motors.join(", ")) + "</li>";
      h += "<li>สายสัญญาณ 3 เส้นของ ESC (มีไฟ 5V จาก BEC) → รีซีฟเวอร์ ช่อง 2 (คันเร่ง)" +
           QString(p.motorCh > 1 ? " และ ช่อง 3 (ข้างขวา)" : "") + "</li>";
      int ch = 1;
      for (const QString& s : p.servos) {
        if (ch == 2 || (ch == 3 && p.motorCh > 1)) ch = p.motorCh > 1 ? 4 : 3;
        h += QString("<li>เซอร์โว%1 → รีซีฟเวอร์ ช่อง %2</li>").arg(esc(s)).arg(ch++);
      }
      h += "<li>จับคู่ (bind) รีโมทกับรีซีฟเวอร์ตามคู่มือของรีโมท แล้วตั้งเซอร์โวกลางก่อนใส่แขน</li>";
    } else {
      const bool esp = p.c.ctl == 2;
      h += "<li>Mini360: ปรับให้ออก 5.0V <b>ก่อน</b>ต่อบอร์ด (หมุนตัวปรับ วัดด้วยมิเตอร์)</li>";
      h += QString("<li>5V จาก Mini360 → %1 และสายแดงของเซอร์โวทุกตัว</li>").arg(esp ? "ขา 5V ของ ESP32-C3" : "ขา 5V ของ Nano");
      h += "<li>MX1508: VCC/GND ← ถ่าน 7.4V · ";
      QStringList pins = esp ? QStringList{"GPIO 2", "GPIO 3", "GPIO 4", "GPIO 5"} : QStringList{"D5", "D6", "D3", "D11"};
      h += QString("IN1, IN2 ← %1, %2 (มอเตอร์ A: %3)").arg(pins[0], pins[1], esc(p.motors.value(0)));
      if (p.motorCh > 1) h += QString(" · IN3, IN4 ← %1, %2 (มอเตอร์ B: %3)").arg(pins[2], pins[3], esc(p.motors.value(1)));
      h += "</li>";
      QStringList sp = esp ? QStringList{"GPIO 6", "GPIO 7", "GPIO 8", "GPIO 10"} : QStringList{"D7", "D8", "D12", "A0"};
      for (int i = 0; i < p.servos.size(); ++i) h += QString("<li>สายสัญญาณเซอร์โว%1 → %2</li>").arg(esc(p.servos[i]), sp.value(i));
      if (!esp) {
        h += "<li>HC-05: VCC → 5V, GND → GND, TX → D2, RX ← D4 ผ่านตัวต้านทานแบ่งแรงดัน 1k/2k</li>";
        h += "<li>บนมือถือ Android ใช้แอปแนว \"Bluetooth RC Controller\" (ส่งตัวอักษร F B L R S) รหัสจับคู่ 1234</li>";
      } else {
        h += "<li>เปิด Wi-Fi มือถือ ต่อเครือข่าย <b>ChangCAD-" + esc(p.c.veh) + "</b> รหัส 12345678 แล้วเปิดเว็บ 192.168.4.1</li>";
      }
      h += "<li>โค้ด Arduino: กด \"ส่งออกโค้ด\" ในหน้าชุดรถ แล้วอัปโหลดด้วย Arduino IDE (" +
           QString(esp ? "บอร์ด ESP32C3 Dev Module, แพ็กเกจ esp32 รุ่น 3.x" : "บอร์ด Arduino Nano") + ")</li>";
    }
    h += "<li>มอเตอร์หมุนกลับทาง: สลับสายมอเตอร์ตัวนั้น</li></ul>";
  }
  h += QString("<h3>%1. ขั้นตอนประกอบ</h3><ol>").arg(p.c.ctl > 0 ? 4 : 3);
  for (const QString& s : p.steps) h += "<li>" + esc(s) + "</li>";
  h += "</ol>";
  QStringList pr = problems(kit) + p.tips;
  if (!pr.isEmpty()) {
    h += "<h3>ข้อควรระวัง</h3><ul>";
    for (const QString& s : pr) h += "<li>" + esc(s) + "</li>";
    h += "</ul>";
  }
  h += "<p><i>ขนาดมอเตอร์ เซอร์โว และบอร์ดในแบบนี้เป็นขนาดทั่วไป — วัดของจริงก่อนพิมพ์ ถ้าต่างกันมากให้ปรับ \"ระยะเผื่อสวม\" หรือแก้ชิ้นยึด</i></p>";
  return h;
}

// ================================================================== Arduino code

QString sketchName(const Feature& kit) {
  Cfg c = cfgOf(kit);
  if (c.ctl < 2) return QString();
  return QString("changcad_%1_%2.ino").arg(c.veh, c.ctl == 2 ? "esp32" : "nano");
}

QString sketch(const Feature& kit) {
  Plan p = plan(kit);
  if (p.c.ctl < 2) return QString();
  const bool esp = p.c.ctl == 2;
  const int ns = p.servos.size();
  const bool tank = p.c.veh == "digger";  // two tracks: left and right motors
  QString s;
  s += "// " + vehicleName(p.c.veh) + " - ChangCAD kit, " + controlNames().value(p.c.ctl) + "\n";
  s += "// motors: " + p.motors.join(", ") + "\n";
  for (int i = 0; i < ns; ++i) s += QString("// servo %1: %2\n").arg(i + 1).arg(p.servos[i]);
  if (esp) {
    s += R"(// Board: ESP32C3 Dev Module (esp32 package 3.x). Phone: join Wi-Fi "ChangCAD-VEH" (12345678), open 192.168.4.1
#include <WiFi.h>
#include <WebServer.h>

const int M_A1 = 2, M_A2 = 3, M_B1 = 4, M_B2 = 5;
const int SERVO_PIN[] = {6, 7, 8, 10};
WebServer web(80);

void motor(int p1, int p2, int v) {  // v: -255..255
  v = constrain(v, -255, 255);
  ledcWrite(p1, v > 0 ? v : 0);
  ledcWrite(p2, v < 0 ? -v : 0);
}
void servoDeg(int i, int deg) {  // 50 Hz, 14 bit: 0.5..2.5 ms
  deg = constrain(deg, 0, 180);
  ledcWrite(SERVO_PIN[i], map(deg, 0, 180, 410, 2048));
}
)";
    s.replace("ChangCAD-VEH", "ChangCAD-" + p.c.veh);
  } else {
    s += R"(// Board: Arduino Nano. Bluetooth HC-05 on D2 (from its TX) and D4 (to its RX, through 1k/2k divider)
// Phone app: "Bluetooth RC Controller" style: F B L R G I H J S, 0..9 q = speed, W/w U/u V/v X/x = extras
#include <SoftwareSerial.h>
#include <Servo.h>

const int M_A1 = 5, M_A2 = 6, M_B1 = 3, M_B2 = 11;
const int SERVO_PIN[] = {7, 8, 12, A0};
SoftwareSerial bt(2, 4);
Servo sv[4];

void motor(int p1, int p2, int v) {  // v: -255..255
  v = constrain(v, -255, 255);
  analogWrite(p1, v > 0 ? v : 0);
  analogWrite(p2, v < 0 ? -v : 0);
}
void servoDeg(int i, int deg) { sv[i].write(constrain(deg, 0, 180)); }
)";
  }
  s += QString("\nconst int NSERVO = %1;\nint pos[4] = {90, 90, 90, 90};\nint speed = 200;\n").arg(ns);
  s += QString("const bool TANK = %1;\n").arg(tank ? "true" : "false");
  s += R"(
void drive(int fwd, int turn) {  // fwd, turn: -1, 0, 1
  int v = fwd * speed;
  if (TANK) {  // tracks: turn by running the sides apart
    motor(M_A1, M_A2, constrain(v - turn * speed, -255, 255));
    motor(M_B1, M_B2, constrain(v + turn * speed, -255, 255));
  } else {
    motor(M_A1, M_A2, v);
    motor(M_B1, M_B2, v);
    if (NSERVO > 0) { pos[0] = 90 + turn * 30; servoDeg(0, pos[0]); }  // servo 1 steers
  }
}
void nudge(int i, int d) {
  if (i >= NSERVO) return;
  pos[i] = constrain(pos[i] + d, 10, 170);
  servoDeg(i, pos[i]);
}
)";
  if (esp) {
    s += R"HTML(
const char PAGE[] PROGMEM = R"P(<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<style>body{font-family:sans-serif;text-align:center;background:#1d2530;color:#fff;user-select:none}
button{width:28vw;height:18vw;margin:1vw;font-size:6vw;border-radius:3vw;border:0;background:#3a7bd5;color:#fff}
.s{background:#e5484d}.x{background:#f39c12;width:20vw;font-size:4vw}</style></head><body><h3>ChangCAD</h3>
<div><button data-c=G>&#8598;</button><button data-c=F>&#9650;</button><button data-c=I>&#8599;</button></div>
<div><button data-c=L>&#9664;</button><button class=s data-c=S>&#9632;</button><button data-c=R>&#9654;</button></div>
<div><button data-c=H>&#8601;</button><button data-c=B>&#9660;</button><button data-c=J>&#8600;</button></div>
<div id=x></div>
<script>
const ex=[['1+','1-'],['2+','2-'],['3+','3-'],['4+','4-']].slice(TANKX,NSX);
const x=document.getElementById('x');ex.forEach((p,i)=>p.forEach(c=>{const b=document.createElement('button');b.className='x';
b.dataset.c=c;b.textContent='ข้อ '+(i+1+TANKX)+(c[1]=='+'?' ขึ้น':' ลง');x.appendChild(b);}));
let t=null;function send(c){fetch('/c?k='+encodeURIComponent(c));}
document.querySelectorAll('button').forEach(b=>{const c=b.dataset.c;
b.ontouchstart=b.onmousedown=e=>{e.preventDefault();send(c);if(c.length==2){t=setInterval(()=>send(c),120);}};
b.ontouchend=b.onmouseup=e=>{e.preventDefault();clearInterval(t);if(c.length==1)send('S');};});
</script></body></html>)P";

void handle() {
  String k = web.arg("k");
  if (k.length() == 2) nudge(k[0] - '1', k[1] == '+' ? 6 : -6);
  else command(k.length() ? k[0] : 'S');
  web.send(200, "text/plain", "ok");
}
)HTML";
    s.replace("TANKX", tank ? "0" : "1");
    s.replace("NSX", QString::number(ns));
  }
  s += R"(
void command(char c) {
  switch (c) {
    case 'F': drive(1, 0); break;
    case 'B': drive(-1, 0); break;
    case 'L': drive(0, 1); break;
    case 'R': drive(0, -1); break;
    case 'G': drive(1, 1); break;
    case 'I': drive(1, -1); break;
    case 'H': drive(-1, 1); break;
    case 'J': drive(-1, -1); break;
    case 'S': drive(0, 0); break;
    case 'q': speed = 255; break;
    case 'W': nudge(TANK ? 0 : 1, 6); break;
    case 'w': nudge(TANK ? 0 : 1, -6); break;
    case 'U': nudge(TANK ? 1 : 2, 6); break;
    case 'u': nudge(TANK ? 1 : 2, -6); break;
    case 'V': nudge(TANK ? 2 : 3, 6); break;
    case 'v': nudge(TANK ? 2 : 3, -6); break;
    case 'X': nudge(TANK ? 3 : 1, 6); break;
    case 'x': nudge(TANK ? 3 : 1, -6); break;
    default:
      if (c >= '0' && c <= '9') speed = map(c - '0', 0, 9, 90, 240);
  }
}
)";
  if (esp) {
    s += R"(
void setup() {
  const int mp[] = {M_A1, M_A2, M_B1, M_B2};
  for (int i = 0; i < 4; i++) ledcAttach(mp[i], 1000, 8);
  for (int i = 0; i < NSERVO; i++) { ledcAttach(SERVO_PIN[i], 50, 14); servoDeg(i, 90); }
  drive(0, 0);
  WiFi.softAP("ChangCAD-VEH", "12345678");
  web.on("/", [] { web.send_P(200, "text/html", PAGE); });
  web.on("/c", handle);
  web.begin();
}

void loop() { web.handleClient(); }
)";
    s.replace("ChangCAD-VEH", "ChangCAD-" + p.c.veh);
    // command() is used before it is defined in the page handler
    s.replace("void handle() {", "void command(char c);\nvoid handle() {");
  } else {
    s += R"(
void setup() {
  const int mp[] = {M_A1, M_A2, M_B1, M_B2};
  for (int i = 0; i < 4; i++) pinMode(mp[i], OUTPUT);
  for (int i = 0; i < NSERVO; i++) { sv[i].attach(SERVO_PIN[i]); servoDeg(i, 90); }
  drive(0, 0);
  bt.begin(9600);
}

unsigned long last = 0;
void loop() {
  if (bt.available()) {
    command(bt.read());
    last = millis();
  }
  if (millis() - last > 1500) drive(0, 0);  // lost the phone: stop
}
)";
  }
  return s;
}

}  // namespace Kit
