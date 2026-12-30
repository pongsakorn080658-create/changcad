// ChangCAD - parametric model implementation (OpenCascade).
#include "Model.h"
#include "Workshop.h"
#include "ToyKit.h"

#include <QElapsedTimer>
#include "Kits.h"
#include "Alu.h"
#include "Plan.h"

#include <QDataStream>
#include <QIODevice>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSet>
#include <QLineF>
#include <QtMath>
#include <gp_Quaternion.hxx>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>
#include <TopLoc_Location.hxx>

#include <sstream>

// ---------------------------------------------------------------- Plane3
gp_Pnt Plane3::at(double u, double v) const {
  gp_Dir yy = y();
  return gp_Pnt(o.X() + x.X() * u + yy.X() * v, o.Y() + x.Y() * u + yy.Y() * v, o.Z() + x.Z() * u + yy.Z() * v);
}
QPointF Plane3::uv(const gp_Pnt& p) const {
  gp_Vec d(o, p);
  return QPointF(d.Dot(gp_Vec(x)), d.Dot(gp_Vec(y())));
}

// ---------------------------------------------------------------- helpers
static QString num(double v) {
  QString s = QString::number(v, 'f', 2);
  while (s.contains('.') && (s.endsWith('0') || s.endsWith('.'))) s.chop(1);
  return s == "-0" ? "0" : s;
}

static double volumeOf(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}

static TopoDS_Shape fixSolid(TopoDS_Shape s) {
  if (!s.IsNull() && volumeOf(s) < 0) s.Reverse();
  return s;
}

static TopoDS_Shape unify(const TopoDS_Shape& s) {
  try {
    ShapeUpgrade_UnifySameDomain u(s, Standard_True, Standard_True, Standard_False);
    u.Build();
    if (!u.Shape().IsNull()) return u.Shape();
  } catch (...) {
  }
  return s;
}

static double diag(const TopoDS_Shape& s) {
  Bnd_Box b;
  BRepBndLib::Add(s, b);
  if (b.IsVoid()) return 100;
  return std::sqrt(b.SquareExtent());
}

static TopoDS_Face makeFace(const Plane3& pl, const TopoDS_Wire& w) {
  BRepBuilderAPI_MakeFace mf(gp_Pln(pl.ax3()), w, Standard_True);
  if (!mf.IsDone()) return TopoDS_Face();
  ShapeFix_Face fix(mf.Face());
  fix.FixOrientation();
  fix.Perform();
  return fix.Face();
}

static TopoDS_Wire polyWire(const Plane3& pl, const QVector<QPointF>& p) {
  BRepBuilderAPI_MakePolygon mp;
  for (const QPointF& q : p) mp.Add(pl.at(q.x(), q.y()));
  mp.Close();
  return mp.IsDone() ? mp.Wire() : TopoDS_Wire();
}

static TopoDS_Edge arcEdge(const Plane3& pl, double cx, double cy, double r, double a0, double a1) {
  gp_Ax2 ax(pl.at(cx, cy), pl.n, pl.x);
  gp_Circ c(ax, r);
  if (a1 - a0 >= 2 * M_PI - 1e-9) return BRepBuilderAPI_MakeEdge(c).Edge();
  return BRepBuilderAPI_MakeEdge(c, a0, a1).Edge();
}

static TopoDS_Wire shapeWire(const Plane3& pl, const SkShape& s) {
  if (s.t == "rect") {
    double x = s.v[0], y = s.v[1], w = s.v[2], h = s.v[3], r = s.v[4];
    if (w < 0) { x += w; w = -w; }
    if (h < 0) { y += h; h = -h; }
    if (w < 1e-6 || h < 1e-6) return TopoDS_Wire();
    r = std::min(r, std::min(w, h) / 2 - 1e-4);
    if (r <= 1e-4) return polyWire(pl, {{x, y}, {x + w, y}, {x + w, y + h}, {x, y + h}});
    BRepBuilderAPI_MakeWire mw;
    auto L = [&](double x0, double y0, double x1, double y1) {
      mw.Add(BRepBuilderAPI_MakeEdge(pl.at(x0, y0), pl.at(x1, y1)).Edge());
    };
    L(x + r, y, x + w - r, y);
    mw.Add(arcEdge(pl, x + w - r, y + r, r, -M_PI / 2, 0));
    L(x + w, y + r, x + w, y + h - r);
    mw.Add(arcEdge(pl, x + w - r, y + h - r, r, 0, M_PI / 2));
    L(x + w - r, y + h, x + r, y + h);
    mw.Add(arcEdge(pl, x + r, y + h - r, r, M_PI / 2, M_PI));
    L(x, y + h - r, x, y + r);
    mw.Add(arcEdge(pl, x + r, y + r, r, M_PI, 1.5 * M_PI));
    return mw.IsDone() ? mw.Wire() : TopoDS_Wire();
  }
  if (s.t == "circle") {
    if (s.v[2] < 1e-6) return TopoDS_Wire();
    return BRepBuilderAPI_MakeWire(arcEdge(pl, s.v[0], s.v[1], s.v[2], 0, 2 * M_PI)).Wire();
  }
  if (s.t == "poly") {
    int n = std::max(3, int(s.v[3]));
    if (s.v[2] < 1e-6) return TopoDS_Wire();
    QVector<QPointF> p;
    for (int i = 0; i < n; ++i) {
      double a = s.v[4] + 2 * M_PI * i / n;
      p.push_back({s.v[0] + s.v[2] * std::cos(a), s.v[1] + s.v[2] * std::sin(a)});
    }
    return polyWire(pl, p);
  }
  if (s.t == "path") {
    BRepBuilderAPI_MakeWire mw;
    for (const Seg& g : s.segs) {
      if (g.t == 'L') {
        gp_Pnt a = pl.at(g.a[0], g.a[1]), b = pl.at(g.a[2], g.a[3]);
        if (a.Distance(b) < 1e-7) continue;
        mw.Add(BRepBuilderAPI_MakeEdge(a, b).Edge());
      } else {
        mw.Add(arcEdge(pl, g.a[0], g.a[1], g.a[2], g.a[3], g.a[4]));
      }
    }
    if (!mw.IsDone()) return TopoDS_Wire();
    TopoDS_Wire w = mw.Wire();
    return w.Closed() || BRep_Tool::IsClosed(w) ? w : TopoDS_Wire();
  }
  return TopoDS_Wire();
}

TopoDS_Wire Model::skWire(const Plane3& pl, const SkShape& s) { return shapeWire(pl, s); }
TopoDS_Face Model::planeFace(const Plane3& pl, const TopoDS_Wire& w) { return makeFace(pl, w); }
TopoDS_Shape Model::unified(const TopoDS_Shape& s) { return unify(s); }

// Spur gear outline with true involute flanks (one smooth B-spline per flank).
static TopoDS_Face gearFace(const Plane3& pl, int z, double m, double pa) {
  const double D2R = M_PI / 180;
  double rp = m * z / 2, rb = rp * std::cos(pa * D2R), ra = rp + m, rf = std::max(rp - 1.25 * m, m * 0.6);
  double beta = M_PI / (2 * z) + std::tan(pa * D2R) - pa * D2R;
  double ta = std::sqrt(std::max(0.0, std::pow(ra / rb, 2) - 1)), t0 = rf > rb ? std::sqrt(std::pow(rf / rb, 2) - 1) : 0;
  const int N = 12;
  QVector<QPair<double, double>> fl;
  for (int i = 0; i <= N; ++i) {
    double t = t0 + (ta - t0) * i / N;
    fl.push_back({rb * std::sqrt(1 + t * t), t - std::atan(t)});
  }
  double tipHalf = beta - fl[N].second;
  if (tipHalf <= 1e-6) return TopoDS_Face();
  auto P = [&](double r, double a) { return pl.at(r * std::cos(a), r * std::sin(a)); };
  auto flank = [&](double c, int sign) {
    Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, N + 1);
    for (int i = 0; i <= N; ++i) {
      double a = sign < 0 ? c - beta + fl[i].second : c + beta - fl[i].second;
      pts->SetValue(i + 1, P(fl[i].first, a));
    }
    GeomAPI_Interpolate in(pts, Standard_False, 1e-7);
    in.Perform();
    return BRepBuilderAPI_MakeEdge(in.Curve()).Edge();
  };
  BRepBuilderAPI_MakeWire mw;
  for (int k = 0; k < z; ++k) {
    double c = 2 * M_PI * k / z;
    double aL = c - beta + fl[0].second, aR = c + beta - fl[0].second;
    if (rf < rb - 1e-9) mw.Add(BRepBuilderAPI_MakeEdge(P(rf, aL), P(rb, aL)).Edge());
    mw.Add(flank(c, -1));
    mw.Add(arcEdge(pl, 0, 0, ra, c - tipHalf, c + tipHalf));
    mw.Add(flank(c, 1));
    if (rf < rb - 1e-9) mw.Add(BRepBuilderAPI_MakeEdge(P(rb, aR), P(rf, aR)).Edge());
    double next = c + 2 * M_PI / z - beta + fl[0].second;
    mw.Add(arcEdge(pl, 0, 0, std::min(rf, rb), aR, next));
    if (!mw.IsDone()) return TopoDS_Face();
  }
  if (!mw.IsDone()) return TopoDS_Face();
  return makeFace(pl, mw.Wire());
}

// Edges for display (also for open paths)
TopoDS_Shape Model::sketchShape(const Feature& f) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const SkShape& s : f.shapes) {
    if (s.t == "path") {
      for (const Seg& g : s.segs) {
        try {
          if (g.t == 'L') {
            gp_Pnt p0 = f.pl.at(g.a[0], g.a[1]), p1 = f.pl.at(g.a[2], g.a[3]);
            if (p0.Distance(p1) > 1e-7) b.Add(c, BRepBuilderAPI_MakeEdge(p0, p1).Edge());
          } else {
            b.Add(c, arcEdge(f.pl, g.a[0], g.a[1], g.a[2], g.a[3], g.a[4]));
          }
        } catch (...) {
        }
      }
      continue;
    }
    TopoDS_Wire w = shapeWire(f.pl, s);
    if (!w.IsNull()) b.Add(c, w);
  }
  return c;
}

QVector<TopoDS_Face> Model::sketchRegions(const Feature& f) {
  QVector<TopoDS_Face> faces;
  for (const SkShape& s : f.shapes) {
    TopoDS_Wire w = shapeWire(f.pl, s);
    if (w.IsNull()) continue;
    TopoDS_Face fc = makeFace(f.pl, w);
    if (!fc.IsNull()) faces.push_back(fc);
  }
  if (faces.size() <= 1) return faces;
  // Split overlapping shapes into separate regions (like drawing a circle inside a rectangle).
  BRepAlgoAPI_BuilderAlgo gf;
  TopTools_ListOfShape args;
  for (const TopoDS_Face& fc : faces) args.Append(fc);
  gf.SetArguments(args);
  gf.Build();
  if (gf.HasErrors()) return faces;
  QVector<TopoDS_Face> out;
  TopTools_IndexedMapOfShape map;
  TopExp::MapShapes(gf.Shape(), TopAbs_FACE, map);
  for (int i = 1; i <= map.Extent(); ++i) out.push_back(TopoDS::Face(map(i)));
  return out;
}

gp_Dir Model::faceNormal(const TopoDS_Face& f) {
  Standard_Real u0, u1, v0, v1;
  BRepTools::UVBounds(f, u0, u1, v0, v1);
  BRepGProp_Face gf(f);
  gp_Pnt p;
  gp_Vec n;
  gf.Normal((u0 + u1) / 2, (v0 + v1) / 2, p, n);
  if (n.Magnitude() < 1e-12) return gp_Dir(0, 0, 1);
  return gp_Dir(n);
}

bool Model::facePlane(const TopoDS_Face& f, Plane3& out) {
  BRepAdaptor_Surface s(f);
  if (s.GetType() != GeomAbs_Plane) return false;
  gp_Pln pln = s.Plane();
  gp_Dir n = faceNormal(f);
  gp_Pnt p0 = pln.Location();
  // origin = world origin projected onto the plane, so typed coordinates line up with the world axes
  double d = gp_Vec(n).Dot(gp_Vec(p0.XYZ()));
  out.o = gp_Pnt(n.XYZ() * d);
  out.n = n;
  if (std::abs(n.Z()) > 0.9) {
    gp_Vec xv(1, 0, 0);
    xv -= gp_Vec(n) * xv.Dot(gp_Vec(n));
    out.x = gp_Dir(xv);
  } else {
    out.x = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(n)));
  }
  return true;
}

FaceRef Model::faceRef(const TopoDS_Face& f) {
  FaceRef r;
  GProp_GProps g;
  BRepGProp::SurfaceProperties(f, g);
  r.c = g.CentreOfMass();
  r.area = g.Mass();
  r.n = faceNormal(f);
  return r;
}

EdgeRef Model::edgeRef(const TopoDS_Edge& e) {
  EdgeRef r;
  BRepAdaptor_Curve c(e);
  double t = (c.FirstParameter() + c.LastParameter()) / 2;
  gp_Vec d;
  c.D1(t, r.p, d);
  r.t = d.Magnitude() > 1e-12 ? gp_Dir(d) : gp_Dir(1, 0, 0);
  try {
    r.len = GCPnts_AbscissaPoint::Length(c);
  } catch (...) {
    r.len = 0;
  }
  return r;
}

TopoDS_Face Model::resolveFace(const TopoDS_Shape& s, const FaceRef& r) {
  TopoDS_Face best;
  double bs = 1e300;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    TopoDS_Face f = TopoDS::Face(ex.Current());
    FaceRef q = faceRef(f);
    double dot = q.n.Dot(r.n);
    if (dot < 0.9) continue;
    double score = q.c.Distance(r.c) + 20 * (1 - dot) + 0.05 * std::sqrt(std::abs(q.area - r.area));
    if (score < bs) { bs = score; best = f; }
  }
  return best;
}

TopoDS_Edge Model::resolveEdge(const TopoDS_Shape& s, const EdgeRef& r) {
  TopoDS_Edge best;
  double bs = 1e300;
  TopTools_IndexedMapOfShape map;
  TopExp::MapShapes(s, TopAbs_EDGE, map);
  for (int i = 1; i <= map.Extent(); ++i) {
    TopoDS_Edge e = TopoDS::Edge(map(i));
    if (BRep_Tool::Degenerated(e)) continue;
    EdgeRef q = edgeRef(e);
    double score = q.p.Distance(r.p) + 10 * (1 - std::abs(q.t.Dot(r.t))) + 0.05 * std::abs(q.len - r.len);
    if (score < bs) { bs = score; best = e; }
  }
  return best;
}

QVector<QPointF> Model::gearProfile(int z, double m, double pa) {
  const double D2R = M_PI / 180;
  double rp = m * z / 2, rb = rp * std::cos(pa * D2R), ra = rp + m, rf = std::max(rp - 1.25 * m, m * 0.6);
  double beta = M_PI / (2 * z) + std::tan(pa * D2R) - pa * D2R;
  double ta = std::sqrt(std::max(0.0, std::pow(ra / rb, 2) - 1)), t0 = rf > rb ? std::sqrt(std::pow(rf / rb, 2) - 1) : 0;
  const int N = 8;
  QVector<QPair<double, double>> fl;
  for (int i = 0; i <= N; ++i) {
    double t = t0 + (ta - t0) * i / N;
    fl.push_back({rb * std::sqrt(1 + t * t), t - std::atan(t)});
  }
  QVector<QPointF> pts;
  auto P = [&](double r, double a) {
    QPointF q(r * std::cos(a), r * std::sin(a));
    if (pts.isEmpty() || QLineF(pts.last(), q).length() > 1e-6) pts.push_back(q);
  };
  double half = std::max(0.0, beta - fl[N].second);
  for (int k = 0; k < z; ++k) {
    double c = 2 * M_PI * k / z;
    if (rf < rb) P(rf, c - beta);
    for (auto& q : fl) P(q.first, c - beta + q.second);
    if (half > 0) { P(ra, c - half / 3); P(ra, c + half / 3); }
    for (int i = N; i >= 0; --i) P(fl[i].first, c + beta - fl[i].second);
    if (rf < rb) P(rf, c + beta);
    double a0 = c + beta - fl[0].second, a1 = c + 2 * M_PI / z - beta + fl[0].second;
    for (int j = 1; j <= 2; ++j) P(rf, a0 + (a1 - a0) * j / 3);
  }
  if (pts.size() > 2 && QLineF(pts.first(), pts.last()).length() < 1e-6) pts.pop_back();
  return pts;
}

QString Model::shapeToText(const TopoDS_Shape& s) {
  std::ostringstream os;
  BRepTools::Write(s, os);
  return QString::fromStdString(os.str());
}

TopoDS_Shape Model::textToShape(const QString& t) {
  std::istringstream is(t.toStdString());
  TopoDS_Shape s;
  BRep_Builder b;
  BRepTools::Read(s, is, b);
  return s;
}

QString Model::featureTitle(const Feature& f) {
  switch (f.type) {
    case FT::Sketch: {
      if (f.shapes.size() == 1) {
        const SkShape& s = f.shapes[0];
        if (s.t == "rect") return QString("ร่างสี่เหลี่ยม %1 × %2").arg(num(std::abs(s.v[2])), num(std::abs(s.v[3])));
        if (s.t == "circle") return QString("ร่างวงกลม Ø%1").arg(num(s.v[2] * 2));
        if (s.t == "poly") return QString("ร่าง %1 เหลี่ยม").arg(int(s.v[3]));
        return "ร่างเส้น";
      }
      return QString("ภาพร่าง %1 รูป").arg(f.shapes.size());
    }
    case FT::Extrude:
      if (f.mode == M_CUT || (f.mode == M_AUTO && f.dist < 0)) return QString("ดันเข้า %1").arg(num(std::abs(f.dist)));
      return QString("ดึง %1").arg(num(f.dist));
    case FT::Revolve: return QString("กลึง %1°").arg(num(f.angle));
    case FT::Fillet: return QString("มน R%1 × %2").arg(num(f.r)).arg(f.edges.size());
    case FT::Chamfer: return QString("ลบเหลี่ยม %1 × %2").arg(num(f.r)).arg(f.edges.size());
    case FT::Shell: return QString("เปลือกบาง %1").arg(num(f.r));
    case FT::Hole: return f.depth > 0 ? QString("รู Ø%1 ลึก %2").arg(num(f.dia), num(f.depth)) : QString("รู Ø%1 ทะลุ").arg(num(f.dia));
    case FT::Import: return f.name.isEmpty() ? QString("ชิ้นนำเข้า") : f.name;
    case FT::Gear: return QString("เฟือง %1 ฟัน m%2").arg(f.z).arg(num(f.m));
    case FT::Brick: return QString("ตัวต่อ %1×%2").arg(f.nx).arg(f.ny);
    case FT::Wall: return QString("ผนัง หนา %1 สูง %2").arg(num(f.th), num(f.h));
    case FT::Member: {
      QString k = f.s("kind");
      QString what = k == "reinf" ? "เหล็กเสริม" : k == "column" ? "เสา" : k == "tiecol" ? "เสาเอ็น" : k == "beam" ? "คาน" : k == "steel" ? "เหล็ก" : k == "alu" ? "อลูมิเนียม" : "ท่อน";
      return QString("%1 %2").arg(what, f.s("sec"));
    }
    case FT::Plate: return QString("แผ่นเหล็ก %1×%2×%3").arg(num(f.p("w", 300)), num(f.p("h", 300)), num(f.p("t", 12)));
    case FT::Weld: return "เชื่อมต่อชิ้น";
    case FT::Slab: return QString("พื้น หนา %1").arg(num(f.th));
    case FT::Drop: return QString("ดรอปพื้น %1").arg(num(f.p("d", 50)));
    case FT::Stair: {
      static const char* k[] = {"บันไดตรง", "บันไดหักฉาก", "บันไดตัวยู", "บันไดวน"};
      return QString("%1 สูง %2").arg(k[std::clamp(int(f.p("kind")), 0, 3)], num(f.p("H", 3000)));
    }
    case FT::Opening: return QString("%1 %2×%3").arg(Build::openingKinds().value(int(f.p("kind"))), num(f.p("w", 900)), num(f.p("h", 2000)));
    case FT::Clad: return QString("หุ้มคอมโพสิต %1 มม.").arg(num(f.p("t", 4)));
    case FT::Corner: {
      const int k = Alu::cornerKindIndex(f.s("kind", "miter"));
      return k == 1 ? QString("ต่อมุมชนฉาก") : k == 2 ? QString("ต่อมุมบากตามรูป") : QString("ต่อมุม 45°");
    }
    case FT::Curtain: return f.p("sys") > 0.5 ? "ผนังกระจกยูนิไทซ์" : "ผนังกระจก (สติ๊ก)";
    case FT::Roof: return QString("หลังคา%1 ลาด %2°").arg(f.p("kind") > 0.5 ? "เพิงหมาแหงน" : "จั่ว", num(f.p("sl", 15)));
    case FT::Gutter: return QString("รางน้ำเหล็ก %1×%2").arg(num(f.p("gw", 150)), num(f.p("gd", 150)));
    case FT::Panel:
      if (f.S.contains("sec")) return QString("%1ตามหน้าตัด ยาว %2").arg(f.s("kind") == "sheet" ? "แผ่นชีท" : "แผ่นคอมโพสิต", num(f.p("len", 3000)));
      return QString("%1 %2×%3").arg(f.s("kind") == "sheet" ? "แผ่นชีท" : "แผ่นคอมโพสิต", num(f.p("w", 600)), num(f.p("h", 1200)));
    case FT::Cut: {
      if (f.s("kind") == "line" && f.p3.size() >= 2) {
        QPointF a = f.pl.uv(f.p3[0]), b = f.pl.uv(f.p3[1]);
        double ang = std::fmod(std::atan2(b.y() - a.y(), b.x() - a.x()) * 180 / M_PI + 360, 180);
        QString t = QString("ตัดแนวเส้น %1°").arg(num(ang));
        if (std::abs(f.p("bevel")) > 1e-9) t += QString(" เอียง %1°").arg(num(f.p("bevel")));
        return t;
      }
      const double dep = f.p("depth");
      const QString how = dep > 0 ? QString(" ลึก %1").arg(num(dep)) : QString(" ทะลุ");
      if (f.shapes.size() == 1 && f.shapes[0].t == "circle") return QString("เจาะรู Ø%1").arg(num(f.shapes[0].v[2] * 2)) + how;
      if (f.shapes.size() == 1 && f.shapes[0].t == "rect")
        return QString("ตัดช่อง %1×%2").arg(num(std::abs(f.shapes[0].v[2])), num(std::abs(f.shapes[0].v[3]))) + how;
      return "ตัดเจาะ" + how;
    }
    case FT::Move:
    case FT::Copy: {
      const bool mirror = f.trsf.IsNegative();
      const bool turn = !mirror && std::abs(f.trsf.GetRotation().GetRotationAngle()) > 1e-9;
      QString w = mirror ? "สะท้อน" : turn ? QString("หมุน %1°").arg(num(f.trsf.GetRotation().GetRotationAngle() * 180 / M_PI)) : "ย้าย";
      if (f.type == FT::Copy) w = mirror || turn ? w + " (ชิ้นใหม่)" : "คัดลอก";
      return w;
    }
    case FT::Boolean: {
      QString op = f.s("op", "union");
      return op == "subtract" ? "ตัดเนื้อ (Subtract)" : op == "intersect" ? "ส่วนซ้อนทับ (Intersect)" : "รวมเนื้อ (Union)";
    }
    case FT::Pattern: {
      QString k = f.s("kind", "linear");
      QString what = k == "circular" ? "ทำซ้ำรอบวง" : k == "helical" ? "ทำซ้ำเกลียว" : "ทำซ้ำแนวแกน";
      return QString("%1 ×%2").arg(what).arg(qRound(f.p("n", 4)));
    }
    case FT::Part: {
      static const QMap<QString, const char*> pn{
          {"shaft", "เพลา"}, {"bolt", "น็อต"}, {"bearing", "ลูกปืน"}, {"spring", "สปริง"},
          {"handle", "หูจับ"}, {"lid", "ฝา"}, {"text", "ป้ายอักษร"}, {"loft", "ผิวโค้ง (Loft)"},
          {"divider", "กล่องแบ่งช่อง"}, {"wheel", "ล้อ+เพลา"}, {"joint", "ข้อต่อบานพับ"},
          {"snap", "สแนปล็อก"}, {"pip", "ข้อต่อขยับในชิ้นเดียว"}, {"angle", "เหล็กฉากยึด"}, {"ball", "ลูกบอล"}, {"grille", "ตะแกรง"}};
      if (f.s("kind") == "rc") return f.s("title", "ชิ้นรถของเล่น");
      return QString::fromUtf8(pn.value(f.s("kind"), "ชิ้นส่วนสำเร็จรูป"));
    }
  }
  return f.name;
}

// ---------------------------------------------------------------- model
Feature* Model::feat(int id) {
  for (Feature& f : feats) if (f.id == id) return &f;
  return nullptr;
}
const Feature* Model::feat(int id) const {
  for (const Feature& f : feats) if (f.id == id) return &f;
  return nullptr;
}
Body* Model::body(int id) {
  for (Body& b : bodies) if (b.id == id) return &b;
  return nullptr;
}
int Model::indexOf(int fid) const {
  for (int i = 0; i < feats.size(); ++i) if (feats[i].id == fid) return i;
  return -1;
}
int Model::addBody(const QString& name, const QString& mat) {
  Body b;
  b.id = newId();
  b.name = name;
  b.mat = mat;
  bodies.push_back(b);
  return b.id;
}
PlanRef* Model::plan(int id) {
  for (PlanRef& p : plans) if (p.id == id) return &p;
  return nullptr;
}
QPointF Model::planBase(const PlanRef& r) const { return r.based ? QPointF(r.bx, r.by) : QPointF(planOx, planOy); }

Plane3 Model::planPlane(const PlanRef& r) const {
  const double a = r.ang * M_PI / 180;
  Plane3 p;
  p.o = gp_Pnt(r.ox, r.oy, r.z);
  p.x = gp_Dir(std::cos(a), std::sin(a), 0);
  // standing: the drawing's y goes up, it faces the side its x runs left to right on
  p.n = r.kind == 1 ? gp_Dir(std::sin(a), -std::cos(a), 0) : gp_Dir(0, 0, 1);
  return p;
}

gp_Trsf Model::planPlace(const PlanRef& r) const {
  const Plane3 p = planPlane(r);
  const gp_Dir X = p.x, Y = p.y(), N = p.n;
  gp_Trsf t;
  t.SetValues(X.X(), Y.X(), N.X(), p.o.X(), X.Y(), Y.Y(), N.Y(), p.o.Y(), X.Z(), Y.Z(), N.Z(), p.o.Z());
  return t;
}

gp_Pnt Model::planToWorld(const PlanRef& r, const QPointF& q) const {
  const QPointF b = planBase(r);
  return gp_Pnt(q.x() - b.x(), q.y() - b.y(), 0).Transformed(planPlace(r));
}

QPointF Model::worldToPlan(const PlanRef& r, const gp_Pnt& w) const {
  const QPointF b = planBase(r);
  const gp_Pnt l = w.Transformed(planPlace(r).Inverted());
  return QPointF(l.X() + b.x(), l.Y() + b.y());
}

PlanData* Model::planData(int id) const {
  auto it = planStore.find(id);
  return it == planStore.end() || !it.value() ? nullptr : it.value()->data.get();
}
const ProfileDef* Model::profile(const QString& name) const {
  for (const ProfileDef& p : profiles) if (p.name == name) return &p;
  return nullptr;
}

int Model::freezeCopies(const QVector<int>& copyFeats) {
  int n = 0;
  for (int fid : copyFeats) {
    Feature* f = feat(fid);
    if (!f || f->type != FT::Copy || !shape.contains(f->body) || shape[f->body].IsNull()) continue;
    f->type = FT::Import;
    f->data = shapeToText(shape[f->body]);
    f->S["copyOf"] = QString::number(f->src);
    f->mode = M_NEW;
    f->src = 0;
    f->trsf = gp_Trsf();
    ++n;
  }
  return n;
}

void Model::deleteBody(int id) {
  // copies of this part keep their shape: turn them into plain imported parts first
  for (Feature& f : feats) {
    if (f.type == FT::Copy && f.src == id && shape.contains(f.body)) {
      f.type = FT::Import;
      f.data = shapeToText(shape[f.body]);
      f.mode = M_NEW;
      f.src = 0;
    }
    if (id && int(f.p("supportBody")) == id) f.P.remove("supportBody");  // freeze dependent plates and walls in place
    if ((f.type == FT::Weld || f.type == FT::Boolean) && f.src == id) f.src = 0;
    if (f.body2 == id) f.body2 = 0;  // e.g. delete the glass of a curtain wall: the frame stays
    if (f.body3 == id) f.body3 = 0;
  }
  QSet<int> sketchesUsed;  // sketches the removed steps were made from
  for (int i = feats.size() - 1; i >= 0; --i) {
    const Feature& f = feats[i];
    bool mine = f.body == id && f.type != FT::Sketch;
    if (f.type == FT::Weld && f.src == 0) mine = true;
    // a joint (cleats, screws) of this part with another one goes too
    if (f.type == FT::Corner && (int(f.p("a")) == id || int(f.p("b")) == id)) mine = true;
    if (mine) {
      if ((f.type == FT::Extrude || f.type == FT::Revolve) && !f.fromFace && f.sketch) sketchesUsed.insert(f.sketch);
      feats.remove(i);
    }
  }
  // the drawing the part was pulled up from goes with it (unless another step still uses it),
  // and so do drawings made on the part's faces
  for (int i = feats.size() - 1; i >= 0; --i) {
    const Feature& f = feats[i];
    if (f.type != FT::Sketch) continue;
    bool drop = f.host == id;
    if (!drop && sketchesUsed.contains(f.id)) {
      drop = true;
      for (const Feature& g : feats)
        if ((g.type == FT::Extrude || g.type == FT::Revolve) && !g.fromFace && g.sketch == f.id) drop = false;
    }
    if (drop) feats.remove(i);
  }
  for (int i = joints.size() - 1; i >= 0; --i)
    if (joints[i].body == id || joints[i].base == id) joints.remove(i);
}

void Model::clear() {
  feats.clear();
  bodies.clear();
  joints.clear();
  profiles.clear();
  plans.clear();
  dims.clear();
  planOx = planOy = 0;
  planOrigin = false;
  hiddenLayers.clear();
  envelope.clear();
  tags.clear();
  nextId = 1;
  stopAt = -1;
  shape.clear();
  regions.clear();
  sketchEdges.clear();
  usedSketch.clear();
  bodyOwner.clear();
}

// ---------------------------------------------------------------- assembly
Joint* Model::joint(int id) {
  for (Joint& j : joints)
    if (j.id == id) return &j;
  return nullptr;
}
Joint* Model::jointOf(int bodyId) {
  for (Joint& j : joints)
    if (j.body == bodyId) return &j;
  return nullptr;
}
const Joint* Model::jointOf(int bodyId) const {
  for (const Joint& j : joints)
    if (j.body == bodyId) return &j;
  return nullptr;
}

double Model::jointValue(const Joint& j, double t, int depth) const {
  if (depth > 16 || j.type == Joint::Fixed) return 0;
  if (j.follow) {
    for (const Joint& f : joints)
      if (f.id == j.follow && f.id != j.id) return j.ratio * jointValue(f, t, depth + 1);
  }
  if (!j.drive) return 0;
  if (j.type == Joint::Revolute) {
    const double phi = j.speed * 2 * M_PI / 60.0 * t;
    if (j.swingLo == 0 && j.swingHi == 0) return phi;
    // back and forth between the two angles (steering, an excavator boom): speed = swings a minute
    const double sn = std::sin(phi);
    return (sn >= 0 ? j.swingHi * sn : -j.swingLo * sn) * M_PI / 180.0;
  }
  // sliding: smooth back and forth over the stroke at the given average speed
  double s = std::max(1e-6, std::abs(j.stroke));
  double period = 2 * s / std::max(1e-6, std::abs(j.speed));
  return (j.stroke >= 0 ? 1 : -1) * s * 0.5 * (1 - std::cos(2 * M_PI * t / period));
}

gp_Trsf Model::motion(int bodyId, double t, int depth) const {
  const Joint* j = jointOf(bodyId);
  if (!j || depth > 16) return gp_Trsf();
  gp_Trsf base;
  if (j->base && j->base != bodyId) base = motion(j->base, t, depth + 1);
  gp_Trsf own;
  double v = jointValue(*j, t);
  if (j->type == Joint::Revolute) own.SetRotation(gp_Ax1(j->o, j->d), v);
  else if (j->type == Joint::Slider) own.SetTranslation(gp_Vec(j->d) * v);
  return base * own;
}

gp_Trsf Model::placed(int bodyId, double t) const {
  for (const Body& b : bodies)
    if (b.id == bodyId) return motion(bodyId, t) * b.place;
  return gp_Trsf();
}

bool Model::dependsOn(int bodyId, int ancestor) const {
  int cur = bodyId;
  for (int guard = 0; guard < 64; ++guard) {
    const Joint* j = jointOf(cur);
    if (!j || !j->base) return false;
    if (j->base == ancestor) return true;
    cur = j->base;
  }
  return false;
}

void Model::moveBody(int bodyId, const gp_Trsf& delta) {
  for (Body& b : bodies) {
    if (b.id != bodyId && !dependsOn(b.id, bodyId)) continue;
    b.place = delta * b.place;
    if (Joint* j = jointOf(b.id)) {
      j->o.Transform(delta);
      j->d.Transform(delta);
    }
  }
}

void Model::pruneJoints() {
  QSet<int> ids;
  for (const Body& b : bodies) ids.insert(b.id);
  QVector<Joint> keep;
  for (Joint j : joints) {
    if (!ids.contains(j.body)) continue;
    if (j.base && !ids.contains(j.base)) j.base = 0;
    keep.push_back(j);
  }
  QSet<int> jids;
  for (const Joint& j : keep) jids.insert(j.id);
  for (Joint& j : keep)
    if (j.follow && !jids.contains(j.follow)) j.follow = 0;
  joints = keep;
}

int Model::gearTeeth(int bodyId, double* module) const {
  for (const Feature& f : feats)
    if (f.type == FT::Gear && f.body == bodyId && !f.off) {
      if (module) *module = f.m;
      return f.z;
    }
  return 0;
}

TopoDS_Shape Model::placedShape(int bodyId) const {
  if (!shape.contains(bodyId)) return TopoDS_Shape();
  return shape[bodyId].Moved(TopLoc_Location(placed(bodyId, 0)));
}

std::function<void(int, int)> Model::busyTick;
std::function<void(int, int)> Model::stepTick;

void Model::rebuild() {
  // toy kit parts: made on all cores first (before anything here changes), then picked up below
  Kit::warm(stopAt < 0 ? feats : feats.mid(0, std::min<int>(stopAt, feats.size())), busyTick);
  shape.clear();
  regions.clear();
  sketchEdges.clear();
  usedSketch.clear();
  bodyOwner.clear();
  envelope.clear();
  tags.clear();
  if (genCache.size() > 4000) genCache.clear();
  int n = stopAt < 0 ? feats.size() : std::min<int>(stopAt, feats.size());
  for (int i = 0; i < feats.size(); ++i) feats[i].err.clear();
  static const bool prof = qEnvironmentVariableIsSet("CHANGCAD_PROF");
  QElapsedTimer pt, allT, tickT;
  allT.start();
  tickT.start();
  bool ticked = false;
  // pieces taken out of parts: left out just before the step that made their own part (or at the end, if it is gone)
  QHash<int, QVector<int>> goneAt;  // step -> parts
  for (const Body& b : bodies)
    for (const PieceGone& g : b.gone)
      if (!goneAt.value(g.at).contains(b.id)) goneAt[g.at].push_back(b.id);
  auto leaveOut = [&](int at) {
    for (int id : goneAt.value(at)) {
      const Body* b = body(id);
      if (!b || !shape.contains(id)) continue;
      QVector<PieceGone> gs;
      for (const PieceGone& g : b->gone)
        if (g.at == at) gs.push_back(g);
      const TopoDS_Shape r = withoutPieces(shape[id], gs);
      if (r.IsNull()) shape.remove(id);
      else shape[id] = r;
    }
    goneAt.remove(at);
  };
  for (int i = 0; i < n; ++i) {
    Feature& f = feats[i];
    if (goneAt.contains(f.id)) leaveOut(f.id);
    if (f.off) continue;
    pt.start();
    struct Log {
      QElapsedTimer& t;
      const Feature& f;
      ~Log() {
        if (prof && t.elapsed() > 5) fprintf(stderr, "PROF %s type %d id %d %lld ms\n", "step", int(f.type), f.id, t.elapsed());
      }
    } lg{pt, f};
    try {
      if ((f.type==FT::Curtain || f.type==FT::Plate) && f.p("supportBody")>0 && !Workshop::follow(f,*this,i)) {
        f.err="หาแนวอ้างอิงไม่ได้ ตรวจคานและลำดับขั้นตอน";
        continue;
      }
      applyCached(f);
    } catch (Standard_Failure& e) {
      f.err = QString("คำนวณไม่สำเร็จ: %1").arg(e.GetMessageString());
    } catch (std::exception& e) {
      f.err = QString("คำนวณไม่สำเร็จ: %1").arg(e.what());
    } catch (...) {
      f.err = "คำนวณไม่สำเร็จ";
    }
    if (stepTick && allT.elapsed() > 250 && tickT.elapsed() > 100) {
      tickT.restart();
      ticked = true;
      stepTick(i + 1, n);
    }
  }
  if (ticked && stepTick) stepTick(n, n);
  if (stopAt < 0)
    for (int at : goneAt.keys()) leaveOut(at);
  // drop bodies that no longer exist in the history
  for (int i = bodies.size() - 1; i >= 0; --i) {
    bool used = false;
    for (const Feature& f : feats)
      if (f.body == bodies[i].id || (f.body2 && f.body2 == bodies[i].id) || (f.body3 && f.body3 == bodies[i].id)) used = true;
    if (!used) bodies.remove(i);
  }
}

TopoDS_Shape Model::tool(Feature& f) {
  switch (f.type) {
    case FT::Extrude:
    case FT::Revolve: {
      QVector<TopoDS_Face> src;
      gp_Dir n;
      Plane3 pl;
      if (f.fromFace) {
        if (!shape.contains(f.body)) { f.err = "ไม่พบชิ้นงาน"; return TopoDS_Shape(); }
        TopoDS_Face fc = resolveFace(shape[f.body], f.face);
        if (fc.IsNull()) { f.err = "หาหน้าที่เลือกไม่พบ"; return TopoDS_Shape(); }
        src.push_back(fc);
        n = faceNormal(fc);
        facePlane(fc, pl);
      } else {
        const Feature* sk = feat(f.sketch);
        if (!sk || !regions.contains(f.sketch)) { f.err = "ไม่พบภาพร่าง"; return TopoDS_Shape(); }
        usedSketch.insert(f.sketch);
        const QVector<TopoDS_Face>& rg = regions[f.sketch];
        pl = sk->pl;
        n = sk->pl.n;
        for (const QPointF& q : f.picks) {
          gp_Pnt p = sk->pl.at(q.x(), q.y());
          for (const TopoDS_Face& fc : rg) {
            BRepClass_FaceClassifier cl(fc, p, 1e-6);
            if (cl.State() == TopAbs_IN || cl.State() == TopAbs_ON) { if (!src.contains(fc)) src.push_back(fc); break; }
          }
        }
        if (src.isEmpty() && rg.size() == 1) src.push_back(rg[0]);
        if (src.isEmpty()) { f.err = "หาพื้นที่ที่เลือกในภาพร่างไม่พบ"; return TopoDS_Shape(); }
      }
      TopoDS_Shape out;
      for (const TopoDS_Face& fc : src) {
        TopoDS_Shape s;
        if (f.type == FT::Extrude) {
          if (std::abs(f.dist) < 1e-6) { f.err = "ระยะต้องไม่เป็นศูนย์"; return TopoDS_Shape(); }
          s = BRepPrimAPI_MakePrism(fc, gp_Vec(n) * f.dist, Standard_True).Shape();
        } else {
          // revolve axis in sketch coordinates
          Bnd_Box bb;
          BRepBndLib::Add(fc, bb);
          double xmin = 1e300, ymin = 1e300;
          for (TopExp_Explorer ex(fc, TopAbs_VERTEX); ex.More(); ex.Next()) {
            QPointF q = pl.uv(BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())));
            xmin = std::min(xmin, q.x());
            ymin = std::min(ymin, q.y());
          }
          if (xmin > 1e299) { // circle-only face: use bounding box
            xmin = pl.uv(bb.CornerMin()).x();
            ymin = pl.uv(bb.CornerMin()).y();
          }
          gp_Ax1 ax;
          if (f.axis == 0) ax = gp_Ax1(pl.o, pl.x);
          else if (f.axis == 1) ax = gp_Ax1(pl.o, pl.y());
          else if (f.axis == 2) ax = gp_Ax1(pl.at(xmin, 0), pl.y());
          else ax = gp_Ax1(pl.at(0, ymin), pl.x);
          double a = std::clamp(f.angle, 1.0, 360.0) * M_PI / 180;
          s = BRepPrimAPI_MakeRevol(fc, ax, a, Standard_True).Shape();
        }
        s = fixSolid(s);
        if (out.IsNull()) out = s;
        else out = BRepAlgoAPI_Fuse(out, s).Shape();
      }
      return out;
    }
    case FT::Hole: {
      if (!shape.contains(f.body)) { f.err = "ไม่พบชิ้นงาน"; return TopoDS_Shape(); }
      double d = diag(shape[f.body]);
      double len = f.depth > 0 ? f.depth : d * 2 + 2;
      gp_Pnt start = f.pl.o.Translated(gp_Vec(f.pl.n) * 0.5);
      gp_Ax2 ax(start, f.pl.n.Reversed());
      return BRepPrimAPI_MakeCylinder(ax, f.dia / 2, len + 0.5).Shape();
    }
    case FT::Gear: {
      TopoDS_Face fc;
      try {
        fc = gearFace(f.pl, std::max(6, f.z), std::max(0.2, f.m), f.pa);
      } catch (...) {
      }
      if (fc.IsNull()) fc = makeFace(f.pl, polyWire(f.pl, gearProfile(std::max(6, f.z), std::max(0.2, f.m), f.pa)));
      TopoDS_Shape s = fixSolid(BRepPrimAPI_MakePrism(fc, gp_Vec(f.pl.n) * f.th).Shape());
      if (f.bore > 0 && f.bore < f.m * f.z * 0.8) {
        gp_Ax2 ax(f.pl.o.Translated(gp_Vec(f.pl.n) * -1), f.pl.n, f.pl.x);
        s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(ax, f.bore / 2, f.th + 2).Shape()).Shape();
      }
      return s;
    }
    case FT::Brick: {
      const double P = 8, H = 9.6, W = 1.2, T = 1.0;
      int nx = std::max(1, f.nx), ny = std::max(1, f.ny);
      double L = nx * P - 0.2, D = ny * P - 0.2;
      gp_Ax2 base(f.pl.o, f.pl.n, f.pl.x);
      TopoDS_Shape s = BRepPrimAPI_MakeBox(base, L, D, H).Shape();
      gp_Ax2 inner(f.pl.at(W, W).Translated(gp_Vec(f.pl.n) * -1), f.pl.n, f.pl.x);
      s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeBox(inner, L - 2 * W, D - 2 * W, H - T + 1).Shape()).Shape();
      for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j) {
          gp_Ax2 ax(f.pl.at(P / 2 + i * P - 0.1, P / 2 + j * P - 0.1).Translated(gp_Vec(f.pl.n) * (H - 0.01)), f.pl.n);
          s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeCylinder(ax, 2.4, 1.8).Shape()).Shape();
        }
      for (int i = 1; i < nx; ++i)
        for (int j = 1; j < ny; ++j) {
          gp_Ax2 ax(f.pl.at(i * P - 0.1, j * P - 0.1), f.pl.n);
          TopoDS_Shape tube = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(ax, 3.25, H - T + 0.01).Shape(),
                                              BRepPrimAPI_MakeCylinder(gp_Ax2(ax.Location().Translated(gp_Vec(f.pl.n) * -1), f.pl.n), 2.4, H).Shape()).Shape();
          s = BRepAlgoAPI_Fuse(s, tube).Shape();
        }
      return unify(s);
    }
    case FT::Wall: {
      if (f.pts.size() < 2) { f.err = "ผนังต้องมีอย่างน้อย 2 จุด"; return TopoDS_Shape(); }
      TopoDS_Shape out;
      double t = std::max(1.0, f.th);
      // the drawn line is the middle of the wall, or one face of it (just = +1: the wall lies left of the line)
      const QVector<QPointF> mid = offsetPath(f.pts, f.p("just", 0) * t / 2);
      for (int i = 0; i + 1 < mid.size(); ++i) {
        QPointF a = mid[i], b = mid[i + 1];
        QPointF d = b - a;
        double len = std::hypot(d.x(), d.y());
        if (len < 1e-6) continue;
        d /= len;
        QPointF nrm(-d.y(), d.x());
        QPointF a2 = a - d * (t / 2), b2 = b + d * (t / 2);
        QVector<QPointF> q{a2 + nrm * (t / 2), b2 + nrm * (t / 2), b2 - nrm * (t / 2), a2 - nrm * (t / 2)};
        TopoDS_Shape s = fixSolid(BRepPrimAPI_MakePrism(makeFace(f.pl, polyWire(f.pl, q)), gp_Vec(f.pl.n) * f.h).Shape());
        out = out.IsNull() ? s : BRepAlgoAPI_Fuse(out, s).Shape();
      }
      return unify(out);
    }
    case FT::Import: {
      // where it was moved to (its own placement, no move step)
      TopoDS_Shape s = textToShape(f.data);
      return s.IsNull() || f.trsf.Form() == gp_Identity ? s : s.Moved(TopLoc_Location(f.trsf));
    }
    default:
      return TopoDS_Shape();
  }
}

QVector<QPointF> Model::offsetPath(const QVector<QPointF>& pts, double off) {
  if (std::abs(off) < 1e-9 || pts.size() < 2) return pts;
  auto nrmOf = [&](int i) {
    QPointF d = pts[i + 1] - pts[i];
    const double l = std::hypot(d.x(), d.y());
    return l < 1e-9 ? QPointF() : QPointF(-d.y() / l, d.x() / l);
  };
  QVector<QPointF> out;
  const int n = pts.size();
  for (int i = 0; i < n; ++i) {
    QPointF n0 = i > 0 ? nrmOf(i - 1) : nrmOf(0), n1 = i + 1 < n ? nrmOf(i) : nrmOf(n - 2);
    if (n0.isNull()) n0 = n1;
    if (n1.isNull()) n1 = n0;
    QPointF m = n0 + n1;
    const double c = QPointF::dotProduct(m, n1);
    // the corner moves along the bisector so that both sides stay off away (capped for very sharp corners)
    if (std::abs(c) < 1e-6 || QPointF::dotProduct(n0, n1) < -0.95) out << pts[i] + n1 * off;
    else out << pts[i] + m * (off / c);
  }
  return out;
}

void Model::combine(Feature& f, int mode, const TopoDS_Shape& t) {
  if (t.IsNull()) { if (f.err.isEmpty()) f.err = "สร้างรูปทรงไม่สำเร็จ"; return; }
  bool has = shape.contains(f.body) && !shape[f.body].IsNull();
  if (mode == M_AUTO) {
    if (!has) mode = M_NEW;
    else if (f.type == FT::Extrude) mode = f.dist >= 0 ? M_ADD : M_CUT;
    else mode = M_ADD;
  }
  if (mode == M_NEW || (!has && mode == M_ADD)) {
    shape[f.body] = t;
  } else if (!has) {
    f.err = "ไม่มีเนื้อชิ้นงานให้เจาะ";
    return;
  } else if (mode == M_ADD) {
    BRepAlgoAPI_Fuse op(shape[f.body], t);
    if (op.HasErrors()) { f.err = "รวมเนื้อไม่สำเร็จ"; return; }
    shape[f.body] = unify(op.Shape());
  } else {
    BRepAlgoAPI_Cut op(shape[f.body], t);
    if (op.HasErrors()) { f.err = "เจาะไม่สำเร็จ"; return; }
    TopoDS_Shape r = op.Shape();
    TopExp_Explorer ex(r, TopAbs_SOLID);
    if (!ex.More()) { f.err = "เจาะแล้วไม่เหลือเนื้อชิ้นงาน"; return; }
    shape[f.body] = unify(r);
  }
  bodyOwner[f.body] = f.id;
}

// steps that change parts already made (cut, drill, fillet, weld, join, ...): the same step on the same parts gives
// the same parts, so it is kept and reused while nothing before it changed (only changed steps are worked out again)
void Model::applyCached(Feature& f) {
  switch (f.type) {
    case FT::Hole:
    case FT::Cut:
    case FT::Fillet:
    case FT::Chamfer:
    case FT::Shell:
    case FT::Weld:
    case FT::Boolean:
    case FT::Drop:
    case FT::Pattern:
    case FT::Opening:
      break;
    default:
      apply(f);
      return;
  }
  QVector<int> refs;
  for (int id : {f.body, f.body2, f.body3, f.src, int(f.p("a")), int(f.p("b"))})
    if (id && !refs.contains(id)) refs.push_back(id);
  QByteArray key = genKey(f);
  {
    QByteArray k2;
    QDataStream ds(&k2, QIODevice::WriteOnly);
    ds << f.id << int(f.type) << f.dist << f.mode << f.r << f.dia << f.depth << f.angle << int(f.axis) << f.fromFace << f.sketch << f.src << f.body
       << f.body2 << f.body3;
    for (const QPointF& q : f.picks) ds << q;
    auto pnt = [&](const gp_Pnt& p) { ds << p.X() << p.Y() << p.Z(); };
    auto dir = [&](const gp_Dir& d) { ds << d.X() << d.Y() << d.Z(); };
    pnt(f.face.c), dir(f.face.n), ds << f.face.area;
    for (const FaceRef& r : f.faces) pnt(r.c), dir(r.n), ds << r.area;
    for (const EdgeRef& r : f.edges) pnt(r.p), dir(r.t), ds << r.len;
    for (int r = 1; r <= 3; ++r)
      for (int c = 1; c <= 4; ++c) ds << f.trsf.Value(r, c);
    key += k2;
  }
  // the parts as they come in (kept alive with the entry, so a part made later can't take their place)
  QVector<TopoDS_Shape> ins;
  auto ident = [&](const TopoDS_Shape& s) {
    ins.push_back(s);
    key += "|" + QByteArray::number(quintptr(s.TShape().get())) + ":" + QByteArray::number(int(s.Orientation()));
    const gp_Trsf lt = s.Location().Transformation();
    for (int r = 1; r <= 3; ++r)
      for (int c = 1; c <= 4; ++c) key += "," + QByteArray::number(lt.Value(r, c), 'g', 15);
  };
  for (int id : refs) {
    key += "#" + QByteArray::number(id);
    if (shape.contains(id)) ident(shape[id]);
    if (envelope.contains(id)) key += "e", ident(envelope[id]);
  }
  auto it = stepCache.find(key);
  if (it != stepCache.end()) {
    const StepOut& o = it.value();
    for (auto s = o.shape.begin(); s != o.shape.end(); ++s) shape[s.key()] = s.value();
    for (auto s = o.env.begin(); s != o.env.end(); ++s) envelope[s.key()] = s.value();
    for (int id : o.noEnv) envelope.remove(id);
    for (auto s = o.owner.begin(); s != o.owner.end(); ++s) bodyOwner[s.key()] = s.value();
    f.err = o.err;
    return;
  }
  apply(f);
  StepOut o;
  o.in = ins;
  for (int id : refs) {
    if (shape.contains(id)) o.shape[id] = shape[id];
    if (envelope.contains(id)) o.env[id] = envelope[id];
    else o.noEnv.push_back(id);
    if (bodyOwner.contains(id)) o.owner[id] = bodyOwner[id];
  }
  o.err = f.err;
  if (stepCache.size() > 3000) stepCache.clear();
  stepCache.insert(key, o);
}

void Model::apply(Feature& f) {
  if (applyBuild(f)) return;
  switch (f.type) {
    case FT::Sketch:
      sketchEdges[f.id] = sketchShape(f);
      regions[f.id] = sketchRegions(f);
      return;
    case FT::Extrude:
    case FT::Revolve:
    case FT::Import:
      combine(f, f.mode, tool(f));
      return;
    case FT::Hole:
      combine(f, M_CUT, tool(f));
      return;
    case FT::Gear:
    case FT::Brick:
    case FT::Wall:
      combine(f, M_NEW, tool(f));
      return;
    case FT::Fillet:
    case FT::Chamfer: {
      if (!shape.contains(f.body)) { f.err = "ไม่พบชิ้นงาน"; return; }
      if (f.edges.isEmpty()) { f.err = "ยังไม่ได้เลือกขอบ"; return; }
      const TopoDS_Shape& s = shape[f.body];
      TopoDS_Shape res;
      if (f.type == FT::Fillet) {
        BRepFilletAPI_MakeFillet mk(s);
        for (const EdgeRef& r : f.edges) {
          TopoDS_Edge e = resolveEdge(s, r);
          if (!e.IsNull()) mk.Add(f.r, e);
        }
        mk.Build();
        if (!mk.IsDone()) { f.err = "ลบมุมมนไม่ได้ ลองลดรัศมีลง"; return; }
        res = mk.Shape();
      } else {
        BRepFilletAPI_MakeChamfer mk(s);
        for (const EdgeRef& r : f.edges) {
          TopoDS_Edge e = resolveEdge(s, r);
          if (!e.IsNull()) mk.Add(f.r, e);
        }
        mk.Build();
        if (!mk.IsDone()) { f.err = "ลบเหลี่ยมไม่ได้ ลองลดระยะลง"; return; }
        res = mk.Shape();
      }
      if (res.IsNull()) { f.err = "ลบมุมไม่สำเร็จ"; return; }
      shape[f.body] = res;
      bodyOwner[f.body] = f.id;
      return;
    }
    case FT::Shell: {
      if (!shape.contains(f.body)) { f.err = "ไม่พบชิ้นงาน"; return; }
      const TopoDS_Shape& s = shape[f.body];
      TopTools_ListOfShape rm;
      for (const FaceRef& r : f.faces) {
        TopoDS_Face fc = resolveFace(s, r);
        if (!fc.IsNull()) rm.Append(fc);
      }
      if (rm.IsEmpty()) { f.err = "เลือกหน้าที่จะเปิดอย่างน้อย 1 หน้า"; return; }
      BRepOffsetAPI_MakeThickSolid mk;
      mk.MakeThickSolidByJoin(s, rm, -std::abs(f.r), 1e-3);
      mk.Build();
      if (!mk.IsDone() || mk.Shape().IsNull()) { f.err = "ทำเปลือกบางไม่ได้ ลองลดความหนา"; return; }
      shape[f.body] = mk.Shape();
      bodyOwner[f.body] = f.id;
      return;
    }
    default:
      return;
  }
}

// ---------------------------------------------------------------- JSON
static const char* ftName(FT t) {
  switch (t) {
    case FT::Sketch: return "sketch";
    case FT::Extrude: return "extrude";
    case FT::Revolve: return "revolve";
    case FT::Fillet: return "fillet";
    case FT::Chamfer: return "chamfer";
    case FT::Shell: return "shell";
    case FT::Hole: return "hole";
    case FT::Import: return "import";
    case FT::Gear: return "gear";
    case FT::Brick: return "brick";
    case FT::Wall: return "wall";
    case FT::Member: return "member";
    case FT::Plate: return "plate";
    case FT::Weld: return "weld";
    case FT::Slab: return "slab";
    case FT::Drop: return "drop";
    case FT::Curtain: return "curtain";
    case FT::Panel: return "panel";
    case FT::Move: return "move";
    case FT::Copy: return "copy";
    case FT::Cut: return "cut";
    case FT::Stair: return "stair";
    case FT::Opening: return "opening";
    case FT::Clad: return "clad";
    case FT::Boolean: return "boolean";
    case FT::Pattern: return "pattern";
    case FT::Part: return "part";
    case FT::Corner: return "corner";
    case FT::Roof: return "roof";
    case FT::Gutter: return "gutter";
  }
  return "sketch";
}
static bool ftFrom(const QString& s, FT& t) {
  static const QMap<QString, FT> m{{"sketch", FT::Sketch}, {"extrude", FT::Extrude}, {"revolve", FT::Revolve},
                                   {"fillet", FT::Fillet}, {"chamfer", FT::Chamfer}, {"shell", FT::Shell},
                                   {"hole", FT::Hole},     {"import", FT::Import},   {"gear", FT::Gear},
                                   {"brick", FT::Brick},   {"wall", FT::Wall},      {"member", FT::Member},
                                   {"plate", FT::Plate},   {"weld", FT::Weld},      {"slab", FT::Slab},
                                   {"drop", FT::Drop},     {"curtain", FT::Curtain}, {"panel", FT::Panel},
                                   {"move", FT::Move},     {"copy", FT::Copy},       {"cut", FT::Cut},
                                   {"stair", FT::Stair},   {"opening", FT::Opening}, {"clad", FT::Clad},
                                   {"boolean", FT::Boolean}, {"pattern", FT::Pattern}, {"part", FT::Part},
                                   {"corner", FT::Corner}, {"roof", FT::Roof}, {"gutter", FT::Gutter}};
  if (!m.contains(s)) return false;
  t = m[s];
  return true;
}
static QJsonArray arr(std::initializer_list<double> v) {
  QJsonArray a;
  for (double d : v) a.append(d);
  return a;
}
static QJsonArray ptsJ(const QVector<QPointF>& p) {
  QJsonArray a;
  for (const QPointF& q : p) a.append(arr({q.x(), q.y()}));
  return a;
}
static QVector<QPointF> ptsF(const QJsonValue& v) {
  QVector<QPointF> p;
  for (const QJsonValue& q : v.toArray()) p.push_back({q.toArray().at(0).toDouble(), q.toArray().at(1).toDouble()});
  return p;
}

static QJsonArray shapesJ(const QVector<SkShape>& shapes) {
  QJsonArray sh;
  for (const SkShape& s : shapes) {
    QJsonObject k;
    k["t"] = s.t;
    k["v"] = arr({s.v[0], s.v[1], s.v[2], s.v[3], s.v[4], s.v[5]});
    if (!s.segs.isEmpty()) {
      QJsonArray sg;
      for (const Seg& g : s.segs) sg.append(QJsonArray{QString(QChar(g.t)), g.a[0], g.a[1], g.a[2], g.a[3], g.a[4]});
      k["segs"] = sg;
    }
    sh.append(k);
  }
  return sh;
}
static QVector<SkShape> shapesF(const QJsonValue& v) {
  QVector<SkShape> out;
  for (const QJsonValue& s : v.toArray()) {
    QJsonObject k = s.toObject();
    SkShape sh;
    sh.t = k["t"].toString();
    QJsonArray vv = k["v"].toArray();
    for (int i = 0; i < 6 && i < vv.size(); ++i) sh.v[i] = vv[i].toDouble();
    for (const QJsonValue& g : k["segs"].toArray()) {
      QJsonArray a = g.toArray();
      Seg sg;
      sg.t = a[0].toString() == "A" ? 'A' : 'L';
      for (int i = 0; i < 5; ++i) sg.a[i] = a[i + 1].toDouble();
      sh.segs.push_back(sg);
    }
    out.push_back(sh);
  }
  return out;
}
static QJsonArray trsfJ(const gp_Trsf& t) {
  QJsonArray m;
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 4; ++c) m.append(t.Value(r, c));
  return m;
}
static gp_Trsf trsfF(const QJsonValue& v) {
  gp_Trsf t;
  QJsonArray m = v.toArray();
  if (m.size() != 12) return t;
  double a[12];
  for (int i = 0; i < 12; ++i) a[i] = m[i].toDouble();
  try {
    t.SetValues(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11]);
  } catch (...) {
    t = gp_Trsf();
  }
  return t;
}

QByteArray Model::genKey(const Feature& f) const {
  QJsonObject j;
  j["t"] = ftName(f.type);
  j["pl"] = arr({f.pl.o.X(), f.pl.o.Y(), f.pl.o.Z(), f.pl.x.X(), f.pl.x.Y(), f.pl.x.Z(), f.pl.n.X(), f.pl.n.Y(), f.pl.n.Z()});
  j["pts"] = ptsJ(f.pts);
  j["sh"] = shapesJ(f.shapes);
  QJsonArray a;
  for (const gp_Pnt& q : f.p3) a.append(arr({q.X(), q.Y(), q.Z()}));
  j["p3"] = a;
  QJsonObject pj, sj;
  for (auto it = f.P.begin(); it != f.P.end(); ++it) pj[it.key()] = it.value();
  for (auto it = f.S.begin(); it != f.S.end(); ++it) {
    sj[it.key()] = it.value();
    // a section drawn by the user: its outline is part of the settings
    if (it.value().startsWith("USER:"))
      if (const ProfileDef* pd = profile(it.value().mid(5))) j["prof_" + it.key()] = shapesJ(pd->loops);
  }
  j["P"] = pj;
  j["S"] = sj;
  j["th"] = f.th;
  j["h"] = f.h;
  j["b"] = (f.body ? 1 : 0) + (f.body2 ? 2 : 0) + (f.body3 ? 4 : 0);
  return QJsonDocument(j).toJson(QJsonDocument::Compact);
}

QJsonObject Model::toJson(bool withPlanFiles) const {
  QJsonObject o;
  o["app"] = "ChangCAD";
  o["version"] = 1;
  o["units"] = "mm";
  o["workspace"] = ws;
  o["nextId"] = nextId;
  o["stopAt"] = stopAt;
  QJsonArray bs;
  for (const Body& b : bodies) {
    QJsonObject j;
    j["id"] = b.id;
    j["name"] = b.name;
    j["mat"] = b.mat;
    j["visible"] = b.visible;
    if (!b.layer.isEmpty()) j["layer"] = b.layer;
    if (b.set) j["set"] = b.set;
    if (b.place.Form() != gp_Identity) j["place"] = trsfJ(b.place);
    if (!b.gone.isEmpty()) {
      QJsonArray ga;
      for (const PieceGone& g : b.gone) ga.append(QJsonArray{g.c.X(), g.c.Y(), g.c.Z(), g.v, g.at});
      j["gone"] = ga;
    }
    bs.append(j);
  }
  o["bodies"] = bs;
  if (!hiddenLayers.isEmpty()) o["hiddenLayers"] = QJsonArray::fromStringList(hiddenLayers);
  if (!profiles.isEmpty()) {
    QJsonArray ps;
    for (const ProfileDef& p : profiles) ps.append(QJsonObject{{"name", p.name}, {"loops", shapesJ(p.loops)}});
    o["profiles"] = ps;
  }
  if (!plans.isEmpty()) {
    QJsonArray ps;
    for (const PlanRef& p : plans) {
      QJsonObject j{{"id", p.id}, {"name", p.name}, {"unit", p.unit}, {"z", p.z}, {"visible", p.visible},
                    {"hidden", QJsonArray::fromStringList(p.hidden)}};
      if (p.kind) j["kind"] = p.kind;
      if (p.ang != 0) j["ang"] = p.ang;
      if (p.ox != 0 || p.oy != 0) j["at"] = arr({p.ox, p.oy});
      if (p.based) j["base"] = arr({p.bx, p.by});
      auto it = planStore.find(p.id);
      if (withPlanFiles && it != planStore.end() && it.value()) {
        const PlanBlob& b = *it.value();
        if (b.packed.isEmpty()) b.packed = qCompress(b.dxf, 6).toBase64();
        j["dxf"] = QString::fromLatin1(b.packed);
      }
      ps.append(j);
    }
    o["plans"] = ps;
    o["planOrigin"] = arr({planOx, planOy});
  }
  QJsonArray js;
  for (const Joint& jt : joints) {
    QJsonObject j;
    j["id"] = jt.id;
    j["type"] = jt.type == Joint::Revolute ? "revolute" : jt.type == Joint::Slider ? "slider" : "fixed";
    j["body"] = jt.body;
    j["base"] = jt.base;
    j["axis"] = arr({jt.o.X(), jt.o.Y(), jt.o.Z(), jt.d.X(), jt.d.Y(), jt.d.Z()});
    j["drive"] = jt.drive;
    j["speed"] = jt.speed;
    j["stroke"] = jt.stroke;
    if (jt.swingLo != 0 || jt.swingHi != 0) j["swing"] = arr({jt.swingLo, jt.swingHi});
    if (jt.follow) {
      j["follow"] = jt.follow;
      j["ratio"] = jt.ratio;
    }
    js.append(j);
  }
  if (!js.isEmpty()) o["joints"] = js;
  QJsonArray ds;
  for (const Dim& d : dims)
    ds.append(arr({d.a.X(), d.a.Y(), d.a.Z(), d.b.X(), d.b.Y(), d.b.Z(), d.off.X(), d.off.Y(), d.off.Z()}));
  if (!ds.isEmpty()) o["dims"] = ds;
  QJsonArray fs;
  for (const Feature& f : feats) {
    QJsonObject j;
    j["id"] = f.id;
    j["type"] = ftName(f.type);
    if (!f.name.isEmpty()) j["name"] = f.name;
    if (f.off) j["off"] = true;
    j["plane"] = arr({f.pl.o.X(), f.pl.o.Y(), f.pl.o.Z(), f.pl.x.X(), f.pl.x.Y(), f.pl.x.Z(), f.pl.n.X(), f.pl.n.Y(), f.pl.n.Z()});
    j["body"] = f.body;
    if (!f.P.isEmpty()) {
      QJsonObject pj;
      for (auto it = f.P.begin(); it != f.P.end(); ++it) pj[it.key()] = it.value();
      j["P"] = pj;
    }
    if (!f.S.isEmpty()) {
      QJsonObject sj;
      for (auto it = f.S.begin(); it != f.S.end(); ++it) sj[it.key()] = it.value();
      j["S"] = sj;
    }
    if (!f.p3.isEmpty()) {
      QJsonArray a;
      for (const gp_Pnt& q : f.p3) a.append(arr({q.X(), q.Y(), q.Z()}));
      j["p3"] = a;
    }
    if (f.src) j["src"] = f.src;
    if (f.body2) j["body2"] = f.body2;
    if (f.body3) j["body3"] = f.body3;
    if (f.trsf.Form() != gp_Identity) j["m"] = trsfJ(f.trsf);
    switch (f.type) {
      case FT::Sketch:
        j["shapes"] = shapesJ(f.shapes);
        j["host"] = f.host;
        break;
      case FT::Extrude:
      case FT::Revolve:
        j["sketch"] = f.sketch;
        j["picks"] = ptsJ(f.picks);
        j["fromFace"] = f.fromFace;
        if (f.fromFace) j["face"] = arr({f.face.c.X(), f.face.c.Y(), f.face.c.Z(), f.face.n.X(), f.face.n.Y(), f.face.n.Z(), f.face.area});
        j["dist"] = f.dist;
        j["mode"] = f.mode;
        j["axis"] = f.axis;
        j["angle"] = f.angle;
        break;
      case FT::Fillet:
      case FT::Chamfer: {
        QJsonArray e;
        for (const EdgeRef& r : f.edges) e.append(arr({r.p.X(), r.p.Y(), r.p.Z(), r.t.X(), r.t.Y(), r.t.Z(), r.len}));
        j["edges"] = e;
        j["r"] = f.r;
        break;
      }
      case FT::Shell: {
        QJsonArray e;
        for (const FaceRef& r : f.faces) e.append(arr({r.c.X(), r.c.Y(), r.c.Z(), r.n.X(), r.n.Y(), r.n.Z(), r.area}));
        j["faces"] = e;
        j["r"] = f.r;
        break;
      }
      case FT::Hole:
        j["dia"] = f.dia;
        j["depth"] = f.depth;
        break;
      case FT::Import:
        j["data"] = f.data;
        j["mode"] = f.mode;
        break;
      case FT::Gear:
        j["z"] = f.z;
        j["m"] = f.m;
        j["pa"] = f.pa;
        j["th"] = f.th;
        j["bore"] = f.bore;
        break;
      case FT::Brick:
        j["nx"] = f.nx;
        j["ny"] = f.ny;
        break;
      case FT::Wall:
      case FT::Slab:
      case FT::Drop:
      case FT::Curtain:
        j["pts"] = ptsJ(f.pts);
        j["th"] = f.th;
        j["h"] = f.h;
        break;
      case FT::Member:
      case FT::Cut:
        if (!f.shapes.isEmpty()) j["shapes"] = shapesJ(f.shapes);
        break;
      default:
        break;
    }
    fs.append(j);
  }
  o["features"] = fs;
  return o;
}

QVector<int> Model::partSet(int id) const {
  QVector<int> out;
  int set = 0;
  for (const Body& b : bodies)
    if (b.id == id) set = b.set;
  if (set) {
    for (const Body& b : bodies)
      if (b.set == set && shape.contains(b.id)) out.push_back(b.id);
    if (!out.contains(id)) out.push_back(id);
    return out;
  }
  // parts made by one step (a curtain wall's frame, glass and brackets) are not a group: each moves on its own
  // until the user groups them (right click > group, Ctrl+G)
  out.push_back(id);
  return out;
}

QVector<int> Model::stepSet(int id) const {
  QVector<int> out;
  for (const Feature& f : feats) {
    if (!(f.body2 || f.body3) || (f.body != id && f.body2 != id && f.body3 != id)) continue;
    for (int x : {f.body, f.body2, f.body3})
      if (x && shape.contains(x) && !out.contains(x)) out.push_back(x);
    break;
  }
  if (!out.contains(id)) out.push_back(id);
  return out;
}

QString Model::groupKey(int id) const {
  for (const Body& b : bodies)
    if (b.id == id && b.set) return QString("s%1").arg(b.set);
  return QString();
}

int Model::solidCount(const TopoDS_Shape& s) {
  int n = 0;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++n;
  return n;
}

static bool pieceSig(const TopoDS_Shape& s, gp_Pnt& c, double& v) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  v = std::abs(g.Mass());
  if (v < 1e-9) return false;
  c = g.CentreOfMass();
  return true;
}

TopoDS_Shape Model::withoutPieces(const TopoDS_Shape& s, const QVector<PieceGone>& gone) {
  if (s.IsNull() || gone.isEmpty()) return s;
  // the same part and the same pieces give the same result (so the steps after it are found in their cache)
  static QHash<QByteArray, TopoDS_Shape> memo;
  QByteArray key = QByteArray::number(quintptr(s.TShape().get()));
  const gp_Trsf lt = s.Location().Transformation();
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 4; ++c) key += "," + QByteArray::number(lt.Value(r, c), 'g', 12);
  for (const PieceGone& g : gone) key += QString("|%1,%2,%3,%4").arg(g.c.X()).arg(g.c.Y()).arg(g.c.Z()).arg(g.v).toLatin1();
  auto it = memo.find(key);
  if (it != memo.end()) return it.value();
  BRep_Builder bb;
  TopoDS_Compound out;
  bb.MakeCompound(out);
  int left = 0, taken = 0;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) {
    const TopoDS_Shape& p = e.Current();
    Bnd_Box box;
    BRepBndLib::Add(p, box);
    box.Enlarge(1);
    bool drop = false;
    for (const PieceGone& g : gone) {
      if (box.IsOut(g.c)) continue;
      gp_Pnt c;
      double v = 0;
      if (pieceSig(p, c, v) && c.Distance(g.c) < 0.5 && std::abs(v - g.v) < 1e-3 * g.v + 1) {
        drop = true;
        break;
      }
    }
    if (drop) ++taken;
    else bb.Add(out, p), ++left;
  }
  TopoDS_Shape r = !taken ? s : left ? TopoDS_Shape(out) : TopoDS_Shape();
  if (memo.size() > 500) memo.clear();
  memo.insert(key, r);
  return r;
}

int Model::detachPiece(int body, const TopoDS_Shape& piece, const QString& name) {
  Body* src = this->body(body);
  if (!src || !shape.contains(body) || piece.IsNull() || solidCount(shape[body]) < 2) return 0;
  bool in = false;
  for (TopExp_Explorer e(shape[body], TopAbs_SOLID); e.More() && !in; e.Next()) in = e.Current().IsSame(piece);
  PieceGone g;
  if (!in || !pieceSig(piece, g.c, g.v)) return 0;
  Feature f;
  f.type = FT::Import;
  f.id = newId();
  f.name = name;
  f.data = shapeToText(piece);
  f.mode = M_NEW;
  f.S["from"] = QString::number(body);
  const QString mat = src->mat, layer = src->layer;
  f.body = addBody(name, mat);
  if (Body* nb = this->body(f.body)) nb->layer = layer;
  g.at = f.id;
  this->body(body)->gone.push_back(g);
  feats.push_back(f);
  return f.body;
}

int Model::restorePieces(int body) {
  Body* b = this->body(body);
  if (!b || b->gone.isEmpty()) return 0;
  const int n = b->gone.size();
  b->gone.clear();
  for (int i = feats.size() - 1; i >= 0; --i)
    if (feats[i].type == FT::Import && feats[i].S.value("from").toInt() == body) feats.remove(i);
  return n;
}

int Model::newSetId() const {
  int n = 0;
  for (const Body& b : bodies) n = std::max(n, b.set);
  return n + 1;
}

void Model::prunePlanStore() {
  QSet<int> used;
  for (const PlanRef& p : plans) used.insert(p.id);
  for (auto it = planStore.begin(); it != planStore.end();) {
    if (used.contains(it.key())) ++it;
    else it = planStore.erase(it);
  }
}

bool Model::fromJson(const QJsonObject& o, QString* err) {
  if (o["app"].toString() != "ChangCAD") {
    if (err) *err = "ไม่ใช่ไฟล์งานช่างแคด / ช่างเมกเกอร์";
    return false;
  }
  clear();
  ws = o["workspace"].toString("mech");
  nextId = o["nextId"].toInt(1);
  stopAt = o["stopAt"].toInt(-1);
  for (const QJsonValue& v : o["bodies"].toArray()) {
    QJsonObject j = v.toObject();
    Body b;
    b.id = j["id"].toInt();
    b.name = j["name"].toString();
    b.mat = j["mat"].toString();
    b.visible = j["visible"].toBool(true);
    b.layer = j["layer"].toString();
    b.set = j["set"].toInt();
    b.place = trsfF(j["place"]);
    for (const QJsonValue& gv : j["gone"].toArray()) {
      const QJsonArray a = gv.toArray();
      if (a.size() < 5) continue;
      PieceGone g;
      g.c = gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
      g.v = a[3].toDouble();
      g.at = a[4].toInt();
      b.gone.push_back(g);
    }
    bodies.push_back(b);
  }
  for (const QJsonValue& v : o["hiddenLayers"].toArray()) hiddenLayers.push_back(v.toString());
  for (const QJsonValue& v : o["profiles"].toArray()) {
    ProfileDef p;
    p.name = v.toObject()["name"].toString();
    p.loops = shapesF(v.toObject()["loops"]);
    if (!p.name.isEmpty()) profiles.push_back(p);
  }
  QJsonArray po = o["planOrigin"].toArray();
  if (po.size() == 2) {
    planOx = po[0].toDouble();
    planOy = po[1].toDouble();
    planOrigin = true;
  }
  for (const QJsonValue& v : o["plans"].toArray()) {
    QJsonObject j = v.toObject();
    PlanRef p;
    p.id = j["id"].toInt();
    p.name = j["name"].toString();
    p.unit = j["unit"].toDouble(1);
    p.z = j["z"].toDouble(0);
    p.visible = j["visible"].toBool(true);
    p.kind = j["kind"].toInt(0);
    p.ang = j["ang"].toDouble(0);
    if (j["at"].toArray().size() == 2) p.ox = j["at"].toArray()[0].toDouble(), p.oy = j["at"].toArray()[1].toDouble();
    if (j["base"].toArray().size() == 2) p.based = true, p.bx = j["base"].toArray()[0].toDouble(), p.by = j["base"].toArray()[1].toDouble();
    for (const QJsonValue& h : j["hidden"].toArray()) p.hidden.push_back(h.toString());
    if (j.contains("dxf")) {
      auto blob = std::make_shared<PlanBlob>();
      blob->packed = j["dxf"].toString().toLatin1();
      blob->dxf = qUncompress(QByteArray::fromBase64(blob->packed));
      // same file as before (undo / redo): keep what was already read
      auto old = planStore.find(p.id);
      if (old != planStore.end() && old.value() && old.value()->dxf == blob->dxf && old.value()->data) {
        blob = old.value();
      } else {
        // a work file opened: read the plan's lines again
        blob->data = std::make_shared<PlanData>();
        QString perr;
        if (!Plan::parse(blob->dxf, p.unit > 0 ? p.unit : 1, *blob->data, &perr)) blob->data.reset();
      }
      planStore[p.id] = blob;
    }
    if (p.id && planStore.contains(p.id)) plans.push_back(p);
  }
  for (const QJsonValue& v : o["dims"].toArray()) {
    QJsonArray a = v.toArray();
    if (a.size() != 9) continue;
    Dim d;
    d.a = gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
    d.b = gp_Pnt(a[3].toDouble(), a[4].toDouble(), a[5].toDouble());
    d.off = gp_Vec(a[6].toDouble(), a[7].toDouble(), a[8].toDouble());
    dims.push_back(d);
  }
  for (const QJsonValue& v : o["joints"].toArray()) {
    QJsonObject j = v.toObject();
    Joint jt;
    jt.id = j["id"].toInt();
    QString t = j["type"].toString();
    jt.type = t == "slider" ? Joint::Slider : t == "fixed" ? Joint::Fixed : Joint::Revolute;
    jt.body = j["body"].toInt();
    jt.base = j["base"].toInt();
    QJsonArray a = j["axis"].toArray();
    if (a.size() == 6) {
      jt.o = gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
      gp_Vec d(a[3].toDouble(), a[4].toDouble(), a[5].toDouble());
      if (d.Magnitude() > 1e-9) jt.d = gp_Dir(d);
    }
    jt.drive = j["drive"].toBool(true);
    jt.speed = j["speed"].toDouble(30);
    jt.stroke = j["stroke"].toDouble(50);
    jt.follow = j["follow"].toInt(0);
    jt.ratio = j["ratio"].toDouble(-1);
    const QJsonArray sw = j["swing"].toArray();
    if (sw.size() == 2) jt.swingLo = sw[0].toDouble(), jt.swingHi = sw[1].toDouble();
    if (jt.id && jt.body) joints.push_back(jt);
  }
  for (const QJsonValue& v : o["features"].toArray()) {
    QJsonObject j = v.toObject();
    Feature f;
    if (!ftFrom(j["type"].toString(), f.type)) continue;
    f.id = j["id"].toInt();
    f.name = j["name"].toString();
    f.off = j["off"].toBool(false);
    QJsonArray p = j["plane"].toArray();
    if (p.size() == 9) {
      f.pl.o = gp_Pnt(p[0].toDouble(), p[1].toDouble(), p[2].toDouble());
      f.pl.x = gp_Dir(p[3].toDouble(), p[4].toDouble(), p[5].toDouble());
      f.pl.n = gp_Dir(p[6].toDouble(), p[7].toDouble(), p[8].toDouble());
    }
    f.body = j["body"].toInt();
    f.host = j["host"].toInt();
    f.shapes = shapesF(j["shapes"]);
    QJsonObject pj = j["P"].toObject();
    for (auto it = pj.begin(); it != pj.end(); ++it) f.P[it.key()] = it.value().toDouble();
    QJsonObject sj = j["S"].toObject();
    for (auto it = sj.begin(); it != sj.end(); ++it) f.S[it.key()] = it.value().toString();
    for (const QJsonValue& q : j["p3"].toArray()) {
      QJsonArray a = q.toArray();
      if (a.size() == 3) f.p3.push_back(gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble()));
    }
    f.src = j["src"].toInt();
    f.body2 = j["body2"].toInt();
    f.body3 = j["body3"].toInt();
    f.trsf = trsfF(j["m"]);
    f.sketch = j["sketch"].toInt();
    f.picks = ptsF(j["picks"]);
    f.fromFace = j["fromFace"].toBool(false);
    QJsonArray fa = j["face"].toArray();
    if (fa.size() == 7) {
      f.face.c = gp_Pnt(fa[0].toDouble(), fa[1].toDouble(), fa[2].toDouble());
      f.face.n = gp_Dir(fa[3].toDouble(), fa[4].toDouble(), fa[5].toDouble());
      f.face.area = fa[6].toDouble();
    }
    f.dist = j["dist"].toDouble(10);
    f.mode = j["mode"].toInt(M_AUTO);
    f.axis = j["axis"].toInt(2);
    f.angle = j["angle"].toDouble(360);
    for (const QJsonValue& e : j["edges"].toArray()) {
      QJsonArray a = e.toArray();
      if (a.size() < 7) continue;
      EdgeRef r;
      r.p = gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
      r.t = gp_Dir(a[3].toDouble(), a[4].toDouble(), a[5].toDouble());
      r.len = a[6].toDouble();
      f.edges.push_back(r);
    }
    for (const QJsonValue& e : j["faces"].toArray()) {
      QJsonArray a = e.toArray();
      if (a.size() < 7) continue;
      FaceRef r;
      r.c = gp_Pnt(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
      r.n = gp_Dir(a[3].toDouble(), a[4].toDouble(), a[5].toDouble());
      r.area = a[6].toDouble();
      f.faces.push_back(r);
    }
    f.r = j["r"].toDouble(2);
    f.dia = j["dia"].toDouble(6);
    f.depth = j["depth"].toDouble(0);
    f.data = j["data"].toString();
    f.z = j["z"].toInt(20);
    f.m = j["m"].toDouble(2);
    f.pa = j["pa"].toDouble(20);
    f.th = j["th"].toDouble(10);
    f.bore = j["bore"].toDouble(8);
    f.nx = j["nx"].toInt(2);
    f.ny = j["ny"].toInt(4);
    f.pts = ptsF(j["pts"]);
    f.h = j["h"].toDouble(2800);
    feats.push_back(f);
  }
  return true;
}
