// ChangCAD - ready-made kits: stairs (straight, L, U, spiral), door and window sets, composite cladding
// wrapped around any part (curved and sloped too), and the aluminium cut list.
#include "Kits.h"
#include "Alu.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Circ.hxx>
#include <gp_Lin.hxx>

#include <algorithm>
#include <cmath>
#include <map>

namespace Build {

// ---------------------------------------------------------------- small helpers
namespace {

// a local frame: a along X, b along Y, z along Z
struct Fr {
  gp_Pnt O;
  gp_Vec X{1, 0, 0}, Y{0, 1, 0}, Z{0, 0, 1};
  gp_Pnt at(double a, double b, double z) const { return O.Translated(X * a + Y * b + Z * z); }
};

TopoDS_Shape prismOf(const QVector<gp_Pnt>& pts, const gp_Vec& push) {
  if (pts.size() < 3 || push.Magnitude() < 1e-6) return TopoDS_Shape();
  BRepBuilderAPI_MakePolygon mp;
  for (const gp_Pnt& p : pts) mp.Add(p);
  mp.Close();
  if (!mp.IsDone()) return TopoDS_Shape();
  BRepBuilderAPI_MakeFace mf(mp.Wire(), Standard_True);
  if (!mf.IsDone()) return TopoDS_Shape();
  // the face must look along the push, or the solid comes out inside-out (and a fuse then cuts instead)
  TopoDS_Face fc = mf.Face();
  if (gp_Vec(Model::faceNormal(fc)).Dot(push) < 0) fc.Reverse();
  TopoDS_Shape s = BRepPrimAPI_MakePrism(fc, push).Shape();
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  if (g.Mass() < 0) s.Reverse();
  return s;
}

// box from ranges in a frame
TopoDS_Shape boxIn(const Fr& F, double a0, double a1, double b0, double b1, double z0, double z1) {
  if (a1 - a0 < 1e-6 || b1 - b0 < 1e-6 || z1 - z0 < 1e-6) return TopoDS_Shape();
  return prismOf({F.at(a0, b0, z0), F.at(a1, b0, z0), F.at(a1, b1, z0), F.at(a0, b1, z0)}, F.Z * (z1 - z0));
}

TopoDS_Shape compoundOf(const QVector<TopoDS_Shape>& v) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  int n = 0;
  for (const TopoDS_Shape& s : v)
    if (!s.IsNull()) b.Add(c, s), ++n;
  return n ? TopoDS_Shape(c) : TopoDS_Shape();
}

// one boolean for many pieces (much faster than fusing one by one)
TopoDS_Shape fuseMany(const QVector<TopoDS_Shape>& v) {
  QVector<TopoDS_Shape> ok;
  for (const TopoDS_Shape& s : v)
    if (!s.IsNull()) ok.push_back(s);
  if (ok.isEmpty()) return TopoDS_Shape();
  if (ok.size() == 1) return ok[0];
  try {
    TopTools_ListOfShape args, tools;
    args.Append(ok[0]);
    for (int i = 1; i < ok.size(); ++i) tools.Append(ok[i]);
    BRepAlgoAPI_Fuse op;
    op.SetArguments(args);
    op.SetTools(tools);
    op.Build();
    if (op.IsDone() && !op.HasErrors()) return Model::unified(op.Shape());
  } catch (const Standard_Failure&) {
  }
  return compoundOf(ok);
}

TopoDS_Shape cutBy(const TopoDS_Shape& s, const TopoDS_Shape& tool) {
  if (s.IsNull() || tool.IsNull()) return s;
  try {
    BRepAlgoAPI_Cut op(s, tool);
    if (op.IsDone() && !op.HasErrors()) return op.Shape();
  } catch (const Standard_Failure&) {
  }
  return s;
}

// a round bar between two points
TopoDS_Shape rod(const gp_Pnt& a, const gp_Pnt& b, double r) {
  gp_Vec d(a, b);
  if (d.Magnitude() < 1e-6 || r <= 0) return TopoDS_Shape();
  return BRepPrimAPI_MakeCylinder(gp_Ax2(a, gp_Dir(d)), r, d.Magnitude()).Shape();
}

// remove everything below the frame's ground (z < 0)
TopoDS_Shape aboveGround(const TopoDS_Shape& s, const Fr& F) {
  if (s.IsNull()) return s;
  Bnd_Box bb;
  BRepBndLib::Add(s, bb);
  if (bb.IsVoid()) return s;
  const double big = std::sqrt(bb.SquareExtent()) + 1000;
  gp_Dir z(F.Z);
  gp_Dir x(F.X);
  gp_Dir y = z.Crossed(x);
  gp_Pnt c = F.O.Translated(gp_Vec(x) * -big + gp_Vec(y) * -big + gp_Vec(z) * -big);
  TopoDS_Shape box = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(c, z, x)), 0, 2 * big, 0, 2 * big).Face(), gp_Vec(z) * big).Shape();
  return cutBy(s, box);
}

}  // namespace

// ---------------------------------------------------------------- stairs
// Settings (f.P): kind 0 straight · 1 L · 2 U · 3 spiral, w width, H total rise, rh wanted riser, g tread,
// t slab (waist) thickness, style 0 concrete · 1 steel open treads, turn +1 left / -1 right, gap (U),
// par 0 none · 1 railing · 2 solid parapet, hp parapet height, pt parapet thickness,
// spiral: R outer radius, rp centre pole radius, sweep total turn (deg), land landing angle (deg).
// f.pl: o = foot of the first riser (middle of the width), x = walking direction, n = up.
namespace {

struct Run {  // a parapet / railing line: plan points a,b (frame coords) with walking levels and depth below
  double a0, b0, z0, a1, b1, z1, below;
};

struct StairOut {
  QVector<TopoDS_Shape> steps, guard;
  QVector<Run> runs;
  QVector<std::pair<gp_Pnt, double>> joins;  // U-stair: centre (bottom) and radius of the half-round end
};

// ov: how far it reaches into the landing at its top (pieces that overlap fuse cleanly; touching faces often do not)
void flight(const Fr& F, int nr, double h, double g, double w, double t, double zb, bool open, StairOut& out, double ov = 0) {
  if (nr < 1) return;
  const double aEnd = (nr - 1) * g, s = h / g, T = t * std::sqrt(1 + s * s);
  if (!open) {
    QVector<gp_Pnt> p;
    const double b = -w / 2;
    // starting on a landing (zb < 0): a heel reaching back into the landing slab
    if (zb < -1e-6) p << F.at(-20, b, zb) << F.at(-20, b, 0) << F.at(0, b, 0);
    else p << F.at(0, b, zb);
    for (int k = 0; k < nr; ++k) {
      p << F.at(k * g, b, (k + 1) * h);
      if (k < nr - 1) p << F.at((k + 1) * g, b, (k + 1) * h);
    }
    if (ov > 0) p << F.at(aEnd + ov, b, nr * h) << F.at(aEnd + ov, b, nr * h - t);
    const double a0 = (zb + T) / s;
    if (nr == 1 || a0 >= aEnd) {
      p << F.at(aEnd, b, zb);
    } else {
      p << F.at(aEnd, b, (nr - 1) * h - T);
      if (a0 > 1e-6) p << F.at(a0, b, zb);
    }
    out.steps.push_back(prismOf(p, F.Y * w));
  } else {
    const double tt = 40, sw = 12, sd = 250, SD = sd * std::sqrt(1 + s * s);
    for (int k = 0; k < nr - 1; ++k) out.steps.push_back(boxIn(F, k * g - 20, (k + 1) * g, -w / 2 + sw, w / 2 - sw, (k + 1) * h - tt, (k + 1) * h));
    for (double side : {-1.0, 1.0}) {
      const double b0 = side < 0 ? -w / 2 : w / 2 - sw;
      auto top = [&](double a) { return h + s * a + 40; };
      QVector<gp_Pnt> p;
      double ax = (zb - (top(0) - SD)) / s;  // where the stringer's underside meets the ground
      p << F.at(0, b0, std::max(zb, top(0) - SD)) << F.at(0, b0, top(0)) << F.at(aEnd, b0, top(aEnd)) << F.at(aEnd, b0, top(aEnd) - SD);
      if (top(0) - SD < zb && ax > 0 && ax < aEnd) {
        p.insert(1, F.at(0, b0, zb));
        p.removeFirst();
        p << F.at(ax, b0, zb);
      }
      out.steps.push_back(prismOf(p, F.Y * sw));
    }
  }
}

// solid parapet piece along a run (centre line), pt thick, hp above the walking line, `below` under it
TopoDS_Shape parapet(const Fr& F, const Run& r, double hp, double pt) {
  gp_Vec d = F.X * (r.a1 - r.a0) + F.Y * (r.b1 - r.b0);
  if (d.Magnitude() < 1e-6) return TopoDS_Shape();
  gp_Vec nrm = gp_Vec(gp_Dir(F.Z)).Crossed(d).Normalized() * (pt / 2);
  gp_Pnt A = F.at(r.a0, r.b0, 0).Translated(-nrm), B = F.at(r.a1, r.b1, 0).Translated(-nrm);
  QVector<gp_Pnt> p{A.Translated(F.Z * (r.z0 - r.below)), B.Translated(F.Z * (r.z1 - r.below)), B.Translated(F.Z * (r.z1 + hp)),
                    A.Translated(F.Z * (r.z0 + hp))};
  return prismOf(p, nrm * 2);
}

void railing(const Fr& F, const Run& r, double hp, QVector<TopoDS_Shape>& out) {
  const double L = std::hypot(r.a1 - r.a0, r.b1 - r.b0);
  if (L < 1) return;
  const int n = std::max(1, int(std::ceil(L / 1000.0)));
  for (int i = 0; i <= n; ++i) {
    double k = double(i) / n;
    double a = r.a0 + (r.a1 - r.a0) * k, b = r.b0 + (r.b1 - r.b0) * k, z = r.z0 + (r.z1 - r.z0) * k;
    out.push_back(rod(F.at(a, b, z), F.at(a, b, z + hp - 25), 20));
  }
  out.push_back(rod(F.at(r.a0, r.b0, r.z0 + hp - 25), F.at(r.a1, r.b1, r.z1 + hp - 25), 25));
  out.push_back(rod(F.at(r.a0, r.b0, r.z0 + hp * 0.5), F.at(r.a1, r.b1, r.z1 + hp * 0.5), 12));
}

Parts spiral(const Feature& f) {
  Parts out;
  Fr F;
  F.O = f.pl.o;
  F.Z = gp_Vec(f.pl.n);
  F.X = gp_Vec(f.pl.x);
  F.Y = F.Z.Crossed(F.X);
  const double H = std::max(100.0, f.p("H", 3000)), R = std::max(300.0, f.p("R", 1000)), rp = std::clamp(f.p("rp", 60), 20.0, R * 0.5);
  const double sweep = std::clamp(f.p("sweep", 360), 90.0, 1440.0) * M_PI / 180, land = std::clamp(f.p("land", 90), 0.0, 270.0) * M_PI / 180;
  const int n = std::max(3, int(std::lround(H / std::max(120.0, f.p("rh", 190)))));
  const double h = H / n, dirS = f.p("turn", 1) >= 0 ? 1 : -1;
  // n-1 wedge treads share the sweep, the last step is the landing at floor level
  const double da = sweep / (n - 1), tt = f.p("style", 1) > 0.5 ? 40 : 120, hp = f.p("hp", 900);
  QVector<TopoDS_Shape> treads, guard;
  auto dirAt = [&](double ang) { return gp_Dir(F.X * std::cos(ang) + F.Y * std::sin(ang)); };
  auto wedge = [&](double a0, double span, double ztop) {
    // MakeCylinder sweeps counter-clockwise from its X direction
    double start = dirS > 0 ? a0 : -(a0 + span);
    gp_Ax2 ax(F.at(0, 0, ztop - tt), gp_Dir(F.Z), dirAt(start));
    return BRepPrimAPI_MakeCylinder(ax, R, tt, span).Shape();
  };
  for (int k = 0; k < n - 1; ++k) treads.push_back(wedge(k * da, da * 1.04, (k + 1) * h));
  if (land > 1e-6) treads.push_back(wedge((n - 1) * da, land, n * h));
  out.a = compoundOf(treads);
  out.c = BRepPrimAPI_MakeCylinder(gp_Ax2(F.O, gp_Dir(F.Z)), rp, H + hp).Shape();
  if (f.p("par", 1) > 0.5) {
    const double rr = R - 30;
    auto ptAt = [&](double ang, double z) {
      gp_Dir d = dirAt(dirS * ang);
      return F.O.Translated(gp_Vec(d) * rr + F.Z * z);
    };
    for (int k = 0; k < n - 1; ++k) {
      double ang = (k + 0.5) * da;
      guard.push_back(rod(ptAt(ang, (k + 1) * h), ptAt(ang, (k + 1) * h + hp), 14));
    }
    // handrail: a helix from the first to the last tread, then round the landing
    const double z0 = h + hp, z1 = (n - 1) * h + hp + h * 0.5, sw = (n - 2) * da;
    TopoDS_Shape rail;
    try {
      Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(gp_Ax3(F.O, gp_Dir(F.Z), gp_Dir(F.X)), rr);
      gp_Pnt2d p0(dirS * 0.5 * da, z0);
      gp_Vec2d dv(dirS * sw, z1 - z0);
      Handle(Geom2d_Line) ln = new Geom2d_Line(p0, gp_Dir2d(dv));
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(ln, cyl, 0, std::hypot(sw * rr, z1 - z0) > 0 ? dv.Magnitude() : 1).Edge();
      BRepLib::BuildCurves3d(e);
      BRepAdaptor_Curve c(e);
      gp_Pnt ps;
      gp_Vec ts;
      c.D1(c.FirstParameter(), ps, ts);
      TopoDS_Edge ce = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(ps, gp_Dir(ts)), 25)).Edge();
      TopoDS_Face prof = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(ce).Wire()).Face();
      BRepOffsetAPI_MakePipe pipe(BRepBuilderAPI_MakeWire(e).Wire(), prof);
      pipe.Build();
      if (pipe.IsDone()) rail = pipe.Shape();
    } catch (const Standard_Failure&) {
    }
    if (rail.IsNull()) {  // fall back to short straight pieces
      const int m = std::max(8, (n - 2) * 3);
      for (int i = 0; i < m; ++i) {
        double k0 = double(i) / m, k1 = double(i + 1) / m;
        guard.push_back(rod(ptAt(0.5 * da + sw * k0, z0 + (z1 - z0) * k0), ptAt(0.5 * da + sw * k1, z0 + (z1 - z0) * k1), 25));
      }
    } else {
      guard.push_back(rail);
    }
    if (land > 1e-6) {
      const int m = std::max(2, int(land / (M_PI / 8)));
      double a0 = (n - 1.5) * da;
      for (int i = 0; i < m; ++i) {
        double k0 = a0 + (land + 0.5 * da) * i / m, k1 = a0 + (land + 0.5 * da) * (i + 1) / m;
        guard.push_back(rod(ptAt(k0, n * h + hp), ptAt(k1, n * h + hp), 25));
        guard.push_back(rod(ptAt(k1, n * h), ptAt(k1, n * h + hp), 14));
      }
    }
    out.b = compoundOf(guard);
  }
  return out;
}

}  // namespace

Parts stair(const Feature& f) {
  if (int(f.p("kind")) == 3) return spiral(f);
  Parts out;
  Fr F;
  F.O = f.pl.o;
  F.Z = gp_Vec(f.pl.n);
  F.X = gp_Vec(f.pl.x);
  F.Y = F.Z.Crossed(F.X);
  const int kind = std::clamp(int(f.p("kind")), 0, 2);
  const double w = std::max(300.0, f.p("w", 1000)), H = std::max(100.0, f.p("H", 3000)), g = std::max(150.0, f.p("g", 250));
  const double t = std::max(50.0, f.p("t", 150)), turn = f.p("turn", 1) >= 0 ? 1 : -1, gap = std::max(0.0, f.p("gap", 100));
  const bool open = f.p("style") > 0.5;
  const int par = int(f.p("par", 2));
  const double hp = f.p("hp", 900), pt = std::max(20.0, f.p("pt", 100));
  int n = std::max(2, int(std::lround(H / std::max(100.0, f.p("rh", 175)))));
  const double h = H / n, s = h / g, T = t * std::sqrt(1 + s * s);
  StairOut o;
  const double inset = par == 2 ? pt / 2 : 40;  // parapet / railing centre line from the edge
  auto flightRuns = [&](const Fr& G, int nr) {
    const double aEnd = (nr - 1) * g;
    for (double side : {-1.0, 1.0}) {
      double b = side * (w / 2 - inset);
      o.runs.push_back({0, b, h, aEnd, b, nr * h, h + T});
    }
    (void)G;
  };
  auto toFrame = [&](const Fr& G, const Run& r) {
    // runs are stored in the main frame
    gp_Pnt A = G.at(r.a0, r.b0, r.z0), B = G.at(r.a1, r.b1, r.z1);
    auto loc = [&](const gp_Pnt& p, double& a, double& b, double& z) {
      gp_Vec v(F.O, p);
      a = v.Dot(F.X);
      b = v.Dot(F.Y);
      z = v.Dot(F.Z);
    };
    Run q = r;
    loc(A, q.a0, q.b0, q.z0);
    loc(B, q.a1, q.b1, q.z1);
    return q;
  };
  if (kind == 0) {
    flight(F, n, h, g, w, t, 0, open, o);
    flightRuns(F, n);
  } else {
    const int n1 = (n + 1) / 2, n2 = n - n1;
    const double a1 = (n1 - 1) * g, z1 = n1 * h;
    flight(F, n1, h, g, w, t, 0, open, o, 20);
    flightRuns(F, n1);
    Fr G = F;
    double la0 = a1, la1, lb0, lb1;
    if (kind == 1) {  // L: square landing, second flight turns to the side
      la1 = a1 + w;
      lb0 = -w / 2;
      lb1 = w / 2;
      G.O = F.at(a1 + w / 2, turn * w / 2, z1);
      G.X = F.Y * turn;
    } else {  // U: landing across both flights, second flight comes back
      la1 = a1 + w;
      double bOther = turn * (w + gap);
      lb0 = std::min(-w / 2, bOther - w / 2);
      lb1 = std::max(w / 2, bOther + w / 2);
      G.O = F.at(a1, bOther, z1);
      G.X = -F.X;
    }
    G.Y = G.Z.Crossed(G.X);
    o.steps.push_back(boxIn(F, la0, la1, lb0, lb1, z1 - t, z1));
    if (n2 >= 1) {
      StairOut o2;
      flight(G, n2, h, g, w, t, -t, open, o2);  // its first riser starts on the landing
      o.steps += o2.steps;
    }
    // guards: second flight sides, landing outer edges
    const double aEnd2 = (n2 - 1) * g;
    for (double side : {-1.0, 1.0}) {
      double b = side * (w / 2 - inset);
      if (n2 >= 1) o.runs.push_back(toFrame(G, Run{0, b, h, aEnd2, b, n2 * h, h + T}));
    }
    const double e = inset;
    if (kind == 1) {
      // far edge and outer side of the square landing
      o.runs.push_back({la1 - e, lb0, z1, la1 - e, lb1, z1, t});
      double bo = -turn * (w / 2 - e);
      o.runs.push_back({la0, bo, z1, la1, bo, z1, t});
    } else {
      o.runs.push_back({la1 - e, lb0, z1, la1 - e, lb1, z1, t});
      o.runs.push_back({la0, lb0 + e, z1, la1, lb0 + e, z1, t});
      o.runs.push_back({la0, lb1 - e, z1, la1, lb1 - e, z1, t});
      // the half-round end joining the two inner parapets round the gap (as in the cladding photo)
      double bc = turn * (w / 2 + gap / 2);
      o.joins.push_back({F.at(a1, bc, z1 - t), gap / 2 + inset});
    }
  }
  out.a = open ? compoundOf(o.steps) : fuseMany(o.steps);
  if (par == 2) {
    QVector<TopoDS_Shape> pp;
    for (Run r : o.runs) {
      // level pieces (landings) reach half a thickness past both ends: corners and joints overlap instead of touching
      const double L = std::hypot(r.a1 - r.a0, r.b1 - r.b0);
      if (std::abs(r.z1 - r.z0) < 1e-6 && L > 1e-6) {
        const double ua = (r.a1 - r.a0) / L * pt / 2, ub = (r.b1 - r.b0) / L * pt / 2;
        r.a0 -= ua, r.b0 -= ub, r.a1 += ua, r.b1 += ub;
      }
      pp.push_back(parapet(F, r, hp, pt));
    }
    for (const auto& j : o.joins) {
      const double rIn = std::max(5.0, j.second - pt / 2), rOut = j.second + pt / 2;
      gp_Dir start(F.Y * -1);
      gp_Ax2 ax(j.first, gp_Dir(F.Z), start);
      TopoDS_Shape ring = cutBy(BRepPrimAPI_MakeCylinder(ax, rOut, t + hp, M_PI).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(j.first.Translated(F.Z * -1), gp_Dir(F.Z)), rIn, t + hp + 2).Shape());
      pp.push_back(ring);
    }
    out.b = aboveGround(fuseMany(pp), F);
  } else if (par == 1) {
    QVector<TopoDS_Shape> rr;
    for (const Run& r : o.runs) railing(F, r, hp, rr);
    for (const auto& j : o.joins) {
      const int m = 6;
      gp_Pnt c = j.first.Translated(F.Z * t);
      auto pt2 = [&](double ang) { return c.Translated((F.X * std::sin(ang) - F.Y * std::cos(ang)) * j.second); };
      for (int i = 0; i < m; ++i) {
        double a0 = M_PI * i / m, a1 = M_PI * (i + 1) / m;
        rr.push_back(rod(pt2(a0).Translated(F.Z * (hp - 25)), pt2(a1).Translated(F.Z * (hp - 25)), 25));
        rr.push_back(rod(pt2(a1), pt2(a1).Translated(F.Z * (hp - 25)), 20));
      }
    }
    out.b = compoundOf(rr);
  }
  return out;
}

// ---------------------------------------------------------------- doors and windows
// f.pl: o = middle of the opening's bottom edge on the clicked (outer) wall face, x = along the wall, n = out of the wall.
// f.P: kind (see openingKinds), w, h, wt wall thickness, fw frame face, fd frame depth, pos 0 middle · 1 outside · 2 inside
QStringList openingKinds() {
  return {"ประตูบานเปิดเดี่ยว", "ประตูบานเปิดคู่", "ประตูบานเลื่อน 2 บาน", "หน้าต่างบานเลื่อน 2 บาน",
          "หน้าต่างบานเปิดคู่", "หน้าต่างบานกระทุ้ง", "ช่องแสงติดตาย"};
}
bool openingIsDoor(int kind) { return kind <= 2; }

namespace {
struct OpenFr {
  gp_Pnt O;
  gp_Vec X, Z, D;  // along wall, up, into the wall
  gp_Pnt at(double u, double v, double d) const { return O.Translated(X * u + Z * v + D * d); }
};
OpenFr openFrame(const Feature& f) {
  OpenFr F;
  F.X = gp_Vec(f.pl.x);
  F.Z = gp_Vec(f.pl.n).Crossed(F.X) * -1;  // up: the wall is vertical, so n x x points down
  if (F.Z.Z() < 0) F.Z.Reverse();
  F.D = gp_Vec(f.pl.n) * -1;
  F.O = f.pl.o.Translated(F.X * f.p("off"));
  return F;
}
TopoDS_Shape blk(const OpenFr& F, double u0, double u1, double v0, double v1, double d0, double d1) {
  if (u1 - u0 < 1e-6 || v1 - v0 < 1e-6 || d1 - d0 < 1e-6) return TopoDS_Shape();
  return prismOf({F.at(u0, v0, d0), F.at(u1, v0, d0), F.at(u1, v1, d0), F.at(u0, v1, d0)}, F.D * (d1 - d0));
}
// a rectangular frame (ring) with face width fw and bottom member fb
TopoDS_Shape ringOf(const OpenFr& F, double u0, double u1, double v0, double v1, double fw, double fb, double d0, double d1) {
  TopoDS_Shape outer = blk(F, u0, u1, v0, v1, d0, d1);
  TopoDS_Shape inner = blk(F, u0 + fw, u1 - fw, v0 + fb, v1 - fw, d0 - 1, d1 + 1);
  return cutBy(outer, inner);
}
}  // namespace

TopoDS_Shape openingCutter(const Feature& f) {
  OpenFr F = openFrame(f);
  const double w = f.p("w", 900), h = f.p("h", 2000), wt = std::max(50.0, f.p("wt", 200));
  return blk(F, -w / 2, w / 2, 0, h, -5, wt + 5);
}

int openingOf(const Model& m, int body) {
  for (int guard = 0; body && guard < 64; ++guard) {
    int src = 0;
    for (const Feature& f : m.feats) {
      if (f.off) continue;
      if (f.type == FT::Opening && (f.body == body || f.body2 == body || f.body3 == body)) return f.id;
      if (f.type == FT::Copy && f.body == body) src = f.src;
    }
    body = src;
  }
  return 0;
}

// the part's placement: its shape carries the moves and copies as a location on the set as built
static gp_Trsf placedOf(const Model& m, int body) {
  auto it = m.shape.find(body);
  return it == m.shape.end() ? gp_Trsf() : it->Location().Transformation();
}

bool openingXY(const Model& m, const Feature& f, int body, const gp_Pnt& world, double& x, double& y) {
  OpenFr F = openFrame(f);
  gp_Pnt p = world.Transformed(placedOf(m, body).Inverted());
  gp_Vec v(F.O, p);
  x = v.Dot(F.X) + f.p("w", 900) / 2;
  y = v.Dot(F.Z);
  return x > -1 && y > -1 && x < f.p("w", 900) + 1 && y < f.p("h", 2000) + 1;
}

TopoDS_Shape openingRect(const Model& m, const Feature& f, int body, const QRectF& r, double grow) {
  OpenFr F = openFrame(f);
  const double w = f.p("w", 900), wt = std::max(50.0, f.p("wt", 200));
  TopoDS_Shape s = blk(F, r.left() - w / 2 - grow, r.right() - w / 2 + grow, r.top() - grow, r.bottom() + grow, -12, wt + 12);
  if (s.IsNull()) return s;
  return s.Moved(TopLoc_Location(placedOf(m, body)));
}

// a frame divided into bays (see Alu::Grid): mullions, transoms, and per bay fixed glass, sliding, casement or
// awning sashes, or door leaves, with handles and hinges
static Parts gridOpening(const Feature& f) {
  Parts out;
  OpenFr F = openFrame(f);
  const Alu::GridLayout L = Alu::layoutOf(f);
  const double wt = std::max(50.0, f.p("wt", 200));
  const double fd = std::clamp(f.p("fd", 100), 20.0, wt), gl = std::clamp(f.p("gl", 6), 3.0, 30.0);
  const int pos = int(f.p("pos"));
  const double dc = pos == 1 ? fd / 2 : pos == 2 ? wt - fd / 2 : wt / 2;
  const double w = L.w, h = L.h;
  auto U = [&](double x) { return x - w / 2; };
  QVector<TopoDS_Shape> alu, glass, leaf;
  alu.push_back(ringOf(F, -w / 2, w / 2, 0, h, L.fw, L.fb, dc - fd / 2, dc + fd / 2));
  for (int k = 0; k < L.bars.size(); ++k) {
    // a little into the frame and the bars it meets, so they join into one piece
    const QRectF& r = L.bars[k];
    const double ex = L.barVertical[k] ? 0 : 2, ey = L.barVertical[k] ? 2 : 0;
    alu.push_back(blk(F, U(r.left() - ex), U(r.right() + ex), r.top() - ey, r.bottom() + ey, dc - fd / 2 + 1, dc + fd / 2 - 1));
  }
  auto handle = [&](double u, double v, double dd, double half) {
    for (double sgn : {-1.0, 1.0}) {
      double d0 = dd + sgn * (half + 2), d1 = dd + sgn * (half + 22);
      leaf.push_back(blk(F, u - 12, u + 12, v - 60, v + 60, std::min(d0, d1), std::max(d0, d1)));
      double e0 = dd + sgn * (half + 22), e1 = dd + sgn * (half + 42);
      double lu = u < 0 ? u : u - 110;
      leaf.push_back(blk(F, lu, lu + 120, v - 10, v + 10, std::min(e0, e1), std::max(e0, e1)));
    }
  };
  auto hinges = [&](double u, double v0, double v1, double d, int n) {
    for (int i = 0; i < n; ++i) {
      const double v = n == 1 ? (v0 + v1) / 2 : v0 + 150 + i * (v1 - v0 - 300 - 80) / (n - 1);
      leaf.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(F.at(u, v, d), gp_Dir(F.Z)), 6.5, 80).Shape());
    }
  };
  for (const Alu::Bay& b : L.bays) {
    const QRectF& s = b.sash;
    const double u0 = U(s.left()), u1 = U(s.right()), v0 = s.top(), v1 = s.bottom();
    if (b.type == "F") {
      glass.push_back(blk(F, u0, u1, v0, v1, dc - gl / 2, dc + gl / 2));
    } else if (b.type == "S") {
      const double dd = dc + b.depth, face = 45, dep = 35;
      alu.push_back(ringOf(F, u0, u1, v0, v1, face, face, dd - dep / 2, dd + dep / 2));
      glass.push_back(blk(F, u0 + face - 8, u1 - face + 8, v0 + face - 8, v1 - face + 8, dd - gl / 2, dd + gl / 2));
      const bool leftEdge = b.col == 0 || (b.depth < 0);
      handle(leftEdge ? u0 + 25 : u1 - 25, std::clamp((v0 + v1) / 2, v0 + 80, v1 - 80), dd, dep / 2);
    } else if (b.type == "C" || b.type == "A") {
      const double face = 50, dep = 45;
      alu.push_back(ringOf(F, u0, u1, v0, v1, face, face, dc - dep / 2, dc + dep / 2));
      glass.push_back(blk(F, u0 + face - 8, u1 - face + 8, v0 + face - 8, v1 - face + 8, dc - gl / 2, dc + gl / 2));
      if (b.type == "C") {
        handle(b.hinge == 0 ? u1 - 25 : u0 + 25, (v0 + v1) / 2, dc, dep / 2);
        hinges(b.hinge == 0 ? u0 : u1, v0, v1, dc - dep / 2 - 7, 2);
      } else {
        handle((u0 + u1) / 2, v0 + 30, dc, dep / 2);
      }
    } else if (b.type == "D") {
      const double lt = 40;
      leaf.push_back(blk(F, u0, u1, v0, v1, dc - lt / 2, dc + lt / 2));
      handle(b.hinge == 0 ? u1 - 70 : u0 + 70, std::min(v1 - 100, 1000.0), dc, lt / 2);
      hinges(b.hinge == 0 ? u0 : u1, v0, v1, dc - lt / 2 - 7, 3);
    }
  }
  out.a = fuseMany(alu);
  out.b = compoundOf(glass);
  out.c = compoundOf(leaf);
  return out;
}

Parts opening(const Feature& f) {
  if (Alu::hasGrid(f)) return gridOpening(f);
  Parts out;
  OpenFr F = openFrame(f);
  const int kind = std::clamp(int(f.p("kind")), 0, int(openingKinds().size()) - 1);
  const double w = std::max(200.0, f.p("w", 900)), h = std::max(200.0, f.p("h", 2000)), wt = std::max(50.0, f.p("wt", 200));
  const double fw = std::clamp(f.p("fw", 50), 15.0, w / 4), fd = std::clamp(f.p("fd", 100), 20.0, wt), gl = std::clamp(f.p("gl", 6), 3.0, 30.0);
  const int pos = int(f.p("pos"));
  const double dc = pos == 1 ? fd / 2 : pos == 2 ? wt - fd / 2 : wt / 2;
  const bool door = openingIsDoor(kind);
  const double fb = door ? 15 : fw;  // doors: a low threshold
  QVector<TopoDS_Shape> alu, glass, leaf;
  alu.push_back(ringOf(F, -w / 2, w / 2, 0, h, fw, fb, dc - fd / 2, dc + fd / 2));
  const double u0 = -w / 2 + fw, u1 = w / 2 - fw, v0 = fb, v1 = h - fw;  // the clear opening inside the frame
  auto sash = [&](double a, double b, double c, double d, double face, double dd, double dep) {
    alu.push_back(ringOf(F, a, b, c, d, face, face, dd - dep / 2, dd + dep / 2));
    glass.push_back(blk(F, a + face - 8, b - face + 8, c + face - 8, d - face + 8, dd - gl / 2, dd + gl / 2));
  };
  auto handle = [&](double u, double v, double dd, double half) {
    for (double sgn : {-1.0, 1.0}) {
      double d0 = dd + sgn * (half + 2), d1 = dd + sgn * (half + 22);
      leaf.push_back(blk(F, u - 12, u + 12, v - 60, v + 60, std::min(d0, d1), std::max(d0, d1)));
      double e0 = dd + sgn * (half + 22), e1 = dd + sgn * (half + 42);
      double lu = u < 0 ? u : u - 110;
      leaf.push_back(blk(F, lu, lu + 120, v - 10, v + 10, std::min(e0, e1), std::max(e0, e1)));
    }
  };
  switch (kind) {
    case 0:
    case 1: {
      const int nl = kind == 0 ? 1 : 2;
      const double lw = (u1 - u0 - 3 * (nl + 1)) / nl, lt = 40;
      for (int i = 0; i < nl; ++i) {
        double a = u0 + 3 + i * (lw + 3), b = a + lw;
        leaf.push_back(blk(F, a, b, v0 + 8, v1 - 3, dc - lt / 2, dc + lt / 2));
        double hu = nl == 1 ? b - 70 : (i == 0 ? b - 70 : a + 70);
        handle(hu, 1000, dc, lt / 2);
      }
      break;
    }
    case 2:
    case 3: {
      const double ov = 50, sw = (u1 - u0 + ov) / 2, dep = 35, off = 22;
      sash(u0, u0 + sw, v0 + 5, v1 - 5, 45, dc - off, dep);
      sash(u1 - sw, u1, v0 + 5, v1 - 5, 45, dc + off, dep);
      break;
    }
    case 4: {
      const double sw = (u1 - u0) / 2;
      sash(u0 + 2, u0 + sw - 1, v0 + 2, v1 - 2, 50, dc, 45);
      sash(u0 + sw + 1, u1 - 2, v0 + 2, v1 - 2, 50, dc, 45);
      break;
    }
    case 5:
      sash(u0 + 2, u1 - 2, v0 + 2, v1 - 2, 50, dc, 45);
      break;
    default:
      glass.push_back(blk(F, u0 - 8, u1 + 8, v0 - 8, v1 + 8, dc - gl / 2, dc + gl / 2));
      break;
  }
  out.a = fuseMany(alu);
  out.b = compoundOf(glass);
  out.c = compoundOf(leaf);
  return out;
}

// wall thickness under a point of a face: from the face, straight into the part, to where it comes out
double thicknessAt(const TopoDS_Shape& body, const gp_Pnt& p, const gp_Dir& outward) {
  try {
    IntCurvesFace_ShapeIntersector it;
    it.Load(body, 1e-6);
    gp_Lin ln(p.Translated(gp_Vec(outward) * 1.0), outward.Reversed());
    it.Perform(ln, -1e-3, 1e5);
    QVector<double> w;
    for (int i = 1; i <= it.NbPnt(); ++i) w.push_back(it.WParameter(i));
    std::sort(w.begin(), w.end());
    if (w.size() >= 2) return w[1] - w[0];
  } catch (const Standard_Failure&) {
  }
  return 0;
}

// ---------------------------------------------------------------- composite cladding
// f.P: t panel thickness, gap space from the part, jw joint width, pw panel width (0 = one piece), ph panel height,
// top 1 = cover the top too, bot 1 = cover the underside too
Parts clad(const Feature& f, const TopoDS_Shape& target) {
  Parts out;
  if (target.IsNull()) {
    out.err = "ไม่พบชิ้นที่จะหุ้ม";
    return out;
  }
  const double t = std::clamp(f.p("t", 4), 1.0, 100.0), gap = std::clamp(f.p("gap", 0), 0.0, 500.0);
  const bool top = f.p("top", 1) > 0.5, bot = f.p("bot") > 0.5;
  QVector<TopoDS_Shape> skins;
  for (TopExp_Explorer sx(target, TopAbs_SOLID); sx.More(); sx.Next()) {
    TopoDS_Shape base = sx.Current();
    try {
      if (gap > 0.01) {
        BRepOffsetAPI_MakeOffsetShape off;
        off.PerformByJoin(base, gap, 1e-4, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection);
        if (off.IsDone()) base = off.Shape();
      }
      // open faces: the underside (and the top when not covered)
      TopTools_ListOfShape openF;
      for (TopExp_Explorer fx(base, TopAbs_FACE); fx.More(); fx.Next()) {
        TopoDS_Face fc = TopoDS::Face(fx.Current());
        BRepAdaptor_Surface sa(fc);
        if (sa.GetType() != GeomAbs_Plane) continue;
        gp_Dir n = Model::faceNormal(fc);
        if ((!bot && n.Z() < -0.7) || (!top && n.Z() > 0.7)) openF.Append(fc);
      }
      BRepOffsetAPI_MakeThickSolid mk;
      mk.MakeThickSolidByJoin(base, openF, t, 1e-4, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection);
      mk.Build();
      if (mk.IsDone() && !mk.Shape().IsNull()) {
        skins.push_back(mk.Shape());
        continue;
      }
    } catch (const Standard_Failure&) {
    }
    // fallback: a skin all round, then the underside cut away
    try {
      BRepOffsetAPI_MakeOffsetShape off;
      off.PerformByJoin(base, t, 1e-4, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection);
      if (off.IsDone()) skins.push_back(cutBy(off.Shape(), base));
    } catch (const Standard_Failure&) {
    }
  }
  if (skins.isEmpty()) {
    out.err = "หุ้มชิ้นนี้ไม่สำเร็จ ลองลดระยะห่างหรือหุ้มทีละชิ้น";
    return out;
  }
  TopoDS_Shape skin = compoundOf(skins);
  // joints: straight cuts across the long direction every panel width, and across the height every panel height
  const double jw = std::clamp(f.p("jw", 10), 0.0, 50.0), pw = f.p("pw", 1220), ph = f.p("ph", 0);
  Bnd_Box bb;
  BRepBndLib::Add(skin, bb);
  if (!bb.IsVoid() && jw > 0.01) {
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    QVector<TopoDS_Shape> jointCuts;
    const bool alongX = (x1 - x0) >= (y1 - y0);
    if (pw > 100) {
      const double a0 = alongX ? x0 : y0, a1 = alongX ? x1 : y1;
      for (double a = a0 + pw; a < a1 - 50; a += pw) {
        gp_Pnt c = alongX ? gp_Pnt(a - jw / 2, y0 - 10, z0 - 10) : gp_Pnt(x0 - 10, a - jw / 2, z0 - 10);
        double dx = alongX ? jw : x1 - x0 + 20, dy = alongX ? y1 - y0 + 20 : jw;
        Fr G;
        G.O = c;
        jointCuts.push_back(boxIn(G, 0, dx, 0, dy, 0, z1 - z0 + 20));
      }
    }
    if (ph > 100)
      for (double z = z0 + ph; z < z1 - 50; z += ph) {
        Fr G;
        G.O = gp_Pnt(x0 - 10, y0 - 10, z - jw / 2);
        jointCuts.push_back(boxIn(G, 0, x1 - x0 + 20, 0, y1 - y0 + 20, 0, jw));
      }
    if (!jointCuts.isEmpty()) skin = cutBy(skin, compoundOf(jointCuts));
  }
  out.a = skin;
  return out;
}

// ---------------------------------------------------------------- cut list
QVector<CutRow> cutList(const Model& m) {
  QVector<CutRow> out;
  for (const Alu::Piece& p : Alu::pieces(m)) {
    CutRow r;
    r.sec = p.sec;
    r.len = std::lround(p.len);
    auto a = [](double v) { return std::abs(v - 90) < 0.05 ? QString("90°") : QString("%1°").arg(std::round(v * 10) / 10); };
    r.ends = a(p.angA) + " / " + a(p.angB);
    r.qty = p.qty;
    r.from = p.from.join(", ");
    out.push_back(r);
  }
  return out;
}

// bars of `stock` mm needed for the pieces of one section (first fit, longest first), saw cut `kerf`
int barsNeeded(QVector<double> pieces, double stock, double kerf, double* waste) {
  std::sort(pieces.begin(), pieces.end(), std::greater<double>());
  QVector<double> left;
  for (double p : pieces) {
    bool put = false;
    for (double& l : left)
      if (l >= p + kerf) {
        l -= p + kerf;
        put = true;
        break;
      }
    if (!put) left.push_back(std::max(0.0, stock - p - kerf));
  }
  if (waste) {
    *waste = 0;
    for (double l : left) *waste += l;
  }
  return left.size();
}

}  // namespace Build
