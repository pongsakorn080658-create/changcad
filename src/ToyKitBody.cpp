// ChangCAD - toy vehicle kits: smooth bodies made through cross-sections, and detailed rims
// (deep dish with many spokes, six spokes, five spokes, steel truck wheels).
#include "ToyKitIn.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>

#include <algorithm>
#include <cmath>

namespace Kit {

// ================================================================== smooth bodies

// half of a section (y >= 0), from the middle of the bottom round to the middle of the top
static QVector<QPointF> halfSection(Sec c, double d) {
  c.hb -= d;
  c.hm -= d;
  c.ht -= d;
  c.zb += d;
  c.zt -= d;
  const double h = std::max(0.5, c.zt - c.zb);
  const double rb = std::clamp(c.rb - d, 0.3, std::min(0.4 * h, 0.45 * std::max(0.6, c.hb)));
  const double rt = std::clamp(c.rt - d, 0.3, std::min(0.4 * h, 0.45 * std::max(0.6, c.ht)));
  const double zm = std::clamp(c.zm, c.zb + rb + 0.05 * h, c.zt - rt - 0.05 * h);
  auto sideAt = [&](double z) {  // the side between the bottom corner, the widest point and the top corner
    if (z <= zm) return c.hb + (c.hm - c.hb) * (z - c.zb) / std::max(1e-6, zm - c.zb);
    return c.hm + (c.ht - c.hm) * (z - zm) / std::max(1e-6, c.zt - zm);
  };
  QVector<QPointF> v;
  v << QPointF(0, c.zb) << QPointF(0.5 * (c.hb - rb), c.zb) << QPointF(c.hb - rb, c.zb)
    << QPointF(c.hb - 0.3 * rb, c.zb + 0.3 * rb) << QPointF(sideAt(c.zb + rb), c.zb + rb) << QPointF(c.hm, zm)
    << QPointF(sideAt(c.zt - rt), c.zt - rt) << QPointF(c.ht - 0.3 * rt, c.zt - 0.3 * rt) << QPointF(c.ht - rt, c.zt)
    << QPointF(0.5 * (c.ht - rt), c.zt) << QPointF(0, c.zt);
  return v;
}

// the points all the way round a section: up the +y side, down the -y side (the two middle points once)
static QVector<gp_Pnt> sectionPoints(const Sec& c, double d, double x) {
  const QVector<QPointF> h = halfSection(c, d);
  QVector<gp_Pnt> pts;
  for (const QPointF& q : h) pts << gp_Pnt(x, q.x(), q.y());
  for (int k = h.size() - 2; k >= 1; --k) pts << gp_Pnt(x, -h[k].x(), h[k].y());
  return pts;
}

// the same parameters for every section of a loft: then the sections share their knots and the lofted
// surface stays light (merging different knots makes a surface with hundreds of poles and slow booleans)
static QVector<double> sharedParams(const QVector<QVector<gp_Pnt>>& all) {
  const int n = all.first().size();
  QVector<double> u(n + 1, 0.0);
  for (const QVector<gp_Pnt>& pts : all) {
    double len = 0;
    QVector<double> cum(n + 1, 0.0);
    for (int k = 0; k < n; ++k) {
      len += pts[k].Distance(pts[(k + 1) % n]);
      cum[k + 1] = len;
    }
    for (int k = 0; k <= n; ++k) u[k] += cum[k] / std::max(1e-9, len) / all.size();
  }
  for (int k = 1; k <= n; ++k) u[k] = std::max(u[k], u[k - 1] + 1e-4);  // strictly increasing
  return u;
}

static TopoDS_Wire sectionWire(const QVector<gp_Pnt>& pts, const QVector<double>& u) {
  Handle(TColgp_HArray1OfPnt) arr = new TColgp_HArray1OfPnt(1, pts.size());
  for (int k = 0; k < pts.size(); ++k) arr->SetValue(k + 1, pts[k]);
  Handle(TColStd_HArray1OfReal) par = new TColStd_HArray1OfReal(1, u.size());
  for (int k = 0; k < u.size(); ++k) par->SetValue(k + 1, u[k]);
  GeomAPI_Interpolate ip(arr, par, Standard_True, 1e-6);
  ip.Perform();
  if (!ip.IsDone()) return TopoDS_Wire();
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ip.Curve()).Edge()).Wire();
}

static QString secKey(const QVector<Sec>& s, double d) {
  QString k = QString("loft|%1").arg(d, 0, 'f', 3);
  for (const Sec& c : s)
    k += QString("|%1,%2,%3,%4,%5,%6,%7,%8,%9")
             .arg(c.x, 0, 'f', 2).arg(c.hb, 0, 'f', 2).arg(c.hm, 0, 'f', 2).arg(c.ht, 0, 'f', 2)
             .arg(c.zb, 0, 'f', 2).arg(c.zm, 0, 'f', 2).arg(c.zt, 0, 'f', 2).arg(c.rb, 0, 'f', 2).arg(c.rt, 0, 'f', 2);
  return k;
}

Sh loftOf(const QVector<Sec>& secs, double d) {
  if (secs.size() < 2) return Sh();
  return memo(secKey(secs, d), [&]() -> Sh {
    // moved in by d all round: the end sections come in along x too
    const double dir = secs.last().x > secs.first().x ? 1 : -1;
    const double x0 = secs.first().x + dir * d, x1 = secs.last().x - dir * d;
    // sections the moved ends have passed are left out, or the loft would fold back on itself
    QVector<Sec> use = {secs.first()};
    QVector<double> xs = {x0};
    for (int k = 1; k + 1 < secs.size(); ++k)
      if ((secs[k].x - x0) * dir > 0.5 && (x1 - secs[k].x) * dir > 0.5) {
        use << secs[k];
        xs << secs[k].x;
      }
    use << secs.last();
    xs << x1;
    QVector<QVector<gp_Pnt>> all;
    for (int k = 0; k < use.size(); ++k) all << sectionPoints(use[k], d, xs[k]);
    const QVector<double> u = sharedParams(all);
    for (int ruled = 0; ruled < 2; ++ruled) {
      try {
        BRepOffsetAPI_ThruSections ts(Standard_True, ruled ? Standard_True : Standard_False, 1e-4);
        ts.CheckCompatibility(Standard_False);
        ts.SetMaxDegree(3);
        bool ok = true;
        for (const QVector<gp_Pnt>& pts : all) {
          TopoDS_Wire w = sectionWire(pts, u);
          if (w.IsNull()) ok = false;
          else ts.AddWire(w);
        }
        if (!ok) continue;
        ts.Build();
        if (ts.IsDone() && !ts.Shape().IsNull()) return ts.Shape();
      } catch (const Standard_Failure&) {
      }
    }
    return Sh();
  });
}

Sec sec(double x, double hb, double hm, double ht, double zb, double zm, double zt, double rb, double rt) {
  Sec c;
  c.x = x;
  c.hb = hb;
  c.hm = hm;
  c.ht = ht;
  c.zb = zb;
  c.zm = zm;
  c.zt = zt;
  c.rb = rb;
  c.rt = rt;
  return c;
}

QVector<Sec> scaledSecs(QVector<Sec> v, double s, double dz) {
  for (Sec& c : v) {
    c.x *= s;
    c.hb *= s;
    c.hm *= s;
    c.ht *= s;
    c.zb = c.zb * s + dz;
    c.zm = c.zm * s + dz;
    c.zt = c.zt * s + dz;
    c.rb *= s;
    c.rt *= s;
  }
  return v;
}

// cutters for shallow grooves (panel gaps): the slabs less the body moved in by the depth. They reach out past
// the skin, so the cut shares no face with the body (shared curved faces make a boolean very slow)
Sh grooves(const Sh& outerIn, const QVector<Sh>& slabs) {
  if (outerIn.IsNull() || slabs.isEmpty()) return Sh();
  return cut(fuse(slabs), {outerIn});
}

// ================================================================== rims

// the hole in the middle: the motor's shaft, an N20 shaft, or an M3 screw as axle
QVector<Sh> rimBore(double w, int hub, double tol, double hubIn) {
  const double h = w / 2, y0 = -h - hubIn;
  QVector<Sh> bore;
  if (hub == HubTT) {
    // the yellow motor's shaft: 5.4 round with flats 3.7 apart, 9 long; an M2 screw holds the wheel on
    Sh d = common(cylY(0, 0, 2.7 + tol / 2, y0 - 1, y0 + 9.2), box(-1.85 - tol / 2, y0 - 2, -5, 1.85 + tol / 2, y0 + 10, 5));
    bore << d << cylY(0, 0, 1.1, y0, h + 1) << cylY(0, 0, 2.6, h - 2.5, h + 1);
  } else if (hub == HubN20) {
    Sh d = common(cylY(0, 0, 1.5 + tol / 2, y0 - 1, y0 + 8), box(-5, y0 - 2, -5, 1.0 + tol / 2, y0 + 10, 5));
    bore << d << cylY(0, 0, 1.0, y0, h + 1) << cylY(0, 0, 1.7 + tol / 2, h - 6, h + 1);
  } else {
    // free wheel on an M3 screw; the head sits in a recess on the outer face
    bore << cylY(0, 0, 1.7 + tol / 2, y0 - 1, h + 1) << cylY(0, 0, 3.2, h - 2.6, h + 1);
  }
  return bore;
}

// a spoke from radius r0 to r1 at angle a (in the wheel's plane XZ), widths w0 -> w1, between y0 and y1
static Sh spoke(double a, double r0, double r1, double w0, double w1, double y0, double y1) {
  const double c = std::cos(a), s = std::sin(a), px = -s, pz = c;
  auto P = [&](double r, double off) { return P2{r * c + off * px, r * s + off * pz, 0}; };
  return prism({P(r0, -w0 / 2), P(r1, -w1 / 2), P(r1, w1 / 2), P(r0, w0 / 2)}, 0, y0, y1);
}

// the rim face and barrel of the detailed designs (axis y, outer face at +w/2), without the bore
Sh rimDesign(double dRim, double w, double hubIn, int design, int seats) {
  const double R = dRim / 2, h = w / 2;
  QVector<Sh> parts;
  const double barrel = design == 3 ? 1.8 : 1.6;
  parts << cut(cylY(0, 0, R, -h, h), {cylY(0, 0, R - barrel, -h - 1, h + 1)});
  // bead lips keep the tyre on; the outer one is a wide polished lip (the "deep dish" step)
  parts << cut(cylY(0, 0, R + 1.6, -h, -h + 1.4), {cylY(0, 0, R - 1, -h - 1, h + 1)});
  const double lipIn = design == 3 ? R - 1 : R - std::clamp(0.1 * R, 2.2, 4.0);
  parts << cut(cylY(0, 0, R + 1.6, h - 1.4, h), {cylY(0, 0, lipIn, -h - 1, h + 1)});
  if (seats == 2) parts << cut(cylY(0, 0, R + 1.6, -1, 1), {cylY(0, 0, R - 1, -h - 1, h + 1)});

  const double hr = std::clamp(R * 0.3, 5.0, 8.5);                        // hub boss
  const double dd = design == 3 ? std::clamp(0.2 * w, 1.5, 4.0) : std::clamp(0.3 * w, 2.5, 7.0);  // how deep the face sits
  const double t = design == 3 ? 2.0 : 2.4;                               // spoke / disc thickness
  const double y1 = h - dd, y0 = y1 - t;
  const double rIn = R - barrel + 0.2;
  if (design == 3) {
    // steel truck wheel: a disc with round holes, a raised hub ring and wheel nuts
    Sh disc = cylY(0, 0, rIn, y0, y1);
    QVector<Sh> holes;
    const int n = 8;
    const double rr = (rIn + hr + 2) / 2, rh = std::max(1.2, std::min((rIn - hr - 2) / 2 - 0.9, rr * std::sin(M_PI / n) - 1.2));
    for (int k = 0; k < n; ++k) {
      const double a = 2 * M_PI * k / n + M_PI / n;
      holes << cylY(rr * std::cos(a), rr * std::sin(a), rh, y0 - 1, y1 + 1);
    }
    parts << cut(disc, holes);
    parts << cut(cylY(0, 0, hr + 2, y1 - 0.1, y1 + 1.2), {cylY(0, 0, hr - 0.4, y1 - 1, y1 + 2)});  // hub ring
    for (int k = 0; k < 8; ++k) {
      const double a = 2 * M_PI * k / 8;
      parts << cylY((hr + 0.9) * std::cos(a), (hr + 0.9) * std::sin(a), 0.85, y1, y1 + 1.6);  // nuts
    }
  } else {
    const int n = design == 1 ? 10 : design == 2 ? 6 : 5;
    double w0, w1;
    if (design == 1) {
      w0 = std::max(2.2, 0.17 * R);
      w1 = std::max(1.6, 0.1 * R);
    } else if (design == 2) {
      w0 = std::max(4.0, 0.36 * R);
      w1 = std::max(3.0, 0.27 * R);
    } else {
      w0 = std::max(3.4, 0.3 * R);
      w1 = std::max(2.4, 0.18 * R);
    }
    for (int k = 0; k < n; ++k) {
      const double a = 2 * M_PI * k / n + M_PI / 2;
      parts << spoke(a, hr - 0.8, rIn + 0.4, w0, w1, y0, y1);
      // the spokes rise toward the hub (concave face): a second, shorter layer
      parts << spoke(a, hr - 0.8, hr + 0.45 * (rIn - hr), w0, w0 * 0.85, y1 - 0.1, y1 + std::min(1.6, dd - 0.6));
    }
    // a ring behind the spokes ties them to the barrel
    parts << cut(cylY(0, 0, rIn + 0.1, y0, y0 + 1.2), {cylY(0, 0, rIn - 1.4, y0 - 1, y0 + 2)});
  }
  // the hub boss reaches the outer face (it carries the face when printing face down), with a centre cap and nuts
  parts << cylY(0, 0, hr, -h - hubIn, h);
  Sh r = fuse(parts);
  QVector<Sh> rec;
  if (design != 3)
    for (int k = 0; k < 5; ++k) {
      const double a = 2 * M_PI * k / 5 + M_PI / 2;
      rec << cylY(0.62 * hr * std::cos(a), 0.62 * hr * std::sin(a), std::max(0.6, 0.11 * hr), h - 0.8, h + 1);
    }
  rec << cut(cylY(0, 0, hr - 0.7, h - 0.4, h + 1), {cylY(0, 0, hr - 1.3, h - 2, h + 2)});  // cap ring line
  return cut(r, rec);
}

}  // namespace Kit
