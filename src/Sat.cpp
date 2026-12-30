// ChangCAD - parts as AutoCAD 3D solids (ACIS 7.0 text in DXF R2000 3DSOLIDs). See Sat.h.
#include "Sat.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <OSD_Parallel.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>

#include <QDateTime>
#include <QHash>
#include <QLocale>
#include <QSaveFile>

#include <array>
#include <cmath>
#include <vector>

namespace Sat {
namespace {

// a number as ACIS writes it: whole numbers plain, others in the fewest digits that read back the same, exponents in
// three digits (1e-006)
QByteArray num(double v) {
  if (!std::isfinite(v) || v == 0) return "0";
  if (v == std::floor(v) && std::abs(v) < 1e15) return QByteArray::number(qint64(v));
  QByteArray s = QString::number(v, 'g', QLocale::FloatingPointShortest).toLatin1();
  const int e = s.indexOf('e');
  if (e >= 0) {
    QByteArray x = s.mid(e + 1);
    char sign = '+';
    if (!x.isEmpty() && (x[0] == '-' || x[0] == '+')) sign = x[0], x = x.mid(1);
    while (x.size() < 3) x.prepend('0');
    s = s.left(e) + 'e' + sign + x;
  }
  return s;
}
QByteArray xyz(const gp_XYZ& p) { return num(p.X()) + ' ' + num(p.Y()) + ' ' + num(p.Z()); }
QByteArray ptr(int i) { return '$' + QByteArray::number(i); }

// the records of one body; a pointer is "$<record>", "$-1" for none
struct Doc {
  struct Rec {
    const char* type;
    std::vector<QByteArray> t;
  };
  std::vector<Rec> r;
  int add(const char* type, std::vector<QByteArray> t) {
    r.push_back({type, std::move(t)});
    return int(r.size()) - 1;
  }
  void set(int rec, int tok, int to) { r[size_t(rec)].t[size_t(tok)] = ptr(to); }
};

// knot runs of a B-spline as ACIS keeps them: each value with its repeats, one fewer at either end
void knots(std::vector<QByteArray>& t, const TColStd_Array1OfReal& k, const TColStd_Array1OfInteger& m) {
  for (int i = k.Lower(); i <= k.Upper(); ++i) {
    t.push_back(num(k(i)));
    t.push_back(QByteArray::number(m(i) - (i == k.Lower() || i == k.Upper() ? 1 : 0)));
  }
}

struct Builder {
  Doc d;
  int shell = -1, lastLump = -1, lastFace = -1;
  TopTools_IndexedMapOfShape edgeMap, vertMap;
  QHash<int, int> edgeRec, vertRec;
  QHash<int, std::vector<int>> edgeUses;
  int faces = 0, skipped = 0;

  Builder() { d.add("body", {"$-1", "$-1", "$-1", "$-1"}); }

  void newLump() {
    const int l = d.add("lump", {"$-1", "$-1", "$-1", "$0"});
    const int s = d.add("shell", {"$-1", "$-1", "$-1", "$-1", "$-1", ptr(l)});
    d.set(l, 2, s);
    d.set(lastLump < 0 ? 0 : lastLump, 1, l);
    lastLump = l, shell = s, lastFace = -1;
  }

  // the face's surface; -1 when it has none that can be written. flip: the surface's normal points into the solid
  int surface(const TopoDS_Face& f, bool& flip) {
    TopLoc_Location loc;
    Handle(Geom_Surface) S = BRep_Tool::Surface(f, loc);
    if (S.IsNull()) return -1;
    if (!loc.IsIdentity()) S = Handle(Geom_Surface)::DownCast(S->Transformed(loc.Transformation()));
    while (auto rt = Handle(Geom_RectangularTrimmedSurface)::DownCast(S)) S = rt->BasisSurface();
    flip = false;
    const std::vector<QByteArray> tail = {"I", "I", "I", "I"};
    auto with = [&](std::vector<QByteArray> t, const char* sense) {
      t.push_back(sense);
      t.insert(t.end(), tail.begin(), tail.end());
      return t;
    };
    if (auto pl = Handle(Geom_Plane)::DownCast(S)) {
      const gp_Ax3& a = pl->Position();
      const gp_XYZ n = a.XDirection().XYZ().Crossed(a.YDirection().XYZ());
      return d.add("plane-surface", with({"$-1", xyz(a.Location().XYZ()), xyz(n), xyz(a.XDirection().XYZ())}, "forward_v"));
    }
    if (auto c = Handle(Geom_CylindricalSurface)::DownCast(S)) {
      const gp_Ax3& a = c->Position();
      flip = !a.Direct();
      return d.add("cone-surface", with({"$-1", xyz(a.Location().XYZ()), xyz(a.Direction().XYZ()), xyz(a.XDirection().XYZ() * c->Radius()),
                                         "1", "I", "I", "0", "1", num(c->Radius())},
                                        "forward"));
    }
    if (auto c = Handle(Geom_ConicalSurface)::DownCast(S)) {
      const gp_Ax3& a = c->Position();
      flip = !a.Direct();
      const double ang = c->SemiAngle();
      double R = c->RefRadius();
      gp_XYZ at = a.Location().XYZ();
      if (R < 1e-9) {  // the reference circle at the apex: move it to the middle of the face
        double u0, u1, v0, v1;
        BRepTools::UVBounds(f, u0, u1, v0, v1);
        const double vm = 0.5 * (std::fabs(v1) > std::fabs(v0) ? v1 : v0);
        at += a.Direction().XYZ() * (vm * std::cos(ang));
        R += vm * std::sin(ang);
        if (R < 1e-9) return -1;
      }
      return d.add("cone-surface", with({"$-1", xyz(at), xyz(a.Direction().XYZ()), xyz(a.XDirection().XYZ() * R), "1", "I", "I",
                                         num(std::sin(ang)), num(std::cos(ang)), num(R)},
                                        "forward"));
    }
    if (auto sp = Handle(Geom_SphericalSurface)::DownCast(S)) {
      const gp_Ax3& a = sp->Position();
      flip = !a.Direct();
      return d.add("sphere-surface", with({"$-1", xyz(a.Location().XYZ()), num(sp->Radius()), xyz(a.XDirection().XYZ()), xyz(a.Direction().XYZ())},
                                          "forward_v"));
    }
    if (auto tr = Handle(Geom_ToroidalSurface)::DownCast(S)) {
      const gp_Ax3& a = tr->Position();
      flip = !a.Direct();
      return d.add("torus-surface", with({"$-1", xyz(a.Location().XYZ()), xyz(a.Direction().XYZ()), num(tr->MajorRadius()),
                                          num(tr->MinorRadius()), xyz(a.XDirection().XYZ())},
                                         "forward_v"));
    }
    // anything else as an exact B-spline (or one within a hundredth of a micron)
    Handle(Geom_BSplineSurface) b;
    try {
      b = GeomConvert::SurfaceToBSplineSurface(S);
    } catch (const Standard_Failure&) {
    }
    if (b.IsNull()) {
      double u0, u1, v0, v1;
      BRepTools::UVBounds(f, u0, u1, v0, v1);
      Handle(Geom_RectangularTrimmedSurface) tr = new Geom_RectangularTrimmedSurface(S, u0, u1, v0, v1);
      GeomConvert_ApproxSurface ap(tr, 1e-5, GeomAbs_C1, GeomAbs_C1, 9, 9, 200, 0);
      if (!ap.HasResult()) return -1;
      b = ap.Surface();
    } else {
      b = Handle(Geom_BSplineSurface)::DownCast(b->Copy());
    }
    if (b->IsUPeriodic()) b->SetUNotPeriodic();
    if (b->IsVPeriodic()) b->SetVNotPeriodic();
    // ACIS splines start and end on their end poles
    if (b->UMultiplicity(1) <= b->UDegree() || b->UMultiplicity(b->NbUKnots()) <= b->UDegree() || b->VMultiplicity(1) <= b->VDegree() ||
        b->VMultiplicity(b->NbVKnots()) <= b->VDegree()) {
      double u0, u1, v0, v1;
      b->Bounds(u0, u1, v0, v1);
      b->Segment(u0, u1, v0, v1);
    }
    const bool rational = b->IsURational() || b->IsVRational();
    std::vector<QByteArray> t = {"$-1", "forward", "{", "exactsur", "full", rational ? "nurbs" : "nubs", QByteArray::number(b->UDegree()),
                                 QByteArray::number(b->VDegree())};
    if (rational) t.push_back("both");
    t.push_back(b->IsUClosed() ? "closed" : "open");
    t.push_back(b->IsVClosed() ? "closed" : "open");
    t.push_back("none"), t.push_back("none");
    t.push_back(QByteArray::number(b->NbUKnots())), t.push_back(QByteArray::number(b->NbVKnots()));
    TColStd_Array1OfReal uk(1, b->NbUKnots()), vk(1, b->NbVKnots());
    TColStd_Array1OfInteger um(1, b->NbUKnots()), vm(1, b->NbVKnots());
    b->UKnots(uk), b->UMultiplicities(um), b->VKnots(vk), b->VMultiplicities(vm);
    knots(t, uk, um);
    knots(t, vk, vm);
    for (int j = 1; j <= b->NbVPoles(); ++j)
      for (int i = 1; i <= b->NbUPoles(); ++i) {
        t.push_back(xyz(b->Pole(i, j).XYZ()));
        if (rational) t.push_back(num(b->Weight(i, j)));
      }
    for (const char* w : {"0", "0", "0", "0", "0", "0", "0", "I", "I", "I", "I", "}", "I", "I", "I", "I"}) t.push_back(w);
    return d.add("spline-surface", std::move(t));
  }

  // the edge's curve, in the edge's own direction; t0, t1: where the edge starts and ends on it
  int curve(const TopoDS_Edge& e, const gp_Pnt& a, const gp_Pnt& b, double& t0, double& t1) {
    double f, l;
    TopLoc_Location loc;
    Handle(Geom_Curve) c = BRep_Tool::Curve(e, loc, f, l);
    if (c.IsNull()) return -1;
    if (!loc.IsIdentity()) c = Handle(Geom_Curve)::DownCast(c->Transformed(loc.Transformation()));
    while (auto tc = Handle(Geom_TrimmedCurve)::DownCast(c)) c = tc->BasisCurve();
    if (Handle(Geom_Line)::DownCast(c)) {
      const gp_Vec dv(a, b);
      const double len = dv.Magnitude();
      if (len < 1e-9) return -1;
      t0 = 0, t1 = len;
      return d.add("straight-curve", {"$-1", xyz(a.XYZ()), xyz(dv.XYZ() / len), "I", "I"});
    }
    // a circle or ellipse: its angle from the major axis, kept within one turn from 0
    auto turn = [&] {
      const double k = std::floor(f / (2 * M_PI));
      t0 = f - k * 2 * M_PI, t1 = l - k * 2 * M_PI;
    };
    if (auto ci = Handle(Geom_Circle)::DownCast(c)) {
      const gp_Ax2& ax = ci->Position();
      turn();
      return d.add("ellipse-curve", {"$-1", xyz(ax.Location().XYZ()), xyz(ax.Direction().XYZ()), xyz(ax.XDirection().XYZ() * ci->Radius()), "1", "I", "I"});
    }
    if (auto el = Handle(Geom_Ellipse)::DownCast(c)) {
      const gp_Ax2& ax = el->Position();
      turn();
      return d.add("ellipse-curve", {"$-1", xyz(ax.Location().XYZ()), xyz(ax.Direction().XYZ()), xyz(ax.XDirection().XYZ() * el->MajorRadius()),
                                     num(el->MinorRadius() / el->MajorRadius()), "I", "I"});
    }
    Handle(Geom_BSplineCurve) bs;
    try {
      if (auto b0 = Handle(Geom_BSplineCurve)::DownCast(c)) {
        bs = Handle(Geom_BSplineCurve)::DownCast(b0->Copy());
        if (bs->IsPeriodic()) bs->SetNotPeriodic();
        if (f > bs->FirstParameter() + 1e-12 || l < bs->LastParameter() - 1e-12 || bs->Multiplicity(1) <= bs->Degree() ||
            bs->Multiplicity(bs->NbKnots()) <= bs->Degree())
          bs->Segment(std::max(f, bs->FirstParameter()), std::min(l, bs->LastParameter()));
      } else {
        bs = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c, f, l));
        if (bs.IsNull()) return -1;
        if (bs->IsPeriodic()) bs->SetNotPeriodic();
        if (bs->Multiplicity(1) <= bs->Degree() || bs->Multiplicity(bs->NbKnots()) <= bs->Degree())
          bs->Segment(bs->FirstParameter(), bs->LastParameter());
      }
    } catch (const Standard_Failure&) {
      return -1;
    }
    if (bs.IsNull()) return -1;
    t0 = bs->FirstParameter(), t1 = bs->LastParameter();
    const bool rational = bs->IsRational();
    std::vector<QByteArray> t = {"$-1", "forward", "{", "exactcur", "full", rational ? "nurbs" : "nubs", QByteArray::number(bs->Degree()), "open",
                                 QByteArray::number(bs->NbKnots())};
    TColStd_Array1OfReal k(1, bs->NbKnots());
    TColStd_Array1OfInteger m(1, bs->NbKnots());
    bs->Knots(k), bs->Multiplicities(m);
    knots(t, k, m);
    for (int i = 1; i <= bs->NbPoles(); ++i) {
      t.push_back(xyz(bs->Pole(i).XYZ()));
      if (rational) t.push_back(num(bs->Weight(i)));
    }
    for (const char* w : {"0", "null_surface", "null_surface", "nullbs", "nullbs", "I", "I", "0", "0", "0", "F", "1", "F", "0", "}", "I", "I"})
      t.push_back(w);
    return d.add("intcurve-curve", std::move(t));
  }

  int vertex(const TopoDS_Vertex& v) {
    int i = vertMap.FindIndex(v);
    if (!i) i = vertMap.Add(v);
    if (vertRec.contains(i)) return vertRec.value(i);
    const int pt = d.add("point", {"$-1", xyz(BRep_Tool::Pnt(v).XYZ())});
    const int r = d.add("vertex", {"$-1", "$-1", ptr(pt)});
    vertRec.insert(i, r);
    return r;
  }

  void face(const TopoDS_Face& f) {
    bool flip = false;
    const int surf = surface(f, flip);
    if (surf < 0) {
      ++skipped;
      return;
    }
    const bool rev = (f.Orientation() == TopAbs_REVERSED) != flip;
    // loops: the wires without their seams and collapsed edges (ACIS keeps neither), the outer one first
    std::vector<TopoDS_Wire> wires;
    const TopoDS_Wire outer = BRepTools::OuterWire(f);
    if (!outer.IsNull()) wires.push_back(outer);
    for (TopoDS_Iterator it(f); it.More(); it.Next())
      if (it.Value().ShapeType() == TopAbs_WIRE && !it.Value().IsSame(outer)) wires.push_back(TopoDS::Wire(it.Value()));
    // a seam: an edge the face uses twice (both ways round). One with two curves on the surface that the face uses
    // only once (a half cylinder cut along the cylinder's seam line) is a real edge and stays
    TopTools_DataMapOfShapeInteger uses;
    for (TopExp_Explorer ex(f, TopAbs_EDGE); ex.More(); ex.Next()) {
      if (const Standard_Integer* n = uses.Seek(ex.Current())) uses.Bind(ex.Current(), *n + 1);
      else uses.Bind(ex.Current(), 1);
    }
    std::vector<std::vector<TopoDS_Edge>> loops;
    for (const TopoDS_Wire& w : wires) {
      std::vector<std::vector<TopoDS_Edge>> chains(1);
      for (BRepTools_WireExplorer we(w, f); we.More(); we.Next()) {
        const TopoDS_Edge& e = we.Current();
        const Standard_Integer* n = uses.Seek(e);
        if (BRep_Tool::Degenerated(e) || (BRep_Tool::IsClosed(e, f) && n && *n >= 2)) {
          if (!chains.back().empty()) chains.emplace_back();
          continue;
        }
        chains.back().push_back(e);
      }
      if (chains.back().empty()) chains.pop_back();
      // a chain cut by the start of the wire goes on at its end
      if (chains.size() > 1) {
        auto& first = chains.front();
        auto& last = chains.back();
        const gp_Pnt lastEnd = BRep_Tool::Pnt(TopExp::LastVertex(last.back(), true));
        const gp_Pnt firstStart = BRep_Tool::Pnt(TopExp::FirstVertex(first.front(), true));
        const gp_Pnt lastStart = BRep_Tool::Pnt(TopExp::FirstVertex(last.front(), true));
        if (lastEnd.Distance(firstStart) < 1e-6 && lastStart.Distance(lastEnd) > 1e-6) {
          last.insert(last.end(), first.begin(), first.end());
          chains.erase(chains.begin());
        }
      }
      for (auto& ch : chains) loops.push_back(std::move(ch));
    }
    const int fr = d.add("face", {"$-1", "$-1", "$-1", ptr(shell), "$-1", ptr(surf), rev ? "reversed" : "forward", "single"});
    const int before = lastFace;
    d.set(lastFace < 0 ? shell : lastFace, lastFace < 0 ? 3 : 1, fr);
    lastFace = fr;
    int lastLoop = -1, written = 0;
    for (const auto& ch : loops) {
      const int lp = d.add("loop", {"$-1", "$-1", "$-1", ptr(fr)});
      std::vector<int> co;
      for (const TopoDS_Edge& e : ch) {
        const TopoDS_Edge fe = TopoDS::Edge(e.Oriented(TopAbs_FORWARD));
        TopoDS_Vertex v0, v1;
        TopExp::Vertices(fe, v0, v1);
        if (v0.IsNull() || v1.IsNull()) continue;
        int ei = edgeMap.FindIndex(fe);
        if (!ei) ei = edgeMap.Add(fe);
        int er = edgeRec.value(ei, -1);
        if (er < 0) {
          double t0 = 0, t1 = 0;
          const int cv = curve(fe, BRep_Tool::Pnt(v0), BRep_Tool::Pnt(v1), t0, t1);
          if (cv < 0) continue;
          const int va = vertex(v0), vb = v1.IsSame(v0) ? va : vertex(v1);
          er = d.add("edge", {"$-1", ptr(va), num(t0), ptr(vb), num(t1), "$-1", ptr(cv), "forward", "@7 unknown"});
          for (int v : {va, vb})
            if (d.r[size_t(v)].t[1] == "$-1") d.set(v, 1, er);
          edgeRec.insert(ei, er);
        }
        const int c = d.add("coedge", {"$-1", "$-1", "$-1", "$-1", ptr(er), e.Orientation() == TopAbs_REVERSED ? "reversed" : "forward", ptr(lp), "$-1"});
        // the uses of one edge point at each other in a ring
        std::vector<int>& ring = edgeUses[ei];
        ring.push_back(c);
        if (ring.size() == 1) d.set(er, 5, c);
        else
          for (size_t k = 0; k < ring.size(); ++k) d.set(ring[k], 3, ring[(k + 1) % ring.size()]);
        co.push_back(c);
      }
      if (co.empty()) continue;  // left unlinked
      for (size_t k = 0; k < co.size(); ++k) {
        d.set(co[k], 1, co[(k + 1) % co.size()]);
        d.set(co[k], 2, co[(k + co.size() - 1) % co.size()]);
      }
      d.set(lp, 2, co[0]);
      d.set(lastLoop < 0 ? fr : lastLoop, lastLoop < 0 ? 2 : 1, lp);
      lastLoop = lp;
      ++written;
    }
    if (!loops.empty() && !written) {  // it had edges but none could be written: leave the face out
      d.r[size_t(before < 0 ? shell : before)].t[before < 0 ? 3 : 1] = "$-1";
      lastFace = before;
      ++skipped;
      return;
    }
    ++faces;
  }

  QByteArray text() const {
    QByteArray o;
    o.reserve(int(d.r.size()) * 90 + 200);
    const QByteArray date = QLocale::c().toString(QDateTime::currentDateTime(), "ddd MMM dd hh:mm:ss yyyy").toLatin1();
    o += "700 0 1 0\n8 ChangCAD 8 ACIS 7.0 " + QByteArray::number(date.size()) + ' ' + date + "\n1 9.9999999999999995e-007 1e-010\n";
    for (const Doc::Rec& r : d.r) {
      o += r.type;
      o += " $-1 -1";
      for (const QByteArray& t : r.t) o += ' ' + t;
      o += " #\n";
    }
    o += "End-of-ACIS-data\n";
    return o;
  }
};

// ---------------------------------------------------------------- the DXF R2000 drawing around the solids

// AutoCAD colour index nearest to a colour (the standard 256: 10..249 laid out by hue, value and grey)
int aci(const QColor& c) {
  static const std::array<QColor, 256> tab = [] {
    std::array<QColor, 256> t;
    const QColor base[10] = {QColor(0, 0, 0),     QColor(255, 0, 0),   QColor(255, 255, 0),   QColor(0, 255, 0),     QColor(0, 255, 255),
                             QColor(0, 0, 255),   QColor(255, 0, 255), QColor(255, 255, 255), QColor(128, 128, 128), QColor(192, 192, 192)};
    for (int i = 0; i < 10; ++i) t[size_t(i)] = base[i];
    for (int i = 10; i < 250; ++i) {
      const int hue = (i - 10) / 10 * 15, k = (i - 10) % 10;
      const double v = std::array<double, 5>{1.0, 0.8, 0.6, 0.5, 0.3}[size_t(k / 2)];
      t[size_t(i)] = QColor::fromHsvF(hue / 360.0, k % 2 ? 0.5 : 1.0, v);
    }
    const int grey[6] = {51, 80, 105, 130, 190, 255};
    for (int i = 0; i < 6; ++i) t[size_t(250 + i)] = QColor(grey[i], grey[i], grey[i]);
    return t;
  }();
  int best = 7;
  double bd = 1e18;
  for (int i = 1; i < 256; ++i) {
    const double dr = c.red() - tab[size_t(i)].red(), dg = c.green() - tab[size_t(i)].green(), db = c.blue() - tab[size_t(i)].blue();
    const double dd = 2 * dr * dr + 4 * dg * dg + 3 * db * db;
    if (dd < bd) bd = dd, best = i;
  }
  return best;
}

// a name AutoCAD takes: none of < > / \ " : ; ? * | , = `, letters outside the code page as \U+XXXX
QByteArray layerName(const QString& s) {
  QString n = s.trimmed();
  for (QChar& ch : n)
    if (QString("<>/\\\":;?*|,=`").contains(ch) || ch.unicode() < 32) ch = '-';
  if (n.isEmpty()) n = "ChangCAD";
  QByteArray o;
  for (QChar ch : n)
    o += ch.unicode() < 128 ? QByteArray(1, char(ch.unicode())) : "\\U+" + QByteArray::number(ch.unicode(), 16).toUpper().rightJustified(4, '0');
  return o;
}

// SAT lines as AutoCAD stores them in a DXF: each character but a space turned (159 - c), an A's code (^) followed by a
// space; one line per group 1, a longer one carried on in group 3 pieces that never start or end on a space or a ^
void satGroups(QByteArray& out, const QByteArray& sat) {
  for (const QByteArray& line : sat.split('\n')) {
    if (line.isEmpty()) continue;
    QByteArray enc;
    enc.reserve(line.size() + 8);
    for (char ch : line) {
      const unsigned char c = static_cast<unsigned char>(ch);
      if (c == ' ' || c >= 128) enc += char(c);
      else enc += char(159 - c);
      if (c == 'A') enc += ' ';
    }
    bool first = true;
    while (!enc.isEmpty()) {
      int cut = int(enc.size());
      if (cut > 255) {
        cut = 255;
        while (cut > 1 && (enc[cut - 1] == ' ' || enc[cut - 1] == '^' || enc[cut] == ' ')) --cut;
        if (cut <= 1) cut = 255;
      }
      out += first ? "  1\n" : "  3\n";
      out += enc.left(cut);
      out += '\n';
      enc = enc.mid(cut);
      first = false;
    }
  }
}

}  // namespace

QByteArray solid(const TopoDS_Shape& s, int* faces, int* skipped) {
  Builder b;
  try {
    for (TopExp_Explorer sh(s, TopAbs_SHELL); sh.More(); sh.Next()) {
      b.newLump();
      for (TopExp_Explorer fx(sh.Current(), TopAbs_FACE); fx.More(); fx.Next()) b.face(TopoDS::Face(fx.Current()));
    }
  } catch (const Standard_Failure&) {
    b.faces = 0;
  }
  if (faces) *faces = b.faces;
  if (skipped) *skipped = b.skipped;
  return b.faces ? b.text() : QByteArray();
}

bool writeDxf(const QString& path, const QVector<Part>& parts, QString* err, Stats* st) {
  // the pieces: each closed solid of each part; what is left over (open faces) as a mesh
  struct Piece {
    int part = 0;
    TopoDS_Shape shape;
    bool closed = true;
    QByteArray sat;
  };
  std::vector<Piece> pieces;
  Bnd_Box all;
  for (int i = 0; i < parts.size(); ++i) {
    const TopoDS_Shape& s = parts[i].shape;
    if (s.IsNull()) continue;
    BRepBndLib::Add(s, all);
    for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) pieces.push_back({i, ex.Current(), true, {}});
    for (TopExp_Explorer ex(s, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) pieces.push_back({i, ex.Current(), false, {}});
  }
  // the solids described side by side on every core (reading the shapes only)
  OSD_Parallel::For(0, int(pieces.size()), [&](int i) {
    Piece& p = pieces[size_t(i)];
    if (!p.closed) return;
    int n = 0, gone = 0;
    p.sat = solid(p.shape, &n, &gone);
    if (gone) p.sat.clear();  // a face that cannot be described: the solid would not close
  });

  // layers, one per part layer name, coloured as its first part
  QVector<QByteArray> layers;
  QVector<int> layerColor, layerOf(parts.size());
  QHash<QByteArray, int> layerIdx;
  for (int i = 0; i < parts.size(); ++i) {
    const QByteArray n = layerName(parts[i].layer.isEmpty() ? parts[i].name : parts[i].layer);
    if (!layerIdx.contains(n.toUpper())) {
      layerIdx.insert(n.toUpper(), int(layers.size()));
      layers << n;
      layerColor << aci(parts[i].color.isValid() ? parts[i].color : QColor(200, 200, 200));
    }
    layerOf[i] = layerIdx.value(n.toUpper());
  }

  // groups: the solids of one part selected together in CAD (Ctrl+Shift+A or PICKSTYLE turns it off), named after it
  struct Group {
    QByteArray handle, name, desc;
    QVector<QByteArray> members;
  };
  QVector<Group> groups;
  QHash<int, int> groupOf;
  for (const Part& p : parts)
    if (p.group >= 0 && !groupOf.contains(p.group)) {
      groupOf.insert(p.group, int(groups.size()));
      Group gr;
      gr.name = "CC" + QByteArray::number(groups.size() + 1).rightJustified(3, '0');
      gr.desc = layerName(p.name);
      groups << gr;
    }

  QByteArray o;
  o.reserve(1 << 20);
  auto g = [&](int code, const QByteArray& v) {
    o += QByteArray::number(code).rightJustified(3, ' ');
    o += '\n';
    o += v;
    o += '\n';
  };
  auto gn = [&](int code, double v) { g(code, num(v)); };
  int nextHandle = 0x30;
  auto handle = [&] { return QByteArray::number(nextHandle++, 16).toUpper(); };
  QByteArray body;  // the entities, written first so the number of handles is known for the header
  int solids = 0, meshed = 0;
  {
    QByteArray& save = o;
    QByteArray ents;
    std::swap(save, ents);
    // layer records come first in the handle range, then the groups
    QVector<QByteArray> layerHandle;
    for (int i = 0; i < layers.size(); ++i) layerHandle << handle();
    for (Group& gr : groups) gr.handle = handle();
    // an entity's own handle, and the group it is in (its reactor back to the group)
    auto head = [&](const char* type, int part) {
      const QByteArray h = handle();
      g(0, type), g(5, h);
      const int gi = groupOf.value(parts[part].group, -1);
      if (gi >= 0) {
        g(102, "{ACAD_REACTORS"), g(330, groups[gi].handle), g(102, "}");
        groups[gi].members << h;
      }
      g(330, "17");
    };
    for (Piece& p : pieces) {
      const QByteArray& layer = layers[layerOf[p.part]];
      if (!p.sat.isEmpty()) {
        head("3DSOLID", p.part), g(100, "AcDbEntity"), g(8, layer), g(100, "AcDbModelerGeometry"), g(70, "1");
        satGroups(o, p.sat);
        ++solids;
        continue;
      }
      // not a closed solid (or one that cannot be described): its faces as triangles, the inner sides hidden
      TopoDS_Shape m = BRepBuilderAPI_Copy(p.shape, Standard_True, Standard_False).Shape();
      Bnd_Box bb;
      BRepBndLib::Add(m, bb);
      BRepMesh_IncrementalMesh(m, std::clamp(std::sqrt(bb.SquareExtent()) * 0.0005, 0.05, 1.0), Standard_False, 0.35, Standard_True);
      bool any = false;
      for (TopExp_Explorer fx(m, TopAbs_FACE); fx.More(); fx.Next()) {
        const TopoDS_Face& f = TopoDS::Face(fx.Current());
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(f, loc);
        if (tri.IsNull()) continue;
        const gp_Trsf tr = loc.Transformation();
        for (int k = 1; k <= tri->NbTriangles(); ++k) {
          int a, b, c;
          tri->Triangle(k).Get(a, b, c);
          if (f.Orientation() == TopAbs_REVERSED) std::swap(b, c);
          const gp_Pnt q[3] = {tri->Node(a).Transformed(tr), tri->Node(b).Transformed(tr), tri->Node(c).Transformed(tr)};
          head("3DFACE", p.part), g(100, "AcDbEntity"), g(8, layer), g(100, "AcDbFace");
          for (int v = 0; v < 4; ++v) {
            const gp_Pnt& pt = q[std::min(v, 2)];
            gn(10 + v, pt.X()), gn(20 + v, pt.Y()), gn(30 + v, pt.Z());
          }
          any = true;
        }
      }
      if (any) ++meshed;
    }
    std::swap(save, ents);
    body = std::move(ents);
    // header and tables
    const QByteArray seed = QByteArray::number(nextHandle, 16).toUpper();
    gp_Pnt lo(0, 0, 0), hi(0, 0, 0);
    if (!all.IsVoid()) lo = all.CornerMin(), hi = all.CornerMax();
    g(0, "SECTION"), g(2, "HEADER");
    g(9, "$ACADVER"), g(1, "AC1015");
    g(9, "$DWGCODEPAGE"), g(3, "ANSI_1252");
    g(9, "$INSBASE"), gn(10, 0), gn(20, 0), gn(30, 0);
    g(9, "$EXTMIN"), gn(10, lo.X()), gn(20, lo.Y()), gn(30, lo.Z());
    g(9, "$EXTMAX"), gn(10, hi.X()), gn(20, hi.Y()), gn(30, hi.Z());
    g(9, "$LIMMIN"), gn(10, lo.X()), gn(20, lo.Y());
    g(9, "$LIMMAX"), gn(10, hi.X()), gn(20, hi.Y());
    g(9, "$CLAYER"), g(8, "0");
    g(9, "$LUNITS"), g(70, "2");
    g(9, "$INSUNITS"), g(70, "4");  // millimetres
    g(9, "$MEASUREMENT"), g(70, "1");
    g(9, "$HANDSEED"), g(5, seed);
    g(0, "ENDSEC");
    g(0, "SECTION"), g(2, "CLASSES"), g(0, "ENDSEC");
    g(0, "SECTION"), g(2, "TABLES");
    auto table = [&](const char* name, const char* h, int n) { g(0, "TABLE"), g(2, name), g(5, h), g(330, "0"), g(100, "AcDbSymbolTable"), g(70, QByteArray::number(n)); };
    auto rec = [&](const char* type, const QByteArray& h, const char* owner, const char* sub) {
      g(0, type), g(5, h), g(330, owner), g(100, "AcDbSymbolTableRecord"), g(100, sub);
    };
    // the view on opening: the whole model from above
    const double w = std::max(1.0, hi.X() - lo.X()), ht = std::max(1.0, hi.Y() - lo.Y());
    table("VPORT", "8", 1);
    rec("VPORT", "23", "8", "AcDbViewportTableRecord");
    g(2, "*Active"), g(70, "0"), gn(10, 0), gn(20, 0), gn(11, 1), gn(21, 1), gn(12, (lo.X() + hi.X()) / 2), gn(22, (lo.Y() + hi.Y()) / 2), gn(13, 0), gn(23, 0),
        gn(14, 10), gn(24, 10), gn(15, 10), gn(25, 10), gn(16, 0), gn(26, 0), gn(36, 1), gn(17, 0), gn(27, 0), gn(37, 0), gn(40, std::max(ht, w / 1.6) * 1.1),
        gn(41, 1.6), gn(42, 50), gn(43, 0), gn(44, 0), gn(50, 0), gn(51, 0), g(71, "0"), g(72, "1000"), g(73, "1"), g(74, "3"), g(75, "0"), g(76, "0"),
        g(77, "0"), g(78, "0"), g(281, "0"), g(65, "0"), gn(146, 0);
    g(0, "ENDTAB");
    table("LTYPE", "2", 3);
    for (const auto& [h, n] : {std::pair<const char*, const char*>{"24", "ByBlock"}, {"25", "ByLayer"}, {"26", "Continuous"}}) {
      rec("LTYPE", h, "2", "AcDbLinetypeTableRecord");
      g(2, n), g(70, "0"), g(3, QByteArray(n) == "Continuous" ? "Solid line" : ""), g(72, "65"), g(73, "0"), gn(40, 0);
    }
    g(0, "ENDTAB");
    table("LAYER", "1", int(layers.size()) + 1);
    rec("LAYER", "27", "1", "AcDbLayerTableRecord");
    g(2, "0"), g(70, "0"), g(62, "7"), g(6, "Continuous"), g(370, "-3"), g(390, "13");
    for (int i = 0; i < layers.size(); ++i) {
      if (layers[i] == "0") continue;
      rec("LAYER", layerHandle[i], "1", "AcDbLayerTableRecord");
      g(2, layers[i]), g(70, "0"), g(62, QByteArray::number(layerColor[i])), g(6, "Continuous"), g(370, "-3"), g(390, "13");
    }
    g(0, "ENDTAB");
    table("STYLE", "5", 1);
    rec("STYLE", "29", "5", "AcDbTextStyleTableRecord");
    g(2, "Standard"), g(70, "0"), gn(40, 0), gn(41, 1), gn(50, 0), g(71, "0"), gn(42, 2.5), g(3, "txt"), g(4, "");
    g(0, "ENDTAB");
    table("VIEW", "7", 0), g(0, "ENDTAB");
    table("UCS", "6", 0), g(0, "ENDTAB");
    table("APPID", "3", 1);
    rec("APPID", "2A", "3", "AcDbRegAppTableRecord");
    g(2, "ACAD"), g(70, "0");
    g(0, "ENDTAB");
    table("DIMSTYLE", "4", 1);
    g(100, "AcDbDimStyleTable");
    g(0, "DIMSTYLE"), g(105, "2B"), g(330, "4"), g(100, "AcDbSymbolTableRecord"), g(100, "AcDbDimStyleTableRecord");
    g(2, "Standard"), g(70, "0"), g(3, ""), g(4, ""), gn(40, 1), gn(41, 2.5), gn(42, 0.625), gn(43, 3.75), gn(44, 1.25), gn(140, 2.5), gn(141, 2.5),
        gn(147, 0.625), g(77, "1"), g(271, "2"), g(272, "2"), g(278, "44");
    g(0, "ENDTAB");
    table("BLOCK_RECORD", "9", 2);
    rec("BLOCK_RECORD", "17", "9", "AcDbBlockTableRecord");
    g(2, "*Model_Space"), g(340, "1A");
    rec("BLOCK_RECORD", "1B", "9", "AcDbBlockTableRecord");
    g(2, "*Paper_Space"), g(340, "1E");
    g(0, "ENDTAB");
    g(0, "ENDSEC");
    g(0, "SECTION"), g(2, "BLOCKS");
    for (const auto& [b, e, owner, name] : {std::tuple<const char*, const char*, const char*, const char*>{"18", "19", "17", "*Model_Space"},
                                            {"1C", "1D", "1B", "*Paper_Space"}}) {
      g(0, "BLOCK"), g(5, b), g(330, owner), g(100, "AcDbEntity");
      if (QByteArray(name) == "*Paper_Space") g(67, "1");
      g(8, "0"), g(100, "AcDbBlockBegin"), g(2, name), g(70, "0"), gn(10, 0), gn(20, 0), gn(30, 0), g(3, name), g(1, "");
      g(0, "ENDBLK"), g(5, e), g(330, owner), g(100, "AcDbEntity");
      if (QByteArray(name) == "*Paper_Space") g(67, "1");
      g(8, "0"), g(100, "AcDbBlockEnd");
    }
    g(0, "ENDSEC");
  }
  QByteArray tail;
  {
    std::swap(o, tail);
    g(0, "ENDSEC");
    g(0, "SECTION"), g(2, "OBJECTS");
    g(0, "DICTIONARY"), g(5, "A"), g(330, "0"), g(100, "AcDbDictionary"), g(281, "1");
    g(3, "ACAD_GROUP"), g(350, "C"), g(3, "ACAD_LAYOUT"), g(350, "D"), g(3, "ACAD_MLINESTYLE"), g(350, "10"), g(3, "ACAD_PLOTSTYLENAME"), g(350, "12");
    g(0, "DICTIONARY"), g(5, "C"), g(330, "A"), g(100, "AcDbDictionary"), g(281, "1");
    for (const Group& gr : groups)
      if (!gr.members.isEmpty()) g(3, gr.name), g(350, gr.handle);
    g(0, "DICTIONARY"), g(5, "D"), g(330, "A"), g(100, "AcDbDictionary"), g(281, "1"), g(3, "Layout1"), g(350, "1E"), g(3, "Model"), g(350, "1A");
    g(0, "DICTIONARY"), g(5, "10"), g(330, "A"), g(100, "AcDbDictionary"), g(281, "1"), g(3, "Standard"), g(350, "22");
    g(0, "ACDBDICTIONARYWDFLT"), g(5, "12"), g(330, "A"), g(100, "AcDbDictionary"), g(281, "1"), g(3, "Normal"), g(350, "13"),
        g(100, "AcDbDictionaryWithDefault"), g(340, "13");
    g(0, "ACDBPLACEHOLDER"), g(5, "13"), g(330, "12");
    for (const auto& [h, name, tab, blk, space] : {std::tuple<const char*, const char*, const char*, const char*, int>{"1A", "Model", "0", "17", 1024},
                                                   {"1E", "Layout1", "1", "1B", 0}}) {
      g(0, "LAYOUT"), g(5, h), g(330, "D"), g(100, "AcDbPlotSettings"), g(1, ""), g(4, "A3"), g(6, ""), gn(40, 7.5), gn(41, 20), gn(42, 7.5),
          gn(43, 20), gn(44, 420), gn(45, 297), gn(46, 0), gn(47, 0), gn(48, 0), gn(49, 0), gn(140, 0), gn(141, 0), gn(142, 1), gn(143, 1),
          g(70, QByteArray::number(space)), g(72, "1"), g(73, "0"), g(74, "5"), g(7, ""), g(75, "16"), g(76, "0"), g(77, "2"), g(78, "300"),
          gn(147, 1), gn(148, 0), gn(149, 0);
      g(100, "AcDbLayout"), g(1, name), g(70, "1"), g(71, tab), gn(10, 0), gn(20, 0), gn(11, 420), gn(21, 297), gn(12, 0), gn(22, 0), gn(32, 0),
          g(14, "1e+20"), g(24, "1e+20"), g(34, "1e+20"), g(15, "-1e+20"), g(25, "-1e+20"), g(35, "-1e+20"), gn(146, 0), gn(13, 0), gn(23, 0), gn(33, 0),
          gn(16, 1), gn(26, 0), gn(36, 0), gn(17, 0), gn(27, 1), gn(37, 0), g(76, "1"), g(330, blk);
    }
    for (const Group& gr : groups) {
      if (gr.members.isEmpty()) continue;
      g(0, "GROUP"), g(5, gr.handle), g(102, "{ACAD_REACTORS"), g(330, "C"), g(102, "}"), g(330, "C"), g(100, "AcDbGroup"), g(300, gr.desc),
          g(70, "0"), g(71, "1");
      for (const QByteArray& h : gr.members) g(340, h);
    }
    g(0, "MLINESTYLE"), g(5, "22"), g(102, "{ACAD_REACTORS"), g(330, "10"), g(102, "}"), g(330, "10"), g(100, "AcDbMlineStyle"), g(2, "Standard"),
        g(70, "0"), g(3, ""), g(62, "256"), gn(51, 90), gn(52, 90), g(71, "2"), gn(49, 0.5), g(62, "256"), g(6, "BYLAYER"), gn(49, -0.5), g(62, "256"),
        g(6, "BYLAYER");
    g(0, "ENDSEC");
    g(0, "EOF");
    std::swap(o, tail);
  }
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) {
    if (err) *err = file.errorString();
    return false;
  }
  file.write(o);
  file.write("  0\nSECTION\n  2\nENTITIES\n");
  file.write(body);
  file.write(tail);
  if (!file.commit()) {
    if (err) *err = file.errorString();
    return false;
  }
  if (st) st->solids = solids, st->meshed = meshed, st->layers = int(layers.size());
  if (!solids && !meshed) {
    if (err) *err = "ไม่มีชิ้นงานที่เป็นโซลิดให้ส่งออก";
    return false;
  }
  return true;
}

}  // namespace Sat
