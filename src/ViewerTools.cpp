// ChangCAD - 3D view: CAD plans under the model, snapping like other CAD programs, moving and
// copying parts (drag with the left button or the Move / Copy tools), and the building,
// aluminium and sheet tools.
#include "Viewer.h"

#include "Build.h"
#include "Plan.h"
#include "ViewerPrs.h"

#include <QApplication>
#include <QCursor>
#include <QLineF>
#include <QRegularExpression>

#include <AIS_Point.hxx>
#include <AIS_TextLabel.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp.hxx>
#include <Geom_CartesianPoint.hxx>
#include <gp_Quaternion.hxx>
#include <GProp_GProps.hxx>
#include <Graphic3d_AspectLine3d.hxx>
#include <Graphic3d_AspectText3d.hxx>
#include <Graphic3d_Text.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Prs3d_TextAspect.hxx>
#include <SelectMgr_EntityOwner.hxx>
#include <StdSelect_ViewerSelector3d.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <algorithm>
#include <cmath>

// ---------------------------------------------------------------- plan presentation
// Lines of a DXF plan, coloured and dashed like in the drawing, with its texts lying on the plan.
class PlanPrs : public AIS_InteractiveObject {
  DEFINE_STANDARD_RTTI_INLINE(PlanPrs, AIS_InteractiveObject)
public:
  std::shared_ptr<PlanData> data;
  QStringList hidden;
  double ox = 0, oy = 0, z = 0;
  bool dark = false;
  QString sig;
  int planId = 0;

  Standard_Boolean AcceptDisplayMode(const Standard_Integer m) const override { return m == 0; }

  // colours made for a black CAD screen are too light on the light background: darken them
  static Quantity_Color lineColor(const QColor& c, bool dark) {
    double r = c.redF(), g = c.greenF(), b = c.blueF();
    if (!dark) {
      double lum = 0.299 * r + 0.587 * g + 0.114 * b;
      double sat = std::max({r, g, b}) - std::min({r, g, b});
      if (lum > 0.8 && sat < 0.2) {
        r = g = b = 0.22;  // white / light grey layers
      } else if (lum > 0.45) {
        double k = 0.45 / lum;
        r *= k;
        g *= k;
        b *= k;
      }
    }
    return Quantity_Color(r, g, b, Quantity_TOC_sRGB);
  }

protected:
  void Compute(const Handle(PrsMgr_PresentationManager)&, const Handle(Prs3d_Presentation)& prs, const Standard_Integer) override {
    if (!data) return;
    int textBudget = 4000;
    for (const PlanLayer& L : data->layers) {
      if (hidden.contains(L.name)) continue;
      for (const PlanGroup& g : L.groups) {
        int nv = 0;
        auto steps = [](const Seg& s) {
          double sweep = std::abs(s.a[4] - s.a[3]);
          return std::clamp(int(std::ceil(sweep / 0.12)), 2, 96);
        };
        for (const Seg& s : g.segs) nv += s.t == 'L' ? 2 : 2 * steps(s);
        if (nv == 0) continue;
        Handle(Graphic3d_ArrayOfSegments) arr = new Graphic3d_ArrayOfSegments(nv);
        for (const Seg& s : g.segs) {
          if (s.t == 'L') {
            arr->AddVertex(gp_Pnt(s.a[0] - ox, s.a[1] - oy, z));
            arr->AddVertex(gp_Pnt(s.a[2] - ox, s.a[3] - oy, z));
          } else {
            int n = steps(s);
            auto at = [&](int k) {
              double a = s.a[3] + (s.a[4] - s.a[3]) * k / n;
              return gp_Pnt(s.a[0] + s.a[2] * std::cos(a) - ox, s.a[1] + s.a[2] * std::sin(a) - oy, z);
            };
            for (int k = 0; k < n; ++k) {
              arr->AddVertex(at(k));
              arr->AddVertex(at(k + 1));
            }
          }
        }
        static const Aspect_TypeOfLine types[] = {Aspect_TOL_SOLID, Aspect_TOL_DASH, Aspect_TOL_DOT, Aspect_TOL_DOTDASH};
        Handle(Graphic3d_Group) gr = prs->NewGroup();
        gr->SetGroupPrimitivesAspect(new Graphic3d_AspectLine3d(lineColor(g.color, dark), types[std::clamp(g.ltype, 0, 3)], 1.0));
        gr->AddPrimitiveArray(arr);
      }
      if (L.texts.isEmpty() || textBudget <= 0) continue;
      Handle(Graphic3d_AspectText3d) ta = new Graphic3d_AspectText3d(lineColor(L.color, dark), uiFontName().c_str(), 1.0, 0.0);
      ta->SetTextZoomable(true);
      Handle(Graphic3d_Group) tg = prs->NewGroup();
      tg->SetGroupPrimitivesAspect(ta);
      for (const PlanText& t : L.texts) {
        if (--textBudget < 0) break;
        if (t.s.trimmed().isEmpty()) continue;
        Handle(Graphic3d_Text) tx = new Graphic3d_Text(float(std::max(1.0, t.h)));
        tx->SetText(NCollection_String(t.s.toUtf8().constData()));
        gp_Pnt p(t.p.x() - ox, t.p.y() - oy, z + 0.5);
        tx->SetPosition(p);
        tx->SetOrientation(gp_Ax2(p, gp::DZ(), gp_Dir(std::cos(t.rot), std::sin(t.rot), 0)));
        tx->SetHorizontalAlignment(Graphic3d_HTA_LEFT);
        tx->SetVerticalAlignment(Graphic3d_VTA_BOTTOM);
        tg->AddText(tx, Standard_True);
      }
    }
  }
  void ComputeSelection(const Handle(SelectMgr_Selection)&, const Standard_Integer) override {}
};

QStringList Viewer::planHidden(const PlanRef& r) const { return r.hidden; }

double Viewer::planLevel() const {
  if (!model) return 0;
  for (const PlanRef& r : model->plans)
    if (r.visible) return r.z;
  return 0;
}

Plane3 Viewer::levelPlane(double dz) const {
  Plane3 p;
  p.o = gp_Pnt(0, 0, planLevel() + dz);
  return p;
}

void Viewer::plansChanged() {
  showPlans();
  fitGrid(false);
  redraw();
}

void Viewer::showPlans() {
  if (ctx.IsNull() || !model) return;
  QMap<int, Handle(AIS_InteractiveObject)> keep;
  QVector<Handle(AIS_InteractiveObject)> next;
  if (!asmMode) {
    for (const PlanRef& r : model->plans) {
      if (!r.visible || !model->planStore.contains(r.id)) continue;
      std::shared_ptr<PlanData> d = model->planStore[r.id]->data;
      if (!d) continue;
      QString sig = QString("%1|%2|%3|%4|%5|%6|%7")
                        .arg(r.id)
                        .arg(r.z)
                        .arg(model->planOx)
                        .arg(model->planOy)
                        .arg(r.hidden.join(QChar(1)))
                        .arg(quintptr(d.get()))
                        .arg(planOnDark);
      Handle(PlanPrs) found;
      for (auto& a : planAis) {
        Handle(PlanPrs) p = Handle(PlanPrs)::DownCast(a);
        if (!p.IsNull() && p->sig == sig) found = p;
      }
      if (found.IsNull()) {
        found = new PlanPrs();
        found->data = d;
        found->hidden = r.hidden;
        found->ox = model->planOx;
        found->oy = model->planOy;
        found->z = r.z;
        found->dark = planOnDark;
        found->sig = sig;
        found->planId = r.id;
        ctx->Display(found, 0, -1, Standard_False);
        needFull = true;
      }
      next.push_back(found);
    }
  }
  for (auto& a : planAis) {
    bool used = false;
    for (auto& b : next) used |= a == b;
    if (!used) {
      ctx->Remove(a, Standard_False);
      needFull = true;
    }
  }
  planAis = next;
}

bool Viewer::planLoop(const QPoint& pos, SkShape& out, double maxArea, double* area, gp_Pnt* centre, const Plane3* plane) {
  if (!model) return false;
  for (const PlanRef& r : model->plans) {
    if (!r.visible) continue;
    PlanData* d = model->planData(r.id);
    if (!d) continue;
    // on a slab: the outline under the mouse on the slab's level, not the one hidden under the slab
    double z = r.z;
    if (plane && std::abs(plane->n.Z()) > 0.999) z = plane->o.Z();
    Plane3 pp;
    pp.o = gp_Pnt(0, 0, z);
    gp_Pnt hit;
    if (!rayPlane(pos, pp, hit)) continue;
    QVector<Seg> loop;
    if (!d->loopAt(QPointF(hit.X() + model->planOx, hit.Y() + model->planOy), r.hidden, loop) || loop.isEmpty()) continue;
    double a = Plan::loopArea(loop);
    if (maxArea > 0 && a > maxArea) continue;
    const double ox = model->planOx, oy = model->planOy;
    out = SkShape();
    if (loop.size() == 1 && loop[0].t == 'A' && loop[0].a[4] - loop[0].a[3] >= 2 * M_PI - 1e-6) {
      out.t = "circle";
      out.v[0] = loop[0].a[0] - ox;
      out.v[1] = loop[0].a[1] - oy;
      out.v[2] = loop[0].a[2];
    } else {
      QVector<QPointF> pts = Plan::loopPoints(loop);
      if (pts.size() < 3) continue;
      out.t = "path";
      for (int i = 0; i < pts.size(); ++i) {
        QPointF u = pts[i], v = pts[(i + 1) % pts.size()];
        if (QLineF(u, v).length() < 1e-6) continue;
        Seg g;
        g.t = 'L';
        g.a[0] = u.x() - ox;
        g.a[1] = u.y() - oy;
        g.a[2] = v.x() - ox;
        g.a[3] = v.y() - oy;
        out.segs.push_back(g);
      }
      if (out.segs.size() < 3) continue;
    }
    if (area) *area = a;
    if (centre) {
      double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
      for (const QPointF& q : Plan::loopPoints(loop)) {
        x0 = std::min(x0, q.x());
        y0 = std::min(y0, q.y());
        x1 = std::max(x1, q.x());
        y1 = std::max(y1, q.y());
      }
      *centre = gp_Pnt((x0 + x1) / 2 - ox, (y0 + y1) / 2 - oy, r.z);
    }
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- snapping
const Viewer::BodySnap& Viewer::bodySnap(int id) {
  auto it = snapCache.find(id);
  if (it != snapCache.end()) return it.value();
  BodySnap bs;
  auto sit = model->shape.find(id);
  if (sit != model->shape.end() && !sit.value().IsNull()) {
    const TopoDS_Shape& s = sit.value();
    try {
      BRepBndLib::Add(s, bs.box);
      TopTools_IndexedMapOfShape vm, em;
      TopExp::MapShapes(s, TopAbs_VERTEX, vm);
      TopExp::MapShapes(s, TopAbs_EDGE, em);
      if (vm.Extent() <= 60000)
        for (int i = 1; i <= vm.Extent(); ++i) bs.ends.push_back(BRep_Tool::Pnt(TopoDS::Vertex(vm(i))));
      if (em.Extent() <= 60000)
        for (int i = 1; i <= em.Extent(); ++i) {
          const TopoDS_Edge& e = TopoDS::Edge(em(i));
          if (BRep_Tool::Degenerated(e)) continue;
          BRepAdaptor_Curve c(e);
          double a = c.FirstParameter(), b = c.LastParameter();
          QVector<gp_Pnt> poly;
          if (c.GetType() == GeomAbs_Line) {
            bs.mids.push_back(c.Value((a + b) / 2));
            poly = {c.Value(a), c.Value(b)};
          } else {
            if (c.GetType() == GeomAbs_Circle) bs.centers.push_back(c.Circle().Location());
            bool closedC = c.Value(a).Distance(c.Value(b)) < 1e-6;
            if (!closedC) bs.mids.push_back(c.Value((a + b) / 2));
            const int n = 24;
            for (int k = 0; k <= n; ++k) poly.push_back(c.Value(a + (b - a) * k / n));
          }
          bs.polys.push_back(poly);
        }
    } catch (...) {
    }
  }
  return snapCache.insert(id, bs).value();
}

static gp_Dir axisDir(int k) { return k == 0 ? gp::DX() : k == 1 ? gp::DY() : gp::DZ(); }

// closest point on the line base + t*a to the ray o + s*v
static gp_Pnt closestOnLine(const gp_Pnt& base, const gp_Dir& a, const gp_Pnt& o, const gp_Dir& v) {
  gp_Vec w0(o, base);
  double b = gp_Vec(a).Dot(gp_Vec(v)), d = gp_Vec(a).Dot(w0), e = gp_Vec(v).Dot(w0);
  double den = 1 - b * b;
  if (den < 1e-9) return base;
  double t = (b * e - d) / den;
  return base.Translated(gp_Vec(a) * t);
}

SnapPt Viewer::snapAt(const QPoint& pos, const Plane3* plane, const gp_Pnt* base, int skipBody, bool planOnly) {
  SnapPt best;
  if (view.IsNull() || !model) return best;
  const double tol = 12 * devicePixelRatioF();
  const QPointF m = QPointF(dev(pos));
  Handle(Graphic3d_Camera) cam = view->Camera();
  Standard_Integer W = 0, H = 0;
  view->Window()->Size(W, H);
  auto proj = [&](const gp_Pnt& p) {
    gp_Pnt n = cam->Project(p);
    return QPointF((n.X() + 1) * 0.5 * W, (1 - n.Y()) * 0.5 * H);
  };
  auto rank = [](SnapPt::K k) {
    switch (k) {
      case SnapPt::End:
      case SnapPt::Int: return 0;
      case SnapPt::Center: return 1;
      case SnapPt::Mid: return 2;
      case SnapPt::Axis: return 3;
      case SnapPt::OnEdge: return 4;
      case SnapPt::OnFace: return 5;
      case SnapPt::Grid: return 6;
      default: return 7;
    }
  };
  int bestR = 99;
  double bestD = 1e18;
  auto offer = [&](SnapPt::K k, const gp_Pnt& p, double dpx, bool plan, int body, int axis = -1) {
    int r = rank(k);
    if (r < bestR || (r == bestR && dpx < bestD)) {
      bestR = r;
      bestD = dpx;
      best.k = k;
      best.p = p;
      best.plan = plan;
      best.body = body;
      best.axis = axis;
    }
  };

  // points and edges of the parts
  if (!planOnly && !asmMode) {
    for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
      int id = it.key();
      if (id == skipBody) continue;
      const BodySnap& bs = bodySnap(id);
      if (bs.box.IsVoid()) continue;
      double x0, y0, z0, x1, y1, z1;
      bs.box.Get(x0, y0, z0, x1, y1, z1);
      QRectF sr;
      bool first = true;
      for (int c = 0; c < 8; ++c) {
        QPointF q = proj(gp_Pnt(c & 1 ? x1 : x0, c & 2 ? y1 : y0, c & 4 ? z1 : z0));
        if (first) sr = QRectF(q, QSizeF(0, 0)), first = false;
        else sr = sr.united(QRectF(q, QSizeF(0, 0)));
      }
      if (!sr.adjusted(-tol, -tol, tol, tol).contains(m)) continue;
      for (const gp_Pnt& p : bs.ends) {
        double dd = QLineF(proj(p), m).length();
        if (dd < tol) offer(SnapPt::End, p, dd, false, id);
      }
      for (const gp_Pnt& p : bs.centers) {
        double dd = QLineF(proj(p), m).length();
        if (dd < tol) offer(SnapPt::Center, p, dd, false, id);
      }
      for (const gp_Pnt& p : bs.mids) {
        double dd = QLineF(proj(p), m).length();
        if (dd < tol) offer(SnapPt::Mid, p, dd, false, id);
      }
      if (bestR <= 2) continue;
      for (const QVector<gp_Pnt>& pl : bs.polys) {
        for (int i = 0; i + 1 < pl.size(); ++i) {
          QPointF a = proj(pl[i]), b = proj(pl[i + 1]);
          QPointF ab = b - a;
          double L2 = ab.x() * ab.x() + ab.y() * ab.y();
          double t = L2 < 1e-12 ? 0 : std::clamp(((m.x() - a.x()) * ab.x() + (m.y() - a.y()) * ab.y()) / L2, 0.0, 1.0);
          double dd = QLineF(a + ab * t, m).length();
          if (dd < tol) offer(SnapPt::OnEdge, pl[i].Translated(gp_Vec(pl[i], pl[i + 1]) * t), dd, false, id);
        }
      }
    }
  }

  // lines of the plans
  for (const PlanRef& r : model->plans) {
    if (!r.visible || asmMode) continue;
    PlanData* d = model->planData(r.id);
    if (!d) continue;
    // Drawing on a level above or below the plan (beams at +3000, a drop on a slab): the plan acts as a
    // guide on that level, so the point found is the one under the mouse, not one hidden under the slab.
    double z = r.z;
    if (plane && std::abs(plane->n.Z()) > 0.999) z = plane->o.Z();
    Plane3 pp;
    pp.o = gp_Pnt(0, 0, z);
    gp_Pnt hit;
    if (!rayPlane(pos, pp, hit)) continue;
    QPointF h0 = proj(hit), h1 = proj(hit.Translated(gp_Vec(100, 0, 0))), h2 = proj(hit.Translated(gp_Vec(0, 100, 0)));
    double ppm = std::max(QLineF(h0, h1).length(), QLineF(h0, h2).length()) / 100;  // pixels per mm
    if (ppm < 1e-12) continue;
    PlanSnap ps = d->snap(QPointF(hit.X() + model->planOx, hit.Y() + model->planOy), tol / ppm, r.hidden);
    if (ps.k == PlanSnap::None) continue;
    gp_Pnt p(ps.p.x() - model->planOx, ps.p.y() - model->planOy, z);
    SnapPt::K k = ps.k == PlanSnap::End      ? SnapPt::End
                  : ps.k == PlanSnap::Mid    ? SnapPt::Mid
                  : ps.k == PlanSnap::Center ? SnapPt::Center
                  : ps.k == PlanSnap::Int    ? SnapPt::Int
                                             : SnapPt::OnEdge;
    offer(k, p, QLineF(proj(p), m).length(), true, 0);
  }

  // a point on a face under the mouse
  if (!planOnly) {
    QPoint dd = dev(pos);
    ctx->MoveTo(dd.x(), dd.y(), view, Standard_False);
    const Handle(StdSelect_ViewerSelector3d)& sel = ctx->MainSelector();
    for (int i = 1; i <= sel->NbPicked(); ++i) {
      Handle(SelectMgr_EntityOwner) ow = sel->Picked(i);
      if (ow.IsNull()) continue;
      Handle(BodyPrs) bp = Handle(BodyPrs)::DownCast(ow->Selectable());
      if (bp.IsNull() || bp->bodyId == skipBody) continue;
      offer(SnapPt::OnFace, sel->PickedPoint(i), 0, false, bp->bodyId);
      break;
    }
    if (ctx->HasDetected()) ctx->ClearDetected(Standard_False);
  }

  // along the red / green / blue axis from the last point
  gp_Pnt ro;
  gp_Dir rv;
  bool hasRay = ray(pos, ro, rv);
  const int lock = lockAxis >= 0 ? lockAxis : shiftAxis;
  if (base && hasRay && lock < 0) {
    for (int k = 0; k < 3; ++k) {
      gp_Dir a = axisDir(k);
      // a path tool works on its plane; moving a part may go up and down too
      if (plane && std::abs(a.Dot(plane->n)) > 0.5 && !(dragOn || mvStage == 2)) continue;
      if (std::abs(a.Dot(rv)) > 0.995) continue;                // looking straight along it
      gp_Pnt p = closestOnLine(*base, a, ro, rv);
      double dd = QLineF(proj(p), m).length();
      if (dd < tol) offer(SnapPt::Axis, p, dd, false, 0, k);
    }
  }

  // the working plane, on the grid
  {
    Plane3 pl = plane ? *plane : levelPlane(0);
    gp_Pnt p;
    if (rayPlane(pos, pl, p)) {
      QPointF uv = snap(pl.uv(p));
      offer(SnapPt::Grid, pl.at(uv.x(), uv.y()), 0, false, 0);
    }
  }

  auto gridRound = [&](double t) { return snapStep > 0 ? std::round(t / snapStep) * snapStep : t; };
  if (base && best.k == SnapPt::Axis) {
    gp_Dir a = axisDir(best.axis);
    best.p = base->Translated(gp_Vec(a) * gridRound(gp_Vec(*base, best.p).Dot(gp_Vec(a))));
  }
  // held on an axis: real points are carried onto the axis, otherwise follow the mouse along it
  if (base && lock >= 0) {
    gp_Dir a = axisDir(lock);
    bool real = bestR <= 2 || best.k == SnapPt::OnEdge || best.k == SnapPt::OnFace;
    double t;
    if (real || !hasRay || std::abs(a.Dot(rv)) > 0.999) {
      t = gp_Vec(*base, best.p).Dot(gp_Vec(a));
      if (!real) t = gridRound(t);
    } else {
      t = gridRound(gp_Vec(*base, closestOnLine(*base, a, ro, rv)).Dot(gp_Vec(a)));
    }
    best.p = base->Translated(gp_Vec(a) * t);
    if (!real) best.k = SnapPt::Axis;
    best.axis = lock;
    best.locked = true;
  }
  lastAxis = best.k == SnapPt::Axis ? best.axis : -1;
  return best;
}

QString Viewer::snapName(const SnapPt& s) const {
  static const char* ax[] = {"แกนแดง X", "แกนเขียว Y", "แกนน้ำเงิน Z"};
  QString n;
  switch (s.k) {
    case SnapPt::End: n = "ปลายเส้น"; break;
    case SnapPt::Int: n = "จุดตัด"; break;
    case SnapPt::Center: n = "จุดศูนย์กลาง"; break;
    case SnapPt::Mid: n = "กึ่งกลาง"; break;
    case SnapPt::OnEdge: n = "บนเส้น"; break;
    case SnapPt::OnFace: n = "บนผิว"; break;
    case SnapPt::Axis: n = QString("ตาม%1").arg(QString::fromUtf8(ax[std::clamp(s.axis, 0, 2)])); break;
    default: break;
  }
  if (s.plan && !n.isEmpty()) n += " · แปลน";
  if (s.locked && s.axis >= 0) n = QString("ล็อค%1").arg(QString::fromUtf8(ax[std::clamp(s.axis, 0, 2)])) + (s.k == SnapPt::Axis ? "" : " · " + n);
  return n;
}

void Viewer::clearSnap() {
  if (ctx.IsNull()) return;
  for (Handle(AIS_InteractiveObject)* o : {&snapMark, &snapLabel, &axisLine, &rubber}) {
    if (!o->IsNull()) {
      ctx->Remove(*o, Standard_False);
      o->Nullify();
      needFull = true;
    }
  }
}

void Viewer::showSnap(const SnapPt& s, const gp_Pnt* base) {
  clearSnap();
  if (ctx.IsNull() || s.k == SnapPt::None) return;
  static const QRgb axisCol[] = {0xd62828, 0x15a04a, 0x2546f0};
  QRgb col = 0x6b7280;
  Aspect_TypeOfMarker mk = Aspect_TOM_PLUS;
  switch (s.k) {
    case SnapPt::End: col = 0x15a04a, mk = Aspect_TOM_O_POINT; break;
    case SnapPt::Int: col = 0xe08a00, mk = Aspect_TOM_O_X; break;
    case SnapPt::Center: col = 0x7b2ff7, mk = Aspect_TOM_O_PLUS; break;
    case SnapPt::Mid: col = 0x0891b2, mk = Aspect_TOM_O; break;
    case SnapPt::OnEdge: col = 0xd62828, mk = Aspect_TOM_X; break;
    case SnapPt::OnFace: col = 0x2546f0, mk = Aspect_TOM_STAR; break;
    case SnapPt::Axis: col = axisCol[std::clamp(s.axis, 0, 2)], mk = Aspect_TOM_PLUS; break;
    default: col = 0x6b7280, mk = Aspect_TOM_PLUS; break;
  }
  if (s.locked && s.axis >= 0 && s.k != SnapPt::Axis) col = axisCol[std::clamp(s.axis, 0, 2)];
  const double dpr = devicePixelRatioF();
  Handle(AIS_Point) pt = new AIS_Point(new Geom_CartesianPoint(s.p));
  pt->SetMarker(mk);
  pt->SetColor(rgb(col));
  pt->Attributes()->SetPointAspect(new Prs3d_PointAspect(mk, rgb(col), 2.2 * dpr));
  pt->SetZLayer(Graphic3d_ZLayerId_Topmost);
  ctx->Display(pt, 0, -1, Standard_False);
  snapMark = pt;
  QString name = snapName(s);
  if (!name.isEmpty()) {
    Handle(AIS_TextLabel) lb = new AIS_TextLabel();
    lb->SetText(TCollection_ExtendedString(("    " + name).toUtf8().constData(), Standard_True));
    lb->SetPosition(s.p);
    lb->SetColor(rgb(col));
    lb->SetHeight(13);
    if (!uiFontName().empty()) lb->SetFont(uiFontName().c_str());
    lb->SetHJustification(Graphic3d_HTA_LEFT);
    lb->SetVJustification(Graphic3d_VTA_TOP);
    lb->SetDisplayType(Aspect_TODT_SUBTITLE);
    lb->SetColorSubTitle(rgb(0xffffff));
    lb->SetZLayer(Graphic3d_ZLayerId_Topmost);
    ctx->Display(lb, 0, -1, Standard_False);
    snapLabel = lb;
  }
  if (base && s.axis >= 0 && base->Distance(s.p) > 1e-6) {
    Handle(AIS_Shape) l = new AIS_Shape(BRepBuilderAPI_MakeEdge(*base, s.p).Edge());
    l->Attributes()->SetWireAspect(new Prs3d_LineAspect(rgb(axisCol[std::clamp(s.axis, 0, 2)]), Aspect_TOL_DASH, 2.0));
    l->SetColor(rgb(axisCol[std::clamp(s.axis, 0, 2)]));
    l->SetWidth(2.0);
    l->SetZLayer(Graphic3d_ZLayerId_Topmost);
    ctx->Display(l, AIS_WireFrame, -1, Standard_False);
    axisLine = l;
  } else if (base && base->Distance(s.p) > 1e-6 && (dragOn || mvStage == 2)) {
    Handle(AIS_Shape) l = new AIS_Shape(BRepBuilderAPI_MakeEdge(*base, s.p).Edge());
    l->Attributes()->SetWireAspect(new Prs3d_LineAspect(rgb(0x55585f), Aspect_TOL_DASH, 1.5));
    l->SetColor(rgb(0x55585f));
    l->SetZLayer(Graphic3d_ZLayerId_Topmost);
    ctx->Display(l, AIS_WireFrame, -1, Standard_False);
    rubber = l;
  }
  needFull = true;
}

void Viewer::axisKey(int key) {
  int want = key == Qt::Key_Right ? 0 : key == Qt::Key_Left ? 1 : key == Qt::Key_Up ? 2 : -1;
  lockAxis = (want >= 0 && lockAxis == want) ? -1 : want;
  static const char* ax[] = {"แกนแดง X", "แกนเขียว Y", "แกนน้ำเงิน Z"};
  setStatus(lockAxis >= 0 ? QString("ล็อค%1 แล้ว · กดลูกศรเดิมหรือลูกศรลงเพื่อปลด").arg(QString::fromUtf8(ax[lockAxis]))
                          : QString("ปลดล็อคแกนแล้ว"));
  QPoint cp = mapFromGlobal(QCursor::pos());
  if (rect().contains(cp) && busy()) {
    buildMove(cp, QApplication::keyboardModifiers());
    redraw(false);
  }
}

bool Viewer::busy() const {
  return stage == 1 || !bpath.isEmpty() || mvStage == 2 || dragOn || pushActive || weldFirst || dropBody;
}

// ---------------------------------------------------------------- moving and copying parts
void Viewer::moveStatus(const gp_Vec& v, bool copy) {
  setStatus(QString("%1 %2 มม. (X %3  Y %4  Z %5) · ลูกศร → ← ↑ ล็อคแกน X Y Z · Shift ค้าง = ล็อคแนวที่เห็น%6 · Esc ยกเลิก")
                .arg(copy ? "คัดลอกไป" : "ย้าย", fmt(v.Magnitude()), fmt(v.X()), fmt(v.Y()), fmt(v.Z()),
                     dragOn ? " · กด Ctrl ค้าง = คัดลอก" : " · พิมพ์ระยะแล้ว Enter ได้"));
}

void Viewer::previewMove(int body, const gp_Trsf& t, bool copy) {
  if (ctx.IsNull() || !bodyAis.contains(body)) return;
  if (copy) {
    ctx->SetLocation(bodyAis[body], TopLoc_Location());
    if (ghost.IsNull() || ghostBody != body) {
      if (!ghost.IsNull()) ctx->Remove(ghost, Standard_False);
      ghost = new AIS_Shape(model->shape.value(body));
      ghost->SetColor(rgb(ADDC));
      ghost->SetTransparency(0.45);
      ghost->Attributes()->SetFaceBoundaryDraw(Standard_True);
      ghost->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(rgb(ADDC), Aspect_TOL_SOLID, 1.2));
      ctx->Display(ghost, AIS_Shaded, -1, Standard_False);
      ghostBody = body;
    }
    ctx->SetLocation(ghost, TopLoc_Location(t));
  } else {
    if (!ghost.IsNull()) {
      ctx->Remove(ghost, Standard_False);
      ghost.Nullify();
      ghostBody = 0;
    }
    ctx->SetLocation(bodyAis[body], TopLoc_Location(t));
  }
  needFull = true;
}

void Viewer::endMovePreview() {
  if (ctx.IsNull()) return;
  if (!ghost.IsNull()) {
    ctx->Remove(ghost, Standard_False);
    ghost.Nullify();
    ghostBody = 0;
  }
  if (!asmMode)
    for (auto& a : bodyAis)
      if (a->HasTransformation()) ctx->SetLocation(a, TopLoc_Location());
  needFull = true;
}

void Viewer::commitMove(int body, const gp_Trsf& t, bool copy) {
  endMovePreview();
  if (t.TranslationPart().Modulus() < 1e-9 && std::abs(t.GetRotation().GetRotationAngle()) < 1e-12) return;
  Feature f;
  f.type = copy ? FT::Copy : FT::Move;
  if (copy) f.src = body;
  else f.body = body;
  f.trsf = t;
  emit commit(f);
}

// ---------------------------------------------------------------- building tools
bool Viewer::buildTool() const {
  switch (cur) {
    case Tool::Copy:
    case Tool::Column:
    case Tool::Beam:
    case Tool::SteelCol:
    case Tool::SteelBeam:
    case Tool::Plate:
    case Tool::Weld:
    case Tool::Slab:
    case Tool::Drop:
    case Tool::AluProfile:
    case Tool::Curtain:
    case Tool::Glass:
    case Tool::Panel:
    case Tool::Sheet: return true;
    case Tool::Move: return !asmMode;
    default: return false;
  }
}

bool Viewer::pathTool() const {
  switch (cur) {
    case Tool::Beam:
    case Tool::SteelBeam:
    case Tool::Curtain:
    case Tool::Glass:
    case Tool::Slab:
    case Tool::Drop: return true;
    case Tool::AluProfile: return tp.value("alu.dir") < 0.5;
    default: return false;
  }
}

// the working plane of a tool: the plan level plus the tool's height setting
static double toolZ(const QMap<QString, double>& tp, Tool t) {
  switch (t) {
    case Tool::Beam: return tp.value("beam.z", 3000);
    case Tool::SteelBeam: return tp.value("sbeam.z", 3000);
    case Tool::Slab: return tp.value("slab.z", 3000);
    case Tool::AluProfile: return tp.value("alu.z", 0);
    case Tool::Curtain: return tp.value("cw.z", 0);
    case Tool::Glass: return tp.value("glass.z", 0);
    case Tool::Column: return tp.value("col.z0", 0);
    case Tool::SteelCol: return tp.value("scol.z0", 0);
    default: return 0;
  }
}

gp_Pnt Viewer::toolPoint(const QPoint& pos, const Plane3& pl, SnapPt* out) {
  const gp_Pnt* base = bpath.isEmpty() ? nullptr : &bpath.last();
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 2) base = &mvBase;
  SnapPt s = snapAt(pos, &pl, base, (cur == Tool::Move || cur == Tool::Copy) && mvStage == 2 ? dragBody : 0);
  if (out) *out = s;
  QPointF uv = pl.uv(s.p);
  return pl.at(uv.x(), uv.y());
}

static QString num(double v) { return fmt(v); }

QString Viewer::toolHintBuild() const {
  auto T = [&](const char* k, double d) { return num(tp.value(k, d)); };
  auto S = [&](const char* k, const char* d) { return ts.value(k, QString::fromUtf8(d)); };
  switch (cur) {
    case Tool::Move:
      return "คลิกชิ้นงาน แล้วคลิกจุดจับ (จุดสแนป) แล้วคลิกจุดที่จะวาง · พิมพ์ระยะ เช่น 1500 หรือ 1000,500,0 แล้ว Enter · "
             "พิมพ์ r90 = หมุน 90° · ลากชิ้นงานด้วยเมาส์ซ้ายในโหมดเลือกก็ย้ายได้";
    case Tool::Copy:
      return "คลิกชิ้นงาน แล้วคลิกจุดจับ แล้วคลิกจุดที่จะวางสำเนา · พิมพ์ 3000*4 = สำเนา 4 ชิ้นห่างกันชิ้นละ 3000 มม.";
    case Tool::Column:
      return QString("คลิกในกรอบเสาบนแปลน ได้เสาตามรูปเลย หรือคลิกจุดใดก็ได้ได้เสา %1 · สูง %2 มม. · พิมพ์ 400,400 เปลี่ยนขนาด")
          .arg(S("col.sec", "RECT 300x300"), T("col.h", 3000));
    case Tool::SteelCol:
      return QString("คลิกจุดที่ตั้งเสา (จุดตัดกริดบนแปลนสแนปให้) · %1 สูง %2 มม. · เลือกหน้าตัดอื่นในแผงค่า").arg(S("scol.sec", "H 150x150x7x10"), T("scol.h", 3000));
    case Tool::Beam:
      return QString("คลิกต้นคาน แล้วคลิกปลายคาน คลิกต่อได้เรื่อยๆ (ช่วงละ 1 ท่อน) · Enter จบ · หลังคานอยู่ที่ระดับ +%1 · %2")
          .arg(T("beam.z", 3000), S("beam.sec", "RECT 200x400"));
    case Tool::SteelBeam:
      return QString("คลิกต้นคาน แล้วคลิกปลายคาน (ช่วงละ 1 ท่อน) · Enter จบ · หลังคานที่ระดับ +%1 · %2 · ใช้ 'ตัดชนเชื่อม' ตัดหัวคานชนเสา")
          .arg(T("sbeam.z", 3000), S("sbeam.sec", "H 200x100x5.5x8"));
    case Tool::Plate:
      return QString("คลิกบนหน้าชิ้นงาน (เช่น หัวเสา ปลายคาน) หรือบนพื้น ได้แผ่น %1×%2×%3 พร้อมรูและน็อต %4 ตัว")
          .arg(T("plate.w", 300), T("plate.h", 300), T("plate.t", 12))
          .arg(int(tp.value("plate.nx", 2) * tp.value("plate.ny", 2)));
    case Tool::Weld:
      return "คลิกชิ้นหลัก (เช่น เสา) ก่อน แล้วคลิกชิ้นที่จะตัดหัวให้ชนพอดี (เช่น คาน) ระบบตัดส่วนที่ทะลุออกให้";
    case Tool::Slab:
      return QString("คลิกในกรอบบนแปลนได้พื้นทั้งกรอบเลย หรือคลิกมุมทีละจุดแล้ว Enter · หนา %1 มม. · ผิวบนที่ระดับ +%2%3")
          .arg(T("slab.t", 150), T("slab.z", 3000), tp.value("slab.bw") > 0 ? QString(" · คานขอบ %1×%2").arg(T("slab.bw", 0), T("slab.bd", 0)) : QString());
    case Tool::Drop:
      return QString("คลิกบนพื้นที่จะดรอป แล้วคลิกมุมของบริเวณดรอปทีละจุด Enter จบ (หรือคลิกในกรอบบนแปลน) · ดรอปลง %1 มม.").arg(T("drop.d", 50));
    case Tool::AluProfile:
      return tp.value("alu.dir") > 0.5
                 ? QString("คลิกจุดตั้งเสาอลูมิเนียม %1 สูง %2 มม.").arg(S("alu.sec", "ALU 44.5x101.6x1.6"), T("alu.h", 2400))
                 : QString("คลิกตามแนวบนแปลนหรือบนหน้าชิ้นงาน วางหน้าตัด %1 ต่อกันเป็นแนว · กลับมาคลิกจุดแรก = กรอบปิดตัด 45° · Enter จบ")
                       .arg(S("alu.sec", "ALU 44.5x101.6x1.6"));
    case Tool::Curtain:
      return QString("คลิกตามแนวหน้ากระจกบนแปลน แล้ว Enter · ระบบ%1 · ระยะเสา %2 สูง %3 มม. · ด้านในอาคารอยู่ทาง%4ของแนวที่คลิก")
          .arg(tp.value("cw.sys") > 0.5 ? "ยูนิไทซ์ (มีขอเกี่ยว)" : "สติ๊ก (มีเหล็กฉากยึด)", T("cw.sp", 1500), T("cw.h", 3500),
               tp.value("cw.side", 1) >= 0 ? "ซ้าย" : "ขวา");
    case Tool::Glass:
      return QString("คลิกตามแนวกระจก แล้ว Enter · กระจกหนา %1 สูง %2 มม.").arg(T("glass.t", 10), T("glass.h", 2400));
    case Tool::Panel:
      return QString("คลิกบนผนัง/หน้าชิ้นงาน หรือบนพื้น ได้แผ่นคอมโพสิต %1×%2 พับปีก %3 · ปรับปีกแต่ละด้านและดูแผ่นคลี่ในแผงค่า")
          .arg(T("acp.w", 600), T("acp.h", 1200), S("acp.e", "25"));
    case Tool::Sheet:
      return QString("คลิกบนหน้าชิ้นงาน หรือบนพื้น ได้แผ่นชีทอลูมิเนียม %1×%2×%3 พับ %4 · ดูแผ่นคลี่ในแผงค่า")
          .arg(T("sheet.w", 300), T("sheet.h", 1000), T("sheet.t", 1.5), S("sheet.e", "20, 10"));
    default: return QString();
  }
}

void Viewer::showPath3(const QVector<gp_Pnt>& pts, const gp_Pnt* curP, bool closed) {
  BRepBuilderAPI_MakePolygon mp;
  int n = 0;
  for (const gp_Pnt& p : pts) mp.Add(p), ++n;
  if (curP && (pts.isEmpty() || pts.last().Distance(*curP) > 1e-6)) mp.Add(*curP), ++n;
  if (closed && n >= 3) mp.Close();
  if (n >= 2 && mp.IsDone()) showPreview(mp.Wire(), false, rgb(BLUE));
  else clearPreview();
}

static Feature memberF(const QString& sec, const QVector<gp_Pnt>& p3, const QString& kind, const QString& group) {
  Feature f;
  f.type = FT::Member;
  f.S["sec"] = sec;
  f.S["kind"] = kind;
  f.S["group"] = group;
  f.p3 = p3;
  return f;
}

// the face's middle (for plates: on top of a column the plate goes in the middle)
static gp_Pnt faceMiddle(const TopoDS_Face& f) {
  Bnd_Box b;
  BRepBndLib::Add(f, b);
  if (b.IsVoid()) return gp_Pnt();
  return gp_Pnt((b.CornerMin().XYZ() + b.CornerMax().XYZ()) / 2);
}

bool Viewer::buildPress(const Hit& h, const QPoint& pos) {
  switch (cur) {
    case Tool::Move:
    case Tool::Copy: {
      if (mvStage == 0) {
        if (!h.body) return false;
        dragBody = h.body;
        emit bodyPicked(h.body);
        mvStage = 1;
        setStatus("คลิกจุดจับบนชิ้นงาน (มุม กึ่งกลาง ศูนย์กลาง สแนปให้)");
        return true;
      }
      if (mvStage == 1) {
        SnapPt s = snapAt(pos, nullptr, nullptr);
        if (s.k == SnapPt::None) return true;
        mvBase = mvLast = s.p;
        mvStage = 2;
        moveStatus(gp_Vec(), cur == Tool::Copy);
        return true;
      }
      Plane3 pl;
      pl.o = mvBase;
      SnapPt s = snapAt(pos, &pl, &mvBase, dragBody);
      gp_Trsf t;
      t.SetTranslation(gp_Vec(mvBase, s.p));
      commitMove(dragBody, t, cur == Tool::Copy);
      mvStage = 1;
      clearSnap();
      return true;
    }
    case Tool::Column:
    case Tool::SteelCol: {
      bool steel = cur == Tool::SteelCol;
      double z0 = planLevel() + toolZ(tp, cur), H = tp.value(steel ? "scol.h" : "col.h", 3000);
      SkShape loop;
      gp_Pnt c;
      double area = 0;
      bool fromLoop = tp.value("col.auto", 1) > 0.5 && planLoop(pos, loop, 2.5e6, &area, &c);
      Feature f;
      if (fromLoop && !steel) {
        f = memberF("LOOP", {}, "column", "rc");
        f.shapes = {loop};
      } else {
        f = memberF(steel ? ts.value("scol.sec", "H 150x150x7x10") : ts.value("col.sec", "RECT 300x300"), {}, "column", steel ? "steel" : "rc");
        if (!fromLoop) c = toolPoint(pos, levelPlane(toolZ(tp, cur)));
        if (steel) f.P["roll"] = tp.value("scol.roll", 0);
      }
      f.p3 = {gp_Pnt(c.X(), c.Y(), z0), gp_Pnt(c.X(), c.Y(), z0 + H)};
      emit commit(f);
      setStatus(fromLoop ? "ได้เสาตามกรอบบนแปลนแล้ว · คลิกกรอบต่อไปได้เลย" : "วางเสาแล้ว · คลิกจุดต่อไปได้เลย");
      return true;
    }
    case Tool::AluProfile:
      if (tp.value("alu.dir") > 0.5) {
        double z0 = planLevel() + toolZ(tp, cur);
        gp_Pnt c = toolPoint(pos, levelPlane(toolZ(tp, cur)));
        Feature f = memberF(ts.value("alu.sec", "ALU 44.5x101.6x1.6"), {gp_Pnt(c.X(), c.Y(), z0), gp_Pnt(c.X(), c.Y(), z0 + tp.value("alu.h", 2400))}, "alu", "alu");
        f.P["roll"] = tp.value("alu.roll", 0);
        emit commit(f);
        return true;
      }
      [[fallthrough]];
    case Tool::Beam:
    case Tool::SteelBeam:
    case Tool::Curtain:
    case Tool::Glass:
    case Tool::Slab: {
      if (bpath.isEmpty()) {
        bplane = levelPlane(toolZ(tp, cur));
        if (cur == Tool::AluProfile && h.k == Hit::Face) {
          Plane3 fp;
          if (Model::facePlane(h.face, fp)) bplane = fp;
        }
        // a click inside an outline on the plan (not on one of its points) fills the outline
        SnapPt first;
        if (cur == Tool::Slab) toolPoint(pos, bplane, &first);
        bool onPoint = first.k == SnapPt::End || first.k == SnapPt::Int || first.k == SnapPt::Mid || first.k == SnapPt::Center;
        if (cur == Tool::Slab && tp.value("slab.auto", 1) > 0.5 && !onPoint) {
          SkShape loop;
          if (planLoop(pos, loop, 0)) {
            Feature f;
            f.type = FT::Slab;
            f.pl = bplane;
            f.shapes = {loop};
            f.th = tp.value("slab.t", 150);
            f.P["bw"] = tp.value("slab.bw", 0);
            f.P["bd"] = tp.value("slab.bd", 0);
            emit commit(f);
            setStatus("ได้พื้นตามกรอบบนแปลนแล้ว");
            return true;
          }
        }
      }
      SnapPt s;
      gp_Pnt p = toolPoint(pos, bplane, &s);
      // back on the first point: close the outline
      if ((cur == Tool::Slab || cur == Tool::AluProfile) && bpath.size() >= 3) {
        Standard_Integer sx, sy;
        view->Convert(bpath[0].X(), bpath[0].Y(), bpath[0].Z(), sx, sy);
        if (QLineF(QPointF(sx, sy), QPointF(dev(pos))).length() < 12 * devicePixelRatioF()) {
          finishBuild(true);
          return true;
        }
      }
      buildClick(p);
      return true;
    }
    case Tool::Drop: {
      if (!dropBody) {
        const Feature* slab = nullptr;
        for (const Feature& f : model->feats)
          if (f.type == FT::Slab && f.body == h.body && h.body) slab = &f;
        if (!slab) {
          setStatus("คลิกบนพื้น (Slab) ที่จะดรอปก่อน");
          return true;
        }
        SkShape loop;
        double area = 0;
        SnapPt first;
        toolPoint(pos, slab->pl, &first);
        bool onPoint = first.k == SnapPt::End || first.k == SnapPt::Int || first.k == SnapPt::Mid || first.k == SnapPt::Center;
        if (tp.value("drop.auto", 1) > 0.5 && !onPoint && planLoop(pos, loop, 0, &area, nullptr, &slab->pl)) {
          Feature f;
          f.type = FT::Drop;
          f.pl = slab->pl;
          f.body = slab->body;
          QVector<SkShape> sh{loop};
          // the outline is in model x/y: put it in the slab's plane coordinates
          if (std::abs(slab->pl.o.X()) > 1e-9 || std::abs(slab->pl.o.Y()) > 1e-9 || slab->pl.x.X() < 1 - 1e-9) {
            setStatus("คลิกมุมของบริเวณดรอปทีละจุด แล้ว Enter");
          } else {
            f.shapes = sh;
            f.P["d"] = tp.value("drop.d", 50);
            f.P["t"] = slab->th;
            // only when the outline is smaller than the slab (else it is the slab's own outline)
            Bnd_Box sb;
            BRepBndLib::Add(model->shape.value(slab->body), sb);
            double sa = sb.IsVoid() ? 0 : (sb.CornerMax().X() - sb.CornerMin().X()) * (sb.CornerMax().Y() - sb.CornerMin().Y());
            if (area < sa * 0.9) {
              emit commit(f);
              setStatus("ดรอปพื้นตามกรอบบนแปลนแล้ว");
              return true;
            }
          }
        }
        dropBody = slab->body;
        bplane = slab->pl;
        bpath.clear();
        setStatus("เลือกพื้นแล้ว · คลิกมุมของบริเวณดรอปทีละจุด แล้วคลิกจุดแรกหรือ Enter เพื่อปิด");
        return true;
      }
      SnapPt s;
      gp_Pnt p = toolPoint(pos, bplane, &s);
      if (bpath.size() >= 3) {
        Standard_Integer sx, sy;
        view->Convert(bpath[0].X(), bpath[0].Y(), bpath[0].Z(), sx, sy);
        if (QLineF(QPointF(sx, sy), QPointF(dev(pos))).length() < 12 * devicePixelRatioF()) {
          finishBuild(true);
          return true;
        }
      }
      buildClick(p);
      return true;
    }
    case Tool::Plate: {
      Plane3 pl;
      gp_Pnt p;
      SnapPt s;
      if (h.k == Hit::Face && Model::facePlane(h.face, pl)) {
        p = toolPoint(pos, pl, &s);
        if (tp.value("plate.center", 1) > 0.5 && (s.k == SnapPt::OnFace || s.k == SnapPt::Grid)) {
          QPointF uv = pl.uv(faceMiddle(h.face));
          p = pl.at(uv.x(), uv.y());
        }
      } else {
        pl = levelPlane(0);
        p = toolPoint(pos, pl, &s);
      }
      Feature f;
      f.type = FT::Plate;
      f.pl = pl;
      f.pl.o = p;
      for (const char* k : {"w", "h", "t", "e", "bd", "bl", "nx", "ny", "rot", "bolts"}) {
        static const QMap<QString, double> def{{"w", 300}, {"h", 300}, {"t", 12}, {"e", 50}, {"bd", 16}, {"bl", 300}, {"nx", 2}, {"ny", 2}, {"rot", 0}, {"bolts", 1}};
        f.P[k] = tp.value(QString("plate.") + k, def.value(k));
      }
      emit commit(f);
      setStatus("วางแผ่นเหล็กพร้อมน็อตแล้ว · ปรับขนาด รู และน็อตได้ในแผงค่า");
      return true;
    }
    case Tool::Weld: {
      if (!h.body) return false;
      if (!weldFirst) {
        weldFirst = h.body;
        showAsmPick(model->shape.value(h.body));
        setStatus("ต่อไป: คลิกชิ้นที่จะตัดหัวให้ชนชิ้นนี้พอดี (เช่น คาน)");
        return true;
      }
      if (h.body == weldFirst) return true;
      Feature f;
      f.type = FT::Weld;
      f.body = weldFirst;
      f.src = h.body;
      weldFirst = 0;
      clearPicks();
      emit commit(f);
      setStatus("ตัดชนและเชื่อมแล้ว");
      return true;
    }
    case Tool::Panel:
    case Tool::Sheet: {
      bool acp = cur == Tool::Panel;
      QString pre = acp ? "acp." : "sheet.";
      double W = tp.value(pre + "w", acp ? 600 : 300), Hh = tp.value(pre + "h", acp ? 1200 : 1000);
      double t = tp.value(pre + "t", acp ? 4 : 1.5);
      QString e = ts.value(pre + "e", acp ? "25" : "20, 10");
      double depth = 0;
      for (const Build::Fold& fd : Build::parseFolds(e)) depth = std::max(depth, fd.len);
      Plane3 pl;
      gp_Pnt p;
      if (h.k == Hit::Face && Model::facePlane(h.face, pl)) {
        p = toolPoint(pos, pl, nullptr);
        // stand off the face so the flanges touch it
        pl.o = p.Translated(gp_Vec(pl.n) * depth);
      } else {
        Plane3 g = levelPlane(0);
        p = toolPoint(pos, g, nullptr);
        pl.o = p;
        pl.n = gp_Dir(0, -1, 0);  // standing up, facing the front
        pl.x = gp_Dir(1, 0, 0);
      }
      Feature f;
      f.type = FT::Panel;
      f.pl = pl;
      f.S["kind"] = acp ? "acp" : "sheet";
      f.P["w"] = W;
      f.P["h"] = Hh;
      f.P["t"] = t;
      for (int i = 0; i < 4; ++i) f.S[QString("e%1").arg(i)] = e;
      emit commit(f);
      setStatus(acp ? "วางแผ่นคอมโพสิตแล้ว · แก้ปีกแต่ละด้าน ดูแผ่นคลี่ และส่งออก DXF ได้ในแผงค่า" : "วางแผ่นชีทแล้ว · แก้การพับและดูแผ่นคลี่ในแผงค่า");
      return true;
    }
    default: return false;
  }
}

// a point clicked (or typed) for the path tools
void Viewer::buildClick(const gp_Pnt& p) {
  if ((cur == Tool::Beam || cur == Tool::SteelBeam) && !bpath.isEmpty()) {
    if (bpath.last().Distance(p) < 1e-6) return;
    bool steel = cur == Tool::SteelBeam;
    Feature f = memberF(steel ? ts.value("sbeam.sec", "H 200x100x5.5x8") : ts.value("beam.sec", "RECT 200x400"), {bpath.last(), p}, "beam", steel ? "steel" : "rc");
    f.P["anchor"] = 1;
    bpath = {p};
    emit commit(f);
    setStatus("ได้คานแล้ว · คลิกต่อเป็นคานช่วงถัดไป หรือ Enter / Esc จบ");
    return;
  }
  if (!bpath.isEmpty() && bpath.last().Distance(p) < 1e-6) return;
  bpath.push_back(p);
  showPath3(bpath, nullptr, false);
  if (bpath.size() == 1) setStatus("คลิกจุดต่อไป · พิมพ์ความยาวแล้ว Enter ได้ · Enter จบ · Esc ยกเลิก");
}

void Viewer::finishBuild(bool closed) {
  QVector<QPointF> uv;
  for (const gp_Pnt& p : bpath) uv.push_back(bplane.uv(p));
  Feature f;
  bool ok = false;
  switch (cur) {
    case Tool::AluProfile:
      if (bpath.size() >= 2) {
        f = memberF(ts.value("alu.sec", "ALU 44.5x101.6x1.6"), bpath, "alu", "alu");
        f.P["anchor"] = tp.value("alu.anchor", 0);
        f.P["roll"] = tp.value("alu.roll", 0);
        if (closed && bpath.size() >= 3) f.P["closed"] = 1;
        ok = true;
      }
      break;
    case Tool::Curtain:
      if (bpath.size() >= 2) {
        f.type = FT::Curtain;
        f.pl = bplane;
        f.pts = uv;
        f.h = tp.value("cw.h", 3500);
        bool unit = tp.value("cw.sys") > 0.5;
        f.P["sys"] = unit ? 1 : 0;
        f.P["sp"] = tp.value("cw.sp", 1500);
        f.P["fh"] = tp.value("cw.fh", 3500);
        f.P["gt"] = tp.value("cw.gt", 10);
        f.P["side"] = tp.value("cw.side", 1);
        f.P["gs"] = tp.value("cw.gs", unit ? 250 : 200);
        f.P["br"] = tp.value("cw.br", 1);
        f.S["tr"] = ts.value("cw.tr", "1200");
        if (ts.contains(unit ? "cw.mu" : "cw.ms")) f.S["m"] = ts.value(unit ? "cw.mu" : "cw.ms");
        if (ts.contains("cw.t")) f.S["t"] = ts.value("cw.t");
        ok = true;
      }
      break;
    case Tool::Glass:
      if (bpath.size() >= 2) {
        f.type = FT::Wall;
        f.pl = bplane;
        f.pts = uv;
        f.th = tp.value("glass.t", 10);
        f.h = tp.value("glass.h", 2400);
        f.S["group"] = "glass";
        ok = true;
      }
      break;
    case Tool::Slab:
      if (bpath.size() >= 3) {
        f.type = FT::Slab;
        f.pl = bplane;
        f.pts = uv;
        f.th = tp.value("slab.t", 150);
        f.P["bw"] = tp.value("slab.bw", 0);
        f.P["bd"] = tp.value("slab.bd", 0);
        ok = true;
      }
      break;
    case Tool::Drop:
      if (bpath.size() >= 3 && dropBody) {
        f.type = FT::Drop;
        f.pl = bplane;
        f.pts = uv;
        f.body = dropBody;
        f.P["d"] = tp.value("drop.d", 50);
        double th = 150;
        for (const Feature& s : model->feats)
          if (s.type == FT::Slab && s.body == dropBody) th = s.th;
        f.P["t"] = th;
        ok = true;
      }
      break;
    default: break;
  }
  bpath.clear();
  dropBody = 0;
  clearPreview();
  clearSnap();
  if (ok) {
    setStatus("เสร็จแล้ว · คลิกเริ่มชิ้นต่อไปได้เลย · Ctrl+Z ย้อน");
    emit commit(f);
  }
  redraw(false);
}

// mouse moved while a moving / building tool is on
void Viewer::buildMove(const QPoint& pos, Qt::KeyboardModifiers mods) {
  if (mods & Qt::ShiftModifier) {
    if (shiftAxis < 0 && lastAxis >= 0) shiftAxis = lastAxis;
  } else {
    shiftAxis = -1;
  }
  const bool moving = dragOn || ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 2);
  if (moving) {
    gp_Pnt base = dragOn ? dragBase : mvBase;
    Plane3 pl;
    pl.o = base;
    const gp_Pnt* bp = &base;
    SnapPt s = snapAt(pos, &pl, bp, dragBody);
    gp_Pnt p = s.p;
    gp_Vec v(base, p);
    bool copy = cur == Tool::Copy || (dragOn && (mods & Qt::ControlModifier));
    gp_Trsf t;
    t.SetTranslation(v);
    previewMove(dragBody, t, copy);
    mvLast = p;
    showSnap(s, &base);
    moveStatus(v, copy);
    return;
  }
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 0) {
    hitTest(pos);
    return;
  }
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 1) {
    showSnap(snapAt(pos, nullptr, nullptr), nullptr);
    return;
  }
  switch (cur) {
    case Tool::Weld:
      clearSnap();
      hitTest(pos);
      return;
    case Tool::Plate:
    case Tool::Panel:
    case Tool::Sheet: {
      Hit h = hitTest(pos);
      Plane3 pl;
      if (!(h.k == Hit::Face && Model::facePlane(h.face, pl))) pl = levelPlane(0);
      SnapPt s = snapAt(pos, &pl, nullptr);
      showSnap(s, nullptr);
      hitTest(pos);  // keep the face lit under the mouse
      return;
    }
    case Tool::Drop:
      if (!dropBody) {
        clearSnap();
        hitTest(pos);
        return;
      }
      break;
    default: break;
  }
  Plane3 pl = (pathTool() && !bpath.isEmpty()) || (cur == Tool::Drop && dropBody) ? bplane : levelPlane(toolZ(tp, cur));
  SnapPt s;
  gp_Pnt p = toolPoint(pos, pl, &s);
  SnapPt shown = s;
  shown.p = p;
  showSnap(shown, bpath.isEmpty() ? nullptr : &bpath.last());
  if (pathTool() && !bpath.isEmpty()) {
    bool closed = cur == Tool::Slab || cur == Tool::Drop;
    showPath3(bpath, &p, closed && bpath.size() >= 2);
    setStatus(QString("ยาว %1 มม. · พิมพ์ความยาวแล้ว Enter · Enter จบ · ลูกศรล็อคแกน · Esc ยกเลิก").arg(fmt(bpath.last().Distance(p))));
  }
}

// values typed in the bar while a moving / building tool is on
bool Viewer::typedBuild(const QVector<double>& n, const QString& text) {
  const QString low = text.trimmed().toLower();
  // move / copy: distance, vector, array, rotation
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 2 && dragBody) {
    if (low.startsWith('r') || low.startsWith("หมุน")) {
      gp_Trsf t;
      t.SetRotation(gp_Ax1(mvBase, gp::DZ()), n[0] * M_PI / 180);
      commitMove(dragBody, t, cur == Tool::Copy);
      mvStage = 1;
      clearSnap();
      return true;
    }
    gp_Vec dir(mvBase, mvLast);
    int lock = lockAxis >= 0 ? lockAxis : shiftAxis;
    if (lock >= 0) dir = gp_Vec(axisDir(lock)) * (dir.Dot(gp_Vec(axisDir(lock))) < 0 ? -1 : 1);
    if (dir.Magnitude() < 1e-9) dir = gp_Vec(1, 0, 0);
    int count = 1;
    gp_Vec v;
    if (low.contains('*') || (low.contains('x') && n.size() == 2 && !low.contains(','))) {
      count = std::max(1, int(n.size() > 1 ? n[1] : 1));
      v = dir.Normalized() * n[0];
    } else if (n.size() >= 2) {
      v = gp_Vec(n[0], n[1], n.size() > 2 ? n[2] : 0);
    } else {
      v = dir.Normalized() * n[0];
    }
    if (cur == Tool::Copy && count > 1) {
      endMovePreview();
      QVector<Feature> fs;
      for (int k = 1; k <= count; ++k) {
        Feature f;
        f.type = FT::Copy;
        f.src = dragBody;
        f.trsf.SetTranslation(v * k);
        fs.push_back(f);
      }
      emit commitMany(fs, QString("คัดลอก %1 ชิ้น").arg(count));
    } else {
      gp_Trsf t;
      t.SetTranslation(v * count);
      commitMove(dragBody, t, cur == Tool::Copy);
    }
    mvStage = 1;
    clearSnap();
    return true;
  }
  // path tools: length along the mouse direction (or the locked axis), or x,y offsets
  if (pathTool() && !bpath.isEmpty()) {
    gp_Pnt last = bpath.last();
    gp_Pnt p;
    if (n.size() >= 2) {
      QPointF q = bplane.uv(last) + QPointF(n[0], n[1]);
      p = bplane.at(q.x(), q.y());
    } else {
      QPoint cp = mapFromGlobal(QCursor::pos());
      gp_Pnt m = toolPoint(cp, bplane);
      gp_Vec d(last, m);
      int lock = lockAxis >= 0 ? lockAxis : shiftAxis;
      if (lock >= 0) d = gp_Vec(axisDir(lock)) * (d.Dot(gp_Vec(axisDir(lock))) < 0 ? -1 : 1);
      if (d.Magnitude() < 1e-9) d = gp_Vec(bplane.x);
      p = last.Translated(d.Normalized() * n[0]);
    }
    buildClick(p);
    return true;
  }
  // otherwise a number sets the tool's main size
  auto rectName = [&](const char* key) {
    double w = std::abs(n[0]), h = n.size() > 1 ? std::abs(n[1]) : w;
    ts[key] = QString("RECT %1x%2").arg(fmt(w), fmt(h));
  };
  switch (cur) {
    case Tool::Column: rectName("col.sec"); break;
    case Tool::Beam: rectName("beam.sec"); break;
    case Tool::SteelCol: tp["scol.h"] = std::abs(n[0]); break;
    case Tool::SteelBeam: tp["sbeam.z"] = n[0]; break;
    case Tool::Slab: tp["slab.t"] = std::abs(n[0]); break;
    case Tool::Drop: tp["drop.d"] = std::abs(n[0]); break;
    case Tool::Glass:
      tp["glass.t"] = std::abs(n[0]);
      if (n.size() > 1) tp["glass.h"] = std::abs(n[1]);
      break;
    case Tool::Curtain:
      tp["cw.sp"] = std::abs(n[0]);
      if (n.size() > 1) tp["cw.h"] = std::abs(n[1]);
      break;
    case Tool::Plate:
      tp["plate.w"] = std::abs(n[0]);
      tp["plate.h"] = n.size() > 1 ? std::abs(n[1]) : std::abs(n[0]);
      if (n.size() > 2) tp["plate.t"] = std::abs(n[2]);
      break;
    case Tool::Panel:
    case Tool::Sheet: {
      QString pre = cur == Tool::Panel ? "acp." : "sheet.";
      tp[pre + "w"] = std::abs(n[0]);
      if (n.size() > 1) tp[pre + "h"] = std::abs(n[1]);
      break;
    }
    default: return false;
  }
  sayHint();
  emit toolSettingsChanged();
  return true;
}

// default settings of the building tools
void initToolSettings(QMap<QString, double>& tp, QMap<QString, QString>& ts) {
  tp = {{"col.h", 3000}, {"col.z0", 0}, {"col.auto", 1}, {"scol.h", 3000}, {"scol.z0", 0}, {"scol.roll", 0},
        {"beam.z", 3000}, {"sbeam.z", 3000}, {"plate.w", 300}, {"plate.h", 300}, {"plate.t", 12}, {"plate.e", 50},
        {"plate.bd", 16}, {"plate.bl", 300}, {"plate.nx", 2}, {"plate.ny", 2}, {"plate.rot", 0}, {"plate.bolts", 1},
        {"plate.center", 1}, {"slab.z", 3000}, {"slab.t", 150}, {"slab.bw", 0}, {"slab.bd", 0}, {"slab.auto", 1},
        {"drop.d", 50}, {"drop.auto", 1}, {"alu.z", 0}, {"alu.dir", 0}, {"alu.h", 2400}, {"alu.anchor", 0}, {"alu.roll", 0},
        {"cw.z", 0}, {"cw.h", 3500}, {"cw.sp", 1500}, {"cw.sys", 0}, {"cw.fh", 3500}, {"cw.gt", 10}, {"cw.side", 1},
        {"cw.gs", 200}, {"cw.br", 1}, {"glass.z", 0}, {"glass.h", 2400}, {"glass.t", 10}, {"acp.w", 600}, {"acp.h", 1200},
        {"acp.t", 4}, {"sheet.w", 300}, {"sheet.h", 1000}, {"sheet.t", 1.5}};
  ts = {{"col.sec", "RECT 300x300"}, {"scol.sec", "H 150x150x7x10"}, {"beam.sec", "RECT 200x400"},
        {"sbeam.sec", "H 200x100x5.5x8"}, {"alu.sec", "ALU 44.5x101.6x1.6"}, {"cw.tr", "1200"},
        {"cw.ms", "MUL 65x150x2.5"}, {"cw.mu", "MUL 75x200x3"}, {"cw.t", "TR 65x100x2.2"}, {"acp.e", "25"}, {"sheet.e", "20, 10"}};
}
