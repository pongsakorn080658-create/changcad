// ChangCAD - 3D view: CAD plans under the model, snapping like other CAD programs, moving and
// copying parts (drag with the left button or the Move / Copy tools), and the building,
// aluminium and sheet tools.
#include <BRepPrimAPI_MakeSphere.hxx>
#include "Viewer.h"

#include "Build.h"
#include "Plan.h"
#include "Alu.h"
#include "ViewerPrs.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QCursor>
#include <QLineF>
#include <QRegularExpression>

#include <AIS_Point.hxx>
#include <AIS_TextLabel.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp.hxx>
#include <Geom_CartesianPoint.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <gp_Circ.hxx>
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
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <BRep_Tool.hxx>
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
    if (r.visible && r.kind == 0) return r.z;
  return 0;
}

// Rounding of free points (not on a part or a plan line). With a plan shown it is 1 mm, so the cursor
// glides over the drawing instead of hopping between grid points and never lands beside a line.
double Viewer::gridSnap() const {
  if (snapStep <= 0) return 0;
  if (model && !asmMode)
    for (const PlanRef& r : model->plans)
      if (r.visible) return std::min(snapStep, 1.0);
  return snapStep;
}

// One snap for every drawing tool: corners, middles, centres and edges of parts and plans,
// the red/green/blue axes from the last point, then the grid. Shows the marker; uv is on the plane.
bool Viewer::snapUV(const QPoint& pos, const Plane3& pl, QPointF& uv, const QPointF* baseUV) {
  gp_Pnt b;
  if (baseUV) b = pl.at(baseUV->x(), baseUV->y());
  SnapPt s = snapAt(pos, &pl, baseUV ? &b : nullptr);
  if (s.k == SnapPt::None) {
    clearSnap();
    return false;
  }
  showSnap(s, baseUV ? &b : nullptr);
  uv = pl.uv(s.p);
  return true;
}

Plane3 Viewer::levelPlane(double dz) const {
  Plane3 p;
  p.o = gp_Pnt(0, 0, drawBase() + dz);
  return p;
}

// the drawing level: from ±0.00 (the project's datum, world Z = 0) · a CAD drawing's own level is only where that
// drawing sits, never the datum
double Viewer::drawBase() const { return tp.value("work.z", 0); }

bool Viewer::realSnap(const SnapPt& s) {
  return (s.k == SnapPt::End || s.k == SnapPt::Mid || s.k == SnapPt::Int || s.k == SnapPt::Center) && !s.plan;
}

bool Viewer::followSnapZ() const {
  return drawFollowsSnap() && !asmMode && cur != Tool::Move && cur != Tool::Copy && cur != Tool::Rotate && cur != Tool::Mirror &&
         cur != Tool::Drop && cur != Tool::Measure;
}

void Viewer::setDrawLevel(double z, bool followSnap) {
  tp["work.z"] = z;
  tp["work.snapz"] = followSnap ? 1 : 0;
  placeGrid();
  redraw();
}

// the grid lies on the drawing level, so one sees where new parts go
void Viewer::placeGrid() {
  if (ctx.IsNull()) return;
  gp_Trsf t;
  t.SetTranslation(gp_Vec(0, 0, drawBase()));
  for (auto& o : gridObjs) ctx->SetLocation(o, TopLoc_Location(t));
}

void Viewer::plansChanged() {
  showPlans();
  fitGrid(false);
  placeGrid();
  redraw();
}

// ---------------------------------------------------------------- moving a CAD drawing by two points
void Viewer::startPlanMove(int planId) {
  cancel();
  setTool(Tool::Select);
  planMoveId = planId;
  planMoveStage = 1;
  planMoveTrsf = gp_Trsf();
  snapOnlyPlan = planId;
  snapSkipPlan = 0;
  setStatus("ขยับแบบ CAD: คลิกจุดอ้างอิงบนแบบนี้ (เช่น จุดตัดเส้นกริด มุมเสา ระดับ ±0.00) · Esc ยกเลิก");
  redraw(false);
}

// the point under the mouse: a snapped point, else on the drawing's plane (first) or level with the first point
bool Viewer::planMovePoint(const QPoint& pos, gp_Pnt& p) {
  const PlanRef* r = model ? model->plan(planMoveId) : nullptr;
  if (!r) return false;
  SnapPt s = snapAt(pos, nullptr, planMoveStage == 2 ? &planMoveFrom : nullptr);
  if (s.k != SnapPt::None) {
    showSnap(s, planMoveStage == 2 ? &planMoveFrom : nullptr);
    p = s.p;
    return true;
  }
  clearSnap();
  Plane3 pl = model->planPlane(*r);
  if (planMoveStage == 2) {
    pl = Plane3();
    pl.o = gp_Pnt(0, 0, planMoveFrom.Z());
  }
  return rayPlane(pos, pl, p);
}

void Viewer::planMovePress(const QPoint& pos) {
  gp_Pnt p;
  if (!planMovePoint(pos, p)) return;
  if (planMoveStage == 1) {
    planMoveFrom = p;
    planMoveStage = 2;
    snapOnlyPlan = 0;
    snapSkipPlan = planMoveId;
    setStatus("คลิกจุดที่จะให้จุดนั้นไปอยู่ (เช่น จุดเดียวกันบนแปลนหรือบนชิ้นงาน) · แบบเลื่อนตามเมาส์ · Esc ยกเลิก");
    return;
  }
  const int id = planMoveId;
  const gp_Vec by(planMoveFrom, p);
  planMoveId = planMoveStage = 0;
  planMoveTrsf = gp_Trsf();
  snapOnlyPlan = snapSkipPlan = 0;
  clearSnap();
  emit planMoved(id, by);
}

void Viewer::planMoveHover(const QPoint& pos) {
  gp_Pnt p;
  if (!planMovePoint(pos, p)) {
    redraw(false);
    return;
  }
  if (planMoveStage == 2) {
    planMoveTrsf.SetTranslation(planMoveFrom, p);
    const gp_Vec v(planMoveFrom, p);
    setStatus(QString("ขยับ X %1  Y %2  Z %3 มม. · คลิกเพื่อวาง · Esc ยกเลิก").arg(fmt(v.X()), fmt(v.Y()), fmt(v.Z())));
    showPlans();
  }
  redraw(false);
}

void Viewer::showPlans() {
  if (ctx.IsNull() || !model) return;
  static const bool timing = qEnvironmentVariableIsSet("CHANGCAD_TIMING");
  QElapsedTimer timer;
  if (timing) timer.start();
  struct Report {
    bool on;
    QElapsedTimer& t;
    ~Report() {
      if (on) fprintf(stderr, "showPlans %lld ms\n", (long long)t.elapsed());
    }
  } report{timing, timer};
  QMap<int, Handle(AIS_InteractiveObject)> keep;
  QVector<Handle(AIS_InteractiveObject)> next;
  if (!asmMode) {
    for (const PlanRef& r : model->plans) {
      if (!r.visible || !model->planStore.contains(r.id)) continue;
      std::shared_ptr<PlanData> d = model->planStore[r.id]->data;
      if (!d) continue;
      const QPointF base = model->planBase(r);
      QString sig = QString("%1|%2|%3|%4|%5|%6")
                        .arg(r.id)
                        .arg(base.x())
                        .arg(base.y())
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
        // lines are made relative to the drawing's base point (small numbers for the float buffers);
        // where the drawing sits (level, turn, standing up) is its location, changed without remaking it
        found->ox = base.x();
        found->oy = base.y();
        found->z = 0;
        found->dark = planOnDark;
        found->sig = sig;
        found->planId = r.id;
        ctx->Display(found, 0, -1, Standard_False);
        needFull = true;
      }
      gp_Trsf place = planMoveId == r.id ? planMoveTrsf * model->planPlace(r) : model->planPlace(r);
      const gp_Trsf& now = found->LocalTransformation();
      bool same = true;
      for (int i = 1; i <= 3; ++i)
        for (int j = 1; j <= 4; ++j) same = same && std::abs(now.Value(i, j) - place.Value(i, j)) < 1e-9;
      if (!same) {
        ctx->SetLocation(found, TopLoc_Location(place));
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

static Feature memberF(const QString& sec, const QVector<gp_Pnt>& p3, const QString& kind, const QString& group);

QVector<Feature> Viewer::trussFeatures(const gp_Pnt& A, const gp_Pnt& B) {
  QVector<Feature> fs;
  static int made = 0;
  const QString grp = QString("truss:%1").arg(++made);
  const QString chord = ts.value("truss.chord", "PIPE 60.5x3.2"), web = ts.value("truss.web", "PIPE 34x2.3");
  for (const Build::TrussBar& b : Build::trussBars(A, B, tp.value("truss.d", 800), tp.value("truss.p", 1000), int(tp.value("truss.web", 0)),
                                                   tp.value("truss.end", 1) > 0.5, tp.value("truss.down") > 0.5)) {
    Feature f = memberF(b.role <= 1 ? chord : web, {b.a, b.b}, "truss", "steel");
    f.S["role"] = b.role <= 1 ? "chord" : "web";
    f.S["grp"] = grp;
    f.P["anchor"] = 0;  // the bars' centre lines meet at the nodes
    fs << f;
  }
  return fs;
}

bool Viewer::planChain(const QPoint& pos, double z, bool whole, QVector<gp_Pnt>& out, bool* standing) {
  if (!model || view.IsNull()) return false;
  const Handle(Graphic3d_Camera)& cam = view->Camera();
  Standard_Integer W = 0, H = 0;
  view->Window()->Size(W, H);
  auto proj = [&](const gp_Pnt& p) {
    const gp_Pnt n = cam->Project(p);
    return QPointF((n.X() + 1) * 0.5 * W, (1 - n.Y()) * 0.5 * H);
  };
  double bestDepth = 1e300;
  bool found = false;
  for (const PlanRef& r : model->plans) {
    if (!r.visible) continue;
    PlanData* d = model->planData(r.id);
    if (!d) continue;
    Plane3 pp = model->planPlane(r);
    if (r.kind == 0) pp.o.SetZ(z);  // a plan guides on the level the steel goes (from ±0.00), not its own
    gp_Pnt hit;
    if (!rayPlane(pos, pp, hit)) continue;
    const QPointF h0 = proj(hit), h1 = proj(hit.Translated(gp_Vec(pp.x) * 100)), h2 = proj(hit.Translated(gp_Vec(pp.y()) * 100));
    const double ppm = std::max(QLineF(h0, h1).length(), QLineF(h0, h2).length()) / 100;
    if (ppm < 1e-12) continue;
    const double depth = gp_Vec(cam->Eye(), hit).Dot(gp_Vec(cam->Direction()));
    if (depth > bestDepth) continue;
    gp_Pnt w = hit;
    if (r.kind == 0) w.SetZ(r.z);
    QVector<QPointF> pts;
    if (!d->chainAt(model->worldToPlan(r, w), 10 / ppm, r.hidden, whole, pts)) continue;
    out.clear();
    for (const QPointF& p : pts) {
      gp_Pnt q = model->planToWorld(r, p);
      if (r.kind == 0) q.SetZ(z);
      out << q;
    }
    bestDepth = depth;
    found = true;
    if (standing) *standing = r.kind != 0;
  }
  return found;
}

bool Viewer::planLoop(const QPoint& pos, SkShape& out, double maxArea, double* area, gp_Pnt* centre, const Plane3* plane) {
  if (!model) return false;
  for (const PlanRef& r : model->plans) {
    if (!r.visible) continue;
    PlanData* d = model->planData(r.id);
    if (!d || r.kind != 0) continue;  // outlines to build on come from drawings lying flat
    // on a slab: the outline under the mouse on the slab's level, not the one hidden under the slab
    double z = r.z;
    if (plane && std::abs(plane->n.Z()) > 0.999) z = plane->o.Z();
    Plane3 pp;
    pp.o = gp_Pnt(0, 0, z);
    gp_Pnt hit;
    if (!rayPlane(pos, pp, hit)) continue;
    QVector<Seg> loop;
    if (!d->loopAt(model->worldToPlan(r, hit), r.hidden, loop) || loop.isEmpty()) continue;
    double a = Plan::loopArea(loop);
    if (maxArea > 0 && a > maxArea) continue;
    // drawing point -> model X, Y (the drawing may be turned and moved)
    auto W = [&](double x, double y) {
      const gp_Pnt w = model->planToWorld(r, QPointF(x, y));
      return QPointF(w.X(), w.Y());
    };
    out = SkShape();
    if (loop.size() == 1 && loop[0].t == 'A' && loop[0].a[4] - loop[0].a[3] >= 2 * M_PI - 1e-6) {
      out.t = "circle";
      const QPointF c = W(loop[0].a[0], loop[0].a[1]);
      out.v[0] = c.x();
      out.v[1] = c.y();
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
        const QPointF wu = W(u.x(), u.y()), wv = W(v.x(), v.y());
        g.a[0] = wu.x();
        g.a[1] = wu.y();
        g.a[2] = wv.x();
        g.a[3] = wv.y();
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
      const QPointF c = W((x0 + x1) / 2, (y0 + y1) / 2);
      *centre = gp_Pnt(c.x(), c.y(), r.z);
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
      // middle of flat faces (top of a column, a plate): a beam or bolt often goes right there
      TopTools_IndexedMapOfShape fm;
      TopExp::MapShapes(s, TopAbs_FACE, fm);
      if (fm.Extent() <= 3000)
        for (int i = 1; i <= fm.Extent(); ++i) {
          const TopoDS_Face& f = TopoDS::Face(fm(i));
          if (BRepAdaptor_Surface(f, Standard_False).GetType() != GeomAbs_Plane) continue;
          GProp_GProps g;
          BRepGProp::SurfaceProperties(f, g);
          if (g.Mass() > 1e-9) bs.centers.push_back(g.CentreOfMass());
        }
    } catch (...) {
    }
  }
  return snapCache.insert(id, bs).value();
}

static gp_Dir perpTo(const gp_Dir& n) { return std::abs(n.X()) > 0.9 ? gp::DY() : gp::DX(); }
static gp_Dir axisDir(int k) { return k == 0 ? gp::DX() : k == 1 ? gp::DY() : gp::DZ(); }

gp_Dir Viewer::rotN() const { return rtAxis <= 2 ? axisDir(rtAxis) : rtAxis == 5 && rtStage <= 1 ? viewAxis() : rtN; }

gp_Dir Viewer::viewAxis() const {
  if (view.IsNull()) return gp::DZ();
  const gp_Dir d = view->Camera()->Direction();
  const double ax = std::abs(d.X()), ay = std::abs(d.Y()), az = std::abs(d.Z());
  if (az >= ax * 0.6 && az >= ay * 0.6) return gp::DZ();  // a plan or a 3D view: turns on the plan
  return ay >= ax ? gp::DY() : gp::DX();                  // a front / back or side view: turns in the drawing
}

Plane3 Viewer::pivotPlane() const {
  Plane3 pl = levelPlane(0);
  const gp_Dir n = rtAxis <= 2 || rtAxis == 5 ? rotN() : viewAxis();
  if (std::abs(n.Z()) > 0.99) return pl;
  pl.n = n;
  pl.x = std::abs(n.X()) > 0.9 ? gp::DY() : gp::DX();
  if (dragBody && bodyAis.contains(dragBody)) {
    const BodySnap& bs = const_cast<Viewer*>(this)->bodySnap(dragBody);
    if (!bs.box.IsVoid()) pl.o = gp_Pnt((bs.box.CornerMin().XYZ() + bs.box.CornerMax().XYZ()) / 2);
  }
  return pl;
}

QString Viewer::rotAxisName() const {
  static const char* axn[] = {"แกนแดง X", "แกนเขียว Y", "แกนน้ำเงิน Z", "แกนตั้งฉากกับหน้าที่คลิก", "แกนตาม 2 จุดที่คลิก"};
  if (rtAxis == 5) {
    const gp_Dir n = rotN();
    return std::abs(n.Z()) > 0.99 ? QString("แกน Z (หมุนบนแปลน)") : std::abs(n.X()) > 0.99 ? QString("แกน X (หมุนในรูปด้าน / รูปตัดที่ดูอยู่)")
                                                                                     : QString("แกน Y (หมุนในรูปด้าน / รูปตัดที่ดูอยู่)");
  }
  return QString::fromUtf8(axn[std::clamp(rtAxis, 0, 4)]);
}

void Viewer::setRotAxis(int a) {
  tp["rot.axis"] = a;
  if (cur != Tool::Rotate) return;
  rtAxis = std::clamp(a, 0, 5);
  if (rtAxis == 5) {
    // as the view: the axis is taken now (or when the pivot is clicked)
    if (rtStage == 4) rtStage = 2;
    if (rtStage >= 2) {
      rtN = viewAxis();
      if (rtStage == 3) {
        gp_Vec r = rtRef - gp_Vec(rtN) * rtRef.Dot(gp_Vec(rtN));
        rtRef = r.Magnitude() > 1e-6 ? r.Normalized() : gp_Vec(perpTo(rtN));
      }
      QPoint cp = mapFromGlobal(QCursor::pos());
      if (rect().contains(cp)) rotMirMove(cp, QApplication::keyboardModifiers());
    }
    setStatus("หมุนรอบ" + rotAxisName());
    redraw(false);
    return;
  }
  if (rtAxis >= 3 || rtStage == 4) {
    // a face / two points: the pivot and the axis are clicked again
    if (rtStage >= 1) rtStage = 1;
    endMovePreview();
    clearPreview();
    clearSnap();
    setStatus(rtAxis == 3 ? "คลิกบนหน้าของชิ้นงาน ตรงจุดหมุน: ชิ้นงานหมุนรอบแกนที่ตั้งฉากกับหน้านั้น"
                          : "คลิกจุดแรกของแกนหมุน (มุม ปลายเส้น กึ่งกลาง สแนปให้)");
    return;
  }
  axisKey(rtAxis == 0 ? Qt::Key_Right : rtAxis == 1 ? Qt::Key_Left : Qt::Key_Up);
}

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
  static const bool timing = qEnvironmentVariableIsSet("CHANGCAD_TIMING");
  QElapsedTimer timer;
  if (timing) timer.start();
  struct Report {
    bool on;
    QElapsedTimer& t;
    ~Report() {
      if (on) fprintf(stderr, "snap %lld ms\n", (long long)t.elapsed());
    }
  } report{timing, timer};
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
  // points (end, crossing, centre, middle) compete by distance on screen, ends winning a near tie,
  // so the middle of a line is easy to catch when the mouse is near the middle
  auto rank = [](SnapPt::K k) {
    switch (k) {
      case SnapPt::End:
      case SnapPt::Int:
      case SnapPt::Center:
      case SnapPt::Mid: return 0;
      case SnapPt::Axis: return 3;
      case SnapPt::OnEdge: return 4;
      case SnapPt::OnFace: return 5;
      case SnapPt::Grid: return 6;
      default: return 7;
    }
  };
  int bestR = 99;
  double bestD = 1e18;
  const double pxr = devicePixelRatioF();
  auto offer = [&](SnapPt::K k, const gp_Pnt& p, double dpx, bool plan, int body, int axis = -1) {
    int r = rank(k);
    double sc = dpx - (k == SnapPt::End || k == SnapPt::Int ? 3.0 * pxr : 0.0);
    if (r < bestR || (r == bestR && sc < bestD)) {
      bestR = r;
      bestD = sc;
      best.k = k;
      best.p = p;
      best.plan = plan;
      best.body = body;
      best.axis = axis;
    }
  };

  // the nearest straight edge under the mouse (a part's or a plan's), to cross it with a guide line
  double edgeD = 1e18;
  gp_Pnt edgeA, edgeB;
  bool edgePlan = false;
  // points and edges of the parts (not the ones being moved)
  const QVector<int> skip = skipBody ? groupOf(skipBody) : QVector<int>();
  if (!planOnly && !asmMode) {
    for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
      int id = it.key();
      if (skip.contains(id)) continue;
      const BodySnap& bs = bodySnap(id);
      if (bs.box.IsVoid()) continue;
      double x0, y0, z0, x1, y1, z1;
      bs.box.Get(x0, y0, z0, x1, y1, z1);
      // the part's box on screen (QRectF::united skips empty rectangles, so the corners are gathered by hand)
      double sx0 = 1e300, sy0 = 1e300, sx1 = -1e300, sy1 = -1e300;
      for (int c = 0; c < 8; ++c) {
        QPointF q = proj(gp_Pnt(c & 1 ? x1 : x0, c & 2 ? y1 : y0, c & 4 ? z1 : z0));
        sx0 = std::min(sx0, q.x()), sx1 = std::max(sx1, q.x());
        sy0 = std::min(sy0, q.y()), sy1 = std::max(sy1, q.y());
      }
      if (m.x() < sx0 - tol || m.x() > sx1 + tol || m.y() < sy0 - tol || m.y() > sy1 + tol) continue;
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
      if (bestR <= 0) continue;
      for (const QVector<gp_Pnt>& pl : bs.polys) {
        for (int i = 0; i + 1 < pl.size(); ++i) {
          QPointF a = proj(pl[i]), b = proj(pl[i + 1]);
          QPointF ab = b - a;
          double L2 = ab.x() * ab.x() + ab.y() * ab.y();
          double t = L2 < 1e-12 ? 0 : std::clamp(((m.x() - a.x()) * ab.x() + (m.y() - a.y()) * ab.y()) / L2, 0.0, 1.0);
          double dd = QLineF(a + ab * t, m).length();
          if (dd < tol) offer(SnapPt::OnEdge, pl[i].Translated(gp_Vec(pl[i], pl[i + 1]) * t), dd, false, id);
          if (dd < tol && dd < edgeD) edgeD = dd, edgeA = pl[i], edgeB = pl[i + 1], edgePlan = false;
        }
      }
    }
  }

  // a point on a face under the mouse
  bool faceHit = false;
  gp_Pnt faceP;
  if (!planOnly) {
    QPoint dd = dev(pos);
    ctx->MoveTo(dd.x(), dd.y(), view, Standard_False);
    const Handle(StdSelect_ViewerSelector3d)& sel = ctx->MainSelector();
    for (int i = 1; i <= sel->NbPicked(); ++i) {
      Handle(SelectMgr_EntityOwner) ow = sel->Picked(i);
      if (ow.IsNull()) continue;
      Handle(BodyPrs) bp = Handle(BodyPrs)::DownCast(ow->Selectable());
      if (bp.IsNull() || skip.contains(bp->bodyId)) continue;
      faceP = sel->PickedPoint(i);
      faceHit = true;
      offer(SnapPt::OnFace, faceP, 0, false, bp->bodyId);
      break;
    }
    if (ctx->HasDetected()) ctx->ClearDetected(Standard_False);
  }
  // depth along the view: a plan point behind the part under the mouse is hidden, so it is not caught
  auto depth = [&](const gp_Pnt& p) { return gp_Vec(cam->Eye(), p).Dot(gp_Vec(cam->Direction())); };

  // lines of the plans
  for (const PlanRef& r : model->plans) {
    if (!r.visible || asmMode) continue;
    PlanData* d = model->planData(r.id);
    if (!d) continue;
    if (snapOnlyPlan && r.id != snapOnlyPlan) continue;
    if (snapSkipPlan && r.id == snapSkipPlan) continue;
    // Drawing on a level above or below the plan (beams at +3000, a drop on a slab): the plan acts as a
    // guide on that level, so the point found is the one under the mouse, not one hidden under the slab.
    // A standing drawing (section, elevation) is caught on its own plane.
    Plane3 pp = model->planPlane(r);
    if (planMoveId == r.id) {
      pp.o.Transform(planMoveTrsf);
      pp.x.Transform(planMoveTrsf);
      pp.n.Transform(planMoveTrsf);
    }
    const bool lift = r.kind == 0 && plane && std::abs(plane->n.Z()) > 0.999;
    const double z = lift ? plane->o.Z() : pp.o.Z();
    if (lift) pp.o.SetZ(z);
    gp_Pnt hit;
    if (!rayPlane(pos, pp, hit)) continue;
    QPointF h0 = proj(hit), h1 = proj(hit.Translated(gp_Vec(pp.x) * 100)), h2 = proj(hit.Translated(gp_Vec(pp.y()) * 100));
    double ppm = std::max(QLineF(h0, h1).length(), QLineF(h0, h2).length()) / 100;  // pixels per mm
    if (ppm < 1e-12) continue;
    gp_Trsf toWorld = model->planPlace(r);
    if (planMoveId == r.id) toWorld = planMoveTrsf * toWorld;
    const QPointF base = model->planBase(r);
    gp_Pnt local = hit.Transformed(toWorld.Inverted());
    if (lift) local.SetZ(0);
    PlanSnap ps = d->snap(QPointF(local.X() + base.x(), local.Y() + base.y()), tol / ppm, r.hidden);
    if (ps.k == PlanSnap::None) continue;
    auto onW = [&](const QPointF& q) {
      gp_Pnt w = gp_Pnt(q.x() - base.x(), q.y() - base.y(), 0).Transformed(toWorld);
      if (lift) w.SetZ(z);
      return w;
    };
    gp_Pnt p = onW(ps.p);
    if (faceHit && depth(p) > depth(faceP) + 1.0) continue;
    SnapPt::K k = ps.k == PlanSnap::End      ? SnapPt::End
                  : ps.k == PlanSnap::Mid    ? SnapPt::Mid
                  : ps.k == PlanSnap::Center ? SnapPt::Center
                  : ps.k == PlanSnap::Int    ? SnapPt::Int
                                             : SnapPt::OnEdge;
    const double pd = QLineF(proj(p), m).length();
    offer(k, p, pd, true, 0);
    if (ps.k == PlanSnap::Near && ps.line && pd < edgeD) {
      edgeD = pd;
      edgeA = onW(ps.s0);
      edgeB = onW(ps.s1);
      edgePlan = true;
    }
  }


  // along the red / green / blue axis from the last point
  gp_Pnt ro;
  gp_Dir rv;
  bool hasRay = ray(pos, ro, rv);
  const int lock = lockAxis >= 0 ? lockAxis : shiftAxis;
  // the plane's own directions count as axes too when it is tilted (drawing on a sloped face)
  planeAxes = plane && std::abs(plane->n.X()) < 0.999 && std::abs(plane->n.Y()) < 0.999 && std::abs(plane->n.Z()) < 0.999;
  if (planeAxes) {
    planeAxis[0] = plane->x;
    planeAxis[1] = plane->y();
  }
  auto dirOf = [&](int k) { return k >= 3 && planeAxes ? planeAxis[std::min(k - 3, 1)] : axisDir(std::min(k, 2)); };
  if (base && hasRay && lock < 0) {
    for (int k = 0; k < (planeAxes ? 5 : 3); ++k) {
      gp_Dir a = dirOf(k);
      // a path tool works on its plane; moving a part may go up and down too
      if (plane && std::abs(a.Dot(plane->n)) > (k >= 3 ? 1e-6 : planeAxes ? 1e-3 : 0.5) && !(dragOn || mvStage == 2 || path3d())) continue;
      if (std::abs(a.Dot(rv)) > 0.995) continue;                // looking straight along it
      gp_Pnt p = closestOnLine(*base, a, ro, rv);
      double dd = QLineF(proj(p), m).length();
      if (dd < tol) offer(SnapPt::Axis, p, dd, false, 0, k);
    }
  }

  // where the guide line from the last point crosses the edge under the mouse (a wall running along X
  // up to grid line F): the exact crossing, not a rounded point near it
  auto crossEdge = [&](const gp_Dir& a, gp_Pnt& out) -> bool {
    if (!base || edgeD > tol) return false;
    gp_Vec e(edgeA, edgeB);
    if (e.Magnitude() < 1e-9) return false;
    const gp_Vec w0(edgeA, *base);
    const double A = gp_Vec(a).Dot(gp_Vec(a)), B = gp_Vec(a).Dot(e), C = e.Dot(e), D = gp_Vec(a).Dot(w0), E = e.Dot(w0);
    const double den = A * C - B * B;
    if (std::abs(den) < 1e-9 * A * C) return false;  // parallel
    const double t = (B * E - C * D) / den, sv = (A * E - B * D) / den;
    if (sv < -1e-6 || sv > 1 + 1e-6) return false;
    const gp_Pnt pa = base->Translated(gp_Vec(a) * t), pe = edgeA.Translated(e * sv);
    if (QLineF(proj(pa), proj(pe)).length() > 2.0 * pxr) return false;  // they only look crossed
    if (QLineF(proj(pa), m).length() > tol) return false;
    out = pa;
    return true;
  };
  if (best.k == SnapPt::Axis) {
    gp_Pnt x;
    if (crossEdge(dirOf(best.axis), x)) {
      best.k = SnapPt::Int;
      best.p = x;
      best.plan = edgePlan;
      bestR = 0;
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

  const double gs = gridSnap();
  auto gridRound = [&](double t) { return gs > 0 ? std::round(t / gs) * gs : t; };
  if (base && best.k == SnapPt::Axis) {
    gp_Dir a = dirOf(best.axis);
    best.p = base->Translated(gp_Vec(a) * gridRound(gp_Vec(*base, best.p).Dot(gp_Vec(a))));
  }
  // held on an axis: real points are carried onto the axis, otherwise follow the mouse along it
  if (base && lock >= 0) {
    gp_Dir a = dirOf(lock);
    gp_Pnt x;
    if (bestR > 0 && crossEdge(a, x)) {
      best.k = SnapPt::Int;
      best.p = x;
      best.plan = edgePlan;
      bestR = 0;
    }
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
    case SnapPt::Axis:
      n = s.axis >= 3 ? QString("ตามแนวระนาบ") : QString("ตาม%1").arg(QString::fromUtf8(ax[std::clamp(s.axis, 0, 2)]));
      break;
    default: break;
  }
  if (s.plan && !n.isEmpty()) n += " · แปลน";
  if (s.locked && s.axis >= 0)
    n = (s.axis >= 3 ? QString("ล็อคแนวระนาบ") : QString("ล็อค%1").arg(QString::fromUtf8(ax[std::clamp(s.axis, 0, 2)]))) +
        (s.k == SnapPt::Axis ? "" : " · " + n);
  return n;
}

void Viewer::clearSnap() {
  if (ctx.IsNull()) return;
  for (Handle(AIS_InteractiveObject)* o : {&snapMark, &snapLabel, &axisLine, &rubber, &tagLabel}) {
    if (!o->IsNull()) {
      ctx->Remove(*o, Standard_False);
      o->Nullify();
    }
  }
}

void Viewer::showSnap(const SnapPt& s, const gp_Pnt* base) {
  clearSnap();
  if (ctx.IsNull() || s.k == SnapPt::None) return;
  static const QRgb axisCol[] = {0xd62828, 0x15a04a, 0x2546f0, 0xc026d3, 0xc026d3};
  QRgb col = 0x6b7280;
  Aspect_TypeOfMarker mk = Aspect_TOM_PLUS;
  switch (s.k) {
    case SnapPt::End: col = 0x15a04a, mk = Aspect_TOM_O_POINT; break;
    case SnapPt::Int: col = 0xe08a00, mk = Aspect_TOM_O_X; break;
    case SnapPt::Center: col = 0x7b2ff7, mk = Aspect_TOM_O_PLUS; break;
    case SnapPt::Mid: col = 0x0891b2, mk = Aspect_TOM_O; break;
    case SnapPt::OnEdge: col = 0xd62828, mk = Aspect_TOM_X; break;
    case SnapPt::OnFace: col = 0x2546f0, mk = Aspect_TOM_STAR; break;
    case SnapPt::Axis: col = axisCol[std::clamp(s.axis, 0, 4)], mk = Aspect_TOM_PLUS; break;
    default: col = 0x6b7280, mk = Aspect_TOM_PLUS; break;
  }
  if (s.locked && s.axis >= 0 && s.k != SnapPt::Axis) col = axisCol[std::clamp(s.axis, 0, 4)];
  const double dpr = devicePixelRatioF();
  Handle(AIS_Point) pt = new AIS_Point(new Geom_CartesianPoint(s.p));
  pt->SetMarker(mk);
  pt->SetColor(rgb(col));
  pt->Attributes()->SetPointAspect(new Prs3d_PointAspect(mk, rgb(col), 2.2 * dpr));
  pt->SetZLayer(liveTopLayer);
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
    lb->SetZLayer(liveTopLayer);
    ctx->Display(lb, 0, -1, Standard_False);
    snapLabel = lb;
  }
  if (base && s.axis >= 0 && base->Distance(s.p) > 1e-6) {
    Handle(AIS_Shape) l = new AIS_Shape(BRepBuilderAPI_MakeEdge(*base, s.p).Edge());
    l->Attributes()->SetWireAspect(new Prs3d_LineAspect(rgb(axisCol[std::clamp(s.axis, 0, 4)]), Aspect_TOL_DASH, 2.0));
    l->SetColor(rgb(axisCol[std::clamp(s.axis, 0, 4)]));
    l->SetWidth(2.0);
    l->SetZLayer(liveTopLayer);
    ctx->Display(l, AIS_WireFrame, -1, Standard_False);
    axisLine = l;
  } else if (base && base->Distance(s.p) > 1e-6 && (dragOn || mvStage == 2)) {
    Handle(AIS_Shape) l = new AIS_Shape(BRepBuilderAPI_MakeEdge(*base, s.p).Edge());
    l->Attributes()->SetWireAspect(new Prs3d_LineAspect(rgb(0x55585f), Aspect_TOL_DASH, 1.5));
    l->SetColor(rgb(0x55585f));
    l->SetZLayer(liveTopLayer);
    ctx->Display(l, AIS_WireFrame, -1, Standard_False);
    rubber = l;
  }
}

void Viewer::axisKey(int key) {
  if (cur == Tool::Rotate && rtStage >= 1) {
    // the arrows choose the axis the part turns about
    rtAxis = key == Qt::Key_Right ? 0 : key == Qt::Key_Left ? 1 : 2;
    tp["rot.axis"] = rtAxis;
    if (rtStage == 4) rtStage = 2;
    const gp_Dir n = axisDir(rtAxis);
    if (rtStage == 3) {
      gp_Vec r = rtRef - gp_Vec(n) * rtRef.Dot(gp_Vec(n));
      rtRef = r.Magnitude() > 1e-6 ? r.Normalized() : gp_Vec(perpTo(n));
    }
    static const char* ax[] = {"แกนแดง X", "แกนเขียว Y", "แกนน้ำเงิน Z"};
    setStatus(QString("หมุนรอบ%1 · → แกน X · ← แกน Y · ↑ หรือ ↓ แกน Z").arg(QString::fromUtf8(ax[rtAxis])));
    QPoint cp = mapFromGlobal(QCursor::pos());
    if (rect().contains(cp) && rtStage >= 2) {
      rotMirMove(cp, QApplication::keyboardModifiers());
      redraw(false);
    }
    return;
  }
  int want = key == Qt::Key_Right ? 0 : key == Qt::Key_Left ? 1 : key == Qt::Key_Up ? 2 : -1;
  lockAxis = (want >= 0 && lockAxis == want) ? -1 : want;
  static const char* ax[] = {"แกนแดง X", "แกนเขียว Y", "แกนน้ำเงิน Z"};
  setStatus(lockAxis >= 0 ? QString("ล็อค%1 แล้ว · กดลูกศรเดิมหรือลูกศรลงเพื่อปลด").arg(QString::fromUtf8(ax[lockAxis]))
                          : QString("ปลดล็อคแกนแล้ว"));
  QPoint cp = mapFromGlobal(QCursor::pos());
  if (rect().contains(cp) && busy()) {
    if (cur == Tool::Measure) measureMove(cp);
    else if (buildTool()) buildMove(cp, QApplication::keyboardModifiers());
    else sketchMove(cp);
    redraw(false);
  }
}

// Move tool: Ctrl held = copy, a tap on Ctrl switches between moving and copying (like SketchUp)
bool Viewer::copyOn(Qt::KeyboardModifiers m) const {
  const bool ctrl = m & Qt::ControlModifier;
  if (cur == Tool::Copy) return true;
  if (dragOn) return ctrl;
  return mvCopy || ctrl;
}

void Viewer::ctrlKey(bool down) {
  if (down) {
    ctrlTap = true;
  } else {
    if (ctrlTap && (cur == Tool::Move || cur == Tool::Rotate || cur == Tool::Mirror)) {
      mvCopy = !mvCopy;
      const char* base = cur == Tool::Move ? "ย้าย" : cur == Tool::Rotate ? "หมุน" : "สะท้อน (Mirror)";
      setStatus(mvCopy ? "โหมดคัดลอก (+) · ชิ้นเดิมอยู่ที่เดิม · กด Ctrl อีกครั้งเพื่อไม่เก็บชิ้นเดิม"
                       : "โหมดไม่เก็บชิ้นเดิม · กด Ctrl อีกครั้งเป็นคัดลอก");
      emit hint(QString::fromUtf8(base) + (mvCopy ? " + คัดลอก" : ""), toolHint());
    }
    ctrlTap = false;
  }
  QPoint cp = mapFromGlobal(QCursor::pos());
  if (rect().contains(cp) && (dragOn || mvStage == 2 || rtStage >= 2)) {
    buildMove(cp, down ? Qt::KeyboardModifiers(Qt::ControlModifier) : Qt::KeyboardModifiers(Qt::NoModifier));
    redraw(false);
  }
}

// after a copy is placed the next one follows the mouse from the same grip point, until Esc (as in AutoCAD)
void Viewer::keepCopying(const QPoint& pos) {
  if (!model->body(dragBody) || !bodyAis.contains(dragBody)) {
    mvStage = 1;
    clearSnap();
    return;
  }
  mvStage = 2;
  if (cur == Tool::Move) mvCopy = true;  // the Move tool went on copying: stay so until Esc
  if (rect().contains(pos)) buildMove(pos, QApplication::keyboardModifiers());
  setStatus("วางสำเนาแล้ว · คลิกวางต่อได้เรื่อยๆ หรือพิมพ์ระยะ · Esc จบคำสั่ง");
  redraw(false);
}

bool Viewer::busy() const {
  return stage >= 1 || !bpath.isEmpty() || mvStage == 2 || dragOn || pushActive || weldFirst || dropBody || rtStage >= 2 || secStage > 0 ||
         !measure.isEmpty();
}

// ---------------------------------------------------------------- moving and copying parts
void Viewer::moveStatus(const gp_Vec& v, bool copy) {
  setStatus(QString("%1 %2 มม. (X %3  Y %4  Z %5) · ลูกศร → ← ↑ ล็อคแกน X Y Z · Shift ค้าง = ล็อคแนวที่เห็น%6 · Esc ยกเลิก")
                .arg(copy ? "คัดลอกไป" : "ย้าย", fmt(v.Magnitude()), fmt(v.X()), fmt(v.Y()), fmt(v.Z()),
                     dragOn ? " · กด Ctrl ค้าง = คัดลอก" : " · พิมพ์ระยะแล้ว Enter ได้"));
}

void Viewer::previewMove(int body, const gp_Trsf& t, bool copy) {
  if (ctx.IsNull() || !bodyAis.contains(body)) return;
  if (asmMode) {
    ctx->SetLocation(bodyAis[body], TopLoc_Location(t));
    needFull = true;
    return;
  }
  // the part (with the parts that go with it) follows the mouse as ghosts in a live layer: only that layer
  // is repainted while moving, so a big plan underneath does not slow the mouse down. Moved parts are hidden
  // until the move ends.
  if (ghosts.isEmpty() || ghostBody != body || ghostCopy != copy) {
    for (auto& g : ghosts) ctx->Remove(g, Standard_False);
    ghosts.clear();
    for (int id : hiddenBodies)
      if (bodyAis.contains(id)) {
        ctx->Display(bodyAis[id], styleMode == 2 ? AIS_WireFrame : AIS_Shaded, 0, Standard_False);
        if (selMany.contains(id)) ctx->HilightWithColor(bodyAis[id], ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
      }
    hiddenBodies.clear();
    for (int id : groupOf(body)) {
      if (!bodyAis.contains(id)) continue;
      Handle(AIS_Shape) g;
      if (copy) {
        g = new AIS_Shape(model->shape.value(id));
        g->SetColor(rgb(ADDC));
        g->SetTransparency(0.45);
        g->Attributes()->SetFaceBoundaryDraw(Standard_True);
        g->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(rgb(ADDC), Aspect_TOL_SOLID, 1.2));
      } else {
        Handle(BodyPrs) bp = new BodyPrs(model->shape.value(id));
        Handle(Prs3d_Drawer) dr = bp->Attributes();
        dr->SetDeviationCoefficient(0.0006);
        dr->SetDeviationAngle(8.0 * M_PI / 180.0);
        dr->SetFaceBoundaryDraw(styleMode == 0);
        dr->SetFaceBoundaryAspect(new Prs3d_LineAspect(rgb(0x2a2d35), Aspect_TOL_SOLID, 1.2));
        const Body* b = model->body(id);
        bp->setMat(MatLib::get().find(b ? b->mat : QString()));
        g = bp;
        ctx->Erase(bodyAis[id], Standard_False);
        hiddenBodies.push_back(id);
      }
      // a mirrored ghost shows its inside faces: draw both sides
      if (g->Attributes()->HasOwnShadingAspect() || !g->Attributes()->ShadingAspect().IsNull())
        g->Attributes()->ShadingAspect()->Aspect()->SetFaceCulling(Graphic3d_TypeOfBackfacingModel_DoubleSided);
      g->SetZLayer(liveLayer);
      ctx->Display(g, styleMode == 2 && !copy ? AIS_WireFrame : AIS_Shaded, -1, Standard_False);
      ghosts.push_back(g);
    }
    ghostBody = body;
    ghostCopy = copy;
    needFull = true;  // once, when the ghosts appear
  }
  for (auto& g : ghosts) ctx->SetLocation(g, TopLoc_Location(t));
}

void Viewer::endMovePreview() {
  if (ctx.IsNull()) return;
  if (!ghosts.isEmpty()) {
    for (auto& g : ghosts) ctx->Remove(g, Standard_False);
    ghosts.clear();
    ghostBody = 0;
    needFull = true;
  }
  for (int id : hiddenBodies)
    if (bodyAis.contains(id)) {
      ctx->Display(bodyAis[id], styleMode == 2 ? AIS_WireFrame : AIS_Shaded, 0, Standard_False);
      if (selMany.contains(id)) ctx->HilightWithColor(bodyAis[id], ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
      needFull = true;
    }
  hiddenBodies.clear();
  if (!asmMode)
    for (auto& a : bodyAis)
      if (a->HasTransformation()) ctx->SetLocation(a, TopLoc_Location()), needFull = true;
  if (asmMode) needFull = true;
}

// one move / copy step for the part and the parts that go with it; copies made together are kept together
QVector<Feature> Viewer::placeFeats(int body, const gp_Trsf& t, bool copy, int step) const {
  QVector<Feature> fs;
  const QVector<int> set = groupOf(body);
  for (int id : set) {
    Feature f;
    f.type = copy ? FT::Copy : FT::Move;
    if (copy) f.src = id;
    else f.body = id;
    f.trsf = t;
    // copies of a group make a new group; pieces picked together but loose stay loose
    if (copy && set.size() > 1) {
      const QString g = model->groupKey(id);
      if (!g.isEmpty()) f.S["grp"] = QString("%1:%2").arg(step).arg(g);
    }
    fs.push_back(f);
  }
  return fs;
}

void Viewer::commitMove(int body, const gp_Trsf& t, bool copy) {
  endMovePreview();
  if (!t.IsNegative() && t.TranslationPart().Modulus() < 1e-9 && std::abs(t.GetRotation().GetRotationAngle()) < 1e-12) return;
  QVector<Feature> fs = placeFeats(body, t, copy, 1);
  if (fs.size() == 1) {
    emit commit(fs[0]);
    return;
  }
  const bool mirror = t.IsNegative(), turn = !mirror && std::abs(t.GetRotation().GetRotationAngle()) > 1e-9;
  emit commitMany(fs, QString(selMany.size() > 1 ? "%1 %2 ชิ้นพร้อมกัน" : "%1 %2 ชิ้นพร้อมกัน (โครง กระจก ขายึด)")
                          .arg(copy ? (mirror ? "สะท้อนเป็นชิ้นใหม่" : turn ? "หมุนคัดลอก" : "คัดลอก") : (mirror ? "สะท้อน" : turn ? "หมุน" : "ย้าย"))
                          .arg(fs.size()));
}

// ---------------------------------------------------------------- building tools
bool Viewer::buildTool() const {
  switch (cur) {
    case Tool::Stretch:
    case Tool::Section:
    case Tool::Copy:
    case Tool::Column:
    case Tool::TieCol:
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
    case Tool::Stair:
    case Tool::Spiral:
    case Tool::DoorWin:
    case Tool::Clad:
    case Tool::Notch:
    case Tool::Drill:
    case Tool::Corner:
    case Tool::Roof:
    case Tool::Reinf:
    case Tool::Arm:
    case Tool::CutAround:
    case Tool::Angle:
    case Tool::Divide: return true;
    case Tool::Move:
    case Tool::Rotate:
    case Tool::Mirror: return !asmMode;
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
    case Tool::Panel:
    case Tool::Sheet: return panelMode() == 1 || panelMode() == 2;
    default: return false;
  }
}

int Viewer::panelMode() const {
  if (cur != Tool::Panel && cur != Tool::Sheet) return 0;
  return std::clamp(int(std::lround(tp.value(cur == Tool::Panel ? "acp.mode" : "sheet.mode", 3))), 0, 3);
}

// the panel made from the points clicked: a sheet filling the frame (mode 1) or drawn by its section (mode 2)
bool Viewer::panelFinish(Feature& f, bool quiet) {
  const bool acp = cur == Tool::Panel;
  const QString pre = acp ? "acp." : "sheet.";
  const int mode = panelMode();
  f.type = FT::Panel;
  f.S["kind"] = acp ? "acp" : "sheet";
  f.P["t"] = tp.value(pre + "t", acp ? 4 : 1.5);
  if (mode == 2) {
    if (bpath.size() < 2) return false;
    QVector<QPointF> uv;
    for (const gp_Pnt& p : bpath) uv.push_back(bplane.uv(p));
    f.pl = bplane;
    f.S["sec"] = Build::panelSectionText(uv);
    f.P["len"] = tp.value(pre + "len", 3000);
    f.P["tside"] = tp.value(pre + "tside", 1) >= 0 ? 1 : -1;
    f.P["dir"] = 1;
    // panels with joints, flanges folded to the back, and the steel frame behind the joints
    for (const char* k : {"pw", "ph", "jw", "fe", "frame", "fsp"}) f.P[k] = tp.value(pre + "s" + k);
    f.S["fsec"] = ts.value(pre + "fsec", "BOX 38x38x1.6");
    return true;
  }
  if ((mode != 1 && mode != 3) || bpath.size() < 2) return false;
  gp_Pnt o;
  gp_Dir eye(0, 0, -1);
  ray(rect().center(), o, eye);
  double W = 0, H = 0;
  const double gap = std::max(0.0, tp.value(pre + "gap", 2)), t = f.p("t");
  if (!Build::panelInFrame(bpath, bplane.n, eye, gap, 0, f.pl, W, H)) {
    if (!quiet) setStatus("กรอบเล็กเกินไป · คลิกมุมในของกรอบ 4 จุด (หรือ 2 มุมตรงข้ามแล้ว Enter)");
    return false;
  }
  // how deep behind the frame's corners: as typed, a distance behind the glass, or on the beam / slab face
  // (by the faces round the opening: the corners are already where the sheet's face goes)
  const int at = mode == 3 ? 0 : int(std::lround(tp.value(pre + "at")));
  double D = mode == 3 ? 0 : tp.value(pre + "in", 0);
  if (mode == 3) {
    // kept on the sheet so its distance from the glass can be changed later
    f.P["gf"] = sfD;
    f.P["gfx"] = sfIn.X(), f.P["gfy"] = sfIn.Y(), f.P["gfz"] = sfIn.Z();
  }
  QString where;
  if (at > 0) {
    const gp_Pnt c = f.pl.o.Translated(gp_Vec(f.pl.x) * (W / 2) + gp_Vec(f.pl.y()) * (H / 2));
    const gp_Dir back = f.pl.n.Reversed();
    if (at == 1) {
      // the back of the glass in the frame (the farthest glass face within reach)
      const double g = Build::modelRay(*model, c.Translated(gp_Vec(f.pl.n) * 400), back, 1400, 1, true);
      if (g < 1400) D = g - 400 + tp.value(pre + "gd", 50), where = QString(" · ห่างหลังกระจก %1 มม.").arg(fmt(tp.value(pre + "gd", 50)));
      else where = " · ไม่พบกระจกในกรอบ (ใช้ระยะถอยแทน)";
    } else {
      const double b = Build::modelRay(*model, c.Translated(gp_Vec(back) * 1), back, 3000, -1, false);
      if (b < 3000) D = 1 + b - t, where = QString(" · ชิดหน้าคาน (ลึกจากกรอบ %1 มม.)").arg(fmt(1 + b));
      else where = " · ไม่พบคาน / พื้นหลังกรอบ (ใช้ระยะถอยแทน)";
    }
  }
  f.pl.o.Translate(gp_Vec(f.pl.n) * -D);
  // the edges fold back to the frame: 90° (a tray) or 45° (the flat smaller, the returns slanting out to the frame)
  int rf = int(std::lround(tp.value(pre + "rf", 3)));
  const double back = D;  // from the sheet's face to the frame
  if (rf == 3) rf = back <= 5 ? 0 : back <= 150 ? 1 : 2;
  QString e = tp.value(pre + "fold4", 0) > 0.5 ? ts.value(pre + "e", acp ? "25" : "20, 10") : QString("0");
  if (rf == 1 && back > 5) e = QString("%1@-90").arg(fmt(back));
  if (rf == 2 && back > 5 && W > 2 * back + 20 && H > 2 * back + 20) {
    e = QString("%1@-45").arg(fmt(back * std::sqrt(2.0)));
    f.pl.o.Translate(gp_Vec(f.pl.x) * back + gp_Vec(f.pl.y()) * back);
    W -= 2 * back, H -= 2 * back;
  } else if (rf == 2 && back > 5) {
    e = QString("%1@-90").arg(fmt(back));
    rf = 1;
  }
  f.P["w"] = W;
  f.P["h"] = H;
  for (int i = 0; i < 4; ++i) f.S[QString("e%1").arg(i)] = e;
  if (mode == 3)
    where = sfHasGlass ? QString(" · หน้าแผ่นห่างหน้ากระจก %1 มม.").arg(fmt(sfD)) : QString(" · ไม่พบกระจก: วางที่ผิวกรอบด้านหน้า");
  if (!quiet) setStatus(QString("แผ่น %1 × %2%3%4").arg(fmt(W), fmt(H), where, rf == 1 ? QString(" · ขอบพับ 90° กลับมาชนกรอบ") : rf == 2 ? QString(" · ขอบพับ 45° กลับมาชนกรอบ") : QString()));
  return true;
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
    case Tool::TieCol: return tp.value("tcol.z0", 0);
    default: return 0;
  }
}

gp_Pnt Viewer::toolPoint(const QPoint& pos, const Plane3& pl, SnapPt* out) {
  const gp_Pnt* base = bpath.isEmpty() ? nullptr : &bpath.last();
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 2) base = &mvBase;
  SnapPt s = snapAt(pos, &pl, base, (cur == Tool::Move || cur == Tool::Copy) && mvStage == 2 ? dragBody : 0);
  if (out) *out = s;
  // profiles go anywhere in 3D (up the blue axis, to the end of a part above); steel beams stay on
  // their level unless held on / following the blue axis, so a stray corner far below never tilts them
  if (path3d()) {
    const bool real = (s.k == SnapPt::End || s.k == SnapPt::Mid || s.k == SnapPt::Int || s.k == SnapPt::Center) && !s.plan;
    const bool upAxis = (s.k == SnapPt::Axis || s.locked) && s.axis == 2;
    if (cur == Tool::AluProfile && (!bpath.isEmpty() || real)) return s.p;
    if (cur == Tool::SteelBeam && !bpath.isEmpty() && upAxis) return s.p;
  }
  // the first point of a new part may take the height of a point snapped on a part (top of a column, a slab edge)
  if (bpath.isEmpty() && followSnapZ() && std::abs(pl.n.Z()) > 0.999 && realSnap(s)) return s.p;
  QPointF uv = pl.uv(s.p);
  return pl.at(uv.x(), uv.y());
}

// path tools whose pieces may leave the drawing level (a post going up, a sloped rafter)
bool Viewer::path3d() const {
  return pathTool() && (cur == Tool::AluProfile || cur == Tool::SteelBeam);
}

static QString num(double v) { return fmt(v); }

QString Viewer::toolHintBuild() const {
  auto T = [&](const char* k, double d) { return num(tp.value(k, d)); };
  auto S = [&](const char* k, const char* d) { return ts.value(k, QString::fromUtf8(d)); };
  switch (cur) {
    case Tool::Move:
      return "คลิกชิ้นงาน แล้วคลิกจุดจับ (จุดสแนป) แล้วคลิกจุดที่จะวาง · พิมพ์ระยะ เช่น 1500 หรือ 1000,500,0 แล้ว Enter · "
             "พิมพ์ r90 = หมุน 90° รอบแกน Z · rx90 / ry90 = รอบแกน X / Y · กด Ctrl = สลับเป็นคัดลอก (กดอีกครั้งกลับเป็นย้าย)";
    case Tool::Copy:
      return "คลิกชิ้นงาน แล้วคลิกจุดจับ แล้วคลิกจุดที่จะวางสำเนา · พิมพ์ 3000*4 = สำเนา 4 ชิ้นห่างกันชิ้นละ 3000 มม.";
    case Tool::Rotate:
      return "คลิกชิ้นงาน แล้วคลิกจุดหมุน แล้วคลิกจุดเริ่มมุม แล้วหมุนเมาส์ไปมุมที่ต้องการ (ได้ทุกองศา ดูดเข้า 15° 30° 45° 90° ให้) · "
             "พิมพ์มุมเช่น 37.5 แล้ว Enter · 45*8 = หมุนคัดลอก 8 ชิ้น · แกนหมุน X Y Z / ตั้งฉากกับหน้า / ตาม 2 จุด เลือกในแผงค่า (หรือลูกศร → ← ↑) · กด Ctrl = เก็บชิ้นเดิมไว้";
    case Tool::Mirror:
      return "คลิกชิ้นงาน แล้วคลิกจุดแรกและจุดที่สองของเส้นสะท้อน (สแนปมุม กึ่งกลาง ลูกศรล็อคแกน) · "
             "เก็บชิ้นเดิมไว้ให้ (กด Ctrl สลับเป็นไม่เก็บ)";
    case Tool::Column:
      return QString("คลิกในกรอบเสาบนแปลน ได้เสาตามรูปเลย หรือคลิกจุดใดก็ได้ได้เสา %1 · สูง %2 มม. · พิมพ์ 400,400 เปลี่ยนขนาด")
          .arg(S("col.sec", "RECT 300x300"), T("col.h", 3000));
    case Tool::TieCol:
      return QString("เสาเอ็นในผนังก่อ: คลิกที่ปลายผนัง มุมผนัง หรือในกรอบเล็กบนแปลน ได้เสาเอ็น %1 สูง %2 มม. · พิมพ์ 150,150 เปลี่ยนขนาด")
          .arg(S("tcol.sec", "RECT 100x100"), T("tcol.h", 3000));
    case Tool::SteelCol:
      return QString("คลิกจุดที่ตั้งเสา (จุดตัดกริดบนแปลนสแนปให้) · %1 สูง %2 มม. · เลือกหน้าตัดอื่นในแผงค่า").arg(S("scol.sec", "H 150x150x7x10"), T("scol.h", 3000));
    case Tool::Beam:
      return QString("คลิกต้นคาน แล้วคลิกปลายคาน คลิกต่อได้เรื่อยๆ (ช่วงละ 1 ท่อน) · Enter จบ · หลังคานอยู่ที่ระดับ +%1 · %2")
          .arg(T("beam.z", 3000), S("beam.sec", "RECT 200x400"));
    case Tool::SteelBeam:
      if (tp.value("sbeam.kind") > 0.5)
        return QString("โครงถัก: %1 · คอร์ด %2 ค้ำ %3 ลึก %4 ช่องละ %5 มม. · เส้นที่วาด/คลิก = %6")
            .arg(tp.value("sbeam.cad") > 0.5 ? QString("คลิกบนเส้น CAD") : QString("คลิกต้นแล้วคลิกปลาย (เอียงได้ กด ↑ ลากขึ้น)"),
                 S("truss.chord", "PIPE 60.5x3.2"), S("truss.web", "PIPE 34x2.3"))
            .arg(T("truss.d", 800), T("truss.p", 1000))
            .arg(tp.value("truss.down") > 0.5 ? QString("คอร์ดบน") : QString("คอร์ดล่าง"));
      if (tp.value("sbeam.cad") > 0.5)
        return QString("คลิกบนเส้น CAD (แปลน รูปตัด รูปด้าน) ได้เหล็ก %1 วิ่งตามเส้น%2 · เส้นบนแปลนวางที่ระดับ %3 จาก ±0.00")
            .arg(S("sbeam.sec", "H 200x100x5.5x8"), tp.value("sbeam.chain", 1) > 0.5 ? QString(" และเส้นที่ต่อกัน") : QString())
            .arg(Build::levelText(tp.value("sbeam.z", 3000)));
      return QString("คลิกต้นคาน แล้วคลิกปลายคาน (ช่วงละ 1 ท่อน) · กด ↑ ลากขึ้น/เอียงได้ · Enter จบ · หลังคานที่ระดับ +%1 · %2 · ใช้ 'ตัดชนเชื่อม' ตัดหัวคานชนเสา")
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
                 : QString("คลิกตามแนวบนแปลนหรือบนหน้าชิ้นงาน วางหน้าตัด %1 ต่อกันเป็นแนว · กด ↑ ลากขึ้นแนวตั้ง (หรือพิมพ์ 0,0,2400) · กลับมาคลิกจุดแรก = กรอบปิดตัด 45° · Enter จบ")
                       .arg(S("alu.sec", "ALU 44.5x101.6x1.6"));
    case Tool::Curtain:
      return QString("คลิกตามแนวหน้ากระจกบนแปลน แล้ว Enter · ระบบ%1 · ระยะเสา %2 สูง %3 มม. · ด้านในอาคารอยู่ทาง%4ของแนวที่คลิก")
          .arg(tp.value("cw.sys") > 0.5 ? "ยูนิไทซ์ (มีขอเกี่ยว)" : "สติ๊ก (มีเหล็กฉากยึด)", T("cw.sp", 1500), T("cw.h", 3500),
               tp.value("cw.side", 1) >= 0 ? "ซ้าย" : "ขวา");
    case Tool::Glass:
      return QString("คลิกตามแนวกระจก แล้ว Enter · กระจกหนา %1 สูง %2 มม.").arg(T("glass.t", 10), T("glass.h", 2400));
    case Tool::Panel:
    case Tool::Sheet: {
      const bool acp = cur == Tool::Panel;
      const char* nm = acp ? "แผ่นคอมโพสิต" : "แผ่นชีท";
      if (panelMode() == 1)
        return QString("คลิกมุมด้านในของกรอบ 4 จุด ได้%1เต็มกรอบเลย เว้นรอบตัว %2 มม. · หรือคลิก 2 มุมตรงข้ามแล้ว Enter")
            .arg(nm, T(acp ? "acp.gap" : "sheet.gap", 2));
      if (panelMode() == 2)
        return QString("วาดหน้าตัด%1ตามเส้นแคด: คลิกทีละจุด (สแนปเส้น DXF/ชิ้นงาน) · กลับมาคลิกจุดแรก = ปิดรูป · Enter จบ · ได้ 3D ยาว %2 มม. แก้หน้าตัดทีหลังได้ในแผงค่า")
            .arg(nm, T(acp ? "acp.len" : "sheet.len", 3000));
      if (acp)
        return QString("คลิกบนผนัง/หน้าชิ้นงาน หรือบนพื้น ได้แผ่นคอมโพสิต %1×%2 พับปีก %3 · ปรับปีกแต่ละด้านและดูแผ่นคลี่ในแผงค่า")
            .arg(T("acp.w", 600), T("acp.h", 1200), S("acp.e", "25"));
      return QString("คลิกบนหน้าชิ้นงาน หรือบนพื้น ได้แผ่นชีทอลูมิเนียม %1×%2×%3 พับ %4 · ดูแผ่นคลี่ในแผงค่า")
          .arg(T("sheet.w", 300), T("sheet.h", 1000), T("sheet.t", 1.5), S("sheet.e", "20, 10"));
    }
    default: return kitHint();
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

void Viewer::panelPreview(const gp_Pnt* curP) {
  // no lines between the corners: a small mark on each corner, and the sheet itself once two corners make a frame
  const QVector<gp_Pnt> keep = bpath;
  if (curP && (bpath.isEmpty() || bpath.last().Distance(*curP) > 1e-6)) bpath.push_back(*curP);
  TopoDS_Compound cp;
  BRep_Builder bb;
  bb.MakeCompound(cp);
  bool any = false;
  const double r = std::max(2.0, view->Convert(int(std::lround(5 * devicePixelRatioF()))));  // about 5 pixels
  for (const gp_Pnt& p : bpath) {
    bb.Add(cp, BRepPrimAPI_MakeSphere(p, r).Shape());
    any = true;
  }
  Feature f;
  if (bpath.size() >= 2 && panelFinish(f, true)) {
    const Build::Parts pr = Build::make(f, *model);
    if (!pr.a.IsNull()) bb.Add(cp, pr.a), any = true;
  }
  bpath = keep;
  if (any) showPreview(cp, true, rgb(BLUE2));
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
  if (kitTool()) return kitPress(h, pos);
  if (cur == Tool::Rotate || cur == Tool::Mirror) {
    if (rtStage == 0) {
      if (!h.body) return false;
      dragBody = pieceFirst(h.body, pos);
      emit bodyPicked(dragBody);
      rtStage = 1;
      setStatus(cur != Tool::Rotate ? "คลิกจุดแรกของเส้นสะท้อน"
                : rtAxis == 3      ? "คลิกบนหน้าของชิ้นงาน ตรงจุดหมุน: หมุนรอบแกนที่ตั้งฉากกับหน้านั้น"
                : rtAxis == 4      ? "คลิกจุดแรกของแกนหมุน (มุม ปลายเส้น กึ่งกลาง สแนปให้)"
                                   : "คลิกจุดหมุน (มุม กึ่งกลาง ศูนย์กลาง สแนปให้) · หมุนรอบ" + rotAxisName());
      return true;
    }
    return rotMirPress(pos);
  }
  switch (cur) {
    case Tool::Move:
    case Tool::Copy: {
      if (mvStage == 0) {
        if (!h.body) return false;
        dragBody = cur == Tool::Move ? pieceFirst(h.body, pos) : h.body;
        emit bodyPicked(dragBody);
        mvStage = 1;
        const int pieces = model && model->shape.contains(dragBody) ? Model::solidCount(model->shape[dragBody]) : 1;
        setStatus(pieces > 1 && cur == Tool::Move
                      ? QString("คลิกจุดจับบนชิ้นงาน · ชิ้นนี้มี %1 ท่อนที่สร้างมาด้วยกัน จะไปด้วยกันทั้งแผง · ย้ายท่อนเดียว: ติ๊ก "
                                "'เฉพาะท่อนที่คลิก' ที่แผงขวา แล้วคลิกใหม่ (Esc)").arg(pieces)
                      : QString("คลิกจุดจับบนชิ้นงาน (มุม กึ่งกลาง ศูนย์กลาง สแนปให้)"));
        return true;
      }
      if (mvStage == 1) {
        SnapPt s = snapAt(pos, nullptr, nullptr);
        if (s.k == SnapPt::None) return true;
        mvBase = mvLast = s.p;
        mvStage = 2;
        moveStatus(gp_Vec(), copyOn(QApplication::keyboardModifiers()));
        return true;
      }
      Plane3 pl;
      pl.o = mvBase;
      SnapPt s = snapAt(pos, &pl, &mvBase, dragBody);
      gp_Trsf t;
      t.SetTranslation(gp_Vec(mvBase, s.p));
      const bool cp = copyOn(QApplication::keyboardModifiers());
      commitMove(dragBody, t, cp);
      if (cp) {
        keepCopying(pos);
      } else {
        mvStage = 1;
        clearSnap();
      }
      return true;
    }
    case Tool::Column:
    case Tool::TieCol:
    case Tool::SteelCol: {
      const bool steel = cur == Tool::SteelCol, tie = cur == Tool::TieCol;
      double z0 = drawBase() + toolZ(tp, cur), H = tp.value(steel ? "scol.h" : tie ? "tcol.h" : "col.h", 3000);
      SkShape loop;
      gp_Pnt c;
      double area = 0;
      // a tie column takes a small box on the plan (up to 0.1 m²), a column one up to 2.5 m²
      bool fromLoop = tp.value(tie ? "tcol.auto" : "col.auto", 1) > 0.5 && planLoop(pos, loop, tie ? 1e5 : 2.5e6, &area, &c);
      Feature f;
      if (fromLoop && !steel) {
        f = memberF("LOOP", {}, tie ? "tiecol" : "column", "rc");
        f.shapes = {loop};
      } else {
        f = memberF(steel ? ts.value("scol.sec", "H 150x150x7x10") : tie ? ts.value("tcol.sec", "RECT 100x100") : ts.value("col.sec", "RECT 300x300"), {},
                    tie ? "tiecol" : "column", steel ? "steel" : "rc");
        if (!fromLoop) {
          c = toolPoint(pos, levelPlane(toolZ(tp, cur)));
          z0 = c.Z();  // the level, or the height of the point snapped on a part (on top of a slab, a beam)
        }
        if (steel) {
          f.P["roll"] = tp.value("scol.roll", 0);
          f.P["anchor"] = tp.value("scol.av", 0);  // the point of the section on the clicked point (a corner, a face, ...)
          f.P["ah"] = tp.value("scol.ah", 0);
        }
      }
      f.p3 = {gp_Pnt(c.X(), c.Y(), z0), gp_Pnt(c.X(), c.Y(), z0 + H)};
      emit commit(f);
      setStatus(QString(fromLoop ? "ได้%1ตามกรอบบนแปลนแล้ว · คลิกกรอบต่อไปได้เลย" : "วาง%1แล้ว · คลิกจุดต่อไปได้เลย").arg(tie ? "เสาเอ็น" : "เสา"));
      return true;
    }
    case Tool::AluProfile:
      if (tp.value("alu.dir") > 0.5) {
        gp_Pnt c = toolPoint(pos, levelPlane(toolZ(tp, cur)));
        const double z0 = c.Z();
        Feature f = memberF(ts.value("alu.sec", "ALU 44.5x101.6x1.6"), {gp_Pnt(c.X(), c.Y(), z0), gp_Pnt(c.X(), c.Y(), z0 + tp.value("alu.h", 2400))}, "alu", "alu");
        f.P["roll"] = tp.value("alu.roll", 0);
        f.P["anchor"] = tp.value("alu.anchor", 0);  // the point of the section on the clicked point
        f.P["ah"] = tp.value("alu.ah", 0);
        emit commit(f);
        return true;
      }
      [[fallthrough]];
    case Tool::Beam:
    case Tool::SteelBeam:
    case Tool::Curtain:
    case Tool::Glass:
    case Tool::Slab: {
      // steel along the CAD: a click on a drawn line gives a member that follows it (the lines joined on to it too)
      if (cur == Tool::SteelBeam && bpath.isEmpty() && tp.value("sbeam.cad") > 0.5) {
        QVector<gp_Pnt> pts;
        bool standing = false;
        if (!planChain(pos, toolZ(tp, cur), tp.value("sbeam.chain", 1) > 0.5, pts, &standing) || pts.size() < 2) {
          setStatus("ไม่พบเส้น CAD ใต้เมาส์ · คลิกบนเส้นในแปลน/รูปตัด/รูปด้าน (หรือเปลี่ยน 'วาดโดย' เป็นคลิกจุด)");
          return true;
        }
        if (tp.value("sbeam.kind") > 0.5) {
          // a truss on each straight run of the line
          QVector<Feature> fs;
          for (int i = 1; i < pts.size(); ++i) fs += trussFeatures(pts[i - 1], pts[i]);
          if (!fs.isEmpty()) emit commitMany(fs, QString("โครงถักตามเส้น CAD (%1 ท่อน)").arg(fs.size()));
          setStatus(QString("ได้โครงถัก %1 ท่อน · ตัด/ต่อ/ลบทีละท่อนได้ (คลิกขวา) · คลิกเส้นต่อไปได้เลย").arg(fs.size()));
          return true;
        }
        Feature f = memberF(ts.value("sbeam.sec", "H 200x100x5.5x8"), pts, "beam", "steel");
        // the point of the section picked to sit on the line (a drawn frame on a section / elevation: its middle)
        const bool mid = standing && tp.value("sbeam.cadmid", 1) > 0.5;
        f.P["anchor"] = mid ? 0 : tp.value("sbeam.av", 1);
        f.P["ah"] = mid ? 0 : tp.value("sbeam.ah", 0);
        if (pts.size() >= 3 && pts.first().Distance(pts.last()) < 0.6) {
          pts.removeLast();
          f.p3 = pts;
          f.P["closed"] = 1;
        }
        emit commit(f);
        double L = 0;
        for (int i = 1; i < f.p3.size(); ++i) L += f.p3[i - 1].Distance(f.p3[i]);
        setStatus(QString("ได้เหล็กตามเส้น CAD %1 ช่วง ยาวรวม %2 มม. · ตัด/ต่อ: คลิกขวาที่ท่อน · คลิกเส้นต่อไปได้เลย")
                      .arg(f.p3.size() - 1 + (f.p("closed") > 0.5)).arg(L, 0, 'f', 0));
        return true;
      }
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
      // the first point on a part at another height: the whole piece is drawn at that height
      if (bpath.isEmpty() && std::abs(bplane.n.Z()) > 0.999 && std::abs(p.Z() - bplane.o.Z()) > 1e-6) {
        bplane.o = gp_Pnt(0, 0, p.Z());
        setStatus(QString("วาดที่ระดับ %1 (จาก ±0.00) ตามจุดที่สแนป").arg(Build::levelText(p.Z())));
      }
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
      if (panelMode() == 3) return sheetFace(h, pos);
      if (const int mode = panelMode()) {
        if (bpath.isEmpty()) {
          // the drawing plane: a CAD drawing the first point snaps to, the face clicked, or the floor
          SnapPt s0 = snapAt(pos, nullptr, nullptr);
          bplane = levelPlane(0);
          Plane3 fp;
          bool set = false;
          if (s0.plan)
            for (const PlanRef& r : model->plans) {
              const Plane3 pp = model->planPlane(r);
              if (std::abs(gp_Vec(pp.o, s0.p).Dot(gp_Vec(pp.n))) < 1) {
                bplane = pp;
                set = true;
                break;
              }
            }
          if (!set && h.k == Hit::Face && Model::facePlane(h.face, fp)) {
            bplane = fp;
            set = true;
          }
          if (!set && mode == 1 && s0.k != SnapPt::None) {
            // corners on lines in the air: a plane through the point square to the view
            gp_Pnt o;
            gp_Dir eye;
            if (ray(pos, o, eye)) {
              const double ax = std::abs(eye.X()), ay = std::abs(eye.Y()), az = std::abs(eye.Z());
              bplane.o = s0.p;
              bplane.n = az >= ax && az >= ay ? gp_Dir(0, 0, 1) : ax >= ay ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0);
              bplane.x = az >= ax && az >= ay ? gp_Dir(1, 0, 0) : ax >= ay ? gp_Dir(0, 1, 0) : gp_Dir(1, 0, 0);
            }
          }
        }
        SnapPt s;
        gp_Pnt p = toolPoint(pos, bplane, &s);
        if (mode == 1) {
          // the frame's corners as they are: no axis lock from the corner before (corners of a frame seen at an angle)
          s = snapAt(pos, &bplane, nullptr);
          if (s.k != SnapPt::None && s.k != SnapPt::Grid && s.k != SnapPt::Free) p = s.p;
        }
        if (mode == 2 && bpath.size() >= 3) {
          Standard_Integer sx, sy;
          view->Convert(bpath[0].X(), bpath[0].Y(), bpath[0].Z(), sx, sy);
          if (QLineF(QPointF(sx, sy), QPointF(dev(pos))).length() < 12 * devicePixelRatioF()) {
            finishBuild(true);
            return true;
          }
        }
        buildClick(p);
        if (mode == 1 && bpath.size() >= 4) finishBuild(false);
        else if (mode == 1) setStatus(QString("มุมที่ %1 แล้ว · คลิกมุมถัดไป (ครบ 4 มุมได้แผ่นเลย) · 2 มุมตรงข้ามแล้ว Enter ก็ได้").arg(bpath.size()));
        return true;
      }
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
      // the fold angle applies to every fold that does not give its own (25 -> 25@45)
      const double fa = tp.value(pre + "fa", 90);
      if (std::abs(fa - 90) > 1e-9) {
        QStringList parts;
        for (QString part : e.split(QRegularExpression("[,;/]+"), Qt::SkipEmptyParts)) {
          part = part.trimmed();
          parts << (part.contains('@') || part == "0" ? part : part + "@" + fmt(fa));
        }
        e = parts.join(", ");
      }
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
  if (cur == Tool::SteelBeam && tp.value("sbeam.kind") > 0.5 && !bpath.isEmpty()) {
    if (bpath.last().Distance(p) < 1) return;
    const QVector<Feature> fs = trussFeatures(bpath.last(), p);
    bpath = {p};
    if (fs.isEmpty()) {
      setStatus("ช่วงสั้นเกินไปสำหรับโครงถัก");
      return;
    }
    emit commitMany(fs, QString("โครงถัก (%1 ท่อน)").arg(fs.size()));
    setStatus(QString("ได้โครงถัก %1 ท่อน ยาว %2 มม. · คลิกต่อเป็นช่วงถัดไป หรือ Enter / Esc จบ").arg(fs.size()).arg(fs[0].p3[0].Distance(fs[0].p3[1]), 0, 'f', 0));
    return;
  }
  if ((cur == Tool::Beam || cur == Tool::SteelBeam) && !bpath.isEmpty()) {
    if (bpath.last().Distance(p) < 1e-6) return;
    bool steel = cur == Tool::SteelBeam;
    Feature f = memberF(steel ? ts.value("sbeam.sec", "H 200x100x5.5x8") : ts.value("beam.sec", "RECT 200x400"), {bpath.last(), p}, "beam", steel ? "steel" : "rc");
    f.P["anchor"] = steel ? tp.value("sbeam.av", 1) : 1;  // the point of the section picked to be on the line
    if (steel) f.P["ah"] = tp.value("sbeam.ah", 0);
    bpath = {p};
    emit commit(f);
    setStatus("ได้คานแล้ว · คลิกต่อเป็นคานช่วงถัดไป หรือ Enter / Esc จบ");
    return;
  }
  if (!bpath.isEmpty() && bpath.last().Distance(p) < 1e-6) return;
  bpath.push_back(p);
  if (panelMode() == 1) panelPreview(nullptr);
  else showPath3(bpath, nullptr, false);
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
        f.P["ah"] = tp.value("alu.ah", 0);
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
        f.P["br"] = tp.value("cw.br", 0);  // angles are put on with the angle tool
        f.S["tr"] = ts.value("cw.tr", "1200");
        if (ts.contains(unit ? "cw.mu" : "cw.ms")) f.S["m"] = ts.value(unit ? "cw.mu" : "cw.ms");
        if (ts.contains("cw.t")) f.S["t"] = ts.value("cw.t");
        for (const char* k : {"mrot", "mflip", "trot", "tflip", "nb", "last", "first", "corner", "sty", "lay"})
          if (tp.value(QString("cw.") + k) != 0) f.P[k] = tp.value(QString("cw.") + k);
        if (!unit) f.P["en"] = tp.value("cw.en", 1);  // the bottom / top transoms notched at their ends (as set)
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
    case Tool::Panel:
    case Tool::Sheet:
      ok = panelFinish(f);
      if (ok && closed && f.S.contains("sec")) f.P["closed"] = 1;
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
  if (kitTool()) {
    kitMove(pos);
    return;
  }
  if (mods & Qt::ShiftModifier) {
    if (shiftAxis < 0 && lastAxis >= 0) shiftAxis = lastAxis;
  } else {
    shiftAxis = -1;
  }
  if (cur == Tool::Rotate || cur == Tool::Mirror) {
    if (rtStage == 0) hitTest(pos);
    else rotMirMove(pos, mods);
    return;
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
    bool copy = copyOn(mods);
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
    case Tool::Panel:
    case Tool::Sheet:
      if ((panelMode() == 1 || panelMode() == 2) && !bpath.isEmpty()) break;
      [[fallthrough]];
    case Tool::Plate: {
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
  if (pathTool() && !bpath.isEmpty() && panelMode() == 1) {
    panelPreview(&p);
    setStatus(QString("มุมที่ %1 แล้ว · คลิกมุมถัดไป (ครบ 4 มุมได้แผ่นเลย) · 2 มุมตรงข้ามแล้ว Enter ก็ได้ · Esc ยกเลิก").arg(bpath.size()));
  } else if (pathTool() && !bpath.isEmpty()) {
    bool closed = cur == Tool::Slab || cur == Tool::Drop;
    showPath3(bpath, &p, closed && bpath.size() >= 2);
    setStatus(QString("ยาว %1 มม. · พิมพ์ความยาวแล้ว Enter · Enter จบ · ลูกศรล็อคแกน · Esc ยกเลิก").arg(fmt(bpath.last().Distance(p))));
  }
}

// values typed in the bar while a moving / building tool is on
bool Viewer::typedBuild(const QVector<double>& n, const QString& text) {
  if (cur == Tool::Rotate || cur == Tool::Mirror) return rotMirTyped(n, text);
  const QString low = text.trimmed().toLower();
  if (cur == Tool::Section) {
    if (secStage == 1) {  // depth from the picked face
      const gp_Dir fn = secFace.Axis().Direction();
      secPln = gp_Pln(secFace.Location().Translated(gp_Vec(fn) * -n[0]), fn);
      secStage = 0;
      clearPreview();
      clearSnap();
      setCustomSection(gp_Pln(secPln.Location(), fn.Reversed()), false);  // keep the inside of the part
      setStatus(QString("ตัดลึกจากหน้า %1 มม. แล้ว").arg(fmt(n[0])));
      return true;
    }
    if (secStage == 0) {  // a height: a plan cut, keeping what is below
      setCustomSection(gp_Pln(gp_Pnt(0, 0, n[0]), gp_Dir(0, 0, -1)), false);
      setStatus(QString("ตัดนอนที่ระดับ +%1 แล้ว (ดูแบบแปลน) · กด 'มุมบน' เพื่อมองลงมา").arg(fmt(n[0])));
      return true;
    }
    setStatus("คลิกจุดที่สองของแนวตัด");
    return true;
  }
  if (cur == Tool::Stretch) {
    if (strEnd < 0) {
      setStatus("คลิกใกล้ปลายชิ้นที่จะยืด/หดก่อน แล้วพิมพ์ความยาวใหม่");
      return true;
    }
    // a plain number is the new length; +200 / -150 is how much longer / shorter (a face: always how far)
    const double len = strEnd == 2 || low.startsWith('+') || low.startsWith('-') ? strLen0 + n[0] : n[0];
    const int b = strBody, e = strEnd;
    strBody = 0;
    strEnd = -1;
    clearPreview();
    clearPicks();
    if (e == 2) emit stretchFace(b, strP, strD, len - strLen0);
    else emit stretchMember(b, e, len);
    return true;
  }
  // move / copy: distance, vector, array, rotation
  if ((cur == Tool::Move || cur == Tool::Copy) && mvStage == 2 && dragBody) {
    if (low.startsWith('r') || low.startsWith("หมุน")) {
      // r90 / rz90 about the blue axis, rx90 about the red, ry90 about the green (through the grip point)
      const QString rest = low.startsWith('r') ? low.mid(1) : low.mid(4);
      const gp_Dir ax = rest.startsWith('x') ? gp::DX() : rest.startsWith('y') ? gp::DY() : gp::DZ();
      gp_Trsf t;
      t.SetRotation(gp_Ax1(mvBase, ax), n[0] * M_PI / 180);
      const bool cp = copyOn(QApplication::keyboardModifiers());
      commitMove(dragBody, t, cp);
      if (cp) {
        keepCopying(mapFromGlobal(QCursor::pos()));
      } else {
        mvStage = 1;
        clearSnap();
      }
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
    if (copyOn(QApplication::keyboardModifiers()) && count > 1) {
      endMovePreview();
      QVector<Feature> fs;
      for (int k = 1; k <= count; ++k) {
        gp_Trsf tk;
        tk.SetTranslation(v * k);
        fs += placeFeats(dragBody, tk, true, k);
      }
      emit commitMany(fs, QString("คัดลอก %1 ชุด").arg(count));
    } else {
      gp_Trsf t;
      t.SetTranslation(v * count);
      commitMove(dragBody, t, copyOn(QApplication::keyboardModifiers()));
    }
    if (copyOn(QApplication::keyboardModifiers())) {
      keepCopying(mapFromGlobal(QCursor::pos()));
    } else {
      mvStage = 1;
      clearSnap();
    }
    return true;
  }
  // path tools: length along the mouse direction (or the locked axis), or x,y offsets
  if (pathTool() && !bpath.isEmpty()) {
    gp_Pnt last = bpath.last();
    gp_Pnt p;
    if (n.size() >= 2) {
      QPointF q = bplane.uv(last) + QPointF(n[0], n[1]);
      p = bplane.at(q.x(), q.y());
      // x,y,z: the third number goes up (off the plane) for profiles and steel members
      if (n.size() >= 3 && path3d()) p.Translate(gp_Vec(bplane.n) * n[2]);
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
    case Tool::TieCol: rectName("tcol.sec"); break;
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
  tp = {{"col.h", 3000}, {"col.z0", 0}, {"col.auto", 1}, {"tcol.h", 3000}, {"tcol.z0", 0}, {"tcol.auto", 1}, {"scol.h", 3000}, {"scol.z0", 0}, {"scol.roll", 0},
        {"beam.z", 3000}, {"sbeam.z", 3000}, {"sbeam.cad", 0}, {"sbeam.chain", 1}, {"sbeam.cadmid", 1}, {"sbeam.av", 1}, {"sbeam.ah", 0},
        {"scol.av", 0}, {"scol.ah", 0}, {"alu.ah", 0}, {"sbeam.kind", 0}, {"truss.d", 800}, {"truss.p", 1000},
        {"truss.web", 0}, {"truss.end", 1}, {"truss.down", 0}, {"plate.w", 300}, {"plate.h", 300}, {"plate.t", 12}, {"plate.e", 50},
        {"plate.bd", 16}, {"plate.bl", 300}, {"plate.nx", 2}, {"plate.ny", 2}, {"plate.rot", 0}, {"plate.bolts", 1},
        {"plate.center", 1}, {"slab.z", 3000}, {"slab.t", 150}, {"slab.bw", 0}, {"slab.bd", 0}, {"slab.auto", 1},
        {"drop.d", 50}, {"drop.auto", 1}, {"wall.just", 0}, {"stretch.round", 1}, {"alu.z", 0}, {"alu.dir", 0}, {"alu.h", 2400}, {"alu.anchor", 0}, {"alu.roll", 0},
        {"cw.z", 0}, {"cw.h", 3500}, {"cw.sp", 1500}, {"cw.sys", 0}, {"cw.fh", 3500}, {"cw.gt", 10}, {"cw.side", 1},
        {"cw.gs", 200}, {"cw.br", 0}, {"cw.en", 1}, {"ang.size", 10}, {"ang.h", 200}, {"ang.mode", 0}, {"ang.pair", 0}, {"ang.rot", 0}, {"ang.ov", 80}, {"ang.drill", 1}, {"ang.mdd", 14}, {"cw.corner", 2}, {"glass.z", 0}, {"glass.h", 2400}, {"glass.t", 10}, {"acp.w", 600}, {"acp.h", 1200},
        {"acp.t", 4}, {"sheet.w", 300}, {"sheet.h", 1000}, {"sheet.t", 1.5}, {"acp.mode", 3}, {"sheet.mode", 3}, {"acp.gf", 0}, {"sheet.gf", 0}, {"acp.gap", 2}, {"sheet.gap", 2},
        {"acp.spw", 1200}, {"acp.sph", 2400}, {"acp.sjw", 10}, {"acp.sfe", 25}, {"acp.sframe", 1}, {"acp.sfsp", 0},
        {"sheet.spw", 0}, {"sheet.sph", 0}, {"sheet.sjw", 10}, {"sheet.sfe", 0}, {"sheet.sframe", 0}, {"sheet.sfsp", 0},
        {"arm.a", 75}, {"arm.b", 75}, {"arm.t", 6}, {"arm.h", 100}, {"arm.na", 2}, {"arm.da", 12}, {"arm.nb", 1}, {"arm.db", 12}, {"arm.gap", 10}, {"arm.two", 0},
        {"ca.gap", 10},
        {"acp.in", 0}, {"sheet.in", 0}, {"acp.fold4", 0}, {"sheet.fold4", 0}, {"acp.len", 3000}, {"sheet.len", 3000}, {"acp.tside", 1}, {"sheet.tside", 1},
        {"cut.depth", 0}, {"cut.stack", 0}, {"cut.gap", 200}, {"cut.kind", 0}, {"cut.ang", 0}, {"cut.bevel", 0}, {"acp.fa", 90}, {"sheet.fa", 90},
        // kits
        {"st.kind", 2}, {"st.w", 1100}, {"st.H", 3000}, {"st.rh", 175}, {"st.g", 250}, {"st.t", 150}, {"st.turn", 1}, {"st.gap", 200},
        {"st.par", 2}, {"st.hp", 900}, {"st.pt", 100}, {"st.style", 0}, {"st.z0", 0},
        {"sp.R", 900}, {"sp.rp", 60}, {"sp.sweep", 330}, {"sp.land", 90}, {"sp.H", 3000}, {"sp.rh", 190}, {"sp.turn", 1},
        {"sp.par", 1}, {"sp.hp", 900}, {"sp.style", 1}, {"sp.z0", 0}, {"sp.rot", 0},
        {"dw.kind", 3}, {"dw.w", 1800}, {"dw.h", 1200}, {"dw.sill", 900}, {"dw.fw", 50}, {"dw.fd", 100}, {"dw.gl", 6}, {"dw.pos", 0},
        {"clad.t", 4}, {"clad.gap", 20}, {"clad.jw", 10}, {"clad.pw", 1220}, {"clad.ph", 2440}, {"clad.top", 1}, {"clad.bot", 0},
        {"notch.l", 50}, {"notch.d", 20}, {"notch.w", 0}, {"notch.both", 0},
        {"drill.d", 8}, {"drill.e", 50}, {"drill.s", 300}, {"drill.mode", 0}, {"drill.depth", 0}, {"drill.mid", 1},
        // aluminium: corners, dividing frames, wind check, production lists
        {"cor.kind", 0}, {"cor.cleat", 1}, {"div.mode", 0}, {"div.cell", 0}, {"div.fam", 1}, {"div.equal", 0}, {"div.snap", 10}, {"div.bay", 1}, {"div.ang", 0}, {"div.zm", 0}, {"div.z", 3000}, {"div.rep", 0},
        {"wind.q", 150}, {"wind.lim", 0}, {"wind.fy", 110}, {"wind.trib", 1200},
        // roofs
        {"roof.z", 3000}, {"roof.kind", 0}, {"roof.sl", 15}, {"roof.ts", 3000}, {"roof.pw", 1200}, {"roof.ps", 1000}, {"roof.oh", 600},
        {"rf.kind", 0}, {"rf.clr", 2}, {"rf.ft", 10}, {"roof.og", 300}, {"roof.hd", 200}, {"roof.dir", 0}, {"roof.rot", 0}, {"roof.gut", 1}, {"roof.gw", 150}, {"roof.gd", 150}, {"roof.bs", 1000}};
  ts = {{"rf.spec", "BOX 40x80x3.2"}, {"col.sec", "RECT 300x300"}, {"tcol.sec", "RECT 100x100"}, {"scol.sec", "H 150x150x7x10"}, {"beam.sec", "RECT 200x400"},
        {"sbeam.sec", "H 200x100x5.5x8"}, {"truss.chord", "PIPE 60.5x3.2"}, {"truss.web", "PIPE 34x2.3"}, {"alu.sec", "ALU 44.5x101.6x1.6"}, {"cw.tr", "1200"},
        {"cw.ms", "MUL 65x150x2.5"}, {"acp.fsec", "BOX 38x38x1.6"}, {"sheet.fsec", "BOX 38x38x1.6"}, {"arm.sec", "BOX 50x50x2.3"}, {"cw.mu", "MUL 75x200x3"}, {"cw.t", "TR 65x100x2.2"}, {"acp.e", "25"}, {"sheet.e", "20, 10"},
        {"roof.tc", "C 100x50x20x2.3"}, {"roof.tw", "C 75x45x15x2.3"}, {"roof.pu", "C 100x50x20x2.3"}};
}

// ---------------------------------------------------------------- rotate and mirror

void Viewer::showTag(const gp_Pnt& p, const QString& text, QRgb col) {
  if (ctx.IsNull()) return;
  if (!tagLabel.IsNull()) {
    ctx->Remove(tagLabel, Standard_False);
    tagLabel.Nullify();
  }
  Handle(AIS_TextLabel) lb = new AIS_TextLabel();
  lb->SetText(TCollection_ExtendedString(("    " + text).toUtf8().constData(), Standard_True));
  lb->SetPosition(p);
  lb->SetColor(rgb(col));
  lb->SetHeight(15);
  if (!uiFontName().empty()) lb->SetFont(uiFontName().c_str());
  lb->SetHJustification(Graphic3d_HTA_LEFT);
  lb->SetVJustification(Graphic3d_VTA_BOTTOM);
  lb->SetDisplayType(Aspect_TODT_SUBTITLE);
  lb->SetColorSubTitle(rgb(0xffffff));
  lb->SetZLayer(liveTopLayer);
  ctx->Display(lb, 0, -1, Standard_False);
  tagLabel = lb;
}

// the mirror plane holds the drawn line and the up direction (or the view direction in a straight
// top / front / side view), so a line drawn on a plan mirrors left-right as on paper
bool Viewer::mirrorNormal(const gp_Vec& d, gp_Dir& out) const {
  if (d.Magnitude() < 1e-6 || view.IsNull()) return false;
  gp_Dir vd = view->Camera()->Direction();
  gp_Vec other = (std::abs(vd.Z()) > 0.9 || std::abs(vd.Z()) < 0.1) ? gp_Vec(vd) : gp_Vec(0, 0, 1);
  gp_Vec n = d.Crossed(other);
  if (n.Magnitude() < 1e-6 * d.Magnitude()) n = d.Crossed(gp_Vec(0, 0, 1));
  if (n.Magnitude() < 1e-6 * d.Magnitude()) n = d.Crossed(gp_Vec(1, 0, 0));
  if (n.Magnitude() < 1e-9) return false;
  out = gp_Dir(n);
  return true;
}

void Viewer::rotMirMove(const QPoint& pos, Qt::KeyboardModifiers mods) {
  rtOk = false;
  if (!dragBody || !bodyAis.contains(dragBody)) return;
  const bool copy = copyOn(mods);
  const QString axName = rotAxisName();
  if (rtStage == 1) {
    if (cur == Tool::Rotate && rtAxis == 3) {
      clearSnap();
      hitTest(pos);
      return;
    }
    Plane3 pl = cur == Tool::Rotate ? pivotPlane() : levelPlane(0);
    showSnap(snapAt(pos, &pl, nullptr), nullptr);
    if (cur == Tool::Rotate) setStatus("คลิกจุดหมุน (ปลายเส้น มุม กึ่งกลาง ของชิ้นงานหรือเส้นแคด สแนปให้) · หมุนรอบ" + rotAxisName());
    return;
  }
  if (cur == Tool::Rotate && rtStage == 4) {
    // the second point of the axis
    Plane3 pl = levelPlane(0);
    pl.o = rtC;
    SnapPt s = snapAt(pos, &pl, &rtC);
    if (s.k == SnapPt::None) {
      clearSnap();
      return;
    }
    if (s.p.Distance(rtC) > 1e-6) showPreview(BRepBuilderAPI_MakeEdge(rtC, s.p).Edge(), false, rgb(0x7b2ff7));
    showSnap(s, &rtC);
    setStatus("คลิกจุดที่สองของแกนหมุน (ชิ้นงานจะหมุนรอบเส้นนี้) · หรือใช้ขอบ / เส้นของชิ้นงาน");
    return;
  }
  if (cur == Tool::Mirror) {
    Plane3 pl;
    pl.o = rtC;
    SnapPt s = snapAt(pos, &pl, &rtC);
    if (s.k == SnapPt::None) {
      clearSnap();
      return;
    }
    gp_Vec d(rtC, s.p);
    gp_Dir nrm;
    if (!mirrorNormal(d, nrm)) {
      endMovePreview();
      clearPreview();
      showSnap(s, &rtC);
      return;
    }
    rtT = gp_Trsf();
    rtT.SetMirror(gp_Ax2(rtC, nrm));
    rtOk = true;
    previewMove(dragBody, rtT, copy);
    gp_Vec e = d.Normalized() * std::max(d.Magnitude() * 0.3, 300.0);
    showPreview(BRepBuilderAPI_MakeEdge(rtC.Translated(-e), s.p.Translated(e)).Edge(), false, rgb(0x7b2ff7));
    showSnap(s, &rtC);
    showTag(s.p, QString("เส้นสะท้อน %1 มม.").arg(fmt(d.Magnitude())), 0x7b2ff7);
    setStatus(QString("คลิกจุดที่สองของเส้นสะท้อน · ลูกศรล็อคแกน · %1").arg(copy ? "เก็บชิ้นเดิมไว้ (Ctrl สลับ)" : "ไม่เก็บชิ้นเดิม (Ctrl สลับ)"));
    return;
  }
  // rotate: points on the plane the part turns in
  const gp_Dir n = rotN();
  Plane3 pl;
  pl.o = rtC;
  pl.n = n;
  pl.x = perpTo(n);
  SnapPt s = snapAt(pos, &pl, &rtC);
  if (s.k == SnapPt::None) {
    clearSnap();
    return;
  }
  gp_Vec w(rtC, s.p);
  gp_Vec v = w - gp_Vec(n) * w.Dot(gp_Vec(n));
  if (rtStage == 2) {
    if (v.Magnitude() > 1e-6) showPreview(BRepBuilderAPI_MakeEdge(rtC, rtC.Translated(v)).Edge(), false, rgb(0x7b2ff7));
    else clearPreview();
    showSnap(s, &rtC);
    setStatus(QString("หมุนรอบ%1 · คลิกจุดเริ่มมุม (แขนอ้างอิง) หรือพิมพ์มุมแล้ว Enter · เปลี่ยนแกนในแผงค่า หรือลูกศร → ← ↑").arg(axName));
    return;
  }
  if (v.Magnitude() < 1e-6) return;
  double a = std::atan2(rtRef.Crossed(v).Dot(gp_Vec(n)), rtRef.Dot(v)) * 180 / M_PI;
  // a point caught on a line (the part's or a CAD drawing's) gives its exact angle: turns the part onto that line
  const bool exact = s.k == SnapPt::End || s.k == SnapPt::Mid || s.k == SnapPt::Center || s.k == SnapPt::Int || s.k == SnapPt::OnEdge ||
                     s.k == SnapPt::Axis;
  if (!exact) {
    // any angle; near a 15° step (15, 30, 45, 90 ...) it settles on the step
    double r15 = std::round(a / 15) * 15;
    a = std::abs(a - r15) < 2.0 ? r15 : std::round(a * 10) / 10;
  }
  rtAng = a;
  const double ar = a * M_PI / 180;
  rtT = gp_Trsf();
  rtT.SetRotation(gp_Ax1(rtC, n), ar);
  rtOk = true;
  previewMove(dragBody, rtT, copy);
  // protractor: the reference arm, the arm at the angle and the arc between them
  const double R = v.Magnitude();
  BRep_Builder bb;
  TopoDS_Compound c;
  bb.MakeCompound(c);
  gp_Vec arm = rtRef.Rotated(gp_Ax1(gp::Origin(), n), ar) * R;
  try {
    bb.Add(c, BRepBuilderAPI_MakeEdge(rtC, rtC.Translated(rtRef * R)).Edge());
    bb.Add(c, BRepBuilderAPI_MakeEdge(rtC, rtC.Translated(arm)).Edge());
    if (std::abs(ar) > 1e-3) {
      gp_Circ circ(gp_Ax2(rtC, n, gp_Dir(rtRef)), R * 0.35);
      double u0 = ar > 0 ? 0 : 2 * M_PI + ar, u1 = ar > 0 ? ar : 2 * M_PI;
      bb.Add(c, BRepBuilderAPI_MakeEdge(circ, u0, u1).Edge());
    }
  } catch (...) {
  }
  showPreview(c, false, rgb(0x7b2ff7));
  showSnap(s, nullptr);
  showTag(rtC.Translated(arm), QString("%1°").arg(fmt(a)), 0x7b2ff7);
  setStatus(QString("หมุน %1° รอบ%2 · คลิกวาง หรือพิมพ์มุมแล้ว Enter · %3")
                .arg(fmt(a), axName, copy ? "เก็บชิ้นเดิมไว้ (Ctrl สลับ)" : "Ctrl = เก็บชิ้นเดิมไว้"));
}

bool Viewer::rotMirPress(const QPoint& pos) {
  if (!dragBody || !bodyAis.contains(dragBody)) {
    rtStage = 0;
    return true;
  }
  const Qt::KeyboardModifiers mods = QApplication::keyboardModifiers();
  if (rtStage == 1 && cur == Tool::Rotate && rtAxis == 3) {
    // a face: the pivot on it, the axis square to it
    Hit h = hitTest(pos);
    Plane3 fp;
    if (h.k != Hit::Face || !Model::facePlane(h.face, fp)) {
      setStatus("คลิกบนหน้าเรียบของชิ้นงาน ตรงจุดหมุน");
      return true;
    }
    SnapPt s = snapAt(pos, &fp, nullptr);
    rtC = s.k != SnapPt::None ? s.p : h.hasP ? h.p : fp.o;
    rtN = fp.n;
    rtStage = 2;
    rotMirMove(pos, mods);
    return true;
  }
  if (rtStage == 1) {
    Plane3 pl = cur == Tool::Rotate ? pivotPlane() : levelPlane(0);
    SnapPt s = snapAt(pos, &pl, nullptr);
    if (s.k == SnapPt::None) return true;
    rtC = s.p;
    if (cur == Tool::Rotate && rtAxis == 5) rtN = viewAxis();  // the view at the click: kept while turning
    rtStage = cur == Tool::Rotate && rtAxis == 4 ? 4 : 2;
    rotMirMove(pos, mods);
    return true;
  }
  if (rtStage == 4 && cur == Tool::Rotate) {
    Plane3 pl = levelPlane(0);
    pl.o = rtC;
    SnapPt s = snapAt(pos, &pl, &rtC);
    if (s.k == SnapPt::None || s.p.Distance(rtC) < 1) return true;
    rtN = gp_Dir(gp_Vec(rtC, s.p));
    rtStage = 2;
    clearPreview();
    rotMirMove(pos, mods);
    return true;
  }
  if (cur == Tool::Mirror) {
    rotMirMove(pos, mods);
    if (rtOk) {
      const bool cp = copyOn(mods);
      const gp_Trsf t = rtT;
      clearPreview();
      clearSnap();
      commitMove(dragBody, t, cp);
    }
    rtStage = 1;
    rtOk = false;
    clearPreview();
    clearSnap();
    return true;
  }
  if (rtStage == 2) {
    const gp_Dir n = rotN();
    Plane3 pl;
    pl.o = rtC;
    pl.n = n;
    pl.x = perpTo(n);
    SnapPt s = snapAt(pos, &pl, &rtC);
    gp_Vec w(rtC, s.p);
    gp_Vec v = w - gp_Vec(n) * w.Dot(gp_Vec(n));
    if (s.k == SnapPt::None || v.Magnitude() < 1e-6) return true;
    rtRef = v.Normalized();
    rtStage = 3;
    rtAng = 0;
    rotMirMove(pos, mods);
    return true;
  }
  rotMirMove(pos, mods);
  if (rtOk && std::abs(rtAng) > 1e-9) {
    const bool cp = copyOn(mods);
    const gp_Trsf t = rtT;
    clearPreview();
    clearSnap();
    commitMove(dragBody, t, cp);
    if (!cp) rtStage = 1;  // copies: turn the next one from the same reference, until Esc
    else setStatus("หมุนคัดลอกแล้ว · หมุนเมาส์วางชิ้นต่อไปได้ · Esc จบ");
  }
  return true;
}

bool Viewer::rotMirTyped(const QVector<double>& n, const QString& text) {
  const QString low = text.trimmed().toLower();
  if (!dragBody || rtStage < 2) {
    setStatus(cur == Tool::Rotate ? "คลิกชิ้นงานและจุดหมุนก่อน แล้วค่อยพิมพ์มุม" : "คลิกชิ้นงานและจุดแรกของเส้นสะท้อนก่อน แล้วค่อยพิมพ์มุมของเส้น");
    return true;
  }
  const bool cp = copyOn(QApplication::keyboardModifiers());
  if (cur == Tool::Mirror) {
    // a typed number is the direction of the mirror line on the plan (0 = along X, 90 = along Y)
    const double a = n[0] * M_PI / 180;
    gp_Vec d(std::cos(a), std::sin(a), 0);
    gp_Trsf t;
    t.SetMirror(gp_Ax2(rtC, gp_Dir(d.Crossed(gp_Vec(0, 0, 1)))));
    clearPreview();
    clearSnap();
    commitMove(dragBody, t, cp);
    rtStage = 1;
    return true;
  }
  if (rtStage == 4) {
    setStatus("คลิกจุดที่สองของแกนหมุนก่อน แล้วค่อยพิมพ์มุม");
    return true;
  }
  const gp_Ax1 ax(rtC, rotN());
  int count = 1;
  if (low.contains('*') || (low.contains('x') && n.size() == 2)) count = std::max(1, int(n.size() > 1 ? n[1] : 1));
  clearPreview();
  clearSnap();
  if (count > 1) {
    endMovePreview();
    QVector<Feature> fs;
    for (int k = 1; k <= count; ++k) {
      gp_Trsf t;
      t.SetRotation(ax, n[0] * k * M_PI / 180);
      fs += placeFeats(dragBody, t, true, k);
    }
    emit commitMany(fs, QString("หมุนคัดลอก %1 ชุด ทีละ %2°").arg(count).arg(fmt(n[0])));
    rtStage = 1;
    return true;
  }
  gp_Trsf t;
  t.SetRotation(ax, n[0] * M_PI / 180);
  commitMove(dragBody, t, cp);
  if (!cp) rtStage = 1;
  return true;
}

// ---------------------------------------------------------------- measuring and dimensions
// Lines of a dimension: two extension lines, the dimension line and slashes at both ends (as on
// architectural drawings), plus the length written in the middle.
void Viewer::dimPrs(const Dim& d, bool live, QVector<Handle(AIS_InteractiveObject)>& out) {
  gp_Vec ab(d.a, d.b);
  const double len = ab.Magnitude();
  if (len < 1e-6) return;
  const gp_Dir u(ab);
  gp_Vec off = d.off;
  gp_Dir od = off.Magnitude() > 1e-6 ? gp_Dir(off) : perpTo(u);
  const gp_Pnt a2 = d.a.Translated(off), b2 = d.b.Translated(off);
  const double tick = std::clamp(len * 0.04, 20.0, 400.0);
  const gp_Vec over = gp_Vec(od) * tick * 0.8;
  const gp_Vec sl = (gp_Vec(u) + gp_Vec(od)).Normalized() * tick * 0.6;
  BRep_Builder bb;
  TopoDS_Compound c;
  bb.MakeCompound(c);
  auto add = [&](const gp_Pnt& p, const gp_Pnt& q) {
    if (p.Distance(q) > 1e-6) bb.Add(c, BRepBuilderAPI_MakeEdge(p, q).Edge());
  };
  if (off.Magnitude() > 1e-6) {
    add(d.a, a2.Translated(over));
    add(d.b, b2.Translated(over));
  }
  add(a2.Translated(-gp_Vec(u) * tick * 0.8), b2.Translated(gp_Vec(u) * tick * 0.8));
  add(a2.Translated(-sl), a2.Translated(sl));
  add(b2.Translated(-sl), b2.Translated(sl));
  const QRgb col = live ? 0xe0571b : 0x1d3f8f;
  Handle(AIS_Shape) s = new AIS_Shape(c);
  s->SetColor(rgb(col));
  s->SetWidth(live ? 2.0 : 1.5);
  s->SetZLayer(live ? liveTopLayer : Graphic3d_ZLayerId(Graphic3d_ZLayerId_Topmost));
  out.push_back(s);
  Handle(AIS_TextLabel) lb = new AIS_TextLabel();
  lb->SetText(TCollection_ExtendedString(fmt(len).toUtf8().constData(), Standard_True));
  lb->SetPosition(gp_Pnt((a2.XYZ() + b2.XYZ()) / 2));
  lb->SetColor(rgb(col));
  lb->SetHeight(live ? 16 : 14);
  if (!uiFontName().empty()) lb->SetFont(uiFontName().c_str());
  lb->SetHJustification(Graphic3d_HTA_CENTER);
  lb->SetVJustification(Graphic3d_VTA_BOTTOM);
  lb->SetDisplayType(Aspect_TODT_SUBTITLE);
  lb->SetColorSubTitle(rgb(0xffffff));
  lb->SetZLayer(live ? liveTopLayer : Graphic3d_ZLayerId(Graphic3d_ZLayerId_Topmost));
  out.push_back(lb);
}

void Viewer::showDims() {
  if (ctx.IsNull()) return;
  for (auto& a : dimAis) ctx->Remove(a, Standard_False);
  dimAis.clear();
  if (!model || asmMode) return;
  for (const Dim& d : model->dims) dimPrs(d, false, dimAis);
  for (auto& a : dimAis) {
    ctx->Display(a, 0, -1, Standard_False);
    ctx->Deactivate(a);
  }
}

// the plane the dimension line is pulled out on: flat on the floor for a level line seen from above,
// otherwise the plane through the line that faces the eye
Plane3 Viewer::dimPlane(const gp_Pnt& a, const gp_Pnt& b) const {
  Plane3 pl;
  pl.o = a;
  gp_Vec ab(a, b);
  if (ab.Magnitude() < 1e-6) return pl;
  const gp_Dir u(ab);
  const gp_Dir v = view->Camera()->Direction();
  if (std::abs(u.Z()) < 1e-3 && std::abs(v.Z()) > 0.25) {
    pl.n = gp::DZ();
  } else {
    gp_Vec n = gp_Vec(v) - gp_Vec(u) * gp_Vec(v).Dot(gp_Vec(u));
    pl.n = n.Magnitude() > 1e-6 ? gp_Dir(n) : perpTo(u);
  }
  pl.x = u;
  return pl;
}

void Viewer::measureLive(const Dim& d) {
  QVector<Handle(AIS_InteractiveObject)> v;
  dimPrs(d, true, v);
  if (v.size() == 2) {
    rubber = v[0];
    tagLabel = v[1];
    ctx->Display(rubber, AIS_WireFrame, -1, Standard_False);
    ctx->Display(tagLabel, 0, -1, Standard_False);
  }
}

void Viewer::measureMove(const QPoint& pos) {
  if (QApplication::keyboardModifiers() & Qt::ShiftModifier) {
    if (shiftAxis < 0 && lastAxis >= 0) shiftAxis = lastAxis;
  } else {
    shiftAxis = -1;
  }
  if (measure.size() < 2) {
    const gp_Pnt* base = measure.isEmpty() ? nullptr : &measure[0];
    SnapPt s = snapAt(pos, nullptr, base);
    showSnap(s, base);
    if (base && s.k != SnapPt::None) {
      Dim d;
      d.a = *base;
      d.b = s.p;
      measureLive(d);
      gp_Vec v(*base, s.p);
      setStatus(QString("ระยะ %1 มม.  (X %2  Y %3  Z %4) · คลิกจุดที่สอง")
                    .arg(fmt(v.Magnitude()), fmt(v.X()), fmt(v.Y()), fmt(v.Z())));
    }
    return;
  }
  // third step: pull the dimension line out to where it reads well
  clearSnap();
  const Plane3 pl = dimPlane(measure[0], measure[1]);
  gp_Pnt p;
  if (rayPlane(pos, pl, p)) {
    const gp_Vec u(pl.x);
    gp_Vec w(measure[0], p);
    gp_Vec off = w - u * w.Dot(u);
    const double g = gridSnap() > 0 ? gridSnap() : 1;
    const double m = std::round(off.Magnitude() / g) * g;
    measOff = off.Magnitude() > 1e-6 ? off.Normalized() * m : gp_Vec();
  }
  Dim d{measure[0], measure[1], measOff};
  measureLive(d);
  setStatus(QString("ระยะ %1 มม. · เลื่อนเมาส์วางเส้นบอกขนาดแล้วคลิก (พิมพ์ระยะห่างได้) · Esc ไม่เก็บ")
                .arg(fmt(measure[0].Distance(measure[1]))));
}

void Viewer::measurePress(const QPoint& pos) {
  if (measure.size() < 2) {
    const gp_Pnt* base = measure.isEmpty() ? nullptr : &measure[0];
    SnapPt s = snapAt(pos, nullptr, base);
    if (s.k == SnapPt::None) return;
    if (base && base->Distance(s.p) < 1e-6) return;
    measure.push_back(s.p);
    measOff = gp_Vec();
    if (measure.size() == 2) {
      gp_Vec v(measure[0], measure[1]);
      emit status(QString("ระยะ %1 มม.  (X %2  Y %3  Z %4)").arg(fmt(v.Magnitude()), fmt(v.X()), fmt(v.Y()), fmt(v.Z())));
      measureMove(pos);
    } else {
      setStatus("คลิกจุดที่สอง");
    }
    return;
  }
  measureDone();
}

void Viewer::measureDone() {
  if (measure.size() < 2) return;
  Dim d{measure[0], measure[1], measOff};
  measure.clear();
  measOff = gp_Vec();
  clearSnap();
  setStatus(QString("เก็บเส้นบอกขนาด %1 มม. แล้ว · คลิกวัดต่อได้เลย · Ctrl+Z ย้อน").arg(fmt(d.a.Distance(d.b))));
  emit addDim(d);
}

// ---------------------------------------------------------------- box selection (as in CAD)
void Viewer::boxUpdate(const QPoint& pos) {
  if (ctx.IsNull() || view.IsNull()) return;
  if ((pos - boxFrom).manhattanLength() < 4 && boxBand.IsNull()) return;
  const bool crossing = pos.x() < boxFrom.x();
  const QPoint a = dev(boxFrom), b = dev(pos);
  Standard_Integer W = 0, H = 0;
  view->Window()->Size(W, H);
  const bool fresh = boxBand.IsNull();
  if (fresh) {
    boxBand = new AIS_RubberBand(rgb(0x2546f0), Aspect_TOL_SOLID, rgb(0x2546f0), 0.85, 1.5 * devicePixelRatioF());
    boxBand->SetZLayer(liveTopLayer);
  }
  // left to right: solid blue (wholly inside) · right to left: dashed green (touching)
  boxBand->SetLineColor(rgb(crossing ? 0x15a04a : 0x2546f0));
  boxBand->SetLineType(crossing ? Aspect_TOL_DASH : Aspect_TOL_SOLID);
  boxBand->SetFillColor(rgb(crossing ? 0x15a04a : 0x2546f0));
  boxBand->SetFillTransparency(0.85);
  boxBand->SetRectangle(std::min(a.x(), b.x()), H - std::max(a.y(), b.y()), std::max(a.x(), b.x()), H - std::min(a.y(), b.y()));
  // shown only once it has its corners (an empty band cannot be drawn)
  if (fresh) ctx->Display(boxBand, 0, -1, Standard_False);
  else ctx->Redisplay(boxBand, Standard_False);
  setStatus(crossing ? "ลากขวาไปซ้าย: เลือกทุกชิ้นที่กรอบโดน" : "ลากซ้ายไปขวา: เลือกเฉพาะชิ้นที่อยู่ในกรอบทั้งชิ้น");
  redraw(false);
}

QVector<int> Viewer::bodiesInBox(const QRectF& r, bool crossing) {
  QVector<int> out;
  Handle(Graphic3d_Camera) cam = view->Camera();
  Standard_Integer W = 0, H = 0;
  view->Window()->Size(W, H);
  auto proj = [&](const gp_Pnt& p) {
    gp_Pnt n = cam->Project(p);
    return QPointF((n.X() + 1) * 0.5 * W, (1 - n.Y()) * 0.5 * H);
  };
  auto segHits = [&](QPointF p, QPointF q) {
    if (r.contains(p) || r.contains(q)) return true;
    const QLineF l(p, q);
    const QLineF sides[4] = {QLineF(r.topLeft(), r.topRight()), QLineF(r.topRight(), r.bottomRight()),
                             QLineF(r.bottomRight(), r.bottomLeft()), QLineF(r.bottomLeft(), r.topLeft())};
    for (const QLineF& s : sides)
      if (l.intersects(s, nullptr) == QLineF::BoundedIntersection) return true;
    return false;
  };
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
    const int id = it.key();
    if (!ctx->IsDisplayed(it.value())) continue;
    const BodySnap& bs = bodySnap(id);
    if (bs.box.IsVoid()) continue;
    // the part where it is shown (a moved part in the assembly page carries its own placement)
    const gp_Trsf T = it.value()->LocalTransformation();
    QVector<QPointF> pts;
    for (const gp_Pnt& p : bs.ends) pts.push_back(proj(p.Transformed(T)));
    for (const QVector<gp_Pnt>& pl : bs.polys)
      for (const gp_Pnt& p : pl) pts.push_back(proj(p.Transformed(T)));
    if (pts.isEmpty()) {
      double x0, y0, z0, x1, y1, z1;
      bs.box.Get(x0, y0, z0, x1, y1, z1);
      for (int c = 0; c < 8; ++c) pts.push_back(proj(gp_Pnt(c & 1 ? x1 : x0, c & 2 ? y1 : y0, c & 4 ? z1 : z0).Transformed(T)));
    }
    double sx0 = 1e300, sy0 = 1e300, sx1 = -1e300, sy1 = -1e300;
    for (const QPointF& q : pts) sx0 = std::min(sx0, q.x()), sx1 = std::max(sx1, q.x()), sy0 = std::min(sy0, q.y()), sy1 = std::max(sy1, q.y());
    const QRectF sb(QPointF(sx0, sy0), QPointF(sx1, sy1));
    if (r.contains(sb)) {
      out.push_back(id);
      continue;
    }
    if (!crossing || !r.intersects(sb.adjusted(-1, -1, 1, 1))) continue;
    bool hit = false;
    for (const QPointF& q : pts)
      if (r.contains(q)) {
        hit = true;
        break;
      }
    for (const QVector<gp_Pnt>& pl : bs.polys) {
      if (hit) break;
      for (int i = 0; i + 1 < pl.size() && !hit; ++i) hit = segHits(proj(pl[i].Transformed(T)), proj(pl[i + 1].Transformed(T)));
    }
    if (hit) out.push_back(id);
  }
  if (crossing) {
    // a box drawn wholly inside a big face (a slab seen from above) touches that part too
    QPoint c = r.center().toPoint();
    ctx->MoveTo(c.x(), c.y(), view, Standard_False);
    const Handle(StdSelect_ViewerSelector3d)& sel = ctx->MainSelector();
    for (int i = 1; i <= sel->NbPicked(); ++i) {
      Handle(SelectMgr_EntityOwner) ow = sel->Picked(i);
      if (ow.IsNull()) continue;
      Handle(BodyPrs) bp = Handle(BodyPrs)::DownCast(ow->Selectable());
      if (!bp.IsNull() && !out.contains(bp->bodyId)) out.push_back(bp->bodyId);
      break;
    }
    if (ctx->HasDetected()) ctx->ClearDetected(Standard_False);
  }
  return out;
}

void Viewer::boxFinish(const QPoint& pos, Qt::KeyboardModifiers mods) {
  boxOn = false;
  const bool shown = !boxBand.IsNull();
  if (shown) {
    ctx->Remove(boxBand, Standard_False);
    boxBand.Nullify();
  }
  setStatus(QString());
  if (!shown || (pos - boxFrom).manhattanLength() < 4) {
    // a click on empty space: nothing picked (Ctrl / Shift keep what is picked)
    if (!(mods & (Qt::ControlModifier | Qt::ShiftModifier))) emit bodyPicked(0);
    redraw(false);
    return;
  }
  const bool crossing = pos.x() < boxFrom.x();
  const QPoint a = dev(boxFrom), b = dev(pos);
  QVector<int> ids = bodiesInBox(QRectF(QPointF(std::min(a.x(), b.x()), std::min(a.y(), b.y())),
                                        QPointF(std::max(a.x(), b.x()), std::max(a.y(), b.y()))),
                                 crossing);
  const int mode = mods & Qt::ShiftModifier ? 2 : mods & Qt::ControlModifier ? 1 : 0;
  emit pickMany(ids, mode);
  redraw(false);
}

// ---------------------------------------------------------------- openings (ตัดเจาะ)
void Viewer::cutCommit(const SkShape& s) {
  if (!model || !model->shape.contains(cutBody)) return;
  const bool stack = tp.value("cut.stack", 0) > 0.5;
  const bool picked = !stack && selMany.size() > 1 && selMany.contains(cutBody);
  Feature base;
  base.type = FT::Cut;
  base.pl = dPlane;
  base.shapes = {s};
  base.P["depth"] = std::max(0.0, tp.value("cut.depth", 0));
  QVector<int> cand;
  if (picked) {
    cand = selMany;  // the parts picked beforehand
  } else if (stack) {
    for (const Body& b : model->bodies)
      if (model->bodyShown(b)) cand.push_back(b.id);
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  QString err;
  QVector<Feature> fs = Build::cutPlan(*model, base, cutBody, cand, stack || picked ? std::max(0.0, tp.value("cut.gap", 200)) : 0.5, &err);
  QApplication::restoreOverrideCursor();
  if (fs.isEmpty()) {
    setStatus(err);
    return;
  }
  if (fs.size() == 1) emit commit(fs[0]);
  else emit commitMany(fs, QString("%1 ผ่าน %2 ชิ้น").arg(Model::featureTitle(base)).arg(fs.size()));
}

bool Viewer::cutAxisFeature(const QPoint& pos, Feature& f, QString* say) {
  if (!model || !model->shape.contains(cutBody)) return false;
  const TopoDS_Shape& body = model->shape[cutBody];
  // the axis: along the piece (its member line, else its longest side), or X / Y / Z
  const int ax = cutAxis();
  gp_Dir A(0, 0, 1);
  Bnd_Box bb;
  BRepBndLib::Add(body, bb);
  if (bb.IsVoid()) return false;
  double x0, y0, z0, x1, y1, z1;
  bb.Get(x0, y0, z0, x1, y1, z1);
  if (ax == 1) {
    const Alu::Axis a = Alu::axisOf(*model, cutBody);
    if (a.ok && a.segs() > 0) A = a.d[0];
    else A = x1 - x0 >= y1 - y0 && x1 - x0 >= z1 - z0 ? gp_Dir(1, 0, 0) : y1 - y0 >= z1 - z0 ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1);
  } else if (ax == 2) A = gp_Dir(1, 0, 0);
  else if (ax == 3) A = gp_Dir(0, 1, 0);
  // the piece's extent along the axis (its corners)
  double lo = 1e300, hi = -1e300;
  for (TopExp_Explorer e(body, TopAbs_VERTEX); e.More(); e.Next()) {
    const double q = gp_Vec(gp_Pnt(0, 0, 0), BRep_Tool::Pnt(TopoDS::Vertex(e.Current()))).Dot(gp_Vec(A));
    lo = std::min(lo, q), hi = std::max(hi, q);
  }
  if (hi - lo < 1) return false;
  const gp_Pnt mid((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
  const double m0 = gp_Vec(gp_Pnt(0, 0, 0), mid).Dot(gp_Vec(A));
  // where the mouse is along the axis: the nearest point of the axis line through the middle
  double t = (lo + hi) / 2;
  {
    gp_Pnt o;
    gp_Dir d;
    if (ray(pos, o, d)) {
      gp_Vec a(A), b(d), w0(o, mid);
      const double ab = a.Dot(b), den = 1 - ab * ab;
      if (den > 1e-9) t = m0 + (ab * b.Dot(w0) - a.Dot(w0)) / den;
    }
  }
  const int from = int(std::lround(tp.value("cut.from")));
  const bool atLo = from == 1 ? true : from == 2 ? false : std::abs(t - lo) <= std::abs(t - hi);
  const bool free = tp.value("cut.free") > 0.5 && cutAxisTyped < 0;
  const double off = cutAxisTyped >= 0 ? cutAxisTyped : std::max(0.0, tp.value("cut.off", 50));
  double c = free ? std::round(t) : atLo ? lo + off : hi - off;
  if (c <= lo + 0.05 || c >= hi - 0.05) {
    if (say) *say = QString("ระยะเกินชิ้นงาน (ยาวตามแกน %1 มม.)").arg(fmt(hi - lo));
    return false;
  }
  // the side cut off: the edge's piece, or the rest
  const bool dropEdge = tp.value("cut.drop") < 0.5;
  const bool dropLo = free ? t < c - 1e-9 || (std::abs(t - c) < 1e-9 && atLo) : atLo == dropEdge;
  const gp_Pnt P = mid.Translated(gp_Vec(A) * (c - m0));
  gp_Dir u(gp_Vec(A).Crossed(std::abs(A.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0)));
  const double L = std::sqrt(bb.SquareExtent()) + 10;
  f = Feature();
  f.type = FT::Cut;
  f.pl.o = P;
  f.pl.n = u;
  f.pl.x = A;
  f.S["kind"] = "line";
  f.P["bevel"] = tp.value("cut.bevel", 0);
  f.p3 = {f.pl.at(0, -L), f.pl.at(0, L), f.pl.at(dropLo ? -10 : 10, 0)};
  if (say)
    *say = QString("ตัดห่างขอบ%1 %2 มม. (ชิ้นยาวตามแกน %3) · ส่วนสีแดงถูกตัดทิ้ง · คลิกเพื่อตัด")
               .arg(atLo ? "ต้น" : "ปลาย", fmt(atLo ? c - lo : hi - c), fmt(hi - lo));
  return true;
}

// line cut: the line follows the mouse (any angle, snapping), then the side to cut off shows in red
void Viewer::cutLineMove(const QPoint& pos) {
  if (!model || !model->shape.contains(cutBody)) return;
  if (stage == 3) {
    Feature f;
    QString say;
    if (!cutAxisFeature(pos, f, &say)) {
      clearPreview();
      setStatus(say);
      return;
    }
    TopoDS_Shape off;
    const TopoDS_Shape t = Build::lineCutTool(f, model->shape[cutBody]);
    if (!t.IsNull()) {
      try {
        BRepAlgoAPI_Common op(model->shape[cutBody], t);
        if (!op.HasErrors()) off = op.Shape();
      } catch (...) {
      }
    }
    if (!off.IsNull()) showPreview(off, true, rgb(CUTC));
    setStatus(say);
    return;
  }
  const TopoDS_Shape& body = model->shape[cutBody];
  Bnd_Box bb;
  BRepBndLib::Add(body, bb);
  const double L = bb.IsVoid() ? 1e4 : std::sqrt(bb.SquareExtent()) + 10;
  if (stage == 1) {
    QPointF q;
    if (snapUV(pos, dPlane, q, &a0)) a1 = q;
    QLineF l(a0, a1);
    if (l.length() < 1e-6) return;
    QPointF d = (a1 - a0) / l.length();
    showPreview(BRepBuilderAPI_MakeEdge(dPlane.at(a0.x() - d.x() * L, a0.y() - d.y() * L), dPlane.at(a0.x() + d.x() * L, a0.y() + d.y() * L)).Edge(),
                false, rgb(CUTC));
    double ang = std::fmod(std::atan2(d.y(), d.x()) * 180 / M_PI + 360, 180);
    setStatus(QString("เส้นตัด มุม %1° ยาว %2 มม. · พิมพ์มุมแล้ว Enter ได้").arg(fmt(ang), fmt(l.length())));
    return;
  }
  gp_Pnt p;
  if (!rayPlane(pos, dPlane, p)) return;
  QPointF sp = dPlane.uv(p), d = a1 - a0;
  int side = (d.x() * (sp.y() - a0.y()) - d.y() * (sp.x() - a0.x())) >= 0 ? 1 : -1;
  if (side == cutSide) return;
  cutSide = side;
  Feature f;
  f.type = FT::Cut;
  f.pl = dPlane;
  f.S["kind"] = "line";
  f.P["bevel"] = tp.value("cut.bevel", 0);
  f.p3 = {dPlane.at(a0.x(), a0.y()), dPlane.at(a1.x(), a1.y()), p};
  TopoDS_Shape t = Build::lineCutTool(f, body);
  TopoDS_Shape off;
  if (!t.IsNull()) {
    try {
      BRepAlgoAPI_Common op(body, t);
      if (!op.HasErrors()) off = op.Shape();
    } catch (...) {
    }
  }
  if (!off.IsNull()) showPreview(off, true, rgb(CUTC));
  setStatus("ส่วนสีแดงจะถูกตัดทิ้ง · คลิกเพื่อตัด · เลื่อนเมาส์ไปอีกฝั่งเพื่อตัดอีกด้าน");
}

void Viewer::cutLineCommit(const QPointF& side) {
  if (!model || !model->shape.contains(cutBody)) return;
  Feature f;
  f.type = FT::Cut;
  f.pl = dPlane;
  f.S["kind"] = "line";
  f.P["bevel"] = tp.value("cut.bevel", 0);
  f.p3 = {dPlane.at(a0.x(), a0.y()), dPlane.at(a1.x(), a1.y()), dPlane.at(side.x(), side.y())};
  QVector<int> ids = selMany.size() > 1 && selMany.contains(cutBody) ? selMany : QVector<int>{cutBody};
  QVector<Feature> fs;
  for (int id : ids) {
    if (!model->shape.contains(id)) continue;
    f.body = id;
    fs.push_back(f);
  }
  cutSide = 0;
  if (fs.size() == 1) emit commit(fs[0]);
  else if (!fs.isEmpty()) emit commitMany(fs, QString("%1 %2 ชิ้น").arg(Model::featureTitle(f)).arg(fs.size()));
}

// A sheet in an opening by clicking anywhere on the faces round it (left, bottom, right, top in any order): the
// sheet's plane is square to those faces, it fills between them, and its face stands a set distance behind the face
// of the wall's glass (the curtain wall the faces belong to).
bool Viewer::sheetFace(const Hit& h, const QPoint& pos) {
  const bool acp = cur == Tool::Panel;
  const QString pre = acp ? "acp." : "sheet.";
  if (sfN.size() != bpath.size()) sfN.clear(), bpath.clear();
  Plane3 fp;
  if (h.k != Hit::Face || !Model::facePlane(h.face, fp)) {
    setStatus("คลิกบนผิวเรียบด้านในของกรอบ: ผิวข้างเสา / ผิวบนทรานซัมล่าง / ผิวล่างทรานซัมบน / ผิวคาน");
    return true;
  }
  const gp_Pnt p = h.hasP ? h.p : toolPoint(pos, fp, nullptr);
  for (int i = 0; i < sfN.size(); ++i)
    if (std::abs(sfN[i].Dot(fp.n)) > 0.999 && std::abs(gp_Vec(p, bpath[i]).Dot(gp_Vec(sfN[i]))) < 1) {
      setStatus("ผิวนี้คลิกไปแล้ว · คลิกผิวด้านอื่นของช่อง");
      return true;
    }
  bpath.push_back(p);
  sfN.push_back(fp.n);
  showPath3(bpath, nullptr, false);
  if (bpath.size() < 4) {
    setStatus(QString("ด้านที่ %1 แล้ว · คลิกผิวด้านในอีก %2 ด้าน (ซ้าย ล่าง ขวา บน ลำดับไหนก็ได้) · Esc เริ่มใหม่").arg(bpath.size()).arg(4 - bpath.size()));
    return true;
  }
  auto fail = [&](const QString& why) {
    bpath.clear();
    sfN.clear();
    clearPreview();
    setStatus(why);
    return true;
  };
  gp_Pnt eo;
  gp_Dir eye(0, 0, -1);
  ray(rect().center(), eo, eye);
  gp_Dir N, x, y;
  QVector<QPointF> cs;
  double cx = 0, cy = 0;
  const QString why = Build::openingFromFaces(bpath, sfN, eye, N, x, y, cs, cx, cy);
  if (!why.isEmpty()) return fail(why);
  const gp_Pnt O = bpath[0];
  // how deep: the glass's face of the wall these faces belong to (its panes on that side), then the distance set
  const double D = tp.value(pre + "gf", 0);
  sfHasGlass = false;
  sfIn = N.Reversed();
  double target = 0;  // along sfIn from O
  {
    gp_Pnt mid = O.Translated(gp_Vec(x) * cx + gp_Vec(y) * cy);
    for (const Feature& cf : model->feats) {
      if (cf.type != FT::Curtain || cf.off || !(cf.body == h.body || cf.body3 == h.body || cf.body2 == h.body)) continue;
      const Build::CwLayout L = Build::curtainLayout(cf, *model);
      const Build::CwSide* sd = nullptr;
      double bestD = 1e18;
      for (const Build::CwSide& sv : L.sides) {
        const gp_Vec v(sv.A, mid);
        const double along = v.Dot(gp_Vec(sv.d));
        const double off = std::abs(v.Dot(gp_Vec(sv.n)));
        if (along > -100 && along < sv.L + 100 && off < bestD) bestD = off, sd = &sv;
      }
      if (!sd) break;
      sfIn = sd->n;
      // the panes' outer face on this side: the glass's points nearest the outside, close to the side's line
      double g = 1e18;
      const int gb = cf.body2;
      if (gb && model->shape.contains(gb) && !model->shape[gb].IsNull()) {
        TopoDS_Shape gs = model->shape[gb];
        if (const Body* bb = model->body(gb); bb && bb->place.Form() != gp_Identity) gs = gs.Moved(TopLoc_Location(bb->place));
        for (TopExp_Explorer ex(gs, TopAbs_VERTEX); ex.More(); ex.Next()) {
          const gp_Pnt v = BRep_Tool::Pnt(TopoDS::Vertex(ex.Current()));
          const gp_Vec dv(sd->A, v);
          const double along = dv.Dot(gp_Vec(sd->d)), off = dv.Dot(gp_Vec(sd->n));
          if (along < -50 || along > sd->L + 50 || std::abs(off) > 400) continue;
          g = std::min(g, off);
        }
      }
      if (g > 1e17) g = -(cf.p("gy", 15) + L.gt);  // no glass left on this side: where it would be
      sfHasGlass = true;
      // the sheet's face at g + D along the way in, measured from the side's line
      target = g + D - gp_Vec(sd->A, O).Dot(gp_Vec(sd->n));
      break;
    }
    if (!sfHasGlass) {
      // not a curtain wall: the frontmost face point clicked
      double front = 1e18;
      for (const gp_Pnt& p : bpath) front = std::min(front, gp_Vec(O, p).Dot(gp_Vec(sfIn)));
      target = front + D;
    }
  }
  sfD = D;
  // the corners on the sheet's face plane: moved along N until they are at the depth wanted along the way in
  const double k = gp_Vec(N).Dot(gp_Vec(sfIn));
  QVector<gp_Pnt> corners;
  for (const QPointF& c : cs) {
    gp_Pnt P = O.Translated(gp_Vec(x) * c.x() + gp_Vec(y) * c.y());
    const double now = gp_Vec(O, P).Dot(gp_Vec(sfIn));
    if (std::abs(k) > 0.2) P.Translate(gp_Vec(N) * ((target - now) / k));
    corners.push_back(P);
  }
  bpath = corners;
  bplane.n = N;
  sfN.clear();
  finishBuild(false);
  return true;
}
