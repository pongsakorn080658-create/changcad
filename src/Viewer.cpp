#include <QSet>
// ChangCAD - 3D view implementation.
#include "Viewer.h"
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Standard_Failure.hxx>
#include <gp_Lin.hxx>

#include "Materials.h"
#include "ViewerPrs.h"
#include "Plan.h"
#include "Build.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QDir>
#include <QFile>
#include <QMouseEvent>
#include <QRegularExpression>
#include <QWheelEvent>
#include <QVariantAnimation>
#include <QEasingCurve>
#include <QtMath>

#include <QToolTip>
#include <AIS_Shape.hxx>
#include <AIS_TextLabel.hxx>
#include <Graphic3d_AspectText3d.hxx>
#include <Prs3d_TextAspect.hxx>
#include <AIS_ManipulatorOwner.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <gp_Quaternion.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Font_FontMgr.hxx>
#include <Graphic3d_ArrayOfSegments.hxx>
#include <Graphic3d_ArrayOfTriangles.hxx>
#include <Graphic3d_Group.hxx>
#include <Graphic3d_PBRMaterial.hxx>
#include <Graphic3d_Texture2Dmanual.hxx>
#include <Graphic3d_TextureParams.hxx>
#include <Graphic3d_TextureSet.hxx>
#include <Graphic3d_TransformPers.hxx>
#include <Image_PixMap.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Poly_Triangulation.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <SelectMgr_ViewerSelector.hxx>
#include <StdPrs_ShadedShape.hxx>
#include <StdPrs_ToolTriangulatedShape.hxx>
#include <StdSelect_ViewerSelector3d.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <V3d_ImageDumpOptions.hxx>
#include <V3d_AmbientLight.hxx>
#include <V3d_DirectionalLight.hxx>
#include <TColStd_ListOfInteger.hxx>
#include <Bnd_Box.hxx>
#include <Graphic3d_Camera.hxx>

#include <algorithm>

#ifdef _WIN32
#include <WNT_Window.hxx>
#else
#include <Xw_Window.hxx>
#endif

void initToolSettings(QMap<QString, double>& tp, QMap<QString, QString>& ts);  // ViewerTools.cpp

// ---------------------------------------------------------------- input mapping
static Aspect_VKeyMouse qtButtons(Qt::MouseButtons b) {
  Aspect_VKeyMouse r = Aspect_VKeyMouse_NONE;
  if (b & Qt::LeftButton) r |= Aspect_VKeyMouse_LeftButton;
  if (b & Qt::MiddleButton) r |= Aspect_VKeyMouse_MiddleButton;
  if (b & Qt::RightButton) r |= Aspect_VKeyMouse_RightButton;
  return r;
}
static Aspect_VKeyFlags qtMods(Qt::KeyboardModifiers m) {
  Aspect_VKeyFlags f = Aspect_VKeyFlags_NONE;
  if (m & Qt::ShiftModifier) f |= Aspect_VKeyFlags_SHIFT;
  if (m & Qt::ControlModifier) f |= Aspect_VKeyFlags_CTRL;
  if (m & Qt::AltModifier) f |= Aspect_VKeyFlags_ALT;
  return f;
}

// ---------------------------------------------------------------- setup
Viewer::Viewer(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_PaintOnScreen);
  setAttribute(Qt::WA_NoSystemBackground);
  setAttribute(Qt::WA_NativeWindow);
  setMouseTracking(true);
  setFocusPolicy(Qt::StrongFocus);
  setMinimumSize(320, 240);
  SetLockOrbitZUp(true);
  // orbit around the part (or ground point) under the mouse, not the middle of the whole model
  SetRotationMode(AIS_RotationMode_PickLast);
  SetShowRotateCenter(true);
  SetAllowHighlight(false);
  SetAllowDragging(false);
  ChangeMouseSelectionSchemes().Clear();
  AIS_MouseGestureMap& g = ChangeMouseGestureMap();
  g.Clear();
  // like AutoCAD: wheel button drag = pan, Shift + wheel button drag = orbit, wheel = zoom.
  // The right button only opens the menu.
  g.Bind(Aspect_VKeyMouse_MiddleButton, AIS_MouseGesture_Pan);
  g.Bind(Aspect_VKeyMouse_MiddleButton | Aspect_VKeyFlags_CTRL, AIS_MouseGesture_Pan);
  g.Bind(Aspect_VKeyMouse_MiddleButton | Aspect_VKeyFlags_SHIFT, AIS_MouseGesture_RotateOrbit);
  g.Bind(Aspect_VKeyMouse_MiddleButton | Aspect_VKeyFlags_SHIFT | Aspect_VKeyFlags_CTRL, AIS_MouseGesture_RotateOrbit);
  initToolSettings(tp, ts);
}

Viewer::~Viewer() {
  if (!view.IsNull()) view->Remove();
}

QPoint Viewer::dev(const QPointF& p) const {
  double r = devicePixelRatioF();
  return QPoint(int(p.x() * r + 0.5), int(p.y() * r + 0.5));
}

void Viewer::initOcc() {
  if (!view.IsNull()) return;
  Handle(Aspect_DisplayConnection) disp = new Aspect_DisplayConnection();
  Handle(OpenGl_GraphicDriver) drv = new OpenGl_GraphicDriver(disp, false);
  viewer = new V3d_Viewer(drv);
  // studio lighting that follows the camera: key light from upper-left, fill from the right, soft ambient.
  // (a single head-light makes the three visible faces of a box the same shade)
  {
    // PBR light units: ambient acts like a uniform environment, so the directional lights need much more
    const bool phong = !qEnvironmentVariableIsEmpty("CHANGCAD_PHONG");
    auto envf = [](const char* n, double d) { bool ok; double v = qEnvironmentVariable(n).toDouble(&ok); return ok ? v : d; };
    Handle(V3d_AmbientLight) amb = new V3d_AmbientLight(Quantity_NOC_WHITE);
    amb->SetIntensity(float(envf("CC_AMB", phong ? 0.5 : 0.35)));
    Handle(V3d_DirectionalLight) key = new V3d_DirectionalLight(gp_Dir(0.45, -0.65, -1.0), Quantity_Color(1.0, 0.98, 0.95, Quantity_TOC_RGB), Standard_True);
    key->SetIntensity(float(envf("CC_KEY", phong ? 0.8 : 6.0)));
    Handle(V3d_DirectionalLight) fill = new V3d_DirectionalLight(gp_Dir(-0.7, 0.15, -1.0), Quantity_Color(0.92, 0.95, 1.0, Quantity_TOC_RGB), Standard_True);
    fill->SetIntensity(float(envf("CC_FILL", phong ? 0.3 : 2.0)));
    viewer->AddLight(amb);
    viewer->AddLight(key);
    viewer->AddLight(fill);
    viewer->SetLightOn();
  }
  {
    auto addLive = [&](bool depth) -> Graphic3d_ZLayerId {
      Graphic3d_ZLayerId id = Graphic3d_ZLayerId_UNKNOWN;
      Graphic3d_ZLayerSettings st;
      st.SetName(depth ? "live" : "live-top");
      st.SetImmediate(Standard_True);
      st.SetEnableDepthTest(depth);
      st.SetEnableDepthWrite(depth);
      st.SetClearDepth(Standard_False);
      if (!viewer->AddZLayer(id, st)) return depth ? Graphic3d_ZLayerId_Top : Graphic3d_ZLayerId_Topmost;
      return id;
    };
    liveLayer = addLive(true);
    liveTopLayer = addLive(false);
  }
  view = viewer->CreateView();
  view->SetImmediateUpdate(false);
#ifdef _WIN32
  Handle(WNT_Window) wnd = new WNT_Window((Aspect_Handle)winId());
#else
  Handle(Xw_Window) wnd = new Xw_Window(disp, (Aspect_Drawable)winId());
#endif
  view->SetWindow(wnd);
  if (!wnd->IsMapped()) wnd->Map();

  ctx = new AIS_InteractiveContext(viewer);
  ctx->SetPixelTolerance(int(6 * devicePixelRatioF()));
  view->SetBgGradientColors(rgb(0xfbfcfd), rgb(0xd3dae2), Aspect_GradientFillMethod_Vertical, false);
  Graphic3d_RenderingParams& rp = view->ChangeRenderingParams();
  rp.NbMsaaSamples = 4;
  rp.IsAntialiasingEnabled = true;
  rp.TransparencyMethod = Graphic3d_RTM_BLEND_OIT;
  rp.Resolution = (unsigned int)(96.0 * devicePixelRatioF() + 0.5);
  if (qEnvironmentVariableIsEmpty("CHANGCAD_PHONG")) view->SetShadingModel(Graphic3d_TOSM_PBR);
  else view->SetShadingModel(Graphic3d_TOSM_FRAGMENT);
  view->Camera()->SetProjectionType(Graphic3d_Camera::Projection_Orthographic);
  view->SetProj(V3d_XposYnegZpos);

  // the face under the mouse (only in tools that work on faces): a faint warm tint, never the blue of a picked part
  for (Prs3d_TypeOfHighlight t : {Prs3d_TypeOfHighlight_Dynamic, Prs3d_TypeOfHighlight_LocalDynamic}) {
    Handle(Prs3d_Drawer) s = ctx->HighlightStyle(t);
    s->SetColor(rgb(0xffb347));
    s->SetDisplayMode(AIS_Shaded);
    s->SetTransparency(0.72f);
    // keep the hover highlight in the part's own layer: in an assembly, other parts in front must still hide it
    s->SetZLayer(Graphic3d_ZLayerId_UNKNOWN);
  }
  for (Prs3d_TypeOfHighlight t : {Prs3d_TypeOfHighlight_Selected, Prs3d_TypeOfHighlight_LocalSelected}) {
    Handle(Prs3d_Drawer) s = ctx->HighlightStyle(t);
    s->SetColor(rgb(BLUE));
    s->SetDisplayMode(AIS_Shaded);
    s->SetTransparency(0.55f);
  }

  // orientation cube with Thai labels
  cube = new AIS_ViewCube();
  cube->SetSize(58);
  cube->SetFontHeight(13);
  cube->SetBoxColor(rgb(0xeef1f5));
  cube->SetTextColor(rgb(0x2b323b));
  cube->SetTransparency(0.1);
  cube->SetDrawAxes(Standard_True);
  cube->SetBoxSideLabel(V3d_Xpos, "ขวา");
  cube->SetBoxSideLabel(V3d_Xneg, "ซ้าย");
  cube->SetBoxSideLabel(V3d_Ypos, "หลัง");
  cube->SetBoxSideLabel(V3d_Yneg, "หน้า");
  cube->SetBoxSideLabel(V3d_Zpos, "บน");
  cube->SetBoxSideLabel(V3d_Zneg, "ล่าง");
  QString fontPath = MatLib::get().dataDir() + "/IBMPlexSansThai-Medium.ttf";
  if (!QFile::exists(fontPath)) QFile::copy(":/fonts/IBMPlexSansThai-Medium.ttf", fontPath);
  Handle(Font_FontMgr) fm = Font_FontMgr::GetInstance();
  Handle(Font_SystemFont) sf = fm->CheckFont(QDir::toNativeSeparators(fontPath).toUtf8().constData());
  if (!sf.IsNull()) {
    fm->RegisterFont(sf, Standard_True);
    cube->SetFont(sf->FontName());
    uiFontName() = sf->FontName().ToCString();
  }
  cube->SetViewAnimation(ViewAnimation());
  cube->SetFixedAnimationLoop(false);
  cube->SetDuration(smoothViews ? 0.3 : 0.05);
  cube->SetTransformPersistence(new Graphic3d_TransformPers(Graphic3d_TMF_TriedronPers, Aspect_TOTP_RIGHT_UPPER,
                                                            Graphic3d_Vec2i(int(88 * devicePixelRatioF()), int(88 * devicePixelRatioF()))));
  ctx->Display(cube, Standard_False);

  buildGrid();
  view->MustBeResized();
  needFull = true;
}

void Viewer::setGrid(double step, double extent, double snap) {
  wsStep = step;
  wsExtent = extent;
  snapStep = snap;
  fitGrid(true);
}

// The grid follows the work: it grows to cover the plan and the parts, with a coarser step
// when it has to cover a lot (a 10 mm grid over a whole building would be a grey blur).
void Viewer::fitGrid(bool force) {
  double reach = 0;
  if (model) {
    for (const PlanRef& r : model->plans) {
      PlanData* d = r.visible ? model->planData(r.id) : nullptr;
      if (!d || d->bounds.isEmpty()) continue;
      for (const QPointF& c : {d->bounds.topLeft(), d->bounds.topRight(), d->bounds.bottomLeft(), d->bounds.bottomRight()}) {
        const gp_Pnt w = model->planToWorld(r, c);
        reach = std::max({reach, std::abs(w.X()), std::abs(w.Y())});
      }
    }
    for (const Body& b : model->bodies) {
      if (!model->bodyShown(b) || !model->shape.contains(b.id) || model->shape[b.id].IsNull()) continue;
      Bnd_Box bb;
      BRepBndLib::Add(model->shape[b.id], bb, Standard_True);
      if (bb.IsVoid()) continue;
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      reach = std::max({reach, std::abs(x0), std::abs(x1), std::abs(y0), std::abs(y1)});
    }
  }
  double st = wsStep, ext = wsExtent;
  if (reach * 1.15 > ext) {
    ext = reach * 1.15;
    while (ext / st > 160) st *= 10;
    ext = std::ceil(ext / (st * 5)) * st * 5;
  }
  if (!force && st == gridStep && ext <= gridExtent) return;
  gridStep = st;
  gridExtent = ext;
  buildGrid();
}

void Viewer::setGridShown(bool on) {
  if (on == gridOn) return;
  gridOn = on;
  buildGrid();
}

void Viewer::buildGrid() {
  double step = gridStep, extent = gridExtent;
  if (ctx.IsNull()) return;
  for (auto& o : gridObjs) ctx->Remove(o, false);
  gridObjs.clear();
  if (!gridOn) {
    redraw();
    return;
  }
  BRep_Builder b;
  TopoDS_Compound minor, major, ax, ay;
  b.MakeCompound(minor);
  b.MakeCompound(major);
  b.MakeCompound(ax);
  b.MakeCompound(ay);
  int n = int(extent / step);
  double E = n * step, z = -0.002 * step;
  for (int i = -n; i <= n; ++i) {
    double c = i * step;
    TopoDS_Compound& tgt = (i % 5 == 0) ? major : minor;
    if (i != 0) {
      b.Add(tgt, BRepBuilderAPI_MakeEdge(gp_Pnt(c, -E, z), gp_Pnt(c, E, z)).Edge());
      b.Add(tgt, BRepBuilderAPI_MakeEdge(gp_Pnt(-E, c, z), gp_Pnt(E, c, z)).Edge());
    }
  }
  b.Add(ax, BRepBuilderAPI_MakeEdge(gp_Pnt(-E, 0, z), gp_Pnt(E, 0, z)).Edge());
  b.Add(ay, BRepBuilderAPI_MakeEdge(gp_Pnt(0, -E, z), gp_Pnt(0, E, z)).Edge());
  auto add = [&](const TopoDS_Shape& s, QRgb col, double w) {
    Handle(AIS_Shape) a = new AIS_Shape(s);
    a->SetColor(rgb(col));
    a->SetWidth(w);
    a->SetInfiniteState(Standard_True);
    ctx->Display(a, AIS_WireFrame, -1, Standard_False);
    gridObjs.push_back(a);
  };
  add(minor, 0xd2d0ca, 1.0);
  add(major, 0xbcb9b2, 1.0);
  add(ax, 0xe06666, 1.6);
  add(ay, 0x5aa469, 1.6);
  placeGrid();
  redraw();
}

void Viewer::redraw(bool full) {
  if (full) needFull = true;
  update();
}

void Viewer::paintEvent(QPaintEvent*) {
  if (view.IsNull()) {
    initOcc();
    refresh();
    fitAll(false);
  }
  static const bool timing = qEnvironmentVariableIsSet("CHANGCAD_TIMING");
  QElapsedTimer t;
  if (timing) t.start();
  const bool full = needFull;
  if (needFull) {
    view->Invalidate();
    needFull = false;
  } else {
    view->InvalidateImmediate();
  }
  FlushViewEvents(ctx, view, Standard_True);
  if (timing) fprintf(stderr, "paint %s %lld ms\n", full ? "full" : "fast", (long long)t.elapsed());
}

void Viewer::handleViewRedraw(const Handle(AIS_InteractiveContext)& c, const Handle(V3d_View)& v) {
  AIS_ViewController::handleViewRedraw(c, v);
  if (myToAskNextFrame) update();
}

void Viewer::resizeEvent(QResizeEvent*) {
  if (!view.IsNull()) {
    view->MustBeResized();
    needFull = true;
  }
}

void Viewer::showEvent(QShowEvent*) {
  needFull = true;
  update();
}

// ---------------------------------------------------------------- scene
void Viewer::refresh() {
  if (ctx.IsNull() || !model) return;
  clearPreview();
  clearPicks();
  pickEdges.clear();
  pickFaces.clear();
  pushActive = pushDragging = false;
  int keepManip = manipBody;
  detachManip();
  clearJointAxes();
  // parts whose shape, material and look are as they were keep what is drawn (made once, not again after every
  // change): only changed parts are drawn anew
  auto matSig = [](const QString& id) {
    const Mat* m = MatLib::get().find(id);
    return m ? QString("%1|%2|%3|%4|%5|%6|%7").arg(id, m->color.name(QColor::HexArgb)).arg(m->metal).arg(m->rough).arg(m->alpha).arg(m->tex).arg(m->texSize)
             : id;
  };
  QMap<int, Handle(BodyPrs)> keep;
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
    const Body* b = model->body(it.key());
    const bool same = !asmMode && !shownAsm && shownStyle == styleMode && b && model->bodyShown(*b) && model->shape.contains(b->id) &&
                      shownShape.value(b->id).IsEqual(model->shape[b->id]) && shownMat.value(b->id) == matSig(b->mat);
    if (same) keep[it.key()] = it.value();
    else ctx->Remove(it.value(), false);
  }
  bodyAis.clear();
  for (auto& a : sketchAis) ctx->Remove(a, false);
  sketchAis.clear();
  regionOf.clear();
  snapCache.clear();
  clearSnap();
  for (auto& g : ghosts) ctx->Remove(g, false);
  ghosts.clear();
  ghostBody = 0;
  hiddenBodies.clear();
  showPlans();
  showDims();
  fitGrid(false);

  shownStyle = styleMode;
  shownAsm = asmMode;
  QMap<int, TopoDS_Shape> nowShape;
  QMap<int, QString> nowMat;
  for (const Body& b : model->bodies) {
    if (!model->bodyShown(b) || !model->shape.contains(b.id)) continue;
    const TopoDS_Shape& s = model->shape[b.id];
    if (s.IsNull()) continue;
    nowShape[b.id] = s;
    nowMat[b.id] = matSig(b.mat);
    if (keep.contains(b.id)) {
      Handle(BodyPrs) p = keep.take(b.id);
      if (!ctx->IsDisplayed(p)) ctx->Display(p, styleMode == 2 ? AIS_WireFrame : AIS_Shaded, 0, Standard_False);
      if (selMany.contains(b.id)) ctx->HilightWithColor(p, ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
      else ctx->Unhilight(p, Standard_False);
      bodyAis[b.id] = p;
      continue;
    }
    Handle(BodyPrs) p = new BodyPrs(s);
    p->bodyId = b.id;
    Handle(Prs3d_Drawer) dr = p->Attributes();
    dr->SetDeviationCoefficient(0.0006);
    dr->SetDeviationAngle(8.0 * M_PI / 180.0);
    dr->SetFaceBoundaryDraw(styleMode == 0);
    dr->SetFaceBoundaryAspect(new Prs3d_LineAspect(rgb(0x2a2d35), Aspect_TOL_SOLID, 1.2));
    p->setMat(MatLib::get().find(b.mat));
    if (asmMode) p->SetLocalTransformation(bodyLoc(b.id));
    // NB: must display with a real selection mode; Display(-1) + Activate() later is never pickable (OCCT 7.6)
    static const bool prof = qEnvironmentVariableIsSet("CHANGCAD_PROF");
    QElapsedTimer dt;
    dt.start();
    ctx->Display(p, styleMode == 2 ? AIS_WireFrame : AIS_Shaded, 0, Standard_False);
    if (prof) fprintf(stderr, "PROF display body %d %lld ms\n", b.id, dt.elapsed());
    if (selMany.contains(b.id)) ctx->HilightWithColor(p, ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
    bodyAis[b.id] = p;
  }
  for (auto& a : keep) ctx->Remove(a, false);
  shownShape = nowShape;
  shownMat = nowMat;
  if (asmMode) {
    if (asmT == 0 && explodeK == 0) showJointAxes();
    if (keepManip && cur == Tool::Move && bodyAis.contains(keepManip)) attachManip(keepManip);
    applyModes();
    redraw();
    return;
  }
  int n = model->stopAt < 0 ? model->feats.size() : std::min<int>(model->stopAt, model->feats.size());
  for (int i = 0; i < n; ++i) {
    const Feature& f = model->feats[i];
    if (f.type != FT::Sketch || f.off || !model->sketchEdges.contains(f.id)) continue;
    if (model->usedSketch.contains(f.id) && f.id != focusSketch) continue;
    Handle(AIS_Shape) e = new AIS_Shape(model->sketchEdges[f.id]);
    e->SetColor(rgb(BLUE));
    e->SetWidth(2.2);
    e->SetZLayer(Graphic3d_ZLayerId_Top);
    ctx->Display(e, AIS_WireFrame, -1, Standard_False);
    sketchAis.push_back(e);
    const QVector<TopoDS_Face>& rg = model->regions[f.id];
    for (int k = 0; k < rg.size(); ++k) {
      Handle(AIS_Shape) r = new AIS_Shape(rg[k]);
      r->SetColor(rgb(0x8fb0ff));
      r->SetTransparency(0.6);
      r->Attributes()->SetFaceBoundaryDraw(Standard_False);
      r->Attributes()->ShadingAspect()->Aspect()->SetPolygonOffsets(Aspect_POM_Fill, -1.0f, -6.0f);
      ctx->Display(r, AIS_Shaded, 0, Standard_False);
      sketchAis.push_back(r);
      regionOf[r.get()] = qMakePair(f.id, k);
    }
  }
  applyModes();
  redraw();
}

void Viewer::applyModes() {
  if (ctx.IsNull()) return;
  bool faces = false, edges = false, whole = false, regions = false;
  switch (cur) {
    case Tool::Select:
    case Tool::Paint: whole = true; break;
    case Tool::Rect:
    case Tool::Circle:
    case Tool::Poly:
    case Tool::Line:
    case Tool::Push: faces = regions = true; break;
    case Tool::Revolve: regions = true; break;
    case Tool::Fillet:
    case Tool::Chamfer: edges = faces = true; break;
    case Tool::Shell:
    case Tool::Hole:
    case Tool::Gear:
    case Tool::Brick:
    case Tool::Wall: faces = true; break;
    case Tool::Measure: faces = edges = true; break;
    case Tool::Cut:
    case Tool::Notch:
    case Tool::Drill: break;  // the part first, then its faces (below)
    case Tool::DoorWin:
    case Tool::Section: faces = true; break;
    case Tool::Clad: whole = true; break;
    case Tool::Move:
    case Tool::JFix:
    case Tool::Couple: whole = true; break;
    case Tool::Mate:
    case Tool::JRevolve:
    case Tool::JSlide: faces = edges = true; break;
    case Tool::Rotate: faces = true; break;  // the part by any face; "square to a face" reads the face
    case Tool::Copy:
    case Tool::Mirror:
    case Tool::Column:
    case Tool::TieCol:
    case Tool::Beam:
    case Tool::SteelCol:
    case Tool::SteelBeam:
    case Tool::Weld:
    case Tool::Slab:
    case Tool::Drop:
    case Tool::Curtain:
    case Tool::Glass:
    case Tool::Stair:
    case Tool::Roof:
    case Tool::Spiral:
    case Tool::CutList:
    case Tool::Corner:
    case Tool::Divide:
    case Tool::ProfLib:
    case Tool::Wind:
    case Tool::Reinf:
    case Tool::CutAround:
    case Tool::Angle:
    case Tool::Stretch: whole = true; break;
    case Tool::Arm: faces = true; break;
    case Tool::Plate:
    case Tool::AluProfile:
    case Tool::Panel:
    case Tool::Sheet: faces = true; break;
  }
  // cutting tools: every part gives its faces, the one clicked is the one cut (no light while passing over)
  const bool cutPick = pickFirst();
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
    const Handle(BodyPrs)& a = it.value();
    ctx->Deactivate(a);
    if (cutPick) {
      ctx->Activate(a, AIS_Shape::SelectionMode(TopAbs_FACE));
      continue;
    }
    if (whole) ctx->Activate(a, 0);
    if (faces) ctx->Activate(a, AIS_Shape::SelectionMode(TopAbs_FACE));
    if (edges) ctx->Activate(a, AIS_Shape::SelectionMode(TopAbs_EDGE));
  }
  // passing over a part does not light it up like a picked one: only tools that work on a face / edge / region show it
  const bool hint = (faces || edges || regions) && !cutPick && cur != Tool::Rotate;
  if (ctx->AutomaticHilight() != hint) {
    ctx->ClearDetected(Standard_False);
    ctx->SetAutomaticHilight(hint);
  }
  int nreg = 0;
  for (auto& a : sketchAis) {
    if (!regionOf.contains(a.get())) continue;
    ctx->Deactivate(a);
    if (regions) { ctx->Activate(a, 0); ++nreg; }
  }
  if (qEnvironmentVariableIsSet("CHANGCAD_DEBUG")) qDebug("applyModes tool=%d bodies=%d regions active=%d", int(cur), int(bodyAis.size()), nreg);
}

void Viewer::setSelectedBody(int id) {
  setSelectedBodies(id ? QVector<int>{id} : QVector<int>());
}

void Viewer::setSelectedBodies(const QVector<int>& ids) {
  selMany = ids;
  selBody = ids.isEmpty() ? 0 : ids.last();
  if (ctx.IsNull()) return;
  if (pickFirst()) {
    applyModes();
    sayHint();
  }
  // a piece type picked in a part stays picked only while that part alone is
  if (typeHiBody && !(ids.size() == 1 && ids[0] == typeHiBody)) clearTypeHi();
  const QSet<int> picked(ids.begin(),ids.end());
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
    if (picked.contains(it.key()) && it.key() != typeHiBody) ctx->HilightWithColor(it.value(), ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
    else ctx->Unhilight(it.value(), Standard_False);
  }
  redraw();
}

void Viewer::clearTypeHi() {
  typeHiBody = 0;
  typeHiWhat.clear();
  if (!typeHi.IsNull() && !ctx.IsNull()) ctx->Remove(typeHi, Standard_False);
  typeHi.Nullify();
}

void Viewer::showTypeHi(int body, const QVector<TopoDS_Shape>& shapes) {
  clearTypeHi();
  if (ctx.IsNull() || shapes.isEmpty()) return;
  BRep_Builder bb;
  TopoDS_Compound c;
  bb.MakeCompound(c);
  for (const TopoDS_Shape& s : shapes) bb.Add(c, s);
  typeHi = new AIS_Shape(c);
  typeHi->SetColor(Quantity_Color(1.0, 0.55, 0.05, Quantity_TOC_RGB));
  typeHi->SetDisplayMode(AIS_Shaded);
  typeHi->Attributes()->SetFaceBoundaryDraw(Standard_True);
  typeHi->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(Quantity_Color(0.55, 0.25, 0.0, Quantity_TOC_RGB), Aspect_TOL_SOLID, 1.5));
  ctx->Display(typeHi, AIS_Shaded, -1, Standard_False);
  typeHiBody = body;
  if (bodyAis.contains(body)) ctx->Unhilight(bodyAis[body], Standard_False);
  redraw();
}

QVector<int> Viewer::groupOf(int body) const {
  if (!model) return {body};
  if (selMany.size() > 1 && selMany.contains(body)) {
    QVector<int> all;
    for (int id : selMany)
      for (int k : model->partSet(id))
        if (!all.contains(k)) all.push_back(k);
    return all;
  }
  return model->partSet(body);
}

void Viewer::setComfort(double orbitSpeed, bool smooth) {
  orbitK = std::clamp(orbitSpeed, 0.2, 1.5);
  smoothViews = smooth;
  if (!cube.IsNull()) cube->SetDuration(smooth ? 0.3 : 0.05);
}

bool Viewer::PickPoint(gp_Pnt& p, const Handle(AIS_InteractiveContext)& c, const Handle(V3d_View)& v, const Graphic3d_Vec2i& at, bool stick) {
  if (AIS_ViewController::PickPoint(p, c, v, at, stick)) return true;
  if (!myGL.OrbitRotation.ToStart || v.IsNull()) return false;
  // nothing under the mouse: the middle of the screen, as deep as the middle of what is shown
  const Handle(Graphic3d_Camera)& cam = v->Camera();
  const Bnd_Box b = v->View()->MinMaxValues();
  if (b.IsVoid()) {
    p = cam->Center();
    return true;
  }
  const gp_Pnt mid((b.CornerMin().XYZ() + b.CornerMax().XYZ()) / 2);
  const gp_Vec d(cam->Direction());
  p = cam->Eye().Translated(d * gp_Vec(cam->Eye(), mid).Dot(d));
  return true;
}

void Viewer::handleOrbitRotation(const Handle(V3d_View)& v, const gp_Pnt& p, bool lockZUp) {
  if (myGL.OrbitRotation.ToStart) stopGlide();
  // the drag counted shorter (or longer): the view turns slower (or faster) under the same hand movement
  const Graphic3d_Vec2d to = myGL.OrbitRotation.PointTo, from = myGL.OrbitRotation.PointStart;
  myGL.OrbitRotation.PointTo = from + (to - from) * orbitK;
  AIS_ViewController::handleOrbitRotation(v, p, lockZUp);
  myGL.OrbitRotation.PointTo = to;
}

void Viewer::stopGlide() {
  if (!glide) return;
  QVariantAnimation* a = glide;
  glide = nullptr;
  a->disconnect(this);  // the view stays where the glide had got to
  a->stop();            // and the animation deletes itself
}

void Viewer::glideFrom(const Handle(Graphic3d_Camera)& from) {
  stopGlide();
  static const bool still = qEnvironmentVariableIsSet("CHANGCAD_NO_GLIDE") || QGuiApplication::platformName() == "offscreen";
  if (!smoothViews || still || !isVisible() || from.IsNull()) {
    redraw();
    return;
  }
  Handle(Graphic3d_Camera) to = new Graphic3d_Camera();
  to->Copy(view->Camera());
  view->Camera()->Copy(from);
  const Graphic3d_CameraLerp lerp(from, to);
  QVariantAnimation* a = new QVariantAnimation(this);
  a->setDuration(300);
  a->setEasingCurve(QEasingCurve::InOutCubic);
  a->setStartValue(0.0);
  a->setEndValue(1.0);
  glide = a;
  connect(a, &QVariantAnimation::valueChanged, this, [this, lerp, to](const QVariant& t) {
    if (view.IsNull()) return;
    Handle(Graphic3d_Camera) c = view->Camera();
    if (t.toDouble() >= 1.0) c->Copy(to);
    else lerp.Interpolate(t.toDouble(), c);
    view->ZFitAll();
    redraw();
  });
  connect(a, &QAbstractAnimation::finished, this, [this, a, to] {
    if (glide == a) glide = nullptr;
    if (!view.IsNull()) {
      view->Camera()->Copy(to);
      view->ZFitAll();
    }
    redraw();
  });
  a->start(QAbstractAnimation::DeleteWhenStopped);
}

void Viewer::lookAt(const gp_Pnt& eye, const gp_Pnt& target, double width) {
  if (view.IsNull()) return;
  view->Camera()->SetEyeAndCenter(eye, target);
  const gp_Vec dir(eye, target);
  view->Camera()->SetUp(dir.Magnitude() > 1e-9 && std::abs(dir.Normalized().Z()) > 0.99 ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1));
  view->Camera()->SetScale(width);
  view->ZFitAll();
  view->Redraw();
  update();
}

void Viewer::fitAll(bool smooth) {
  if (view.IsNull()) return;
  Handle(Graphic3d_Camera) from;
  if (smooth) {
    from = new Graphic3d_Camera();
    from->Copy(view->Camera());
  }
  struct Glide {
    Viewer* v;
    Handle(Graphic3d_Camera) from;
    ~Glide() {
      if (!from.IsNull()) v->glideFrom(from);
    }
  } glideOnLeave{this, from};
  if (bodyAis.isEmpty() && sketchAis.isEmpty() && !planAis.isEmpty()) {
    // only a plan: show the main part of the drawing (stray far-away objects left out)
    Bnd_Box b;
    for (const PlanRef& r : model->plans) {
      PlanData* d = r.visible ? model->planData(r.id) : nullptr;
      if (!d || d->bounds.isEmpty()) continue;
      for (const QPointF& c : {d->bounds.topLeft(), d->bounds.topRight(), d->bounds.bottomLeft(), d->bounds.bottomRight()}) b.Add(model->planToWorld(r, c));
    }
    if (!b.IsVoid()) {
      view->FitAll(b, 0.05, Standard_False);
      view->ZFitAll();
      redraw();
      return;
    }
  }
  if (bodyAis.isEmpty() && sketchAis.isEmpty()) {
    double e = gridStep * 8;
    Bnd_Box b;
    b.Update(-e, -e, 0, e, e, e * 0.5);
    view->FitAll(b, 0.05, Standard_False);
  } else {
    view->FitAll(0.22, Standard_False);
  }
  view->ZFitAll();
  redraw();
}

void Viewer::setViewDir(int which) {
  if (view.IsNull()) return;
  static const V3d_TypeOfOrientation o[] = {V3d_XposYnegZpos, V3d_Zpos, V3d_Yneg, V3d_Xpos, V3d_Xneg, V3d_Ypos};
  stopGlide();
  Handle(Graphic3d_Camera) from = new Graphic3d_Camera();
  from->Copy(view->Camera());
  view->SetProj(o[std::clamp(which, 0, 5)]);
  fitAll(false);
  glideFrom(from);
}

void Viewer::setStyle(int s) {
  styleMode = s;
  refresh();
}

void Viewer::setProjection(bool persp) {
  if (view.IsNull()) return;
  stopGlide();
  view->Camera()->SetProjectionType(persp ? Graphic3d_Camera::Projection_Perspective : Graphic3d_Camera::Projection_Orthographic);
  fitAll(false);
}

void Viewer::setSectionCut(int axis, double ratio) {
  clipAxis = axis;
  clipRatio = std::clamp(ratio, 0.0, 1.0);
  if (view.IsNull()) return;
  if (clipAxis == 0) {
    if (!clipPlane.IsNull()) {
      view->RemoveClipPlane(clipPlane);
      clipPlane.Nullify();
    }
    clipFlip = false;
    redraw();
    return;
  }
  // the cut's normal points to the side that is kept; the slider runs it across the parts
  const gp_Dir n = clipAxis == 1 ? gp_Dir(0, 0, -1) : clipAxis == 2 ? gp_Dir(-1, 0, 0) : clipAxis == 3 ? gp_Dir(0, -1, 0) : secPln.Axis().Direction();
  double d0 = 0, d1 = 0;
  gp_Pnt c;
  if (!sectionRange(n, d0, d1, &c)) {
    d0 = -100;
    d1 = 100;
  }
  const double d = d0 + (d1 - d0) * clipRatio;
  const gp_Pnt o = c.Translated(gp_Vec(n) * (d - gp_Vec(c.XYZ()).Dot(gp_Vec(n))));
  gp_Pln pln(o, clipFlip ? n.Reversed() : n);
  if (clipAxis == 4) secPln = gp_Pln(o, n);
  if (clipPlane.IsNull()) {
    clipPlane = new Graphic3d_ClipPlane(pln);
    clipPlane->SetCapping(Standard_True);
    clipPlane->SetOn(Standard_True);
    view->AddClipPlane(clipPlane);
  } else {
    clipPlane->SetEquation(pln);
    clipPlane->SetOn(Standard_True);
  }
  redraw();
}

// how far the shown parts reach along a direction (and their middle and size), for placing a cut
bool Viewer::sectionRange(const gp_Dir& n, double& d0, double& d1, gp_Pnt* centre, double* size) const {
  Bnd_Box bb;
  if (model) {
    for (const Body& b : model->bodies)
      if (model->bodyShown(b) && model->shape.contains(b.id) && !model->shape[b.id].IsNull()) BRepBndLib::Add(model->placedShape(b.id), bb);
  }
  if (bb.IsVoid()) {
    if (centre) *centre = gp_Pnt(0, 0, 0);
    if (size) *size = 2000;
    return false;
  }
  double x0, y0, z0, x1, y1, z1;
  bb.Get(x0, y0, z0, x1, y1, z1);
  d0 = 1e300;
  d1 = -1e300;
  for (int i = 0; i < 8; ++i) {
    const gp_Pnt p(i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0);
    const double d = gp_Vec(p.XYZ()).Dot(gp_Vec(n));
    d0 = std::min(d0, d);
    d1 = std::max(d1, d);
  }
  if (centre) *centre = gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
  if (size) *size = std::max(1000.0, gp_Pnt(x0, y0, z0).Distance(gp_Pnt(x1, y1, z1)));
  if (d1 - d0 < 1) {
    d0 -= 50;
    d1 += 50;
  }
  return true;
}

void Viewer::flipSection() {
  if (clipAxis == 0) return;
  clipFlip = !clipFlip;
  setSectionCut(clipAxis, clipRatio);
}

// the section tool's cut: any plane, keeping the side away from the eye (so you look into the cut)
void Viewer::setCustomSection(const gp_Pln& pln, bool awayFromEye) {
  gp_Dir n = pln.Axis().Direction();
  if (awayFromEye && !view.IsNull()) {
    const gp_Pnt eye = view->Camera()->Eye();
    if (gp_Vec(pln.Location(), eye).Dot(gp_Vec(n)) > 0) n.Reverse();
  }
  secPln = gp_Pln(pln.Location(), n);
  clipFlip = false;
  double d0 = 0, d1 = 0;
  double r = 0.5;
  if (sectionRange(n, d0, d1)) r = (gp_Vec(pln.Location().XYZ()).Dot(gp_Vec(n)) - d0) / (d1 - d0);
  // a cut outside the parts would hide nothing or everything: keep it just inside
  r = std::clamp(r, 0.0, 1.0);
  clipAxis = 4;
  clipRatio = r;
  // put the plane through the clicked point exactly (the ratio only matters for the slider)
  if (clipPlane.IsNull()) {
    clipPlane = new Graphic3d_ClipPlane(secPln);
    clipPlane->SetCapping(Standard_True);
    clipPlane->SetOn(Standard_True);
    if (!view.IsNull()) view->AddClipPlane(clipPlane);
  } else {
    clipPlane->SetEquation(secPln);
    clipPlane->SetOn(Standard_True);
  }
  redraw();
  emit sectionChanged(4, int(std::lround(r * 100)));
}

void Viewer::set2DMode(bool on) {
  mode2D = on;
  if (view.IsNull()) return;
  stopGlide();
  Handle(Graphic3d_Camera) from = new Graphic3d_Camera();
  from->Copy(view->Camera());
  if (on) {
    view->Camera()->SetProjectionType(Graphic3d_Camera::Projection_Orthographic);
    from->SetProjectionType(Graphic3d_Camera::Projection_Orthographic);
    view->SetProj(V3d_Zpos);
  } else {
    view->SetProj(V3d_XposYnegZpos);
  }
  fitAll(false);
  glideFrom(from);
}

bool Viewer::grab(QImage& out, int w, int h) {
  if (view.IsNull()) return false;
  if (glide) glide->setCurrentTime(glide->duration());  // a picture of where the view is going, not half way
  Image_PixMap pm;
  V3d_ImageDumpOptions opt;
  opt.Width = w;
  opt.Height = h;
  opt.BufferType = Graphic3d_BT_RGB;
  opt.ToAdjustAspect = Standard_True;
  if (!view->ToPixMap(pm, opt)) return false;
  QImage img(int(pm.Width()), int(pm.Height()), QImage::Format_RGB888);
  for (int y = 0; y < img.height(); ++y) memcpy(img.scanLine(y), pm.Row(y), size_t(img.width()) * 3);
  out = img;
  return true;
}

// ---------------------------------------------------------------- geometry helpers
bool Viewer::ray(const QPoint& pos, gp_Pnt& o, gp_Dir& d) const {
  if (view.IsNull()) return false;
  QPoint p = dev(pos);
  Standard_Real X, Y, Z, Vx, Vy, Vz;
  view->ConvertWithProj(p.x(), p.y(), X, Y, Z, Vx, Vy, Vz);
  gp_Vec v(Vx, Vy, Vz);
  if (v.Magnitude() < 1e-12) return false;
  o = gp_Pnt(X, Y, Z);
  d = gp_Dir(v);
  return true;
}

bool Viewer::rayPlane(const QPoint& pos, const Plane3& pl, gp_Pnt& out) const {
  gp_Pnt o;
  gp_Dir d;
  if (!ray(pos, o, d)) return false;
  double den = gp_Vec(pl.n).Dot(gp_Vec(d));
  if (std::abs(den) < 1e-9) return false;
  double t = gp_Vec(pl.n).Dot(gp_Vec(o, pl.o)) / den;
  out = o.Translated(gp_Vec(d) * t);
  return true;
}

Plane3 Viewer::defaultPlane() const {
  Plane3 p;
  if (view.IsNull()) return p;
  gp_Dir dir = view->Camera()->Direction();
  double ax = std::abs(dir.X()), ay = std::abs(dir.Y()), az = std::abs(dir.Z());
  if (az >= ax * 0.6 && az >= ay * 0.6) {
    p.o = gp_Pnt(0, 0, drawBase());  // the ground at the drawing level
    return p;
  }
  if (ay >= ax) {
    bool fromFront = dir.Y() > 0;  // camera looks towards +Y => sees the front (-Y) side
    p.n = fromFront ? gp_Dir(0, -1, 0) : gp_Dir(0, 1, 0);
    p.x = fromFront ? gp_Dir(1, 0, 0) : gp_Dir(-1, 0, 0);
  } else {
    bool fromRight = dir.X() < 0;
    p.n = fromRight ? gp_Dir(1, 0, 0) : gp_Dir(-1, 0, 0);
    p.x = fromRight ? gp_Dir(0, 1, 0) : gp_Dir(0, -1, 0);
  }
  return p;
}

QPointF Viewer::snap(QPointF p) const {
  const double st = gridSnap();
  if (st <= 0) return p;
  return QPointF(std::round(p.x() / st) * st, std::round(p.y() / st) * st);
}

Viewer::Hit Viewer::hitTest(const QPoint& pos) {
  Hit h;
  if (ctx.IsNull()) return h;
  QPoint d = dev(pos);
  ctx->MoveTo(d.x(), d.y(), view, Standard_False);
  if (qEnvironmentVariableIsSet("CHANGCAD_DEBUG")) qDebug("moveTo %d,%d picked=%d", d.x(), d.y(), ctx->MainSelector()->NbPicked());
  if (!ctx->HasDetected()) return h;
  h.owner = ctx->DetectedOwner();
  if (!Handle(AIS_ViewCubeOwner)::DownCast(h.owner).IsNull()) {
    h.k = Hit::Cube;
    return h;
  }
  if (!Handle(AIS_ManipulatorOwner)::DownCast(h.owner).IsNull()) {
    h.k = Hit::Manip;
    return h;
  }
  Handle(AIS_InteractiveObject) obj = ctx->DetectedInteractive();
  if (ctx->MainSelector()->NbPicked() > 0) {
    h.p = ctx->MainSelector()->PickedPoint(1);
    h.hasP = true;
  }
  if (regionOf.contains(obj.get())) {
    auto r = regionOf[obj.get()];
    h.k = Hit::Region;
    h.sketch = r.first;
    h.region = r.second;
    h.face = model->regions[r.first][r.second];
    return h;
  }
  Handle(BodyPrs) bp = Handle(BodyPrs)::DownCast(obj);
  if (bp.IsNull()) return h;
  h.body = bp->bodyId;
  h.k = Hit::Body;
  if (ctx->HasDetectedShape()) {
    TopoDS_Shape s = ctx->DetectedShape();
    if (asmMode) s = toAsm(h.body, s);  // faces and edges in assembly coordinates
    if (s.ShapeType() == TopAbs_FACE) {
      h.k = Hit::Face;
      h.face = TopoDS::Face(s);
    } else if (s.ShapeType() == TopAbs_EDGE) {
      h.k = Hit::Edge;
      h.edge = TopoDS::Edge(s);
    }
  }
  return h;
}

// ---------------------------------------------------------------- fab marks on the pieces
void Viewer::setMarkLabels(const QVector<QPair<gp_Pnt, QString>>& labels) {
  if (ctx.IsNull()) return;
  for (const auto& o : markObjs) ctx->Remove(o, Standard_False);
  markObjs.clear();
  for (const auto& l : labels) {
    Handle(AIS_TextLabel) t = new AIS_TextLabel();
    t->SetText(TCollection_ExtendedString(l.second.toUtf8().constData(), Standard_True));
    t->SetPosition(l.first);
    t->SetHeight(15);
    t->SetColor(Quantity_Color(0.05, 0.12, 0.45, Quantity_TOC_RGB));
    t->SetHJustification(Graphic3d_HTA_CENTER);
    t->SetVJustification(Graphic3d_VTA_CENTER);
    t->Attributes()->TextAspect()->Aspect()->SetDisplayType(Aspect_TODT_SUBTITLE);
    t->Attributes()->TextAspect()->Aspect()->SetColorSubTitle(Quantity_Color(1.0, 0.97, 0.75, Quantity_TOC_RGB));
    t->SetZLayer(Graphic3d_ZLayerId_Topmost);
    ctx->Display(t, 0, -1, Standard_False);
    markObjs.push_back(t);
  }
  redraw(false);
}

// ---------------------------------------------------------------- previews
void Viewer::showPreview(const TopoDS_Shape& s, bool solid, const Quantity_Color& c) {
  if (ctx.IsNull()) return;
  if (preview.IsNull()) {
    preview = new AIS_Shape(s);
  } else {
    preview->SetShape(s);
  }
  preview->SetColor(c);
  if (solid) {
    preview->SetTransparency(0.45);
    preview->Attributes()->SetFaceBoundaryDraw(Standard_True);
    preview->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(c, Aspect_TOL_SOLID, 1.5));
  } else {
    preview->SetWidth(2.5);
  }
  preview->SetZLayer(solid ? liveLayer : liveTopLayer);
  if (ctx->IsDisplayed(preview)) {
    ctx->SetDisplayMode(preview, solid ? AIS_Shaded : AIS_WireFrame, Standard_False);
    ctx->Redisplay(preview, Standard_False);
  } else {
    ctx->Display(preview, solid ? AIS_Shaded : AIS_WireFrame, -1, Standard_False);
  }
}

void Viewer::clearPreview() {
  if (!ctx.IsNull()) {
    if (!preview.IsNull()) ctx->Remove(preview, Standard_False);
    if (!preview2.IsNull()) ctx->Remove(preview2, Standard_False);
  }
  preview.Nullify();
  preview2.Nullify();
}

void Viewer::showPicks() {
  if (ctx.IsNull()) return;
  needFull = true;
  clearPicks();
  if (pickEdges.isEmpty() && pickFaces.isEmpty()) return;
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (auto& e : pickEdges) b.Add(c, e);
  for (auto& f : pickFaces) b.Add(c, f);
  pickAis = new AIS_Shape(c);
  pickAis->SetColor(rgb(ORANGE));
  pickAis->SetWidth(4);
  pickAis->SetTransparency(0.35);
  pickAis->SetZLayer(Graphic3d_ZLayerId_Top);
  ctx->Display(pickAis, AIS_Shaded, -1, Standard_False);
}

void Viewer::clearPicks() {
  if (!pickAis.IsNull()) needFull = true;
  if (!ctx.IsNull() && !pickAis.IsNull()) ctx->Remove(pickAis, Standard_False);
  pickAis.Nullify();
}

SkShape Viewer::currentShape() const {
  SkShape s;
  const Tool t = cur == Tool::Cut ? (cutRound() ? Tool::Circle : Tool::Rect) : cur;
  if (t == Tool::Rect) {
    s.t = "rect";
    s.v[0] = a0.x();
    s.v[1] = a0.y();
    s.v[2] = a1.x() - a0.x();
    s.v[3] = a1.y() - a0.y();
  } else if (t == Tool::Circle) {
    s.t = "circle";
    s.v[0] = a0.x();
    s.v[1] = a0.y();
    s.v[2] = QLineF(a0, a1).length();
  } else if (cur == Tool::Poly) {
    s.t = "poly";
    s.v[0] = a0.x();
    s.v[1] = a0.y();
    s.v[2] = QLineF(a0, a1).length();
    s.v[3] = vPolyN;
    s.v[4] = std::atan2(a1.y() - a0.y(), a1.x() - a0.x());
  }
  return s;
}

// ---------------------------------------------------------------- tools
void Viewer::setTool(Tool t) {
  cancel();
  cur = t;
  mvCopy = false;
  if (!asmMode && (t == Tool::Move || t == Tool::Copy)) {
    dragBody = selBody;
    mvStage = selBody ? 1 : 0;
  }
  if (!asmMode && (t == Tool::Rotate || t == Tool::Mirror)) {
    dragBody = selBody;
    rtStage = selBody ? 1 : 0;
    rtAxis = std::clamp(int(std::lround(tp.value("rot.axis", 5))), 0, 5);
    mvCopy = t == Tool::Mirror && tp.value("mir.del") < 0.5;  // a mirror keeps the original unless asked
  }
  if (asmMode) {
    if (t == Tool::Move && selBody && bodyAis.contains(selBody)) attachManip(selBody);
    else if (t != Tool::Move) detachManip();
  }
  applyModes();
  setCursor(t == Tool::Select ? Qt::ArrowCursor : Qt::CrossCursor);
  sayHint();
  redraw(false);
}

QString Viewer::toolHint() const {
  if (pickFirst() && stage == 0) {
    const QString verb = cur == Tool::Notch ? "บาก" : cur == Tool::Drill ? "เจาะรู" : "ตัด";
    if (selMany.isEmpty())
      return QString("ขั้นที่ 1: คลิกเลือกชิ้นที่จะ%1 (หรือเลือกชิ้นด้วยเครื่องมือเลือกก่อน แล้วกดคำสั่งนี้) · Ctrl+คลิก เลือกหลายชิ้น").arg(verb);
    if (selMany.size() > 1 && cur == Tool::Cut)
      return QString("เลือกไว้ %1 ชิ้น: คลิกบนหน้าของชิ้นที่เลือกเพื่อเริ่มตัด ตัดทะลุทุกชิ้นที่เลือก · คลิกที่ว่าง = เลือกใหม่").arg(selMany.size());
    if (cur == Tool::Cut)
      return QString("ขั้นที่ 2: คลิกบนหน้าของชิ้นที่เลือก แล้ววาดช่องที่จะตัด (โดนเฉพาะชิ้นที่เลือก แม้มีชิ้นอื่นบังอยู่) · คลิกที่ว่าง = เลือกชิ้นใหม่");
  }
  switch (cur) {
    case Tool::Select:
      if (asmMode) return "คลิกชิ้นงานเพื่อเลือก · Shift + กดล้อเมาส์ลาก = หมุนมุมมอง · กดล้อลาก = เลื่อน · หมุนล้อ = ซูม";
      return "คลิกชิ้นงานเพื่อเลือก · Ctrl+คลิก เพิ่ม · Shift+คลิก เอาออก · Alt+คลิก เลือกชิ้นเดียว · ลากกรอบ ซ้าย→ขวา = เลือกที่อยู่ในกรอบ, ขวา→ซ้าย = เลือกที่โดน · "
             "ลากชิ้นงาน = ย้าย (Ctrl ค้าง = คัดลอก) · คลิกขวา = เมนูลบทั้งเลเยอร์/แบบเดียวกัน · Shift + กดล้อเมาส์ลาก = หมุนมุมมอง · กดล้อลาก = เลื่อน";
    case Tool::Rect: return "คลิกบนพื้นหรือบนหน้าชิ้นงานเป็นมุมแรก แล้วคลิกมุมตรงข้าม · พิมพ์ 80,60 แล้ว Enter ได้ขนาดเป๊ะ";
    case Tool::Circle: return "คลิกจุดศูนย์กลางแล้วลากออก · พิมพ์เส้นผ่านศูนย์กลาง แล้ว Enter";
    case Tool::Poly: return QString("คลิกจุดศูนย์กลางแล้วลากออก · พิมพ์ 20,6 = รัศมี 20 หกเหลี่ยม (ตอนนี้ %1 เหลี่ยม)").arg(vPolyN);
    case Tool::Line: return "คลิกทีละจุด กลับมาคลิกจุดแรกเพื่อปิดรูป หรือกด Enter · พิมพ์ความยาวแล้ว Enter ได้";
    case Tool::Push: return "คลิกพื้นที่ภาพร่างหรือหน้าเรียบของชิ้นงาน แล้วลาก ขึ้น = เพิ่มเนื้อ ลง = เจาะ · หรือคลิกแล้วพิมพ์ระยะ Enter";
    case Tool::Revolve: return "วาดครึ่งหน้าตัดไว้ด้านขวาของแกน แล้วคลิกพื้นที่ภาพร่าง ระบบหมุนรอบขอบซ้าย 360° ให้ · เปลี่ยนแกนและมุมได้ในแผงค่า";
    case Tool::Fillet: return QString("คลิกขอบทีละเส้น หรือคลิกหน้าเพื่อเลือกขอบรอบหน้านั้น แล้วพิมพ์รัศมี กด Enter (ตอนนี้ R%1)").arg(fmt(vFillet));
    case Tool::Chamfer: return QString("คลิกขอบที่จะลบเหลี่ยม แล้วพิมพ์ระยะ กด Enter (ตอนนี้ %1 มม.)").arg(fmt(vChamfer));
    case Tool::Shell: return QString("คลิกหน้าที่จะเปิดออก แล้วพิมพ์ความหนาผนัง กด Enter (ตอนนี้ %1 มม.)").arg(fmt(vShell));
    case Tool::Cut:
      if (cutLine())
        return stage == 0 ? (cutAxis() > 0 ? "ตัดตั้งฉากแกน: คลิกชิ้นที่จะตัด ใกล้ขอบที่จะวัดระยะ" : "ตัดแนวเส้น: คลิกจุดแรกบนหน้าของชิ้นที่จะตัด (จับจุดได้) · ตัดเฉพาะชิ้นที่คลิก")
               : stage == 3 ? "เลื่อนเมาส์ไปใกล้ขอบที่จะวัด (ส่วนสีแดงถูกตัดทิ้ง) แล้วคลิก · พิมพ์ระยะจากขอบแล้ว Enter ได้ · Esc ยกเลิก"
               : stage == 1 ? "คลิกจุดที่สองของเส้นตัด หรือพิมพ์มุม เช่น 30 แล้ว Enter (ได้ทุกองศา) · Esc ยกเลิก"
                            : "คลิกด้านที่จะตัดทิ้ง (ส่วนสีแดง) · Esc ยกเลิก";
      return stage == 1 ? (cutRound() ? "คลิกขอบรู หรือพิมพ์เส้นผ่านศูนย์กลาง Enter · Esc ยกเลิก"
                                      : "คลิกมุมตรงข้าม หรือพิมพ์ กว้าง,สูง เช่น 1200,1500 Enter · Esc ยกเลิก")
                        : (cutRound() ? "คลิกหน้าของชิ้นที่จะเจาะ ตรงจุดศูนย์กลางรู (จับจุดได้) · เจาะเฉพาะชิ้นที่คลิก · Ctrl+คลิก = เลือกหลายชิ้นเจาะทะลุพร้อมกัน"
                                      : "คลิกหน้าของชิ้นที่จะตัด ที่มุมแรกของช่อง (จับจุดได้) · ตัดเฉพาะชิ้นที่คลิก · Ctrl+คลิก = เลือกหลายชิ้นตัดทะลุพร้อมกัน");
    case Tool::Hole: return QString("คลิกบนหน้าชิ้นงานตรงจุดที่จะเจาะ ได้รูทะลุ Ø%1 · พิมพ์ขนาดใหม่ก่อนคลิกได้").arg(fmt(vHole));
    case Tool::Gear: return "คลิกบนพื้นหรือหน้าชิ้นงานเพื่อวางเฟือง แล้วแก้จำนวนฟัน โมดูล ความหนาในแผงค่า";
    case Tool::Brick: return "คลิกเพื่อวางตัวต่อ 2×4 แล้วปรับจำนวนปุ่มได้ในแผงค่า";
    case Tool::Wall: return QString("คลิกจุดต่อกันเป็นแนวผนัง กด Enter หรือดับเบิลคลิกเพื่อจบ · หนา %1 สูง %2 มม.").arg(fmt(vWallTh), fmt(vWallH));
    case Tool::Paint: return "เลือกวัสดุจากแผงขวา แล้วคลิกชิ้นงานที่จะใส่";
    case Tool::Measure: return "คลิกจุดแรก คลิกจุดที่สอง (สแนปมุม กึ่งกลาง ศูนย์กลาง ทั้งชิ้นงานและแปลน) แล้วเลื่อนวางเส้นบอกขนาดแล้วคลิก · Esc = ไม่เก็บ";
    case Tool::Move:
      if (!asmMode) return toolHintBuild();
      return "คลิกชิ้นงาน แล้วลากลูกศรเพื่อเลื่อน หรือลากวงแหวนเพื่อหมุน · ชิ้นที่ยึดติดอยู่จะไปด้วย";
    case Tool::Mate: return "คลิกหน้าของชิ้นที่จะย้าย แล้วคลิกหน้าของชิ้นที่จะไปประกบ · หน้าเรียบคู่หน้าเรียบ = แปะชิด · หน้ากลมคู่หน้ากลม = สวมแกนเดียวกัน";
    case Tool::JRevolve: return "คลิกหน้ากลม ขอบวงกลม หรือหน้าเรียบของชิ้นงาน เพื่อให้ชิ้นนั้นหมุนรอบแกนนั้น · คลิกขอบตรงได้แกนแบบบานพับ";
    case Tool::JSlide: return "คลิกหน้าเรียบ (เลื่อนตั้งฉากกับหน้า) หรือขอบตรง / หน้ากลม (เลื่อนตามแนว) ของชิ้นที่จะเลื่อน";
    case Tool::JFix: return "คลิกชิ้นที่จะยึด แล้วคลิกชิ้นที่ให้มันติดไปด้วย (เช่น เฟืองติดเพลา)";
    case Tool::Couple: return "คลิกชิ้นที่ขับ แล้วคลิกชิ้นที่หมุนตาม (ต้องมีข้อต่อทั้งคู่) · เฟืองคิดอัตราทดจากจำนวนฟันให้ · เฟืองกับเฟืองสะพาน = แร็คแอนด์พิเนียน";
    default: return toolHintBuild();
  }
  return QString();
}

void Viewer::sayHint() {
  static const char* names[] = {"เลือก", "สี่เหลี่ยม", "วงกลม", "หลายเหลี่ยม", "เส้น", "ดึง / ดัน", "กลึง", "ลบมุมมน",
                                "ลบเหลี่ยม", "เปลือกบาง", "รูเจาะ", "เฟือง", "ตัวต่อ", "ผนัง", "ใส่วัสดุ", "วัดระยะ",
                                "ย้าย / หมุน", "ประกบ", "ข้อต่อหมุน", "ข้อต่อเลื่อน", "ยึดติด", "ขบกัน",
                                "คัดลอก", "เสา", "คาน", "เสาเหล็ก", "คานเหล็ก", "แผ่นเหล็ก + น็อต", "ตัดชนเชื่อม", "พื้น",
                                "ดรอปพื้น", "โปรไฟล์อลูมิเนียม", "ผนังกระจก (Curtain wall)", "กระจก", "แผ่นคอมโพสิต", "แผ่นชีทอลูมิเนียม",
                                "หมุน", "สะท้อน (Mirror)", "เสาเอ็น", "ตัดเจาะ",
                                "บันได", "บันไดวน", "ชุดประตูหน้าต่าง", "หุ้มคอมโพสิต", "บากอลูมิเนียม", "เจาะรูอลูมิเนียม", "รายการตัด",
                                "ต่อมุมอลูมิเนียม", "แบ่งช่องกรอบ", "คลังหน้าตัด", "ตรวจแรงลม", "ยืด/หดชิ้นงาน", "ตัด Section", "หลังคาโครงเหล็ก",
                                "เหล็กเสริม", "ขาเหล็กยึดผนัง", "ตัดหลบ", "เหล็กฉาก"};
  static_assert(sizeof(names) / sizeof(names[0]) == int(Tool::Angle) + 1, "a name for every tool");
  emit hint(QString::fromUtf8(names[int(cur)]), toolHint());
}

void Viewer::cancel() {
  if (dragOn || mvStage == 2 || !ghosts.isEmpty()) endMovePreview();
  boxOn = false;
  if (!boxBand.IsNull()) {
    ctx->Remove(boxBand, Standard_False);
    boxBand.Nullify();
  }
  pendingPick = 0;
  if (mvStage == 2 && mvCopy) {
    mvCopy = false;
    emit hint(QString::fromUtf8("ย้าย"), toolHint());
  }
  dragArmed = dragOn = false;
  if (mvStage == 2) mvStage = 1;
  if (rtStage >= 2) rtStage = 1;
  rtOk = false;
  bpath.clear();
  if (planMoveId) {
    planMoveId = planMoveStage = 0;
    planMoveTrsf = gp_Trsf();
    snapOnlyPlan = snapSkipPlan = 0;
    showPlans();
  }
  weldFirst = 0;
  strBody = 0;
  strEnd = -1;
  secStage = 0;
  cwFid = 0;
  cwSelF = 0;
  dropBody = 0;
  lockAxis = shiftAxis = -1;
  clearSnap();
  stage = 0;
  asmFirst = 0;
  asmFirstShape.Nullify();
  path.clear();
  pushActive = pushDragging = false;
  pickEdges.clear();
  pickFaces.clear();
  measure.clear();
  clearPreview();
  clearPicks();
  setStatus(QString());
  redraw(false);
}

static bool coplanar(const Plane3& a, const Plane3& b) {
  return a.n.Dot(b.n) > 1 - 1e-9 && std::abs(gp_Vec(a.n).Dot(gp_Vec(a.o, b.o))) < 1e-6;
}

void Viewer::mousePressEvent(QMouseEvent* e) {
  setFocus();
  if (e->button() == Qt::MiddleButton) stopGlide();  // the hand takes over the view
  ctrlTap = false;
  QPoint pos = e->position().toPoint();
  pressPos = pos;
  QPoint d = dev(pos);
  Aspect_VKeyFlags fl = qtMods(e->modifiers());
  if (mode2D) fl &= ~Aspect_VKeyFlags_SHIFT;
  if (e->button() != Qt::LeftButton) {
    if (e->button() == Qt::RightButton) {
      rightDown = true;
      rightFrom = pos;
    }
    UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
    return;
  }
  if (!model || ctx.IsNull()) return;
  if (planMoveId) {
    planMovePress(pos);
    return;
  }
  Hit h = hitTest(pos);
  if (qEnvironmentVariableIsSet("CHANGCAD_DEBUG")) qDebug("press tool=%d hit=%d body=%d sketch=%d hasP=%d", int(cur), int(h.k), h.body, h.sketch, int(h.hasP));
  if (h.k == Hit::Cube) {
    cube->HandleClick(Handle(AIS_ViewCubeOwner)::DownCast(h.owner));
    update();
    return;
  }
  if (asmMode) {
    if (!asmPress(h, d)) {
      // empty space: a click there clears the selection (turn the view with Shift + wheel button)
      leftOrbit = true;
    }
    redraw(false);
    return;
  }
  // cutting tools work on a part chosen first: the part selected before the command, or the first part clicked
  // after it (that click only chooses it). Then only that part is cut, wherever it is clicked, even behind another
  // part. Ctrl / Shift + click adds / takes away parts (cut through together); a click on empty space chooses again.
  if (pickFirst() && stage == 0) {
    const QString verb = cur == Tool::Notch ? "บาก" : cur == Tool::Drill ? "เจาะรู" : "ตัด";
    const bool gather = e->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier);
    if (gather) {
      if (h.body) emit pickMany({h.body}, e->modifiers() & Qt::ShiftModifier ? 2 : 1);
      setStatus(QString("เลือกไว้ %1 ชิ้น · คลิกบนหน้าของชิ้นที่เลือกเพื่อเริ่ม%2").arg(selMany.size()).arg(verb));
      redraw(false);
      return;
    }
    if (selMany.isEmpty()) {
      if (!h.body) {
        setStatus("คลิกเลือกชิ้นที่จะ" + verb + "ก่อน");
        return;
      }
      emit pickMany({h.body}, 0);
      setStatus(QString("เลือกชิ้นที่จะ%1แล้ว · คลิกบนหน้าของชิ้นนี้เพื่อเริ่ม%1 (โดนเฉพาะชิ้นนี้) · คลิกที่ว่าง = เลือกชิ้นใหม่").arg(verb));
      redraw(false);
      return;
    }
    if (!h.body || !selMany.contains(h.body)) {
      Hit t;
      if (!faceOn(selMany, pos, t)) {
        if (!h.body) {
          emit pickMany({}, 0);
          setStatus("ยกเลิกชิ้นที่เลือก · คลิกเลือกชิ้นที่จะ" + verb);
          redraw(false);
          return;
        }
        setStatus(QString("คลิกบนหน้าของชิ้นที่เลือกไว้ (%1 เฉพาะชิ้นนั้น) · คลิกที่ว่างเพื่อเลือกชิ้นใหม่").arg(verb));
        return;
      }
      h = t;  // the chosen part's face under the mouse, behind whatever is in front of it
    }
  }
  if (buildTool()) {
    if (!buildPress(h, pos)) {
      // empty space: a click there clears the selection (turn the view with Shift + wheel button)
      leftOrbit = true;
    }
    redraw(false);
    return;
  }

  auto pickPlane = [&](Plane3& pl, int& host, gp_Pnt& p) -> bool {
    host = 0;
    if (h.k == Hit::Face && Model::facePlane(h.face, pl)) {
      host = h.body;
      if (!h.hasP && !rayPlane(pos, pl, p)) return false;
      if (h.hasP) p = h.p;
    } else if (h.k == Hit::Region) {
      const Feature* sk = model->feat(h.sketch);
      pl = sk->pl;
      host = sk->host;
      if (!rayPlane(pos, pl, p)) return false;
    } else {
      pl = defaultPlane();
      // a corner / end / middle of a part at another height: the drawing goes through that point
      if (followSnapZ()) {
        SnapPt s = snapAt(pos, &pl, nullptr);
        if (realSnap(s)) pl.o = s.p;
      }
      if (!rayPlane(pos, pl, p)) return false;
    }
    // continue drawing into the last unused sketch when it lies on the same plane
    if (!model->feats.isEmpty()) {
      const Feature& last = model->feats.last();
      if (last.type == FT::Sketch && !model->usedSketch.contains(last.id) && coplanar(last.pl, pl)) pl = last.pl;
    }
    return true;
  };

  switch (cur) {
    case Tool::Select:
      if (h.k == Hit::Body || h.k == Hit::Face || h.k == Hit::Edge) {
        const int b = h.body;
        gp_Pnt hp = h.p;
        bool hasP = h.hasP;
        // Ctrl / Shift click adds or removes the part; a plain click on one of several picked parts keeps
        // them all (to drag them together) until the button comes up without a drag
        pendingPick = 0;
        if (e->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) {
          pendingPick = b;
          pendingMods = e->modifiers();
        } else if (selMany.size() > 1 && selMany.contains(b)) {
          pendingPick = b;
          pendingMods = Qt::NoModifier;
        } else {
          // a stick wall: the transom (or a window in a cell) under the click is picked too, for its own panel section
          cwSelF = 0, cwBrkK = -1, cwSelVent = false, cwSelPane = false, cwSelUp = false;
          if (hasP)
            for (const Feature& cf : model->feats)
              if (cf.type == FT::Curtain && !cf.off && (cf.body == b || cf.body2 == b || cf.body3 == b)) {
                double cs = 0, cz = 0;
                int sd = -1, bay = -1;
                Build::CwCut cut, top;
                if (!Build::curtainPoint(cf, hp, cs, cz)) break;
                // the glass clicked: that one pane (Delete takes only it out)
                if (b == cf.body2 && Build::curtainCellAt(cf, *model, cs, cz, sd, bay, cut, top) &&
                    !Build::curtainLayout(cf, *model).ventAt(sd, bay, cut.org)) {
                  cwSelF = cf.id, cwSelSide = sd, cwSelBay = bay, cwSelOrg = cut.org, cwSelPane = true, cwSelUp = false;
                  break;
                }
                // where a stretched upright runs through a transom the upright is what is there
                if (b == cf.body && Build::curtainUprightCells(cf, *model, cs, cz) > 1) cwSelF = cf.id, cwSelUp = true, cwUpS = cs, cwUpZ = cz, cwSelSide = -1;
                else if (Build::curtainTransomAt(cf, *model, cs, cz, sd, bay, cut)) cwSelF = cf.id, cwSelSide = sd, cwSelBay = bay, cwSelOrg = cut.org;
                else if (b == cf.body && [&] {
                           // a mullion / short upright: Delete takes it out (the cells either side become one)
                           Feature probe = cf;
                           QString w;
                           return Build::curtainRemoveUpright(probe, *model, cs, cz, &w) || !w.isEmpty();
                         }())
                  cwSelF = cf.id, cwSelUp = true, cwUpS = cs, cwUpZ = cz, cwSelSide = -1;
                else if (Build::curtainCellAt(cf, *model, cs, cz, sd, bay, cut, top) && Build::curtainLayout(cf, *model).ventAt(sd, bay, cut.org))
                  cwSelF = cf.id, cwSelSide = sd, cwSelBay = bay, cwSelOrg = cut.org, cwSelVent = true;
                break;
              }
          showCwSel();
          emit pickMany({b}, 0);
          // its fab mark where it was clicked; in a part of many pieces, only that piece type is picked
          if (markText && hasP)
            if (const QString t = markText(b, hp); !t.isEmpty()) {
              QToolTip::showText(QCursor::pos() + QPoint(16, 12), t, this);
              markTipLast = t;
              emit status(t);
            }
          if (typeShapes && hasP) {
            QString what;
            const QVector<TopoDS_Shape> ts = typeShapes(b, hp, &what);
            if (!ts.isEmpty()) {
              showTypeHi(b, ts);
              typeHiWhat = what;
              emit status(what);
            }
          }
        }
        // a click only selects: parts are moved with the Move (M) / Copy commands, never by dragging them
        dragArmed = false;
        dragOn = false;
        dragBody = b;
        SnapPt s = snapAt(pos, nullptr, nullptr);
        if (s.k != SnapPt::None && s.k != SnapPt::Grid && s.body == b) dragBase = s.p;
        else if (hasP) dragBase = hp;
        else dragBase = bodySnap(b).box.IsVoid() ? gp_Pnt() : gp_Pnt((bodySnap(b).box.CornerMin().XYZ() + bodySnap(b).box.CornerMax().XYZ()) / 2);
        mvLast = dragBase;
      } else {
        // empty space: a selection box like in CAD (Shift + wheel button turns the view)
        boxOn = true;
        boxFrom = pos;
      }
      break;
    case Tool::Paint:
      if (h.body) emit paintBody(h.body);
      break;
    case Tool::Rect:
    case Tool::Circle:
    case Tool::Poly: {
      if (stage == 0) {
        gp_Pnt p;
        if (!pickPlane(dPlane, dHost, p)) break;
        QPointF q;
        a0 = a1 = snapUV(pos, dPlane, q) ? q : snap(dPlane.uv(p));
        stage = 1;
      } else {
        QPointF q;
        if (snapUV(pos, dPlane, q, cur == Tool::Rect ? nullptr : &a0)) a1 = q;
        clearSnap();
        SkShape s = currentShape();
        bool ok = s.t == "rect" ? (std::abs(s.v[2]) > 1e-6 && std::abs(s.v[3]) > 1e-6) : s.v[2] > 1e-6;
        if (ok) {
          Feature f;
          f.type = FT::Sketch;
          f.pl = dPlane;
          f.host = dHost;
          f.shapes = {s};
          const Feature* last = model->feats.isEmpty() ? nullptr : &model->feats.last();
          if (last && last->type == FT::Sketch && !model->usedSketch.contains(last->id) && coplanar(last->pl, dPlane))
            emit appendShape(last->id, s);
          else
            emit commit(f);
        }
        stage = 0;
        clearPreview();
      }
      break;
    }
    case Tool::Line:
    case Tool::Wall: {
      gp_Pnt p;
      if (stage == 0) {
        if (!pickPlane(dPlane, dHost, p)) break;
        QPointF q;
        path = {snapUV(pos, dPlane, q) ? q : snap(dPlane.uv(p))};
        stage = 1;
      } else {
        QPointF q;
        if (!snapUV(pos, dPlane, q, &path.last())) break;
        if (cur == Tool::Line && path.size() >= 3) {
          gp_Pnt first = dPlane.at(path[0].x(), path[0].y());
          Standard_Integer sx, sy;
          view->Convert(first.X(), first.Y(), first.Z(), sx, sy);
          if (QLineF(QPointF(sx, sy), QPointF(dev(pos))).length() < 12 * devicePixelRatioF()) {
            finishPath(true);
            break;
          }
        }
        if (QLineF(path.last(), q).length() > 1e-6) path.push_back(q);
      }
      break;
    }
    case Tool::Push: {
      if (pushActive && !pushDragging) {  // second click of click-move-click
        if (std::abs(pushD) > 1e-9) commitPush(pushD);
        break;
      }
      if (h.k == Hit::Region) {
        const Feature* sk = model->feat(h.sketch);
        pushActive = pushDragging = true;
        pushFromFace = false;
        pushSketch = h.sketch;
        pushBody = sk->host;
        gp_Pnt p = h.p;
        if (!h.hasP) rayPlane(pos, sk->pl, p);
        pushPick = sk->pl.uv(p);
        pushSrc = h.face;
        pushN = sk->pl.n;
        pushP = p;
        pushD = 0;
      } else if (h.k == Hit::Face) {
        Plane3 pl;
        if (!Model::facePlane(h.face, pl)) {
          setStatus("ดึงได้เฉพาะหน้าเรียบ");
          break;
        }
        pushActive = pushDragging = true;
        pushFromFace = true;
        pushBody = h.body;
        pushRef = Model::faceRef(h.face);
        pushSrc = h.face;
        pushN = pl.n;
        pushP = h.hasP ? h.p : pushRef.c;
        pushD = 0;
      }
      break;
    }
    case Tool::Revolve:
      if (h.k == Hit::Region) {
        const Feature* sk = model->feat(h.sketch);
        Feature f;
        f.type = FT::Revolve;
        f.sketch = h.sketch;
        gp_Pnt p = h.p;
        if (!h.hasP) rayPlane(pos, sk->pl, p);
        f.picks = {sk->pl.uv(p)};
        f.body = sk->host;
        f.angle = 360;
        f.axis = 2;
        emit commit(f);
      }
      break;
    case Tool::Fillet:
    case Tool::Chamfer:
    case Tool::Shell: {
      if (h.body == 0) break;
      if (pickBody != h.body) {
        pickEdges.clear();
        pickFaces.clear();
        pickBody = h.body;
      }
      if (cur == Tool::Shell) {
        if (h.k != Hit::Face) break;
        int idx = -1;
        for (int i = 0; i < pickFaces.size(); ++i) if (pickFaces[i].IsSame(h.face)) idx = i;
        if (idx >= 0) pickFaces.remove(idx);
        else pickFaces.push_back(h.face);
      } else if (h.k == Hit::Edge) {
        int idx = -1;
        for (int i = 0; i < pickEdges.size(); ++i) if (pickEdges[i].IsSame(h.edge)) idx = i;
        if (idx >= 0) pickEdges.remove(idx);
        else pickEdges.push_back(h.edge);
      } else if (h.k == Hit::Face) {
        for (TopExp_Explorer ex(h.face, TopAbs_EDGE); ex.More(); ex.Next()) {
          TopoDS_Edge e = TopoDS::Edge(ex.Current());
          if (BRep_Tool::Degenerated(e)) continue;
          bool have = false;
          for (auto& q : pickEdges) if (q.IsSame(e)) have = true;
          if (!have) pickEdges.push_back(e);
        }
      }
      showPicks();
      if (cur == Tool::Shell) setStatus(QString("เลือกแล้ว %1 หน้า · พิมพ์ความหนาแล้ว Enter").arg(pickFaces.size()));
      else setStatus(QString("เลือกแล้ว %1 ขอบ · พิมพ์ค่าแล้ว Enter").arg(pickEdges.size()));
      break;
    }
    case Tool::Cut: {
      if (stage == 0) {
        Plane3 pl;
        if (h.k != Hit::Face || !Model::facePlane(h.face, pl)) {
          setStatus("คลิกบนหน้าเรียบของชิ้นงานที่จะตัด (ผนัง อลูมิเนียม แผ่น ACP)");
          break;
        }
        // an opening can be turned to any angle on the face
        const double ang = cutLine() ? 0 : tp.value("cut.ang", 0);
        if (std::abs(ang) > 1e-9) pl.x.Rotate(gp_Ax1(pl.o, pl.n), ang * M_PI / 180);
        dPlane = pl;
        dHost = cutBody = h.body;
        gp_Pnt p = h.hasP ? h.p : Model::faceRef(h.face).c;
        QPointF q;
        a0 = a1 = snapUV(pos, dPlane, q) ? q : dPlane.uv(p);
        stage = cutAxis() > 0 ? 3 : 1;
        cutSide = 0;
        cutAxisTyped = -1;
        if (stage == 3) cutLineMove(pos);
        sayHint();
      } else if (cutLine() && stage == 3) {
        // square to the axis: the cut as shown
        Feature f;
        QString say;
        if (cutAxisFeature(pos, f, &say)) {
          stage = 0;
          clearPreview();
          clearSnap();
          QVector<int> ids = selMany.size() > 1 && selMany.contains(cutBody) ? selMany : QVector<int>{cutBody};
          QVector<Feature> fs;
          for (int id : ids)
            if (model->shape.contains(id)) {
              f.body = id;
              fs.push_back(f);
            }
          if (fs.size() == 1) emit commit(fs[0]);
          else if (!fs.isEmpty()) emit commitMany(fs, QString("%1 %2 ชิ้น").arg(Model::featureTitle(f)).arg(fs.size()));
        } else {
          setStatus(say);
        }
        sayHint();
      } else if (cutLine() && stage == 1) {
        QPointF q;
        if (snapUV(pos, dPlane, q, &a0)) a1 = q;
        clearSnap();
        if (QLineF(a0, a1).length() > 1e-6) {
          stage = 2;
          cutSide = 0;
          cutLineMove(pos);
          sayHint();
        }
      } else if (cutLine()) {
        gp_Pnt p;
        if (rayPlane(pos, dPlane, p)) {
          stage = 0;
          clearPreview();
          clearSnap();
          cutLineCommit(dPlane.uv(p));
        }
        sayHint();
      } else {
        QPointF q;
        if (snapUV(pos, dPlane, q, cutRound() ? &a0 : nullptr)) a1 = q;
        clearSnap();
        SkShape s = currentShape();
        bool ok = s.t == "rect" ? (std::abs(s.v[2]) > 1e-6 && std::abs(s.v[3]) > 1e-6) : s.v[2] > 1e-6;
        stage = 0;
        clearPreview();
        if (ok) cutCommit(s);
        sayHint();
      }
      break;
    }
    case Tool::Hole: {
      Plane3 pl;
      if (h.k != Hit::Face || !Model::facePlane(h.face, pl)) {
        setStatus("คลิกบนหน้าเรียบของชิ้นงาน");
        break;
      }
      gp_Pnt p = h.hasP ? h.p : Model::faceRef(h.face).c;
      QPointF q = pl.uv(p);
      SnapPt sp = snapAt(pos, &pl, nullptr);
      if (sp.k != SnapPt::None && sp.k != SnapPt::Grid && sp.k != SnapPt::OnFace) {
        q = pl.uv(sp.p);  // a corner, middle or centre on the face
      } else {
        double s = 0.5;
        q = QPointF(std::round(q.x() / s) * s, std::round(q.y() / s) * s);
      }
      clearSnap();
      Feature f;
      f.type = FT::Hole;
      f.pl = pl;
      f.pl.o = pl.at(q.x(), q.y());
      f.dia = vHole;
      f.depth = 0;
      f.body = h.body;
      emit commit(f);
      break;
    }
    case Tool::Gear:
    case Tool::Brick: {
      Plane3 pl;
      int host;
      gp_Pnt p;
      if (!pickPlane(pl, host, p)) break;
      QPointF q;
      if (!snapUV(pos, pl, q)) q = snap(pl.uv(p));
      clearSnap();
      Feature f;
      f.type = cur == Tool::Gear ? FT::Gear : FT::Brick;
      f.pl = pl;
      f.pl.o = pl.at(q.x(), q.y());
      f.th = 10;
      emit commit(f);
      break;
    }
    case Tool::Measure:
      measurePress(pos);
      break;
    default:
      break;
  }
  redraw(false);
}

void Viewer::mouseMoveEvent(QMouseEvent* e) {
  QPoint pos = e->position().toPoint();
  QPoint d = dev(pos);
  Aspect_VKeyFlags fl = qtMods(e->modifiers());
  if (mode2D) fl &= ~Aspect_VKeyFlags_SHIFT;
  if (leftOrbit) return;
  if (e->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
    UpdateMousePosition(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
    return;
  }
  if (!model || ctx.IsNull()) return;
  if (planMoveId) {
    planMoveHover(pos);
    return;
  }

  if (manipDrag) {
    manip->ProcessDragging(ctx, view, ctx->DetectedOwner(), Graphic3d_Vec2i(d.x(), d.y()), Graphic3d_Vec2i(d.x(), d.y()),
                           AIS_DragAction_Update);
    redraw(false);
    return;
  }
  if (boxOn && (e->buttons() & Qt::LeftButton)) {
    boxUpdate(pos);
    return;
  }
  if (asmMode) {
    hitTest(pos);
    redraw(false);
    return;
  }
  if (dragArmed && (e->buttons() & Qt::LeftButton)) {
    if (!dragOn && (pos - pressPos).manhattanLength() < 6) return;
    if (!dragOn) {
      dragOn = true;
      setCursor(Qt::SizeAllCursor);
    }
    buildMove(pos, e->modifiers());
    redraw(false);
    return;
  }
  if (buildTool()) {
    buildMove(pos, e->modifiers());
    redraw(false);
    return;
  }

  if (cur == Tool::Push && pushActive) {
    gp_Pnt o;
    gp_Dir v;
    if (!ray(pos, o, v)) return;
    // closest point on the push axis (pushP + t*pushN) to the mouse ray
    gp_Vec w0(o, pushP);
    double b = gp_Vec(pushN).Dot(gp_Vec(v)), dd = gp_Vec(pushN).Dot(w0), ee = gp_Vec(v).Dot(w0);
    double den = 1 - b * b;
    double t;
    if (den < 1e-6) {
      t = (pressPos.y() - pos.y()) * view->Convert(int(devicePixelRatioF()));
    } else {
      t = (b * ee - dd) / den;
    }
    double step = snapStep > 0 ? snapStep : 0.1;
    if (e->modifiers() & Qt::ShiftModifier) step /= 10;
    pushD = std::round(t / step) * step;
    if (qEnvironmentVariableIsSet("CHANGCAD_DEBUG")) qDebug("push t=%f den=%f d=%f", t, den, pushD);
    if (std::abs(pushD) > 1e-9) {
      try {
        TopoDS_Shape pr = BRepPrimAPI_MakePrism(pushSrc, gp_Vec(pushN) * pushD).Shape();
        bool cutting = pushBody != 0 && pushD < 0;
        showPreview(pr, true, rgb(cutting ? CUTC : ADDC));
      } catch (...) {
      }
    } else {
      clearPreview();
    }
    setStatus(QString(pushD >= 0 ? "ดึงขึ้น %1 มม." : "ดันลง %1 มม.").arg(fmt(std::abs(pushD))));
    redraw(false);
    return;
  }

  if (cur == Tool::Measure) {
    measureMove(pos);
    redraw(false);
    return;
  }
  if (stage >= 1) {
    // while drawing, the hover highlight would hide the rubber band
    if (ctx->HasDetected()) ctx->ClearDetected(Standard_False);
    sketchMove(pos);
  } else {
    // the same snap marker as every other tool shows where the first click lands
    if (sketchTool()) showSnap(snapAt(pos, nullptr, nullptr), nullptr);
    const Hit h = hitTest(pos);  // hover highlight
    // the fab mark of the piece under the mouse
    if (cur == Tool::Select && markText) {
      const QString t = h.body && h.hasP ? markText(h.body, h.p) : QString();
      if (t.isEmpty()) {
        if (!markTipLast.isEmpty()) QToolTip::hideText();
      } else if (t != markTipLast || !QToolTip::isVisible()) {
        QToolTip::showText(e->globalPosition().toPoint() + QPoint(16, 12), t, this);
      }
      markTipLast = t;
    }
  }
  redraw(false);
}

bool Viewer::sketchTool() const {
  switch (cur) {
    case Tool::Rect:
    case Tool::Circle:
    case Tool::Poly:
    case Tool::Line:
    case Tool::Wall:
    case Tool::Gear:
    case Tool::Brick:
    case Tool::Hole:
    case Tool::Cut:
      return true;
    default:
      return false;
  }
}

// rubber band of the shape or path being drawn, on the snapped point
void Viewer::sketchMove(const QPoint& pos) {
  if (QApplication::keyboardModifiers() & Qt::ShiftModifier) {
    if (shiftAxis < 0 && lastAxis >= 0) shiftAxis = lastAxis;
  } else {
    shiftAxis = -1;
  }
  if (cur == Tool::Cut && cutLine()) {
    cutLineMove(pos);
    redraw(false);
    return;
  }
  if (stage == 1) {
    QPointF q;
    const bool rectLike = cur == Tool::Rect || cur == Tool::Circle || cur == Tool::Poly || cur == Tool::Cut;
    const bool cutRect = cur == Tool::Cut && !cutRound();
    const QPointF* base = cur == Tool::Rect || cutRect ? nullptr : rectLike ? &a0 : path.isEmpty() ? nullptr : &path.last();
    if (snapUV(pos, dPlane, q, base)) {
      if (rectLike) {
        a1 = q;
        Feature f;
        f.pl = dPlane;
        f.shapes = {currentShape()};
        showPreview(Model::sketchShape(f), false, rgb(BLUE));
        if (cur == Tool::Rect || cutRect) setStatus(QString("%1%2 × %3 มม.").arg(cutRect ? "ช่อง " : "", fmt(std::abs(a1.x() - a0.x())), fmt(std::abs(a1.y() - a0.y()))));
        else if (cur == Tool::Circle || cur == Tool::Cut) setStatus(QString("Ø %1 มม.").arg(fmt(2 * QLineF(a0, a1).length())));
        else setStatus(QString("รัศมี %1 มม. · %2 เหลี่ยม").arg(fmt(QLineF(a0, a1).length())).arg(vPolyN));
      } else if (cur == Tool::Line || cur == Tool::Wall) {
        BRepBuilderAPI_MakePolygon mp;
        for (const QPointF& k : path) mp.Add(dPlane.at(k.x(), k.y()));
        mp.Add(dPlane.at(q.x(), q.y()));
        if (cur == Tool::Wall && mp.IsDone()) {
          // the two faces of the wall around the drawn line (centre or one face)
          QVector<QPointF> pts = path;
          pts << q;
          const double t = std::max(1.0, vWallTh), o = tp.value("wall.just") * t / 2;
          QVector<QPointF> l = Model::offsetPath(pts, o + t / 2), r = Model::offsetPath(pts, o - t / 2);
          BRepBuilderAPI_MakePolygon ol;
          for (const QPointF& k : l) ol.Add(dPlane.at(k.x(), k.y()));
          for (int i = r.size() - 1; i >= 0; --i) ol.Add(dPlane.at(r[i].x(), r[i].y()));
          ol.Close();
          BRep_Builder bb;
          TopoDS_Compound cc;
          bb.MakeCompound(cc);
          bb.Add(cc, mp.Wire());
          if (ol.IsDone()) bb.Add(cc, ol.Wire());
          showPreview(cc, false, rgb(BLUE));
        } else if (mp.IsDone()) showPreview(mp.Wire(), false, rgb(BLUE));
        setStatus(QString("ยาว %1 มม.").arg(fmt(QLineF(path.last(), q).length())));
      }
    }
  }
  redraw(false);
}

void Viewer::mouseReleaseEvent(QMouseEvent* e) {
  QPoint pos = e->position().toPoint();
  QPoint d = dev(pos);
  Aspect_VKeyFlags fl = qtMods(e->modifiers());
  if (leftOrbit && e->button() == Qt::LeftButton) {
    leftOrbit = false;
    if ((pos - pressPos).manhattanLength() < 4) {
      if (cur == Tool::Select && cwSelF) {
        cwSelF = 0;
        clearPreview();
      }
      emit bodyPicked(0);
    }
    update();
    return;
  }
  if (e->button() != Qt::LeftButton) {
    UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
    if (e->button() == Qt::RightButton && rightDown) {
      rightDown = false;
      // right click: the menu for the part under the mouse
      if (!asmMode && !busy() && model && !ctx.IsNull()) {
        Hit h = hitTest(pos);
        int b = (h.k == Hit::Body || h.k == Hit::Face || h.k == Hit::Edge) ? h.body : 0;
        emit contextAt(b, mapToGlobal(pos));
      }
    }
    return;
  }
  if (boxOn) {
    boxFinish(pos, e->modifiers());
    return;
  }
  if (manipDrag) {
    manipDrag = false;
    manip->ProcessDragging(ctx, view, ctx->DetectedOwner(), Graphic3d_Vec2i(d.x(), d.y()), Graphic3d_Vec2i(d.x(), d.y()),
                           AIS_DragAction_Stop);
    int id = manipBody;
    if (bodyAis.contains(id)) {
      gp_Trsf now = bodyAis[id]->LocalTransformation();
      gp_Trsf delta = now * manipFrom.Inverted();
      if (delta.TranslationPart().Modulus() > 1e-9 || std::abs(delta.GetRotation().GetRotationAngle()) > 1e-9)
        asmEdit("ย้ายชิ้นงาน", [this, id, delta] { model->moveBody(id, delta); });
    }
    redraw();
    return;
  }
  if (cur == Tool::Stretch && strEnd >= 0 && (pos-pressPos).manhattanLength() >= QApplication::startDragDistance()) {
    stretchMove(pos);
    kitPress(Hit{},pos);
    redraw();
    return;
  }
  if (dragArmed || pendingPick) {
    bool was = dragOn;
    dragArmed = dragOn = false;
    setCursor(cur == Tool::Select ? Qt::ArrowCursor : Qt::CrossCursor);
    clearSnap();
    if (was) {
      gp_Trsf t;
      t.SetTranslation(gp_Vec(dragBase, mvLast));
      commitMove(dragBody, t, e->modifiers() & Qt::ControlModifier);
    } else if (pendingPick) {
      // a click without a drag: Ctrl = add, Shift = remove, plain = only this part
      const int mode = pendingMods & Qt::ShiftModifier ? 2 : pendingMods & Qt::ControlModifier ? 1 : 0;
      emit pickMany({pendingPick}, mode);
    }
    pendingPick = 0;
    redraw();
    return;
  }
  if (cur == Tool::Push && pushActive && pushDragging) {
    pushDragging = false;
    if ((pos - pressPos).manhattanLength() > 3 && std::abs(pushD) > 1e-9) {
      commitPush(pushD);
    } else {
      // click without dragging: follow the mouse until the next click, or take a typed value
      setStatus("ขยับเมาส์แล้วคลิกอีกครั้ง หรือพิมพ์ระยะแล้ว Enter");
      if (preview2.IsNull()) {
        preview2 = new AIS_Shape(pushSrc);
        preview2->SetColor(rgb(ORANGE));
        preview2->SetTransparency(0.4);
        preview2->SetZLayer(liveLayer);
        ctx->Display(preview2, AIS_Shaded, -1, Standard_False);
      }
    }
  }
  redraw(false);
}

void Viewer::mouseDoubleClickEvent(QMouseEvent* e) {
  if (e->button() != Qt::LeftButton) return;
  if (pathTool() && !bpath.isEmpty()) {
    finishBuild(cur == Tool::Slab || cur == Tool::Drop);
    return;
  }
  if (stage == 1 && cur == Tool::Wall && path.size() >= 2) finishPath(false);
  else if (stage == 1 && cur == Tool::Line && path.size() >= 3) finishPath(true);
}

void Viewer::wheelEvent(QWheelEvent* e) {
  stopGlide();
  QPoint d = dev(e->position());
  if (UpdateZoom(Aspect_ScrollDelta(Graphic3d_Vec2i(d.x(), d.y()), e->angleDelta().y() / 8.0))) update();
}

void Viewer::finishPath(bool closed) {
  if (cur == Tool::Wall) {
    if (path.size() >= 2) {
      Feature f;
      f.type = FT::Wall;
      f.pl = dPlane;
      f.pts = path;
      f.th = vWallTh;
      f.h = vWallH;
      if (tp.value("wall.just") != 0) f.P["just"] = tp.value("wall.just");
      emit commit(f);
    }
  } else if (closed && path.size() >= 3) {
    SkShape s;
    s.t = "path";
    for (int i = 0; i < path.size(); ++i) {
      QPointF a = path[i], b = path[(i + 1) % path.size()];
      Seg g;
      g.t = 'L';
      g.a[0] = a.x();
      g.a[1] = a.y();
      g.a[2] = b.x();
      g.a[3] = b.y();
      s.segs.push_back(g);
    }
    Feature f;
    f.type = FT::Sketch;
    f.pl = dPlane;
    f.host = dHost;
    f.shapes = {s};
    const Feature* last = model->feats.isEmpty() ? nullptr : &model->feats.last();
    if (last && last->type == FT::Sketch && !model->usedSketch.contains(last->id) && coplanar(last->pl, dPlane))
      emit appendShape(last->id, s);
    else
      emit commit(f);
  }
  stage = 0;
  path.clear();
  clearPreview();
  redraw(false);
}

void Viewer::commitPush(double dist) {
  Feature f;
  f.type = FT::Extrude;
  f.dist = dist;
  f.mode = M_AUTO;
  f.body = pushBody;
  if (pushFromFace) {
    f.fromFace = true;
    f.face = pushRef;
  } else {
    f.sketch = pushSketch;
    f.picks = {pushPick};
  }
  pushActive = pushDragging = false;
  clearPreview();
  emit commit(f);
}

static QVector<double> numbers(const QString& t) {
  QVector<double> v;
  QRegularExpression re("[-+]?\\d*\\.?\\d+");
  auto it = re.globalMatch(t);
  while (it.hasNext()) v.push_back(it.next().captured(0).toDouble());
  return v;
}

bool Viewer::typed(const QString& text) {
  QVector<double> n = numbers(text);
  if (n.isEmpty()) return false;
  if (buildTool() && typedBuild(n, text)) return true;
  switch (cur) {
    case Tool::Measure:
      if (measure.size() == 2) {
        // typed: how far the dimension line stands off the measured points
        gp_Vec dir = measOff.Magnitude() > 1e-6 ? measOff.Normalized() : gp_Vec(dimPlane(measure[0], measure[1]).y());
        measOff = dir * n[0];
        measureDone();
        return true;
      }
      if (measure.size() == 1) {
        // typed: a length along the mouse direction, like drawing a line
        QPoint cp = mapFromGlobal(QCursor::pos());
        SnapPt s = snapAt(cp, nullptr, &measure[0]);
        gp_Vec v(measure[0], s.p);
        if (v.Magnitude() < 1e-6) v = gp_Vec(1, 0, 0);
        measure.push_back(measure[0].Translated(v.Normalized() * std::abs(n[0])));
        measureMove(cp);
        redraw(false);
        return true;
      }
      break;
    case Tool::Rect:
      if (stage == 1) {
        double w = std::abs(n[0]), h = n.size() > 1 ? std::abs(n[1]) : w;
        double sx = a1.x() >= a0.x() ? 1 : -1, sy = a1.y() >= a0.y() ? 1 : -1;
        a1 = a0 + QPointF(sx * w, sy * h);
        Feature f;
        f.type = FT::Sketch;
        f.pl = dPlane;
        f.host = dHost;
        f.shapes = {currentShape()};
        const Feature* last = model->feats.isEmpty() ? nullptr : &model->feats.last();
        if (last && last->type == FT::Sketch && !model->usedSketch.contains(last->id) && coplanar(last->pl, dPlane))
          emit appendShape(last->id, f.shapes[0]);
        else
          emit commit(f);
        stage = 0;
        clearPreview();
        return true;
      }
      break;
    case Tool::Circle:
    case Tool::Poly:
      if (stage == 1) {
        double ang = std::atan2(a1.y() - a0.y(), a1.x() - a0.x());
        double r = cur == Tool::Circle ? std::abs(n[0]) / 2 : std::abs(n[0]);
        if (cur == Tool::Poly && n.size() > 1) vPolyN = std::clamp(int(n[1]), 3, 64);
        if (QLineF(a0, a1).length() < 1e-9) ang = 0;
        a1 = a0 + QPointF(r * std::cos(ang), r * std::sin(ang));
        Feature f;
        f.type = FT::Sketch;
        f.pl = dPlane;
        f.host = dHost;
        f.shapes = {currentShape()};
        const Feature* last = model->feats.isEmpty() ? nullptr : &model->feats.last();
        if (last && last->type == FT::Sketch && !model->usedSketch.contains(last->id) && coplanar(last->pl, dPlane))
          emit appendShape(last->id, f.shapes[0]);
        else
          emit commit(f);
        stage = 0;
        clearPreview();
        return true;
      }
      if (cur == Tool::Poly && n.size() > 1) {
        vPolyN = std::clamp(int(n[1]), 3, 64);
        sayHint();
        return true;
      }
      break;
    case Tool::Line:
    case Tool::Wall:
      if (stage == 1 && !path.isEmpty()) {
        QPointF last = path.last();
        QPointF q;
        if (n.size() >= 2) {
          q = last + QPointF(n[0], n[1]);
        } else {
          QPointF dir = a1 - last;
          gp_Pnt p;
          QPoint cp = mapFromGlobal(QCursor::pos());
          if (rayPlane(cp, dPlane, p)) dir = dPlane.uv(p) - last;
          double len = std::hypot(dir.x(), dir.y());
          if (len < 1e-9) dir = QPointF(1, 0), len = 1;
          q = last + dir / len * n[0];
        }
        path.push_back(q);
        return true;
      }
      if (cur == Tool::Wall) {
        vWallTh = std::abs(n[0]);
        if (n.size() > 1) vWallH = std::abs(n[1]);
        sayHint();
        return true;
      }
      break;
    case Tool::Push:
      if (pushActive) {
        double v = n[0];
        if (v > 0 && pushD < 0) v = -v;
        commitPush(v);
        return true;
      }
      break;
    case Tool::Fillet:
    case Tool::Chamfer:
      (cur == Tool::Fillet ? vFillet : vChamfer) = std::abs(n[0]);
      if (!pickEdges.isEmpty()) enter();
      else sayHint();
      return true;
    case Tool::Shell:
      vShell = std::abs(n[0]);
      if (!pickFaces.isEmpty()) enter();
      else sayHint();
      return true;
    case Tool::Hole:
      vHole = std::abs(n[0]);
      sayHint();
      return true;
    case Tool::Cut:
      if (cutLine()) {
        if (stage == 3) {
          // the distance from the edge, typed: cut there (the edge nearest the mouse)
          cutAxisTyped = std::abs(n[0]);
          Feature f;
          QString say;
          if (cutAxisFeature(mapFromGlobal(QCursor::pos()), f, &say)) {
            stage = 0;
            clearPreview();
            f.body = cutBody;
            emit commit(f);
          } else {
            setStatus(say);
          }
          cutAxisTyped = -1;
          return true;
        }
        if (stage == 1) {
          // the angle of the cut line on the face, any angle
          double a = n[0] * M_PI / 180;
          a1 = a0 + QPointF(1000 * std::cos(a), 1000 * std::sin(a));
          stage = 2;
          cutSide = 0;
          clearSnap();
          cutLineMove(mapFromGlobal(QCursor::pos()));
          sayHint();
          redraw(false);
          return true;
        }
        return stage == 2;
      }
      if (stage == 1) {
        if (cutRound()) {
          double ang = QLineF(a0, a1).length() < 1e-9 ? 0 : std::atan2(a1.y() - a0.y(), a1.x() - a0.x());
          double r = std::abs(n[0]) / 2;
          a1 = a0 + QPointF(r * std::cos(ang), r * std::sin(ang));
        } else {
          double w = std::abs(n[0]), hh = n.size() > 1 ? std::abs(n[1]) : w;
          double sx = a1.x() >= a0.x() ? 1 : -1, sy = a1.y() >= a0.y() ? 1 : -1;
          a1 = a0 + QPointF(sx * w, sy * hh);
        }
        SkShape s = currentShape();
        stage = 0;
        clearPreview();
        clearSnap();
        cutCommit(s);
        sayHint();
        return true;
      }
      return false;
    default:
      break;
  }
  emit editLast(text);
  return true;
}

void Viewer::enter() {
  if (buildTool()) {
    if (pathTool() && !bpath.isEmpty()) finishBuild(cur == Tool::Slab || cur == Tool::Drop);
    return;
  }
  switch (cur) {
    case Tool::Measure:
      measureDone();
      break;
    case Tool::Line:
      if (stage == 1 && path.size() >= 3) finishPath(true);
      break;
    case Tool::Wall:
      if (stage == 1 && path.size() >= 2) finishPath(false);
      break;
    case Tool::Push:
      if (pushActive && std::abs(pushD) > 1e-9) commitPush(pushD);
      break;
    case Tool::Fillet:
    case Tool::Chamfer:
    case Tool::Shell: {
      if ((cur == Tool::Shell ? pickFaces.isEmpty() : pickEdges.isEmpty()) || !pickBody) break;
      Feature f;
      f.type = cur == Tool::Fillet ? FT::Fillet : cur == Tool::Chamfer ? FT::Chamfer : FT::Shell;
      f.body = pickBody;
      f.r = cur == Tool::Fillet ? vFillet : cur == Tool::Chamfer ? vChamfer : vShell;
      for (auto& e : pickEdges) f.edges.push_back(Model::edgeRef(e));
      for (auto& fc : pickFaces) f.faces.push_back(Model::faceRef(fc));
      pickEdges.clear();
      pickFaces.clear();
      clearPicks();
      emit commit(f);
      sayHint();
      setStatus(cur == Tool::Shell ? QString("ทำเปลือกหนา %1 มม. แล้ว").arg(fmt(f.r))
                                   : QString("%1 %2 ขอบแล้ว").arg(cur == Tool::Fillet ? "ลบมุมมน R" + fmt(f.r) : "ลบเหลี่ยม " + fmt(f.r)).arg(f.edges.size()));
      break;
    }
    default:
      break;
  }
}


// ---------------------------------------------------------------- assembly page
namespace {
// What a clicked face or edge offers for mating and joints.
struct Geo {
  enum K { None, Plane, Axis, Line } k = None;
  gp_Pnt p;  // centre (plane), point on the axis (axis), mid point (line)
  gp_Dir d;  // outward normal (plane), axis or line direction
};

Geo geoOf(const TopoDS_Shape& s) {
  Geo g;
  if (s.IsNull()) return g;
  try {
    if (s.ShapeType() == TopAbs_FACE) {
      TopoDS_Face f = TopoDS::Face(s);
      BRepAdaptor_Surface a(f);
      GProp_GProps gp;
      BRepGProp::SurfaceProperties(f, gp);
      gp_Pnt c = gp.CentreOfMass();
      if (a.GetType() == GeomAbs_Plane) {
        g.k = Geo::Plane;
        g.p = c;
        g.d = Model::faceNormal(f);
      } else if (a.GetType() == GeomAbs_Cylinder || a.GetType() == GeomAbs_Cone) {
        gp_Ax1 ax = a.GetType() == GeomAbs_Cylinder ? a.Cylinder().Axis() : a.Cone().Axis();
        g.k = Geo::Axis;
        g.d = ax.Direction();
        gp_Vec v(ax.Location(), c);
        g.p = ax.Location().Translated(gp_Vec(g.d) * v.Dot(gp_Vec(g.d)));
      }
    } else if (s.ShapeType() == TopAbs_EDGE) {
      BRepAdaptor_Curve a(TopoDS::Edge(s));
      if (a.GetType() == GeomAbs_Circle) {
        g.k = Geo::Axis;
        g.p = a.Circle().Location();
        g.d = a.Circle().Axis().Direction();
      } else if (a.GetType() == GeomAbs_Line) {
        g.k = Geo::Line;
        g.p = a.Value((a.FirstParameter() + a.LastParameter()) / 2);
        g.d = a.Line().Direction();
      }
    }
  } catch (...) {
    g.k = Geo::None;
  }
  return g;
}

// rotation about `about` that turns direction u into v
gp_Trsf alignDir(const gp_Dir& u, const gp_Dir& v, const gp_Pnt& about) {
  gp_Trsf r;
  double c = u.Dot(v);
  if (c > 1 - 1e-12) return r;
  gp_Vec axis;
  if (c < -1 + 1e-12) {
    gp_Dir any = std::abs(u.X()) < 0.9 ? gp::DX() : gp::DY();
    axis = gp_Vec(u).Crossed(gp_Vec(any));
  } else {
    axis = gp_Vec(u).Crossed(gp_Vec(v));
  }
  r.SetRotation(gp_Ax1(about, gp_Dir(axis)), u.Angle(v));
  return r;
}

double niceStroke(const TopoDS_Shape& s, const gp_Dir& d) {
  Bnd_Box b;
  BRepBndLib::Add(s, b);
  if (b.IsVoid()) return 50;
  double x0, y0, z0, x1, y1, z1;
  b.Get(x0, y0, z0, x1, y1, z1);
  double ext = std::abs(d.X()) * (x1 - x0) + std::abs(d.Y()) * (y1 - y0) + std::abs(d.Z()) * (z1 - z0);
  double v = std::max(5.0, ext * 0.6);
  double p = std::pow(10.0, std::floor(std::log10(v)));
  return std::round(v / p * 2) / 2 * p;
}
}  // namespace

void Viewer::asmEdit(const QString& what, std::function<void()> edit) {
  if (onAsmEdit) onAsmEdit(what, std::move(edit));
  else {
    edit();
    refresh();
  }
}

gp_Trsf Viewer::bodyLoc(int id) const {
  gp_Trsf t = model->placed(id, asmT);
  if (explodeK > 0 && explodeDir.contains(id)) {
    gp_Trsf e;
    e.SetTranslation(explodeDir[id] * explodeK);
    t = e * t;
  }
  return t;
}

TopoDS_Shape Viewer::toAsm(int body, const TopoDS_Shape& detected) const {
  if (!model->shape.contains(body)) return detected;
  TopLoc_Location loc(bodyLoc(body));
  for (TopExp_Explorer ex(model->shape[body], detected.ShapeType()); ex.More(); ex.Next())
    if (ex.Current().IsPartner(detected)) return ex.Current().Moved(loc);
  return detected;
}

void Viewer::setAssembly(bool on) {
  if (asmMode == on) return;
  asmMode = on;
  asmT = 0;
  explodeK = 0;
  detachManip();
  cur = Tool::Select;
  refresh();
  sayHint();
}

void Viewer::setTime(double t) {
  asmT = t;
  if (t != 0) {
    detachManip();
    clearJointAxes();
  }
  updateLocations();
}

void Viewer::setExplode(double k) {
  explodeK = std::max(0.0, k);
  if (explodeK > 0) clearJointAxes();
  updateLocations();
}

void Viewer::updateLocations() {
  if (ctx.IsNull() || !model) return;
  if (explodeK > 0 && explodeDir.isEmpty()) {
    // spread each part away from the middle of the whole assembly
    Bnd_Box all;
    QMap<int, gp_Pnt> mid;
    for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
      Bnd_Box b;
      BRepBndLib::Add(model->placedShape(it.key()), b);
      if (b.IsVoid()) continue;
      all.Add(b);
      mid[it.key()] = gp_Pnt((b.CornerMin().XYZ() + b.CornerMax().XYZ()) / 2);
    }
    if (!all.IsVoid()) {
      gp_Pnt c((all.CornerMin().XYZ() + all.CornerMax().XYZ()) / 2);
      double size = all.CornerMin().Distance(all.CornerMax());
      for (auto it = mid.begin(); it != mid.end(); ++it) {
        gp_Vec v(c, it.value());
        if (v.Magnitude() < size * 0.02) v = gp_Vec(0, 0, size * 0.3);
        explodeDir[it.key()] = v;
      }
    }
  }
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) ctx->SetLocation(it.value(), TopLoc_Location(bodyLoc(it.key())));
  if (asmT == 0 && explodeK == 0 && jointAis.isEmpty()) showJointAxes();
  redraw();
}

void Viewer::clearJointAxes() {
  for (auto& a : jointAis) ctx->Remove(a, Standard_False);
  if (!jointAis.isEmpty()) needFull = true;
  jointAis.clear();
}

void Viewer::showJointAxes() {
  clearJointAxes();
  if (!asmMode || !model) return;
  for (const Joint& j : model->joints) {
    if (j.type == Joint::Fixed || !bodyAis.contains(j.body)) continue;
    Bnd_Box b;
    BRepBndLib::Add(model->placedShape(j.body), b);
    if (b.IsVoid()) continue;
    gp_Pnt c((b.CornerMin().XYZ() + b.CornerMax().XYZ()) / 2);
    double len = std::max(20.0, b.CornerMin().Distance(b.CornerMax()) * 0.75);
    gp_Pnt m = j.o.Translated(gp_Vec(j.d) * gp_Vec(j.o, c).Dot(gp_Vec(j.d)));
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(m.Translated(gp_Vec(j.d) * (-len / 2)), m.Translated(gp_Vec(j.d) * (len / 2)));
    Handle(AIS_Shape) a = new AIS_Shape(e);
    a->SetColor(rgb(j.type == Joint::Revolute ? ORANGE : ADDC));
    a->SetWidth(2.5);
    a->Attributes()->SetWireAspect(new Prs3d_LineAspect(rgb(j.type == Joint::Revolute ? ORANGE : ADDC), Aspect_TOL_DASH, 2.5));
    a->SetZLayer(Graphic3d_ZLayerId_Top);
    ctx->Display(a, AIS_WireFrame, -1, Standard_False);
    jointAis.push_back(a);
  }
  needFull = true;
}

void Viewer::attachManip(int bodyId) {
  if (ctx.IsNull() || !bodyAis.contains(bodyId)) return;
  if (manip.IsNull()) {
    manip = new AIS_Manipulator();
    manip->SetPart(AIS_MM_Scaling, Standard_False);
    manip->SetModeActivationOnDetection(Standard_True);
    // same size on screen whatever the zoom, like the handles of other CAD programs
    manip->SetZoomPersistence(Standard_True);
    manip->SetSize(110);
  }
  if (manip->IsAttached()) manip->Detach();
  manip->Attach(bodyAis[bodyId], AIS_Manipulator::OptionsForAttach().SetAdjustPosition(Standard_True).SetAdjustSize(Standard_False));
  manip->SetZLayer(Graphic3d_ZLayerId_Topmost);
  if (!ctx->IsDisplayed(manip)) ctx->Display(manip, Standard_False);
  manipBody = bodyId;
  needFull = true;
}

void Viewer::detachManip() {
  manipBody = 0;
  manipDrag = false;
  if (manip.IsNull() || ctx.IsNull()) return;
  if (manip->IsAttached()) manip->Detach();
  if (ctx->IsDisplayed(manip) || !manip->GetContext().IsNull()) ctx->Remove(manip, Standard_False);
  needFull = true;
}

void Viewer::showAsmPick(const TopoDS_Shape& s) {
  clearPicks();
  if (s.IsNull()) return;
  pickAis = new AIS_Shape(s);
  pickAis->SetColor(rgb(ORANGE));
  pickAis->SetWidth(4);
  pickAis->SetTransparency(0.35);
  pickAis->SetZLayer(Graphic3d_ZLayerId_Top);
  ctx->Display(pickAis, AIS_Shaded, -1, Standard_False);
  needFull = true;
}

bool Viewer::asmPress(const Hit& h, const QPoint& d) {
  if (h.k == Hit::Manip && !manip.IsNull()) {
    manipFrom = bodyAis.contains(manipBody) ? bodyAis[manipBody]->LocalTransformation() : gp_Trsf();
    manipDrag = manip->ProcessDragging(ctx, view, h.owner, Graphic3d_Vec2i(d.x(), d.y()), Graphic3d_Vec2i(d.x(), d.y()),
                                       AIS_DragAction_Start);
    return true;
  }
  const int b = h.body;
  const TopoDS_Shape picked = h.k == Hit::Face ? TopoDS_Shape(h.face) : h.k == Hit::Edge ? TopoDS_Shape(h.edge) : TopoDS_Shape();
  switch (cur) {
    case Tool::Select:
      if (!b) return false;
      emit bodyPicked(b);
      return true;
    case Tool::Paint:
      if (b) emit paintBody(b);
      return b != 0;
    case Tool::Move:
      if (!b) {
        detachManip();
        emit bodyPicked(0);
        return false;
      }
      emit bodyPicked(b);
      attachManip(b);
      setStatus("ลากลูกศรเพื่อเลื่อน ลากวงแหวนเพื่อหมุน");
      return true;
    case Tool::Mate: {
      if (!b) return false;
      Geo g = geoOf(picked);
      if (g.k == Geo::None || g.k == Geo::Line) {
        setStatus("คลิกหน้าเรียบ หน้ากลม หรือขอบวงกลม");
        return true;
      }
      if (!asmFirst) {
        asmFirst = b;
        asmFirstShape = picked;
        showAsmPick(picked);
        setStatus("ต่อไป: คลิกหน้าของชิ้นที่จะไปประกบ");
        return true;
      }
      if (b == asmFirst) {
        setStatus("ต้องเป็นหน้าของอีกชิ้นหนึ่ง");
        return true;
      }
      Geo a = geoOf(asmFirstShape);
      gp_Trsf t;
      if (a.k == Geo::Plane && g.k == Geo::Plane) {
        gp_Trsf r = alignDir(a.d, g.d.Reversed(), a.p);
        gp_Trsf tr;
        tr.SetTranslation(gp_Vec(a.p.Transformed(r), g.p));
        t = tr * r;
      } else if (a.k == Geo::Axis && g.k == Geo::Axis) {
        gp_Dir target = a.d.Dot(g.d) >= 0 ? g.d : g.d.Reversed();
        gp_Trsf r = alignDir(a.d, target, a.p);
        gp_Trsf tr;
        tr.SetTranslation(gp_Vec(a.p.Transformed(r), g.p));
        t = tr * r;
      } else {
        setStatus("ประกบได้เมื่อเป็นหน้าเรียบคู่หน้าเรียบ หรือหน้ากลมคู่หน้ากลม · เริ่มเลือกใหม่");
        asmFirst = 0;
        asmFirstShape.Nullify();
        clearPicks();
        return true;
      }
      int moving = asmFirst;
      asmFirst = 0;
      asmFirstShape.Nullify();
      clearPicks();
      if (model->dependsOn(b, moving)) {
        setStatus("ชิ้นนั้นติดอยู่กับชิ้นที่จะย้าย ประกบกันเองไม่ได้");
        return true;
      }
      asmEdit(a.k == Geo::Plane ? "ประกบหน้า" : "สวมแกน", [this, moving, t] { model->moveBody(moving, t); });
      setStatus(a.k == Geo::Plane ? "แปะหน้าชิดกันแล้ว" : "สวมแกนเดียวกันแล้ว");
      return true;
    }
    case Tool::JRevolve:
    case Tool::JSlide: {
      if (!b) return false;
      Geo g = geoOf(picked);
      if (g.k == Geo::None) {
        setStatus("คลิกหน้าเรียบ หน้ากลม หรือขอบของชิ้นงาน");
        return true;
      }
      bool rev = cur == Tool::JRevolve;
      gp_Pnt o = g.p;
      gp_Dir dir = g.d;
      TopoDS_Shape bodyShape = model->placedShape(b);
      asmEdit(rev ? "ข้อต่อหมุน" : "ข้อต่อเลื่อน", [this, b, rev, o, dir, bodyShape] {
        Joint* j = model->jointOf(b);
        if (!j) {
          Joint n;
          n.id = model->newId();
          n.body = b;
          model->joints.push_back(n);
          j = &model->joints.last();
        }
        j->type = rev ? Joint::Revolute : Joint::Slider;
        j->o = o;
        j->d = dir;
        j->follow = 0;
        j->drive = true;
        j->speed = rev ? 30 : 40;
        j->stroke = rev ? 50 : niceStroke(bodyShape, dir);
      });
      emit bodyPicked(b);
      setStatus(rev ? "ชิ้นนี้หมุนรอบแกนที่เลือกแล้ว · ตั้งความเร็วในแผงค่า แล้วกดเล่น" : "ชิ้นนี้เลื่อนไปกลับตามแนวที่เลือกแล้ว · ตั้งระยะและความเร็วในแผงค่า");
      return true;
    }
    case Tool::JFix:
    case Tool::Couple: {
      if (!b) return false;
      bool couple = cur == Tool::Couple;
      if (!asmFirst) {
        if (couple) {
          const Joint* j = model->jointOf(b);
          if (!j || j->type == Joint::Fixed) {
            setStatus("ชิ้นที่ขับต้องมีข้อต่อหมุนหรือเลื่อนก่อน");
            return true;
          }
        }
        asmFirst = b;
        showAsmPick(model->placedShape(b));
        setStatus(couple ? "ต่อไป: คลิกชิ้นที่จะหมุนตาม" : "ต่อไป: คลิกชิ้นที่ให้ชิ้นนี้ยึดติด");
        return true;
      }
      if (b == asmFirst) return true;
      int first = asmFirst;
      asmFirst = 0;
      clearPicks();
      if (!couple) {
        if (model->dependsOn(b, first)) {
          setStatus("ชิ้นนั้นติดอยู่กับชิ้นนี้อยู่แล้ว ยึดกลับกันไม่ได้");
          return true;
        }
        asmEdit("ยึดติด", [this, first, b] {
          Joint* j = model->jointOf(first);
          if (!j) {
            Joint n;
            n.id = model->newId();
            n.body = first;
            model->joints.push_back(n);
            j = &model->joints.last();
          }
          j->type = Joint::Fixed;
          j->base = b;
          j->follow = 0;
        });
        setStatus("ยึดติดแล้ว ชิ้นนี้จะเคลื่อนไปพร้อมชิ้นที่ยึด");
        return true;
      }
      const Joint* jb = model->jointOf(b);
      const Joint* ja = model->jointOf(first);
      if (!jb || jb->type == Joint::Fixed) {
        setStatus("ชิ้นที่หมุนตามต้องมีข้อต่อหมุนหรือเลื่อนก่อน");
        return true;
      }
      for (const Joint* k = ja; k && k->follow;) {  // no circles
        if (k->follow == jb->id) {
          setStatus("สองชิ้นนี้ตามกันเป็นวง ขบกันไม่ได้");
          return true;
        }
        const Joint* nx = nullptr;
        for (const Joint& q : model->joints)
          if (q.id == k->follow) nx = &q;
        k = nx;
      }
      double ma = 0, mb = 0;
      int za = model->gearTeeth(first, &ma), zb = model->gearTeeth(b, &mb);
      double ratio = -1;
      bool ra = ja->type == Joint::Revolute, rb = jb->type == Joint::Revolute;
      if (ra && rb) ratio = (za > 0 && zb > 0) ? -double(za) / zb : 1;  // two gears turn opposite ways; a shaft or pulley turns with its driver
      else if (ra && !rb) ratio = za > 0 ? ma * za / 2 : 10;        // rack moves pitch radius x angle
      else if (!ra && rb) ratio = 1.0 / (zb > 0 ? mb * zb / 2 : 10);
      else ratio = 1;
      int leader = ja->id, follower = jb->id;
      asmEdit("ขบกัน", [this, leader, follower, ratio] {
        if (Joint* j = model->joint(follower)) {
          j->follow = leader;
          j->ratio = ratio;
          j->drive = false;
        }
      });
      emit bodyPicked(b);
      setStatus(QString("ขบกันแล้ว อัตราทด %1").arg(fmt(ratio)));
      return true;
    }
    default:
      return b != 0;
  }
}

// the nearest face of one of these parts under the mouse, even when another part is in front of it
TopoDS_Shape Viewer::pieceAt(int body, const QPoint& pos) {
  if (!model || !model->shape.contains(body) || Model::solidCount(model->shape[body]) < 2) return TopoDS_Shape();
  Hit h;
  if (!faceOn({body}, pos, h) || h.face.IsNull()) return TopoDS_Shape();
  for (TopExp_Explorer s(model->shape[body], TopAbs_SOLID); s.More(); s.Next())
    for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next())
      if (f.Current().TShape() == h.face.TShape()) return s.Current();
  return TopoDS_Shape();
}

int Viewer::pieceFirst(int body, const QPoint& pos) {
  if (!body || tp.value("mv.piece") < 0.5 || !onDetach) return body;
  const TopoDS_Shape p = pieceAt(body, pos);
  if (p.IsNull()) return body;
  const int nb = onDetach(body, p);
  return nb ? nb : body;
}

bool Viewer::faceOn(const QVector<int>& bodies, const QPoint& pos, Hit& out) {
  gp_Pnt o;
  gp_Dir d;
  if (!model || !ray(pos, o, d)) return false;
  double best = 1e300;
  for (int b : bodies) {
    if (!model->shape.contains(b) || model->shape[b].IsNull()) continue;
    try {
      IntCurvesFace_ShapeIntersector it;
      it.Load(model->shape[b], 1e-6);
      it.Perform(gp_Lin(o, d), -1e9, 1e9);
      for (int i = 1; i <= it.NbPnt(); ++i)
        if (it.WParameter(i) < best) {
          best = it.WParameter(i);
          out = Hit();
          out.k = Hit::Face;
          out.body = b;
          out.face = it.Face(i);
          out.p = it.Pnt(i);
          out.hasP = true;
        }
    } catch (const Standard_Failure&) {
    }
  }
  return best < 1e299;
}
