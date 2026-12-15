// ChangCAD - 3D view implementation.
#include "Viewer.h"

#include "Materials.h"

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QMouseEvent>
#include <QRegularExpression>
#include <QWheelEvent>
#include <QtMath>

#include <AIS_Shape.hxx>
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

#ifdef _WIN32
#include <WNT_Window.hxx>
#else
#include <Xw_Window.hxx>
#endif

static Quantity_Color rgb(QRgb c) {
  return Quantity_Color(qRed(c) / 255.0, qGreen(c) / 255.0, qBlue(c) / 255.0, Quantity_TOC_sRGB);
}
static const QRgb BLUE = 0x2546f0, BLUE2 = 0x3d74ff, ORANGE = 0xff8c00, ADDC = 0x06a77d, CUTC = 0xe63946;

static QString fmt(double v) {
  QString s = QString::number(v, 'f', 2);
  while (s.contains('.') && (s.endsWith('0') || s.endsWith('.'))) s.chop(1);
  return s == "-0" ? "0" : s;
}

// ---------------------------------------------------------------- body presentation (materials + textures)
class BodyPrs : public AIS_Shape {
  DEFINE_STANDARD_RTTI_INLINE(BodyPrs, AIS_Shape)
public:
  explicit BodyPrs(const TopoDS_Shape& s) : AIS_Shape(s) {}
  int bodyId = 0;
  Handle(Image_PixMap) tex;
  double texSize = 200;

  void setMat(const Mat* m) {
    Mat def;
    def.color = QColor(0xb9bec4);
    def.metal = 0.6;
    def.rough = 0.4;
    if (!m) m = &def;
    Quantity_Color c(m->color.redF(), m->color.greenF(), m->color.blueF(), Quantity_TOC_sRGB);
    Graphic3d_MaterialAspect ma(Graphic3d_NameOfMaterial_UserDefined);
    ma.SetMaterialType(Graphic3d_MATERIAL_PHYSIC);
    ma.SetDiffuseColor(c);
    NCollection_Vec3<float> lin = c.Rgb();
    ma.SetAmbientColor(Quantity_Color(lin.r() * 0.35, lin.g() * 0.35, lin.b() * 0.35, Quantity_TOC_RGB));
    if (m->metal > 0.5) {
      ma.SetSpecularColor(Quantity_Color(std::min(1.f, lin.r() * 0.9f + 0.1f), std::min(1.f, lin.g() * 0.9f + 0.1f),
                                         std::min(1.f, lin.b() * 0.9f + 0.1f), Quantity_TOC_RGB));
      ma.SetDiffuseColor(Quantity_Color(lin.r() * 0.6, lin.g() * 0.6, lin.b() * 0.6, Quantity_TOC_RGB));
    } else {
      double s = 0.5 * (1 - m->rough);
      ma.SetSpecularColor(Quantity_Color(s, s, s, Quantity_TOC_RGB));
    }
    ma.SetShininess(float(std::clamp(1 - m->rough, 0.05, 0.95)));
    Graphic3d_PBRMaterial pbr;
    pbr.SetColor(Quantity_ColorRGBA(c, float(m->alpha)));
    // viewport only: without a reflection map a pure metal shows almost no shading on flat faces,
    // so soften it here (exports keep the real values)
    pbr.SetMetallic(float(m->metal * 0.45));
    pbr.SetRoughness(float(std::max(m->metal > 0.5 ? 0.32 : 0.04, m->rough)));
    ma.SetPBRMaterial(pbr);
    SetMaterial(ma);
    if (m->alpha < 0.999) SetTransparency(1 - m->alpha);
    tex.Nullify();
    if (!m->tex.isEmpty()) {
      tex = MatLib::get().pixmap(m->tex);
      texSize = std::max(1.0, m->texSize);
      if (!tex.IsNull()) {
        Handle(Graphic3d_Texture2Dmanual) t = new Graphic3d_Texture2Dmanual(tex);
        t->EnableModulate();
        t->EnableRepeat();
        t->GetParams()->SetFilter(Graphic3d_TOTF_TRILINEAR);
        Handle(Graphic3d_AspectFillArea3d) asp = myDrawer->ShadingAspect()->Aspect();
        asp->SetTextureSet(new Graphic3d_TextureSet(t));
        asp->SetTextureMapOn();
      }
    }
  }

protected:
  void Compute(const Handle(PrsMgr_PresentationManager)& pm, const Handle(Prs3d_Presentation)& prs,
               const Standard_Integer mode) override {
    if (mode != AIS_Shaded || tex.IsNull()) {
      AIS_Shape::Compute(pm, prs, mode);
      return;
    }
    StdPrs_ToolTriangulatedShape::Tessellate(myshape, myDrawer);
    int nbNodes = 0, nbTris = 0;
    for (TopExp_Explorer ex(myshape, TopAbs_FACE); ex.More(); ex.Next()) {
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
      if (tri.IsNull()) continue;
      nbNodes += tri->NbNodes();
      nbTris += tri->NbTriangles();
    }
    if (nbTris == 0) {
      AIS_Shape::Compute(pm, prs, mode);
      return;
    }
    // world-space box projection gives textures a real size (e.g. bricks 300 mm per tile) on every face
    Handle(Graphic3d_ArrayOfTriangles) arr =
        new Graphic3d_ArrayOfTriangles(nbNodes, nbTris * 3, Graphic3d_ArrayFlags_VertexNormal | Graphic3d_ArrayFlags_VertexTexel);
    for (TopExp_Explorer ex(myshape, TopAbs_FACE); ex.More(); ex.Next()) {
      TopoDS_Face face = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) continue;
      gp_Trsf T = loc.Transformation();
      bool rev = face.Orientation() == TopAbs_REVERSED;
      BRepGProp_Face gf(face);
      gp_Dir fn = Model::faceNormal(face);
      int base = arr->VertexNumber();
      for (int i = 1; i <= tri->NbNodes(); ++i) {
        gp_Pnt p = tri->Node(i).Transformed(T);
        gp_Vec n(fn);
        if (tri->HasUVNodes()) {
          gp_Pnt pp;
          gf.Normal(tri->UVNode(i).X(), tri->UVNode(i).Y(), pp, n);
          if (n.Magnitude() < 1e-12) n = gp_Vec(fn);
        }
        double ax = std::abs(n.X()), ay = std::abs(n.Y()), az = std::abs(n.Z());
        double u, v;
        if (az >= ax && az >= ay) { u = p.X(); v = p.Y(); }
        else if (ax >= ay) { u = p.Y(); v = p.Z(); }
        else { u = p.X(); v = p.Z(); }
        arr->AddVertex(p, gp_Dir(n), gp_Pnt2d(u / texSize, v / texSize));
      }
      for (int t = 1; t <= tri->NbTriangles(); ++t) {
        int a, b, c;
        tri->Triangle(t).Get(a, b, c);
        if (rev) std::swap(b, c);
        arr->AddEdges(base + a, base + b, base + c);
      }
    }
    Handle(Graphic3d_Group) g = prs->NewGroup();
    g->SetClosed(true);
    g->SetGroupPrimitivesAspect(myDrawer->ShadingAspect()->Aspect());
    g->AddPrimitiveArray(arr);
    if (myDrawer->FaceBoundaryDraw()) {
      Handle(Graphic3d_ArrayOfSegments) segs = StdPrs_ShadedShape::FillFaceBoundaries(myshape);
      if (!segs.IsNull()) {
        Handle(Graphic3d_Group) g2 = prs->NewGroup();
        g2->SetGroupPrimitivesAspect(myDrawer->FaceBoundaryAspect()->Aspect());
        g2->AddPrimitiveArray(segs);
      }
    }
  }
};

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
  SetAllowHighlight(false);
  SetAllowDragging(false);
  ChangeMouseSelectionSchemes().Clear();
  AIS_MouseGestureMap& g = ChangeMouseGestureMap();
  g.Clear();
  g.Bind(Aspect_VKeyMouse_RightButton, AIS_MouseGesture_RotateOrbit);
  g.Bind(Aspect_VKeyMouse_MiddleButton, AIS_MouseGesture_Pan);
  g.Bind(Aspect_VKeyMouse_RightButton | Aspect_VKeyFlags_SHIFT, AIS_MouseGesture_Pan);
  g.Bind(Aspect_VKeyMouse_RightButton | Aspect_VKeyFlags_CTRL, AIS_MouseGesture_Pan);
  g.Bind(Aspect_VKeyMouse_MiddleButton | Aspect_VKeyFlags_SHIFT, AIS_MouseGesture_RotateOrbit);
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
  view->SetBgGradientColors(rgb(0xf6f6f4), rgb(0xd9d8d3), Aspect_GradientFillMethod_Vertical, false);
  Graphic3d_RenderingParams& rp = view->ChangeRenderingParams();
  rp.NbMsaaSamples = 4;
  rp.IsAntialiasingEnabled = true;
  rp.TransparencyMethod = Graphic3d_RTM_BLEND_OIT;
  rp.Resolution = (unsigned int)(96.0 * devicePixelRatioF() + 0.5);
  if (qEnvironmentVariableIsEmpty("CHANGCAD_PHONG")) view->SetShadingModel(Graphic3d_TOSM_PBR);
  else view->SetShadingModel(Graphic3d_TOSM_FRAGMENT);
  view->Camera()->SetProjectionType(Graphic3d_Camera::Projection_Orthographic);
  view->SetProj(V3d_XposYnegZpos);

  for (Prs3d_TypeOfHighlight t : {Prs3d_TypeOfHighlight_Dynamic, Prs3d_TypeOfHighlight_LocalDynamic}) {
    Handle(Prs3d_Drawer) s = ctx->HighlightStyle(t);
    s->SetColor(rgb(BLUE2));
    s->SetDisplayMode(AIS_Shaded);
    s->SetTransparency(0.35f);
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
  cube->SetBoxColor(rgb(0xf4f3f0));
  cube->SetTextColor(rgb(0x16181d));
  cube->SetTransparency(0.1);
  cube->SetDrawAxes(Standard_True);
  cube->SetBoxSideLabel(V3d_Xpos, "ขวา");
  cube->SetBoxSideLabel(V3d_Xneg, "ซ้าย");
  cube->SetBoxSideLabel(V3d_Ypos, "หลัง");
  cube->SetBoxSideLabel(V3d_Yneg, "หน้า");
  cube->SetBoxSideLabel(V3d_Zpos, "บน");
  cube->SetBoxSideLabel(V3d_Zneg, "ล่าง");
  QString fontPath = MatLib::get().dataDir() + "/Prompt-Medium.ttf";
  if (!QFile::exists(fontPath)) QFile::copy(":/fonts/Prompt-Medium.ttf", fontPath);
  Handle(Font_FontMgr) fm = Font_FontMgr::GetInstance();
  Handle(Font_SystemFont) sf = fm->CheckFont(QDir::toNativeSeparators(fontPath).toUtf8().constData());
  if (!sf.IsNull()) {
    fm->RegisterFont(sf, Standard_True);
    cube->SetFont(sf->FontName());
  }
  cube->SetViewAnimation(ViewAnimation());
  cube->SetFixedAnimationLoop(false);
  cube->SetDuration(0.4);
  cube->SetTransformPersistence(new Graphic3d_TransformPers(Graphic3d_TMF_TriedronPers, Aspect_TOTP_RIGHT_UPPER,
                                                            Graphic3d_Vec2i(int(88 * devicePixelRatioF()), int(88 * devicePixelRatioF()))));
  ctx->Display(cube, Standard_False);

  setGrid(gridStep, gridExtent, snapStep);
  view->MustBeResized();
  needFull = true;
}

void Viewer::setGrid(double step, double extent, double snap) {
  gridStep = step;
  gridExtent = extent;
  snapStep = snap;
  if (ctx.IsNull()) return;
  for (auto& o : gridObjs) ctx->Remove(o, false);
  gridObjs.clear();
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
    fitAll();
  }
  if (needFull) {
    view->Invalidate();
    needFull = false;
  } else {
    view->InvalidateImmediate();
  }
  FlushViewEvents(ctx, view, Standard_True);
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
  for (auto& a : bodyAis) ctx->Remove(a, false);
  bodyAis.clear();
  for (auto& a : sketchAis) ctx->Remove(a, false);
  sketchAis.clear();
  regionOf.clear();

  for (const Body& b : model->bodies) {
    if (!b.visible || !model->shape.contains(b.id)) continue;
    const TopoDS_Shape& s = model->shape[b.id];
    if (s.IsNull()) continue;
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
    ctx->Display(p, styleMode == 2 ? AIS_WireFrame : AIS_Shaded, 0, Standard_False);
    if (b.id == selBody) ctx->HilightWithColor(p, ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
    bodyAis[b.id] = p;
  }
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
    case Tool::Move:
    case Tool::JFix:
    case Tool::Couple: whole = true; break;
    case Tool::Mate:
    case Tool::JRevolve:
    case Tool::JSlide: faces = edges = true; break;
  }
  for (auto& a : bodyAis) {
    ctx->Deactivate(a);
    if (whole) ctx->Activate(a, 0);
    if (faces) ctx->Activate(a, AIS_Shape::SelectionMode(TopAbs_FACE));
    if (edges) ctx->Activate(a, AIS_Shape::SelectionMode(TopAbs_EDGE));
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
  selBody = id;
  if (ctx.IsNull()) return;
  for (auto it = bodyAis.begin(); it != bodyAis.end(); ++it) {
    if (it.key() == id) ctx->HilightWithColor(it.value(), ctx->HighlightStyle(Prs3d_TypeOfHighlight_Selected), Standard_False);
    else ctx->Unhilight(it.value(), Standard_False);
  }
  redraw();
}

void Viewer::fitAll() {
  if (view.IsNull()) return;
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
  view->SetProj(o[std::clamp(which, 0, 5)]);
  fitAll();
}

void Viewer::setStyle(int s) {
  styleMode = s;
  refresh();
}

void Viewer::setProjection(bool persp) {
  if (view.IsNull()) return;
  view->Camera()->SetProjectionType(persp ? Graphic3d_Camera::Projection_Perspective : Graphic3d_Camera::Projection_Orthographic);
  fitAll();
}

bool Viewer::grab(QImage& out, int w, int h) {
  if (view.IsNull()) return false;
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
  if (az >= ax * 0.6 && az >= ay * 0.6) return p;  // ground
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
  if (snapStep <= 0) return p;
  return QPointF(std::round(p.x() / snapStep) * snapStep, std::round(p.y() / snapStep) * snapStep);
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

// ---------------------------------------------------------------- previews
void Viewer::showPreview(const TopoDS_Shape& s, bool solid, const Quantity_Color& c) {
  if (ctx.IsNull()) return;
  needFull = true;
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
    preview->SetZLayer(Graphic3d_ZLayerId_Top);
  }
  if (ctx->IsDisplayed(preview)) {
    ctx->SetDisplayMode(preview, solid ? AIS_Shaded : AIS_WireFrame, Standard_False);
    ctx->Redisplay(preview, Standard_False);
  } else {
    ctx->Display(preview, solid ? AIS_Shaded : AIS_WireFrame, -1, Standard_False);
  }
}

void Viewer::clearPreview() {
  if (!preview.IsNull() || !preview2.IsNull()) needFull = true;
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
  if (cur == Tool::Rect) {
    s.t = "rect";
    s.v[0] = a0.x();
    s.v[1] = a0.y();
    s.v[2] = a1.x() - a0.x();
    s.v[3] = a1.y() - a0.y();
  } else if (cur == Tool::Circle) {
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
  switch (cur) {
    case Tool::Select: return "คลิกชิ้นงานเพื่อเลือก · ลากที่ว่างหรือเมาส์ขวาเพื่อหมุนมุมมอง · ปุ่มกลางเลื่อน · ล้อเมาส์ซูม";
    case Tool::Rect: return "คลิกบนพื้นหรือบนหน้าชิ้นงานเป็นมุมแรก แล้วคลิกมุมตรงข้าม · พิมพ์ 80,60 แล้ว Enter ได้ขนาดเป๊ะ";
    case Tool::Circle: return "คลิกจุดศูนย์กลางแล้วลากออก · พิมพ์เส้นผ่านศูนย์กลาง แล้ว Enter";
    case Tool::Poly: return QString("คลิกจุดศูนย์กลางแล้วลากออก · พิมพ์ 20,6 = รัศมี 20 หกเหลี่ยม (ตอนนี้ %1 เหลี่ยม)").arg(vPolyN);
    case Tool::Line: return "คลิกทีละจุด กลับมาคลิกจุดแรกเพื่อปิดรูป หรือกด Enter · พิมพ์ความยาวแล้ว Enter ได้";
    case Tool::Push: return "คลิกพื้นที่ภาพร่างหรือหน้าเรียบของชิ้นงาน แล้วลาก ขึ้น = เพิ่มเนื้อ ลง = เจาะ · หรือคลิกแล้วพิมพ์ระยะ Enter";
    case Tool::Revolve: return "วาดครึ่งหน้าตัดไว้ด้านขวาของแกน แล้วคลิกพื้นที่ภาพร่าง ระบบหมุนรอบขอบซ้าย 360° ให้ · เปลี่ยนแกนและมุมได้ในแผงค่า";
    case Tool::Fillet: return QString("คลิกขอบทีละเส้น หรือคลิกหน้าเพื่อเลือกขอบรอบหน้านั้น แล้วพิมพ์รัศมี กด Enter (ตอนนี้ R%1)").arg(fmt(vFillet));
    case Tool::Chamfer: return QString("คลิกขอบที่จะลบเหลี่ยม แล้วพิมพ์ระยะ กด Enter (ตอนนี้ %1 มม.)").arg(fmt(vChamfer));
    case Tool::Shell: return QString("คลิกหน้าที่จะเปิดออก แล้วพิมพ์ความหนาผนัง กด Enter (ตอนนี้ %1 มม.)").arg(fmt(vShell));
    case Tool::Hole: return QString("คลิกบนหน้าชิ้นงานตรงจุดที่จะเจาะ ได้รูทะลุ Ø%1 · พิมพ์ขนาดใหม่ก่อนคลิกได้").arg(fmt(vHole));
    case Tool::Gear: return "คลิกบนพื้นหรือหน้าชิ้นงานเพื่อวางเฟือง แล้วแก้จำนวนฟัน โมดูล ความหนาในแผงค่า";
    case Tool::Brick: return "คลิกเพื่อวางตัวต่อ 2×4 แล้วปรับจำนวนปุ่มได้ในแผงค่า";
    case Tool::Wall: return QString("คลิกจุดต่อกันเป็นแนวผนัง กด Enter หรือดับเบิลคลิกเพื่อจบ · หนา %1 สูง %2 มม.").arg(fmt(vWallTh), fmt(vWallH));
    case Tool::Paint: return "เลือกวัสดุจากแผงขวา แล้วคลิกชิ้นงานที่จะใส่";
    case Tool::Measure: return "คลิก 2 จุดบนชิ้นงานหรือพื้นเพื่อวัดระยะ";
    case Tool::Move: return "คลิกชิ้นงาน แล้วลากลูกศรเพื่อเลื่อน หรือลากวงแหวนเพื่อหมุน · ชิ้นที่ยึดติดอยู่จะไปด้วย";
    case Tool::Mate: return "คลิกหน้าของชิ้นที่จะย้าย แล้วคลิกหน้าของชิ้นที่จะไปประกบ · หน้าเรียบคู่หน้าเรียบ = แปะชิด · หน้ากลมคู่หน้ากลม = สวมแกนเดียวกัน";
    case Tool::JRevolve: return "คลิกหน้ากลม ขอบวงกลม หรือหน้าเรียบของชิ้นงาน เพื่อให้ชิ้นนั้นหมุนรอบแกนนั้น · คลิกขอบตรงได้แกนแบบบานพับ";
    case Tool::JSlide: return "คลิกหน้าเรียบ (เลื่อนตั้งฉากกับหน้า) หรือขอบตรง / หน้ากลม (เลื่อนตามแนว) ของชิ้นที่จะเลื่อน";
    case Tool::JFix: return "คลิกชิ้นที่จะยึด แล้วคลิกชิ้นที่ให้มันติดไปด้วย (เช่น เฟืองติดเพลา)";
    case Tool::Couple: return "คลิกชิ้นที่ขับ แล้วคลิกชิ้นที่หมุนตาม (ต้องมีข้อต่อทั้งคู่) · เฟืองคิดอัตราทดจากจำนวนฟันให้ · เฟืองกับเฟืองสะพาน = แร็คแอนด์พิเนียน";
  }
  return QString();
}

void Viewer::sayHint() {
  static const char* names[] = {"เลือก", "สี่เหลี่ยม", "วงกลม", "หลายเหลี่ยม", "เส้น", "ดึง / ดัน", "กลึง", "ลบมุมมน",
                                "ลบเหลี่ยม", "เปลือกบาง", "รูเจาะ", "เฟือง", "ตัวต่อ", "ผนัง", "ใส่วัสดุ", "วัดระยะ",
                                "ย้าย / หมุน", "ประกบ", "ข้อต่อหมุน", "ข้อต่อเลื่อน", "ยึดติด", "ขบกัน"};
  emit hint(QString::fromUtf8(names[int(cur)]), toolHint());
}

void Viewer::cancel() {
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
  QPoint pos = e->position().toPoint();
  pressPos = pos;
  QPoint d = dev(pos);
  Aspect_VKeyFlags fl = qtMods(e->modifiers());
  if (e->button() != Qt::LeftButton) {
    UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
    return;
  }
  if (!model || ctx.IsNull()) return;
  Hit h = hitTest(pos);
  if (qEnvironmentVariableIsSet("CHANGCAD_DEBUG")) qDebug("press tool=%d hit=%d body=%d sketch=%d hasP=%d", int(cur), int(h.k), h.body, h.sketch, int(h.hasP));
  if (h.k == Hit::Cube) {
    cube->HandleClick(Handle(AIS_ViewCubeOwner)::DownCast(h.owner));
    update();
    return;
  }
  if (asmMode) {
    if (!asmPress(h, d)) {
      // empty space: orbit like the right button
      leftOrbit = true;
      UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), Aspect_VKeyMouse_RightButton, fl, false);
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
        emit bodyPicked(h.body);
      } else {
        leftOrbit = true;
        UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), Aspect_VKeyMouse_RightButton, fl, false);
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
        a0 = a1 = snap(dPlane.uv(p));
        stage = 1;
      } else {
        gp_Pnt p;
        if (rayPlane(pos, dPlane, p)) a1 = snap(dPlane.uv(p));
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
        path = {snap(dPlane.uv(p))};
        stage = 1;
      } else {
        if (!rayPlane(pos, dPlane, p)) break;
        QPointF q = snap(dPlane.uv(p));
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
    case Tool::Hole: {
      Plane3 pl;
      if (h.k != Hit::Face || !Model::facePlane(h.face, pl)) {
        setStatus("คลิกบนหน้าเรียบของชิ้นงาน");
        break;
      }
      gp_Pnt p = h.hasP ? h.p : Model::faceRef(h.face).c;
      QPointF q = pl.uv(p);
      double s = 0.5;
      q = QPointF(std::round(q.x() / s) * s, std::round(q.y() / s) * s);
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
      QPointF q = snap(pl.uv(p));
      Feature f;
      f.type = cur == Tool::Gear ? FT::Gear : FT::Brick;
      f.pl = pl;
      f.pl.o = pl.at(q.x(), q.y());
      f.th = 10;
      emit commit(f);
      break;
    }
    case Tool::Measure: {
      gp_Pnt p;
      if (h.hasP) p = h.p;
      else if (!rayPlane(pos, defaultPlane(), p)) break;
      if (measure.size() >= 2) measure.clear();
      measure.push_back(p);
      if (measure.size() == 2) {
        gp_Pnt a = measure[0], b = measure[1];
        if (a.Distance(b) > 1e-9) showPreview(BRepBuilderAPI_MakeEdge(a, b).Edge(), false, rgb(ORANGE));
        setStatus(QString("ระยะ %1 มม.  (X %2  Y %3  Z %4)")
                      .arg(fmt(a.Distance(b)), fmt(b.X() - a.X()), fmt(b.Y() - a.Y()), fmt(b.Z() - a.Z())));
      } else {
        clearPreview();
        setStatus("คลิกจุดที่สอง");
      }
      break;
    }
  }
  redraw(false);
}

void Viewer::mouseMoveEvent(QMouseEvent* e) {
  QPoint pos = e->position().toPoint();
  QPoint d = dev(pos);
  Aspect_VKeyFlags fl = qtMods(e->modifiers());
  if (leftOrbit) {
    UpdateMousePosition(Graphic3d_Vec2i(d.x(), d.y()), Aspect_VKeyMouse_RightButton, fl, false);
    update();
    return;
  }
  if (e->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
    UpdateMousePosition(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
    return;
  }
  if (!model || ctx.IsNull()) return;

  if (manipDrag) {
    manip->ProcessDragging(ctx, view, ctx->DetectedOwner(), Graphic3d_Vec2i(d.x(), d.y()), Graphic3d_Vec2i(d.x(), d.y()),
                           AIS_DragAction_Update);
    redraw(false);
    return;
  }
  if (asmMode) {
    hitTest(pos);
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

  if (stage == 1) {
    // while drawing, the hover highlight would hide the rubber band
    if (ctx->HasDetected()) ctx->ClearDetected(Standard_False);
  } else {
    hitTest(pos);  // hover highlight
  }
  if (stage == 1) {
    gp_Pnt p;
    if (rayPlane(pos, dPlane, p)) {
      QPointF q = snap(dPlane.uv(p));
      if (cur == Tool::Rect || cur == Tool::Circle || cur == Tool::Poly) {
        a1 = q;
        Feature f;
        f.pl = dPlane;
        f.shapes = {currentShape()};
        showPreview(Model::sketchShape(f), false, rgb(BLUE));
        if (cur == Tool::Rect) setStatus(QString("%1 × %2 มม.").arg(fmt(std::abs(a1.x() - a0.x())), fmt(std::abs(a1.y() - a0.y()))));
        else if (cur == Tool::Circle) setStatus(QString("Ø %1 มม.").arg(fmt(2 * QLineF(a0, a1).length())));
        else setStatus(QString("รัศมี %1 มม. · %2 เหลี่ยม").arg(fmt(QLineF(a0, a1).length())).arg(vPolyN));
      } else if (cur == Tool::Line || cur == Tool::Wall) {
        BRepBuilderAPI_MakePolygon mp;
        for (const QPointF& k : path) mp.Add(dPlane.at(k.x(), k.y()));
        mp.Add(dPlane.at(q.x(), q.y()));
        if (mp.IsDone()) showPreview(mp.Wire(), false, rgb(BLUE));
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
    UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), Aspect_VKeyMouse_NONE, fl, false);
    if ((pos - pressPos).manhattanLength() < 4) emit bodyPicked(0);
    update();
    return;
  }
  if (e->button() != Qt::LeftButton) {
    UpdateMouseButtons(Graphic3d_Vec2i(d.x(), d.y()), qtButtons(e->buttons()), fl, false);
    update();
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
        preview2->SetZLayer(Graphic3d_ZLayerId_Top);
        ctx->Display(preview2, AIS_Shaded, -1, Standard_False);
        needFull = true;
      }
    }
  }
  redraw(false);
}

void Viewer::mouseDoubleClickEvent(QMouseEvent* e) {
  if (e->button() != Qt::LeftButton) return;
  if (stage == 1 && cur == Tool::Wall && path.size() >= 2) finishPath(false);
  else if (stage == 1 && cur == Tool::Line && path.size() >= 3) finishPath(true);
}

void Viewer::wheelEvent(QWheelEvent* e) {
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
  switch (cur) {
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
    default:
      break;
  }
  emit editLast(text);
  return true;
}

void Viewer::enter() {
  switch (cur) {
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
