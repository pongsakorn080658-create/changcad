// ChangCAD - 3D view: OpenCascade viewer embedded in a native Qt window, tools and picking.
#pragma once

#include <QMap>
#include <QRectF>
#include <QWidget>

#include <functional>

#include <AIS_InteractiveContext.hxx>
#include <AIS_Manipulator.hxx>
#include <AIS_Shape.hxx>
#include <AIS_RubberBand.hxx>
#include <AIS_ViewController.hxx>
#include <AIS_ViewCube.hxx>
#include <Bnd_Box.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>
#include <Graphic3d_ClipPlane.hxx>

#include "Model.h"

struct Mat;

enum class Tool {
  Select, Rect, Circle, Poly, Line, Push, Revolve, Fillet, Chamfer, Shell, Hole, Gear, Brick, Wall, Paint, Measure,
  // assembly page (Move also works on the design page)
  Move, Mate, JRevolve, JSlide, JFix, Couple,
  // design page: copy, building, aluminium and sheet tools
  Copy, Column, Beam, SteelCol, SteelBeam, Plate, Weld, Slab, Drop, AluProfile, Curtain, Glass, Panel, Sheet,
  // design page: turning and mirroring parts
  Rotate, Mirror,
  // architecture: small concrete column inside a brick wall
  TieCol,
  // every page: cut an opening or a hole into walls, aluminium, panels (ตัดเจาะ)
  Cut,
  // kits: stairs, spiral stairs, door / window sets, composite cladding, aluminium notch and drill, cut list
  Stair, Spiral, DoorWin, Clad, Notch, Drill, CutList,
  // aluminium: corner joints, dividing a frame into bays, the profile library, the wind check
  Corner, Divide, ProfLib, Wind, Stretch,
  // every page: a section plane put where it is clicked (a face, or a line of two points)
  Section,
  // architecture: a roof on a rectangle (prefab steel trusses, purlins, sheet, gutters)
  Roof,
  // aluminium: reinforcement steel inside a mullion / transom / profile
  Reinf,
  // composite: a steel arm from the frame into the wall (angle + anchors); cut a part around another one (a column)
  Arm, CutAround,
  // aluminium: a steel angle (stocked size) on a curtain wall mullion, held to the slab / beam
  Angle
};

class BodyPrs;
class PlanPrs;

// a point found by snapping, like other CAD programs: end, middle, centre, crossing, on an edge or face,
// on a plan line, along an axis from the last point, or on the grid
struct SnapPt {
  enum K { None, Grid, End, Mid, Center, Int, OnEdge, OnFace, Axis, Free } k = None;
  gp_Pnt p;
  int axis = -1;      // on the X / Y / Z line through the base point
  bool plan = false;  // found on the CAD plan
  bool locked = false;  // held on an axis by the arrow keys or Shift
  int body = 0;
};

class Viewer : public QWidget, public AIS_ViewController {
  Q_OBJECT
public:
  explicit Viewer(QWidget* parent = nullptr);
  ~Viewer() override;

  void setModel(Model* m) { model = m; }
  // the way the view looks (into the screen) and up the screen
  void viewDirs(gp_Dir& eye, gp_Dir& up) const {
    if (view.IsNull()) return;
    eye = view->Camera()->Direction();
    up = view->Camera()->Up();
  }
  void refresh();                         // re-create 3D objects from the model's last rebuild
  void showDims();                        // redraw the kept dimension lines
  void setTool(Tool t);
  Tool tool() const { return cur; }
  void cancel();
  void ctrlKey(bool down);       // Ctrl pressed / released (Move tool: copy)
  void otherKey() { ctrlTap = false; }
  bool typed(const QString& text);        // value typed in the hint bar; true if a tool used it
  void enter();                           // Enter key without a value
  void fitAll(bool smooth = true);
  // a fixed camera for checks: looking from eye at target, `width` mm across the view
  void lookAt(const gp_Pnt& eye, const gp_Pnt& target, double width);
  // easy on the eyes: how fast Shift + wheel-button drag turns the view (1 = as before), and whether view changes
  // glide there (a third of a second) instead of jumping
  void setComfort(double orbitSpeed, bool smoothViews);
  void setViewDir(int which);             // 0 iso, 1 top, 2 front, 3 right, 4 left, 5 back
  void setStyle(int s);                   // 0 shaded + edges, 1 shaded, 2 wireframe
  void setProjection(bool perspective);
  void setSectionCut(int axis, double ratio);  // 0=off, 1=Z(ตัดนอน), 2=X(ตัดตั้ง X), 3=Y(ตัดตั้ง Y), 4=ตามที่คลิก
  void flipSection();                          // keep the other side of the cut
  void setCustomSection(const gp_Pln& pln, bool awayFromEye);  // cut along any plane (the section tool)
  int sectionAxis() const { return clipAxis; }
  bool sectionFlipped() const { return clipFlip; }
  void set2DMode(bool on);
  bool is2DMode() const { return mode2D; }
  void setPaintMaterial(const QString& id) { paintMat = id; }
  void setSelectedBody(int id);
  void setSelectedBodies(const QVector<int>& ids);   // several parts picked (box, Ctrl / Shift click)
  int selectedBody() const { return selBody; }
  const QVector<int>& selectedBodies() const { return selMany; }
  QVector<int> groupOf(int body) const;   // what moves with this part: its set, or all picked parts
  void setGrid(double step, double extent, double snap);
  // the level new parts are drawn on (mm above the plan level; the grid moves there), and whether the
  // first point of a new part takes the height of a point snapped on a part (top of a column, slab edge)
  void setDrawLevel(double z, bool followSnap);
  double drawLevel() const { return tp.value("work.z", 0); }
  bool drawFollowsSnap() const { return tp.value("work.snapz", 1) > 0.5; }
  void setGridShown(bool on);  // F7: show or hide the grid lines
  bool gridShown() const { return gridOn; }
  void showSketch(int fid) { focusSketch = fid; }
  bool grab(QImage& out, int w, int h);
  QString toolHint() const;

  // assembly page: parts at their assembly positions, joints, playback
  void setAssembly(bool on);
  bool assembly() const { return asmMode; }
  void setTime(double t);                 // playback time in seconds; moves the parts
  double time() const { return asmT; }
  void setExplode(double k);              // 0 = assembled, 1 = spread apart
  double explode() const { return explodeK; }
  // undo-able assembly edit: the main window saves an undo step, runs the edit, then refreshes
  std::function<void(const QString& what, std::function<void()> edit)> onAsmEdit;

  double vFillet = 2, vChamfer = 1, vShell = 2, vHole = 6;
  int vPolyN = 6;
  double vWallTh = 150, vWallH = 2800;

  // settings of the building, aluminium and sheet tools (shown in the side panel while a tool is on)
  QMap<QString, double> tp;
  QMap<QString, QString> ts;
  double planLevel() const;               // level of the visible plan (tools measure heights from it)
  void plansChanged();                    // plans or their visible layers changed
  void startPlanMove(int planId);         // move a CAD drawing: a point on it, then where that point goes
  void axisKey(int key);                  // arrow keys: lock to X (right), Y (left), Z (up); down unlocks
  bool busy() const;                      // in the middle of drawing / moving (Esc cancels)
  bool editingVertex() const { return false; }
  void setLightPlan(bool on) { planOnDark = !on; }
  void refreshHint() { sayHint(); }
  bool isBuildTool() const { return buildTool(); }

signals:
  void commit(Feature f);                 // add a new feature
  void appendShape(int sketchId, SkShape s);
  void bodyPicked(int bodyId);
  void paintBody(int bodyId);
  void hint(const QString& title, const QString& text);
  void status(const QString& s);
  void editLast(QString text);
  void commitMany(QVector<Feature> fs, QString what);  // several steps as one undo step (arrays of copies)
  void toolSettingsChanged();             // a typed value changed a tool setting
  void addDim(Dim d);                     // a dimension line to keep in the work
  void pickMany(QVector<int> ids, int mode);   // parts picked by a box or a click with Ctrl / Shift: 0 replace, 1 add, 2 toggle
  void contextAt(int body, QPoint global);    // right click (no drag) on a part or on empty space
  void stretchMember(int body, int end, double len);
  void stretchFace(int body, gp_Pnt p, gp_Dir d, double dist);  // a face of a panel / wall / piece pulled dist mm
  void sectionChanged(int axis, int percent);  // the cut moved by the section tool (for the bottom bar)
  void planMoved(int planId, gp_Vec by);  // a CAD drawing moved by two points  // stretch / shorten a member at one end to a new length
  void divideAt(int feat, double x, double y);  // a click on a door / window frame with the divide tool (mm from its bottom left)
  void transomPicked();                           // a curtain wall transom picked for changing (divide tool)
  void editFeature(Feature f, QString what);     // a step changed in place (as one undo step)

protected:
  QPaintEngine* paintEngine() const override { return nullptr; }
  void paintEvent(QPaintEvent*) override;
  void resizeEvent(QResizeEvent*) override;
  void showEvent(QShowEvent*) override;
  void mousePressEvent(QMouseEvent*) override;
  void mouseReleaseEvent(QMouseEvent*) override;
  void mouseMoveEvent(QMouseEvent*) override;
  void mouseDoubleClickEvent(QMouseEvent*) override;
  void wheelEvent(QWheelEvent*) override;
  void handleViewRedraw(const Handle(AIS_InteractiveContext)& ctx, const Handle(V3d_View)& view) override;
  // turning the view: about the part under the mouse, or (nothing there) about the middle of the screen at the
  // parts' depth, so the model never swings off the screen; at the speed set
  bool PickPoint(gp_Pnt& p, const Handle(AIS_InteractiveContext)& c, const Handle(V3d_View)& v, const Graphic3d_Vec2i& at,
                 bool stick) override;
  void handleOrbitRotation(const Handle(V3d_View)& v, const gp_Pnt& p, bool lockZUp) override;

private:
  struct Hit {
    enum K { None, Face, Edge, Body, Region, Cube, Manip } k = None;
    int body = 0, sketch = 0, region = -1;
    TopoDS_Face face;
    TopoDS_Edge edge;
    gp_Pnt p;
    bool hasP = false;
    Handle(SelectMgr_EntityOwner) owner;
  };

  void initOcc();
  void applyModes();
  void redraw(bool full = true);
  Hit hitTest(const QPoint& pos);
  bool faceOn(const QVector<int>& bodies, const QPoint& pos, Hit& out);  // a face of these parts under the mouse
  // move / rotate / mirror with "only the piece clicked": a part made of many pieces gives up the piece under the mouse
  // (taken out into a part of its own by onDetach) and the tool goes on with it
  int pieceFirst(int body, const QPoint& pos);
public:
  std::function<int(int, const TopoDS_Shape&)> onDetach;  // the window takes a piece out of a part: the new part (0 none)
  TopoDS_Shape pieceAt(int body, const QPoint& pos);       // the piece (solid) of a many-piece part under the mouse
private:
  bool ray(const QPoint& pos, gp_Pnt& o, gp_Dir& d) const;
  bool rayPlane(const QPoint& pos, const Plane3& pl, gp_Pnt& out) const;
  Plane3 defaultPlane() const;
  QPointF snap(QPointF p) const;
  double gridSnap() const;
  bool sketchTool() const;
  void sketchMove(const QPoint& pos);
  void showPreview(const TopoDS_Shape& s, bool solid, const Quantity_Color& c);
  void clearPreview();
  void showPicks();
  void clearPicks();
  SkShape currentShape() const;
  void finishPath(bool closed);
  void commitPush(double d);
  void sayHint();
  void setStatus(const QString& s) { emit status(s); }
  QPoint dev(const QPointF& p) const;

  // snapping
  struct BodySnap {
    QVector<gp_Pnt> ends, mids, centers;
    QVector<QVector<gp_Pnt>> polys;
    Bnd_Box box;
  };
  const BodySnap& bodySnap(int id);
  SnapPt snapAt(const QPoint& pos, const Plane3* plane, const gp_Pnt* base, int skipBody = 0, bool planOnly = false);
  bool snapUV(const QPoint& pos, const Plane3& pl, QPointF& uv, const QPointF* baseUV = nullptr);
  void showSnap(const SnapPt& s, const gp_Pnt* base);
  void clearSnap();
  QString snapName(const SnapPt& s) const;
  Plane3 levelPlane(double dz) const;     // horizontal plane at the drawing level + dz
  double drawBase() const;                // plan level + drawing level
  bool followSnapZ() const;               // a new part's first point takes a snapped point's height
  static bool realSnap(const SnapPt& s);  // a point on a part (corner, end, middle, centre), not on a plan
  void placeGrid();
  void showPath3(const QVector<gp_Pnt>& pts, const gp_Pnt* cur, bool closed);
  // building tools
  bool buildPress(const Hit& h, const QPoint& pos);
  // kits (ViewerKits.cpp)
  bool kitTool() const;
  bool kitPress(const Hit& h, const QPoint& pos);
  bool armFeature(const Hit& h, Feature& f) const;  // the arm from the first point square into the face under the mouse
  bool cutAroundPress(const Hit& h);
  void kitMove(const QPoint& pos);
  QString kitHint() const;
  void divideHover(const QPoint& pos);
  Feature roofFeature(const gp_Pnt& a, const gp_Pnt& b) const;
  bool pickFirst() const { return !asmMode && (cur == Tool::Cut || cur == Tool::Notch || cur == Tool::Drill); }
  void stretchMove(const QPoint& pos);
  // moving a CAD drawing by two points: picked on it, then where it goes (it follows the mouse)
  int planMoveId = 0, planMoveStage = 0;
  gp_Pnt planMoveFrom;
  gp_Trsf planMoveTrsf;
  int snapOnlyPlan = 0, snapSkipPlan = 0;  // snapping on one drawing only / on all but one
  bool planMovePoint(const QPoint& pos, gp_Pnt& p);
  void planMovePress(const QPoint& pos);
  void planMoveHover(const QPoint& pos);
  // stretch tool: the part, which end, that end now (world), outward along the member, length now / new
  int strBody = 0, strEnd = -1;
  gp_Pnt strP;
  gp_Dir strD = gp_Dir(1, 0, 0), strX = gp_Dir(0, 1, 0), strY = gp_Dir(0, 0, 1);
  QRectF strEnv;
  double strLen0 = 0, strLen = 0;
  Feature stairFeature(const gp_Pnt& o, const gp_Dir& d) const;
  void buildMove(const QPoint& pos, Qt::KeyboardModifiers mods);
  void finishBuild(bool closed);
  bool pathTool() const;
  int panelMode() const;  // ACP / sheet: 0 click to place, 1 four corners in a frame, 2 drawn by its section
  bool panelFinish(Feature& f, bool quiet = false);
  void panelPreview(const gp_Pnt* curP);  // the sheet the corners clicked so far (+ the mouse) would make, corners marked
  bool path3d() const;
  void commitMove(int body, const gp_Trsf& t, bool copy);
  void previewMove(int body, const gp_Trsf& t, bool copy);
  void endMovePreview();
  // the CAD line under the mouse (and the lines joined on to it) in the model: a plan's lines on level z, a
  // section's or elevation's where they stand
  bool planChain(const QPoint& pos, double z, bool whole, QVector<gp_Pnt>& out, bool* standing = nullptr);
  QVector<Feature> trussFeatures(const gp_Pnt& A, const gp_Pnt& B);  // the bars of a truss as steel members, one group
  bool planLoop(const QPoint& pos, SkShape& out, double maxArea, double* area = nullptr, gp_Pnt* centre = nullptr,
                const Plane3* plane = nullptr);
  QStringList planHidden(const PlanRef& r) const;
  bool buildTool() const;
  gp_Pnt toolPoint(const QPoint& pos, const Plane3& pl, SnapPt* s = nullptr);
  void buildClick(const gp_Pnt& p);
  bool typedBuild(const QVector<double>& n, const QString& text);
  void moveStatus(const gp_Vec& v, bool copy);
  QString toolHintBuild() const;

  // assembly
  bool asmPress(const Hit& h, const QPoint& d);
  gp_Trsf bodyLoc(int id) const;
  TopoDS_Shape toAsm(int body, const TopoDS_Shape& detected) const;
  void updateLocations();
  void showJointAxes();
  void clearJointAxes();
  void attachManip(int bodyId);
  void detachManip();
  void showAsmPick(const TopoDS_Shape& s);
  void asmEdit(const QString& what, std::function<void()> edit);

  Model* model = nullptr;
  Handle(V3d_Viewer) viewer;
  Handle(V3d_View) view;
  Handle(AIS_InteractiveContext) ctx;
  Handle(Graphic3d_ClipPlane) clipPlane;
  int clipAxis = 0;
  double clipRatio = 0.5;
  bool clipFlip = false;
  // section tool: 0 waiting, 1 a face picked (the cut follows the mouse along its normal), 2 the first point of a line
  int secStage = 0;
  // divide tool on a curtain wall: the first point of a two-point transom
  int cwFid = 0;
public:
  // the divide tool's picked transom (mode 5): its wall, side, bay and centre before any change
  bool cwSelVent = false;  // the pick is the window / door of the cell (cwSelOrg = its bottom transom), not a transom
  bool cwSelPane = false;  // the pick is the glass of the cell (cwSelOrg = its bottom transom)
  bool cwSelUp = false;    // the pick is a mullion / short upright (at cwUpS, cwUpZ along the wall)
  double cwUpS = 0, cwUpZ = 0;
  int cwSelF = 0, cwSelSide = -1, cwSelBay = -1;
  double cwSelOrg = 0;
  int cwBrkK = -1, cwBrkLv = -1, cwBrkSd = 0;  // the bracket picked (divide tool, brackets): its line, level, angle
  QString cwFamilyName() const;  // the window / door set the divide tool puts into a stick wall's cell
  void showCwSel();
  // fab marks: the mark of the piece at a point on a part (empty: none), shown by the mouse and on a click; labels on
  // every piece (empty: none)
  std::function<QString(int body, const gp_Pnt& p)> markText;
  void setMarkLabels(const QVector<QPair<gp_Pnt, QString>>& labels);
  // a click on a piece inside a part of many pieces (a curtain wall's frame): every copy of that piece type (same fab
  // mark), placed, and what it is · empty: the whole part as before
  std::function<QVector<TopoDS_Shape>(int body, const gp_Pnt& p, QString* what)> typeShapes;
  bool pointOnBody(int body, const QPoint& pos, gp_Pnt& p) {
    Hit h;
    if (!faceOn({body}, pos, h) || !h.hasP) return false;
    p = h.p;
    return true;
  }
  int typeHiBody = 0;  // the part whose piece type is picked (shown alone, not the whole part)
  QString typeHiWhat;
  void clearTypeHi();
private:
  Handle(AIS_Shape) typeHi;
  void showTypeHi(int body, const QVector<TopoDS_Shape>& shapes);
  QVector<Handle(AIS_InteractiveObject)> markObjs;
  QString markTipLast;
  double cwS = 0, cwZ = 0;
  int curtainHit(const QPoint& pos, double& s, double& z);
  // a two-point transom's point: snapped (CAD lines of a plan / section / elevation, corners, mid points) on the wall's
  // plane at (s, z), then put on the wall; true when it snapped to something
  bool curtainSnap(const Feature& f, const QPoint& pos, double& s, double& z);
  bool cwSnapped = false;  // the point just given came from a snap (kept exact, not rounded)
  bool curtainDivide(const Feature& f, double s, double z, Feature& g, double line[4], QString& what);
  gp_Pln secFace, secPln{gp_Pnt(0, 0, 0), gp_Dir(0, 0, -1)};
  gp_Pnt secA;
  double secOff = 0;
  void sectionMove(const QPoint& pos);
  bool sectionRange(const gp_Dir& n, double& d0, double& d1, gp_Pnt* centre = nullptr, double* size = nullptr) const;
  void showSectionPlane(const gp_Pln& pln);
  bool mode2D = false;
  Handle(AIS_ViewCube) cube;
  QVector<Handle(AIS_InteractiveObject)> gridObjs;
  QMap<int, Handle(BodyPrs)> bodyAis;
  QMap<int, TopoDS_Shape> shownShape;  // what each part's drawing was made from (kept while it is the same)
  QMap<int, QString> shownMat;
  int shownStyle = -1;
  bool shownAsm = false;
  QVector<Handle(AIS_InteractiveObject)> sketchAis;
  QMap<AIS_InteractiveObject*, QPair<int, int>> regionOf;  // region object -> (sketch, index)
  Handle(AIS_Shape) preview, preview2, pickAis;
  bool needFull = true;
  // layers redrawn on their own (cursor marks, rubber bands, ghosts): moving the mouse never repaints the whole scene
  Graphic3d_ZLayerId liveLayer = Graphic3d_ZLayerId_Top, liveTopLayer = Graphic3d_ZLayerId_Topmost;
  int styleMode = 0;

  Tool cur = Tool::Select;
  int stage = 0;
  int cutBody = 0;                  // cut tool: the part whose face was clicked
  bool cutRound() const { return std::lround(tp.value("cut.kind")) == 1; }
  bool cutLine() const { return std::lround(tp.value("cut.kind")) == 2; }  // a line at any angle: cut one side off
  int cutAxis() const { return cutLine() ? int(std::lround(tp.value("cut.axis"))) : 0; }  // square to an axis (stage 3)
  // the cut square to the chosen axis under the mouse: at a distance from the piece's edge, or where the mouse is
  bool cutAxisFeature(const QPoint& pos, Feature& f, QString* say);
  double cutAxisTyped = -1;  // a distance typed for this cut (else the panel's)
  int cutSide = 0;                  // line cut: the side shown as cut off (+1 / -1), 0 = none yet
  void cutCommit(const SkShape& s);
  void cutLineMove(const QPoint& pos);
  void cutLineCommit(const QPointF& side);
  Plane3 dPlane;
  int dHost = 0;
  QPointF a0, a1;
  QVector<QPointF> path;
  QPoint pressPos;
  bool leftOrbit = false;
  // the view gliding from where it was to where it was just set
  void glideFrom(const Handle(Graphic3d_Camera)& from);
  void stopGlide();
  class QVariantAnimation* glide = nullptr;
  double orbitK = 0.8;
  bool smoothViews = true;
  bool hasCursor = false;

  // push / pull
  bool pushActive = false, pushDragging = false;
  bool pushFromFace = false;
  int pushBody = 0, pushSketch = 0;
  QPointF pushPick;
  FaceRef pushRef;
  TopoDS_Shape pushSrc;
  gp_Pnt pushP;
  gp_Dir pushN;
  double pushD = 0;

  // picked edges / faces for fillet, chamfer, shell
  int pickBody = 0;
  QVector<TopoDS_Edge> pickEdges;
  QVector<TopoDS_Face> pickFaces;

  QVector<gp_Pnt> measure;
  gp_Dir planeAxis[2];          // directions of a tilted drawing plane (axis 3 and 4 of a snap)
  bool planeAxes = false;
  gp_Vec measOff;
  QVector<Handle(AIS_InteractiveObject)> dimAis;
  void dimPrs(const Dim& d, bool live, QVector<Handle(AIS_InteractiveObject)>& out);
  Plane3 dimPlane(const gp_Pnt& a, const gp_Pnt& b) const;
  void measureLive(const Dim& d);
  void measureMove(const QPoint& pos);
  void measurePress(const QPoint& pos);
  void measureDone();
  QString paintMat;
  int selBody = 0;
  QVector<int> selMany;
  // CAD box selection: left to right = parts wholly inside, right to left = parts the box touches
  bool boxOn = false;
  QPoint boxFrom;
  Handle(AIS_RubberBand) boxBand;
  void boxUpdate(const QPoint& pos);
  void boxFinish(const QPoint& pos, Qt::KeyboardModifiers mods);
  QVector<int> bodiesInBox(const QRectF& r, bool crossing);
  int pendingPick = 0;                    // Ctrl / Shift click on a part: picked on release when not dragged
  Qt::KeyboardModifiers pendingMods;
  bool rightDown = false;
  QPoint rightFrom;
  int focusSketch = 0;
  double gridStep = 10, gridExtent = 200, snapStep = 1;
  bool gridOn = true;
  double wsStep = 10, wsExtent = 200;   // the workspace's own grid, before it grows to fit the work
  void fitGrid(bool force);
  void buildGrid();

  bool asmMode = false;
  double asmT = 0, explodeK = 0;
  QMap<int, gp_Vec> explodeDir;
  Handle(AIS_Manipulator) manip;
  int manipBody = 0;
  bool manipDrag = false;
  gp_Trsf manipFrom;
  int asmFirst = 0;                       // first part clicked (mate, fix, couple)
  TopoDS_Shape asmFirstShape;             // first face / edge clicked (mate)
  QVector<Handle(AIS_InteractiveObject)> jointAis;

  // plans
  QVector<Handle(AIS_InteractiveObject)> planAis;
  bool planOnDark = false;
  void showPlans();
  // snapping
  QMap<int, BodySnap> snapCache;
  Handle(AIS_InteractiveObject) snapMark, snapLabel, axisLine, rubber;
  int lockAxis = -1;                      // -1 none, 0 X, 1 Y, 2 Z
  int shiftAxis = -1;                     // axis held while Shift is down
  int lastAxis = -1;
  QVector<Handle(AIS_Shape)> ghosts;      // the part (and the parts that go with it) following the mouse
  int ghostBody = 0;
  bool ghostCopy = false;
  QVector<int> hiddenBodies;              // the real parts, hidden while their ghosts move
  // rotate / mirror tools
  int rtStage = 0;                        // 0 pick a part, 1 centre / first point, 2 reference / second point, 3 angle
  gp_Pnt rtC;
  gp_Vec rtRef;
  int rtAxis = 5;                         // 0 X, 1 Y, 2 Z, 3 square to a face clicked, 4 through two points clicked,
                                          // 5 square to the screen (Z on a plan or a 3D view, X / Y in a side / front view)
  gp_Dir rtN{0, 0, 1};                    // the axis of 3 / 4 / 5 (5: taken when the pivot is clicked)
  gp_Dir rotN() const;                    // the axis the part turns about now
  gp_Dir viewAxis() const;                // the main axis nearest the line of sight (Z unless a straight front / side view)
  Plane3 pivotPlane() const;              // where a pivot clicked off every snap lies: square to the axis, through the part
  QString rotAxisName() const;
public:
  void setRotAxis(int a);                 // from the panel: a new axis (the part stays picked)
private:
  double rtAng = 0;
  gp_Trsf rtT;
  bool rtOk = false;
  Handle(AIS_InteractiveObject) tagLabel;
  void rotMirMove(const QPoint& pos, Qt::KeyboardModifiers mods);
  bool rotMirPress(const QPoint& pos);
  bool rotMirTyped(const QVector<double>& n, const QString& text);
  bool mirrorNormal(const gp_Vec& d, gp_Dir& out) const;
  void showTag(const gp_Pnt& p, const QString& text, QRgb col);
  QVector<Feature> placeFeats(int body, const gp_Trsf& t, bool copy, int step) const;
  bool mvCopy = false;                    // Move tool switched to copying with a tap on Ctrl
  bool ctrlTap = false;
  bool copyOn(Qt::KeyboardModifiers m) const;
  void keepCopying(const QPoint& pos);
  // drag a part with the left button (select tool)
  int dragBody = 0;
  bool dragArmed = false, dragOn = false;
  gp_Pnt dragBase;
  gp_Trsf dragT;
  // move / copy tool on the design page
  int mvStage = 0;                        // 0 pick a part, 1 pick the base point, 2 pick where it goes
  gp_Pnt mvBase, mvLast;
  // building tools: points clicked so far (3D) and the plane they are on
  QVector<gp_Pnt> bpath;
  // sheet by the faces round an opening: the face normals clicked (with their points in bpath), and once worked out
  // the way into the building and how far the sheet's face stands behind the glass's face
  QVector<gp_Dir> sfN;
  gp_Dir sfIn{0, 1, 0};
  double sfD = 0;
  bool sfHasGlass = false;
  bool sheetFace(const Hit& h, const QPoint& pos);
  Plane3 bplane;
  int weldFirst = 0;
  int dropBody = 0;
};
