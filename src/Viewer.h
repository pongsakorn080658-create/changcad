// ChangCAD - 3D view: OpenCascade viewer embedded in a native Qt window, tools and picking.
#pragma once

#include <QWidget>

#include <functional>

#include <AIS_InteractiveContext.hxx>
#include <AIS_Manipulator.hxx>
#include <AIS_Shape.hxx>
#include <AIS_ViewController.hxx>
#include <AIS_ViewCube.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>

#include "Model.h"

struct Mat;

enum class Tool {
  Select, Rect, Circle, Poly, Line, Push, Revolve, Fillet, Chamfer, Shell, Hole, Gear, Brick, Wall, Paint, Measure,
  // assembly page
  Move, Mate, JRevolve, JSlide, JFix, Couple
};

class BodyPrs;

class Viewer : public QWidget, public AIS_ViewController {
  Q_OBJECT
public:
  explicit Viewer(QWidget* parent = nullptr);
  ~Viewer() override;

  void setModel(Model* m) { model = m; }
  void refresh();                         // re-create 3D objects from the model's last rebuild
  void setTool(Tool t);
  Tool tool() const { return cur; }
  void cancel();
  bool typed(const QString& text);        // value typed in the hint bar; true if a tool used it
  void enter();                           // Enter key without a value
  void fitAll();
  void setViewDir(int which);             // 0 iso, 1 top, 2 front, 3 right, 4 left, 5 back
  void setStyle(int s);                   // 0 shaded + edges, 1 shaded, 2 wireframe
  void setProjection(bool perspective);
  void setPaintMaterial(const QString& id) { paintMat = id; }
  void setSelectedBody(int id);
  int selectedBody() const { return selBody; }
  void setGrid(double step, double extent, double snap);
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

signals:
  void commit(Feature f);                 // add a new feature
  void appendShape(int sketchId, SkShape s);
  void bodyPicked(int bodyId);
  void paintBody(int bodyId);
  void hint(const QString& title, const QString& text);
  void status(const QString& s);
  void editLast(QString text);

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
  bool ray(const QPoint& pos, gp_Pnt& o, gp_Dir& d) const;
  bool rayPlane(const QPoint& pos, const Plane3& pl, gp_Pnt& out) const;
  Plane3 defaultPlane() const;
  QPointF snap(QPointF p) const;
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
  Handle(AIS_ViewCube) cube;
  QVector<Handle(AIS_InteractiveObject)> gridObjs;
  QMap<int, Handle(BodyPrs)> bodyAis;
  QVector<Handle(AIS_InteractiveObject)> sketchAis;
  QMap<AIS_InteractiveObject*, QPair<int, int>> regionOf;  // region object -> (sketch, index)
  Handle(AIS_Shape) preview, preview2, pickAis;
  bool needFull = true;
  int styleMode = 0;

  Tool cur = Tool::Select;
  int stage = 0;
  Plane3 dPlane;
  int dHost = 0;
  QPointF a0, a1;
  QVector<QPointF> path;
  QPoint pressPos;
  bool leftOrbit = false;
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
  QString paintMat;
  int selBody = 0;
  int focusSketch = 0;
  double gridStep = 10, gridExtent = 200, snapStep = 1;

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
};
