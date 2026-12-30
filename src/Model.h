// ChangCAD - parametric model: features, bodies, rebuild.
#pragma once

#include <functional>

#include <QHash>
#include <QJsonObject>
#include <QStringList>
#include <QMap>
#include <QPointF>
#include <QSet>
#include <QString>
#include <QVector>

#include <memory>

#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>

// A working plane: origin, X direction and normal. Y = N x X.
struct Plane3 {
  gp_Pnt o{0, 0, 0};
  gp_Dir x{1, 0, 0};
  gp_Dir n{0, 0, 1};
  gp_Dir y() const { return n.Crossed(x); }
  gp_Ax3 ax3() const { return gp_Ax3(o, n, x); }
  gp_Pnt at(double u, double v) const;
  QPointF uv(const gp_Pnt& p) const;
  static Plane3 ground() { return Plane3(); }
};

// 2D segment in sketch coordinates. 'L': x0,y0,x1,y1  'A': cx,cy,r,a0,a1 (radians, counter-clockwise)
struct Seg {
  char t = 'L';
  double a[5] = {0, 0, 0, 0, 0};
};

// One drawn shape inside a sketch.
struct SkShape {
  QString t;               // rect | circle | poly | path
  double v[6] = {0, 0, 0, 0, 0, 0};  // rect: x,y,w,h,r   circle: cx,cy,r   poly: cx,cy,r,n,rot
  QVector<Seg> segs;       // path (closed chain of segments)
};

// Geometric references, re-found after every rebuild (simple and robust against topology changes).
struct EdgeRef { gp_Pnt p; gp_Dir t; double len = 0; };
struct FaceRef { gp_Pnt c; gp_Dir n; double area = 0; };

enum class FT {
  Sketch, Extrude, Revolve, Fillet, Chamfer, Shell, Hole, Import, Gear, Brick, Wall,
  Member,   // section swept along a path: steel, concrete beams and columns, aluminium profiles
  Plate,    // steel plate with bolt holes, plus its bolts
  Weld,     // trim one member to another and join them
  Slab,     // floor slab with an optional edge beam
  Drop,     // lower part of a slab
  Curtain,  // curtain wall: mullions, transoms, glass, brackets or hooks
  Panel,    // folded sheet: aluminium composite (ACP) or aluminium sheet, unfolds to a flat pattern
  Move,     // move / rotate a part
  Copy,     // copy of a part
  Cut,      // opening cut into a part from one of its faces: wall, aluminium, ACP (P depth; through: reach tf/tb)
  Stair,    // stairs: straight, L, U or spiral, with parapet or railing
  Opening,  // door / window set: hole in the wall (src) + frame, sashes, glass, door leaves
  Clad,     // composite (ACP) panels wrapped round a part (src), any shape: curved, sloped
  Boolean,  // union / subtract / intersect two bodies
  Pattern,  // linear / circular / helical pattern of a body
  Part,     // parametric quick parts (shaft, bolt, bearing, spring, handle, lid, loft, divider, wheel, joint, snap, pip, text)
  Corner,   // two aluminium / steel members joined at a corner: mitre, butt or cope, with angle cleats and screws
  Roof,     // roof on a rectangle: prefab steel trusses, purlins, roof sheet (w, d, kind, sl, ts, pw, ps, oh, og, tc, tw, pu)
  Gutter    // steel gutter on its frame along a line (gw, gd, gt, bs, fs, side)
};
enum Mode { M_AUTO = 0, M_ADD = 1, M_CUT = 2, M_NEW = 3 };

struct Feature {
  int id = 0;
  FT type = FT::Sketch;
  QString name;
  bool off = false;                 // suppressed

  Plane3 pl;                        // sketch plane / placement plane
  QVector<SkShape> shapes;          // sketch shapes
  int host = 0;                     // body the sketch was drawn on (0 = none)

  int sketch = 0;                   // extrude / revolve source sketch
  QVector<QPointF> picks;           // points inside the chosen regions (sketch coords)
  bool fromFace = false;            // push/pull a face of a body instead of a sketch
  FaceRef face;

  double dist = 10;                 // extrude distance (signed)
  int mode = M_AUTO;
  int body = 0;                     // target body
  int axis = 2;                     // revolve axis: 0 sketch X, 1 sketch Y, 2 left edge, 3 bottom edge
  double angle = 360;

  QVector<EdgeRef> edges;           // fillet / chamfer
  QVector<FaceRef> faces;           // shell: faces to open
  double r = 2;                     // fillet radius / chamfer distance / shell thickness

  double dia = 6, depth = 0;        // hole (depth 0 = through all)
  QString data;                     // imported BRep text
  int z = 20;                       // gear teeth
  double m = 2, pa = 20, th = 10, bore = 8;  // gear module, pressure angle, thickness, bore; th also wall thickness
  int nx = 2, ny = 4;               // toy brick studs
  QVector<QPointF> pts;             // wall path
  double h = 2800;                  // wall height

  // newer tools keep their settings by name, so adding a setting needs no new field
  QMap<QString, double> P;
  QMap<QString, QString> S;
  QVector<gp_Pnt> p3;               // member path (3D points)
  int src = 0;                      // copy: the part copied · weld: the part trimmed and joined
  int body2 = 0, body3 = 0;         // more parts made by the same step (bolts, glass, brackets)
  gp_Trsf trsf;                     // move / copy
  double p(const QString& k, double d = 0) const { return P.value(k, d); }
  QString s(const QString& k, const QString& d = QString()) const { return S.value(k, d); }

  QString err;                      // set by rebuild
};

// what one solid of a part is (a mullion, a transom, glass, a bracket, a bolt ...): the middle of its box in the part's
// own frame and a kind key (see Kind:: in FileIO), so exports put each kind in its own group and layer
struct SolidTag {
  gp_Pnt c;
  QString kind;
};

// a piece (one solid) taken out of a part made of many (a curtain wall's frame, brackets, glass) into a part of its own:
// found again by its centre of mass and volume, left out from the step `at` on (the step that made the new part)
struct PieceGone {
  gp_Pnt c;
  double v = 0;
  int at = 0;
};

struct Body {
  int id = 0;
  QString name;
  QString mat;
  bool visible = true;
  QString layer;                    // object layer, e.g. "เสา", "อลูมิเนียม"
  gp_Trsf place;                    // where the part sits in the assembly (identity = where it was modelled)
  int set = 0;                      // a group made by the user (Ctrl+G): its parts move together
  QVector<PieceGone> gone;          // pieces taken out into parts of their own
};

// Assembly: how a part is connected to the ground or to another part, and how it moves.
struct Joint {
  enum T { Revolute = 0, Slider = 1, Fixed = 2 };
  int id = 0;
  int type = Revolute;
  int body = 0;                     // the part that moves (one joint per part)
  int base = 0;                     // 0 = the ground, else the part it rides on
  gp_Pnt o;                         // axis point, assembly coordinates, at rest
  gp_Dir d{0, 0, 1};                // axis direction
  bool drive = true;                // has a motor
  double speed = 30;                // rpm (turning) or average mm/s (sliding)
  double stroke = 50;               // sliding travel, back and forth (mm)
  int follow = 0;                   // joint it is geared to (gears in mesh, rack and pinion)
  double ratio = -1;                // value = ratio x the followed joint's value
  double swingLo = 0, swingHi = 0;  // turning: swings between these angles (degrees); both 0 = turns round
};

// A section drawn by the user (from a sketch or a DXF), for members and aluminium profiles.
struct ProfileDef {
  QString name;
  QVector<SkShape> loops;           // outlines in section coordinates (outer outlines and holes)
};

// A CAD plan placed under the model as lines to work on.
struct PlanData;
struct PlanRef {
  int id = 0;
  QString name;
  double unit = 1;                  // mm per drawing unit
  double z = 0;                     // level (mm) of its base point
  bool visible = true;
  QStringList hidden;               // DXF layers switched off
  // where it sits: a plan lies flat, a section / elevation stands up. Each drawing has its own base point,
  // put at (ox, oy, z) and turned by ang about the vertical, so drawings from different files line up.
  int kind = 0;                     // 0 lying flat (plan) · 1 standing (section / elevation)
  double ang = 0;                   // degrees: a plan turned, or the direction a standing drawing runs along
  double ox = 0, oy = 0;            // where the base point sits (world X, Y)
  bool based = false;               // bx, by set (else the shared plan origin planOx, planOy)
  double bx = 0, by = 0;            // the drawing point that is the base point (drawing mm)
};
// A dimension kept in the work: the two measured points and where its line sits.
struct Dim {
  gp_Pnt a, b;
  gp_Vec off;                       // from the measured points out to the dimension line
};
struct PlanBlob {
  QByteArray dxf;                   // the file as imported (kept so the work file is complete)
  std::shared_ptr<PlanData> data;   // parsed lines, in mm (drawing coordinates)
  mutable QByteArray packed;        // dxf compressed + base64 for the work file, made once
};

class Model {
public:
  // called now and then while toy kit parts are made on other threads (done, total): the window keeps drawing
  static std::function<void(int, int)> busyTick;
  // a long rebuild says how far it got (step, steps) every so often, and (steps, steps) when done
  static std::function<void(int, int)> stepTick;
  QVector<Feature> feats;
  QVector<Body> bodies;
  QVector<Joint> joints;
  int nextId = 1;
  QString ws = "mech";
  int stopAt = -1;                  // rollback marker: rebuild features [0, stopAt)
  QVector<ProfileDef> profiles;
  QVector<PlanRef> plans;
  // placing a CAD drawing: its base point, drawing (x, y) less the base point -> world, and back
  QPointF planBase(const PlanRef& r) const;
  gp_Trsf planPlace(const PlanRef& r) const;
  gp_Pnt planToWorld(const PlanRef& r, const QPointF& drawing) const;
  QPointF worldToPlan(const PlanRef& r, const gp_Pnt& w) const;  // projected onto the drawing
  Plane3 planPlane(const PlanRef& r) const;
  QVector<Dim> dims;                // dimension lines (measure tool)
  double planOx = 0, planOy = 0;    // drawing point that sits at the model origin
  bool planOrigin = false;
  QMap<int, std::shared_ptr<PlanBlob>> planStore;  // plan files, kept out of the undo history
  QStringList hiddenLayers;         // object layers switched off

  // Results of rebuild()
  QMap<int, TopoDS_Shape> shape;              // body id -> solid
  QMap<int, QVector<TopoDS_Face>> regions;    // sketch id -> closed regions
  QMap<int, TopoDS_Shape> sketchEdges;        // sketch id -> edges
  QSet<int> usedSketch;                       // sketches consumed by a later feature
  QMap<int, int> bodyOwner;                   // body id -> feature id that last changed it
  QMap<int, TopoDS_Shape> envelope;           // member body -> filled outline (for trimming others to it)
  QMap<int, QVector<SolidTag>> tags;         // body id -> what each of its solids is (exports: groups / layers by kind)

  int newId() { return nextId++; }
  Feature* feat(int id);
  const Feature* feat(int id) const;
  Body* body(int id);
  // the parts that move with this one: made by the same step (curtain wall frame + glass + brackets,
  // plate + bolts) or copied together
  QVector<int> partSet(int id) const;
  // the parts one step made together (a curtain wall's frame, glass and brackets; a plate and its bolts)
  QVector<int> stepSet(int id) const;
  // copies that cannot repeat the steps of their original (a mirror, a piece of a set, a part cut by another part):
  // made parts of their own as they are now (a solid), so editing, moving or deleting one never touches the other
  int freezeCopies(const QVector<int>& copyFeats);
  // the group a part moves with: "s<n>" a group made by the user (Body.set), "f<id>" the parts one step made together
  // (a curtain wall's frame, glass and brackets) unless that step was ungrouped, "" on its own
  QString groupKey(int id) const;
  int newSetId() const;
  // the piece (one solid of a part made of many) taken out into a part of its own where it is; the part leaves it out
  // from now on. Returns the new part (0: the part is one piece, or that piece is not in it)
  int detachPiece(int body, const TopoDS_Shape& piece, const QString& name);
  // every piece taken out of this part goes back (the parts made of them are deleted); how many
  int restorePieces(int body);
  static int solidCount(const TopoDS_Shape& s);
  static TopoDS_Shape withoutPieces(const TopoDS_Shape& s, const QVector<PieceGone>& gone);
  int indexOf(int fid) const;
  int addBody(const QString& name, const QString& mat);
  void clear();                                     // keeps planStore (undo); reset() empties everything
  void reset() { clear(); planStore.clear(); }
  PlanRef* plan(int id);
  PlanData* planData(int id) const;
  const ProfileDef* profile(const QString& name) const;
  bool layerVisible(const QString& layer) const { return !hiddenLayers.contains(layer); }
  bool bodyShown(const Body& b) const { return b.visible && layerVisible(b.layer); }
  void deleteBody(int id);                          // remove a part and the steps that made it
  // moving parts moves their own placement (the planes, paths and faces of every step that made them), so every tool
  // works on them where they are now. false (with the reason, nothing changed) when that can't be done: mirrored,
  // turned about a tilted axis, or tied to a part that stays (then a move step is used). apply = false only checks
  bool movePlacement(const QVector<int>& bodies, const gp_Trsf& t, QString* why = nullptr, bool apply = true);
  // copies made parts of their own: the steps that made the originals repeated for the copies (moved), in place of
  // the copy steps, so each copy is edited on its own. false (nothing changed) when they stay linked to the original
  bool unlinkCopies(const QVector<int>& copyFeats, QString* why = nullptr, bool apply = true);

  // assembly
  Joint* joint(int id);
  Joint* jointOf(int bodyId);                       // the joint that moves this part, if any
  const Joint* jointOf(int bodyId) const;
  double jointValue(const Joint& j, double t, int depth = 0) const;  // radians or mm at time t (s)
  gp_Trsf motion(int bodyId, double t, int depth = 0) const;         // movement on top of the placement
  gp_Trsf placed(int bodyId, double t) const;                         // full transform at time t
  bool dependsOn(int bodyId, int ancestor) const;                     // rides (directly or not) on ancestor
  void moveBody(int bodyId, const gp_Trsf& delta);                    // move a part and what rides on it
  void pruneJoints();                                                 // drop joints of deleted parts
  int gearTeeth(int bodyId, double* module = nullptr) const;          // 0 if the part is not a gear
  TopoDS_Shape placedShape(int bodyId) const;

  void rebuild();
  // withPlanFiles = false: plans are only referenced (undo steps), the files stay in planStore
  QJsonObject toJson(bool withPlanFiles = true) const;
  void prunePlanStore();  // forget plan files nothing refers to any more (new / opened work)
  bool fromJson(const QJsonObject& o, QString* err);

  // geometry helpers
  static TopoDS_Shape sketchShape(const Feature& f);
  // a path moved sideways by off (+ = to the left of the direction of travel), corners kept sharp
  static QVector<QPointF> offsetPath(const QVector<QPointF>& pts, double off);
  static QVector<TopoDS_Face> sketchRegions(const Feature& f);
  static TopoDS_Face resolveFace(const TopoDS_Shape& s, const FaceRef& r);
  static TopoDS_Edge resolveEdge(const TopoDS_Shape& s, const EdgeRef& r);
  static FaceRef faceRef(const TopoDS_Face& f);
  static EdgeRef edgeRef(const TopoDS_Edge& e);
  static gp_Dir faceNormal(const TopoDS_Face& f);
  static bool facePlane(const TopoDS_Face& f, Plane3& out);
  static QVector<QPointF> gearProfile(int z, double m, double pa);
  static QString featureTitle(const Feature& f);
  static QString shapeToText(const TopoDS_Shape& s);
  static TopoDS_Wire skWire(const Plane3& pl, const SkShape& s);
  static TopoDS_Face planeFace(const Plane3& pl, const TopoDS_Wire& w);
  static TopoDS_Shape unified(const TopoDS_Shape& s);
  QByteArray genKey(const Feature& f) const;       // settings of a step, for the parts cache
  static TopoDS_Shape textToShape(const QString& s);

  QString lastError;

  // cache of parts made by steps that do not depend on earlier steps (key: the step's settings)
  struct Gen { TopoDS_Shape a, b, c, env; QString err; QVector<SolidTag> ta, tb, tc; };
  QHash<QByteArray, Gen> genCache;
  // the parts a step that changes parts left them as (key: the step and the parts it was given)
  struct StepOut {
    QVector<TopoDS_Shape> in;
    QMap<int, TopoDS_Shape> shape, env;
    QVector<int> noEnv;
    QMap<int, int> owner;
    QString err;
  };
  QHash<QByteArray, StepOut> stepCache;

private:
  void apply(Feature& f);
  void applyCached(Feature& f);
  bool applyBuild(Feature& f);    // Build.cpp: building, aluminium and sheet steps
  TopoDS_Shape tool(Feature& f);
  void combine(Feature& f, int mode, const TopoDS_Shape& t);
};
