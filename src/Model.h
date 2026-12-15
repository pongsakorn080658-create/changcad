// ChangCAD - parametric model: features, bodies, rebuild.
#pragma once

#include <QJsonObject>
#include <QMap>
#include <QPointF>
#include <QSet>
#include <QString>
#include <QVector>

#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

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

enum class FT { Sketch, Extrude, Revolve, Fillet, Chamfer, Shell, Hole, Import, Gear, Brick, Wall };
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

  QString err;                      // set by rebuild
};

struct Body {
  int id = 0;
  QString name;
  QString mat;
  bool visible = true;
  gp_Trsf place;                    // where the part sits in the assembly (identity = where it was modelled)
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
};

class Model {
public:
  QVector<Feature> feats;
  QVector<Body> bodies;
  QVector<Joint> joints;
  int nextId = 1;
  QString ws = "mech";
  int stopAt = -1;                  // rollback marker: rebuild features [0, stopAt)

  // Results of rebuild()
  QMap<int, TopoDS_Shape> shape;              // body id -> solid
  QMap<int, QVector<TopoDS_Face>> regions;    // sketch id -> closed regions
  QMap<int, TopoDS_Shape> sketchEdges;        // sketch id -> edges
  QSet<int> usedSketch;                       // sketches consumed by a later feature
  QMap<int, int> bodyOwner;                   // body id -> feature id that last changed it

  int newId() { return nextId++; }
  Feature* feat(int id);
  const Feature* feat(int id) const;
  Body* body(int id);
  int indexOf(int fid) const;
  int addBody(const QString& name, const QString& mat);
  void clear();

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
  QJsonObject toJson() const;
  bool fromJson(const QJsonObject& o, QString* err);

  // geometry helpers
  static TopoDS_Shape sketchShape(const Feature& f);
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
  static TopoDS_Shape textToShape(const QString& s);

  QString lastError;

private:
  void apply(Feature& f);
  TopoDS_Shape tool(Feature& f);
  void combine(Feature& f, int mode, const TopoDS_Shape& t);
};
