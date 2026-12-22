// ChangCAD - toy vehicle kits, shared inside the kit files (shapes, parts, electronics).
#pragma once

#include <QRectF>
#include <functional>

#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include "ToyKit.h"

namespace Kit {

using Sh = TopoDS_Shape;

struct Cfg {
  QString veh = "car";
  int ctl = 1;            // 0 none, 1 radio, 2 ESP32 Wi-Fi, 3 Arduino Nano + Bluetooth
  double s = 1;           // size (1 = 100 %)
  double tol = 0.2;       // fit clearance (mm)
  double bed = 220;       // print bed (mm)
  bool exp = false;       // exploded view
  bool dump = true;       // truck: tipping bed
  bool trainer = true;    // scooter: side wheels
  QString key;            // all of the above, for the shape cache
};
Cfg cfgOf(const Feature& f);

struct Part {
  Item it;
  std::function<Sh()> make;   // kit coordinates, assembled
  gp_Vec exp;                 // exploded view offset
  gp_Trsf print;              // turns it the way it prints (then it is set on z = 0)
  QString key;                // shape cache key
};

struct Plan {
  Cfg c;
  QVector<Part> parts;
  QVector<JointSpec> joints;
  QStringList steps;          // assembly, in order
  QStringList buy;            // screws and the like: "name|qty"
  QStringList notes;          // problems found while laying it out
  QStringList tips;           // advice for the builder (not a problem)
  int motorCh = 1;            // motor channels used (1 or 2)
  QStringList servos;         // what each servo does, in pin order
  QStringList motors;         // what each motor channel does
};
Plan plan(const Feature& kit);
void car(Plan& p);
void truck(Plan& p);
void moto(Plan& p);
void digger(Plan& p);

Part& add(Plan& p, const QString& role, int i, const QString& title, const QString& mat, bool printed,
          const std::function<Sh()>& make, const gp_Vec& exp = gp_Vec(), const gp_Trsf& print = gp_Trsf(),
          const QString& note = QString());
JointSpec& joint(Plan& p, const QString& role, int i, int type, const gp_Pnt& o, const gp_Dir& d);
void fixTo(Plan& p, const QString& role, int i, const QString& baseRole, int baseI);  // rides along with that part

// shape cache (shared shapes such as wheels are made once per kit setting)
Sh memo(const QString& key, const std::function<Sh()>& make);

// ---- shapes
Sh box(double x0, double y0, double z0, double x1, double y1, double z1);
Sh cylX(double y, double z, double r, double x0, double x1);
Sh cylY(double x, double z, double r, double y0, double y1);
Sh cylZ(double x, double y, double r, double z0, double z1);
Sh fuse(const QVector<Sh>& v);
Sh cut(const Sh& a, const QVector<Sh>& tools);
Sh common(const Sh& a, const Sh& b);
Sh xf(const Sh& s, const gp_Trsf& t);
gp_Trsf mv(double x, double y, double z);
gp_Trsf rotX(double deg);
gp_Trsf rotY(double deg);
gp_Trsf rotZ(double deg);
gp_Trsf rotAbout(const gp_Pnt& o, const gp_Dir& d, double deg);
gp_Trsf frame(const gp_Pnt& o, const gp_Dir& x, const gp_Dir& z);  // local (x, y, z) -> world

struct P2 {
  double x, y, r = 0;
};
// a closed outline (rounded corners) pushed out: plane 0 = XZ (along y), 1 = YZ (along x), 2 = XY (along z), from a to b
Sh prism(const QVector<P2>& pts, int plane, double a, double b);
QVector<P2> inset(const QVector<P2>& pts, double d);
QVector<P2> scaled(QVector<P2> pts, double s);
Sh revolveY(const QVector<P2>& rz);   // outline in (radius, y), turned round the y axis

// a body shell from three outlines (side XZ, front YZ, plan XY): the solid where all three meet
struct Outline {
  QVector<P2> side, front, plan;
};
Sh outlineSolid(const Outline& o, double d);           // the outlines moved in by d
Sh shellOf(const Outline& o, double wall, double zBottom);  // hollow, open underneath

// ---- wheels (axis y, in the middle; the inside face is at -y)
enum Hub { HubM3 = 0, HubTT = 1, HubN20 = 2 };
Sh rim(double dRim, double w, int hub, double tol, double hubIn, int spokes, int seats = 1);
Sh tire(double dRim, double d, double w, int style);  // style 0 car, 1 truck lugs, 2 scooter
Sh wheelPin(double d, double w);                        // a solid small wheel (training wheel), M3 bore

// ---- bought parts, each in its own frame
Sh ttMotor();       // shaft along y through the origin; gearbox x -11..35, can to 59; z ±11.25; y ±9.4
Sh n20Motor();      // shaft along +y from the origin (y 0..10); body y -26..0; x ±6, z ±5
Sh servo();         // SG90: shaft along +z, top face z = 0; body x -5.9..16.9, y ±6.1, z -22.7..0; tabs z -6.8..-4.3
Sh servoHorn(double len);  // one arm toward +x, z 7..8.5 above the servo's top face
Sh battery18650();  // holder 77 × 41 × 21, x along the cells, bottom z = 0
Sh cells18650();
Sh lipo2s();        // 45 × 18 × 14, bottom z = 0
Sh slideSwitch();   // 8.6 × 3.6 × 3.5 with its lever up, bottom z = 0

struct Board {
  QString role, title, mat;
  double l, w, h;
};
QVector<Board> boardsFor(const Cfg& c, int motorCh, int servos);
// lay the boards on flat places (rectangles at a height); what does not fit is noted in the plan
struct Slot {
  QRectF r;
  double z;
};
void placeBoards(Plan& p, const QVector<Board>& boards, const QVector<Slot>& places, const gp_Vec& exp,
                 const QString& baseRole = QString(), int baseI = 0);
Sh boardShape(const Board& b);
// holes on a 10 mm grid for zip ties / standoffs, inside a plate outline
Sh pegHoles(const QVector<P2>& plan, double z0, double z1, double margin);

// screws and bought bits ("ชื่อ|จำนวน")
void buy(Plan& p, const QString& what, int qty);

// ---------------------------------------------------------------- TT motor drive
// The yellow gear motor lies along x with its shaft across; a printed bracket holds it by its two
// holes against the chassis. Without electronics a printed block of the same size carries an M3 axle.
struct Drive {
  double x = 0, yin = 0, zc = 0, pt = 0, pb = 0, tol = 0.2;
  int dir = 1;  // the motor body goes toward +x (1) or -x (-1)
  double gap = 2.5;
  double yo() const { return yin - gap; }        // gearbox outer face (|y|)
  double yi() const { return yin - gap - 18.8; } // gearbox inner face
  gp_Trsf at(int side) const { return mv(x, side * (yo() - 9.4), zc) * (dir < 0 ? rotZ(180) : gp_Trsf()); }
  Sh bracket(int side) const {
    const double a = x + dir * 5, b = x + dir * 35, y1 = side * yi(), y0 = side * (yi() - 3);
    const double f0 = side * 1.0;
    Sh plate = box(a, y0, pt - 0.01, b, y1, zc + 11.25);
    Sh flange = box(a, f0, pt - 0.01, b, y1, pt + 3);
    Sh rib = box(x + dir * 18, f0, pt, x + dir * 22, y1, zc - 2);
    Sh br = fuse({plate, flange, rib});
    QVector<Sh> h;
    for (double zz : {8.75, -8.75}) h << cylY(x + dir * 20, zc + zz, 1.6 + tol / 2, y0 - 1, y1 + 1);
    const double yh = side * (1 + (yi() - 4)) / 2.0;
    h << cylZ(x + dir * 10, yh, 1.6 + tol / 2, pt - 1, pt + 4) << cylZ(x + dir * 30, yh, 1.6 + tol / 2, pt - 1, pt + 4);
    return cut(br, h);
  }
  QVector<Sh> chassisHoles(int side) const {
    const double yh = side * (1 + (yi() - 4)) / 2.0;
    return {cylZ(x + dir * 10, yh, 1.3, pb - 1, pt + 1), cylZ(x + dir * 30, yh, 1.3, pb - 1, pt + 1)};
  }
  Sh dummy() const {  // no motor: a block the size of the gearbox, M3 axle through it
    Sh b = box(-11, -9.4, -11.25, 35, 9.4, 11.25);
    return cut(b, {cylY(0, 0, 1.3, -10, 10), cylY(20, 8.75, 1.6 + tol / 2, -12, 12), cylY(20, -8.75, 1.6 + tol / 2, -12, 12)});
  }
};
void addDrive(Plan& p, const Drive& d, int side, int idx, const QString& where, double s);
Sh glassOf(const Outline& o, double wall, const QVector<Sh>& windows);   // a skin just inside the walls, where windows are cut
Sh lampOf(const Sh& outer, const Sh& hole, const Sh& led);
void addPower(Plan& p, const gp_Trsf& at, const gp_Vec& exp, bool lipo);
void addSwitch(Plan& p, double x, double y, double pt, double s);

}  // namespace Kit
