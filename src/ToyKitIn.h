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
  int style = 0;          // pickup: 0 lowered sport (wide arches, deep dish rims), 1 stock, 2 lifted off-road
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
void pickup(Plan& p);
void bike(Plan& p);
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

// a smooth body through cross-sections (each in the YZ plane at its x): rounded, widest (hm) at zm,
// narrower at the top (ht) and the bottom (hb)
struct Sec {
  double x = 0;
  double hb = 10, hm = 10, ht = 10;   // half widths: bottom, widest, top
  double zb = 0, zm = 5, zt = 10;     // heights: bottom, widest, top
  double rb = 3, rt = 3;              // corner rounding: bottom, top
};
Sec sec(double x, double hb, double hm, double ht, double zb, double zm, double zt, double rb = 4, double rt = 5);
QVector<Sec> scaledSecs(QVector<Sec> v, double s, double dz);  // sizes times s, heights raised by dz
Sh loftOf(const QVector<Sec>& secs, double d);                 // the body, moved in by d all round (cached)
Sh grooves(const Sh& outerIn, const QVector<Sh>& slabs);

// ---- wheels (axis y, in the middle; the inside face is at -y)
enum Hub { HubM3 = 0, HubTT = 1, HubN20 = 2 };
Sh rim(double dRim, double w, int hub, double tol, double hubIn, int spokes, int seats = 1, int design = 0);
Sh tire(double dRim, double d, double w, int style);  // style 0 car, 1 truck lugs, 2 scooter
Sh wheelPin(double d, double w);
QVector<Sh> rimBore(double w, int hub, double tol, double hubIn);       // the shaft / axle hole
Sh rimDesign(double dRim, double w, double hubIn, int design, int seats);  // detailed rim faces (design 1..4)                        // a solid small wheel (training wheel), M3 bore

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

inline const char* sideName(int side) { return side > 0 ? "ซ้าย" : "ขวา"; }

// ---------------------------------------------------------------- front steering axle
// Knuckles turn on M3 kingpins between the chassis and a cap; their arms behind the axle are tied
// by a rod that an upside-down SG90 servo pushes left and right through a pin in a slot.
struct Steer {
  double xf = 0, ky = 0, zc = 0, pt = 0, pb = 0, yin = 0, tol = 0.2, s = 1;
  double arm = 14, horn = 14;
  double zb() const { return pt + 0.5; }
  double zt() const { return zc + 6; }
  double xs() const { return xf - arm - horn; }   // servo shaft
  double zo() const { return pt + 16.8; }         // servo top face (it hangs upside down)
  gp_Trsf servoAt() const { return mv(xs(), 0, zo()) * rotX(180); }
  double postY() const { return std::max(9.0, ky - 15); }

  Sh knuckle(int side) const {
    const double y = side * ky, z0 = zb(), z1 = zt();
    Sh boss = cylZ(xf, y, 5, z0, z1);
    Sh low = box(xf - 5, y - 5, z0, xf, y + 5, z0 + 4);
    Sh armS = prism({{xf, y - 4, 0}, {xf - arm, y - 3.2, 3.2}, {xf - arm, y + 3.2, 3.2}, {xf, y + 4, 0}}, 2, z0, z0 + 4);
    const double yOut = side * (yin - 1);
    Sh stub = box(xf - 4.5, std::min(y, yOut), zc - 4.5, xf + 4.5, std::max(y, yOut), zc + 4.5);
    Sh k = fuse({boss, low, armS, stub});
    return cut(k, {cylZ(xf, y, 1.6 + tol / 2, z0 - 1, z1 + 1), cylY(xf, zc, 1.3, y - 20, y + 20),
                   cylZ(xf - arm, y, 1.6 + tol / 2, z0 - 1, z0 + 5)});
  }
  Sh cap() const {
    const double z0 = zt() + 0.5;
    Sh c = prism({{xf - 5, -ky - 5, 4}, {xf + 5, -ky - 5, 4}, {xf + 5, ky + 5, 4}, {xf - 5, ky + 5, 4}}, 2, z0, z0 + 3.5);
    return cut(c, {cylZ(xf, ky, 1.6 + tol / 2, z0 - 1, z0 + 5), cylZ(xf, -ky, 1.6 + tol / 2, z0 - 1, z0 + 5),
                   cylZ(xf, postY(), 1.7, z0 - 1, z0 + 5), cylZ(xf, -postY(), 1.7, z0 - 1, z0 + 5)});
  }
  Sh tieRod() const {
    const double x = xf - arm, z0 = pt + 4.8;
    Sh r = prism({{x - 2.5, -ky - 3.5, 2.5}, {x + 2.5, -ky - 3.5, 2.5}, {x + 2.5, ky + 3.5, 2.5}, {x - 2.5, ky + 3.5, 2.5}}, 2, z0, z0 + 3);
    Sh bar = box(x - 2.5, -8, z0, x + 2.5, 8, z0 + 3);
    Sh pad = box(x - 4.5, -4.5, z0, x + 3, 4.5, z0 + 3);
    r = fuse({r, bar, pad});
    // a slot for the servo arm's pin (the pin swings a little along x)
    Sh slot = fuse({box(x - 3.2, -1.7 - tol / 2, z0 - 1, x + 1, 1.7 + tol / 2, z0 + 4), cylZ(x - 3.2, 0, 1.7 + tol / 2, z0 - 1, z0 + 4),
                    cylZ(x + 1, 0, 1.7 + tol / 2, z0 - 1, z0 + 4)});
    return cut(r, {slot, cylZ(x, ky, 1.6 + tol / 2, z0 - 1, z0 + 4), cylZ(x, -ky, 1.6 + tol / 2, z0 - 1, z0 + 4)});
  }
  // what the chassis needs: lugs under the knuckles, posts for the cap, posts for the servo
  Sh chassisAdd(bool servoPosts) const {
    QVector<Sh> v;
    for (int sd : {1, -1}) {
      v << prism({{xf - 6, sd * (ky - 12), 2}, {xf + 6, sd * (ky - 12), 2}, {xf + 6, sd * (ky + 5), 5}, {xf - 6, sd * (ky + 5), 5}}, 2, pb, pt);
      v << cylZ(xf, sd * postY(), 4, pt - 0.1, zt() + 0.5);
    }
    if (servoPosts) {
      v << box(xs() - 12, -5.5, pt - 0.1, xs() - 6.4, 5.5, zo() + 4.3);
      v << box(xs() + 17.4, -5.5, pt - 0.1, xs() + 23, 5.5, zo() + 4.3);
    } else {
      v << cylZ(xs() + horn, 0, 3.5, pt - 0.1, pt + 4.6);
    }
    return fuse(v);
  }
  QVector<Sh> chassisHoles() const {
    QVector<Sh> v;
    for (int sd : {1, -1}) {
      v << cylZ(xf, sd * ky, 1.6 + tol / 2, pb - 1, pt + 1);
      v << cylZ(xf, sd * postY(), 1.3, pt + 2, zt() + 1);
    }
    v << cylZ(xs() - 8.4, 0, 0.9, pt + 5, zo() + 5) << cylZ(xs() + 19.4, 0, 0.9, pt + 5, zo() + 5);
    v << cylZ(xs() + horn, 0, 1.3, pt + 0.5, pt + 6);
    return v;
  }
  void add(Plan& p, double s) const {
    const Steer me = *this;
    for (int k = 0; k < 2; ++k) {
      const int sd = k == 0 ? 1 : -1;
      Kit::add(p, "knuckle", k, QString("ดุมเลี้ยว ") + sideName(sd), "abs_grey", true, [me, sd] { return me.knuckle(sd); },
               gp_Vec(0, sd * 22 * s, 0), gp_Trsf(), "พิมพ์ทึบ 60% ขึ้นไป");
    }
    Kit::add(p, "cap", 0, "ฝาแกนเลี้ยว", "abs_grey", true, [me] { return me.cap(); }, gp_Vec(0, 0, 30 * s));
    Kit::add(p, "tierod", 0, "คันส่งเลี้ยว", "abs_grey", true, [me] { return me.tieRod(); }, gp_Vec(0, 0, -25 * s));
    JointSpec& k0 = joint(p, "knuckle", 0, Joint::Revolute, gp_Pnt(xf, ky, 0), gp::DZ());
    k0.drive = true;
    k0.speed = 10;
    k0.lo = -25;
    k0.hi = 25;
    JointSpec& k1 = joint(p, "knuckle", 1, Joint::Revolute, gp_Pnt(xf, -ky, 0), gp::DZ());
    k1.followRole = "knuckle";
    k1.ratio = 1;
    JointSpec& tr = joint(p, "tierod", 0, Joint::Slider, gp::Origin(), gp::DY());
    tr.followRole = "knuckle";
    tr.ratio = -arm;
    if (p.c.ctl > 0) {
      const gp_Trsf t = servoAt();
      Kit::add(p, "servo", 0, "เซอร์โว SG90 (เลี้ยว)", "servo_blue", false, [t] { return xf_(servo(), t); }, gp_Vec(0, 0, 45 * s));
      const double hl = horn;
      Kit::add(p, "horn", 0, "แขนเซอร์โว", "abs_white", false, [t, hl] { return xf_(servoHorn(hl), t); }, gp_Vec(0, 0, 30 * s));
      JointSpec& h = joint(p, "horn", 0, Joint::Revolute, gp_Pnt(xs(), 0, 0), gp::DZ());
      h.followRole = "knuckle";
      h.ratio = -arm / horn;
      p.servos << "เลี้ยว";
      buy(p, "สกรู M2×8 (หมุดแขนเซอร์โว)", 1);
    }
    buy(p, "สกรู M3×25 (แกนดุมเลี้ยว) + น็อตล็อก", 2);
    buy(p, "สกรู M3×12 (คันส่งเลี้ยว) + น็อตล็อก", 2);
    buy(p, "สกรู M3×8 (ฝาแกนเลี้ยว)", 2);
  }
  static Sh xf_(const Sh& sh, const gp_Trsf& t) { return Kit::xf(sh, t); }
};

// a wheel: rim (+ tyres) turning on axis y at c; joints: drive or follow, maybe riding on a knuckle
struct WheelSpec {
  QString rimRole, tireRole, title;
  int idx = 0, side = 1;
  gp_Pnt c;
  double dRim = 40, d = 60, w = 20;
  int hub = HubM3, seats = 1, style = 0, spokes = 5;
  int design = 0;          // rim look: 0 round holes, 1 deep dish many spokes, 2 six spokes, 3 truck steel, 4 five spokes
  QString rimMat = "abs_white";
  double hubIn = 0, tol = 0.2;
  QString baseRole;
  int baseI = 0;
  bool drive = false;
  QString followRole;
  int followI = 0;
  double s = 1;
};
void addWheel(Plan& p, const WheelSpec& w, int& tireIdx);

// ---------------------------------------------------------------- road platform
// A car-like chassis: a steering front axle, two TT motors at the rear axle, posts and a deck for the battery
// and the boards. A long chassis comes in two halves joined by a plate underneath, so each fits the print bed.
struct Road {
  double s = 1, tol = 0.2;
  double D = 50, dRim = 36, tw = 22;       // wheels: tyre and rim diameters, width
  double xa = 80, xr = -80, yw = 40;       // front and rear axle, wheel centre |y|
  double xb = -140, xe = 110;              // chassis rear and front ends
  double wW = 45;                          // chassis half width between the axles (and behind the rear wheels)
  bool split = false;                      // two halves joined at xSplit
  double xSplit = 0;
  double xd0 = -40, xd1 = 40, wd = 40;     // deck
  QVector<QPointF> posts;                  // deck posts
  QVector<QPointF> bodyScrews;             // holes for the screws that hold the body
  double xsw = -120;                       // switch
  QVector<QRectF> lowSlots;                // more places for boards, on the chassis plate
  int design = 1, tireStyle = 0;
  QString rimMat = "abs_white";
  // filled in by roadPlatform
  double zc = 0, pt = 0, pb = 0, yin = 0, dz = 0;
  Steer st;
  Drive dr;
};
void roadPlatform(Plan& p, Road& r);

Sh glassOf(const Outline& o, double wall, const QVector<Sh>& windows);   // a skin just inside the walls, where windows are cut
Sh lampOf(const Sh& outer, const Sh& hole, const Sh& led);
void addPower(Plan& p, const gp_Trsf& at, const gp_Vec& exp, bool lipo);
void addSwitch(Plan& p, double x, double y, double pt, double s);

}  // namespace Kit
