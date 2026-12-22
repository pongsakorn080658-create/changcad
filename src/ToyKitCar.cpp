// ChangCAD - toy vehicle kits: the car and the 10-wheel truck (steering axle, TT motor drive, body shells).
#include "ToyKitIn.h"

#include <algorithm>
#include <cmath>

namespace Kit {
namespace {

const char* sideName(int side) { return side > 0 ? "ซ้าย" : "ขวา"; }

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


}  // namespace

// adds the motor (or the dummy block) and its bracket for one side
void addDrive(Plan& p, const Drive& d, int side, int idx, const QString& where, double s) {
  const gp_Trsf t = d.at(side);
  const Drive dd = d;
  const QString sn = sideName(side);
  if (p.c.ctl > 0) {
    add(p, "tt", idx, "มอเตอร์เกียร์ TT " + where + sn, "tt_yellow", false, [t] { return xf(ttMotor(), t); },
        gp_Vec(0, side * 12 * s, 0));
  } else {
    add(p, "axleblk", idx, "แกนล้อหลัง " + where + sn, "abs_grey", true, [t, dd] { return xf(dd.dummy(), t); },
        gp_Vec(0, side * 12 * s, 0));
    buy(p, "สกรู M3×35 (แกนล้อ) + น็อตล็อก", 1);
  }
  add(p, "mbr", idx, "ขายึดมอเตอร์ " + where + sn, "abs_grey", true, [dd, side] { return dd.bracket(side); }, gp_Vec(0, 0, 0));
  buy(p, "สกรู M3×30 (ยึดมอเตอร์) + น็อต", 2);
  buy(p, "สกรู M3×8 (ขายึดมอเตอร์กับแชสซี)", 2);
}

namespace {

// a wheel: rim (+ tyres) turning on axis y at c; joints: drive or follow, maybe riding on a knuckle
struct WheelSpec {
  QString rimRole, tireRole, title;
  int idx = 0, side = 1;
  gp_Pnt c;
  double dRim = 40, d = 60, w = 20;
  int hub = HubM3, seats = 1, style = 0, spokes = 5;
  double hubIn = 0, tol = 0.2;
  QString baseRole;
  int baseI = 0;
  bool drive = false;
  QString followRole;
  int followI = 0;
  double s = 1;
};

void addWheel(Plan& p, const WheelSpec& w, int& tireIdx) {
  const gp_Trsf t = mv(w.c.X(), w.c.Y(), w.c.Z()) * (w.side < 0 ? rotZ(180) : gp_Trsf());
  const QString key = QString("rim|%1|%2|%3|%4|%5|%6|%7|%8").arg(w.dRim).arg(w.w).arg(w.hub).arg(w.tol).arg(w.hubIn).arg(w.spokes).arg(w.seats).arg(w.style);
  const WheelSpec ws = w;
  const gp_Vec out(0, w.side * 45 * w.s, 0);
  add(p, w.rimRole, w.idx, "ล้อ" + w.title + " " + sideName(w.side), "abs_white", true,
      [ws, t, key] { return xf(memo(key, [ws] { return rim(ws.dRim, ws.w, ws.hub, ws.tol, ws.hubIn, ws.spokes, ws.seats); }), t); }, out,
      rotX(w.side > 0 ? -90 : 90), "พิมพ์หน้าล้อคว่ำลง");
  JointSpec& j = joint(p, w.rimRole, w.idx, Joint::Revolute, w.c, gp::DY());
  j.baseRole = w.baseRole;
  j.baseI = w.baseI;
  j.drive = w.drive;
  j.speed = 45;
  if (!w.drive && !w.followRole.isEmpty()) {
    j.followRole = w.followRole;
    j.followI = w.followI;
    j.ratio = 1;
  }
  const int n = w.seats;
  const double tw = n == 2 ? (w.w - 2) / 2 : w.w;
  for (int k = 0; k < n; ++k) {
    const double off = n == 2 ? (k == 0 ? -1 : 1) * (tw / 2 + 1) : 0;
    const gp_Trsf tt = t * mv(0, off, 0);
    const QString tk = QString("tire|%1|%2|%3|%4").arg(w.dRim).arg(w.d).arg(tw).arg(w.style);
    const double dr = w.dRim, dd = w.d, st = w.style;
    add(p, w.tireRole, tireIdx, "ยาง" + w.title + " " + sideName(w.side) + (n == 2 ? (k == 0 ? " ใน" : " นอก") : ""), "tpu_black", true,
        [tk, tt, dr, dd, tw, st] { return xf(memo(tk, [dr, dd, tw, st] { return tire(dr, dd, tw, int(st)); }), tt); },
        gp_Vec(0, w.side * (70 + 12 * k) * w.s, 0), rotX(90), "TPU 95A ไม่ต้องมีซัพพอร์ต");
    fixTo(p, w.tireRole, tireIdx, w.rimRole, w.idx);
    ++tireIdx;
  }
}


}  // namespace

// the shell's glass: a thin skin just inside the walls where the windows are cut
Sh glassOf(const Outline& o, double wall, const QVector<Sh>& windows) {
  Sh skin = cut(outlineSolid(o, wall), {outlineSolid(o, wall + 1.0)});
  return common(skin, fuse(windows));
}

// a lamp that plugs a hole in the shell, with room behind it for a 5 mm LED
Sh lampOf(const Sh& outer, const Sh& hole, const Sh& led) {
  Sh l = common(outer, hole);
  return led.IsNull() || l.IsNull() ? l : cut(l, {led});
}

void addPower(Plan& p, const gp_Trsf& at, const gp_Vec& exp, bool lipo) {
  if (p.c.ctl == 0) return;
  if (lipo) {
    add(p, "batt", 0, "แบต LiPo 2S 7.4V 350mAh", "cell_blue", false, [at] { return xf(lipo2s(), at); }, exp);
  } else {
    add(p, "batt", 0, "รางถ่าน 18650 สองก้อน", "abs_black", false, [at] { return xf(battery18650(), at); }, exp);
    add(p, "cells", 0, "ถ่าน 18650 3.7V", "cell_blue", false, [at] { return xf(cells18650(), at); }, exp);
  }
  buy(p, "สายไฟ 22AWG แดง/ดำ + สายจัมเปอร์", 1);
  buy(p, "เทปกาวสองหน้า + เคเบิลไทร์เล็ก", 1);
  if (!lipo) buy(p, "ที่ชาร์จถ่าน 18650", 1);
  else buy(p, "ที่ชาร์จ LiPo 2S (balance)", 1);
}

void addSwitch(Plan& p, double x, double y, double pt, double s) {
  if (p.c.ctl == 0) return;
  const gp_Trsf t = mv(x, y, pt + 3.5) * rotX(180);
  add(p, "switch", 0, "สวิตช์เลื่อน เปิด-ปิด", "abs_black", false, [t] { return xf(slideSwitch(), t); }, gp_Vec(0, 0, -20 * s));
}

// ================================================================== car
void car(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  const double D = 65 * s, tw = 26 * s, L = 210 * s, W = 110 * s, WB = 130 * s;
  const double xr = -WB / 2, xa = WB / 2, zc = D / 2;
  const double yw = W / 2 + 2 * s - tw / 2, yin = yw - tw / 2;
  const double pt = zc - 11.5, pb = pt - 3;
  const double dRim = D - 21 * s;

  Steer st;
  st.xf = xa;
  st.ky = yin - 6;
  st.zc = zc;
  st.pt = pt;
  st.pb = pb;
  st.yin = yin;
  st.tol = tol;
  st.s = s;
  Drive dr;
  dr.x = xr;
  dr.yin = yin;
  dr.zc = zc;
  dr.pt = pt;
  dr.pb = pb;
  dr.tol = tol;

  const double xb = -L / 2 + 6 * s, xe = xa + 24 * s;
  const double wn = yin - 3, wW = W / 2 - 3.5 * s, wf = std::max(12.0, st.ky - 7);
  const double xw0 = xr + D / 2 + 6 * s, xw1 = xa - D / 2 - 12 * s;
  const QVector<P2> plan = {{xb, -wn, 4},      {xw0 - 4 * s, -wn, 2}, {xw0, -wW, 3},     {xw1, -wW, 3},
                            {xw1 + 4 * s, -wf, 2}, {xe, -wf, 4},     {xe, wf, 4},       {xw1 + 4 * s, wf, 2},
                            {xw1, wW, 3},      {xw0, wW, 3},         {xw0 - 4 * s, wn, 2}, {xb, wn, 4}};
  const double dz = zc + 11.25 + 2;  // deck underside, above the motors
  const QVector<QPointF> posts = {{xr - 11 - 7 * s, wn - 8 * s}, {xr - 11 - 7 * s, -(wn - 8 * s)},
                                  {xw1 - 6 * s, wW - 12 * s},   {xw1 - 6 * s, -(wW - 12 * s)}};
  const double yb = W / 2 - wall - 6 * s;  // body screws
  const QVector<double> xbs = {-15 * s, 13 * s};
  const double xsw = xb + 9 * s;

  // ---- chassis
  add(p, "chassis", 0, "แชสซี", "abs_black", true, [=] {
    QVector<Sh> v = {prism(plan, 2, pb, pt), st.chassisAdd(c.ctl > 0)};
    for (const QPointF& q : posts) v << cylZ(q.x(), q.y(), 4, pt - 0.1, dz);
    Sh ch = fuse(v);
    QVector<Sh> h = st.chassisHoles();
    h << dr.chassisHoles(1) << dr.chassisHoles(-1);
    for (const QPointF& q : posts) h << cylZ(q.x(), q.y(), 1.3, dz - 8, dz + 1);
    for (double x : xbs)
      for (int sd : {1, -1}) h << cylZ(x, sd * yb, 1.7, pb - 1, pt + 1);
    h << box(xsw - 3, -1.5, pb - 1, xsw + 3, 1.5, pt + 1);
    return cut(ch, h);
  }, gp_Vec(0, 0, 0), gp_Trsf(), "พิมพ์ PLA 3 ผนัง");

  // ---- deck for the battery and the boards
  const double xd0 = xb + 4 * s, xd1 = std::min(xw1 - 4 * s, st.xs() - 12.5), wd = wW - 3 * s;
  const QVector<P2> dplan = {{xd0, -(wn - 1), 4},       {xw0 - 2 * s, -(wn - 1), 2}, {xw0 + 2 * s, -wd, 4}, {xd1, -wd, 4},
                             {xd1, wd, 4},              {xw0 + 2 * s, wd, 4},        {xw0 - 2 * s, wn - 1, 2}, {xd0, wn - 1, 4}};
  add(p, "deck", 0, "แผ่นวางวงจร", "abs_white", true, [=] {
    Sh d = prism(dplan, 2, dz, dz + 2.5);
    QVector<Sh> h = {pegHoles(dplan, dz, dz + 2.5, 5)};
    for (const QPointF& q : posts) h << cylZ(q.x(), q.y(), 1.7, dz - 1, dz + 4);
    return cut(d, h);
  }, gp_Vec(0, 0, 55 * s), gp_Trsf(), "รูตาราง 10 มม. ไว้รัดเคเบิลไทร์");
  buy(p, "สกรู M3×8 (แผ่นวงจร)", 4);

  // ---- drive
  for (int k = 0; k < 2; ++k) addDrive(p, dr, k == 0 ? 1 : -1, k, "", s);
  st.add(p, s);

  // ---- wheels
  int tires = 0;
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    WheelSpec w;
    w.rimRole = "rimR";
    w.tireRole = "tireR";
    w.title = "หลัง";
    w.idx = k;
    w.side = sd;
    w.c = gp_Pnt(xr, sd * yw, zc);
    w.dRim = dRim;
    w.d = D;
    w.w = tw;
    w.hub = c.ctl > 0 ? HubTT : HubM3;
    w.tol = tol;
    w.drive = true;
    w.s = s;
    addWheel(p, w, tires);
  }
  int ft = 0;
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    WheelSpec w;
    w.rimRole = "rimF";
    w.tireRole = "tireF";
    w.title = "หน้า";
    w.idx = k;
    w.side = sd;
    w.c = gp_Pnt(xa, sd * yw, zc);
    w.dRim = dRim;
    w.d = D;
    w.w = tw;
    w.hub = HubM3;
    w.hubIn = 1;
    w.tol = tol;
    w.baseRole = "knuckle";
    w.baseI = k;
    w.followRole = "rimR";
    w.s = s;
    addWheel(p, w, ft);
  }
  buy(p, "สกรู M3×35 (แกนล้อหน้า)", 2);
  if (c.ctl > 0) buy(p, "สกรู M2×8 (ล็อกล้อกับแกนมอเตอร์)", 2);

  // ---- body shell
  Outline o;
  o.side = scaled({{-103, 20, 3}, {103, 20, 3}, {105, 30, 4}, {105, 56, 6}, {98, 68, 10}, {40, 78, 8}, {8, 108, 10},
                   {-62, 112, 12}, {-96, 106, 8}, {-105, 76, 6}, {-105, 30, 4}}, s);
  o.front = scaled({{-55, 18, 0}, {55, 18, 0}, {55, 78, 4}, {44, 112, 6}, {-44, 112, 6}, {-55, 78, 4}}, s);
  o.plan = scaled({{-105, -55, 12}, {105, -55, 18}, {105, 55, 18}, {-105, 55, 12}}, s);
  auto windows = [o, s, W] {
    QVector<Sh> w;
    w << prism(scaled({{30, 81, 2}, {8, 102, 3}, {-20, 105, 3}, {-20, 81, 2}}, s), 0, -W, W);
    w << prism(scaled({{-27, 81, 2}, {-27, 106, 3}, {-60, 108.5, 4}, {-92, 103.5, 4}, {-99, 81, 2}}, s), 0, -W, W);
    w << prism(scaled({{-38, 82, 3}, {38, 82, 3}, {34, 105, 4}, {-34, 105, 4}}, s), 1, 5 * s, 45 * s);
    w << prism(scaled({{-38, 82, 3}, {38, 82, 3}, {35, 101, 4}, {-35, 101, 4}}, s), 1, -112 * s, -86 * s);
    return w;
  };
  auto headHole = [s](int sd, double g) { return box(94 * s, sd * (26 * s + g), 57 * s + g, 112 * s, sd * (44 * s - g), 64 * s - g); };
  auto tailHole = [s](int sd, double g) { return box(-112 * s, sd * (30 * s + g), 62 * s + g, -99 * s, sd * (46 * s - g), 70 * s - g); };
  add(p, "shell", 0, "บอดี้รถ", "abs_red", true, [=] {
    QVector<Sh> tabs;
    for (double x : xbs)
      for (int sd : {1, -1}) {
        const double y0 = sd * (W / 2 - wall - 11 * s), y1 = sd * (W / 2 - wall + 0.5);
        tabs << box(x - 5 * s, y0, pt, x + 5 * s, y1, pt + 6 * s);
      }
    Sh sh = fuse({shellOf(o, wall, 20 * s), fuse(tabs)});
    QVector<Sh> h = windows();
    h << cylY(xr, zc, D / 2 + 4 * s, -W, W) << cylY(xa, zc, D / 2 + 6 * s, -W, W);
    for (int k = 0; k < 4; ++k) h << box(100 * s, -22 * s, (36 + 4 * k) * s, 112 * s, 22 * s, (38 + 4 * k) * s);
    for (int sd : {1, -1}) h << headHole(sd, 0) << tailHole(sd, 0);
    for (double x : xbs)
      for (int sd : {1, -1}) h << cylZ(x, sd * yb, 1.3, pt - 1, pt + 7 * s);
    return cut(sh, h);
  }, gp_Vec(0, 0, 100 * s), gp_Trsf(), "พิมพ์คว่ำปากลง เปิดซัพพอร์ตเฉพาะหลังคา");
  add(p, "glass", 0, "กระจก (แผ่นใสตัดตามแบบ)", "smoke_clear", false, [o, wall, windows] { return glassOf(o, wall, windows()); },
      gp_Vec(0, 0, 100 * s));
  fixTo(p, "glass", 0, "shell", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "abs_white", true, [=] {
      return lampOf(outlineSolid(o, 0), headHole(sd, tol / 2), cylX(sd * 35 * s, 60.5 * s, 2.6, 90 * s, 99 * s));
    }, gp_Vec(25 * s, 0, 100 * s));
    add(p, "lampR", k, QString("ไฟท้าย ") + sideName(sd), "abs_red", true, [=] {
      return lampOf(outlineSolid(o, 0), tailHole(sd, tol / 2), cylX(sd * 38 * s, 66 * s, 2.6, -103 * s, -99 * s));
    }, gp_Vec(-25 * s, 0, 100 * s));
  }
  buy(p, "สกรู M3×8 (ยึดบอดี้จากใต้รถ)", 4);
  if (c.ctl > 0) buy(p, "LED 5 มม. ขาว 2 ดวง แดง 2 ดวง + ตัวต้านทาน 330Ω (ถ้าต้องการไฟ)", 1);

  // ---- electronics
  const double xbat = xd0 + 2 + 38.5;
  addPower(p, mv(xbat, 0, dz + 2.5), gp_Vec(0, 0, 75 * s), false);
  addSwitch(p, xsw, 0, pt, s);
  p.motorCh = 1;
  p.motors = {"มอเตอร์หลังซ้าย+ขวา ต่อขนาน (สลับขั้วตัวขวา)"};
  if (c.ctl > 0) {
    const double sx0 = xbat + 38.5 + 2, sx1 = xd1 - 1;
    QVector<Slot> places = {{QRectF(QPointF(sx0, 1), QPointF(sx1, wd - 1)), dz + 2.5},
                           {QRectF(QPointF(sx0, -(wd - 1)), QPointF(sx1, -1)), dz + 2.5},
                           {QRectF(QPointF(xbat - 36, -19), QPointF(xbat + 36, 19)), dz + 2.5 + 21}};
    placeBoards(p, boardsFor(c, 1, 1), places, gp_Vec(0, 0, 80 * s));
  }

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมดตามตาราง (ยางพิมพ์ TPU) แล้วแต่งรูด้วยดอกสว่าน 3 มม. ให้สกรูหมุนลื่น";
  if (c.ctl > 0)
    p.steps << "ยึดมอเตอร์ TT เข้ากับขายึดด้วยสกรู M3×30 สองตัว แล้วขันขายึดลงแชสซี (M3×8) ให้แกนมอเตอร์ชี้ออกข้างรถ";
  else
    p.steps << "ยึดแกนล้อหลังเข้ากับขายึด แล้วขันขายึดลงแชสซี";
  p.steps << "วางดุมเลี้ยวบนหูแชสซี ใส่ฝาแกนเลี้ยวด้านบน สอดสกรู M3×25 เป็นแกน ขันน็อตล็อกพอให้ดุมหมุนคล่อง";
  p.steps << "ต่อคันส่งเลี้ยวกับแขนดุมทั้งสองข้างด้วย M3×12 + น็อตล็อก";
  if (c.ctl > 0)
    p.steps << "เปิดวงจรให้เซอร์โวไปที่กลาง (90°) ก่อน แล้วสวมแขนเซอร์โวชี้ไปหน้ารถ ขันเซอร์โวห้อยหัวลงกับเสา 2 ต้น สอดหมุด M2 จากปลายแขนลงร่องคันส่ง";
  p.steps << "สวมยางเข้ากับล้อ (ดึงขอบยางข้ามบ่าล้อทีละข้าง)";
  p.steps << (c.ctl > 0 ? "กดล้อหลังเข้าแกนมอเตอร์ ขัน M2 ล็อก · ล้อหน้าใช้สกรู M3×35 ขันเข้าดุมเลี้ยว ไม่ต้องแน่นให้ล้อหมุนฟรี"
                        : "ล้อทั้งสี่ใช้สกรู M3×35 เป็นแกน ไม่ต้องขันแน่นให้ล้อหมุนฟรี");
  if (c.ctl > 0) {
    p.steps << "ขันแผ่นวางวงจรบนเสา 4 ต้น วางรางถ่านและบอร์ดตามแบบ รัดด้วยเคเบิลไทร์ผ่านรูตาราง";
    p.steps << "ใส่สวิตช์ในช่องใต้แชสซี แล้วต่อสายตามหัวข้อ \"ต่อสายไฟ\"";
    p.steps << "ทดลองวิ่งก่อนใส่บอดี้: ล้อหมุนถูกทาง เลี้ยวซ้าย-ขวาเท่ากัน";
  }
  p.steps << "ดันไฟหน้า-ไฟท้ายเข้าช่องบอดี้จากด้านใน (ทากาวเล็กน้อย) ติดแผ่นใสด้านในหน้าต่าง";
  p.steps << "ครอบบอดี้ ขันสกรู M3×8 สี่ตัวจากใต้แชสซีเข้าหูบอดี้";
}

// ================================================================== 10-wheel truck
void truck(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  const double D = 50 * s, twF = 18 * s, twR = 30 * s, W = 120 * s;
  const double xa = 116 * s, xr1 = -60 * s, xr2 = -118 * s, zc = D / 2;
  const double pt = zc - 11.5, pb = pt - 3;
  const double yinR = 30 * s, ywR = yinR + twR / 2;
  const double ywF = W / 2 - 10 * s, yinF = ywF - twF / 2;
  const double dRim = D - 18 * s;
  const double xFront = 152 * s, xRear = -184 * s;

  Steer st;
  st.xf = xa;
  st.ky = yinF - 6;
  st.zc = zc;
  st.pt = pt;
  st.pb = pb;
  st.yin = yinF;
  st.tol = tol;
  st.s = s;
  Drive d1, d2;
  for (Drive* d : {&d1, &d2}) {
    d->yin = yinR;
    d->zc = zc;
    d->pt = pt;
    d->pb = pb;
    d->tol = tol;
  }
  d1.x = xr1;
  d1.dir = 1;
  d2.x = xr2;
  d2.dir = -1;

  const double wf = std::max(12.0, st.ky - 7);
  const double zf = D + 2 * s;          // bed floor underside
  const double xh = -180 * s, zh = zf - 4 * s;  // tipping hinge
  const double coverTop = pt + 40 * s;
  const QVector<QPointF> splice = {{-12 * s, 10 * s}, {-12 * s, -10 * s}, {12 * s, 10 * s}, {12 * s, -10 * s}};
  const QVector<QPointF> coverTabs = {{7 * s, 40 * s}, {7 * s, -40 * s}, {75 * s, 40 * s}, {75 * s, -40 * s}};
  const QVector<QPointF> cabTabs = {{145.5 * s, 13 * s}, {145.5 * s, -13 * s}, {84.5 * s, 13 * s}, {84.5 * s, -13 * s}};

  // ---- chassis: front and rear halves joined by a plate underneath
  const QVector<P2> planF = {{0, -24 * s, 0},  {4 * s, -46 * s, 3}, {80 * s, -46 * s, 3}, {84 * s, -wf, 2}, {xFront, -wf, 4},
                             {xFront, wf, 4}, {84 * s, wf, 2},     {80 * s, 46 * s, 3},  {4 * s, 46 * s, 3}, {0, 24 * s, 0}};
  const QVector<P2> planR = {{0, -24 * s, 0},       {0, 24 * s, 0},        {-146 * s, 24 * s, 2}, {-150 * s, 50 * s, 3},
                             {xRear, 50 * s, 3},     {xRear, -50 * s, 3},   {-150 * s, -50 * s, 3}, {-146 * s, -24 * s, 2}};
  auto tailHole = [s, pt](int sd, double g) { return box(-190 * s, sd * (36 * s + g), pt + 2 * s + g, -182 * s, sd * (46 * s - g), pt + 8 * s - g); };
  add(p, "chassis", 0, "แชสซีหน้า", "abs_black", true, [=] {
    Sh ch = fuse({prism(planF, 2, pb, pt), st.chassisAdd(c.ctl > 0)});
    QVector<Sh> h = st.chassisHoles();
    for (const QPointF& q : splice)
      if (q.x() > 0) h << cylZ(q.x(), q.y(), 1.3, pb - 1, pt + 1);
    for (const QPointF& q : coverTabs) h << cylZ(q.x(), q.y(), 1.7, pb - 1, pt + 1);
    for (const QPointF& q : cabTabs) h << cylZ(q.x(), q.y(), 1.7, pb - 1, pt + 1);
    h << box(40 * s - 3, -1.5, pb - 1, 40 * s + 3, 1.5, pt + 1);  // switch lever
    h << pegHoles(scaled({{50, -40, 3}, {78, -40, 3}, {78, 40, 3}, {50, 40, 3}}, s), pb, pt, 2);
    return cut(ch, h);
  }, gp_Vec(15 * s, 0, 0), gp_Trsf(), "พิมพ์ PLA 3 ผนัง");
  add(p, "chassis", 1, "แชสซีหลัง", "abs_black", true, [=] {
    QVector<Sh> v = {prism(planR, 2, pb, pt)};
    v << cylZ(-8 * s, 0, 4 * s, pt - 0.1, zf - 2.5 * s);  // the bed rests on this
    for (int sd : {1, -1}) v << box(-184 * s, sd * 34 * s, pt - 0.1, -176 * s, sd * 40 * s, zh + 4 * s);  // hinge lugs
    v << box(-188 * s, -50 * s, pb, xRear + 0.1, 50 * s, pt + 10 * s);  // rear bumper
    Sh ch = fuse(v);
    QVector<Sh> h = d1.chassisHoles(1) + d1.chassisHoles(-1) + d2.chassisHoles(1) + d2.chassisHoles(-1);
    for (const QPointF& q : splice)
      if (q.x() < 0) h << cylZ(q.x(), q.y(), 1.3, pb - 1, pt + 1);
    h << cylY(xh, zh, 1.6 + tol / 2, -60 * s, 60 * s);
    for (int sd : {1, -1}) h << tailHole(sd, 0);
    return cut(ch, h);
  }, gp_Vec(-15 * s, 0, 0), gp_Trsf(), "พิมพ์ PLA 3 ผนัง");
  add(p, "splice", 0, "แผ่นต่อแชสซี", "abs_black", true, [=] {
    Sh pl = box(-22 * s, -18 * s, pb - 3, 22 * s, 18 * s, pb);
    QVector<Sh> h;
    for (const QPointF& q : splice) h << cylZ(q.x(), q.y(), 1.7, pb - 4, pb + 1);
    return cut(pl, h);
  }, gp_Vec(0, 0, -25 * s));
  buy(p, "สกรู M3×8 (แผ่นต่อแชสซี)", 4);

  // ---- drive: four motors, one per side of each rear axle
  for (int k = 0; k < 2; ++k) addDrive(p, d1, k == 0 ? 1 : -1, k, "เพลา 1 ", s);
  for (int k = 0; k < 2; ++k) addDrive(p, d2, k == 0 ? 1 : -1, 2 + k, "เพลา 2 ", s);
  st.add(p, s);

  // ---- wheels: 2 in front, 8 behind (dual)
  int tiresR = 0;
  const double xs2[] = {xr1, xr2};
  for (int a = 0; a < 2; ++a)
    for (int k = 0; k < 2; ++k) {
      const int sd = k == 0 ? 1 : -1;
      WheelSpec w;
      w.rimRole = "rimR";
      w.tireRole = "tireR";
      w.title = a == 0 ? "คู่หลัง เพลา 1" : "คู่หลัง เพลา 2";
      w.idx = a * 2 + k;
      w.side = sd;
      w.c = gp_Pnt(xs2[a], sd * ywR, zc);
      w.dRim = dRim;
      w.d = D;
      w.w = twR;
      w.seats = 2;
      w.style = 1;
      w.spokes = 6;
      w.hub = c.ctl > 0 ? HubTT : HubM3;
      w.tol = tol;
      w.drive = true;
      w.s = s;
      addWheel(p, w, tiresR);
    }
  int tiresF = 0;
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    WheelSpec w;
    w.rimRole = "rimF";
    w.tireRole = "tireF";
    w.title = "หน้า";
    w.idx = k;
    w.side = sd;
    w.c = gp_Pnt(xa, sd * ywF, zc);
    w.dRim = dRim;
    w.d = D;
    w.w = twF;
    w.style = 1;
    w.spokes = 6;
    w.hub = HubM3;
    w.hubIn = 1;
    w.tol = tol;
    w.baseRole = "knuckle";
    w.baseI = k;
    w.followRole = "rimR";
    w.s = s;
    addWheel(p, w, tiresF);
  }
  buy(p, "สกรู M3×30 (แกนล้อหน้า)", 2);
  if (c.ctl > 0) buy(p, "สกรู M2×8 (ล็อกล้อกับแกนมอเตอร์)", 4);

  // ---- electronics box behind the cab (looks like the battery box and fuel tanks)
  add(p, "cover", 0, "กล่องวงจร / ถังน้ำมัน", "abs_grey", true, [=] {
    Outline o;
    o.side = {{2 * s, pt, 0}, {80 * s, pt, 0}, {80 * s, coverTop, 3}, {2 * s, coverTop, 3}};
    o.front = {{-48 * s, pt - 1, 0}, {48 * s, pt - 1, 0}, {48 * s, coverTop, 4}, {-48 * s, coverTop, 4}};
    o.plan = {{2 * s, -48 * s, 4}, {80 * s, -48 * s, 4}, {80 * s, 48 * s, 4}, {2 * s, 48 * s, 4}};
    QVector<Sh> v = {shellOf(o, wall, pt)};
    for (int sd : {1, -1}) {
      v << cylX(sd * 47 * s, pt + 15 * s, 11 * s, 14 * s, 66 * s);  // fuel tanks
      v << cylX(sd * 47 * s, pt + 15 * s, 11.6 * s, 22 * s, 24 * s) << cylX(sd * 47 * s, pt + 15 * s, 11.6 * s, 56 * s, 58 * s);
    }
    for (const QPointF& q : coverTabs) v << box(q.x() - 3 * s, q.y() - 4 * s, pt, q.x() + 3 * s, q.y() + 4 * s, pt + 5);
    Sh cv = fuse(v);
    QVector<Sh> h;
    for (const QPointF& q : coverTabs) h << cylZ(q.x(), q.y(), 1.3, pt - 1, pt + 6);
    for (int k = 0; k < 5; ++k) h << box((20 + 9 * k) * s, -30 * s, coverTop - 3, (23 + 9 * k) * s, 30 * s, coverTop + 1);  // vents
    // keep the inside clear of the tanks' solid cores
    h << box(2 * s + wall, -48 * s + wall, pt - 1, 80 * s - wall, 48 * s - wall, coverTop - wall);
    return cut(cv, h);
  }, gp_Vec(0, 0, 85 * s), gp_Trsf(), "พิมพ์คว่ำปากลง");
  buy(p, "สกรู M3×8 (กล่องวงจร)", 4);

  // ---- cab (cab-over)
  Outline o;
  o.side = {{80 * s, pt, 0}, {150 * s, pt, 2}, {152 * s, pt + 5 * s, 2}, {152 * s, 98 * s, 4}, {149 * s, 104 * s, 4},
            {143 * s, 136 * s, 6}, {84 * s, 138 * s, 6}, {80 * s, 132 * s, 3}};
  o.front = {{-60 * s, pt - 1, 0}, {60 * s, pt - 1, 0}, {60 * s, 104 * s, 3}, {57 * s, 138 * s, 6}, {-57 * s, 138 * s, 6}, {-60 * s, 104 * s, 3}};
  o.plan = {{80 * s, -60 * s, 4}, {152 * s, -60 * s, 10}, {152 * s, 60 * s, 10}, {80 * s, 60 * s, 4}};
  auto windows = [s, W] {
    QVector<Sh> w;
    w << prism(scaled({{-52, 107, 3}, {52, 107, 3}, {49, 133, 4}, {-49, 133, 4}}, s), 1, 138 * s, 160 * s);
    w << prism(scaled({{139, 106, 2}, {135, 131, 3}, {108, 133, 3}, {108, 106, 2}}, s), 0, -W, W);
    w << prism(scaled({{-30, 108, 3}, {30, 108, 3}, {30, 126, 3}, {-30, 126, 3}}, s), 1, 74 * s, 90 * s);
    return w;
  };
  auto headHole = [s, pt](int sd, double g) { return box(144 * s, sd * (36 * s + g), pt + 10 * s + g, 160 * s, sd * (52 * s - g), pt + 20 * s - g); };
  add(p, "shell", 0, "หัวเก๋ง", "abs_yellow", true, [=] {
    QVector<Sh> v = {shellOf(o, wall, pt)};
    for (const QPointF& q : cabTabs) {
      const double x0 = q.x() > 100 * s ? 141 * s : 81 * s, x1 = q.x() > 100 * s ? 150.5 * s : 88 * s;
      v << box(x0, q.y() - 5 * s, pt, x1, q.y() + 5 * s, pt + 6);
    }
    v << box(150 * s, -58 * s, pt, 154.5 * s, 58 * s, pt + 10 * s);                 // bumper
    v << box(143 * s, -56 * s, 135 * s, 151 * s, 56 * s, 139 * s);                  // sun visor
    for (int sd : {1, -1}) {
      v << box(145 * s, sd * 59 * s, 100 * s, 149 * s, sd * 69 * s, 103 * s);         // mirror arm
      v << box(143 * s, sd * 67 * s, 78 * s, 149 * s, sd * 72 * s, 104 * s);          // mirror
    }
    Sh sh = fuse(v);
    QVector<Sh> h = windows();
    for (int sd : {1, -1}) h << cylY(xa, zc, D / 2 + 6 * s, sd * (yinF - 5 * s), sd * 80 * s);
    for (int k = 0; k < 5; ++k) h << box(146 * s, -32 * s, (58 + 6 * k) * s, 160 * s, 32 * s, (60.5 + 6 * k) * s);
    for (int sd : {1, -1}) h << headHole(sd, 0);
    for (const QPointF& q : cabTabs) h << cylZ(q.x(), q.y(), 1.3, pt - 1, pt + 7);
    return cut(sh, h);
  }, gp_Vec(0, 0, 120 * s), gp_Trsf(), "พิมพ์คว่ำปากลง เปิดซัพพอร์ต");
  add(p, "glass", 0, "กระจก (แผ่นใสตัดตามแบบ)", "smoke_clear", false, [o, wall, windows] { return glassOf(o, wall, windows()); },
      gp_Vec(0, 0, 120 * s));
  fixTo(p, "glass", 0, "shell", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "abs_white", true, [=] {
      return lampOf(fuse({outlineSolid(o, 0), box(150 * s, -58 * s, pt, 154.5 * s, 58 * s, pt + 10 * s)}), headHole(sd, tol / 2),
                    cylX(sd * 44 * s, pt + 15 * s, 2.6, 140 * s, 149 * s));
    }, gp_Vec(25 * s, 0, 120 * s));
    add(p, "lampR", k, QString("ไฟท้าย ") + sideName(sd), "abs_red", true, [=] {
      return lampOf(box(-188 * s, -50 * s, pb, xRear, 50 * s, pt + 10 * s), tailHole(sd, tol / 2), Sh());
    }, gp_Vec(-25 * s, 0, 0));
  }
  buy(p, "สกรู M3×8 (ยึดหัวเก๋งจากใต้แชสซี)", 4);

  // ---- bed
  const bool dump = c.dump;
  const double hb = (dump ? 34 : 44) * s;
  add(p, "bed", 0, dump ? "กระบะดั๊ม" : "กระบะคอก", dump ? "abs_red" : "abs_green", true, [=] {
    const double x0 = -184 * s, x1 = -2 * s, t = 2.5 * s, ft = 3 * s;
    QVector<Sh> v;
    v << box(x0, -60 * s, zf, x1, 60 * s, zf + ft);
    for (int sd : {1, -1}) v << box(x0, sd * (60 * s - t), zf, x1, sd * 60 * s, zf + hb);
    v << box(x0, -60 * s, zf, x0 + t, 60 * s, zf + hb);                      // tailgate
    v << box(x1 - t, -60 * s, zf, x1, 60 * s, zf + hb + 10 * s);             // front wall, a little higher
    if (dump) v << box(x1 - t, -50 * s, zf + hb + 7 * s, x1 + 8 * s, 50 * s, zf + hb + 10 * s);  // cab guard lip
    for (double x = x0 + 14 * s; x < x1 - 8 * s; x += 24 * s)
      for (int sd : {1, -1}) v << box(x, sd * 60 * s, zf, x + 3 * s, sd * 62 * s, zf + hb);  // ribs
    for (int sd : {1, -1}) {
      v << box(x0, sd * 14 * s, zf - 2.5 * s, x1, sd * 20 * s, zf + 0.1);    // runners
      v << box(x0, sd * 40.5 * s, zh - 4 * s, x0 + 8 * s, sd * 44.5 * s, zf + 0.1);  // hinge ears
    }
    v << box(-14 * s, -20 * s, zf - 2.5 * s, x1, 20 * s, zf + 0.1);
    Sh b = fuse(v);
    QVector<Sh> h = {cylY(xh, zh, 1.6 + tol / 2, -70 * s, 70 * s)};
    if (!dump)
      for (double x = x0 + 6 * s; x + 26 * s < x1; x += 30 * s) h << box(x, -70 * s, zf + 8 * s, x + 22 * s, 70 * s, zf + hb - 6 * s);
    return cut(b, h);
  }, gp_Vec(-10 * s, 0, 95 * s), gp_Trsf(), "ยาว " + QString::number(qRound(182 * s)) + " มม. — วางแนวทแยงถ้าฐานพิมพ์เล็ก");
  buy(p, "สกรู M3×12 (บานพับกระบะ) + น็อต", 2);
  if (dump) {
    JointSpec& j = joint(p, "bed", 0, Joint::Revolute, gp_Pnt(xh, 0, zh), gp::DY());
    j.drive = true;
    j.speed = 4;
    j.lo = 0;
    j.hi = -40;
  }

  // ---- electronics inside the box
  const double xbat = 6 * s + 20.5;
  addPower(p, mv(xbat, 0, pt) * rotZ(90), gp_Vec(0, 0, 60 * s), false);
  addSwitch(p, 40 * s, 0, pt, s);
  p.motorCh = c.ctl >= 2 ? 2 : 1;
  p.motors = p.motorCh > 1 ? QStringList{"เพลาหลัง 1 ซ้าย+ขวา", "เพลาหลัง 2 ซ้าย+ขวา"} : QStringList{"มอเตอร์ทั้ง 4 ตัวต่อขนาน (สลับขั้วข้างขวา)"};
  if (c.ctl > 0) {
    const double sx0 = xbat + 22, sx1 = 78 * s - 1;
    QVector<Slot> places = {{QRectF(QPointF(sx0, 1), QPointF(sx1, 45 * s)), pt},
                           {QRectF(QPointF(sx0, -45 * s), QPointF(sx1, -1)), pt},
                           {QRectF(QPointF(xbat - 19, -36), QPointF(xbat + 19, 36)), pt + 21}};
    placeBoards(p, boardsFor(c, p.motorCh, 1), places, gp_Vec(0, 0, 70 * s));
  }

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมด (ยาง 10 เส้นพิมพ์ TPU) แชสซีหน้า-หลังต่อกันด้วยแผ่นต่อใต้ท้อง สกรู M3×8 สี่ตัว";
  p.steps << (c.ctl > 0 ? "ยึดมอเตอร์ TT สี่ตัวเข้ากับขายึด (M3×30) แล้วขันลงแชสซีหลัง — เพลา 1 หันมอเตอร์ไปหน้า เพลา 2 หันไปหลัง"
                        : "ยึดแกนล้อหลังสี่ชุดเข้ากับขายึด แล้วขันลงแชสซีหลัง");
  p.steps << "ประกอบชุดเลี้ยวหน้า: ดุมเลี้ยว ฝาแกนเลี้ยว สกรูแกน M3×25 และคันส่ง เหมือนรถยนต์";
  if (c.ctl > 0) p.steps << "ตั้งเซอร์โวกลางก่อนสวมแขน ขันเซอร์โวห้อยหัวกับเสา สอดหมุด M2 ลงร่องคันส่ง";
  p.steps << "สวมยางคู่เข้ากับล้อคู่หลัง (2 เส้นต่อล้อ) และยางหน้า แล้วใส่ล้อ";
  if (c.ctl > 0) p.steps << "วางรางถ่านขวางรถในช่องหลังเก๋ง วางบอร์ด ต่อสาย ใส่สวิตช์ในช่องใต้แชสซี ทดสอบ";
  p.steps << "ครอบกล่องวงจร ขัน M3×8 สี่ตัวจากใต้แชสซี";
  p.steps << "ดันไฟหน้าเข้าช่องกันชน ติดแผ่นใสหลังหน้าต่าง ครอบหัวเก๋ง ขัน M3×8 สี่ตัวจากใต้แชสซี";
  p.steps << (dump ? "วางกระบะบนเสารองหน้า สอดสกรู M3×12 ที่บานพับท้ายทั้งสองข้าง — ยกหัวกระบะขึ้นเพื่อเท"
                   : "วางกระบะบนเสารองหน้า สอดสกรู M3×12 ที่หูท้ายทั้งสองข้าง");
}

}  // namespace Kit
