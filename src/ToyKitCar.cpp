// ChangCAD - toy vehicle kits: the car and the 10-wheel truck (steering axle, TT motor drive, body shells).
#include "ToyKitIn.h"

#include <gp_Ax2.hxx>

#include <algorithm>
#include <cmath>

namespace Kit {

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

// a wheel: rim (+ tyres) turning on axis y at c; joints: drive or follow, maybe riding on a knuckle
void addWheel(Plan& p, const WheelSpec& w, int& tireIdx) {
  const gp_Trsf t = mv(w.c.X(), w.c.Y(), w.c.Z()) * (w.side < 0 ? rotZ(180) : gp_Trsf());
  const QString key = QString("rim|%1|%2|%3|%4|%5|%6|%7|%8|%9").arg(w.dRim).arg(w.w).arg(w.hub).arg(w.tol).arg(w.hubIn).arg(w.spokes).arg(w.seats).arg(w.style).arg(w.design);
  const WheelSpec ws = w;
  const gp_Vec out(0, w.side * 45 * w.s, 0);
  Part& rp = add(p, w.rimRole, w.idx, "ล้อ" + w.title + " " + sideName(w.side), w.rimMat, true,
                 [ws, t, key] { return xf(memo(key, [ws] { return rim(ws.dRim, ws.w, ws.hub, ws.tol, ws.hubIn, ws.spokes, ws.seats, ws.design); }), t); }, out,
                 rotX(w.side > 0 ? -90 : 90), w.design == 1 || w.design == 4 ? "พิมพ์หน้าล้อคว่ำลง ก้านล้อพิมพ์แบบสะพาน (bridge) ไม่ต้องซัพพอร์ต" : "พิมพ์หน้าล้อคว่ำลง");
  rp.it.slot = "rim";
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
    w.design = 4;  // five spokes, like a real car's alloy wheel
    w.rimMat = "pla_silver";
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
    w.design = 4;
    w.rimMat = "pla_silver";
    addWheel(p, w, ft);
  }
  buy(p, "สกรู M3×35 (แกนล้อหน้า)", 2);
  if (c.ctl > 0) buy(p, "สกรู M2×8 (ล็อกล้อกับแกนมอเตอร์)", 2);

  // ---- body: a smooth hatchback lofted through cross-sections (drawn at 100 %, scaled with the kit)
  const double zCut = 20 * s;  // the body's open bottom edge, around the chassis plate
  auto X = [s](double v) { return v * s; };
  auto xz = [s](QVector<P2> v) {
    for (P2& q : v) {
      q.x *= s;
      q.y *= s;
      q.r *= s;
    }
    return v;
  };
  const QVector<Sec> lower = scaledSecs({sec(105, 40, 46, 42, 16, 40, 61, 5, 7),  sec(102, 48, 52, 48.5, 14, 42, 67, 5, 8),
                                         sec(94, 51, 54.5, 51, 14, 44, 71.5, 5, 8), sec(60, 52, 55, 52, 14, 46, 76, 5, 8),
                                         sec(40, 52, 55, 52.5, 14, 47, 79, 5, 8),  sec(0, 52, 55, 52.5, 14, 47, 80, 5, 8),
                                         sec(-60, 52, 55, 52.5, 14, 47, 80, 5, 8), sec(-95, 51, 54.5, 51, 14, 46, 79, 5, 8),
                                         sec(-102, 48, 52, 48, 14, 45, 77, 5, 8),  sec(-105, 42, 47, 43, 16, 44, 73, 5, 7)},
                                        s, 0);
  const QVector<Sec> cabin = scaledSecs({sec(42, 49, 49, 46, 72, 75, 77, 1, 3),     sec(36, 49.5, 49.5, 45, 72, 75, 84, 1, 5),
                                         sec(28, 49.5, 49.5, 44, 72, 75, 92, 1, 6), sec(20, 49.5, 49.5, 43, 72, 75, 100, 1, 7),
                                         sec(10, 49.5, 49.5, 42.5, 72, 75, 106, 1, 8), sec(0, 49.5, 49.5, 42.5, 72, 75, 109, 1, 8),
                                         sec(-20, 49.5, 49.5, 42.5, 72, 75, 111.5, 1, 8), sec(-50, 49.5, 49.5, 42.5, 72, 75, 112, 1, 8),
                                         sec(-72, 49.5, 49.5, 42.5, 72, 75, 110.5, 1, 8), sec(-86, 49, 49, 42, 72, 75, 106, 1, 7),
                                         sec(-96, 48.5, 48.5, 41, 72, 75, 98, 1, 6), sec(-102, 47.5, 47.5, 40, 72, 75, 82, 1, 4)},
                                        s, 0);
  const QString gk = QString("carbody|%1|%2").arg(s, 0, 'f', 4).arg(tol, 0, 'f', 3);
  auto G = [gk](const QString& part, std::function<Sh()> f) { return [gk, part, f] { return memo(gk + "|" + part, f); }; };
  auto outer = [gk, lower, cabin] { return memo(gk + "|outer", [&] { return fuse({loftOf(lower, 0), loftOf(cabin, 0)}); }); };
  auto inner = [gk, lower, cabin, wall] {
    return memo(gk + "|inner", [&] { return fuse({loftOf(lower, wall), loftOf(cabin, wall)}); });
  };
  auto windows = [=] {
    QVector<Sh> w;
    w << prism(xz({{35, 81.5, 1}, {13, 102.5, 2.5}, {7, 104, 2.5}, {-8, 104, 2}, {-8, 81.5, 1}}), 0, -W, W);
    w << prism(xz({{-13, 81.5, 1}, {-13, 104, 2}, {-60, 105, 3}, {-77, 102, 3}, {-86, 94, 2}, {-90, 81.5, 1}}), 0, -W, W);
    w << prism(scaled({{-41, 81, 2}, {41, 81, 2}, {35, 104, 4}, {-35, 104, 4}}, s), 1, X(6), X(46));
    w << prism(scaled({{-37, 85, 2}, {37, 85, 2}, {33, 103, 4}, {-33, 103, 4}}, s), 1, X(-110), X(-88));
    return w;
  };
  auto mirY = [](const Sh& sh) {
    gp_Trsf t;
    t.SetMirror(gp_Ax2(gp::Origin(), gp::DY()));
    return xf(sh, t);
  };
  // lamps for the +y side; the other side is the mirror image
  auto headHole = [=](double g) {
    return prism(scaled({{112, 25 + g, 0}, {112, 52 - g, 0}, {100, 55 - g, 1}, {95 + g, 55 - g, 1}, {95 + g, 49, 1}, {101, 41, 2}, {104, 25 + g, 0}}, s),
                 2, X(59) + g, X(68.5) - g);
  };
  auto tailHole = [=](double g) { return box(X(-110), X(32) + g, X(63) + g, X(-99), X(60), X(75) - g); };
  auto grilleHole = [=](double g) {
    return prism(scaled({{-27 + g, 44 + g, 2}, {27 - g, 44 + g, 2}, {30 - g, 53, 3}, {24 - g, 59 - g, 2}, {-24 + g, 59 - g, 2}, {-30 + g, 53, 3}}, s),
                 1, X(96), X(112));
  };
  auto intakeHole = [=](double g) { return prism(scaled({{-33 + g, 28 + g, 1}, {33 - g, 28 + g, 1}, {35 - g, 36 - g, 2}, {-35 + g, 36 - g, 2}}, s), 1, X(96), X(112)); };
  auto mirrorPeg = [=](double g) { return cylY(X(38.5), X(82.5), X(1.4) + g, X(44), X(51.5)); };
  auto gapSlabs = [=] {
    QVector<Sh> v;
    const double g = 0.3 * s;
    for (int sd : {1, -1}) {
      const double ya = sd * X(45), yb = sd * X(70);
      for (double x : {40.5, -10.5}) v << box(X(x) - g, ya, X(26), X(x) + g, yb, X(80));
      v << box(X(-62) - g, ya, X(26), X(-62) + g, yb, X(79));         // back door
      v << box(X(-62), ya, X(26) - g, X(40.5), yb, X(26) + g);         // door bottoms
      v << box(X(43), sd * X(44.7), X(64), X(102), sd * X(45.3), X(84));  // bonnet sides
    }
    v << box(X(42.7), -X(45), X(70), X(43.3), X(45), X(84)) << box(X(101.7), -X(45), X(58), X(102.3), X(45), X(74));
    return v;
  };
  auto gaps = [=] { return memo(gk + "|gaps", [&] { return grooves(loftOf(lower, 0.6 * s), gapSlabs()); }); };
  const double yb2 = W / 2 - wall - 6 * s;
  add(p, "shell", 0, "บอดี้รถ", mainMat("car"), true, G("shell", [=] {
    Sh b = cut(common(outer(), box(-500, -500, zCut, 500, 500, 500)), {inner()});
    QVector<Sh> add_ = {b};
    for (double x : xbs)
      for (int sd : {1, -1}) add_ << box(x - 5 * s, sd * (W / 2 - wall - 11 * s), pt, x + 5 * s, sd * (W / 2 - 3.5 * s), zCut + 6 * s);
    for (int sd : {1, -1})
      for (double x : {14.0, -36.0}) add_ << box(X(x), sd * X(52.5), X(72.5), X(x + 6), sd * X(55.2), X(74.3));  // door handles
    b = fuse(add_);
    QVector<Sh> h = windows();
    for (int sd : {1, -1})  // arches only through the sides, so the bonnet and the floor of the boot stay whole
      h << cylY(xr, zc, D / 2 + 3 * s, sd * (yin - 1), sd * W) << cylY(xa, zc, D / 2 + 4.5 * s, sd * (yin - 1), sd * W);
    for (const Sh& t : {headHole(0), tailHole(0), mirrorPeg(tol / 2)}) h << t << mirY(t);
    h << grilleHole(0) << intakeHole(0) << gaps();
    for (double x : xbs)
      for (int sd : {1, -1}) h << cylZ(x, sd * yb2, 1.3, pt - 1, pt + 7 * s);
    return cut(b, h);
  }), gp_Vec(0, 0, 100 * s), gp_Trsf(), "พิมพ์ตั้งตามรูป (ขอบล่างลงฐาน) เปิดซัพพอร์ตใต้ซุ้มล้อและขอบหน้าต่าง");
  add(p, "glass", 0, "กระจก (แผ่นใสสีชาตัดตามแบบ)", "acrylic_tint", false, G("glass", [=] {
    Sh skin = cut(inner(), {fuse({loftOf(lower, wall + 1), loftOf(cabin, wall + 1)})});
    return common(skin, fuse(windows()));
  }), gp_Vec(0, 0, 100 * s));
  fixTo(p, "glass", 0, "shell", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    auto side = [sd, mirY](const Sh& sh) { return sd > 0 ? sh : mirY(sh); };
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "lamp_clear", true, G(QString("lampF%1").arg(k), [=] {
      return side(common(lampOf(outer(), headHole(tol / 2), cylX(X(40), X(64), 2.6, X(94), X(104))), box(X(97), -500, -50, 500, 500, 500)));
    }), gp_Vec(25 * s, 0, 100 * s), gp_Trsf(), "PETG ใส ใส่ LED 5 มม. ด้านหลังได้");
    fixTo(p, "lampF", k, "shell", 0);
    add(p, "lampR", k, QString("ไฟท้าย ") + sideName(sd), "lamp_red", true, G(QString("lampR%1").arg(k), [=] {
      Sh l = common(lampOf(loftOf(lower, 0), tailHole(tol / 2), cylX(X(42), X(69), 2.6, X(-104), X(-99))), box(-500, -500, -50, X(-99.5), 500, 500));
      return side(cut(l, {loftOf(lower, wall)}));
    }), gp_Vec(-25 * s, 0, 100 * s), gp_Trsf(), "PETG ใสแดง");
    fixTo(p, "lampR", k, "shell", 0);
    Part& mp = add(p, "mirror", k, QString("กระจกมองข้าง ") + sideName(sd), "pla_matte_black", true, G(QString("mirror%1").arg(k), [=] {
      Sh housing = common(prism(scaled({{36, 55.5, 1}, {41.5, 55, 2}, {41.5, 64, 2.5}, {36, 64, 1.2}}, s), 2, X(82), X(89.5)),
                          prism(xz({{36, 82, 1.2}, {41.5, 82, 2.5}, {41.5, 89.5, 2.5}, {36, 89.5, 1.2}}), 0, X(52), X(66)));
      Sh arm = box(X(37), X(51), X(81.3), X(40), X(56), X(83.5));
      Sh m = cut(fuse({housing, arm, mirrorPeg(0)}), {box(X(35), X(56.5), X(82.8), X(36.8), X(63.2), X(88.7))});
      return side(m);
    }), gp_Vec(0, sd * 30 * s, 100 * s), gp_Trsf(), "เสียบหมุดเข้ารูข้างประตู ทากาว");
    mp.it.slot = "trim";
    fixTo(p, "mirror", k, "shell", 0);
  }
  Part& gr = add(p, "grille", 0, "กระจังหน้า", "pla_matte_black", true, G("grille", [=] {
    Sh g = common(common(outer(), grilleHole(tol / 2)), box(X(98), -500, -50, 500, 500, 500));
    QVector<Sh> vents;
    for (int k = 0; k < 3; ++k) vents << box(X(103), -X(25), X(46.5 + 4 * k), X(120), X(25), X(48.5 + 4 * k));
    return cut(g, vents);
  }), gp_Vec(30 * s, 0, 60 * s), gp_Trsf(), "ดันเข้าจากด้านใน ทากาว");
  gr.it.slot = "trim";
  fixTo(p, "grille", 0, "shell", 0);
  Part& ip = add(p, "grille", 1, "ช่องลมกันชนล่าง", "pla_matte_black", true, G("intake", [=] {
    Sh g = common(common(outer(), intakeHole(tol / 2)), box(X(98), -500, -50, 500, 500, 500));
    QVector<Sh> vents;
    for (int k = 0; k < 2; ++k) vents << box(X(104), -X(31), X(29.8 + 2.8 * k), X(120), X(31), X(31.4 + 2.8 * k));
    return cut(g, vents);
  }), gp_Vec(30 * s, 0, 40 * s));
  ip.it.slot = "trim";
  fixTo(p, "grille", 1, "shell", 0);
  buy(p, "สกรู M3×8 (ยึดบอดี้จากใต้รถ)", 4);
  buy(p, "กาวร้อน หรือ กาว E6000 (ติดไฟ กระจัง กระจกมองข้าง)", 1);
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
  p.steps << "ดันไฟหน้า ไฟท้าย กระจังหน้า ช่องลมล่าง เข้าช่องบอดี้จากด้านใน (ทากาวบางๆ) ติดแผ่นใสสีชาด้านในหน้าต่าง เสียบกระจกมองข้าง";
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
      w.design = 3;  // steel truck wheel: a disc with holes, hub ring and nuts
      w.rimMat = "pla_silver";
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
    w.design = 3;
    w.rimMat = "pla_silver";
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

  // ---- cab (cab-over): a smooth cab lofted through cross-sections, a sloped windscreen and a roof visor
  auto X = [s](double v) { return v * s; };
  // a cab section at x (sizes at 100 %), open underneath below the chassis top
  auto cs = [=](double x, double hb, double hm, double ht, double zt, double rt) {
    return sec(X(x), X(hb), X(hm), X(ht), pt - X(10), X(60), X(zt), X(5), X(rt));
  };
  const QVector<Sec> cab = {cs(153, 55, 56, 52.5, 104, 5),      cs(152, 57.5, 58.5, 55, 107, 6),  cs(150, 59, 59.8, 56.2, 115, 7),
                            cs(147, 59.6, 60, 56.8, 125, 8),    cs(143, 59.8, 60, 57, 133, 9),    cs(138, 59.8, 60, 57, 137.5, 10),
                            cs(120, 59.8, 60, 57, 139, 10),     cs(92, 59.8, 60, 57, 138.5, 10),  cs(84, 59.6, 59.8, 56.8, 136, 9),
                            cs(80, 58.5, 59, 56, 132, 7)};
  const QString gk = QString("truckcab|%1|%2").arg(s, 0, 'f', 4).arg(tol, 0, 'f', 3);
  auto G = [gk](const QString& part, std::function<Sh()> f) { return [gk, part, f] { return memo(gk + "|" + part, f); }; };
  auto outer = [cab] { return loftOf(cab, 0); };
  auto windows = [=] {
    QVector<Sh> w;
    w << prism(scaled({{-51, 108, 3}, {51, 108, 3}, {49, 131.5, 5}, {-49, 131.5, 5}}, s), 1, X(140), X(160));
    w << prism(scaled({{146, 108, 2}, {139.5, 131, 3}, {106, 132.5, 3}, {106, 108, 2}}, s), 0, -X(80), X(80));
    w << prism(scaled({{-30, 108, 3}, {30, 108, 3}, {30, 126, 3}, {-30, 126, 3}}, s), 1, X(74), X(90));
    return w;
  };
  auto mirY = [](const Sh& sh) {
    gp_Trsf t;
    t.SetMirror(gp_Ax2(gp::Origin(), gp::DY()));
    return xf(sh, t);
  };
  // +y side; the other side is its mirror
  auto headHole = [=](double g) { return prism(scaled({{33 + g, 40 + g, 2}, {55 - g, 40 + g, 3}, {55 - g, 54 - g, 3}, {33 + g, 54 - g, 2}}, s), 1, X(146), X(160)); };
  auto turnHole = [=](double g) { return prism(scaled({{40 + g, 56 + g, 1}, {55 - g, 56 + g, 2}, {55 - g, 61 - g, 2}, {40 + g, 61 - g, 1}}, s), 1, X(146), X(160)); };
  auto grilleHole = [=](double g) { return prism(scaled({{-40 + g, 64 + g, 3}, {40 - g, 64 + g, 3}, {40 - g, 97 - g, 4}, {-40 + g, 97 - g, 4}}, s), 1, X(146), X(160)); };
  auto mirrorPeg = [=](double g) { return cylY(X(146.5), X(100.5), X(1.4) + g, X(54), X(61)); };
  const double xbF = 153.2 * s, zbT = pt + 17 * s;  // bumper
  auto gaps = [=] {
    return memo(gk + "|gaps", [&] {
      QVector<Sh> v;
      const double g = 0.3 * s;
      for (int sd : {1, -1}) {
        const double ya = sd * X(50), yb = sd * X(70);
        for (double x : {104.0, 149.0}) v << box(X(x) - g, ya, X(58), X(x) + g, yb, X(133));
        v << box(X(104), ya, X(58) - g, X(149), yb, X(58) + g);
      }
      v << box(X(140), -X(50), X(101) - g, X(170), X(50), X(101) + g);  // front lid under the windscreen
      return grooves(loftOf(cab, 0.6 * s), v);
    });
  };
  add(p, "shell", 0, "หัวเก๋ง", mainMat("truck"), true, G("shell", [=] {
    Sh b = common(cut(outer(), {loftOf(cab, wall)}), box(-500, -500, pt, 500, 500, 500));
    QVector<Sh> v = {b};
    for (const QPointF& q : cabTabs) {
      const double x0 = q.x() > 100 * s ? 141 * s : 81 * s, x1 = q.x() > 100 * s ? 150.5 * s : 88 * s;
      v << box(x0, q.y() - 5 * s, pt, x1, q.y() + 5 * s, pt + 6);
    }
    v << prism(scaled({{140, 134.5, 1}, {154, 135.5, 1}, {155, 137, 1}, {140, 139.5, 1}}, s), 0, -X(55), X(55));  // roof visor
    for (int sd : {1, -1}) v << box(X(108), sd * X(57.5), X(97), X(115), sd * X(60.6), X(99));  // door handles
    b = fuse(v);
    QVector<Sh> h = windows();
    for (int sd : {1, -1}) h << cylY(xa, zc, D / 2 + 6 * s, sd * (yinF - 5 * s), sd * 80 * s);
    for (const Sh& t : {headHole(0), turnHole(0), mirrorPeg(tol / 2)}) h << t << mirY(t);
    h << grilleHole(0) << gaps();
    for (const QPointF& q : cabTabs) h << cylZ(q.x(), q.y(), 1.3, pt - 1, pt + 7);
    return cut(b, h);
  }), gp_Vec(0, 0, 120 * s), gp_Trsf(), "พิมพ์คว่ำปากลง เปิดซัพพอร์ตใต้กระบังแดดและซุ้มล้อ");
  add(p, "glass", 0, "กระจก (แผ่นใสสีชาตัดตามแบบ)", "acrylic_tint", false, G("glass", [=] {
    return common(cut(loftOf(cab, wall), {loftOf(cab, wall + 1)}), fuse(windows()));
  }), gp_Vec(0, 0, 120 * s));
  fixTo(p, "glass", 0, "shell", 0);
  Part& gr = add(p, "grille", 0, "กระจังหน้า", "pla_matte_black", true, G("grille", [=] {
    Sh g = common(common(outer(), grilleHole(tol / 2)), box(X(149), -500, -50, 500, 500, 500));
    QVector<Sh> vents;
    for (int k = 0; k < 6; ++k) vents << box(X(151.5), -X(37), X(67 + 5 * k), X(170), X(37), X(69.5 + 5 * k));
    return cut(g, vents);
  }), gp_Vec(30 * s, 0, 120 * s), gp_Trsf(), "ดันเข้าจากด้านใน ทากาว");
  gr.it.slot = "trim";
  fixTo(p, "grille", 0, "shell", 0);
  add(p, "bumper", 0, "กันชนหน้า", "pla_silver", true, G("bumper", [=] {
    Sh bm = prism(scaled({{153.2, -57, 0}, {159, -56, 3}, {161, -50, 3}, {161, 50, 3}, {159, 56, 3}, {153.2, 57, 0}}, s), 2, pt, zbT);
    QVector<Sh> h;
    for (int sd : {1, -1}) h << cylX(sd * X(44), pt + X(9), X(3.2), X(155), X(170));  // fog lamp holes
    h << box(xbF - 1, -X(20), pt + X(4), xbF + X(4), X(20), zbT - X(4));  // lighter: hollow behind
    return cut(bm, h);
  }), gp_Vec(30 * s, 0, 0), gp_Trsf(), "ทากาวติดหน้าแชสซี/หัวเก๋ง");
  fixTo(p, "bumper", 0, "shell", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    auto side = [sd, mirY](const Sh& sh) { return sd > 0 ? sh : mirY(sh); };
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "lamp_clear", true, G(QString("lampF%1").arg(k), [=] {
      return side(common(lampOf(outer(), headHole(tol / 2), cylX(X(44), X(47), 2.6, X(140), X(150))), box(X(150), -500, -50, 500, 500, 500)));
    }), gp_Vec(25 * s, 0, 120 * s), gp_Trsf(), "PETG ใส ใส่ LED 5 มม. ด้านหลังได้");
    fixTo(p, "lampF", k, "shell", 0);
    add(p, "lampT", k, QString("ไฟเลี้ยว ") + sideName(sd), "lamp_amber", true, G(QString("lampT%1").arg(k), [=] {
      return side(common(common(outer(), turnHole(tol / 2)), box(X(150), -500, -50, 500, 500, 500)));
    }), gp_Vec(25 * s, 0, 120 * s));
    fixTo(p, "lampT", k, "shell", 0);
    Part& mp = add(p, "mirror", k, QString("กระจกมองข้าง ") + sideName(sd), "pla_matte_black", true, G(QString("mirror%1").arg(k), [=] {
      Sh housing = prism(scaled({{143, 76, 2}, {149, 76, 2}, {149, 104, 2}, {143, 104, 2}}, s), 0, X(66), X(71.5));
      Sh arm = box(X(145), X(60.5), X(99), X(148), X(68), X(102));
      Sh m = cut(fuse({housing, arm, mirrorPeg(0)}), {box(X(141), X(66.8), X(77.5), X(143.8), X(70.7), X(102.5))});
      return side(m);
    }), gp_Vec(0, sd * 30 * s, 120 * s), gp_Trsf(), "เสียบหมุดเข้ารูข้างเสาหน้า ทากาว");
    mp.it.slot = "trim";
    fixTo(p, "mirror", k, "shell", 0);
    add(p, "lampR", k, QString("ไฟท้าย ") + sideName(sd), "lamp_red", true, [=] {
      return lampOf(box(-188 * s, -50 * s, pb, xRear, 50 * s, pt + 10 * s), tailHole(sd, tol / 2), Sh());
    }, gp_Vec(-25 * s, 0, 0));
  }
  buy(p, "กาวร้อน หรือ กาว E6000 (ติดไฟ กระจัง กันชน กระจกมองข้าง)", 1);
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
  p.steps << "ดันไฟหน้า ไฟเลี้ยว กระจังหน้า เข้าช่องจากด้านในหัวเก๋ง (ทากาวบางๆ) ติดแผ่นใสสีชาหลังหน้าต่าง เสียบกระจกมองข้าง ทากาวติดกันชนใต้หน้าเก๋ง ครอบหัวเก๋ง ขัน M3×8 สี่ตัวจากใต้แชสซี";
  p.steps << (dump ? "วางกระบะบนเสารองหน้า สอดสกรู M3×12 ที่บานพับท้ายทั้งสองข้าง — ยกหัวกระบะขึ้นเพื่อเท"
                   : "วางกระบะบนเสารองหน้า สอดสกรู M3×12 ที่หูท้ายทั้งสองข้าง");
}

}  // namespace Kit
