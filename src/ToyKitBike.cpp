// ChangCAD - toy vehicle kits: a sport bike. Trellis frame, full fairing with a screen, tank, seat cowl,
// single-sided swingarm (it is the motor case), upside-down fork with twin brake discs, exhaust can.
// A generic sport bike of our own: no maker's name or badge, not a copy of any model.
// The working parts are the scooter's: N20 in the swingarm drives the rear wheel, an SG90 hung inside the
// head block steers the fork through an arm, the battery and the boards sit on a deck under the seat.
#include "ToyKitIn.h"

#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp_Ax2.hxx>

#include <algorithm>
#include <cmath>

namespace Kit {
namespace {

Sh tube(const gp_Pnt& a, const gp_Pnt& b, double r) {
  const gp_Vec v(a, b);
  return BRepPrimAPI_MakeCylinder(gp_Ax2(a, gp_Dir(v)), r, v.Magnitude()).Shape();
}

Sh mirrorY(const Sh& sh) {
  gp_Trsf t;
  t.SetMirror(gp_Ax2(gp::Origin(), gp::DY()));
  return xf(sh, t);
}

// a brake disc lying in the XZ plane at y 0..t (t > 0), centred on the origin: drilled ring on five arms,
// with a boss r 2..4 that also spaces it out to the fork leg (boss y 0..tb)
Sh brakeDisc(double ro, double ri, double t, double tb, double bore) {
  Sh ring = cut(cylY(0, 0, ro, 0, t), {cylY(0, 0, ri, -1, t + 1)});
  QVector<Sh> v = {ring, cylY(0, 0, 4.2, 0, tb)};
  for (int k = 0; k < 5; ++k) {
    gp_Trsf r;
    r.SetRotation(gp_Ax1(gp::Origin(), gp::DY()), k * 2 * M_PI / 5);
    v << xf(box(3, -0.01, -1.4, ri + 0.6, t, 1.4), r);
  }
  Sh d = fuse(v);
  QVector<Sh> h = {cylY(0, 0, bore, -1, tb + 1)};
  for (int k = 0; k < 15; ++k) {
    const double a = k * 2 * M_PI / 15, rr = (ro + ri) / 2 + (k % 2 ? 0.9 : -0.9);
    h << cylY(rr * std::cos(a), rr * std::sin(a), 0.65, -1, t + 1);
  }
  return cut(d, h);
}

}  // namespace

void bike(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  auto X = [s](double v) { return v * s; };
  const double D = 64 * s, twR = 22 * s, twF = 16 * s, dRim = D - 20 * s;
  const double xr = -72 * s, xa = 78 * s, zc = D / 2;
  const double pt = 17 * s, pb = pt - 3;
  const double zDeck = D + 3 * s, zt = zDeck + 3 * s;  // deck under the seat, above the rear tyre
  // steering axis: raked 24°, 14 mm trail; S = steering frame (z up the axis, x forward)
  const double rake = 24 * M_PI / 180;
  const gp_Dir U(-std::sin(rake), 0, std::cos(rake)), XS(std::cos(rake), 0, std::sin(rake));
  const double zO = 72 * s;
  const gp_Pnt O(xa + 14 * s - zO * std::tan(rake), 0, zO);
  const gp_Trsf S = frame(O, XS, U);
  auto inS = [O, U, XS](const gp_Pnt& w) {
    gp_Vec v(O, w);
    return gp_Pnt(v.Dot(gp_Vec(XS)), v.Y(), v.Dot(gp_Vec(U)));
  };
  auto toW = [S](double x, double y, double z) { return gp_Pnt(x, y, z).Transformed(S); };
  const gp_Pnt axS = inS(gp_Pnt(xa, 0, zc));
  const double Ht = 26 * s, arm = 10 * s, horn = 10 * s, xsv = -(arm + horn), zo = 8.5;
  const double fbTop = std::max(Ht + 4 * s, zo + 22.7 + 2.5), hb = fbTop + 1;
  const double xfb = xsv - 24.5;  // back of the head block (S)
  const gp_Trsf Tsv = S * mv(xsv, 0, zo) * rotZ(180) * rotX(180);
  const gp_Trsf Thn = S * mv(xsv, 0, zo) * rotX(180);
  const gp_Pnt W1 = toW(xfb - 2, 0, -0.5);  // where the upright meets the head block
  const double xLeg = W1.X();
  const QVector<QPointF> fbTabs = {{xfb + 6, 11 * s}, {xfb + 6, -11 * s}};
  const QVector<QPointF> rbTabs = {{-27 * s, 15 * s}, {-27 * s, -15 * s}, {-113 * s, 0}};
  const double yHub = twR / 2 + 2 * s;      // end of the rear hub (motor side)
  const double yGear = yHub + 1.5;          // N20 gearbox face
  const double yCase0 = yHub + 0.5, yCase1 = yGear + 26 + 2.5, ySplit = yGear + 20.5;
  const double xTr = -100 * s;              // training wheels
  const double dT = 28 * s, wT = 10 * s, yT = 46 * s + 0.5 + wT / 2, zT = dT / 2 + 2;
  const double yLeg = twF / 2 + 3;          // inner face of the fork legs
  const double yArm0 = -(twR / 2 + 3.2), yArm1 = yArm0 - 4 * s;  // right axle arm (y)
  const QString gk = QString("bike|%1|%2").arg(s, 0, 'f', 4).arg(tol, 0, 'f', 3);
  auto G = [gk](const QString& part, std::function<Sh()> f) { return [gk, part, f] { return memo(gk + "|" + part, f); }; };

  // ---- frame: engine floor, upright, the wall the swingarm bolts to and the deck under the seat
  const QVector<P2> deckPlan = {{-117 * s, -14 * s, 8}, {-24 * s, -22 * s, 3}, {-24 * s, 22 * s, 3}, {-117 * s, 14 * s, 8}};
  auto chassisShape = [=] {
    return memo(gk + "|chassis" + QString::number(c.trainer), [&] {
      QVector<Sh> v;
      v << prism({{-30 * s, -20 * s, 6}, {xLeg + 1, -20 * s, 4}, {xLeg + 1, 20 * s, 4}, {-30 * s, 20 * s, 6}}, 2, pb, pt);
      v << prism({{-22 * s, pb, 0}, {22 * s, pb, 0}, {22 * s, W1.Z() - 6 * s, 8}, {14 * s, W1.Z() + 3, 6}, {-14 * s, W1.Z() + 3, 6}, {-22 * s, W1.Z() - 6 * s, 8}},
                 1, xLeg - 4 * s, xLeg + 1);
      v << xf(box(xfb - 2, -16 * s, -0.5, xfb + 14, 16 * s, 2.5), S);  // seat for the head block
      v << box(-30 * s, -22 * s, pb, -24 * s, 22 * s, zDeck + 0.1);
      v << prism(deckPlan, 2, zDeck, zt);
      v << box(-108 * s, -2, zDeck - 4 * s, -30 * s, 2, zDeck + 0.1);  // rib under the deck
      Sh fr = fuse(v);
      QVector<Sh> h;
      for (const QPointF& q : fbTabs) h << xf(cylZ(q.x(), q.y(), 1.7, -2, 4), S);
      for (int z : {-1, 1}) h << cylX(20 * s, zc + z * 6 * s, 1.7, -32 * s, -22 * s);  // swingarm
      for (int z : {-1, 1}) h << cylX(-17 * s, zc + z * 4 * s, 1.7, -32 * s, -22 * s);  // right arm
      h << cylX(23 * s, zc, 3, -32 * s, -22 * s);                                       // motor wires
      for (const QPointF& q : rbTabs) h << cylZ(q.x(), q.y(), 1.7, zDeck - 1, zt + 1);
      if (c.trainer)
        for (int sd : {1, -1}) h << cylZ(xTr, sd * 13 * s, 1.3, zDeck - 1, zt + 1);
      h << box(-12 * s - 3, -1.5, pb - 1, -12 * s + 3, 1.5, pt + 1);  // switch
      h << pegHoles({{-66 * s, -18 * s, 2}, {-30 * s, -18 * s, 2}, {-30 * s, 18 * s, 2}, {-66 * s, 18 * s, 2}}, zDeck, zt, 3);
      return cut(fr, h);
    });
  };
  add(p, "chassis", 0, "โครงรถ (พื้นเครื่อง+ใต้เบาะ)", "abs_black", true, chassisShape, gp_Vec(), gp_Trsf(),
      "พิมพ์ PLA ทึบ 40% มีซัพพอร์ตใต้พื้นเบาะ");

  // ---- head block round the steering head; the servo hangs inside it (hidden under the tank and fairing)
  Outline fo;
  fo.side = {{xfb, 2.5, 0}, {9 * s, 2.5, 0}, {9 * s, fbTop - 6 * s, 6}, {0, fbTop, 8}, {xfb, fbTop, 6}};
  fo.front = {{-20 * s, 2.4, 0}, {20 * s, 2.4, 0}, {17 * s, fbTop + 0.1, 6}, {-17 * s, fbTop + 0.1, 6}};
  fo.plan = {{xfb, -20 * s, 8}, {9 * s, -12 * s, 8}, {9 * s, 12 * s, 8}, {xfb, 20 * s, 8}};
  auto headSolid = [=](double grow) { return memo(gk + "|headsolid" + QString::number(grow), [&] { return xf(outlineSolid(fo, -grow), S); }); };
  add(p, "fbody", 0, "ฐานคอรถ + ที่แขวนเซอร์โว", "abs_black", true, G("fbody", [=] {
    QVector<Sh> v = {shellOf(fo, wall, 2.5)};
    v << cylZ(0, 0, 6 * s, 0, Ht);
    v << box(-9, -1.5, 2.5, 9 * s - 1, 1.5, Ht);
    v << common(outlineSolid(fo, 1), box(-500, -500, zo + 2.3, 500, 500, zo + 4.3));  // shelf the servo hangs on
    for (const QPointF& q : fbTabs) v << box(q.x() - 4, q.y() - 3, 2.5, q.x() + 4, q.y() + 3, 6);
    Sh b = fuse(v);
    QVector<Sh> h;
    h << box(xsv - 17.2, -6.4, zo + 2, xsv + 6.2, 6.4, zo + 5);   // servo body through the shelf
    h << cylZ(0, 0, 3.9 * s, -1, Ht + 1);                       // steerer
    h << cylZ(0, 0, 9.5 * s, Ht + 0.2, fbTop + 1);              // the top clamp turns in here
    h << cylZ(xsv + 8.4, 0, 0.9, zo, zo + 4.4) << cylZ(xsv - 19.4, 0, 0.9, zo, zo + 4.4);
    for (const QPointF& q : fbTabs) h << cylZ(q.x(), q.y(), 1.3, 2, 6.5);
    return xf(cut(b, h), S);
  }), gp_Vec(25 * s, 0, 30 * s), gp_Trsf(), "พิมพ์คว่ำ ด้านบนลง");
  buy(p, "สกรู M3×10 (ฐานคอรถ)", 2);

  // what the steered front end sweeps: wheel, fender and fork legs turned through ±25°
  const double rD = 0.27 * D;  // brake disc radius
  auto sweep = [=] {
    return memo(gk + "|sweep", [&] {
      Sh env = fuse({cylY(xa, zc, D / 2 + 1.5, -(twF / 2 + 2), twF / 2 + 2), cylY(xa, zc, D / 2 + 6 * s, -(yLeg + 1), yLeg + 1),
                     xf(cylZ(axS.X(), 0, yLeg + 7 * s, axS.Z() - 2, -0.4), S), xf(box(-6.5, -(yLeg + 9.5 * s), -4.5, 9.5, yLeg + 9.5 * s, 0), S)});
      QVector<Sh> v;
      for (double a : {-25.0, -12.5, 0.0, 12.5, 25.0}) {
        gp_Trsf r;
        r.SetRotation(gp_Ax1(O, U), a * M_PI / 180);
        v << xf(env, r);
      }
      return fuse(v);
    });
  };

  // ---- upside-down fork with the calipers; the stem goes up through the head block
  add(p, "fork", 0, "โช้คหัวกลับ + คาลิปเปอร์เบรก", "pla_gold", true, G("fork", [=] {
    QVector<Sh> v;
    v << box(-6, -(yLeg + 9 * s), -4, 9, yLeg + 9 * s, -0.5);  // bottom crown
    v << prism({{0, -4, 0}, {-arm, -3.2, 3.2}, {-arm, 3.2, 3.2}, {0, 4, 0}}, 2, -4, -0.5);
    Sh steer = cylZ(0, 0, 3.5 * s, -0.6, Ht + 4 * s);
    steer = cut(steer, {box(2.3 * s, -10, Ht + 0.5, 20, 10, Ht + 10 * s)});
    v << steer;
    const double zMid = axS.Z() * 0.45;  // where the thick outer tubes end
    for (int sd : {1, -1}) {
      const double yl = sd * (yLeg + 3.6 * s);
      v << cylZ(axS.X(), yl, 4.4 * s, zMid, -2);              // outer tube
      v << cylZ(axS.X(), yl, 4.9 * s, zMid - 2 * s, zMid);    // its seal ring
      v << cylZ(axS.X(), yl, 3.2 * s, axS.Z(), zMid);         // inner tube
      v << box(axS.X() - 4 * s, sd * yLeg, axS.Z() - 4 * s, axS.X() + 4 * s, sd * (yLeg + 7 * s), axS.Z() + 6 * s);  // axle foot
    }
    Sh f = xf(fuse(v), S);
    // radial calipers behind each disc, on the leg's inner face
    QVector<Sh> cal;
    for (int sd : {1, -1}) {
      const double a = 160 * M_PI / 180, cx = xa + (rD - 1.5) * std::cos(a), cz = zc + (rD - 1.5) * std::sin(a);
      const double ya = sd * (twF / 2 + 2.1), yb = sd * (yLeg + 0.5);
      cal << box(cx - 4 * s, std::min(ya, yb), cz - 7 * s, cx + 3 * s, std::max(ya, yb), cz + 7 * s);
      cal << box(cx - 2 * s, std::min(ya, yb), cz + 5 * s, xa + 2 * s, std::max(ya, yb), cz + 8 * s);  // its mount up to the foot
    }
    f = fuse({f, fuse(cal)});
    QVector<Sh> h;
    h << xf(cylY(axS.X(), axS.Z(), 1.7 + tol / 2, -50, 50), S);
    h << xf(cylZ(0, 0, 1.3, Ht - 6 * s, Ht + 5 * s), S);
    Sh slot = fuse({box(-arm - 1.5, -1.1 - tol / 2, -5, -arm + 2.5, 1.1 + tol / 2, 1), cylZ(-arm - 1.5, 0, 1.1 + tol / 2, -5, 1),
                    cylZ(-arm + 2.5, 0, 1.1 + tol / 2, -5, 1)});
    h << xf(slot, S);
    // the discs turn between the calipers' pads
    for (int sd : {1, -1}) h << cylY(xa, zc, rD + 0.8, sd > 0 ? twF / 2 - 1 : -(twF / 2 + 2.0), sd > 0 ? twF / 2 + 2.0 : -(twF / 2 - 1));
    return cut(f, h);
  }), gp_Vec(35 * s, 0, -10 * s), gp_Trsf(), "พิมพ์ทึบ 60% แกนคอต้องแข็ง");
  JointSpec& jf = joint(p, "fork", 0, Joint::Revolute, O, U);
  jf.drive = true;
  jf.speed = 10;
  jf.lo = -25;
  jf.hi = 25;
  add(p, "fender", 0, "บังโคลนหน้า", mainMat("bike"), true, G("fender", [=] {
    const double R = 2 * D;
    auto at = [&](double deg) { return P2{xa + R * std::cos(deg * M_PI / 180), zc + R * std::sin(deg * M_PI / 180), 0}; };
    Sh wedge = prism({{xa, zc, 0}, at(25), at(70), at(118)}, 0, -(twF / 2 + 2 * s), twF / 2 + 2 * s);
    Sh ring = cut(cylY(xa, zc, D / 2 + 5 * s, -(twF / 2 + 2 * s), twF / 2 + 2 * s), {cylY(xa, zc, D / 2 + 3 * s, -50, 50)});
    QVector<Sh> v = {common(ring, wedge)};
    const gp_Pnt tp = gp_Pnt(xa, 0, zc).Translated(gp_Vec(U) * (D / 2 + 4 * s));  // where the legs pass the fender
    for (int sd : {1, -1})  // tabs glued to the inner tubes
      v << box(tp.X() - 3 * s, sd * (twF / 2 + 1.5 * s), tp.Z() - 1.5 * s, tp.X() + 3 * s, sd * (yLeg + 0.6), tp.Z() + 1.5 * s);
    return fuse(v);
  }), gp_Vec(30 * s, 0, 20 * s), gp_Trsf(), "ทากาวติดขาโช้ค");
  fixTo(p, "fender", 0, "fork", 0);

  // ---- clip-on bars on the top clamp
  const double zBar = hb + 9 * s;
  add(p, "handle", 0, "แฮนด์จับโช้ค + แผงคอบน", "pla_matte_black", true, G("handle", [=] {
    QVector<Sh> v;
    v << cylZ(0, 0, 7 * s, Ht + 0.6, zBar + 3 * s);
    v << prism({{-8 * s, -13 * s, 4}, {9 * s, -15 * s, 5}, {9 * s, 15 * s, 5}, {-8 * s, 13 * s, 4}}, 2, zBar - 3.5 * s, zBar + 2 * s);  // top clamp
    for (int sd : {1, -1}) {
      v << cylY(-2 * s, zBar, 2.6 * s, sd * 10 * s, sd * 30 * s);   // clip-on
      v << cylY(-2 * s, zBar, 3.6 * s, sd * 21 * s, sd * 31 * s);   // grip
      v << box(1 * s, sd * 18 * s, zBar - 1 * s, 9 * s, sd * 20 * s, zBar + 1 * s);  // lever
    }
    v << cylY(-5 * s, zBar + 1, 4 * s, -6 * s, 6 * s);              // dash pod
    Sh b = fuse(v);
    Sh dbore = cut(cylZ(0, 0, 3.5 * s + tol / 2, Ht + 0.4, Ht + 4 * s + 0.5), {box(2.3 * s + tol / 2, -10, Ht, 20, 10, Ht + 20 * s)});
    b = cut(b, {dbore, cylZ(0, 0, 1.7, Ht, zBar + 4 * s), cylZ(0, 0, 3.2, Ht + 4 * s + 2, zBar + 4 * s)});
    return xf(b, S);
  }), gp_Vec(10 * s, 0, 55 * s), gp_Trsf(), "พิมพ์ด้านบนลง มีซัพพอร์ต");
  fixTo(p, "handle", 0, "fork", 0);
  buy(p, "สกรู M3×12 (ยึดแฮนด์กับแกนคอ)", 1);
  auto barSweep = [=] {
    return memo(gk + "|bars", [&] { return xf(cylZ(0, 0, 33 * s, zBar - 5 * s, zBar + 5 * s), S); });
  };

  // ---- engine (looks): crankcase, cylinder block with fins, head, side covers; two halves glued on the floor
  Outline eo;
  eo.side = {{-24 * s, 13 * s, 3}, {32 * s, 13 * s, 4}, {38 * s, 26 * s, 3}, {44 * s, 48 * s, 3}, {45 * s, 62 * s, 3},
             {12 * s, 63 * s, 3}, {6 * s, 44 * s, 3}, {-20 * s, 44 * s, 6}, {-26 * s, 30 * s, 4}};
  eo.front = {{-23 * s, 12.9 * s, 3}, {23 * s, 12.9 * s, 3}, {26 * s, 30 * s, 2}, {25 * s, 63.1 * s, 3}, {-25 * s, 63.1 * s, 3}, {-26 * s, 30 * s, 2}};
  eo.plan = {{-26.1 * s, -26 * s, 4}, {45.1 * s, -24 * s, 4}, {45.1 * s, 24 * s, 4}, {-26.1 * s, 26 * s, 4}};
  auto engineOuter = [=] { return memo(gk + "|engine", [&] { return outlineSolid(eo, 0); }); };
  // exhaust: header under the right side of the engine, can along the right rear
  const double yEx = -23.5 * s, zEx = 20 * s;
  const double yCan = -27 * s, zCan = zc + 12 * s, xCan0 = -42 * s, xCan1 = -94 * s;
  auto header = [=] {
    QVector<Sh> v;
    v << tube(gp_Pnt(X(36), yEx, X(40)), gp_Pnt(X(34), yEx, zEx), 3.2 * s);
    v << tube(gp_Pnt(X(34), yEx, zEx), gp_Pnt(xCan0 + X(6), yEx, zEx), 3.2 * s);
    v << tube(gp_Pnt(xCan0 + X(6), yEx, zEx), gp_Pnt(xCan0 - X(1), yCan, zCan), 3.2 * s);
    for (const gp_Pnt& q : {gp_Pnt(X(34), yEx, zEx), gp_Pnt(xCan0 + X(6), yEx, zEx)}) v << tube(gp_Pnt(q.X(), q.Y() - 3.2 * s, q.Z()), gp_Pnt(q.X(), q.Y() + 3.2 * s, q.Z()), 3.2 * s);
    return fuse(v);
  };
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    add(p, "engine", k, QString("เครื่องยนต์ (ซีก") + (sd > 0 ? "ซ้าย)" : "ขวา)"), "pla_matte_black", true, G(QString("engine%1").arg(k), [=] {
      Sh e = cut(engineOuter(), {outlineSolid(eo, 2.5 * s)});
      QVector<Sh> v = {e};
      if (sd > 0) v << cylY(-4 * s, 28 * s, 12 * s, 25 * s, 28.5 * s) << cylY(-4 * s, 28 * s, 9 * s, 28 * s, 29.5 * s);  // generator cover
      else v << cylY(2 * s, 30 * s, 13 * s, -28.5 * s, -25 * s) << cylY(2 * s, 30 * s, 6 * s, -29.5 * s, -28 * s);   // clutch cover
      e = fuse(v);
      QVector<Sh> h = {box(-500, sd > 0 ? -500 : 0, -500, 500, sd > 0 ? 0 : 500, 500)};
      for (int f = 0; f < 5; ++f)  // fins on the cylinder block
        h << box(X(12), sd * X(23.5), X(42 + 3.6 * f), X(48), sd * X(40), X(43.2 + 3.6 * f));
      h << chassisShape() << headSolid(0.3) << sweep() << header();
      return cut(e, h);
    }), gp_Vec(0, sd * 40 * s, 0), sd > 0 ? rotX(90) : rotX(-90), "วางด้านผ่ากลางลง ทากาวติดพื้นเครื่องและอีกซีก");
    fixTo(p, "engine", k, "chassis", 0);
  }

  // ---- trellis frame (looks): tubes from the head block back to the swingarm pivot, each side
  auto trellisShape = [=](int sd) {
    return memo(gk + "|trellis" + QString::number(sd), [&] {
      const double y = sd * 27.6 * s, r = 1.7 * s;
      auto P = [&](double x, double z) { return gp_Pnt(X(x), y, X(z)); };
      const QVector<QPair<gp_Pnt, gp_Pnt>> bars = {
          {P(14, 84), P(-12, 76)}, {P(-12, 76), P(-30, 72)}, {P(16, 62), P(-8, 50)}, {P(-8, 50), P(-28, 44)}, {P(14, 84), P(16, 62)},
          {P(14, 84), P(-8, 50)},  {P(-12, 76), P(-8, 50)}, {P(-8, 50), P(-30, 72)}, {P(-30, 72), P(-28, 44)}};
      QVector<Sh> v;
      for (const auto& b : bars) v << tube(b.first, b.second, r);
      for (const gp_Pnt& n : {P(14, 84), P(-12, 76), P(-30, 72), P(16, 62), P(-8, 50), P(-28, 44)}) v << tube(gp_Pnt(n.X(), y - r, n.Z()), gp_Pnt(n.X(), y + r, n.Z()), r);
      return cut(fuse(v), {engineOuter()});
    });
  };
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    Part& fr = add(p, "trellis", k, QString("โครงเหล็กถัก ") + sideName(sd), "abs_green", true, [=] { return trellisShape(sd); },
                   gp_Vec(0, sd * 60 * s, 20 * s), sd > 0 ? rotX(90) : rotX(-90), "ทากาวติดข้างเครื่อง");
    fr.it.slot = "trim";
    fixTo(p, "trellis", k, "chassis", 0);
  }

  const QVector<Sec> tank = scaledSecs({sec(42, 14, 18, 12, 82, 92, 102, 5, 8),  sec(34, 21, 25, 16, 74, 90, 106.5, 6, 10),
                                        sec(20, 23, 26.5, 17, 70, 88, 108, 6, 11), sec(2, 23, 26.5, 17, 70, 88, 106, 6, 11),
                                        sec(-14, 21, 24, 15, 70, 86, 103, 6, 10),  sec(-24, 19, 22, 14, 70, 85, 101, 5, 9)},
                                       s, 0);
  // ---- fairing: a smooth shell from the nose back along the sides, cut to its outline; the screen above it
  const QVector<Sec> fair = scaledSecs({sec(124, 3, 4, 3, 80, 85, 89, 1.5, 2),   sec(118, 12, 15, 10, 72, 83, 93, 4, 5),
                                        sec(108, 20, 24, 15, 60, 82, 98, 6, 7),  sec(96, 24, 28, 18, 40, 80, 102, 8, 8),
                                        sec(80, 27, 30, 20, 22, 76, 104, 8, 9),  sec(62, 29, 31, 21, 20, 70, 104, 8, 9),
                                        sec(44, 29, 31, 22, 20, 64, 103, 8, 9),  sec(26, 29, 31, 22, 20, 60, 100, 8, 8),
                                        sec(8, 28.5, 30, 21, 22, 56, 94, 8, 8)},
                                       s, 0);
  const QVector<P2> fairLine = scaled({{127, 86, 0}, {119, 73, 4}, {100, 68, 6}, {78, 71, 8}, {62, 64, 6}, {52, 46, 8}, {42, 33, 6}, {38, 22, 4},
                                       {20, 21, 6}, {6, 28, 6}, {9, 56, 8}, {22, 95, 10}, {50, 150, 0}, {140, 150, 0}},
                                      s);
  auto headHole = [=](double g) { return prism(scaled({{125, 5.5 + g, 0}, {112, 21 - g, 2}, {104, 21.5 - g, 1}, {116, 5.5 + g, 1}}, s), 2, X(80) + g, X(87.5) - g); };
  auto intake = [=] { return prism(scaled({{-5, 74, 2}, {5, 74, 2}, {5, 82, 2}, {-5, 82, 2}}, s), 1, X(110), X(140)); };
  auto mirrorPeg = [=](double g) { return cylY(X(84), X(98.5), X(1.4) + g, X(16), X(27)); };
  auto fairStays = [=] {  // blocks from the head block's sides out to the fairing's inside, glued
    QVector<Sh> v;
    for (int sd : {1, -1}) v << box(X(50), sd * X(10), X(84), X(60), sd * X(40), X(92));
    return cut(common(fuse(v), loftOf(fair, wall)), {headSolid(0.2), xf(cylZ(0, 0, 7 * s, -1, 200), S)});
  };
  add(p, "fairing", 0, "แฟริ่งหน้า (ชุดสี)", mainMat("bike"), true, G("fairing", [=] {
    Sh shell = common(cut(loftOf(fair, 0), {loftOf(fair, wall)}), prism(fairLine, 0, -X(60), X(60)));
    Sh b = fuse({shell, fairStays()});
    QVector<Sh> h = {sweep(), barSweep(), headSolid(0.4), xf(cylZ(0, 0, 11 * s, Ht - 2, 200), S), engineOuter(), chassisShape(), intake(),
                     loftOf(tank, 0), trellisShape(1), trellisShape(-1), header()};
    for (const Sh& t : {headHole(0), mirrorPeg(tol / 2)}) h << t << mirrorY(t);
    for (int sd : {1, -1})  // side vents
      for (int k = 0; k < 3; ++k) h << box(X(30 + 7 * k), sd * X(24), X(48 - 3 * k), X(34 + 7 * k), sd * X(40), X(70 - 3 * k));
    return cut(b, h);
  }), gp_Vec(40 * s, 0, 20 * s), gp_Trsf(), "พิมพ์ด้านหน้าลง เปิดซัพพอร์ต ทากาวติดฐานคอรถ");
  fixTo(p, "fairing", 0, "fbody", 0);
  const QVector<Sec> scr = scaledSecs({sec(106, 14, 18, 12, 84, 92, 100, 5, 6), sec(94, 19, 23, 15, 84, 94, 110, 6, 7),
                                       sec(82, 21, 24, 16, 84, 96, 120, 6, 8),  sec(70, 21, 23, 15, 86, 98, 127, 6, 8),
                                       sec(62, 19, 21, 13, 88, 100, 128, 6, 7)},
                                      s, 0);
  add(p, "glass", 0, "ชิลด์หน้า (อะคริลิกใสสีชา)", "acrylic_tint", true, G("screen", [=] {
    Sh skin = cut(loftOf(scr, 0), {loftOf(scr, 1.4 * s)});
    Sh keep = prism(scaled({{108, 97, 0}, {96, 101.5, 0}, {80, 103.5, 0}, {62, 104, 0}, {61, 135, 0}, {110, 135, 0}}, s), 0, -X(60), X(60));
    return cut(common(skin, keep), {barSweep(), xf(cylZ(0, 0, 11 * s, Ht - 2, 200), S)});
  }), gp_Vec(30 * s, 0, 50 * s), gp_Trsf(), "พิมพ์ PETG ใส หรือดัดแผ่นใสตามแบบ ทากาวที่ขอบแฟริ่ง");
  fixTo(p, "glass", 0, "fairing", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    auto side = [sd](const Sh& sh) { return sd > 0 ? sh : mirrorY(sh); };
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "lamp_clear", true, G(QString("lampF%1").arg(k), [=] {
      Sh l = cut(common(loftOf(fair, 0), headHole(tol / 2)), {loftOf(fair, wall + 1.5 * s)});
      return side(cut(l, {cylX(X(12), X(84), 2.6, X(100), X(116))}));
    }), gp_Vec(25 * s, 0, 30 * s), gp_Trsf(), "PETG ใส ใส่ LED 5 มม. ด้านหลังได้");
    fixTo(p, "lampF", k, "fairing", 0);
    add(p, "mirror", k, QString("กระจกมองข้าง ") + sideName(sd), "pla_matte_black", true, G(QString("mirror%1").arg(k), [=] {
      Sh housing = prism(scaled({{80, 33, 2}, {88, 31, 2}, {88, 45, 3}, {81, 44, 2}}, s), 2, X(101), X(108.5));
      Sh stalk = tube(gp_Pnt(X(84), X(24), X(98.5)), gp_Pnt(X(84), X(36), X(104)), 1.6 * s);
      Sh m = fuse({housing, stalk, mirrorPeg(0)});
      m = cut(m, {box(X(78), X(34), X(102), X(80.8), X(43), X(107.5)), loftOf(fair, 0)});
      m = fuse({m, mirrorPeg(0)});
      return side(cut(m, {box(-500, -500, -500, 500, X(17), 500)}));
    }), gp_Vec(0, sd * 30 * s, 30 * s), gp_Trsf(), "เสียบหมุดเข้ารูแฟริ่ง ทากาว");
    fixTo(p, "mirror", k, "fairing", 0);
  }

  // ---- tank over the head block
  add(p, "tank", 0, "ถังน้ำมัน (ครอบ)", mainMat("bike"), true, G("tank", [=] {
    Sh t = cut(loftOf(tank, 0), {loftOf(tank, wall)});
    t = common(t, box(-500, -500, zt, 500, 500, 500));
    Sh stay = common(box(X(-4), -X(6), X(70), X(34), X(6), X(112)), loftOf(tank, wall));  // rests on the head block's top
    t = fuse({t, stay, cylZ(X(10), 0, X(5), X(104), X(108.4))});                         // filler cap
    QVector<Sh> h = {headSolid(0.4), barSweep(), xf(cylZ(0, 0, 11 * s, Ht - 2, 200), S)};
    h << cut(cylZ(X(10), 0, X(4.2), X(108), X(109)), {cylZ(X(10), 0, X(3.4), X(107), X(110))});  // cap ring groove
    return cut(t, h);
  }), gp_Vec(0, 0, 40 * s), gp_Trsf(), "พิมพ์คว่ำปากลง ทากาวติดบนฐานคอรถ");
  fixTo(p, "tank", 0, "fbody", 0);

  // ---- seat cowl over the deck, seat and tail light
  const QVector<Sec> tail = scaledSecs({sec(-24, 20, 22.5, 15, 64, 84, 98, 3, 6),    sec(-40, 20, 22, 14, 64, 84, 97.5, 3, 7),
                                        sec(-60, 19, 21, 13, 64, 85, 98.5, 3, 7),    sec(-80, 17, 19, 11.5, 64, 87, 101, 3, 6),
                                        sec(-96, 14.5, 16, 9.5, 64, 90, 104, 3, 5),  sec(-108, 12, 13, 8, 66, 93, 106, 3, 4),
                                        sec(-117, 8.5, 9.5, 6, 70, 96, 106, 2, 3),   sec(-121, 5.5, 6.5, 4.5, 76, 98, 104, 2, 2.5)},
                                       s, zt - 70 * s);
  auto tailHole = [=](double g) { return box(X(-126), -X(6.5) + g, zt + X(27) + g, X(-113), X(6.5) - g, zt + X(32.5) - g); };
  add(p, "rbody", 0, "ท้ายรถ (ครอบใต้เบาะ)", mainMat("bike"), true, G("rbody", [=] {
    Sh b = common(cut(loftOf(tail, 0), {loftOf(tail, wall)}), box(-500, -500, zt, 500, 500, 500));
    QVector<Sh> v = {b};
    for (const QPointF& q : rbTabs) v << box(q.x() - 4, q.y() - 4, zt, q.x() + 4, q.y() + 4, zt + 4);
    b = fuse(v);
    QVector<Sh> h = {tailHole(0)};
    for (const QPointF& q : rbTabs) h << cylZ(q.x(), q.y(), 1.3, zt - 1, zt + 5);
    for (int sd : {1, -1})  // side vents
      for (int k = 0; k < 3; ++k) h << box(X(-96 + 5 * k), sd * X(10), zt + X(14), X(-94 + 5 * k), sd * X(30), zt + X(24));
    return cut(b, h);
  }), gp_Vec(0, 0, 45 * s), gp_Trsf(), "พิมพ์คว่ำปากลง");
  add(p, "seat", 0, "เบาะ", "pla_matte_black", true, G("seat", [=] {
    Sh a = prism(scaled({{-82, 88, 0}, {-22, 88, 0}, {-22, 99, 3}, {-30, 101, 6}, {-70, 100.5, 10}, {-82, 103.5, 3}}, s), 0, -X(19), X(19));
    a = xf(a, mv(0, 0, zt - 70 * s));
    Sh b = prism(scaled({{-84, -13, 7}, {-22, -18, 8}, {-22, 18, 8}, {-84, 13, 7}}, s), 2, zt, zt + X(60));
    return cut(common(a, b), {loftOf(tail, 0), loftOf(tank, 0)});
  }), gp_Vec(0, 0, 70 * s));
  fixTo(p, "seat", 0, "rbody", 0);
  add(p, "lampR", 0, "ไฟท้าย", "lamp_red", true, G("lampR", [=] {
    Sh l = cut(common(loftOf(tail, 0), tailHole(tol / 2)), {loftOf(tail, wall)});
    return cut(l, {cylX(0, zt + X(29.8), 2.6, X(-120), X(-110))});
  }), gp_Vec(-20 * s, 0, 45 * s), gp_Trsf(), "PETG ใสแดง");
  fixTo(p, "lampR", 0, "rbody", 0);
  buy(p, "สกรู M3×8 (ยึดท้ายรถจากใต้พื้นเบาะ)", 4);
  buy(p, "กาวร้อน หรือ กาว E6000 (ติดเครื่อง โครงถัก แฟริ่ง ถัง เบาะ ไฟ)", 1);

  // ---- rear: single-sided swingarm (the motor case, left) and the axle arm with the exhaust (right)
  const QVector<P2> caseSide = scaled({{-85, 21, 11}, {-62, 23, 4}, {-38, 26, 3}, {-30, 23, 4}, {-30, 42, 4}, {-38, 39, 3}, {-62, 43, 4}, {-85, 44, 12}}, s);
  auto caseCavity = [=] {
    return QVector<Sh>{box(xr - 6.2, yGear - 0.6, zc - 5.2, xr + 6.2, yGear + 26.3, zc + 5.2), cylY(xr, zc, 3, yCase0 - 1, yGear + 0.5),
                       box(xr + 5, 20 * s, zc - 2, -29 * s, 26 * s, zc + 2)};
  };
  QVector<QPointF> caseScrews = {{xr - 9 * s, zc + 8 * s}, {-48 * s, zc + 2 * s}};
  add(p, "case", 0, "สวิงอาร์ม + ห้องมอเตอร์ (ซีกใน)", "pla_silver", true, G("case0", [=] {
    Sh b = prism(caseSide, 0, yCase0, ySplit);
    QVector<Sh> h = caseCavity();
    for (int z : {-1, 1}) h << cylX(20 * s, zc + z * 6 * s, 1.3, -40 * s, -29 * s);
    for (const QPointF& q : caseScrews) h << cylY(q.x(), q.y(), 0.9, ySplit - 8, ySplit + 1);
    return cut(b, h);
  }), gp_Vec(0, 25 * s, 0), gp_Trsf(), "วางด้านนอกลง");
  add(p, "case", 1, "ฝาสวิงอาร์ม (ซีกนอก)", "pla_silver", true, G("case1", [=] {
    Sh b = prism(caseSide, 0, ySplit, yCase1);
    b = fuse({b, cylY(xr, zc, 9 * s, yCase1 - 0.5, yCase1 + 1.5)});  // hub nut cover
    QVector<Sh> h = caseCavity();
    for (const QPointF& q : caseScrews) h << cylY(q.x(), q.y(), 1.1, ySplit - 1, yCase1 + 2) << cylY(q.x(), q.y(), 2.2, yCase1 - 1.5, yCase1 + 2);
    for (int k = 0; k < 3; ++k) h << box(X(-66 + 8 * k), yCase1 - 0.8, zc + X(-4), X(-61 + 8 * k), yCase1 + 1, zc + X(6));  // lightening pockets
    return cut(b, h);
  }), gp_Vec(0, 45 * s, 0));
  buy(p, "สกรู M2×10 (ฝาสวิงอาร์ม)", 2);
  buy(p, "สกรู M3×16 (ยึดสวิงอาร์ม/แขนท่อกับโครง)", 4);
  add(p, "muffler", 0, "ท่อไอเสีย + แขนล้อหลัง + คาลิปเปอร์", "pla_chrome", true, G("muffler", [=] {
    QVector<Sh> v;
    v << prism(scaled({{-80, 25, 7}, {-30, 27, 3}, {-30, 37, 3}, {-80, 39, 7}}, s), 0, yArm1, yArm0);
    v << tube(gp_Pnt(xCan0, yCan, zCan), gp_Pnt(xCan1, yCan, zCan + X(6)), 7 * s);            // can
    v << tube(gp_Pnt(xCan1, yCan, zCan + X(6)), gp_Pnt(xCan1 - X(3), yCan, zCan + X(7.3)), 5 * s);  // end cap
    v << tube(gp_Pnt(xCan0 + X(1), yCan, zCan), gp_Pnt(xCan0 - X(2), yCan, zCan - X(0.4)), 7.6 * s);  // band
    v << box(xr - 2 * s, yCan + 2 * s, zc + 6 * s, xr + 12 * s, yArm1 + 0.1, zc + 12 * s);      // can bracket
    v << header();
    // rear caliper below the axle on the arm's inner face
    const double a = 225 * M_PI / 180, cx = xr + (rD - 1.5) * std::cos(a), cz = zc + (rD - 1.5) * std::sin(a);
    v << box(cx - 5 * s, -(twR / 2 + 2.1), cz - 4 * s, cx + 5 * s, yArm0 + 0.1, cz + 3 * s);
    v << box(cx - 2 * s, -(twR / 2 + 2.1), cz, xr + 4 * s, yArm0 + 0.1, zc - 4 * s);
    Sh m = fuse(v);
    QVector<Sh> h = {cylY(xr, zc, 1.7 + tol / 2, yArm1 - 1, yArm0 + 1), cylY(xr, zc, rD + 0.8, -(twR / 2 - 1), -(twR / 2 + 2.0))};
    for (int z : {-1, 1}) h << cylX(-17 * s, zc + z * 4 * s, 1.3, -40 * s, -29 * s);
    h << cylX(yCan, zCan + X(6.6), 2.4 * s, xCan1 - X(5), xCan1 - X(1)) << chassisShape();
    return cut(m, h);
  }), gp_Vec(0, -30 * s, 0), gp_Trsf(), "พิมพ์ด้านนอกลง มีซัพพอร์ต");
  buy(p, "สกรู M3×25 (แกนล้อหลังฝั่งท่อ) + น็อต", 1);

  // ---- wheels and brake discs
  const int rhub = c.ctl > 0 ? HubN20 : HubM3;
  const QString rkey = QString("rim|%1|%2|%3|%4|%5|1|1").arg(dRim).arg(twR).arg(rhub).arg(tol).arg(2 * s);
  const QString fkey = QString("rim|%1|%2|%3|%4|0|1|1").arg(dRim).arg(twF).arg(HubM3).arg(tol);
  const gp_Trsf tR = mv(xr, 0, zc) * rotZ(180);
  const gp_Trsf tF = mv(xa, 0, zc);
  Part& rr = add(p, "rimR", 0, "ล้อหลัง", "pla_matte_black", true, [=] { return xf(memo(rkey, [=] { return rim(dRim, twR, rhub, tol, 2 * s, 5, 1, 1); }), tR); },
                 gp_Vec(0, -40 * s, 0), rotX(90), "พิมพ์หน้าล้อคว่ำลง ก้านล้อพิมพ์แบบสะพาน ไม่ต้องซัพพอร์ต");
  rr.it.slot = "rim";
  add(p, "tireR", 0, "ยางหลัง", "tpu_black", true, [=] { return xf(memo(QString("tire|%1|%2|%3|2").arg(dRim).arg(D).arg(twR), [=] { return tire(dRim, D, twR, 2); }), tR); },
      gp_Vec(0, -60 * s, 0), rotX(90), "TPU 95A");
  Part& rf = add(p, "rimF", 0, "ล้อหน้า", "pla_matte_black", true, [=] { return xf(memo(fkey, [=] { return rim(dRim, twF, HubM3, tol, 0, 5, 1, 1); }), tF); },
                 gp_Vec(60 * s, 0, -10 * s), rotX(-90), "พิมพ์หน้าล้อคว่ำลง ก้านล้อพิมพ์แบบสะพาน ไม่ต้องซัพพอร์ต");
  rf.it.slot = "rim";
  add(p, "tireF", 0, "ยางหน้า", "tpu_black", true, [=] { return xf(memo(QString("tire|%1|%2|%3|2").arg(dRim).arg(D).arg(twF), [=] { return tire(dRim, D, twF, 2); }), tF); },
      gp_Vec(75 * s, 0, -10 * s), rotX(90), "TPU 95A");
  // discs: on the front hub's two ends (spaced out to the legs) and the rear hub's right end
  const double hF = twF / 2;
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    const double y0 = sd > 0 ? hF - 0.6 : -hF;  // hub end
    gp_Trsf t = mv(xa, y0, zc);
    if (sd < 0) t = t * rotZ(180);
    add(p, "discF", k, QString("จานเบรกหน้า ") + sideName(sd), "pla_silver", true, [=] {
      return xf(memo(QString("disc|%1|%2|%3").arg(rD).arg(yLeg - hF + (sd > 0 ? 0.6 : 0)).arg(tol), [=] {
                  return brakeDisc(rD, rD - 5.5 * s, 1.4, yLeg - hF + (sd > 0 ? 0.6 : 0), 1.7 + tol / 2);
                }),
                t);
    }, gp_Vec(40 * s, sd * 30 * s, 0), sd > 0 ? rotX(-90) : rotX(90), "พิมพ์ PLA เงิน วางราบ");
    fixTo(p, "discF", k, "rimF", 0);
  }
  add(p, "discR", 0, "จานเบรกหลัง", "pla_silver", true, [=] {
    const double y0 = -(twR / 2 - 0.6);
    return xf(memo(QString("disc|%1|%2|%3").arg(rD).arg(-yArm0 - (twR / 2 - 0.6)).arg(tol),
                   [=] { return brakeDisc(rD, rD - 5.5 * s, 1.4, -yArm0 - (twR / 2 - 0.6), 1.7 + tol / 2); }),
              mv(xr, y0, zc) * rotZ(180));
  }, gp_Vec(-40 * s, -30 * s, 0), rotX(90), "พิมพ์ PLA เงิน วางราบ");
  fixTo(p, "discR", 0, "rimR", 0);
  JointSpec& jr = joint(p, "rimR", 0, Joint::Revolute, gp_Pnt(xr, 0, zc), gp::DY());
  jr.drive = true;
  jr.speed = 45;
  fixTo(p, "tireR", 0, "rimR", 0);
  JointSpec& jfw = joint(p, "rimF", 0, Joint::Revolute, gp_Pnt(xa, 0, zc), gp::DY());
  jfw.baseRole = "fork";
  jfw.followRole = "rimR";
  fixTo(p, "tireF", 0, "rimF", 0);
  buy(p, "สกรู M3×40 (แกนล้อหน้า) + น็อตล็อก", 1);

  // ---- training wheels, or a rear stand for showing it off
  if (c.trainer) {
    for (int k = 0; k < 2; ++k) {
      const int sd = k == 0 ? 1 : -1;
      add(p, "trainArm", k, QString("ขาล้อพยุง ") + sideName(sd), "abs_grey", true, [=] {
        Sh a = prism({{sd * 9 * s, zDeck, 0}, {sd * 15 * s, zDeck, 2}, {sd * 46 * s, zT + 4 * s, 3}, {sd * 46 * s, zT - 5 * s, 3},
                      {sd * 40 * s, zT - 5 * s, 3}, {sd * 9 * s, zDeck - 6 * s, 2}}, 1, xTr - 4 * s, xTr + 4 * s);
        return cut(a, {cylY(xTr, zT, 1.3, sd * 36 * s, sd * 50 * s), cylZ(xTr, sd * 13 * s, 1.7, zDeck - 8 * s, zDeck + 1)});
      }, gp_Vec(0, sd * 25 * s, -10 * s));
      add(p, "trainWheel", k, QString("ล้อพยุง ") + sideName(sd), "tpu_black", true,
          [=] { return xf(memo(QString("tw|%1|%2").arg(dT).arg(wT), [=] { return wheelPin(dT, wT); }), mv(xTr, sd * yT, zT)); },
          gp_Vec(0, sd * 45 * s, -10 * s), rotX(90));
      JointSpec& j = joint(p, "trainWheel", k, Joint::Revolute, gp_Pnt(xTr, sd * yT, zT), gp::DY());
      j.followRole = "rimR";
      j.ratio = D / dT;
    }
    buy(p, "สกรู M3×20 (แกนล้อพยุง)", 2);
    buy(p, "สกรู M3×12 (ยึดขาล้อพยุง)", 2);
  } else {
    add(p, "stand", 0, "ขาตั้งยกล้อหลัง (ตั้งโชว์)", "pla_matte_black", true, G("stand", [=] {
      const double xb = -122 * s, zb = 4 * s;
      QVector<Sh> v;
      const double yl = 48 * s, yrt = -24 * s;
      v << tube(gp_Pnt(xb, yrt - X(6), zb), gp_Pnt(xb, yl + X(6), zb), 2.6 * s);
      for (double y : {yl, yrt}) {
        v << tube(gp_Pnt(xb, y, zb), gp_Pnt(X(-60), y, X(19)), 2.4 * s);
        v << tube(gp_Pnt(xb, y + X(5), zb), gp_Pnt(xb, y - X(5), zb), 4.5 * s);  // castor
      }
      v << box(X(-66), yCase0 + X(4), X(17), X(-56), yl + X(2), X(23.5));  // pad under the swingarm
      v << box(X(-66), yrt - X(2), X(17), X(-56), yArm1 + X(1), X(26.5));  // pad under the right arm
      return cut(fuse(v), {prism(caseSide, 0, yCase0, yCase1 + 2), chassisShape(), cylY(xr, zc, D / 2 + 1, -50, 50)});
    }), gp_Vec(-40 * s, 0, -20 * s), gp_Trsf(), "ขาตั้งโชว์ ไม่ใช้ตอนวิ่ง");
    p.tips << "ไม่มีล้อพยุง: รถสองล้อตั้งเองไม่ได้ ต้องมีวงจรทรงตัว (ไจโร) ซึ่งชุดนี้ไม่มี · ตั้งโชว์บนขาตั้งยกล้อหลังได้";
  }

  // ---- electronics
  if (c.ctl > 0) {
    const gp_Trsf tm = mv(xr, yGear, zc) * rotZ(180);
    add(p, "n20", 0, "มอเตอร์เกียร์ N20 6V 300rpm", "steel_white", false, [tm] { return xf(n20Motor(), tm); }, gp_Vec(0, 35 * s, 0));
    add(p, "servo", 0, "เซอร์โว SG90 (เลี้ยว)", "servo_blue", false, [Tsv] { return xf(servo(), Tsv); }, gp_Vec(25 * s, 0, 30 * s));
    const double hl = horn;
    add(p, "horn", 0, "แขนเซอร์โว", "abs_white", false, [Thn, hl] { return xf(servoHorn(hl), Thn); }, gp_Vec(25 * s, 0, 30 * s));
    JointSpec& h = joint(p, "horn", 0, Joint::Revolute, toW(xsv, 0, 0), U);
    h.followRole = "fork";
    h.ratio = -arm / horn;
    buy(p, "สกรู M2×8 (หมุดแขนเซอร์โว)", 1);
  } else {
    buy(p, "สกรู M3×30 (แกนล้อหลัง) + น็อตล็อก", 1);
  }
  const double xL = -86.5 * s;
  addPower(p, mv(xL, 0, zt), gp_Vec(0, 0, 60 * s), true);
  addSwitch(p, -12 * s, 0, pt, s);
  p.motorCh = 1;
  p.motors = {"มอเตอร์ล้อหลัง N20"};
  if (c.ctl > 0) {
    p.servos = {"เลี้ยว"};
    QVector<Slot> places = {{QRectF(QPointF(xL + 23.5, -18 * s), QPointF(-32 * s, 18 * s)), zt},
                           {QRectF(QPointF(xL + 23.5, -19 * s), QPointF(-24 * s, 19 * s)), zt + 14},
                           {QRectF(QPointF(xL - 22.5, -10), QPointF(xL + 22.5, 10)), zt + 14}};
    placeBoards(p, boardsFor(c, 1, 1), places, gp_Vec(0, 0, 65 * s));
    buy(p, "เสารองบอร์ด (standoff) M3×12", 4);
  }

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมด ยางพิมพ์ TPU · แต่งรูแกนคอ (3.9 มม.) ให้แกนโช้คหมุนลื่น";
  if (c.ctl > 0) p.steps << "ใส่มอเตอร์ N20 ในสวิงอาร์มซีกใน ร้อยสายออกทางร่องด้านหน้า ปิดฝาด้วย M2×10";
  p.steps << "ยึดสวิงอาร์ม (ซ้าย) และแขนท่อไอเสีย (ขวา) เข้ากับผนังหลังเครื่องด้วย M3×16 จากด้านหน้า";
  p.steps << "ทากาวติดจานเบรกหลังกับดุมล้อด้านขวา สวมยาง ใส่ล้อหลัง: ดุมซ้ายกดเข้าแกน N20 ด้านขวาสอด M3×25 จากแขนท่อเป็นแกน";
  if (c.ctl > 0)
    p.steps << "ตั้งเซอร์โวกลาง ใส่เซอร์โวห้อยหัวลงบนชั้นในฐานคอรถ (หางเซอร์โวไปหลังรถ) ขันสกรูหูเซอร์โว แล้วสวมแขนเซอร์โวชี้ไปหน้ารถ";
  p.steps << "สอดแกนโช้คขึ้นทางท่อคอ ครอบแฮนด์บนยอดแกน ขัน M3×12 จากด้านบน · สอดหมุด M2 จากปลายแขนเซอร์โวลงร่องแขนโช้ค";
  p.steps << "ยึดฐานคอรถบนฐานเอียงของโครงด้วย M3×10 สองตัว · ทากาวจานเบรกหน้าทั้งสองข้างกับดุม ใส่ล้อหน้าระหว่างขาโช้คด้วย M3×40 · ติดบังโคลนหน้า";
  p.steps << "ทากาวเครื่องยนต์สองซีกครอบพื้นเครื่อง แล้วติดโครงถักซ้าย-ขวาข้างเครื่อง";
  if (c.trainer) p.steps << "ขันขาล้อพยุงใต้พื้นเบาะ (M3×12) ใส่ล้อพยุง (M3×20) ให้ลอยจากพื้น ~2 มม. รถจะเอียงเล็กน้อยตอนจอด";
  if (c.ctl > 0) p.steps << "วางแบต LiPo และบอร์ดบนพื้นเบาะ (บอร์ดชั้นบนวางบนเสารอง) ต่อสายตามหัวข้อ \"ต่อสายไฟ\" ใส่สวิตช์ใต้พื้นเครื่อง";
  p.steps << "ครอบท้ายรถ ขัน M3×8 สี่ตัวจากใต้พื้นเบาะ ติดเบาะ ไฟท้าย";
  p.steps << "ติดถังน้ำมันบนฐานคอรถ ติดแฟริ่งหน้า (ขาแฟริ่งด้านในชนข้างฐานคอ) ไฟหน้า ชิลด์ และกระจกมองข้าง";
}

}  // namespace Kit
