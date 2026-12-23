// ChangCAD - toy vehicle kits: the scooter and the excavator.
#include "ToyKitIn.h"

#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp_Ax2.hxx>

#include <algorithm>
#include <cmath>

namespace Kit {
namespace {


// a bar along a bent centre line in the XZ plane (half heights per point), across y0..y1
Sh beam(const QVector<QPointF>& cl, const QVector<double>& hs, double y0, double y1, double r = 3) {
  const int n = cl.size();
  QVector<P2> top, bot;
  for (int i = 0; i < n; ++i) {
    QPointF d;
    if (i == 0) d = cl[1] - cl[0];
    else if (i == n - 1) d = cl[n - 1] - cl[n - 2];
    else {
      QPointF a = cl[i] - cl[i - 1], b = cl[i + 1] - cl[i];
      a /= std::hypot(a.x(), a.y());
      b /= std::hypot(b.x(), b.y());
      d = a + b;
    }
    d /= std::hypot(d.x(), d.y());
    const QPointF nn(-d.y(), d.x());
    const double h = hs.value(i, hs.last());
    top.push_back({cl[i].x() + nn.x() * h, cl[i].y() + nn.y() * h, (i == 0 || i == n - 1) ? 0.0 : r});
    bot.push_back({cl[i].x() - nn.x() * h, cl[i].y() - nn.y() * h, (i == 0 || i == n - 1) ? 0.0 : r});
  }
  QVector<P2> poly = top;
  for (int i = n - 1; i >= 0; --i) poly.push_back(bot[i]);
  return prism(poly, 0, y0, y1);
}

QPointF unit(const QPointF& v) { return v / std::hypot(v.x(), v.y()); }

}  // namespace

// ================================================================== scooter
void moto(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  const double D = 56 * s, tw = 18 * s, dRim = D - 16 * s;
  const double xr = -70 * s, xa = 70 * s, zc = D / 2;
  const double pt = 17 * s, pb = pt - 3;
  const double zDeck = D + 3 * s, zt = zDeck + 3 * s;  // under-seat deck
  // steering axis: raked 24°, 8 mm trail; S = steering frame (z up the axis, x forward)
  const double rake = 24 * M_PI / 180;
  const gp_Dir U(-std::sin(rake), 0, std::cos(rake)), XS(std::cos(rake), 0, std::sin(rake));
  const double zO = 70 * s;
  const gp_Pnt O(xa + 8 * s - zO * std::tan(rake), 0, zO);
  const gp_Trsf S = frame(O, XS, U);
  auto inS = [O, U, XS](const gp_Pnt& w) {
    gp_Vec v(O, w);
    return gp_Pnt(v.Dot(gp_Vec(XS)), v.Y(), v.Dot(gp_Vec(U)));
  };
  auto toW = [S](double x, double y, double z) { return gp_Pnt(x, y, z).Transformed(S); };
  const gp_Pnt axS = inS(gp_Pnt(xa, 0, zc));
  const double Ht = 26 * s, arm = 10 * s, horn = 10 * s, xsv = -(arm + horn), zo = 8.5;
  const double fbTop = std::max(Ht + 4 * s, zo + 22.7 + 2.5), hb = fbTop + 1;
  const double xfb = xsv - 24.5;  // back of the front body (S)
  const gp_Trsf Tsv = S * mv(xsv, 0, zo) * rotZ(180) * rotX(180);
  const gp_Trsf Thn = S * mv(xsv, 0, zo) * rotX(180);
  const gp_Pnt W1 = toW(xfb - 2, 0, -0.5);  // where the leg shield meets the front body
  const double xLeg = W1.X();
  const QVector<QPointF> fbTabs = {{xfb + 6, 11 * s}, {xfb + 6, -11 * s}};
  // tabs that hold the rear body: clear of the boards (x > -68) and of the battery (|y| < 9)
  const QVector<QPointF> rbTabs = {{-74 * s, 15 * s}, {-74 * s, -15 * s}, {-106 * s, 15 * s}, {-106 * s, -15 * s}};
  const double yHub = tw / 2 + 2 * s;      // end of the rear hub (motor side)
  const double yGear = yHub + 1.5;          // N20 gearbox face
  const double yCase0 = yHub + 0.5, yCase1 = yGear + 26 + 2.5, ySplit = yGear + 20.5;
  const double xTr = -118 * s;              // training wheels
  const double dT = 28 * s, wT = 10 * s, yT = 46 * s + 0.5 + wT / 2, zT = dT / 2 + 2;

  // ---- frame: floor, leg shield, upright and the deck under the seat
  add(p, "chassis", 0, "โครงรถ (พื้นวางเท้า+ใต้เบาะ)", "abs_black", true, [=] {
    QVector<Sh> v;
    v << prism({{-30 * s, -20 * s, 6}, {xLeg + 1, -20 * s, 4}, {xLeg + 1, 20 * s, 4}, {-30 * s, 20 * s, 6}}, 2, pb, pt);
    v << prism({{-22 * s, pb, 0}, {22 * s, pb, 0}, {22 * s, W1.Z() - 6 * s, 8}, {14 * s, W1.Z() + 3, 6}, {-14 * s, W1.Z() + 3, 6}, {-22 * s, W1.Z() - 6 * s, 8}},
               1, xLeg - 4 * s, xLeg + 1);
    v << xf(box(xfb - 2, -16 * s, -0.5, xfb + 14, 16 * s, 2.5), S);  // seat for the front body
    v << box(-30 * s, -22 * s, pb, -24 * s, 22 * s, zDeck + 0.1);
    v << prism({{-124 * s, -22 * s, 10}, {-24 * s, -22 * s, 3}, {-24 * s, 22 * s, 3}, {-124 * s, 22 * s, 10}}, 2, zDeck, zt);
    v << box(-110 * s, -2, zDeck - 4 * s, -30 * s, 2, zDeck + 0.1);  // rib under the deck
    Sh fr = fuse(v);
    QVector<Sh> h;
    for (const QPointF& q : fbTabs) h << xf(cylZ(q.x(), q.y(), 1.7, -2, 4), S);
    for (int z : {-1, 1}) h << cylX(20 * s, zc + z * 6 * s, 1.7, -32 * s, -22 * s);       // motor case
    for (int z : {-1, 1}) h << cylX(-12 * s, zc + z * 4 * s, 1.7, -32 * s, -22 * s);      // exhaust arm
    h << cylX(23 * s, zc, 3, -32 * s, -22 * s);                                            // motor wires
    for (const QPointF& q : rbTabs) h << cylZ(q.x(), q.y(), 1.7, zDeck - 1, zt + 1);
    if (c.trainer)
      for (int sd : {1, -1}) h << cylZ(xTr, sd * 19 * s, 1.3, zDeck - 1, zt + 1);
    h << box(-12 * s - 3, -1.5, pb - 1, -12 * s + 3, 1.5, pt + 1);  // switch
    h << pegHoles({{-66 * s, -20 * s, 2}, {-34 * s, -20 * s, 2}, {-34 * s, 20 * s, 2}, {-66 * s, 20 * s, 2}}, zDeck, zt, 3);
    return cut(fr, h);
  }, gp_Vec(), gp_Trsf(), "พิมพ์ PLA ทึบ 40% มีซัพพอร์ตใต้พื้นเบาะ");

  // ---- front body round the steering head; the servo hangs inside it
  Outline fo;
  fo.side = {{xfb, 2.5, 0}, {9 * s, 2.5, 0}, {9 * s, fbTop - 6 * s, 6}, {0, fbTop, 8}, {xfb, fbTop, 6}};
  fo.front = {{-20 * s, 2.4, 0}, {20 * s, 2.4, 0}, {17 * s, fbTop + 0.1, 6}, {-17 * s, fbTop + 0.1, 6}};
  fo.plan = {{xfb, -20 * s, 8}, {9 * s, -12 * s, 8}, {9 * s, 12 * s, 8}, {xfb, 20 * s, 8}};
  add(p, "fbody", 0, "บังลมหน้า (ชุดคอ)", "abs_red", true, [=] {
    QVector<Sh> v = {shellOf(fo, wall, 2.5)};
    v << cylZ(0, 0, 6 * s, 0, Ht);
    v << box(-9, -1.5, 2.5, 9 * s - 1, 1.5, Ht);
    v << common(outlineSolid(fo, 1), box(-500, -500, zo + 2.3, 500, 500, zo + 4.3));  // shelf the servo hangs on
    for (const QPointF& q : fbTabs) v << box(q.x() - 4, q.y() - 3, 2.5, q.x() + 4, q.y() + 3, 6);
    Sh b = fuse(v);
    QVector<Sh> h;
    h << box(xsv - 17.2, -6.4, zo + 2, xsv + 6.2, 6.4, zo + 5);   // servo body through the shelf
    h << cylZ(0, 0, 3.9 * s, -1, Ht + 1);                       // steerer
    h << cylZ(0, 0, 9.5 * s, Ht + 0.2, fbTop + 1);              // the stem turns in here
    h << cylZ(xsv + 8.4, 0, 0.9, zo, zo + 4.4) << cylZ(xsv - 19.4, 0, 0.9, zo, zo + 4.4);
    for (const QPointF& q : fbTabs) h << cylZ(q.x(), q.y(), 1.3, 2, 6.5);
    return xf(cut(b, h), S);
  }, gp_Vec(25 * s, 0, 30 * s), gp_Trsf(), "พิมพ์คว่ำ ด้านบนลง");
  buy(p, "สกรู M3×10 (บังลมหน้า)", 2);

  // ---- fork with mudguard; the stem goes up through the head tube
  add(p, "fork", 0, "โช้คหน้า + บังโคลน", "abs_grey", true, [=] {
    QVector<Sh> v;
    v << box(-6, -(tw / 2 + 5.5 * s), -4, 9, tw / 2 + 5.5 * s, -0.5);
    v << prism({{0, -4, 0}, {-arm, -3.2, 3.2}, {-arm, 3.2, 3.2}, {0, 4, 0}}, 2, -4, -0.5);
    Sh steer = cylZ(0, 0, 3.5 * s, -0.6, Ht + 4 * s);
    steer = cut(steer, {box(2.3 * s, -10, Ht + 0.5, 20, 10, Ht + 10 * s)});
    v << steer;
    for (int sd : {1, -1}) {
      v << box(axS.X() - 3.5 * s, sd * (tw / 2 + 1.5 * s), axS.Z(), axS.X() + 3.5 * s, sd * (tw / 2 + 5 * s), -2);
      v << cylY(axS.X(), axS.Z(), 3.5 * s, sd * (tw / 2 + 1.5 * s), sd * (tw / 2 + 5 * s));
    }
    Sh f = xf(fuse(v), S);
    // mudguard over the front wheel
    const double R = 2 * D;
    auto at = [&](double deg) { return P2{xa + R * std::cos(deg * M_PI / 180), zc + R * std::sin(deg * M_PI / 180), 0}; };
    Sh wedge = prism({{xa, zc, 0}, at(-25), at(30), at(80), at(122)}, 0, -(tw / 2 + 2 * s), tw / 2 + 2 * s);
    Sh ring = cut(cylY(xa, zc, D / 2 + 5 * s, -(tw / 2 + 2 * s), tw / 2 + 2 * s), {cylY(xa, zc, D / 2 + 3 * s, -50, 50)});
    f = fuse({f, common(ring, wedge)});
    QVector<Sh> h;
    h << xf(cylY(axS.X(), axS.Z(), 1.7 + tol / 2, -50, 50), S);
    h << xf(cylZ(0, 0, 1.3, Ht - 6 * s, Ht + 5 * s), S);
    Sh slot = fuse({box(-arm - 1.5, -1.1 - tol / 2, -5, -arm + 2.5, 1.1 + tol / 2, 1), cylZ(-arm - 1.5, 0, 1.1 + tol / 2, -5, 1),
                    cylZ(-arm + 2.5, 0, 1.1 + tol / 2, -5, 1)});
    h << xf(slot, S);
    return cut(f, h);
  }, gp_Vec(35 * s, 0, -10 * s), gp_Trsf(), "พิมพ์ทึบ 60% แกนคอต้องแข็ง");
  JointSpec& jf = joint(p, "fork", 0, Joint::Revolute, O, U);
  jf.drive = true;
  jf.speed = 10;
  jf.lo = -25;
  jf.hi = 25;

  // ---- handlebar with the headlight cowl, on top of the stem
  auto cowl = [=] { return prism({{2, -14 * s, 5}, {22 * s, -11 * s, 6}, {22 * s, 11 * s, 6}, {2, 14 * s, 5}}, 2, hb + 1, hb + 11 * s); };
  auto headHole = [=](double g) { return cylX(0, hb + 6 * s, 5 * s - g, 14 * s, 30 * s); };
  add(p, "handle", 0, "แฮนด์ + หน้ากาก", "abs_red", true, [=] {
    QVector<Sh> v;
    v << cylZ(0, 0, 7 * s, Ht + 0.6, hb + 10 * s);
    v << box(-5 * s, -12 * s, hb + 6 * s, 5 * s, 12 * s, hb + 10 * s);
    v << cylY(-2 * s, hb + 11 * s, 3 * s, -36 * s, 36 * s);
    for (int sd : {1, -1}) {
      v << cylY(-2 * s, hb + 11 * s, 4 * s, sd * 29 * s, sd * 40 * s);
      v << cylZ(-2 * s, sd * 22 * s, 1.5 * s, hb + 11 * s, hb + 25 * s);
      v << box(-3 * s, sd * 17 * s, hb + 24 * s, 1 * s, sd * 29 * s, hb + 31 * s);
    }
    v << cowl();
    Sh b = fuse(v);
    Sh dbore = cut(cylZ(0, 0, 3.5 * s + tol / 2, Ht + 0.4, Ht + 4 * s + 0.5), {box(2.3 * s + tol / 2, -10, Ht, 20, 10, Ht + 20 * s)});
    b = cut(b, {dbore, cylZ(0, 0, 1.7, Ht, hb + 12 * s), cylZ(0, 0, 3.2, Ht + 4 * s + 2, hb + 12 * s), headHole(0)});
    return xf(b, S);
  }, gp_Vec(10 * s, 0, 55 * s), gp_Trsf(), "พิมพ์ด้านหน้าลง มีซัพพอร์ต");
  fixTo(p, "handle", 0, "fork", 0);
  add(p, "lampF", 0, "ไฟหน้า", "abs_white", true, [=] {
    return xf(cut(common(cowl(), headHole(tol / 2)), {cylX(0, hb + 6 * s, 2.6, 10 * s, 19 * s)}), S);
  }, gp_Vec(40 * s, 0, 55 * s));
  fixTo(p, "lampF", 0, "handle", 0);
  buy(p, "สกรู M3×12 (ยึดแฮนด์กับแกนคอ)", 1);

  // ---- rear: motor case (left) and exhaust with the axle arm (right)
  const QVector<P2> caseSide = {{xr - 15 * s, zc - 12 * s, 12 * s}, {-30 * s, zc - 9 * s, 4}, {-30 * s, zc + 9 * s, 4}, {xr - 15 * s, zc + 14 * s, 13 * s}};
  auto caseCavity = [=] {
    return QVector<Sh>{box(xr - 6.2, yGear - 0.6, zc - 5.2, xr + 6.2, yGear + 26.3, zc + 5.2), cylY(xr, zc, 3, yCase0 - 1, yGear + 0.5),
                       box(xr + 5, 20 * s, zc - 2, -29 * s, 26 * s, zc + 2)};
  };
  QVector<QPointF> caseScrews = {{xr - 9 * s, zc + 8 * s}, {-42 * s, zc}};
  add(p, "case", 0, "ห้องมอเตอร์ล้อหลัง (ซีกใน)", "abs_grey", true, [=] {
    Sh b = prism(caseSide, 0, yCase0, ySplit);
    QVector<Sh> h = caseCavity();
    for (int z : {-1, 1}) h << cylX(20 * s, zc + z * 6 * s, 1.3, -40 * s, -29 * s);
    for (const QPointF& q : caseScrews) h << cylY(q.x(), q.y(), 0.9, ySplit - 8, ySplit + 1);
    return cut(b, h);
  }, gp_Vec(0, 25 * s, 0), gp_Trsf(), "วางด้านนอกลง");
  add(p, "case", 1, "ฝาห้องมอเตอร์ (ซีกนอก)", "abs_grey", true, [=] {
    Sh b = prism(caseSide, 0, ySplit, yCase1);
    QVector<Sh> h = caseCavity();
    for (const QPointF& q : caseScrews) h << cylY(q.x(), q.y(), 1.1, ySplit - 1, yCase1 + 1) << cylY(q.x(), q.y(), 2.2, yCase1 - 1.5, yCase1 + 1);
    return cut(b, h);
  }, gp_Vec(0, 45 * s, 0));
  buy(p, "สกรู M2×10 (ฝาห้องมอเตอร์)", 2);
  buy(p, "สกรู M3×16 (ยึดห้องมอเตอร์/ท่อกับโครง)", 4);
  const double ya0 = -(tw / 2 + 1), ya1 = -(tw / 2 + 1 + 4 * s);
  add(p, "muffler", 0, "ท่อไอเสีย + แขนล้อหลัง", "abs_grey", true, [=] {
    QVector<Sh> v;
    v << prism({{xr - 8 * s, zc - 7 * s, 7 * s}, {-30 * s, zc - 5 * s, 3}, {-30 * s, zc + 5 * s, 3}, {xr - 8 * s, zc + 7 * s, 7 * s}}, 0, ya1, ya0);
    v << cylX(-20 * s, zc + 8 * s, 6 * s, xr - 34 * s, xr + 22 * s) << cylX(-20 * s, zc + 8 * s, 3 * s, xr - 40 * s, xr - 33 * s);
    v << box(xr - 6 * s, -20 * s, zc + 2 * s, xr + 14 * s, ya1 + 0.1, zc + 8 * s);
    Sh m = fuse(v);
    QVector<Sh> h = {cylY(xr, zc, 1.7 + tol / 2, ya1 - 1, ya0 + 1)};
    for (int z : {-1, 1}) h << cylX(-12 * s, zc + z * 4 * s, 1.3, -40 * s, -29 * s);
    h << cylX(-20 * s, zc + 8 * s, 1.8 * s, xr - 41 * s, xr - 30 * s);
    return cut(m, h);
  }, gp_Vec(0, -30 * s, 0));
  buy(p, "สกรู M3×20 (แกนล้อหลังฝั่งท่อ) + น็อต", 1);

  // ---- wheels
  const QString rkey = QString("rim|%1|%2|%3|%4|%5").arg(dRim).arg(tw).arg(c.ctl > 0 ? HubN20 : HubM3).arg(tol).arg(2 * s);
  const QString fkey = QString("rim|%1|%2|%3|%4|0").arg(dRim).arg(tw).arg(HubM3).arg(tol);
  const QString tkey = QString("tire|%1|%2|%3|2").arg(dRim).arg(D).arg(tw);
  const int rhub = c.ctl > 0 ? HubN20 : HubM3;
  const gp_Trsf tR = mv(xr, 0, zc) * rotZ(180);
  const gp_Trsf tF = mv(xa, 0, zc);
  add(p, "rimR", 0, "ล้อหลัง", "abs_white", true, [=] { return xf(memo(rkey, [=] { return rim(dRim, tw, rhub, tol, 2 * s, 5); }), tR); },
      gp_Vec(0, -40 * s, 0), rotX(90), "พิมพ์หน้าล้อคว่ำลง");
  add(p, "tireR", 0, "ยางหลัง", "tpu_black", true, [=] { return xf(memo(tkey, [=] { return tire(dRim, D, tw, 2); }), tR); },
      gp_Vec(0, -60 * s, 0), rotX(90), "TPU 95A");
  add(p, "rimF", 0, "ล้อหน้า", "abs_white", true, [=] { return xf(memo(fkey, [=] { return rim(dRim, tw, HubM3, tol, 0, 5); }), tF); },
      gp_Vec(60 * s, 0, -10 * s), rotX(-90), "พิมพ์หน้าล้อคว่ำลง");
  add(p, "tireF", 0, "ยางหน้า", "tpu_black", true, [=] { return xf(memo(tkey, [=] { return tire(dRim, D, tw, 2); }), tF); },
      gp_Vec(75 * s, 0, -10 * s), rotX(90), "TPU 95A");
  JointSpec& jr = joint(p, "rimR", 0, Joint::Revolute, gp_Pnt(xr, 0, zc), gp::DY());
  jr.drive = true;
  jr.speed = 45;
  fixTo(p, "tireR", 0, "rimR", 0);
  JointSpec& jfw = joint(p, "rimF", 0, Joint::Revolute, gp_Pnt(xa, 0, zc), gp::DY());
  jfw.baseRole = "fork";
  jfw.followRole = "rimR";
  fixTo(p, "tireF", 0, "rimF", 0);
  buy(p, "สกรู M3×30 (แกนล้อหน้า) + น็อตล็อก + แหวนรอง 2 ตัว", 1);

  // ---- rear body, seat and tail light
  Outline ro;
  ro.side = {{-120 * s, zt, 2}, {-24 * s, zt, 2}, {-22 * s, zt + 14 * s, 6}, {-40 * s, zt + 27 * s, 10}, {-100 * s, zt + 29 * s, 10}, {-122 * s, zt + 20 * s, 8}};
  ro.front = {{-25 * s, zt - 1, 0}, {25 * s, zt - 1, 0}, {25 * s, zt + 14 * s, 6}, {20 * s, zt + 29.5 * s, 8}, {-20 * s, zt + 29.5 * s, 8}, {-25 * s, zt + 14 * s, 6}};
  ro.plan = {{-122 * s, -20 * s, 12}, {-24 * s, -25 * s, 6}, {-24 * s, 25 * s, 6}, {-122 * s, 20 * s, 12}};
  auto tailHole = [=](double g) { return box(-126 * s, -9 * s + g, zt + 12 * s + g, -116 * s, 9 * s - g, zt + 19 * s - g); };
  add(p, "rbody", 0, "ตัวถังหลัง (ใต้เบาะ)", "abs_red", true, [=] {
    QVector<Sh> v = {shellOf(ro, wall, zt)};
    for (const QPointF& q : rbTabs) v << box(q.x() - 4, q.y() - 4, zt, q.x() + 4, q.y() + 4, zt + 4);
    Sh b = fuse(v);
    QVector<Sh> h = {tailHole(0)};
    for (const QPointF& q : rbTabs) h << cylZ(q.x(), q.y(), 1.3, zt - 1, zt + 5);
    for (int k = 0; k < 3; ++k) h << box((-30 - 4 * k) * s, -22 * s, zt + 6 * s, (-28.5 - 4 * k) * s, 22 * s, zt + 10 * s);  // side vents
    return cut(b, h);
  }, gp_Vec(0, 0, 45 * s), gp_Trsf(), "พิมพ์คว่ำปากลง");
  add(p, "seat", 0, "เบาะ", "abs_black", true, [=] {
    Sh a = prism({{-98 * s, zt + 22 * s, 4}, {-34 * s, zt + 22 * s, 4}, {-31 * s, zt + 30 * s, 6}, {-62 * s, zt + 34 * s, 14}, {-96 * s, zt + 35.5 * s, 8}}, 0, -19 * s, 19 * s);
    Sh b = prism({{-100 * s, -15 * s, 10}, {-30 * s, -18 * s, 10}, {-30 * s, 18 * s, 10}, {-100 * s, 15 * s, 10}}, 2, zt, zt + 60 * s);
    return cut(common(a, b), {outlineSolid(ro, 0)});
  }, gp_Vec(0, 0, 70 * s));
  fixTo(p, "seat", 0, "rbody", 0);
  add(p, "lampR", 0, "ไฟท้าย", "abs_red", true, [=] { return cut(common(outlineSolid(ro, 0), tailHole(tol / 2)), {cylX(0, zt + 15.5 * s, 2.6, -119 * s, -114 * s)}); },
      gp_Vec(-20 * s, 0, 45 * s));
  buy(p, "สกรู M3×8 (ยึดตัวถังหลังจากใต้พื้นเบาะ)", 4);
  buy(p, "กาวร้อน (ติดเบาะ ไฟ)", 1);

  // ---- training wheels
  if (c.trainer) {
    for (int k = 0; k < 2; ++k) {
      const int sd = k == 0 ? 1 : -1;
      add(p, "trainArm", k, QString("ขาล้อพยุง ") + sideName(sd), "abs_grey", true, [=] {
        Sh a = prism({{sd * 16 * s, zDeck, 0}, {sd * 22 * s, zDeck, 2}, {sd * 46 * s, zT + 4 * s, 3}, {sd * 46 * s, zT - 5 * s, 3},
                      {sd * 40 * s, zT - 5 * s, 3}, {sd * 16 * s, zDeck - 6 * s, 2}}, 1, xTr - 4 * s, xTr + 4 * s);
        return cut(a, {cylY(xTr, zT, 1.3, sd * 36 * s, sd * 50 * s), cylZ(xTr, sd * 19 * s, 1.7, zDeck - 8 * s, zDeck + 1)});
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
  const double xL = -92 * s;
  addPower(p, mv(xL, 0, zt), gp_Vec(0, 0, 60 * s), true);
  addSwitch(p, -12 * s, 0, pt, s);
  p.motorCh = 1;
  p.motors = {"มอเตอร์ล้อหลัง N20"};
  if (c.ctl > 0) {
    p.servos = {"เลี้ยว"};
    QVector<Slot> places = {{QRectF(QPointF(-68 * s, -20.5 * s), QPointF(-27 * s, 20.5 * s)), zt},
                           {QRectF(QPointF(-68 * s, -20.5 * s), QPointF(-27 * s, 20.5 * s)), zt + 14},
                           {QRectF(QPointF(xL - 24, -10), QPointF(xL + 24, 10)), zt + 14}};
    placeBoards(p, boardsFor(c, 1, 1), places, gp_Vec(0, 0, 65 * s));
    buy(p, "เสารองบอร์ด (standoff) M3×12", 4);
  }

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมด ยางพิมพ์ TPU · แต่งรูแกนคอ (3.9 มม.) ให้แกนโช้คหมุนลื่น";
  if (c.ctl > 0) p.steps << "ใส่มอเตอร์ N20 ในห้องมอเตอร์ซีกใน ร้อยสายออกทางร่องด้านหน้า ปิดฝาด้วย M2×10";
  p.steps << "ยึดห้องมอเตอร์ (ซ้าย) และท่อไอเสีย (ขวา) เข้ากับเสาหลังพื้นด้วย M3×16 จากด้านหน้า";
  p.steps << "สวมยางเข้าล้อ ใส่ล้อหลัง: ดุมด้านซ้ายกดเข้าแกน N20 ด้านขวาสอด M3×20 จากแขนท่อเป็นแกน";
  if (c.ctl > 0)
    p.steps << "ตั้งเซอร์โวกลาง ใส่เซอร์โวห้อยหัวลงบนชั้นในบังลมหน้า (หางเซอร์โวไปหลังรถ) ขันสกรูหูเซอร์โว แล้วสวมแขนเซอร์โวชี้ไปหน้ารถ";
  p.steps << "สอดแกนโช้คขึ้นทางท่อคอ ครอบแฮนด์บนยอดแกน ขัน M3×12 จากด้านบน · สอดหมุด M2 จากปลายแขนเซอร์โวลงร่องแขนโช้ค";
  p.steps << "ยึดบังลมหน้าบนฐานเอียงของโครงด้วย M3×10 สองตัว ใส่ล้อหน้าระหว่างขาโช้คด้วย M3×30 + แหวนรอง";
  if (c.trainer) p.steps << "ขันขาล้อพยุงใต้พื้นเบาะ (M3×12) ใส่ล้อพยุง (M3×20) ให้ลอยจากพื้น ~2 มม. รถจะเอียงเล็กน้อยตอนจอด";
  if (c.ctl > 0) p.steps << "วางแบต LiPo และบอร์ดบนพื้นเบาะ (บอร์ดชั้นบนวางบนเสารอง) ต่อสายตามหัวข้อ \"ต่อสายไฟ\" ใส่สวิตช์ใต้พื้นวางเท้า";
  p.steps << "ครอบตัวถังหลัง ขัน M3×8 สี่ตัวจากใต้พื้นเบาะ ติดเบาะและไฟด้วยกาว";
  if (!c.trainer) p.tips << "ไม่มีล้อพยุง: รถสองล้อตั้งเองไม่ได้ ต้องมีวงจรทรงตัว (ไจโร) ซึ่งชุดนี้ไม่มี";
}

// ================================================================== excavator
void digger(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  // undercarriage
  const double xs = 65 * s, yt = 48 * s, wt = 28 * s, rS = 18 * s, bt = 3 * s, gr = 2.5 * s;
  const double zc = rS + bt + gr;
  const double floor0 = 8 * s, floorTop = floor0 + 3;
  const double cbTop = std::max(40 * s, zc + 11.25 + 3), lidTop = cbTop + 3;
  const double yin = yt - 11 * s - 2;  // sprocket hub end
  // upper structure
  const double xSl = 4 * s;              // slew axis
  const double zDeck0 = lidTop + 6.8 + 7 + 0.2, zDeck = zDeck0 + 3.5;  // deck underside / top
  const double Y0 = -20, Y1 = 8;         // boom / arm band (holds a servo across)
  const double hl = 10;                  // horn length
  const QPointF J1(34 * s, zDeck + 13 * s), J2(140 * s, zDeck + 51 * s), J3(172 * s, zDeck - 17 * s);
  const QPointF knee(80 * s, zDeck + 65 * s);
  // a hydraulic cylinder lying on a beam between centre-line points a..b (the beam's half depths ha at a,
  // hb at b), from fraction t0 to t1 along it, on the upper side (side = 1) or the other (side = -1):
  // barrel, rod and the two eyes
  auto ram = [s, Y0, Y1](QPointF a, QPointF b, double ha, double hb, double t0, double t1, int side = 1) {
    QPointF d = b - a;
    const double L = std::hypot(d.x(), d.y());
    d /= L;
    QPointF n(-d.y(), d.x());
    if (n.y() * side < 0) n = -n;
    const double r = 4.5 * s, yc = (Y0 + Y1) / 2;
    auto at = [&](double t, double lift) {
      const QPointF c = a + d * (t * L) + n * ((1 - t) * ha + t * hb + lift);
      return gp_Pnt(c.x(), yc, c.y());
    };
    auto rod = [&](const gp_Pnt& p, const gp_Pnt& q, double rr) {
      gp_Vec v(p, q);
      return Sh(BRepPrimAPI_MakeCylinder(gp_Ax2(p, gp_Dir(v)), rr, v.Magnitude()).Shape());
    };
    const double tm = t0 + 0.62 * (t1 - t0);
    QVector<Sh> v;
    v << rod(at(t0, r - 0.8), at(tm, r - 0.8), r);           // barrel
    v << rod(at(tm, r - 0.8), at(t1, r - 0.8), 0.45 * r);    // rod
    for (double t : {t0, t1}) {                              // eyes down to the beam
      const gp_Pnt c = at(t, r - 0.8);
      const gp_Pnt f = at(t, -1);
      v << rod(f, c, 0.5 * r);
    }
    return fuse(v);
  };

  Drive dr;
  dr.x = -xs;
  dr.dir = 1;
  dr.yin = yin;
  dr.zc = zc;
  dr.pt = floorTop;
  dr.pb = floor0;
  dr.tol = tol;

  // ---- undercarriage: car body + both track frames in one piece
  add(p, "under", 0, "โครงล่าง + โครงตีนตะขาบ", "abs_yellow", true, [=] {
    QVector<Sh> v;
    Sh body = box(-82 * s, -33 * s, floor0, 50 * s, 33 * s, cbTop);
    body = cut(body, {box(-82 * s + 2.5, -33 * s + 2.5, floorTop, 50 * s - 2.5, 33 * s - 2.5, cbTop + 1)});
    v << body;
    for (int sd : {1, -1}) {
      v << prism({{-44 * s, zc - 15 * s, 6}, {44 * s, zc - 15 * s, 6}, {44 * s, zc + 15 * s, 6}, {-44 * s, zc + 15 * s, 6}}, 0,
                 sd * (yt - 10 * s), sd * (yt + 10 * s));
      for (double x : {-30.0, 30.0}) v << box((x - 10) * s, sd * 30 * s, zc - 6 * s, (x + 10) * s, sd * (yt - 9 * s), zc + 6 * s);
      for (double x : {-30.0, -10.0, 10.0, 30.0}) v << cylY(x * s, zc - 15 * s, 3 * s, sd * (yt - 12 * s), sd * (yt + 12 * s));
      for (double y : {yt - 13.5 * s, yt + 11.5 * s})  // idler ears
        v << prism({{40 * s, zc - 8 * s, 2}, {xs, zc - 7 * s, 7 * s}, {xs, zc + 7 * s, 7 * s}, {40 * s, zc + 8 * s, 2}}, 0, sd * y, sd * (y + 2 * s));
    }
    Sh u = fuse(v);
    QVector<Sh> h;
    h << dr.chassisHoles(1) << dr.chassisHoles(-1);
    for (int sd : {1, -1}) {
      h << box(-78 * s, sd * 28 * s, zc - 12, -28 * s, sd * 40 * s, zc + 12);  // motor windows
      h << cylY(xs, zc, 1.3, sd * (yt - 15 * s), sd * (yt + 15 * s));
      h << cylY(xs, zc, 1.7 + tol / 2, sd * (yt + 11 * s), sd * (yt + 15 * s));
    }
    for (double x : {-78.0, 46.0})
      for (int sd : {1, -1}) h << cylZ(x * s, sd * 29 * s, 1.3, cbTop - 8, cbTop + 1);
    h << box(-60 * s - 3, -1.5, floor0 - 1, -60 * s + 3, 1.5, floorTop + 1);  // switch
    return cut(u, h);
  }, gp_Vec(), gp_Trsf(), "พิมพ์ PLA 3 ผนัง มีซัพพอร์ตใต้โครงตีนตะขาบ");
  for (int k = 0; k < 2; ++k) addDrive(p, dr, k == 0 ? 1 : -1, k, "", s);

  // ---- sprockets, idlers, track belts
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    const double w = 22 * s;
    const gp_Trsf ts = mv(-xs, sd * yt, zc) * (sd < 0 ? rotZ(180) : gp_Trsf());
    const gp_Trsf ti = mv(xs, sd * yt, zc) * (sd < 0 ? rotZ(180) : gp_Trsf());
    const int hub = c.ctl > 0 ? HubTT : HubM3;
    const double hubIn = yt - w / 2 - yin;
    add(p, "sprocket", k, QString("เฟืองขับตีนตะขาบ ") + sideName(sd), "abs_black", true, [=] {
      return xf(memo(QString("spr|%1|%2|%3|%4").arg(rS).arg(w).arg(hub).arg(tol), [=] {
        Sh g = cylY(0, 0, rS, -w / 2, w / 2);
        QVector<Sh> notch;
        for (int i = 0; i < 14; ++i) notch << xf(box(rS - 1.2, -w, -1.2, rS + 1, w, 1.2), rotY(360.0 * i / 14));
        g = cut(g, notch);
        g = fuse({g, cylY(0, 0, 7, -w / 2 - hubIn, -w / 2 + 0.1)});
        QVector<Sh> bore;
        const double y0 = -w / 2 - hubIn;
        if (hub == HubTT)
          bore << common(cylY(0, 0, 2.7 + tol / 2, y0 - 1, y0 + 9.2), box(-1.85 - tol / 2, y0 - 2, -5, 1.85 + tol / 2, y0 + 10, 5)) << cylY(0, 0, 1.1, y0, w);
        else
          bore << cylY(0, 0, 1.7 + tol / 2, y0 - 1, w);
        for (int i = 0; i < 6; ++i) bore << cylY(0.6 * rS * std::cos(i * M_PI / 3), 0.6 * rS * std::sin(i * M_PI / 3), 0.16 * rS, -w / 2 + 3, w);
        return cut(g, bore);
      }), ts);
    }, gp_Vec(0, sd * 40 * s, 0), rotX(sd > 0 ? -90 : 90));
    JointSpec& js = joint(p, "sprocket", k, Joint::Revolute, gp_Pnt(-xs, sd * yt, zc), gp::DY());
    js.drive = true;
    js.speed = 30;
    add(p, "idler", k, QString("ล้อนำตีนตะขาบ ") + sideName(sd), "abs_black", true, [=] {
      return xf(memo(QString("idl|%1|%2|%3").arg(rS).arg(w).arg(tol), [=] {
        Sh g = fuse({cylY(0, 0, rS - 0.3, -w / 2 + 1.5, w / 2 - 1.5), cylY(0, 0, 8, -w / 2 + 1, w / 2 - 1)});
        QVector<Sh> h = {cylY(0, 0, 1.7 + tol / 2, -w, w)};
        for (int i = 0; i < 5; ++i) h << cylY(0.62 * rS * std::cos(i * 2 * M_PI / 5), 0.62 * rS * std::sin(i * 2 * M_PI / 5), 0.17 * rS, -w, w);
        return cut(g, h);
      }), ti);
    }, gp_Vec(0, sd * 40 * s, 0), rotX(90));
    JointSpec& ji = joint(p, "idler", k, Joint::Revolute, gp_Pnt(xs, sd * yt, zc), gp::DY());
    ji.followRole = "sprocket";
    ji.followI = k;
    add(p, "track", k, QString("สายพานตีนตะขาบ ") + sideName(sd), "tpu_black", true, [=] {
      return memo(QString("trk|%1|%2|%3|%4|%5").arg(xs).arg(rS).arg(bt).arg(wt).arg(sd), [=] {
        const double ro = rS + bt, y0 = sd * yt - wt / 2, y1 = sd * yt + wt / 2;
        auto stadium = [&](double r) { return prism({{-xs - r, zc - r, r}, {xs + r, zc - r, r}, {xs + r, zc + r, r}, {-xs - r, zc + r, r}}, 0, y0, y1); };
        Sh loop = cut(stadium(ro), {stadium(rS)});
        QVector<Sh> g = {loop};
        const double pitch = 9 * s;
        for (double x = -xs; x <= xs + 0.1; x += pitch) {
          g << box(x - 1.6 * s, y0, zc - ro - gr, x + 1.6 * s, y1, zc - ro + 0.2);
          g << box(x - 1.6 * s, y0, zc + ro - 0.2, x + 1.6 * s, y1, zc + ro + gr);
        }
        for (int e : {-1, 1})
          for (int i = 1; i < 6; ++i) {
            double a = -90 + 180.0 * i / 6;  // round each end
            gp_Trsf t = mv(e * xs, 0, zc) * rotY(e > 0 ? -a : 180 + a);
            g << xf(box(ro - 0.2, y0, -1.6 * s, ro + gr, y1, 1.6 * s), t);
          }
        return fuse(g);
      });
    }, gp_Vec(0, sd * 70 * s, 0), rotX(90), "TPU 95A พิมพ์นอน ยืดสวมเฟือง");
  }

  // ---- slew: lid with the ring the upper structure turns on; the slew servo hangs from it
  add(p, "lid", 0, "ฝาโครงล่าง + วงแหวนป้อมหมุน", "abs_yellow", true, [=] {
    Sh l = fuse({box(-82 * s, -33 * s, cbTop, 50 * s, 33 * s, lidTop),
                 cut(cylZ(xSl, 0, 34 * s, lidTop - 0.1, zDeck0 - 0.2), {cylZ(xSl, 0, 30 * s, lidTop - 1, zDeck0)})});
    QVector<Sh> h = {box(xSl - 17.2, -6.4, cbTop - 1, xSl + 6.2, 6.4, lidTop + 1), cylZ(xSl - 20 * s, 0, 5 * s, cbTop - 1, lidTop + 1)};
    h << cylZ(xSl - 19.4, 0, 0.9, lidTop - 4, lidTop + 1) << cylZ(xSl + 8.4, 0, 0.9, lidTop - 4, lidTop + 1);
    for (double x : {-78.0, 46.0})
      for (int sd : {1, -1}) h << cylZ(x * s, sd * 29 * s, 1.7, cbTop - 1, lidTop + 1);
    return cut(l, h);
  }, gp_Vec(0, 0, 40 * s));
  buy(p, "สกรู M3×10 (ฝาโครงล่าง)", 4);
  const gp_Trsf tSlew = mv(xSl, 0, lidTop + 6.8) * rotZ(180);

  // ---- upper deck with the boom foot (the boom servo sits inside it)
  // a servo inside a part at a joint: shaft across (+y), body along 'back' (a direction in XZ)
  auto servoAt = [=](const QPointF& j, const QPointF& back) {
    const QPointF u = unit(back);
    return frame(gp_Pnt(j.x(), Y1 - 2, j.y()), gp_Dir(u.x(), 0, u.y()), gp::DY());
  };
  auto pocket = [=](const QPointF& j, const QPointF& back) {
    const gp_Trsf t = servoAt(j, back);
    QVector<Sh> h;
    h << xf(box(-6.2, -6.4, -22.9, 17.2, 6.4, 2.2), t) << xf(box(-11, -6.4, -6.9, 22, 6.4, 2.2), t);
    h << xf(cylZ(-8.4, 0, 0.9, -12, -6.5), t) << xf(cylZ(19.4, 0, 0.9, -12, -6.5), t);
    h << cylY(j.x(), j.y(), 2.7 + tol / 2, Y0 - 1, Y0 + 2.5);  // the child's pin
    return h;
  };
  // the horn, turned to point along the child
  auto hornAt = [=](const QPointF& j, const QPointF& back, const QPointF& child) {
    // the servo frame is (x = back, y = +Y, z = x × y); turning about its z swings x toward the child
    const QPointF u = unit(back), w = unit(child);
    const double a = std::atan2(w.x() * u.y() - w.y() * u.x(), w.x() * u.x() + w.y() * u.y());
    return servoAt(j, back) * rotZ(a * 180 / M_PI);
  };
  // a child's fork round a joint: plates either side of the parent, a pin into it, holes for the horn
  auto fork = [=](const QPointF& j, const QPointF& dir, double hh) {
    const QPointF u = unit(dir), nn(-u.y(), u.x());
    const QPointF a = j + u * 16 * s, b = j + u * 26 * s;
    QVector<P2> plate = {{j.x() - nn.x() * 11, j.y() - nn.y() * 11, 0}, {b.x() - nn.x() * hh, b.y() - nn.y() * hh, 0},
                         {b.x() + nn.x() * hh, b.y() + nn.y() * hh, 0}, {j.x() + nn.x() * 11, j.y() + nn.y() * 11, 0}};
    QVector<P2> bridge = {{a.x() - nn.x() * hh, a.y() - nn.y() * hh, 0}, {b.x() - nn.x() * hh, b.y() - nn.y() * hh, 0},
                          {b.x() + nn.x() * hh, b.y() + nn.y() * hh, 0}, {a.x() + nn.x() * hh, a.y() + nn.y() * hh, 0}};
    QVector<Sh> v;
    v << prism(plate, 0, Y1 + 6.6, Y1 + 9.6) << cylY(j.x(), j.y(), 11, Y1 + 6.6, Y1 + 9.6);
    v << prism(plate, 0, Y0 - 3.6, Y0 - 0.6) << cylY(j.x(), j.y(), 11, Y0 - 3.6, Y0 - 0.6);
    v << prism(bridge, 0, Y1 + 0.2, Y1 + 9.6) << prism(bridge, 0, Y0 - 3.6, Y0 - 0.2);
    v << cylY(j.x(), j.y(), 2.5, Y0 - 0.7, Y0 + 2.2);
    return fuse(v);
  };
  auto forkHoles = [=](const QPointF& j, const QPointF& dir) {
    const QPointF w = unit(dir);
    return QVector<Sh>{cylY(j.x() + w.x() * 4, j.y() + w.y() * 4, 0.9, Y1 + 6, Y1 + 10), cylY(j.x() + w.x() * (hl - 1), j.y() + w.y() * (hl - 1), 0.9, Y1 + 6, Y1 + 10),
                       cylY(j.x(), j.y(), 2.2, Y1 + 6, Y1 + 10)};
  };
  const QPointF back1(-1, 0), back2 = knee - J2, back3 = J2 - J3;
  const QPointF dirBoom = knee - J1, dirArm = J3 - J2, dirBucket(-0.2, -1);

  const QVector<P2> deckPlan = {{-80 * s, -52 * s, 22}, {52 * s, -52 * s, 8}, {52 * s, 52 * s, 8}, {-80 * s, 52 * s, 22}};
  const QVector<QPointF> houseTabs = {{-74 * s, 40 * s}, {-74 * s, -40 * s}, {-12 * s, 40 * s}, {-12 * s, -40 * s}};
  const QVector<QPointF> cabTabs = {{0, 30 * s}, {34 * s, 42 * s}};
  const QVector<QPointF> boxTabs = {{0, -40 * s}, {34 * s, -40 * s}};
  add(p, "deck", 0, "แผ่นป้อม + ฐานบูม", "abs_yellow", true, [=] {
    QVector<Sh> v = {prism(deckPlan, 2, zDeck0, zDeck)};
    v << prism({{10 * s, zDeck - 0.1, 0}, {50 * s, zDeck - 0.1, 0}, {48 * s, J1.y() + 8, 12}, {J1.x(), J1.y() + 14, 14}, {10 * s, J1.y() + 8, 12}}, 0, Y0, Y1);
    v << cylY(J1.x(), J1.y(), 14, Y0, Y1);
    Sh d = fuse(v);
    QVector<Sh> h = pocket(J1, back1);
    h << box(xSl - 4.5, -4.5, zDeck0 - 1, xSl + hl + 3, 4.5, zDeck0 + 2.9);  // the slew servo's horn
    h << cylZ(xSl, 0, 1.2, zDeck0, zDeck + 1) << cylZ(xSl - 20 * s, 0, 5 * s, zDeck0 - 1, zDeck + 1);
    for (const QPointF& q : houseTabs + cabTabs + boxTabs) h << cylZ(q.x(), q.y(), 1.7, zDeck0 - 1, zDeck + 1);
    h << pegHoles({{-36 * s, -46 * s, 2}, {-10 * s, -46 * s, 2}, {-10 * s, 46 * s, 2}, {-36 * s, 46 * s, 2}}, zDeck0, zDeck, 3);
    return cut(d, h);
  }, gp_Vec(0, 0, 60 * s), gp_Trsf(), "พิมพ์ PLA ทึบ 40%");
  JointSpec& jsl = joint(p, "deck", 0, Joint::Revolute, gp_Pnt(xSl, 0, 0), gp::DZ());
  jsl.drive = true;
  jsl.speed = 5;
  jsl.lo = -45;
  jsl.hi = 45;
  buy(p, "สกรู M2×6 (ยึดแขนเซอร์โวหมุนป้อมกับแผ่นป้อม)", 2);

  // ---- house: engine hood + counterweight, tool box, cab
  Outline ho;
  ho.side = {{-80 * s, zDeck, 0}, {-6 * s, zDeck, 0}, {-6 * s, zDeck + 33 * s, 4}, {-60 * s, zDeck + 35 * s, 8}, {-80 * s, zDeck + 27 * s, 12}};
  ho.front = {{-52 * s, zDeck - 1, 0}, {52 * s, zDeck - 1, 0}, {52 * s, zDeck + 31 * s, 6}, {48 * s, zDeck + 36 * s, 6}, {-48 * s, zDeck + 36 * s, 6}, {-52 * s, zDeck + 31 * s, 6}};
  ho.plan = {{-80 * s, -52 * s, 40 * s}, {-6 * s, -52 * s, 4}, {-6 * s, 52 * s, 4}, {-80 * s, 52 * s, 40 * s}};  // round counterweight
  add(p, "house", 0, "ฝาเครื่อง + น้ำหนักถ่วง", "abs_yellow", true, [=] {
    QVector<Sh> v = {shellOf(ho, wall, zDeck)};
    for (const QPointF& q : houseTabs) v << box(q.x() - 4, q.y() - 4, zDeck, q.x() + 4, q.y() + 4, zDeck + 4);
    v << cylZ(-30 * s, -30 * s, 3 * s, zDeck + 30 * s, zDeck + 46 * s);  // exhaust stack
    v << cylZ(-30 * s, -30 * s, 3.6 * s, zDeck + 44 * s, zDeck + 46 * s);  // its rain cap ring
    for (int sd : {1, -1}) {  // handrails along the hood top
      const double y = sd * 44 * s, zr = zDeck + 41 * s;
      v << cylX(y, zr, 1.2 * s, -56 * s, -12 * s);
      for (double x : {-54.0, -33.0, -14.0}) v << cylZ(x * s, y, 1.2 * s, zDeck + 30 * s, zr);
    }
    Sh b = fuse(v);
    QVector<Sh> h;
    for (const QPointF& q : houseTabs) h << cylZ(q.x(), q.y(), 1.3, zDeck - 1, zDeck + 5);
    for (int k = 0; k < 6; ++k) h << box((-54 + 6 * k) * s, -30 * s, zDeck + 30 * s, (-51.5 + 6 * k) * s, -6 * s, zDeck + 40 * s);
    h << cylZ(-30 * s, -30 * s, 1.8 * s, zDeck + 20 * s, zDeck + 47 * s);
    for (int sd : {1, -1})  // side louvres over the engine
      for (int k = 0; k < 5; ++k) h << box((-44 + 5 * k) * s, sd * 49 * s, zDeck + 14 * s, (-42 + 5 * k) * s, sd * 60 * s, zDeck + 26 * s);
    const double g = 0.3 * s;  // seam of the counterweight
    h << cut(box(-90 * s, -60 * s, zDeck + 10 * s - g, -50 * s, 60 * s, zDeck + 10 * s + g), {outlineSolid(ho, 0.6 * s)});
    return cut(b, h);
  }, gp_Vec(-20 * s, 0, 70 * s), gp_Trsf(), "พิมพ์คว่ำปากลง");
  fixTo(p, "house", 0, "deck", 0);
  add(p, "toolbox", 0, "กล่องเครื่องมือ/ถังน้ำมัน (ขวาหน้า)", "abs_yellow", true, [=] {
    Outline o;
    o.side = {{-4 * s, zDeck, 0}, {44 * s, zDeck, 0}, {44 * s, zDeck + 20 * s, 4}, {-4 * s, zDeck + 22 * s, 4}};
    o.front = {{-52 * s, zDeck - 1, 0}, {-26 * s, zDeck - 1, 0}, {-26 * s, zDeck + 22 * s, 3}, {-52 * s, zDeck + 22 * s, 3}};
    o.plan = {{-4 * s, -52 * s, 4}, {44 * s, -52 * s, 6}, {44 * s, -26 * s, 3}, {-4 * s, -26 * s, 3}};
    QVector<Sh> v = {shellOf(o, wall, zDeck)};
    for (const QPointF& q : boxTabs) v << box(q.x() - 4, q.y() - 4, zDeck, q.x() + 4, q.y() + 4, zDeck + 4);
    Sh b = fuse(v);
    QVector<Sh> h;
    for (const QPointF& q : boxTabs) h << cylZ(q.x(), q.y(), 1.3, zDeck - 1, zDeck + 5);
    return cut(b, h);
  }, gp_Vec(0, -40 * s, 55 * s));
  fixTo(p, "toolbox", 0, "deck", 0);
  Outline co;
  co.side = {{-6 * s, zDeck, 0}, {38 * s, zDeck, 0}, {38 * s, zDeck + 18 * s, 2}, {42 * s, zDeck + 55 * s, 8}, {34 * s, zDeck + 63 * s, 8}, {-6 * s, zDeck + 63 * s, 6}};
  co.front = {{20 * s, zDeck - 1, 0}, {52 * s, zDeck - 1, 0}, {52 * s, zDeck + 57 * s, 8}, {47 * s, zDeck + 63 * s, 6}, {20 * s, zDeck + 63 * s, 6}};
  co.plan = {{-6 * s, 20 * s, 6}, {42 * s, 20 * s, 8}, {42 * s, 52 * s, 8}, {-6 * s, 52 * s, 6}};
  auto cabWindows = [=] {
    QVector<Sh> w;
    w << prism({{24 * s, zDeck + 21 * s, 2}, {48 * s, zDeck + 21 * s, 2}, {48 * s, zDeck + 56 * s, 4}, {24 * s, zDeck + 56 * s, 4}}, 1, 30 * s, 50 * s);
    w << prism({{-2 * s, zDeck + 20 * s, 2}, {16 * s, zDeck + 20 * s, 2}, {16 * s, zDeck + 58 * s, 3}, {-2 * s, zDeck + 58 * s, 2}}, 0, 10 * s, 60 * s);  // door
    w << prism({{20 * s, zDeck + 20 * s, 2}, {35 * s, zDeck + 20 * s, 2}, {37.5 * s, zDeck + 51 * s, 3}, {33 * s, zDeck + 58 * s, 3}, {20 * s, zDeck + 58 * s, 2}}, 0, 10 * s, 60 * s);
    return w;
  };
  add(p, "cab", 0, "ห้องคนขับ", "abs_yellow", true, [=] {
    QVector<Sh> v = {shellOf(co, wall, zDeck)};
    for (const QPointF& q : cabTabs) v << box(q.x() - 4, q.y() - 4, zDeck, q.x() + 4, q.y() + 4, zDeck + 4);
    v << prism({{30 * s, zDeck + 61 * s, 1}, {45 * s, zDeck + 61.5 * s, 1}, {45 * s, zDeck + 63 * s, 1}, {30 * s, zDeck + 63 * s, 1}}, 0, 22 * s, 50 * s);  // roof visor
    v << box(4 * s, 50 * s, zDeck + 33 * s, 10 * s, 53.5 * s, zDeck + 35 * s);  // door handle
    v << box(-6 * s, 49.5 * s, zDeck + 2 * s, 30 * s, 54 * s, zDeck + 4 * s);  // step
    Sh b = fuse(v);
    QVector<Sh> h = cabWindows();
    for (const QPointF& q : cabTabs) h << cylZ(q.x(), q.y(), 1.3, zDeck - 1, zDeck + 5);
    return cut(b, h);
  }, gp_Vec(0, 40 * s, 80 * s), gp_Trsf(), "พิมพ์คว่ำปากลง");
  fixTo(p, "cab", 0, "deck", 0);
  add(p, "glass", 0, "กระจกห้องคนขับ (แผ่นใสสีชาตัดตามแบบ)", "acrylic_tint", false, [=] { return glassOf(co, wall, cabWindows()); },
      gp_Vec(0, 40 * s, 80 * s));
  fixTo(p, "glass", 0, "cab", 0);
  buy(p, "สกรู M3×8 (ยึดฝาเครื่อง กล่อง ห้องคนขับ)", 8);

  // ---- boom, arm, bucket (each holds the next servo; forks round the joints)
  add(p, "boom", 0, "บูม", "abs_yellow", true, [=] {
    const QPointF a = J1 + unit(dirBoom) * 16 * s;
    Sh b = beam({a, knee, J2}, {11 * s, 13 * s, 11 * s}, Y0, Y1, 6 * s);
    b = fuse({b, cylY(J2.x(), J2.y(), 14, Y0, Y1), fork(J1, dirBoom, 11 * s), ram(knee, J2, 13 * s, 11 * s, 0.12, 0.72)});
    QVector<Sh> h = pocket(J2, back2) + forkHoles(J1, dirBoom);
    return cut(b, h);
  }, gp_Vec(20 * s, 0, 40 * s), gp_Trsf(), "พิมพ์ตะแคง ด้านข้างลง");
  JointSpec& j1 = joint(p, "boom", 0, Joint::Revolute, gp_Pnt(J1.x(), 0, J1.y()), gp::DY());
  j1.baseRole = "deck";
  j1.drive = true;
  j1.speed = 6;
  j1.lo = -12;
  j1.hi = 18;
  add(p, "arm", 0, "แขนขุด", "abs_yellow", true, [=] {
    const QPointF a = J2 + unit(dirArm) * 16 * s;
    Sh b = beam({a, J3}, {10 * s, 9 * s}, Y0, Y1, 4 * s);
    b = fuse({b, cylY(J3.x(), J3.y(), 14, Y0, Y1), fork(J2, dirArm, 10 * s), ram(J2, J3, 10 * s, 9 * s, 0.22, 0.78, -1)});
    QVector<Sh> h = pocket(J3, back3) + forkHoles(J2, dirArm);
    return cut(b, h);
  }, gp_Vec(45 * s, 0, 40 * s), gp_Trsf(), "พิมพ์ตะแคง ด้านข้างลง");
  JointSpec& j2 = joint(p, "arm", 0, Joint::Revolute, gp_Pnt(J2.x(), 0, J2.y()), gp::DY());
  j2.baseRole = "boom";
  j2.drive = true;
  j2.speed = 8;
  j2.lo = -25;
  j2.hi = 20;
  add(p, "bucket", 0, "บุ้งกี๋", "abs_grey", true, [=] {
    const double ya = Y0 - 3.6, yb = Y1 + 9.6;
    const double dx = J3.x() - 172 * s, dz = J3.y() - 42 * s;
    auto P = [&](double x, double z, double r) { return P2{x * s + dx, z * s + dz, r}; };
    Sh outer = prism({P(162, 52, 4), P(190, 52, 10), P(198, 26, 16), P(188, 6, 12), P(158, 3, 1)}, 0, ya, yb);
    Sh inner = prism({P(160, 47, 3), P(185, 46, 8), P(192, 26, 12), P(183, 10, 8), P(150, 8, 1), P(150, 47, 1)}, 0, ya + 2, yb - 2);
    QVector<Sh> v = {cut(outer, {inner, cylY(J3.x(), J3.y(), 15, Y0 - 0.5, Y1 + 6.5)})};
    v << fork(J3, dirBucket, 9 * s);
    for (int k = 0; k < 4; ++k) {
      const double y = ya + 4 + k * (yb - ya - 8) / 3;
      v << box(152 * s + dx, y - 2, 2 * s + dz, 162 * s + dx, y + 2, 5 * s + dz);
    }
    Sh b = fuse(v);
    return cut(b, forkHoles(J3, dirBucket));
  }, gp_Vec(70 * s, 0, 0), gp_Trsf(), "พิมพ์ด้านข้างลง");
  JointSpec& j3 = joint(p, "bucket", 0, Joint::Revolute, gp_Pnt(J3.x(), 0, J3.y()), gp::DY());
  j3.baseRole = "arm";
  j3.drive = true;
  j3.speed = 10;
  j3.lo = -30;
  j3.hi = 35;
  buy(p, "สกรู M2×6 (ยึดแขนเซอร์โวกับบูม แขนขุด บุ้งกี๋)", 6);

  // ---- servos and their horns
  if (c.ctl > 0) {
    struct Sv {
      QString what, base, child;
      gp_Trsf at, horn;
      gp_Pnt o;
      gp_Dir d;
      gp_Vec exp;
    };
    const QVector<Sv> svs = {
        {"หมุนป้อม", "", "deck", tSlew, tSlew, gp_Pnt(xSl, 0, 0), gp::DZ(), gp_Vec(0, 0, 25 * s)},
        {"บูม", "deck", "boom", servoAt(J1, back1), hornAt(J1, back1, dirBoom), gp_Pnt(J1.x(), 0, J1.y()), gp::DY(), gp_Vec(0, -30 * s, 60 * s)},
        {"แขนขุด", "boom", "arm", servoAt(J2, back2), hornAt(J2, back2, dirArm), gp_Pnt(J2.x(), 0, J2.y()), gp::DY(), gp_Vec(20 * s, -30 * s, 40 * s)},
        {"บุ้งกี๋", "arm", "bucket", servoAt(J3, back3), hornAt(J3, back3, dirBucket), gp_Pnt(J3.x(), 0, J3.y()), gp::DY(), gp_Vec(45 * s, -30 * s, 40 * s)}};
    for (int k = 0; k < svs.size(); ++k) {
      const Sv v = svs[k];
      add(p, "servo", k, "เซอร์โว MG90S (" + v.what + ")", "abs_black", false, [v] { return xf(servo(), v.at); }, v.exp);
      if (!v.base.isEmpty()) fixTo(p, "servo", k, v.base, 0);
      add(p, "horn", k, "แขนเซอร์โว (" + v.what + ")", "abs_white", false, [v] { return xf(servoHorn(10), v.horn); }, v.exp);
      fixTo(p, "horn", k, v.child, 0);
      p.servos << v.what;
    }
  }

  // ---- electronics in the house
  const double xbat = -57.5 * s;
  addPower(p, mv(xbat, 0, zDeck) * rotZ(90), gp_Vec(-20 * s, 0, 70 * s), false);
  for (const QString& r : {QString("batt"), QString("cells")}) {
    bool has = false;
    for (const Part& q : p.parts) has = has || q.it.role == r;
    if (has) fixTo(p, r, 0, "deck", 0);
  }
  addSwitch(p, -60 * s, 0, floorTop, s);
  p.motorCh = 2;
  p.motors = {"ตีนตะขาบซ้าย", "ตีนตะขาบขวา"};
  if (c.ctl > 0) {
    QVector<Slot> places = {{QRectF(QPointF(-35 * s, -48 * s), QPointF(-8 * s, 48 * s)), zDeck},
                           {QRectF(QPointF(xbat - 19, -37), QPointF(xbat + 19, 37)), zDeck + 21},
                           {QRectF(QPointF(-1 * s, -50 * s), QPointF(41 * s, -28 * s)), zDeck}};
    placeBoards(p, boardsFor(c, 2, 4), places, gp_Vec(-20 * s, 0, 75 * s), "deck", 0);
    p.tips << "เซอร์โว 4 ตัวกินไฟมาก: ถ้าสั่นหรือบอร์ดรีเซ็ต ใช้ UBEC 5V 3A แทน Mini360";
  }

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมด สายพานตีนตะขาบพิมพ์ TPU (ลองดึงให้ตึงพอดีก่อนพิมพ์ชิ้นจริง)";
  p.steps << (c.ctl > 0 ? "ยึดมอเตอร์ TT สองตัวในโครงล่างด้วยขายึด (M3×30) แกนโผล่ทางช่องข้าง" : "ยึดแกนล้อหลังในโครงล่างด้วยขายึด");
  p.steps << "กดเฟืองขับเข้าแกนมอเตอร์ ใส่ล้อนำด้วย M3×30 ระหว่างหูหน้า แล้วสวมสายพาน (ยืดข้ามเฟืองทีละข้าง)";
  if (c.ctl > 0) p.steps << "เซอร์โวหมุนป้อม: ตั้งกลางก่อน ห้อยลงในช่องฝาโครงล่าง ขันหู · ขันฝาลงโครงล่าง";
  p.steps << "วางแผ่นป้อมบนวงแหวน ขันแขนเซอร์โวเข้ากับร่องใต้แผ่นป้อมด้วย M2×6 จากด้านบน";
  if (c.ctl > 0)
    p.steps << "ใส่เซอร์โวบูมในช่องฐานบูม เซอร์โวแขนขุดในปลายบูม เซอร์โวบุ้งกี๋ในปลายแขนขุด (ตั้งกลางทุกตัวก่อน) ขันหูด้วยสกรูที่มากับเซอร์โว";
  p.steps << "ถ่างขาส้อมของบูมสวมฐานบูม ให้หมุดเข้ารู ขันแขนเซอร์โวกับแผ่นข้างด้วย M2×6 — ทำแบบเดียวกันกับแขนขุดและบุ้งกี๋";
  if (c.ctl > 0) p.steps << "วางรางถ่าน บอร์ด ต่อสาย (สายมอเตอร์ลอดรูกลางวงแหวน) ใส่สวิตช์ใต้โครงล่าง";
  p.steps << "ครอบฝาเครื่อง กล่องเครื่องมือ ห้องคนขับ (M3×8 จากใต้แผ่นป้อม) ติดแผ่นใสในหน้าต่าง";
}

}  // namespace Kit
