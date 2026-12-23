// ChangCAD - toy vehicle kits: the car-like platform (steering, TT drive, split chassis, deck) and the
// double-cab pickup on it: a smooth body made through cross-sections, a separate bed, wide wheel arches,
// grille, lamps, mirrors, door handles and panel gaps. Generic design: no maker's badge or model copied.
#include "ToyKitIn.h"

#include <gp_Ax2.hxx>

#include <algorithm>
#include <cmath>

namespace Kit {

static Sh mirY(const Sh& s) {
  gp_Trsf t;
  t.SetMirror(gp_Ax2(gp::Origin(), gp::DY()));
  return xf(s, t);
}

// ================================================================== road platform
void roadPlatform(Plan& p, Road& r) {
  const Cfg c = p.c;
  const double s = r.s, tol = r.tol;
  r.zc = r.D / 2;
  r.yin = r.yw - r.tw / 2;
  r.pt = r.zc - 11.5;
  r.pb = r.pt - 3;
  r.dz = r.zc + 11.25 + 2;  // deck underside, above the motors
  Steer& st = r.st;
  st.xf = r.xa;
  st.ky = r.yin - 6;
  st.zc = r.zc;
  st.pt = r.pt;
  st.pb = r.pb;
  st.yin = r.yin;
  st.tol = tol;
  st.s = s;
  Drive& dr = r.dr;
  dr.x = r.xr;
  dr.yin = r.yin;
  dr.zc = r.zc;
  dr.pt = r.pt;
  dr.pb = r.pb;
  dr.tol = tol;
  const Road R = r;

  // the outline: narrow where the tyres reach at the plate's height, wide elsewhere; the front wheels steer
  const double reach = std::sqrt(std::max(0.0, std::pow(r.D / 2 + 1, 2) - std::pow(r.zc - r.pt, 2)));
  const double wn = r.yin - 3, wf = std::max(12.0, st.ky - 7);
  const double xr0 = r.xr - reach - 2, xr1 = r.xr + reach + 2;
  const double xa0 = r.xa - r.D / 2 - 12 * s;
  QVector<P2> half;
  if (xr0 - r.xb > 10) half << P2{r.xb, -r.wW, 4} << P2{xr0, -r.wW, 2} << P2{xr0 + 3, -wn, 2};
  else half << P2{r.xb, -wn, 4};
  half << P2{xr1 - 3, -wn, 2} << P2{xr1, -r.wW, 3} << P2{xa0, -r.wW, 3} << P2{xa0 + 4, -wf, 2} << P2{r.xe, -wf, 4};
  QVector<P2> plan = half;
  for (int k = half.size() - 1; k >= 0; --k) plan << P2{half[k].x, -half[k].y, half[k].r};
  QVector<QPointF> splice;
  if (r.split)
    for (int a : {1, -1})
      for (int b : {1, -1}) splice << QPointF(r.xSplit + a * 12 * s, b * 10 * s);
  const bool servoPosts = c.ctl > 0;
  auto plate = [R, plan, splice, servoPosts] {
    QVector<Sh> v = {prism(plan, 2, R.pb, R.pt), R.st.chassisAdd(servoPosts)};
    for (const QPointF& q : R.posts) v << cylZ(q.x(), q.y(), 4, R.pt - 0.1, R.dz);
    Sh ch = fuse(v);
    QVector<Sh> h = R.st.chassisHoles();
    h << R.dr.chassisHoles(1) << R.dr.chassisHoles(-1);
    for (const QPointF& q : R.posts) h << cylZ(q.x(), q.y(), 1.3, R.dz - 8, R.dz + 1);
    for (const QPointF& q : R.bodyScrews) h << cylZ(q.x(), q.y(), 1.7, R.pb - 1, R.pt + 1);
    for (const QPointF& q : splice) h << cylZ(q.x(), q.y(), 1.3, R.pb - 1, R.pt + 1);
    h << box(R.xsw - 3, -1.5, R.pb - 1, R.xsw + 3, 1.5, R.pt + 1);  // the switch's lever
    return cut(ch, h);
  };
  const QString pk = c.key + "|roadplate";
  if (!r.split) {
    add(p, "chassis", 0, "แชสซี", "abs_black", true, [pk, plate] { return memo(pk, plate); }, gp_Vec(), gp_Trsf(), "พิมพ์ PLA 3 ผนัง");
  } else {
    const double xs = r.xSplit;
    add(p, "chassis", 0, "แชสซีหน้า", "abs_black", true,
        [pk, plate, xs] { return common(memo(pk, plate), box(xs, -500, -50, 2000, 500, 500)); }, gp_Vec(14 * s, 0, 0), gp_Trsf(),
        "พิมพ์ PLA 3 ผนัง");
    add(p, "chassis", 1, "แชสซีหลัง", "abs_black", true,
        [pk, plate, xs] { return common(memo(pk, plate), box(-2000, -500, -50, xs, 500, 500)); }, gp_Vec(-14 * s, 0, 0), gp_Trsf(),
        "พิมพ์ PLA 3 ผนัง");
    add(p, "splice", 0, "แผ่นต่อแชสซี", "abs_black", true, [R, xs, splice, s] {
      Sh pl = box(xs - 20 * s, -16 * s, R.pb - 3, xs + 20 * s, 16 * s, R.pb);
      QVector<Sh> h;
      for (const QPointF& q : splice) h << cylZ(q.x(), q.y(), 1.7, R.pb - 4, R.pb + 1);
      return cut(pl, h);
    }, gp_Vec(0, 0, -25 * s));
    buy(p, "สกรู M3×8 (แผ่นต่อแชสซี)", 4);
  }

  // ---- deck for the battery and the boards
  const QVector<P2> dplan = {{r.xd0, -r.wd, 4}, {r.xd1, -r.wd, 4}, {r.xd1, r.wd, 4}, {r.xd0, r.wd, 4}};
  add(p, "deck", 0, "แผ่นวางวงจร", "abs_white", true, [R, dplan] {
    Sh d = prism(dplan, 2, R.dz, R.dz + 2.5);
    QVector<Sh> h = {pegHoles(dplan, R.dz, R.dz + 2.5, 5)};
    for (const QPointF& q : R.posts) h << cylZ(q.x(), q.y(), 1.7, R.dz - 1, R.dz + 4);
    return cut(d, h);
  }, gp_Vec(0, 0, 55 * s), gp_Trsf(), "รูตาราง 10 มม. ไว้รัดเคเบิลไทร์");
  buy(p, "สกรู M3×8 (แผ่นวงจร)", r.posts.size());

  // ---- drive and steering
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
    w.c = gp_Pnt(r.xr, sd * r.yw, r.zc);
    w.dRim = r.dRim;
    w.d = r.D;
    w.w = r.tw;
    w.hub = c.ctl > 0 ? HubTT : HubM3;
    w.tol = tol;
    w.drive = true;
    w.s = s;
    w.design = r.design;
    w.style = r.tireStyle;
    w.rimMat = r.rimMat;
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
    w.c = gp_Pnt(r.xa, sd * r.yw, r.zc);
    w.dRim = r.dRim;
    w.d = r.D;
    w.w = r.tw;
    w.hub = HubM3;
    w.hubIn = 1;
    w.tol = tol;
    w.baseRole = "knuckle";
    w.baseI = k;
    w.followRole = "rimR";
    w.s = s;
    w.design = r.design;
    w.style = r.tireStyle;
    w.rimMat = r.rimMat;
    addWheel(p, w, ft);
  }
  buy(p, "สกรู M3×35 (แกนล้อหน้า)", 2);
  if (c.ctl > 0) buy(p, "สกรู M2×8 (ล็อกล้อกับแกนมอเตอร์)", 2);

  // ---- electronics on the deck
  const double xbat = r.xd0 + 2 + 38.5;
  addPower(p, mv(xbat, 0, r.dz + 2.5), gp_Vec(0, 0, 75 * s), false);
  addSwitch(p, r.xsw, 0, r.pt, s);
  p.motorCh = 1;
  p.motors = {"มอเตอร์หลังซ้าย+ขวา ต่อขนาน (สลับขั้วตัวขวา)"};
  if (c.ctl > 0) {
    const double sx0 = xbat + 38.5 + 2, sx1 = r.xd1 - 1, ys = r.wd - 8.5;
    QVector<Slot> places = {{QRectF(QPointF(sx0, 1), QPointF(sx1, r.wd - 1)), r.dz + 2.5},
                            {QRectF(QPointF(sx0, -(r.wd - 1)), QPointF(sx1, -1)), r.dz + 2.5},
                            {QRectF(QPointF(r.xd0 + 1, 21.5), QPointF(xbat + 38.5, ys)), r.dz + 2.5},
                            {QRectF(QPointF(r.xd0 + 1, -ys), QPointF(xbat + 38.5, -21.5)), r.dz + 2.5},
                            {QRectF(QPointF(xbat - 36, -19), QPointF(xbat + 36, 19)), r.dz + 2.5 + 21}};
    for (const QRectF& q : r.lowSlots) places << Slot{q, r.pt};
    placeBoards(p, boardsFor(c, 1, 1), places, gp_Vec(0, 0, 80 * s));
  }
}

// ================================================================== double-cab pickup
void pickup(Plan& p) {
  const Cfg c = p.c;
  const double s = c.s, tol = c.tol, wall = 2;
  const int style = c.style;                 // 0 lowered sport, 1 stock, 2 lifted off-road
  const bool flares = style != 1;
  const double fo = (style == 2 ? 6 : 5) * s;  // how far the arches stand out of the body side
  const double hm = 52 * s;                  // body half width

  Road r;
  r.s = s;
  r.tol = tol;
  r.D = (style == 2 ? 58 : 50) * s;
  r.tw = (style == 2 ? 26 : style == 1 ? 21 : 24) * s;
  r.dRim = r.D - (style == 0 ? 13 : style == 1 ? 16 : 22) * s;  // low-profile tyres on the sport one
  r.xa = 87 * s;
  r.xr = -87 * s;
  r.yw = flares ? hm + fo - r.tw / 2 - 0.5 * s : hm - 1.5 * s - r.tw / 2;
  r.xb = -150 * s;
  r.xe = r.xa + 24 * s;
  r.wW = hm - 3.5 * s;
  r.split = true;
  r.xSplit = -15 * s;
  r.xd0 = -50.5 * s;
  r.xd1 = std::min(r.xa - r.D / 2 - 16 * s, r.xa - 28 - 12.5);
  r.wd = r.wW - 3 * s;
  for (int sd : {1, -1}) r.posts << QPointF(r.xd0 + 4 * s, sd * (r.wd - 4)) << QPointF(r.xd1 - 4 * s, sd * (r.wd - 4));
  const double yTab = hm - 8 * s;
  const QVector<double> cabTabs = {30 * s, -42 * s}, bedTabs = {-58 * s, -140 * s};
  for (double x : cabTabs + bedTabs)
    for (int sd : {1, -1}) r.bodyScrews << QPointF(x, sd * yTab);
  r.xsw = r.xb + 9 * s;
  // under the bed floor, behind the rear wheels (the motors run forward from the axle)
  // (the switch hangs under the plate; the body's screw tabs stand at |y| > hm - 13)
  const double xl0 = r.xb + 5 * s, xl1 = r.xr - r.D / 2 - 3 * s, yl = hm - 14 * s;
  r.lowSlots << QRectF(QPointF(xl0, 2), QPointF(xl1, yl)) << QRectF(QPointF(xl0, -yl), QPointF(xl1, -2));
  r.design = style == 0 ? 1 : style == 1 ? 4 : 2;
  r.tireStyle = style == 2 ? 1 : 0;
  r.rimMat = style == 0 ? "pla_gunmetal" : style == 1 ? "pla_silver" : "pla_matte_black";
  roadPlatform(p, r);

  // ---- body geometry (drawn for the lowered one at 100 %, then scaled and raised)
  const double zOpen = r.pt + 1;
  const double lift = (style == 1 ? 4 : style == 2 ? 10 : 0) * s;
  const double zO = zOpen - 14.5 * s + lift;
  const double zCut = std::max(zOpen, 10 * s + zO + 3 * s);  // the body's open bottom edge
  auto X = [s](double v) { return v * s; };
  auto Z = [s, zO](double v) { return v * s + zO; };
  auto xz = [s, zO](QVector<P2> v) {
    for (P2& q : v) {
      q.x *= s;
      q.y = q.y * s + zO;
      q.r *= s;
    }
    return v;
  };
  auto yz = [s, zO](QVector<P2> v) {
    for (P2& q : v) {
      q.x *= s;
      q.y = q.y * s + zO;
      q.r *= s;
    }
    return v;
  };
  const QVector<Sec> lower = scaledSecs({sec(139, 40, 45, 42, 16, 40, 56, 4, 6),     sec(136, 46, 50.5, 47.5, 12, 42, 58.5, 4, 6),
                                         sec(128, 48, 52, 49.5, 10, 44, 60, 4, 6),     sec(95, 48.5, 52, 50, 10, 46, 61.5, 4, 6),
                                         sec(60, 48.5, 52, 50, 10, 47, 62.5, 4, 6),    sec(0, 48.5, 52, 50, 10, 48, 63, 4, 6),
                                         sec(-60, 48.5, 52, 50, 10, 48.5, 63.5, 4, 5), sec(-145, 48.5, 52, 50, 10, 48.5, 63.5, 4, 5),
                                         sec(-151, 47, 51, 49, 11, 48, 63.2, 4, 5),    sec(-154, 45, 49, 47, 13, 47, 62.5, 4, 5)},
                                        s, zO);
  const QVector<Sec> cabin = scaledSecs({sec(61, 47.5, 47.5, 45.5, 56, 58, 61.8, 1, 2), sec(52, 49, 49, 44, 57, 59.5, 72.5, 1, 4),
                                         sec(42, 49, 49, 42.5, 57, 59.5, 82, 1, 5),     sec(33, 49, 49, 41.5, 57, 59.5, 89.5, 1, 6),
                                         sec(26, 49, 49, 41, 57, 59.5, 92.5, 1, 7),     sec(12, 49, 49, 41, 57, 59.5, 94, 1, 7),
                                         sec(-30, 49, 49, 41, 57, 59.5, 94, 1, 7),      sec(-46, 49, 49, 41, 57, 59.5, 93.2, 1, 7),
                                         sec(-52, 49, 49, 41.5, 57, 59.5, 92.5, 1, 6.5)},
                                        s, zO);
  const QString gk = QString("pk|%1|%2|%3").arg(s, 0, 'f', 4).arg(style).arg(tol, 0, 'f', 3);
  auto outer = [gk, lower, cabin] { return memo(gk + "|outer", [&] { return fuse({loftOf(lower, 0), loftOf(cabin, 0)}); }); };
  auto inner = [gk, lower, cabin, wall] {
    return memo(gk + "|inner", [&] { return fuse({loftOf(lower, wall), loftOf(cabin, wall)}); });
  };
  // the body's parts depend on size, style and fit only: changing the boards does not build them again
  auto G = [gk](const QString& part, std::function<Sh()> f) { return [gk, part, f] { return memo(gk + "|" + part, f); }; };
  const double xCab = X(-53.5);  // the cab and the bed part here
  const double Ra = r.D / 2 + (style == 2 ? 2.5 : style == 1 ? 3.5 : 3) * s;
  const double zc = r.zc;

  // windows: side windows through both sides, the windscreen and the cab's back window
  auto windows = [=] {
    QVector<Sh> w;
    w << prism(xz({{52.5, 64, 1}, {32, 84.5, 2}, {29, 86.5, 2}, {3, 86.5, 2}, {3, 64, 1}}), 0, -X(200), X(200));
    w << prism(xz({{-1, 64, 1}, {-1, 86.5, 2}, {-36, 86.5, 2}, {-40, 82, 2}, {-40, 64, 1}}), 0, -X(200), X(200));
    w << prism(yz({{-43, 64.5, 1}, {43, 64.5, 1}, {37, 86, 3}, {-37, 86, 3}}), 1, X(35.5), X(58));
    w << prism(yz({{-30, 70, 2}, {30, 70, 2}, {30, 86, 3}, {-30, 86, 3}}), 1, X(-57), X(-48));
    return w;
  };
  // lamps (drawn for the +y side; the other side is the mirror image)
  auto headHole = [=](double g) {
    QVector<P2> pl = {{146, 26 + g, 0}, {146, 49 - g, 0}, {128, 53 - g, 1}, {124 + g, 53 - g, 1}, {124 + g, 47.5, 1}, {133, 39, 2}, {139, 26 + g, 0}};
    for (P2& q : pl) {
      q.x *= s;
      q.y *= s;
      q.r *= s;
    }
    return prism(pl, 2, Z(47) + g, Z(57.5) - g);
  };
  auto tailHole = [=](double g) { return box(X(-158), X(38) + g, Z(40) + g, X(-147), X(56), Z(61) - g); };
  auto fogHole = [=](double g) { return cylX(X(38), Z(25), X(3.6) - g, X(128), X(146)); };
  auto grilleHole = [=](double g) {
    return prism(yz({{-31 + g, 31 + g, 2}, {31 - g, 31 + g, 2}, {33 - g, 41, 3}, {26 - g, 47, 2}, {26 - g, 53 - g, 2}, {-26 + g, 53 - g, 2},
                     {-26 + g, 47, 2}, {-33 + g, 41, 3}}),
                 1, X(128), X(146));
  };
  auto intakeHole = [=](double g) { return prism(yz({{-27 + g, 19 + g, 1}, {27 - g, 19 + g, 1}, {29 - g, 26 - g, 2}, {-29 + g, 26 - g, 2}}), 1, X(128), X(146)); };
  auto mirrorPeg = [=](double g) { return cylY(X(56), Z(65.8), X(1.4) + g, X(43), X(48.8)); };
  auto arches = [=](double x) {
    QVector<Sh> v;
    for (int sd : {1, -1}) v << cylY(x, zc, Ra, sd * (r.yin + 0.5 * s), sd * (hm + fo + X(10)));
    return v;
  };
  auto flareRing = [=](double x, int sd) {
    const double y0 = hm - X(6), y1 = hm + fo;
    QVector<P2> prof = {{Ra - X(0.6), y0, 0}, {Ra - X(0.6), y1, X(0.8)}, {Ra + X(3), y1, X(2)}, {Ra + X(7.5), hm - X(1), X(2)}, {Ra + X(7.5), y0, 0}};
    Sh ring = xf(revolveY(prof), mv(x, 0, zc));
    if (sd < 0) ring = mirY(ring);
    return common(ring, box(x - 200, -500, zCut, x + 200, 500, 500));
  };
  // panel gaps on the lower body: doors, bonnet, tailgate
  auto gapSlabs = [=] {
    QVector<Sh> v;
    const double g = 0.3 * s;
    for (int sd : {1, -1}) {
      const double ya = sd * (hm - X(10)), yb = sd * X(70);
      for (double x : {57.0, 1.0, -40.5}) v << box(X(x) - g, ya, Z(17.5), X(x) + g, yb, Z(61));
      v << box(X(-40.5), ya, Z(19) - g, X(57), yb, Z(19) + g);                       // door bottoms
      v << box(X(60), sd * X(43.7), Z(50), X(134), sd * X(44.3), Z(70));              // bonnet sides
      v << box(X(-160), sd * (hm - X(7.3)), Z(30), X(-150), sd * (hm - X(6.7)), Z(64.5));  // tailgate sides
    }
    v << box(X(59.7), -X(44), Z(55), X(60.3), X(44), Z(70)) << box(X(133.7), -X(44), Z(50), X(134.3), X(44), Z(70));
    v << box(X(-160), -(hm - X(7)), Z(30) - g, X(-150), hm - X(7), Z(30) + g);
    return v;
  };
  auto gaps = [=] {
    return memo(gk + "|gaps", [&] { return grooves(loftOf(lower, 0.6 * s), gapSlabs()); });
  };
  auto tabsAt = [=](const QVector<double>& xs) {
    QVector<Sh> v;
    for (double x : xs)
      for (int sd : {1, -1}) v << box(x - X(4), sd * (hm - X(13)), r.pt, x + X(4), sd * (hm - X(4.5)), zCut + X(4));
    return fuse(v);  // reaches into the wall at the bottom edge (a post below a lifted body)
  };
  auto tabHoles = [=](const QVector<double>& xs) {
    QVector<Sh> v;
    for (double x : xs)
      for (int sd : {1, -1}) v << cylZ(x, sd * yTab, 1.3, r.pt - 1, zCut + X(5));
    return v;
  };

  // ---- cab
  add(p, "shell", 0, "ตัวรถ (หัวเก๋ง 4 ประตู)", mainMat("pickup"), true, G("shell", [=] {
    Sh cab = cut(common(outer(), box(xCab, -500, zCut, 500, 500, 500)), {inner()});
    QVector<Sh> add_ = {cab, common(loftOf(lower, wall / 2), box(xCab, -500, std::max(r.dz + 3, Z(40)), xCab + 2, 500, 500))};
    if (flares) add_ << flareRing(r.xa, 1) << flareRing(r.xa, -1);
    for (int sd : {1, -1})
      for (double x : {5.0, -35.0}) add_ << box(X(x), sd * X(49.5), Z(55.5), X(x + 6), sd * X(52.3), Z(57.3));  // door handles
    add_ << tabsAt(cabTabs);
    Sh b = fuse(add_);
    QVector<Sh> h = windows();
    h << arches(r.xa);
    for (const Sh& t : {headHole(0), fogHole(0), mirrorPeg(tol / 2)}) h << t << mirY(t);
    h << grilleHole(0) << intakeHole(0) << tabHoles(cabTabs) << gaps();
    return cut(b, h);
  }), gp_Vec(0, 0, 100 * s), gp_Trsf(), "พิมพ์ตั้งตามรูป (ขอบล่างลงฐาน) เปิดซัพพอร์ตใต้ซุ้มล้อและขอบหน้าต่าง");

  // ---- bed
  add(p, "bed", 0, "กระบะท้าย", mainMat("pickup"), true, G("bed", [=] {
    const double xf0 = X(-151.5), xf1 = xCab - X(2), fl = Z(44);
    Sh bed = common(loftOf(lower, 0), box(-2000, -500, zCut, xCab, 500, 500));
    Sh cavity = fuse({common(loftOf(lower, wall), box(xf0, -500, fl + X(2), xf1, 500, 500)),
                      box(xf0, -X(47.5), Z(55), xf1, X(47.5), 500)});
    Sh below = common(loftOf(lower, wall), box(-2000, -500, -50, xCab + 5, 500, fl));
    bed = cut(bed, {cavity, below});
    QVector<Sh> add_ = {bed};
    for (int sd : {1, -1}) {
      // wheel tubs inside the bed
      add_ << common(cylY(r.xr, zc, Ra + 2 * s, sd * (r.yin - 1.5 * s), sd * (hm + 1)), box(-2000, -500, fl, 2000, 500, 500));
      if (flares) add_ << common(flareRing(r.xr, sd), box(-2000, -500, -50, xCab - 0.3, 500, 500));
      for (double y : {10.0, 24.0}) add_ << box(xf0, sd * X(y - 1), fl + X(2) - 0.1, xf1, sd * X(y + 1), fl + X(3));  // floor ribs
    }
    add_ << tabsAt(bedTabs);
    Sh b = fuse(add_);
    QVector<Sh> h = arches(r.xr);
    h << tailHole(0) << mirY(tailHole(0)) << tabHoles(bedTabs) << gaps();
    h << box(X(-156), -X(7), Z(55), X(-152.6), X(7), Z(58.5));  // tailgate handle recess
    return cut(b, h);
  }), gp_Vec(-25 * s, 0, 90 * s), gp_Trsf(), "พิมพ์ตั้งตามรูป เปิดซัพพอร์ตใต้ซุ้มล้อ");
  buy(p, "สกรู M3×8 (ยึดตัวรถและกระบะจากใต้แชสซี)", (cabTabs.size() + bedTabs.size()) * 2);

  // ---- glass, lamps, grille, mirrors
  add(p, "glass", 0, "กระจก (แผ่นใสสีชาตัดตามแบบ)", "acrylic_tint", false, G("glass", [=] {
    Sh skin = cut(inner(), {fuse({loftOf(lower, wall + 1), loftOf(cabin, wall + 1)})});
    return common(skin, fuse(windows()));
  }), gp_Vec(0, 0, 100 * s));
  fixTo(p, "glass", 0, "shell", 0);
  for (int k = 0; k < 2; ++k) {
    const int sd = k == 0 ? 1 : -1;
    auto side = [sd](const Sh& sh) { return sd > 0 ? sh : mirY(sh); };
    add(p, "lampF", k, QString("ไฟหน้า ") + sideName(sd), "lamp_clear", true, G(QString("lampF%1").arg(k), [=] {
      Sh l = common(lampOf(outer(), headHole(tol / 2), cylX(X(41), Z(52), 2.6, X(124), X(137))), box(X(130), -500, -50, 500, 500, 500));
      return side(l);
    }), gp_Vec(25 * s, 0, 100 * s), gp_Trsf(), "PETG ใส ใส่ LED 5 มม. ด้านหลังได้");
    fixTo(p, "lampF", k, "shell", 0);
    add(p, "lampFog", k, QString("ไฟตัดหมอก ") + sideName(sd), "lamp_clear", true, G(QString("fog%1").arg(k), [=] {
      return side(common(common(outer(), fogHole(tol / 2)), box(X(133), -500, -50, 500, 500, 500)));
    }), gp_Vec(25 * s, 0, 80 * s));
    fixTo(p, "lampFog", k, "shell", 0);
    add(p, "lampR", k, QString("ไฟท้าย ") + sideName(sd), "lamp_red", true, G(QString("lampR%1").arg(k), [=] {
      // only the wall's thickness, so the lamp does not fill the bed's corner
      Sh l = cut(common(lampOf(loftOf(lower, 0), tailHole(tol / 2), cylX(X(47), Z(51), 2.6, X(-151), X(-146))),
                        box(-500, -500, -50, X(-147.5), 500, 500)),
                 {loftOf(lower, wall)});
      return side(l);
    }), gp_Vec(-25 * s, 0, 90 * s), gp_Trsf(), "PETG ใสแดง");
    fixTo(p, "lampR", k, "bed", 0);
    Part& mp = add(p, "mirror", k, QString("กระจกมองข้าง ") + sideName(sd), "pla_matte_black", true, G(QString("mirror%1").arg(k), [=] {
      // a slim housing on a short arm, rounded at the back like a real one
      Sh housing = common(prism({{X(53.5), X(53), X(1)}, {X(59), X(52.5), X(2)}, {X(59), X(62), X(2.5)}, {X(53.5), X(62), X(1.2)}}, 2, Z(65.5), Z(73)),
                          prism(xz({{53.5, 65.5, 1.2}, {59, 65.5, 2.5}, {59, 73, 2.5}, {53.5, 73, 1.2}}), 0, X(50), X(64)));
      Sh arm = box(X(54.5), X(48.6), Z(64.8), X(57), X(53.5), Z(66.8));
      Sh m = fuse({housing, arm, mirrorPeg(0)});
      m = cut(m, {box(X(52.5), X(54), Z(66.3), X(54.3), X(61.2), Z(72.2))});  // the glass sits in this recess
      return side(m);
    }), gp_Vec(0, sd * 30 * s, 100 * s), gp_Trsf(), "เสียบหมุดเข้ารูข้างประตู ทากาว");
    mp.it.slot = "trim";
    fixTo(p, "mirror", k, "shell", 0);
  }
  Part& gr = add(p, "grille", 0, "กระจังหน้า", "pla_matte_black", true, G("grille", [=] {
    Sh g = common(common(outer(), grilleHole(tol / 2)), box(X(130), -500, -50, 500, 500, 500));
    Sh lip = common(box(X(134.5), -X(25), Z(29), X(136.8) - tol, X(25), Z(54)), loftOf(lower, wall + tol));
    g = fuse({g, lip});
    QVector<Sh> vents;
    for (int k = 0; k < 5; ++k) vents << box(X(135.5), -X(28), Z(33 + 4 * k), X(150), X(28), Z(35 + 4 * k));
    vents << box(X(135.5), -X(22), Z(48.5), X(150), X(22), Z(51.5));
    return cut(g, vents);
  }), gp_Vec(30 * s, 0, 60 * s), gp_Trsf(), "ดันเข้าจากด้านในตัวรถ ขอบหลังกันหลุด");
  gr.it.slot = "trim";
  fixTo(p, "grille", 0, "shell", 0);
  Part& ip = add(p, "grille", 1, "ช่องลมกันชนล่าง", "pla_matte_black", true, G("intake", [=] {
    Sh g = common(common(outer(), intakeHole(tol / 2)), box(X(131), -500, -50, 500, 500, 500));
    QVector<Sh> vents;
    for (int k = 0; k < 2; ++k) vents << box(X(136), -X(25), Z(20.5 + 2.6 * k), X(150), X(25), Z(21.9 + 2.6 * k));
    return cut(g, vents);
  }), gp_Vec(30 * s, 0, 40 * s));
  ip.it.slot = "trim";
  fixTo(p, "grille", 1, "shell", 0);
  if (c.ctl > 0) buy(p, "LED 5 มม. ขาว 4 ดวง แดง 2 ดวง + ตัวต้านทาน 330Ω (ถ้าต้องการไฟ)", 1);
  buy(p, "กาวร้อน หรือ กาว E6000 (ติดไฟ กระจัง กระจกมองข้าง)", 1);

  // ---- steps
  p.steps << "พิมพ์ชิ้นทั้งหมดตามตาราง (ยางพิมพ์ TPU ไฟหน้า-ไฟท้ายพิมพ์ PETG ใส) แล้วแต่งรูด้วยดอกสว่าน 3 มม.";
  p.steps << "ต่อแชสซีหน้า-หลังด้วยแผ่นต่อใต้ท้อง สกรู M3×8 สี่ตัว";
  if (c.ctl > 0)
    p.steps << "ยึดมอเตอร์ TT เข้ากับขายึดด้วยสกรู M3×30 สองตัว แล้วขันขายึดลงแชสซีหลัง (M3×8) ให้แกนมอเตอร์ชี้ออกข้างรถ";
  else
    p.steps << "ยึดแกนล้อหลังเข้ากับขายึด แล้วขันขายึดลงแชสซีหลัง";
  p.steps << "วางดุมเลี้ยวบนหูแชสซี ใส่ฝาแกนเลี้ยว สอดสกรู M3×25 เป็นแกน ขันน็อตล็อกพอให้ดุมหมุนคล่อง แล้วต่อคันส่งเลี้ยว (M3×12)";
  if (c.ctl > 0)
    p.steps << "เปิดวงจรให้เซอร์โวไปที่กลาง (90°) ก่อน สวมแขนเซอร์โวชี้ไปหน้ารถ ขันเซอร์โวห้อยหัวลงกับเสา สอดหมุด M2 ลงร่องคันส่ง";
  p.steps << "สวมยางเข้ากับล้อ (ดึงขอบยางข้ามบ่าล้อทีละข้าง)";
  p.steps << (c.ctl > 0 ? "กดล้อหลังเข้าแกนมอเตอร์ ขัน M2 ล็อก · ล้อหน้าใช้สกรู M3×35 ขันเข้าดุมเลี้ยว ไม่ต้องแน่นให้ล้อหมุนฟรี"
                        : "ล้อทั้งสี่ใช้สกรู M3×35 เป็นแกน ไม่ต้องขันแน่นให้ล้อหมุนฟรี");
  if (c.ctl > 0) {
    p.steps << "ขันแผ่นวางวงจรบนเสา 4 ต้น วางรางถ่านและบอร์ดตามแบบ รัดด้วยเคเบิลไทร์ผ่านรูตาราง";
    p.steps << "ใส่สวิตช์ในช่องใต้แชสซีท้ายรถ แล้วต่อสายตามหัวข้อ \"ต่อสายไฟ\" · ทดลองวิ่งก่อนใส่ตัวรถ";
  }
  p.steps << "ติดแผ่นใสสีชาด้านในหน้าต่าง ดันไฟหน้า ไฟตัดหมอก กระจังหน้า ช่องลมล่าง เข้าจากด้านใน (ทากาวบางๆ) เสียบกระจกมองข้าง";
  p.steps << "ครอบตัวรถ ขันสกรู M3×8 สี่ตัวจากใต้แชสซี · ใส่ไฟท้ายเข้ากระบะ แล้ววางกระบะ ขัน M3×8 สี่ตัว";
  if (style == 0) p.tips << "ทรงซิ่ง: ยางโปรไฟล์บาง ล้อลึก ซุ้มล้อโป่ง · ถ้าล้อหน้าเลี้ยวแล้วเบียดซุ้ม ให้ลดมุมเลี้ยวในโค้ด หรือขยับแขนเซอร์โว";
}

}  // namespace Kit
