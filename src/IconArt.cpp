// ChangCAD - full colour tool icons drawn as small isometric scenes (shaded faces, outlines, accents).
// Every icon is an SVG 24 x 24; the scene uses model units 0..10 seen from the usual isometric corner.
#include "IconArt.h"

#include <QColor>
#include <QHash>
#include <QPointF>
#include <QRectF>
#include <QVector>
#include <algorithm>
#include <cmath>
#include <functional>

namespace {

QString hex(QColor c) { return c.name(QColor::HexRgb); }

// brightness: < 1 darker, > 1 toward white
QColor shade(QColor c, double b) {
  auto f = [b](int v) {
    double r = b <= 1 ? v * b : v + (255 - v) * std::min(1.0, (b - 1) * 2.2);
    return std::clamp(int(std::lround(r)), 0, 255);
  };
  return QColor(f(c.red()), f(c.green()), f(c.blue()), c.alpha());
}

struct V3 {
  double x, y, z;
};

struct Art {
  struct Face {
    QVector<QPointF> pts;
    QString fill;
    QString stroke;
    double depth;
    double opacity = 1;
  };
  QVector<Face> faces;
  QString defs, over, under;
  QString badge;     // corner decorations: not moved by the fit
  QRectF extra;      // screen area of overlays that must stay inside the icon
  bool fit = true;
  int gradN = 0;

  static QPointF P(double X, double Y, double Z) { return {12 + (X - Y) * 0.866, 12 + (X + Y) * 0.5 - Z}; }
  static double bright(V3 n) {
    double l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    if (l < 1e-9) return 1;
    n = {n.x / l, n.y / l, n.z / l};
    return 0.74 * n.x * n.x + 0.93 * n.y * n.y + 1.12 * n.z * n.z;
  }
  void face(const QVector<V3>& p, V3 n, QColor base, double op = 1) {
    Face f;
    double d = 0;
    for (const V3& v : p) {
      f.pts << P(v.x, v.y, v.z);
      d += v.x + v.y + v.z;
    }
    f.depth = d / p.size();
    QColor c = shade(base, bright(n));
    f.fill = hex(c);
    f.stroke = hex(shade(base, 0.5));
    f.opacity = op;
    faces << f;
  }
  // axis aligned box
  void box(double x0, double y0, double z0, double x1, double y1, double z1, QColor c, double op = 1) {
    face({{x0, y1, z0}, {x1, y1, z0}, {x1, y1, z1}, {x0, y1, z1}}, {0, 1, 0}, c, op);
    face({{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}}, {1, 0, 0}, c, op);
    face({{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}, {0, 0, 1}, c, op);
    // keep the box together when sorting against other boxes
    double d = (x0 + x1 + y0 + y1 + z0 + z1) / 2;
    for (int i = faces.size() - 3; i < faces.size(); ++i) faces[i].depth = d + (i - faces.size() + 3) * 1e-3;
  }
  // a section in the XY plane pushed up from z0 to z1 (polygon counter-clockwise)
  void prismZ(const QVector<QPointF>& s, double z0, double z1, QColor c) {
    int n = s.size();
    double base = 0;
    for (QPointF q : s) base += q.x() + q.y();
    base = base / n + (z0 + z1) / 2;
    int first = faces.size();
    for (int i = 0; i < n; ++i) {
      QPointF a = s[i], b = s[(i + 1) % n];
      V3 nn{b.y() - a.y(), -(b.x() - a.x()), 0};
      if (nn.x + nn.y <= 1e-9) continue;
      face({{a.x(), a.y(), z0}, {b.x(), b.y(), z0}, {b.x(), b.y(), z1}, {a.x(), a.y(), z1}}, nn, c);
      faces.last().depth = (a.x() + a.y() + b.x() + b.y()) / 2;
    }
    QVector<V3> top;
    for (QPointF q : s) top << V3{q.x(), q.y(), z1};
    face(top, {0, 0, 1}, c);
    faces.last().depth = 1e6;
    // sides in their own order, then the top; the whole prism sorts as one against other parts
    std::stable_sort(faces.begin() + first, faces.end(), [](const Face& a, const Face& b) { return a.depth < b.depth; });
    for (int i = first; i < faces.size(); ++i) faces[i].depth = base + (i - first) * 1e-3;
  }
  // a section in the YZ plane (y, z) pushed along X from x0 to x1
  void prismX(const QVector<QPointF>& s, double x0, double x1, QColor c) {
    int n = s.size();
    int first = faces.size();
    double base = 0;
    for (QPointF q : s) base += q.x() + q.y();
    base = base / n + (x0 + x1) / 2;
    for (int i = 0; i < n; ++i) {
      QPointF a = s[i], b = s[(i + 1) % n];
      // outward normal in the (y, z) plane of a counter-clockwise section
      V3 nn{0, b.y() - a.y(), -(b.x() - a.x())};
      if (nn.y + nn.z <= 1e-9) continue;
      face({{x0, a.x(), a.y()}, {x1, a.x(), a.y()}, {x1, b.x(), b.y()}, {x0, b.x(), b.y()}}, nn, c);
      faces.last().depth = (a.x() + a.y() + b.x() + b.y()) / 2;
    }
    QVector<V3> cap;
    for (QPointF q : s) cap << V3{x1, q.x(), q.y()};
    face(cap, {1, 0, 0}, c);
    faces.last().depth = 1e6;
    std::stable_sort(faces.begin() + first, faces.end(), [](const Face& a, const Face& b) { return a.depth < b.depth; });
    for (int i = first; i < faces.size(); ++i) faces[i].depth = base + (i - first) * 1e-3;
  }
  // a section in the XZ plane (x, z) pushed along Y from y0 to y1
  void prismY(const QVector<QPointF>& s, double y0, double y1, QColor c) {
    int n = s.size();
    int first = faces.size();
    double base = 0;
    for (QPointF q : s) base += q.x() + q.y();
    base = base / n + (y0 + y1) / 2;
    for (int i = 0; i < n; ++i) {
      QPointF a = s[i], b = s[(i + 1) % n];
      // outward normal in the (x, z) plane of a counter-clockwise section
      V3 nn{b.y() - a.y(), 0, -(b.x() - a.x())};
      if (nn.x + nn.z <= 1e-9) continue;
      face({{a.x(), y0, a.y()}, {a.x(), y1, a.y()}, {b.x(), y1, b.y()}, {b.x(), y0, b.y()}}, nn, c);
      faces.last().depth = (a.x() + a.y() + b.x() + b.y()) / 2;
    }
    QVector<V3> cap;
    for (QPointF q : s) cap << V3{q.x(), y1, q.y()};
    face(cap, {0, 1, 0}, c);
    faces.last().depth = 1e6;
    std::stable_sort(faces.begin() + first, faces.end(), [](const Face& a, const Face& b) { return a.depth < b.depth; });
    for (int i = first; i < faces.size(); ++i) faces[i].depth = base + (i - first) * 1e-3;
  }
  // upright cylinder
  void cylinder(double cx, double cy, double r, double z0, double z1, QColor c) {
    QPointF t = P(cx, cy, z1), b = P(cx, cy, z0);
    double rx = 1.2247 * r, ry = 0.7071 * r;
    QString id = QString("cg%1").arg(gradN++);
    defs += QString("<linearGradient id='%1' x1='0' x2='1' y1='0' y2='0'><stop offset='0' stop-color='%2'/>"
                    "<stop offset='.45' stop-color='%3'/><stop offset='1' stop-color='%4'/></linearGradient>")
                .arg(id, hex(shade(c, 0.86)), hex(shade(c, 1.05)), hex(shade(c, 0.62)));
    Face side;
    side.depth = cx + cy + (z0 + z1) / 2;
    side.fill = "url(#" + id + ")";
    side.stroke = hex(shade(c, 0.5));
    // encoded as an SVG path in pts[0].x = -1 marker: use the raw path field instead
    side.pts.clear();
    QString d = QString("M%1 %2 L%3 %4 A%5 %6 0 0 0 %7 %8 L%9 %10 A%5 %6 0 0 1 %1 %2Z")
                    .arg(t.x() - rx).arg(t.y()).arg(b.x() - rx).arg(b.y()).arg(rx).arg(ry)
                    .arg(b.x() + rx).arg(b.y()).arg(t.x() + rx).arg(t.y());
    rawFaces << RawFace{d, side.fill, side.stroke, side.depth};
    QString top = QString("M%1 %2 A%3 %4 0 1 0 %5 %2 A%3 %4 0 1 0 %1 %2Z").arg(t.x() - rx).arg(t.y()).arg(rx).arg(ry).arg(t.x() + rx);
    rawFaces << RawFace{top, hex(shade(c, 1.12)), hex(shade(c, 0.5)), side.depth + 1e-3};
    rawBounds = rawBounds.united(QRectF(t.x() - rx, t.y() - ry, 2 * rx, b.y() - t.y() + 2 * ry));
  }
  QRectF rawBounds;
  struct RawFace {
    QString d, fill, stroke;
    double depth;
  };
  QVector<RawFace> rawFaces;

  QString svg() const {
    struct Item {
      double depth;
      QString s;
    };
    QVector<Item> items;
    // fit the scene into the icon square
    QRectF bb = rawBounds;
    for (const Face& f : faces)
      for (QPointF q : f.pts) bb = bb.united(QRectF(q, QSizeF(1e-6, 1e-6)));
    if (!extra.isNull()) bb = bb.united(extra);
    double k = 1, tx = 0, ty = 0;
    if (fit && bb.width() > 0.1 && bb.height() > 0.1) {
      k = std::min({20.6 / bb.width(), 20.6 / bb.height(), 1.9});
      tx = 12 - k * bb.center().x();
      ty = 12 - k * bb.center().y();
    }
    double sw = 0.6 / k;
    for (const Face& f : faces) {
      QString pts;
      for (QPointF p : f.pts) pts += QString("%1,%2 ").arg(p.x(), 0, 'f', 2).arg(p.y(), 0, 'f', 2);
      items << Item{f.depth, QString("<polygon points='%1' fill='%2' stroke='%3' stroke-width='%5' stroke-linejoin='round'%4/>")
                                 .arg(pts.trimmed(), f.fill, f.stroke, f.opacity < 1 ? QString(" fill-opacity='%1'").arg(f.opacity) : QString())
                                 .arg(sw, 0, 'f', 3)};
    }
    for (const RawFace& f : rawFaces)
      items << Item{f.depth, QString("<path d='%1' fill='%2' stroke='%3' stroke-width='%4'/>").arg(f.d, f.fill, f.stroke).arg(sw, 0, 'f', 3)};
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.depth < b.depth; });
    QString body;
    for (const Item& i : items) body += i.s;
    QString g = QString("<g transform='translate(%1 %2) scale(%3)'>").arg(tx, 0, 'f', 3).arg(ty, 0, 'f', 3).arg(k, 0, 'f', 4);
    return "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 24 24'><defs>" + defs + "</defs>" + g + under + body + over + "</g>" +
           badge + "</svg>";
  }
};

// palette
const QColor kBlue(0x4f8fdc), kSteel(0x7d8b99), kAlu(0xc6cfd8), kConcrete(0xbdb5a8), kGlass(0x8fcdf0),
    kBrick(0xc8643c), kWood(0xb57d4c), kAcp(0xc9a86a), kOrange(0xf39c12), kRed(0xe5484d), kGreen(0x2fb26b),
    kDark(0x2d3440), kGold(0xe8b330);

QString pt(QPointF p) { return QString("%1 %2").arg(p.x(), 0, 'f', 2).arg(p.y(), 0, 'f', 2); }

// accent arrow from a to b (screen units)
QString arrow(QPointF a, QPointF b, QColor c = kOrange, double w = 1.6) {
  double dx = b.x() - a.x(), dy = b.y() - a.y(), l = std::hypot(dx, dy);
  if (l < 1e-6) return {};
  dx /= l, dy /= l;
  double h = 3.2, hw = 2.1;
  QPointF base(b.x() - dx * h, b.y() - dy * h);
  QPointF l1(base.x() - dy * hw, base.y() + dx * hw), r1(base.x() + dy * hw, base.y() - dx * hw);
  return QString("<path d='M%1L%2' stroke='%5' stroke-width='%6' stroke-linecap='round' fill='none'/>"
                 "<path d='M%3L%4L%7Z' fill='%5' stroke='%8' stroke-width='.4' stroke-linejoin='round'/>")
      .arg(pt(a), pt(base), pt(l1), pt(b), hex(c)).arg(w).arg(pt(r1), hex(shade(c, 0.6)));
}
QString node(QPointF p) {
  return QString("<rect x='%1' y='%2' width='2.6' height='2.6' fill='#fff' stroke='#1f63c6' stroke-width='.8'/>")
      .arg(p.x() - 1.3, 0, 'f', 2).arg(p.y() - 1.3, 0, 'f', 2);
}
QString wrap(const QString& inner) { return "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 24 24'>" + inner + "</svg>"; }
QString sketchStroke() { return "fill='#dcebfb' stroke='#1f63c6' stroke-width='1.3' stroke-linejoin='round'"; }

using Maker = std::function<QString()>;

const QHash<QString, Maker>& makers() {
  static const QHash<QString, Maker> M{
      // ------------------------------------------------------------ selection and sketch
      {"select", [] {
         return wrap("<rect x='3' y='3' width='12' height='12' fill='#dcebfb' stroke='#1f63c6' stroke-width='.9' stroke-dasharray='2 1.4'/>"
                     "<path d='M9 7.5 9 21 12.4 17.7 15 22.6 17.4 21.5 14.9 16.6 19.6 16.4Z' fill='#fff' stroke='#2d3440' "
                     "stroke-width='1.2' stroke-linejoin='round'/>");
       }},
      {"rect", [] {
         return wrap("<rect x='3.5' y='6' width='17' height='12' " + sketchStroke() + "/>" + node({3.5, 6}) + node({20.5, 18}) +
                     "<path d='M6 20.8h12' stroke='#8a94a3' stroke-width='.8'/>");
       }},
      {"circle", [] {
         return wrap("<circle cx='12' cy='12' r='8.5' " + sketchStroke() +
                     "/><path d='M12 12 18 6' stroke='#f39c12' stroke-width='1.2'/><circle cx='12' cy='12' r='1.2' fill='#1f63c6'/>" + node({18, 6}));
       }},
      {"poly", [] {
         return wrap("<path d='M12 3 19.8 7.5V16.5L12 21 4.2 16.5V7.5Z' " + sketchStroke() + "/>" + node({12, 3}) + node({19.8, 16.5}) + node({4.2, 16.5}));
       }},
      {"line", [] {
         return wrap("<path d='M3.5 18 9 6.5 15 15 20.5 5' fill='none' stroke='#1f63c6' stroke-width='1.5' stroke-linejoin='round'/>" +
                     node({3.5, 18}) + node({9, 6.5}) + node({15, 15}) + node({20.5, 5}));
       }},
      {"sketch", [] {
         return wrap("<path d='M3 7 12 3 21 7 12 11Z' fill='#e9f2fc' stroke='#7aa7dc' stroke-width='.7'/>"
                     "<path d='M6 7.5 12 5 18 7.5 12 10Z' fill='none' stroke='#1f63c6' stroke-width='1.1'/>"
                     "<path d='M13 20.5 20.5 13l2 2L15 22.5l-2.6.6Z' fill='#f39c12' stroke='#a05f06' stroke-width='.6'/>");
       }},
      // ------------------------------------------------------------ create
      {"push", [] {
         Art a;
         a.box(1.5, 1.5, 0, 8.5, 8.5, 3.5, kBlue);
         a.over = arrow(Art::P(5, 5, 4.2), Art::P(5, 5, 11.5));
         a.extra = QRectF(Art::P(5, 5, 11.8) - QPointF(2.2, 0), QSizeF(4.4, 1));
         a.under = "<path d='" + QString("M%1L%2L%3L%4Z").arg(pt(Art::P(1.5, 1.5, 9)), pt(Art::P(8.5, 1.5, 9)), pt(Art::P(8.5, 8.5, 9)), pt(Art::P(1.5, 8.5, 9))) +
                   "' fill='none' stroke='#1f63c6' stroke-width='.7' stroke-dasharray='1.3 1'/>";
         return a.svg();
       }},
      {"revolve", [] {
         Art a;
         a.cylinder(5, 5, 3.6, 0, 6.5, kBlue);
         a.over = "<path d='M12 1.5v20' stroke='#2d3440' stroke-width='.7' stroke-dasharray='2 1.2'/>"
                  "<path d='M5 9.5c1.5 3 12.5 3 14 0' fill='none' stroke='#f39c12' stroke-width='1.5' stroke-linecap='round'/>"
                  "<path d='M19.8 6.9 19.5 11 16 9.6Z' fill='#f39c12'/>";
         a.extra = QRectF(4, 1.5, 16.5, 20);
         return a.svg();
       }},
      {"fillet", [] {
         QVector<QPointF> s;  // section in (y, z) with a rounded top edge
         s << QPointF(0, 0) << QPointF(9, 0) << QPointF(9, 3.5);
         for (int i = 0; i <= 6; ++i) {
           double t = M_PI / 2 * i / 6;
           s << QPointF(9 - 3.5 + 3.5 * std::cos(t), 3.5 + 3.5 * std::sin(t));
         }
         s << QPointF(0, 7);
         Art a;
         a.prismX(s, 0.5, 9, kBlue);
         a.over = "<path d='" + QString("M%1L%2").arg(pt(Art::P(9, 7.6, 5.6)), pt(Art::P(9, 2.2, 10.8))) + "' stroke='#f39c12' stroke-width='1.4'/>";
         return a.svg();
       }},
      {"chamfer", [] {
         Art a;
         a.prismX({{0, 0}, {9, 0}, {9, 4}, {6, 7}, {0, 7}}, 0.5, 9, kBlue);
         a.over = "<path d='" + QString("M%1L%2").arg(pt(Art::P(9, 9, 4)), pt(Art::P(9, 6, 7))) + "' stroke='#f39c12' stroke-width='1.6'/>";
         return a.svg();
       }},
      {"shell", [] {
         Art a;
         a.prismZ({{1, 1}, {9, 1}, {9, 9}, {1, 9}}, 0, 6, kBlue);
         a.prismZ({{2.2, 2.2}, {7.8, 2.2}, {7.8, 7.8}, {2.2, 7.8}}, 1.2, 6.01, shade(kBlue, 0.55));
         return a.svg();
       }},
      {"hole", [] {
         Art a;
         a.box(0.5, 0.5, 0, 9.5, 9.5, 4, kBlue);
         a.over = QString("<ellipse cx='%1' cy='%2' rx='3.2' ry='1.85' fill='#1d3f73' stroke='#14305a' stroke-width='.5'/>")
                      .arg(Art::P(5, 5, 4).x()).arg(Art::P(5, 5, 4).y()) +
                  "";
         a.badge = "<path d='M19 0.8h3v5.4l-1.5 2.6-1.5-2.6Z' fill='#f39c12' stroke='#a05f06' stroke-width='.5'/>"
                   "<path d='M19.1 2.4l2.8 1M19.1 4l2.8 1' stroke='#a05f06' stroke-width='.5'/>";
         return a.svg();
       }},
      {"cutout", [] {
         Art a;
         a.box(0, 0.5, 0, 10, 9.5, 3, kBlue);
         QPointF c1 = Art::P(2.5, 3, 3), c2 = Art::P(7.5, 3, 3), c3 = Art::P(7.5, 7, 3), c4 = Art::P(2.5, 7, 3);
         a.over = QString("<path d='M%1L%2L%3L%4Z' fill='#1d3f73' stroke='#e5484d' stroke-width='1' stroke-dasharray='1.6 .9'/>")
                      .arg(pt(c1), pt(c2), pt(c3), pt(c4));
         a.badge = "<path d='M17 1.5 22 6.5M22 1.5 17 6.5' stroke='#e5484d' stroke-width='1.8' stroke-linecap='round'/>";
         return a.svg();
       }},
      {"cut", [] { return QString(); }},
      // ------------------------------------------------------------ modify
      {"move", [] {
         Art a;
         a.box(3, 3, 0, 7, 7, 4, kBlue);
         QPointF c = Art::P(5, 5, 2);
         a.over = arrow(c, {c.x() + 9, c.y()}, kOrange, 1.3) + arrow(c, {c.x() - 9, c.y()}, kOrange, 1.3) +
                  arrow(c, {c.x(), c.y() - 9.5}, kOrange, 1.3) + arrow(c, {c.x(), c.y() + 8.5}, kOrange, 1.3);
         a.extra = QRectF(c.x() - 9.2, c.y() - 9.7, 18.4, 18.4);
         return a.svg();
       }},
      {"copy", [] {
         Art a;
         a.box(0.5, 4.5, 0, 5, 9, 4.5, shade(kBlue, 1.25));
         a.box(5, 0.5, 2, 9.5, 5, 6.5, kBlue);
         a.badge = "<circle cx='19.5' cy='19' r='4' fill='#2fb26b' stroke='#1d7a47' stroke-width='.6'/><path d='M19.5 16.8v4.4M17.3 19h4.4' stroke='#fff' stroke-width='1.4'/>";
         return a.svg();
       }},
      {"rotate", [] {
         Art a;
         a.box(2.5, 2.5, 0, 7.5, 7.5, 5, kBlue);
         a.over = "<path d='M4 6.5A9 5 0 0 1 20 6.5' fill='none' stroke='#f39c12' stroke-width='1.6' stroke-linecap='round'/><path d='M21.6 3.4 20.8 8.6 16.8 6Z' fill='#f39c12'/>";
         a.extra = QRectF(3, 1, 19, 8);
         return a.svg();
       }},
      {"mirror", [] {
         return wrap("<path d='M12 1.5v21' stroke='#2d3440' stroke-width='.9' stroke-dasharray='2 1.3'/>"
                     "<path d='M10 5 2.5 19H10Z' fill='#4f8fdc' stroke='#244f86' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M14 5 21.5 19H14Z' fill='#bcd8f6' stroke='#4f8fdc' stroke-width='.7' stroke-dasharray='1.2 .8' stroke-linejoin='round'/>");
       }},
      {"trash", [] {
         return wrap("<path d='M5.5 7.5h13l-1.2 13.5H6.7Z' fill='#c6cfd8' stroke='#56616d' stroke-width='.8' stroke-linejoin='round'/>"
                     "<path d='M4 5.5h16v2H4z' fill='#e5484d' stroke='#9b2226' stroke-width='.6'/><path d='M9.5 5.5V3.5h5v2' fill='none' stroke='#56616d' stroke-width='.9'/>"
                     "<path d='M9.6 10.5v8M14.4 10.5v8' stroke='#56616d' stroke-width='.9'/>");
       }},
      {"explode", [] {
         Art a;
         a.box(0, 0, 0, 3.5, 3.5, 3.5, kBlue);
         a.box(6.5, 0, 0, 10, 3.5, 3.5, kBlue);
         a.box(0, 6.5, 0, 3.5, 10, 3.5, kBlue);
         a.box(3.3, 3.3, 5, 6.7, 6.7, 8.5, shade(kBlue, 1.2));
         return a.svg();
       }},
      // ------------------------------------------------------------ inspect / material
      {"measure", [] {
         return wrap("<path d='M2.5 16.5 16.5 2.5l5 5-14 14Z' fill='#f6c445' stroke='#9a6b00' stroke-width='.8' stroke-linejoin='round'/>"
                     "<path d='M6 13l2 2M8.5 10.5l1.5 1.5M11 8l2 2M13.5 5.5l1.5 1.5' stroke='#7a5400' stroke-width='.9'/>");
       }},
      {"paint", [] {
         return wrap("<defs><radialGradient id='s' cx='.35' cy='.3' r='.75'><stop offset='0' stop-color='#ffffff'/><stop offset='.35' stop-color='#f6b35a'/>"
                     "<stop offset='1' stop-color='#b35c00'/></radialGradient></defs><circle cx='10' cy='13' r='8' fill='url(#s)' stroke='#8a4a00' stroke-width='.6'/>"
                     "<circle cx='19.5' cy='5' r='2.4' fill='#4f8fdc'/><circle cx='15.5' cy='3.2' r='1.8' fill='#2fb26b'/><circle cx='21' cy='9.8' r='1.6' fill='#e5484d'/>");
       }},
      {"layers", [] {
         return wrap("<path d='M12 13.5 2.5 18.5 12 23.5l9.5-5Z' fill='#7d8b99'/><path d='M12 8.5 2.5 13.5 12 18.5l9.5-5Z' fill='#4f8fdc' stroke='#244f86' stroke-width='.5'/>"
                     "<path d='M12 3.5 2.5 8.5 12 13.5l9.5-5Z' fill='#f39c12' stroke='#a05f06' stroke-width='.5'/>");
       }},
      {"planicon", [] {
         return wrap("<rect x='2.5' y='3.5' width='19' height='17' rx='1' fill='#1f63c6'/><path d='M5 6h14v12H5zM5 11h6v7M11 6v5M15 11h4' fill='none' stroke='#cfe3fb' stroke-width='.9'/>");
       }},
      // ------------------------------------------------------------ building
      {"column", [] {
         Art a;
         a.box(0.5, 0.5, 0, 9.5, 9.5, 1.2, shade(kConcrete, 0.9));
         a.box(3, 3, 1.2, 7, 7, 10.5, kConcrete);
         return a.svg();
       }},
      {"tcol", [] {
         Art a;
         a.box(0, 3.5, 0, 3.6, 6.5, 7, kBrick);
         a.box(3.6, 3.5, 0, 6.4, 6.5, 7, kConcrete);
         a.box(6.4, 3.5, 0, 10, 6.5, 7, kBrick);
         return a.svg();
       }},
      {"beam", [] {
         Art a;
         a.box(0, 3.5, 0, 2.5, 6.5, 6, kConcrete);
         a.box(7.5, 3.5, 0, 10, 6.5, 6, kConcrete);
         a.box(0, 3.5, 6, 10, 6.5, 9, shade(kConcrete, 1.05));
         return a.svg();
       }},
      {"scol", [] {
         Art a;
         QVector<QPointF> h{{2.5, 2.5}, {7.5, 2.5}, {7.5, 3.6}, {5.6, 3.6}, {5.6, 6.4}, {7.5, 6.4}, {7.5, 7.5}, {2.5, 7.5}, {2.5, 6.4}, {4.4, 6.4}, {4.4, 3.6}, {2.5, 3.6}};
         a.box(1.5, 1.5, 0, 8.5, 8.5, 0.8, shade(kSteel, 0.9));
         a.prismZ(h, 0.8, 10.5, kSteel);
         return a.svg();
       }},
      {"sbeam", [] {
         Art a;
         QVector<QPointF> s{{2.5, 2.5}, {7.5, 2.5}, {7.5, 3.5}, {5.5, 3.5}, {5.5, 6.5}, {7.5, 6.5}, {7.5, 7.5}, {2.5, 7.5}, {2.5, 6.5}, {4.5, 6.5}, {4.5, 3.5}, {2.5, 3.5}};
         a.prismX(s, 0, 10, kSteel);
         return a.svg();
       }},
      {"plate", [] {
         Art a;
         a.box(0.5, 0.5, 0, 9.5, 9.5, 1.3, kSteel);
         for (QPointF p : {QPointF(2.4, 2.4), QPointF(7.6, 2.4), QPointF(2.4, 7.6), QPointF(7.6, 7.6)}) a.cylinder(p.x(), p.y(), 0.9, 1.3, 2.6, kGold);
         return a.svg();
       }},
      {"weld", [] {
         Art a;
         a.box(0, 3.5, 0, 10, 6.5, 2.5, kSteel);
         a.box(3.5, 3.5, 2.5, 6.5, 6.5, 10, kSteel);
         {
           QString d = "M" + pt(Art::P(3.5, 6.5, 2.5));
           for (int i = 1; i <= 6; ++i) d += "L" + pt(Art::P(3.5 + i * 0.5, 6.5, 2.5 + (i % 2 ? 0.45 : 0)));
           a.over = "<path d='" + d + "' fill='none' stroke='#f39c12' stroke-width='1.2' stroke-linejoin='round'/>";
         }
         return a.svg();
       }},
      {"slab", [] {
         Art a;
         a.box(0, 0, 3, 10, 10, 5, kConcrete);
         return a.svg();
       }},
      {"drop", [] {
         Art a;
         a.box(0, 0, 3.5, 10, 4, 5.5, kConcrete);
         a.box(0, 4, 2, 6, 10, 4, shade(kConcrete, 0.92));
         a.box(6, 4, 3.5, 10, 10, 5.5, kConcrete);
         return a.svg();
       }},
      {"wall", [] {
         Art a;
         a.box(0, 3.5, 0, 10, 6.5, 7.5, kBrick);
         QString s;
         for (int r = 1; r < 5; ++r) s += QString("M%1L%2").arg(pt(Art::P(0, 6.5, r * 1.5)), pt(Art::P(10, 6.5, r * 1.5)));
         for (int r = 0; r < 5; ++r)
           for (int k = 0; k < 4; ++k) {
             double x = k * 2.5 + (r % 2 ? 1.25 : 0);
             if (x <= 0.1 || x >= 9.9) continue;
             s += QString("M%1L%2").arg(pt(Art::P(x, 6.5, r * 1.5)), pt(Art::P(x, 6.5, r * 1.5 + 1.5)));
           }
         a.over = "<path d='" + s + "' stroke='#f3d3c2' stroke-width='.5'/>";
         return a.svg();
       }},
      {"stair", [] {
         Art a;
         for (int i = 0; i < 5; ++i) a.box(i * 2, 2, 0, i * 2 + 2, 8, (i + 1) * 2, shade(kConcrete, 1.0 - 0.02 * i));
         return a.svg();
       }},
      {"spiral", [] {
         Art a;
         a.cylinder(5, 5, 0.6, 0, 11, kSteel);
         QString rail = "M";
         for (int i = 0; i < 6; ++i) {
           double t0 = 0.4 + i * 0.95, t1 = t0 + 0.95, z = 0.8 + i * 1.6;
           QVector<QPointF> w{{5, 5}};
           for (int k = 0; k <= 4; ++k) {
             double t = t0 + (t1 - t0) * k / 4;
             w << QPointF(5 + 4.8 * std::cos(t), 5 + 4.8 * std::sin(t));
           }
           a.prismZ(w, z, z + 0.6, kWood);
           a.faces.last().depth = 30 + z;
           for (int k = 0; k < a.faces.size(); ++k) if (a.faces[k].depth > 29) a.faces[k].depth = 30 + z + k * 1e-4;
         }
         for (int i = 0; i <= 24; ++i) {
           double t = 0.4 + i * 0.95 * 6 / 24, z = 4.0 + i * 1.6 * 6 / 24;
           rail += (i ? "L" : "") + pt(Art::P(5 + 4.8 * std::cos(t), 5 + 4.8 * std::sin(t), z));
         }
         a.over = "<path d='" + rail + "' fill='none' stroke='#2d3440' stroke-width='.8'/>";
         return a.svg();
       }},
      {"door", [] {
         Art a;
         a.box(0.5, 4.2, 0, 9.5, 5.8, 10.5, kAlu);
         a.box(1.6, 5.8, 0, 8.4, 5.9, 9.4, kWood);
         a.over = QString("<circle cx='%1' cy='%2' r='.7' fill='#2d3440'/>").arg(Art::P(7.4, 5.9, 4.8).x()).arg(Art::P(7.4, 5.9, 4.8).y());
         return a.svg();
       }},
      {"window", [] {
         Art a;
         a.box(0, 4.2, 1, 10, 5.8, 9.5, kAlu);
         a.box(1, 5.8, 2, 4.9, 5.85, 8.5, kGlass, 0.9);
         a.box(5.1, 5.8, 2, 9, 5.85, 8.5, kGlass, 0.9);
         return a.svg();
       }},
      {"roof", [] {
         Art a;
         a.box(1, 1, 0, 9, 9, 4.5, kConcrete);
         a.prismX({{1, 4.5}, {9, 4.5}, {5, 8.5}}, 1, 9, kBrick);
         return a.svg();
       }},
      {"room", [] {
         Art a;
         a.box(0, 0, 0, 10, 10, 0.6, kConcrete);
         a.box(0, 0, 0.6, 0.8, 10, 6, kAlu);
         a.box(0, 0, 0.6, 10, 0.8, 6, kAlu);
         return a.svg();
       }},
      // ------------------------------------------------------------ aluminium
      {"profile", [] {
         Art a;
         QVector<QPointF> s{{2, 2}, {8, 2}, {8, 8}, {2, 8}};
         a.prismX(s, 0, 10, kAlu);
         a.over = QString("<path d='M%1L%2L%3L%4Z' fill='#56616d'/>").arg(pt(Art::P(10, 3, 3)), pt(Art::P(10, 7, 3)), pt(Art::P(10, 7, 7)), pt(Art::P(10, 3, 7)));
         return a.svg();
       }},
      {"frame", [] {
         Art a;
         a.box(0, 4.5, 0, 10, 5.5, 1.2, kAlu);
         a.box(0, 4.5, 8.8, 10, 5.5, 10, kAlu);
         a.box(0, 4.5, 1.2, 1.2, 5.5, 8.8, kAlu);
         a.box(8.8, 4.5, 1.2, 10, 5.5, 8.8, kAlu);
         return a.svg();
       }},
      {"miter", [] {
         Art a;
         a.prismX({{4, 0}, {6, 0}, {6, 2}, {4, 2}}, 0, 8, kAlu);
         a.prismY({{8, 0}, {10, 0}, {10, 2}, {8, 2}}, 0, 6, kAlu);
         a.over = QString("<path d='M%1L%2' stroke='#e5484d' stroke-width='.9' stroke-dasharray='1 .6'/>").arg(pt(Art::P(8, 2, 2.4)), pt(Art::P(10, 0, 2.4)));
         return a.svg();
       }},
      {"sash", [] { return QString(); }},
      {"glass", [] {
         Art a;
         a.box(0, 4.6, 0, 10, 5.4, 10, kGlass, 0.85);
         a.over = QString("<path d='M%1L%2M%3L%4' stroke='#ffffff' stroke-width='.9' opacity='.85'/>")
                      .arg(pt(Art::P(2, 5.4, 7)), pt(Art::P(5, 5.4, 9)), pt(Art::P(2.5, 5.4, 4)), pt(Art::P(7, 5.4, 7.5)));
         return a.svg();
       }},
      {"curtain", [] {
         Art a;
         for (int i = 0; i < 2; ++i)
           for (int j = 0; j < 2; ++j) a.box(0.4 + i * 5, 5.1, 0.4 + j * 5, 4.8 + i * 5, 5.4, 4.8 + j * 5, kGlass, 0.9);
         for (int i = 0; i < 3; ++i) a.box(i * 4.8, 4.6, 0, i * 4.8 + 0.6, 5.6, 10, kAlu);
         a.box(0, 4.6, 4.7, 10.2, 5.6, 5.3, kAlu);
         return a.svg();
       }},
      {"acp", [] {
         Art a;
         a.box(0.5, 5, 0, 9.5, 5.7, 9.5, kAcp);
         a.box(0.5, 0.5, 9.5, 9.5, 5.7, 10.2, shade(kAcp, 1.05));
         a.box(9.5, 0.5, 0, 10.2, 5.7, 10.2, shade(kAcp, 0.95));
         return a.svg();
       }},
      {"sheet", [] {
         Art a;
         a.prismY({{0, 0}, {6, 0}, {6, 6}, {10, 10}, {9.4, 10.6}, {5.4, 6.6}, {5.4, 0.6}, {0, 0.6}}, 0, 10, kAlu);
         return a.svg();
       }},
      {"clad", [] {
         // curved composite panels around the end of a parapet
         Art a;
         QVector<QPointF> s;
         for (int i = 0; i <= 12; ++i) {
           double t = M_PI * i / 12;
           s << QPointF(5 + 4.5 * std::sin(t), 5 - 4.5 * std::cos(t));
         }
         for (int i = 12; i >= 0; --i) {
           double t = M_PI * i / 12;
           s << QPointF(5 + 3.6 * std::sin(t), 5 - 3.6 * std::cos(t));
         }
         a.prismZ(s, 0, 7.5, QColor(0x9b7fd6));
         a.box(0, 0.5, 0, 5, 1.4, 7.5, kAcp);
         a.box(0, 8.6, 0, 5, 9.5, 7.5, kAcp);
         return a.svg();
       }},
      {"notch", [] {
         Art a;
         a.prismX({{3.5, 3.5}, {6.5, 3.5}, {6.5, 6.5}, {3.5, 6.5}}, 0, 6.5, kAlu);
         a.prismY({{6.5, 3.5}, {9.5, 3.5}, {9.5, 6.5}, {6.5, 6.5}}, 0, 10, kAlu);
         a.over = QString("<path d='M%1L%2L%3' fill='none' stroke='#e5484d' stroke-width='.9'/>").arg(pt(Art::P(6.5, 3.5, 6.6)), pt(Art::P(6.5, 6.5, 6.6)), pt(Art::P(6.5, 6.5, 3.5)));
         return a.svg();
       }},
      {"drill", [] {
         Art a;
         a.prismX({{2.5, 2.5}, {7.5, 2.5}, {7.5, 7.5}, {2.5, 7.5}}, 0, 10, kAlu);
         QString s;
         for (int i = 0; i < 3; ++i) {
           QPointF c = Art::P(2 + i * 3, 5, 7.5);
           s += QString("<ellipse cx='%1' cy='%2' rx='1.1' ry='.65' fill='#2d3440'/>").arg(c.x()).arg(c.y());
         }
         a.over = s;
         a.badge = "<path d='M19.3 0.8h2.6v5.2l-1.3 2.4-1.3-2.4Z' fill='#f39c12' stroke='#a05f06' stroke-width='.5'/>";
         return a.svg();
       }},
      {"endcut", [] {
         Art a;
         a.prismX({{3, 3}, {7, 3}, {7, 7}, {3, 7}}, 0, 8, kAlu);
         a.over = QString("<path d='M%1L%2L%3L%4Z' fill='#e5484d' fill-opacity='.25' stroke='#e5484d' stroke-width='.8' stroke-dasharray='1 .6'/>")
                      .arg(pt(Art::P(9.5, 2.2, 7.8)), pt(Art::P(9.5, 7.8, 7.8)), pt(Art::P(6.5, 7.8, 2.2)), pt(Art::P(6.5, 2.2, 2.2)));
         return a.svg();
       }},
      {"cutlist", [] {
         return wrap("<rect x='4' y='2.5' width='16' height='19' rx='1.2' fill='#fff' stroke='#56616d' stroke-width='.9'/>"
                     "<path d='M7 7h10M7 11h10M7 15h10M7 19h6' stroke='#4f8fdc' stroke-width='1.3'/>"
                     "<path d='M6 7h.01M6 11h.01M6 15h.01' stroke='#2d3440' stroke-width='1.6' stroke-linecap='round'/>");
       }},
      {"corner", [] {
         // a frame corner mitred at 45° with a cleat inside
         Art a;
         a.box(0, 4, 0, 2.6, 6.6, 10, kAlu);
         a.box(2.6, 4, 7.4, 10, 6.6, 10, kAlu);
         a.box(2.6, 6.6, 5.2, 3.2, 6.9, 7.4, QColor(0xf3a63b));
         a.box(3.2, 6.6, 6.8, 5.4, 6.9, 7.4, QColor(0xf3a63b));
         a.over = QString("<path d='M%1L%2' stroke='#e5484d' stroke-width='1.1'/>").arg(pt(Art::P(0, 6.6, 10)), pt(Art::P(2.6, 6.6, 7.4)));
         return a.svg();
       }},
      {"divide", [] {
         // a window frame with a mullion and a transom, bays of glass
         Art a;
         a.box(0.9, 4.95, 0.9, 9.1, 5.15, 9.1, kGlass, 0.85);
         a.box(0, 4.6, 0, 1, 5.6, 10, kAlu);
         a.box(9, 4.6, 0, 10, 5.6, 10, kAlu);
         a.box(1, 4.6, 0, 9, 5.6, 1, kAlu);
         a.box(1, 4.6, 9, 9, 5.6, 10, kAlu);
         a.box(1, 4.6, 5.6, 9, 5.6, 6.4, kAlu);
         a.box(4.6, 4.6, 1, 5.4, 5.6, 5.6, kAlu);
         a.over = QString("<path d='M%1L%2' stroke='#2f6fe4' stroke-width='1' stroke-dasharray='1.2 .8'/>").arg(pt(Art::P(5, 5.6, 6.4)), pt(Art::P(5, 5.6, 9)));
         return a.svg();
       }},
      {"proflib", [] {
         return wrap("<rect x='2.5' y='2.5' width='19' height='19' rx='2' fill='#fff' stroke='#56616d' stroke-width='.9'/>"
                     "<path d='M12 2.5v19M2.5 12h19' stroke='#c9d0d8' stroke-width='.7'/>"
                     "<path d='M4.6 4.6h5.2v5.2H4.6Z M5.8 5.8v2.8h2.8V5.8Z' fill='#8e9aa8' fill-rule='evenodd' stroke='#47515c' stroke-width='.4'/>"
                     "<path d='M14.6 4.4h5v1.2h-1.8v3.6h1.8v1.2h-5V9.2h1.8V5.6h-1.8Z' fill='#8e9aa8' stroke='#47515c' stroke-width='.4'/>"
                     "<path d='M4.6 14.4h5.2v1.1H5.7v4.1H4.6Z' fill='#8e9aa8' stroke='#47515c' stroke-width='.4'/>"
                     "<circle cx='17.1' cy='17' r='2.6' fill='#8e9aa8' stroke='#47515c' stroke-width='.4'/><circle cx='17.1' cy='17' r='1.6' fill='#fff'/>");
       }},
      {"arm", [] {
         // a white steel arm from the frame (left) to the wall (right): the angle on the wall with its anchor
         return wrap("<rect x='18.5' y='2.5' width='3' height='19' fill='#cfd6de' stroke='#47515c' stroke-width='.7'/>"
                     "<path d='M19.5 5l2 2M19.5 9l2 2M19.5 13l2 2M19.5 17l2 2' stroke='#9aa4ae' stroke-width='.5'/>"
                     "<rect x='2.5' y='4' width='3.6' height='16' fill='#9a3b2e' stroke='#5c241c' stroke-width='.6'/>"
                     "<rect x='6.1' y='10' width='12.4' height='4' fill='#fff' stroke='#47515c' stroke-width='.8'/>"
                     "<path d='M18.5 15.6h-4.6v-1.6h3.2V8h1.4Z' fill='#d23aa5' stroke='#7a1f60' stroke-width='.5'/>"
                     "<path d='M18.5 10.2h3.2' stroke='#e0563b' stroke-width='1.2'/>"
                     "<path d='M1.5 21.5h7' stroke='#2f6fe4' stroke-width='.8'/>");
       }},
      {"cutaround", [] {
         // a panel with a column through it, the panel cut back round the column with a gap
         return wrap("<path d='M2.5 6.5h19v11h-19Z M8 6.5v11h8v-11Z' fill='#c3c6c9' fill-rule='evenodd' stroke='#47515c' stroke-width='.7'/>"
                     "<rect x='9.2' y='2.5' width='5.6' height='19' fill='#e9ecef' stroke='#56616d' stroke-width='.8'/>"
                     "<path d='M8 6.5v11M16 6.5v11' stroke='#e0563b' stroke-width='1.1' stroke-dasharray='1.4 .9'/>");
       }},
      {"stretch", [] {
         // a bar whose end slides out: the old end dashed, an arrow along the bar
         return wrap("<rect x='2.5' y='9' width='11' height='6' rx='.6' fill='#8e9aa8' stroke='#47515c' stroke-width='.7'/>"
                     "<rect x='13.5' y='9' width='6' height='6' fill='#cfe0fb' stroke='#2f6fe4' stroke-width='.7' stroke-dasharray='1.2 .8'/>"
                     "<path d='M14.5 5.5h7M19 3.4l2.4 2.1L19 7.6' fill='none' stroke='#2f6fe4' stroke-width='1.3' stroke-linecap='round' stroke-linejoin='round'/>"
                     "<path d='M2.5 17.6v3M19.5 17.6v3M2.5 19.1h17' stroke='#47515c' stroke-width='.7'/>");
       }},
      {"section", [] {
         // a block cut open by a blue plane: the cut face hatched, the plane's arrow showing the side kept
         return wrap("<path d='M3 8.5l6-4h11v11l-6 4H3Z' fill='#cfd6de' stroke='#47515c' stroke-width='.7'/>"
                     "<path d='M3 8.5h11v11M14 8.5l6-4' fill='none' stroke='#47515c' stroke-width='.7'/>"
                     "<path d='M8.5 2.5l4-2.2v15.4l-4 2.6Z' fill='#5b9cec' fill-opacity='.55' stroke='#2f6fe4' stroke-width='.8'/>"
                     "<path d='M4.5 11l3-2M4.5 14l3-2M4.5 17l3-2' stroke='#e0563b' stroke-width='.7'/>"
                     "<path d='M13.5 21.5h7M18.6 19.6l2.1 1.9-2.1 1.9' fill='none' stroke='#2f6fe4' stroke-width='1.2' stroke-linecap='round' stroke-linejoin='round'/>");
       }},
      {"wind", [] {
         // a mullion bending under wind
         return wrap("<path d='M15.5 2.5C18.3 8 18.3 16 15.5 21.5' fill='none' stroke='#8e9aa8' stroke-width='3.2' stroke-linecap='round'/>"
                     "<path d='M15.5 2.5C18.3 8 18.3 16 15.5 21.5' fill='none' stroke='#47515c' stroke-width='.6' stroke-dasharray='1.4 1'/>"
                     "<path d='M2.5 7.5h8M2.5 12h10M2.5 16.5h8' stroke='#4f8fdc' stroke-width='1.5' stroke-linecap='round'/>"
                     "<path d='M9 5.6l2.2 1.9L9 9.4M11 10.1l2.2 1.9-2.2 1.9M9 14.6l2.2 1.9L9 18.4' fill='none' stroke='#4f8fdc' stroke-width='1.3' stroke-linecap='round' stroke-linejoin='round'/>");
       }},
      {"doorset", [] {
         Art a;
         a.box(0, 4.2, 0, 4.6, 5.8, 10, kAlu);
         a.box(0.6, 5.8, 0.3, 4, 5.9, 9.4, kGlass, 0.9);
         a.box(5.4, 4.2, 3, 10, 5.8, 10, kAlu);
         a.box(6, 5.8, 3.6, 9.4, 5.9, 9.4, kGlass, 0.9);
         return a.svg();
       }},
      // ------------------------------------------------------------ mechanical / goods / toy
      {"gear", [] {
         QString d;
         for (int i = 0; i < 10; ++i) {
           double a0 = i * M_PI / 5, a1 = a0 + M_PI / 10;
           auto P = [](double r, double a) { return QString("%1 %2").arg(12 + r * std::cos(a), 0, 'f', 2).arg(12 + r * std::sin(a), 0, 'f', 2); };
           d += (i ? "L" : "M") + P(9.6, a0 - 0.12) + "L" + P(9.6, a1 + 0.12) + "L" + P(7.4, a1 + 0.25) + "L" + P(7.4, a0 + M_PI / 5 - 0.12);
         }
         return wrap("<defs><linearGradient id='g' x1='0' y1='0' x2='1' y2='1'><stop offset='0' stop-color='#e1e6ec'/><stop offset='1' stop-color='#7d8b99'/></linearGradient></defs>"
                     "<path d='" + d + "Z' fill='url(#g)' stroke='#47515c' stroke-width='.7' stroke-linejoin='round'/>"
                     "<circle cx='12' cy='12' r='3.4' fill='#4f8fdc' stroke='#244f86' stroke-width='.6'/><circle cx='12' cy='12' r='1.3' fill='#fff'/>");
       }},
      {"shaft", [] {
         Art a;
         a.prismX({{4, 4}, {6, 4}, {6, 6}, {4, 6}}, 0, 10, kSteel);
         return a.svg();
       }},
      {"bolt", [] {
         Art a;
         a.cylinder(5, 5, 1.3, 0, 7, kSteel);
         QVector<QPointF> hexs;
         for (int i = 0; i < 6; ++i) hexs << QPointF(5 + 3 * std::cos(i * M_PI / 3), 5 + 3 * std::sin(i * M_PI / 3));
         a.prismZ(hexs, 7, 9, kSteel);
         return a.svg();
       }},
      {"bearing", [] {
         return wrap("<circle cx='12' cy='12' r='9.5' fill='#c6cfd8' stroke='#47515c' stroke-width='.8'/><circle cx='12' cy='12' r='6.5' fill='#7d8b99'/>"
                     "<circle cx='12' cy='12' r='3.6' fill='#fff' stroke='#47515c' stroke-width='.8'/>"
                     "<g fill='#e8b330'><circle cx='12' cy='7' r='1.3'/><circle cx='17' cy='12' r='1.3'/><circle cx='12' cy='17' r='1.3'/><circle cx='7' cy='12' r='1.3'/></g>");
       }},
      {"spring", [] {
         return wrap("<path d='M6 3h12M6 21h12M8 3.5l8 2.5-8 2.5 8 2.5-8 2.5 8 2.5-8 2.5 8 2.5' fill='none' stroke='#7d8b99' stroke-width='1.6' stroke-linejoin='round'/>");
       }},
      {"handle", [] {
         Art a;
         a.box(0, 0, 0, 10, 10, 2, kBlue);
         a.over = "<path d='M7 9C7 2 17 2 17 9' fill='none' stroke='#f39c12' stroke-width='2.2' stroke-linecap='round'/>";
         a.extra = QRectF(6, 3, 12, 6);
         return a.svg();
       }},
      {"lid", [] {
         Art a;
         a.box(1, 1, 0, 9, 9, 5, kBlue);
         a.box(0.5, 0.5, 7, 9.5, 9.5, 8.5, shade(kBlue, 1.2));
         return a.svg();
       }},
      {"text", [] {
         return wrap("<path d='M4 20 10.5 4h3L20 20h-3.2l-1.5-4H8.7l-1.5 4Zm5.7-6.8h4.6L12 7Z' fill='#4f8fdc' stroke='#244f86' stroke-width='.6'/>");
       }},
      {"loft", [] {
         return wrap("<defs><linearGradient id='l' x1='0' x2='0' y1='0' y2='1'><stop offset='0' stop-color='#9cc5f2'/><stop offset='1' stop-color='#3f7fcc'/></linearGradient></defs>"
                     "<path d='M6 4h12l3 16H3Z' fill='url(#l)' stroke='#244f86' stroke-width='.7'/><ellipse cx='12' cy='4' rx='6' ry='1.6' fill='#cfe3fb' stroke='#244f86' stroke-width='.6'/>");
       }},
      {"divider", [] {
         Art a;
         a.prismZ({{0.5, 0.5}, {9.5, 0.5}, {9.5, 9.5}, {0.5, 9.5}}, 0, 5, kBlue);
         a.prismZ({{1.3, 1.3}, {8.7, 1.3}, {8.7, 8.7}, {1.3, 8.7}}, 1, 5.01, shade(kBlue, 0.55));
         a.box(4.6, 1.3, 1, 5.4, 8.7, 5, kBlue);
         return a.svg();
       }},
      {"rccar", [] {
         return wrap("<path d='M17 9.5 20 3' stroke='#47515c' stroke-width='1' stroke-linecap='round'/><circle cx='20' cy='3' r='1' fill='#e5484d'/>"
                     "<path d='M2 15.5v-3l2.5-1 3-3.5h7l3.5 3.5 3.5.7v3.3Z' fill='#e5484d' stroke='#8f1d22' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M8.2 8.8h2.6v2.4H6.3ZM12.2 8.8h2l2.2 2.4h-4.2Z' fill='#bfe0f5'/>"
                     "<circle cx='6.5' cy='16' r='2.8' fill='#2d3440'/><circle cx='6.5' cy='16' r='1.1' fill='#c6cfd8'/>"
                     "<circle cx='17.5' cy='16' r='2.8' fill='#2d3440'/><circle cx='17.5' cy='16' r='1.1' fill='#c6cfd8'/>");
       }},
      {"rc_car", [] {
         return wrap("<path d='M1.5 15v-3l3-1.2 3.2-3.6h7.4l3.6 3.6 3.8.8V15Z' fill='#e5484d' stroke='#8f1d22' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M8.3 8.4h2.8v2.6H6.1ZM12.4 8.4h2.2l2.4 2.6h-4.6Z' fill='#bfe0f5'/>"
                     "<circle cx='6.5' cy='15.5' r='2.8' fill='#2d3440'/><circle cx='6.5' cy='15.5' r='1.1' fill='#c6cfd8'/>"
                     "<circle cx='17.5' cy='15.5' r='2.8' fill='#2d3440'/><circle cx='17.5' cy='15.5' r='1.1' fill='#c6cfd8'/>");
       }},
      {"rc_pickup", [] {
         return wrap("<path d='M1 15v-4.6h9.2V7.3l1.4-.7h4.9l2.9 3.2 3.2.8V15Z' fill='#a8552f' stroke='#5a2a14' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M11.6 7.7h2.1v2.3h-2.1ZM14.5 7.7h1.8l2.1 2.3h-3.9Z' fill='#2b3440'/>"
                     "<path d='M20.6 11.2h1.6' stroke='#fff6d0' stroke-width='1.1' stroke-linecap='round'/>"
                     "<circle cx='5.4' cy='15.4' r='2.8' fill='#1f232a'/><circle cx='5.4' cy='15.4' r='1.5' fill='#8a8f96'/>"
                     "<circle cx='18.4' cy='15.4' r='2.8' fill='#1f232a'/><circle cx='18.4' cy='15.4' r='1.5' fill='#8a8f96'/>");
       }},
      {"rc_truck", [] {
         return wrap("<rect x='1' y='6' width='13' height='8' rx='.6' fill='#e5484d' stroke='#8f1d22' stroke-width='.7'/>"
                     "<path d='M14.5 14V7.5h4.5l3.5 3.5V14Z' fill='#ffc82e' stroke='#9a7300' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M16 8.6h2.6l2.3 2.3H16Z' fill='#bfe0f5'/>"
                     "<circle cx='4' cy='15.8' r='2' fill='#2d3440'/><circle cx='8.5' cy='15.8' r='2' fill='#2d3440'/>"
                     "<circle cx='19' cy='15.8' r='2' fill='#2d3440'/>"
                     "<circle cx='4' cy='15.8' r='.7' fill='#c6cfd8'/><circle cx='8.5' cy='15.8' r='.7' fill='#c6cfd8'/><circle cx='19' cy='15.8' r='.7' fill='#c6cfd8'/>");
       }},
      {"rc_moto", [] {
         return wrap("<path d='M15.5 5.5 17 13' stroke='#47515c' stroke-width='1.4' stroke-linecap='round'/>"
                     "<path d='M13.8 5h3.4' stroke='#2d3440' stroke-width='1.3' stroke-linecap='round'/>"
                     "<path d='M5 13.5c0-3 2-4.5 5-4.5h3.5l1.5 4.5Z' fill='#e5484d' stroke='#8f1d22' stroke-width='.7' stroke-linejoin='round'/>"
                     "<path d='M6 9h6' stroke='#26282c' stroke-width='2' stroke-linecap='round'/>"
                     "<circle cx='5.5' cy='16.5' r='3' fill='#2d3440'/><circle cx='5.5' cy='16.5' r='1.2' fill='#c6cfd8'/>"
                     "<circle cx='18' cy='16.5' r='3' fill='#2d3440'/><circle cx='18' cy='16.5' r='1.2' fill='#c6cfd8'/>");
       }},
      {"rc_bike", [] {
         return wrap("<circle cx='5.5' cy='16.5' r='3.6' fill='#2d3440'/><circle cx='5.5' cy='16.5' r='1.8' fill='#c6cfd8'/>"
                     "<circle cx='18.5' cy='16.5' r='3.6' fill='#2d3440'/><circle cx='18.5' cy='16.5' r='1.8' fill='#c6cfd8'/>"
                     "<path d='M8 15l3.5-4.5 4 4.5Z' fill='none' stroke='#3bb54a' stroke-width='1.1' stroke-linejoin='round'/>"
                     "<path d='M3.5 11.5 9 9.5h7.5l5 2.5-3.5 1.5-4-2.5-5 .3Z' fill='#4b5563' stroke='#1f2937' stroke-width='.6' stroke-linejoin='round'/>"
                     "<path d='M16.5 9.5 19 6.5' stroke='#9fc3df' stroke-width='1.6' stroke-linecap='round'/>"
                     "<path d='M4.5 16.5h-2.5' stroke='#c6cfd8' stroke-width='1.4' stroke-linecap='round'/>");
       }},
      {"rc_digger", [] {
         return wrap("<path d='M11.5 9.5 16 3.5l5 5.5' fill='none' stroke='#ffc82e' stroke-width='2.2' stroke-linejoin='round' stroke-linecap='round'/>"
                     "<path d='M19.3 8.2l3 1.5-.8 3.3-3.2-.6Z' fill='#8a9099' stroke='#4b5058' stroke-width='.6'/>"
                     "<rect x='2.5' y='8' width='10' height='6' rx='.8' fill='#ffc82e' stroke='#9a7300' stroke-width='.7'/>"
                     "<rect x='8' y='5' width='4.5' height='4' rx='.5' fill='#bfe0f5' stroke='#9a7300' stroke-width='.6'/>"
                     "<rect x='1.5' y='15' width='14' height='5' rx='2.5' fill='#2d3440'/>"
                     "<circle cx='4' cy='17.5' r='1.3' fill='#8a9099'/><circle cx='13' cy='17.5' r='1.3' fill='#8a9099'/>");
       }},
      {"wheel", [] {
         return wrap("<circle cx='12' cy='12' r='9.5' fill='#2d3440'/><circle cx='12' cy='12' r='5.5' fill='#c6cfd8' stroke='#47515c' stroke-width='.7'/>"
                     "<circle cx='12' cy='12' r='1.8' fill='#e5484d'/>");
       }},
      {"brick", [] {
         Art a;
         QColor r(0xe5484d);
         a.box(0.5, 2, 0, 9.5, 8, 4, r);
         for (double x : {2.5, 5.0, 7.5})
           for (double y : {3.5, 6.5}) a.cylinder(x, y, 0.85, 4, 5.3, r);
         return a.svg();
       }},
      {"joint", [] {
         return wrap("<rect x='2' y='13' width='9' height='5' rx='1' fill='#4f8fdc' transform='rotate(-25 6 15)'/><rect x='12' y='6' width='9' height='5' rx='1' fill='#7fb4ee'/>"
                     "<circle cx='12' cy='12' r='3' fill='#e8b330' stroke='#8a6400' stroke-width='.7'/>");
       }},
      {"snap", [] {
         return wrap("<path d='M5 3h5v12l3 2v4H5Z' fill='#4f8fdc' stroke='#244f86' stroke-width='.7'/><path d='M13 3h6v18h-3v-6l-3-2Z' fill='#f39c12' stroke='#a05f06' stroke-width='.7'/>");
       }},
      {"ball", [] {
         return wrap("<defs><radialGradient id='bl' cx='.35' cy='.32' r='.75'><stop offset='0' stop-color='#ff8a6a'/><stop offset='.55' stop-color='#d93a26'/>"
                     "<stop offset='1' stop-color='#7a1a10'/></radialGradient></defs><circle cx='12' cy='12' r='9.5' fill='url(#bl)'/>"
                     "<ellipse cx='9' cy='7.6' rx='2.6' ry='1.5' fill='#fff' opacity='.55' transform='rotate(-30 9 7.6)'/>");
       }},
      {"grille", [] {
         QString h;
         for (int j = 0; j < 3; ++j)
           for (int i = 0; i < 4; ++i) {
             const double x = 5.6 + i * 4.3 + (j % 2 ? 2.15 : 0), y = 7.4 + j * 3.7;
             if (x > 19.5) continue;
             QString p;
             for (int k = 0; k < 6; ++k)
               p += QString("%1%2 %3").arg(k ? " L" : "M").arg(x + 1.9 * std::cos(M_PI / 2 + k * M_PI / 3), 0, 'f', 2).arg(y + 1.9 * std::sin(M_PI / 2 + k * M_PI / 3), 0, 'f', 2);
             h += QString("<path d='%1Z' fill='#11151b'/>").arg(p);
           }
         return wrap("<rect x='1.5' y='4' width='21' height='16' rx='3' fill='#3b3f46' stroke='#1b1e23' stroke-width='.8'/>"
                     "<rect x='3.3' y='5.8' width='17.4' height='12.4' rx='1.6' fill='#8a9099'/>" + h);
       }},
      {"pip", [] {
         return wrap("<circle cx='12' cy='12' r='8' fill='none' stroke='#4f8fdc' stroke-width='2.2'/><circle cx='12' cy='12' r='3.5' fill='#f39c12'/>"
                     "<path d='M2 12h3M19 12h3' stroke='#2d3440' stroke-width='1.4'/>");
       }},
      {"safe", [] {
         return wrap("<path d='M12 2.5 20 5.5v6.5c0 5-3.5 8.5-8 9.5-4.5-1-8-4.5-8-9.5V5.5Z' fill='#2fb26b' stroke='#1d7a47' stroke-width='.8'/>"
                     "<path d='M8.3 12.2l2.6 2.6 5-5' fill='none' stroke='#fff' stroke-width='1.8' stroke-linecap='round' stroke-linejoin='round'/>");
       }},
      // ------------------------------------------------------------ assembly
      {"mate", [] {
         Art a;
         a.box(0.5, 0.5, 0, 9.5, 9.5, 3, kBlue);
         a.box(2, 2, 3, 8, 8, 7, kAlu);
         a.over = QString("<path d='M%1L%2L%3L%4Z' fill='none' stroke='#f39c12' stroke-width='1.3'/>")
                      .arg(pt(Art::P(2, 2, 3)), pt(Art::P(8, 2, 3)), pt(Art::P(8, 8, 3)), pt(Art::P(2, 8, 3)));
         return a.svg();
       }},
      {"jrev", [] {
         Art a;
         a.cylinder(5, 5, 2.2, 0, 7, kAlu);
         a.over = "<path d='M4.5 15c2 3 13 3 15 0' fill='none' stroke='#f39c12' stroke-width='1.5' stroke-linecap='round'/><path d='M20.6 12.4 20 16.6 16.6 15Z' fill='#f39c12'/>";
         a.extra = QRectF(4, 12, 17, 6);
         return a.svg();
       }},
      {"jslide", [] {
         Art a;
         a.box(0, 3.5, 0, 10, 6.5, 1.2, kSteel);
         a.box(2.5, 3, 1.2, 6, 7, 4.5, kBlue);
         a.over = arrow(Art::P(6.5, 5, 3), Art::P(11, 5, 3), kOrange, 1.4);
         a.extra = QRectF(Art::P(11, 5, 3) - QPointF(1, 1.5), QSizeF(2, 3));
         return a.svg();
       }},
      {"jfix", [] {
         return wrap("<rect x='5' y='10.5' width='14' height='10.5' rx='1.5' fill='#f39c12' stroke='#a05f06' stroke-width='.7'/>"
                     "<path d='M8 10.5V8a4 4 0 0 1 8 0v2.5' fill='none' stroke='#56616d' stroke-width='2'/><circle cx='12' cy='15.5' r='1.6' fill='#5b3600'/>");
       }},
      {"couple", [] {
         auto gear = [](double cx, double cy, double r, const char* col) {
           QString d;
           int n = 8;
           for (int i = 0; i < n; ++i) {
             double a0 = i * 2 * M_PI / n, a1 = a0 + M_PI / n;
             auto P = [&](double rr, double a) { return QString("%1 %2").arg(cx + rr * std::cos(a), 0, 'f', 2).arg(cy + rr * std::sin(a), 0, 'f', 2); };
             d += (i ? "L" : "M") + P(r, a0) + "L" + P(r, a1) + "L" + P(r * 0.75, a1 + 0.15) + "L" + P(r * 0.75, a0 + 2 * M_PI / n - 0.15);
           }
           return QString("<path d='%1Z' fill='%2' stroke='#2d3440' stroke-width='.6'/>").arg(d, col);
         };
         return wrap(gear(8.5, 8.5, 6.5, "#4f8fdc") + gear(17, 17, 5, "#f39c12"));
       }},
      {"play", [] { return wrap("<path d='M7 4l13 8-13 8z' fill='#2fb26b' stroke='#1d7a47' stroke-width='.8' stroke-linejoin='round'/>"); }},
      {"pause", [] { return wrap("<path d='M6.5 4h4v16h-4zM13.5 4h4v16h-4z' fill='#f39c12' stroke='#a05f06' stroke-width='.7'/>"); }},
      // ------------------------------------------------------------ workspaces
      {"ws_arch", [] {
         Art a;
         a.box(1, 1, 0, 9, 9, 6, kConcrete);
         a.prismX({{1, 6}, {9, 6}, {5, 9.5}}, 1, 9, kBrick);
         return a.svg();
       }},
      {"ws_alu", [] {
         Art a;
         for (int i = 0; i < 2; ++i) a.box(0.4 + i * 5, 5.1, 0.4, 4.8 + i * 5, 5.4, 9.6, kGlass, 0.9);
         for (int i = 0; i < 3; ++i) a.box(i * 4.8, 4.6, 0, i * 4.8 + 0.6, 5.6, 10, kAlu);
         return a.svg();
       }},
      {"ws_goods", [] {
         Art a;
         a.cylinder(5, 5, 3.8, 0, 6.5, QColor(0x3fa7a0));
         a.over = "<path d='M17.6 8.5h1.5a2.6 2.6 0 0 1 0 5.2h-1.3' fill='none' stroke='#2b7a74' stroke-width='1.4'/>";
         a.extra = QRectF(17, 8, 5.5, 6);
         return a.svg();
       }},
      {"ws_toy", [] {
         Art a;
         QColor r(0xe5484d);
         a.box(0.5, 2, 0, 9.5, 8, 4, r);
         for (double x : {2.5, 5.0, 7.5})
           for (double y : {3.5, 6.5}) a.cylinder(x, y, 0.85, 4, 5.3, r);
         return a.svg();
       }},
      {"ws_mech", [] { return QString(); }},
  };
  return M;
}

}  // namespace

QString toolIconSvg(const QString& name) {
  const auto& m = makers();
  auto it = m.find(name);
  if (it == m.end()) return {};
  return it.value()();
}

QStringList toolIconNames() { return makers().keys(); }
