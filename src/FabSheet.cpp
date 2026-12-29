#include "FabSheet.h"

#include "Build.h"
#include "Fab.h"
#include "Plan.h"

#include <QDate>
#include <QFile>
#include <QFileInfo>
#include <QFontMetricsF>
#include <QMap>
#include <QPainterPath>
#include <QSaveFile>
#include <QSet>
#include <QTextStream>

#include <algorithm>
#include <cmath>

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>

namespace FabSheet {
namespace {

QString n0(double v) { return QString::number(v, 'f', std::abs(v - std::round(v)) < 0.05 ? 0 : 1); }

// ---------------------------------------------------------------- drawing into a sheet (paper mm, y down)
struct Pen {
  Sheet& s;
  void line(QPointF a, QPointF b, int st) {
    Ent e;
    e.k = Ent::Line;
    e.st = st;
    e.p = {a, b};
    s.e << e;
  }
  void poly(const QVector<QPointF>& p, int st, bool closed = false) {
    if (p.size() < 2) return;
    Ent e;
    e.k = Ent::Poly;
    e.st = st;
    e.p = p;
    e.closed = closed;
    s.e << e;
  }
  void rect(const QRectF& r, int st) { poly({r.topLeft(), r.topRight(), r.bottomRight(), r.bottomLeft()}, st, true); }
  void circle(QPointF c, double r, int st) {
    Ent e;
    e.k = Ent::Circle;
    e.st = st;
    e.p = {c};
    e.r = r;
    s.e << e;
  }
  void fill(const QVector<QPointF>& p, const QColor& c, int st = Thin) {
    if (p.size() < 3) return;
    Ent e;
    e.k = Ent::Solid;
    e.st = st;
    e.p = p;
    e.fill = c;
    s.e << e;
  }
  void text(QPointF at, const QString& t, double h, int ha = 0, int va = 0, double rot = 0, bool bold = false, int st = Thin) {
    if (t.isEmpty()) return;
    Ent e;
    e.k = Ent::Label;
    e.st = st;
    e.p = {at};
    e.s = t;
    e.h = h;
    e.ha = ha;
    e.va = va;
    e.rot = rot;
    e.bold = bold;
    s.e << e;
  }
  // an arrowhead with its tip at tip, pointing along dir (paper)
  void arrow(QPointF tip, QPointF dir) {
    const double l = std::hypot(dir.x(), dir.y());
    if (l < 1e-9) return;
    const QPointF u = dir / l, v(-u.y(), u.x());
    fill({tip, tip - u * 2.2 + v * 0.55, tip - u * 2.2 - v * 0.55}, QColor(0x1f, 0x3a, 0x93), Thin);
  }
  // a dimension along x between x0 and x1 at height y; the extension lines start at y0 / y1 (the feature)
  void dimH(double x0, double x1, double y, double y0, double y1, const QString& t, double h = 2.5) {
    const double s0 = y > y0 ? 1 : -1, s1 = y > y1 ? 1 : -1;
    line({x0, y0 + s0 * 1.2}, {x0, y + s0 * 1.5}, Thin);
    line({x1, y1 + s1 * 1.2}, {x1, y + s1 * 1.5}, Thin);
    line({x0, y}, {x1, y}, Thin);
    if (x1 - x0 > 6) {
      arrow({x0, y}, {-1, 0});
      arrow({x1, y}, {1, 0});
    } else {
      arrow({x0, y}, {1, 0});
      arrow({x1, y}, {-1, 0});
      line({x0 - 4, y}, {x0, y}, Thin);
      line({x1, y}, {x1 + 4, y}, Thin);
    }
    text({(x0 + x1) / 2, y - 0.8}, t, h, 1, 0);
  }
  // along y between y0 and y1 at x; extension lines from x0 / x1; the text turned to read from below
  void dimV(double y0, double y1, double x, double x0, double x1, const QString& t, double h = 2.2) {
    const double s0 = x > x0 ? 1 : -1, s1 = x > x1 ? 1 : -1;
    line({x0 + s0 * 1.2, y0}, {x + s0 * 1.5, y0}, Thin);
    line({x1 + s1 * 1.2, y1}, {x + s1 * 1.5, y1}, Thin);
    line({x, y0}, {x, y1}, Thin);
    const double lo = std::min(y0, y1), hi = std::max(y0, y1);
    if (hi - lo > 6) {
      arrow({x, lo}, {0, -1});
      arrow({x, hi}, {0, 1});
    } else {
      arrow({x, lo}, {0, 1});
      arrow({x, hi}, {0, -1});
      line({x, lo - 4}, {x, lo}, Thin);
      line({x, hi}, {x, hi + 4}, Thin);
    }
    text({x - 0.8, (y0 + y1) / 2}, t, h, 1, 0, 90);
  }
};

// ---------------------------------------------------------------- the piece's shape (holes left out: drawn by hand)
// along X its length (end A at 0); the section's x along Y, its y along Z
TopoDS_Shape barShape(const Alu::Piece& p, const QVector<SkShape>& loops, const QRectF& box) {
  Plane3 pl;
  pl.o = gp_Pnt(0, 0, 0);
  pl.x = gp_Dir(0, 1, 0);
  pl.n = gp_Dir(1, 0, 0);
  TopoDS_Shape face = Build::sectionFace(loops, pl);
  if (face.IsNull()) return TopoDS_Shape();
  TopoDS_Shape s;
  try {
    s = BRepPrimAPI_MakePrism(face, gp_Vec(p.len, 0, 0)).Shape();
    const double x0 = box.left(), x1 = box.right(), W = std::max(1.0, x1 - x0), z0 = box.top() - 10, z1 = box.bottom() + 10;
    // an end sawn at an angle: the long point on the section's x minimum
    auto wedge = [&](bool atB, double ang) {
      if (ang >= 89.5 || ang < 1) return;
      const double c = 1 / std::tan(ang * M_PI / 180);
      const double back = W * c + 50;
      auto P = [&](double u, double y) { return gp_Pnt(atB ? p.len - u : u, y, z0); };
      BRepBuilderAPI_MakePolygon mp(P(-10 * c, x0 - 10), P((W + 10) * c, x1 + 10), P(-back, x1 + 10), P(-back, x0 - 10), Standard_True);
      BRepBuilderAPI_MakeFace mf(mp.Wire(), Standard_True);
      if (!mf.IsDone()) return;
      const TopoDS_Shape cutter = BRepPrimAPI_MakePrism(mf.Face(), gp_Vec(0, 0, z1 - z0)).Shape();
      BRepAlgoAPI_Cut cut(s, cutter);
      if (cut.IsDone()) s = cut.Shape();
    };
    wedge(false, p.angA);
    wedge(true, p.angB);
    // notches and openings (rectangles) go right through
    for (const Alu::Hole& h : p.holes) {
      if (h.dia > 0 || h.w <= 0 || h.h <= 0) continue;
      const double u0 = h.at - h.w / 2;
      gp_Pnt a, b;
      // (a notch into one face only: deep from that face, the section's max or min side)
      if (h.front) {
        const double c = box.center().x() + h.off;
        double y0 = z0, y1 = z1;
        if (h.deep > 0) (h.fromMax ? y0 : y1) = h.fromMax ? box.bottom() - h.deep : box.top() + h.deep;
        a = gp_Pnt(u0, c - h.h / 2, y0), b = gp_Pnt(u0 + h.w, c + h.h / 2, y1);
      } else {
        const double c = box.center().y() + h.off;
        double xa = x0 - 10, xb = x1 + 10;
        if (h.deep > 0) (h.fromMax ? xa : xb) = h.fromMax ? x1 - h.deep : x0 + h.deep;
        a = gp_Pnt(u0, xa, c - h.h / 2), b = gp_Pnt(u0 + h.w, xb, c + h.h / 2);
      }
      BRepAlgoAPI_Cut cut(s, BRepPrimAPI_MakeBox(a, b).Shape());
      if (cut.IsDone()) s = cut.Shape();
    }
  } catch (...) {
    return TopoDS_Shape();
  }
  return s;
}

// a view of the piece on the paper: u along it (from end A), "across" its section's x (front) or y (side)
struct View {
  double x0 = 0, sL = 1;      // paper x of end A, mm of paper per mm along
  double yMid = 0, sA = 1;    // paper y of the middle across, mm of paper per mm across
  double mid = 0;             // the section's middle across
  double lo = 0, hi = 0;      // the section across: its two faces
  double X(double u) const { return x0 + u * sL; }
  double Y(double a) const { return yMid - (a - mid) * sA; }
  double top() const { return Y(hi); }
  double bottom() const { return Y(lo); }
};

int holeGroups(const QVector<Alu::Hole>& hs);
int buttCount(const Alu::Piece& p) {
  QSet<QString> k;
  for (const Alu::Butt& b : p.butts) k.insert(b.spec + "|" + b.name);
  return k.size();
}

QString holeText(const Alu::Hole& h) {
  if (h.dia > 0 && h.slot > 0) return QString("สลอต Ø%1×%2").arg(n0(h.dia), n0(h.slot + h.dia));
  if (h.dia > 0) return QString("Ø%1").arg(n0(h.dia));
  if (h.deep > 0) return QString("บาก %1×%2 ลึก %3").arg(n0(h.w), n0(h.h), QString::number(h.deep, 'f', 1));
  return QString("บาก %1×%2").arg(n0(h.w), n0(h.h));
}
int holeGroups(const QVector<Alu::Hole>& hs) {
  QSet<QString> k;
  for (const Alu::Hole& h : hs) k.insert(holeText(h));
  return k.size();
}

// the largest empty rectangle of a grid (cells true = taken)
QRect largestEmpty(const QVector<QVector<bool>>& taken) {
  const int R = taken.size(), C = R ? taken[0].size() : 0;
  QVector<int> hgt(C, 0);
  QRect best;
  long long bestA = 0;
  for (int r = 0; r < R; ++r) {
    for (int c = 0; c < C; ++c) hgt[c] = taken[r][c] ? 0 : hgt[c] + 1;
    QVector<int> st;
    for (int c = 0; c <= C; ++c) {
      const int h = c < C ? hgt[c] : 0;
      while (!st.isEmpty() && hgt[st.last()] >= h) {
        const int hh = hgt[st.takeLast()];
        const int left = st.isEmpty() ? 0 : st.last() + 1;
        const long long a = (long long)hh * (c - left);
        if (a > bestA) bestA = a, best = QRect(left, r - hh + 1, c - left, hh);
      }
      st << c;
    }
  }
  return best;
}

QString fill(QString s, const Alu::Piece& p, const Info& in) {
  const double kg = p.kgm * p.len / 1000;
  const QMap<QString, QString> v{{"{MARK}", p.mark},
                                 {"{NAME}", p.sec},
                                 {"{SPEC}", p.spec},
                                 {"{LENGTH}", n0(p.len)},
                                 {"{QTY}", QString::number(p.qty)},
                                 {"{JOB}", in.job},
                                 {"{DATE}", QDate::currentDate().toString("dd/MM/yyyy")},
                                 {"{SHEET}", QString::number(in.page)},
                                 {"{SHEETS}", QString::number(in.pages)},
                                 {"{WEIGHT}", p.kgm > 0 ? QString::number(kg, 'f', 2) : QString("-")},
                                 {"{ANGLE_A}", n0(p.angA)},
                                 {"{ANGLE_B}", n0(p.angB)}};
  for (auto it = v.cbegin(); it != v.cend(); ++it) s.replace(it.key(), it.value(), Qt::CaseInsensitive);
  return s;
}

}  // namespace

// ---------------------------------------------------------------- the user's title block
bool readTitle(const QString& path, bool whole, TitleBlock& out, QString* err) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    if (err) *err = f.errorString();
    return false;
  }
  const QByteArray raw = f.readAll();
  if (raw.startsWith("AC10")) {
    if (err) *err = "ไฟล์นี้เป็น DWG: เปิดในโปรแกรม CAD แล้วบันทึกเป็น DXF ก่อน";
    return false;
  }
  double unit = Plan::fileUnit(raw);
  PlanData d;
  if (!Plan::parse(raw, unit > 0 ? unit : 1.0, d, err)) return false;
  out = TitleBlock();
  out.whole = whole;
  out.file = QFileInfo(path).fileName();
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  auto grow = [&](QPointF q) { x0 = std::min(x0, q.x()), y0 = std::min(y0, q.y()), x1 = std::max(x1, q.x()), y1 = std::max(y1, q.y()); };
  for (const PlanLayer& l : d.layers) {
    if (l.off) continue;
    for (const PlanGroup& g : l.groups)
      for (const Seg& sg : g.segs) {
        QVector<QPointF> pts;
        if (sg.t == 'L') {
          pts = {QPointF(sg.a[0], sg.a[1]), QPointF(sg.a[2], sg.a[3])};
        } else {
          const int n = std::max(2, int((sg.a[4] - sg.a[3]) / 0.15));
          for (int k = 0; k <= n; ++k) {
            const double a = sg.a[3] + (sg.a[4] - sg.a[3]) * k / n;
            pts << QPointF(sg.a[0] + sg.a[2] * std::cos(a), sg.a[1] + sg.a[2] * std::sin(a));
          }
        }
        for (const QPointF& q : pts) grow(q);
        out.lines << pts;
      }
    for (const PlanText& t : l.texts) {
      out.texts.push_back({t.p, t.h, t.rot * 180 / M_PI, t.s});
      grow(t.p);
      grow(t.p + QPointF(t.h * 0.6 * t.s.size() * std::cos(t.rot), t.h * 0.6 * t.s.size() * std::sin(t.rot)));
    }
  }
  if (x1 <= x0 || y1 <= y0) {
    if (err) *err = "ไม่พบเส้นหรือข้อความในไฟล์";
    return false;
  }
  out.box = QRectF(x0, y0, x1 - x0, y1 - y0);
  out.ok = true;
  return true;
}

// ---------------------------------------------------------------- the cutting form of one piece
Sheet pieceSheet(const Alu::Piece& p, const Model& m, const Info& in) {
  Sheet sh;
  sh.name = p.mark;
  Pen d{sh};
  const QSizeF P = sh.paper;
  const QRectF frame(10, 10, P.width() - 20, P.height() - 20);
  const QColor INK(0x14, 0x18, 0x1f), MUTED(0x5c, 0x63, 0x6e);

  // where things go: the views, the band under them (section, holes, notes) and the title block
  QRectF views, band, title;
  const TitleBlock* tb = in.title && in.title->ok ? in.title : nullptr;
  if (!tb) {
    d.rect(frame, Frame);
    title = QRectF(frame.right() - 190, frame.bottom() - 52, 190, 52);
    views = QRectF(frame.left() + 6, frame.top() + 4, frame.width() - 12, title.top() - frame.top() - 8);
    band = QRectF(frame.left() + 6, title.top() + 2, title.left() - frame.left() - 12, title.height() - 4);
  } else {
    sh.ownTitle = true;
    // the user's drawing: fitted to the paper (a whole sheet) or put bottom right at its size (a title block)
    double k;
    QPointF off;
    const QRectF b = tb->box;
    if (tb->whole) {
      k = std::min(P.width() / b.width(), P.height() / b.height());
      off = QPointF((P.width() - b.width() * k) / 2, (P.height() - b.height() * k) / 2);
    } else {
      d.rect(frame, Frame);
      k = (b.width() >= 40 && b.width() <= 400 && b.height() <= 120) ? 1.0 : std::min(200 / b.width(), 70 / b.height());
      off = QPointF(frame.right() - b.width() * k, frame.bottom() - b.height() * k);
    }
    auto at = [&](QPointF q) { return QPointF(off.x() + (q.x() - b.left()) * k, off.y() + (b.bottom() - q.y()) * k); };
    // where the paper is free: a grid of 2 mm cells, taken where the title has a line or a word
    const int C = int(P.width() / 2), R = int(P.height() / 2);
    QVector<QVector<bool>> taken(R, QVector<bool>(C, false));
    auto mark = [&](QPointF q) {
      const int c = int(q.x() / 2), r = int(q.y() / 2);
      if (r >= 0 && r < R && c >= 0 && c < C) taken[r][c] = true;
    };
    for (int r = 0; r < R; ++r)
      for (int c = 0; c < C; ++c)
        if (!frame.adjusted(2, 2, -2, -2).contains(QPointF(c * 2 + 1, r * 2 + 1)) && !tb->whole) taken[r][c] = true;
    for (const QVector<QPointF>& l : tb->lines) {
      QVector<QPointF> q;
      for (const QPointF& v : l) q << at(v);
      d.poly(q, TitleLine);
      for (int i = 0; i + 1 < q.size(); ++i) {
        const int n = std::max(1, int(QLineF(q[i], q[i + 1]).length() / 0.8));
        for (int j = 0; j <= n; ++j) mark(q[i] + (q[i + 1] - q[i]) * (double(j) / n));
      }
    }
    for (const TitleBlock::T& t : tb->texts) {
      const QString s = fill(t.s, p, in);
      const QPointF a = at(t.p);
      d.text(a, s, std::max(0.8, t.h * k), 0, 0, t.rot, false, TitleLine);
      const double len = t.h * k * 0.62 * s.size(), c = std::cos(t.rot * M_PI / 180), sn = std::sin(t.rot * M_PI / 180);
      for (double u = 0; u <= len; u += 1)
        for (double v = 0; v <= t.h * k; v += 1) mark(a + QPointF(u * c - v * sn, -u * sn - v * c));
    }
    // the drawing goes in the biggest free part (3 mm clear of the title's lines); its bottom 50 mm for the band
    QRect e = largestEmpty(taken);
    QRectF free(e.x() * 2 + 3, e.y() * 2 + 3, e.width() * 2 - 6, e.height() * 2 - 6);
    if (free.width() < 150 || free.height() < 120) free = frame.adjusted(6, 4, -6, -60);
    const double bh = std::min(50.0, free.height() * 0.28);
    views = QRectF(free.left(), free.top(), free.width(), free.height() - bh - 2);
    band = QRectF(free.left(), views.bottom() + 2, std::min(free.width(), 230.0), bh);
  }

  // ---- the header: the mark, what it is, how many
  d.text({views.left(), views.top() + 8}, p.mark, 7, 0, 0, 0, true);
  const double hx = views.left() + 8 + 4.2 * std::max(2, int(p.mark.size()));
  d.text({hx, views.top() + 4.2}, p.sec, 3.4, 0, 0, 0, true);
  d.text({hx, views.top() + 9}, QString("%1 · ตัด %2 ท่อน · จาก: %3").arg(p.spec).arg(p.qty).arg(p.from.mid(0, 6).join(", ") + (p.from.size() > 6 ? " …" : "")), 2.4);

  // ---- the section and the piece
  const Alu::SecProps sp = Alu::secProps(p.spec, m, p.spec.startsWith("L ") || p.spec.contains("BOX") ? 7.85 : 2.70);
  QRectF box = sp.ok ? sp.box : QRectF(-25, -25, 50, 50);
  QVector<SkShape> loops = sp.ok ? sp.loops : QVector<SkShape>();
  if (loops.isEmpty()) {
    SkShape r;
    r.t = "rect";
    r.v[0] = box.left(), r.v[1] = box.top(), r.v[2] = box.width(), r.v[3] = box.height();
    loops << r;
  }
  const double W = std::max(1.0, box.width()), D = std::max(1.0, box.height());
  bool endA = false, endB = false;
  double endW = 0;
  QMap<QString, Alu::SecProps> bsp;
  for (const Alu::Butt& b : p.butts) {
    if (!bsp.contains(b.spec)) bsp.insert(b.spec, Alu::secProps(b.spec, m));
    if (b.end) (b.at < p.len / 2 ? endA : endB) = true;
  }
  QVector<Alu::Hole> fh, shh;  // seen as circles from the front / the side
  for (const Alu::Hole& h : p.holes) (h.front ? fh : shh) << h;
  QVector<double> sideAt;
  for (const Alu::Hole& h : shh) sideAt << h.at;
  for (const Alu::Butt& b : p.butts)
    if (!b.end) sideAt << b.at;
  QVector<double> frontAt;
  for (const Alu::Hole& h : fh) frontAt << h.at;
  auto uniq = [](QVector<double> v) {
    std::sort(v.begin(), v.end());
    QVector<double> o;
    for (double x : v)
      if (o.isEmpty() || std::abs(x - o.last()) > 0.5) o << x;
    return o;
  };
  sideAt = uniq(sideAt);
  frontAt = uniq(frontAt);

  // scales: along so the piece fills the width; across so the section reads (not to scale for long pieces)
  double sA = std::clamp(58.0 / std::max(W, D), 0.05, 3.0);
  for (const auto& b : bsp) endW = std::max(endW, b.ok ? b.box.width() : 0.0);
  // the end section beside each view (seen from end A, the arrow on the side each view is seen from): a column on the
  // left, as wide as the section turned either way at this scale (it only gets smaller below)
  const double secCol = std::max(W, D) * sA + 16;
  const double room = views.width() - 40 - secCol - (endA ? endW * sA + 4 : 0) - (endB ? endW * sA + 4 : 0) - (shh.isEmpty() && fh.isEmpty() ? 0 : 14);
  double sL = room / std::max(1.0, p.len);
  bool nts = true;
  if (sL > sA) {
    // a short piece: the same scale both ways, as big as fits
    sA = std::min(sL, sA);
    sL = sA;
    nts = false;
  }
  // heights: front band (its running dimensions and callouts above), side band (callouts above, dimensions below)
  const double aboveF = 6 + (frontAt.isEmpty() ? 0 : 12) + 4.2 * holeGroups(fh);
  const double aboveS = 6 + 4.2 * (buttCount(p) + holeGroups(shh));
  const double fixedH = 14 + aboveF + 18 + aboveS + (sideAt.isEmpty() ? 6 : 20) + 12;
  double extraUp = 0;  // a butting section standing above the side view
  for (const Alu::Butt& b : p.butts) {
    const Alu::SecProps& q = bsp[b.spec];
    if (q.ok) extraUp = std::max(extraUp, q.box.height() - D);
  }
  const double need = (W + D + std::max(0.0, extraUp)) * sA;
  if (need > views.height() - fixedH) {
    const double k = std::max(0.2, (views.height() - fixedH) / need);
    sA *= k;
    if (!nts) sL = sA;
  }
  const double lenW = p.len * sL;
  const double xA = views.left() + 22 + secCol + (endA ? endW * sA + 4 : 0) + std::max(0.0, (room - lenW) / 2);

  // ---- front view
  View vf;
  vf.x0 = xA, vf.sL = sL, vf.sA = sA, vf.mid = box.center().x(), vf.lo = box.left(), vf.hi = box.right();
  double y = views.top() + 16;
  d.text({views.left(), y}, "รูปด้านหน้า (มองจากด้านกระจก / หน้าโปรไฟล์)", 2.6, 0, 0, 0, true);
  y += aboveF;
  vf.yMid = y + W * sA / 2;
  View vs = vf;
  vs.mid = box.center().y(), vs.lo = box.top(), vs.hi = box.bottom();
  double ys = vf.yMid + W * sA / 2 + 18;
  d.text({views.left(), ys}, "รูปด้านข้าง (มองตามแนวผนัง) · ล่าง = ด้านกระจก", 2.6, 0, 0, 0, true);
  ys += aboveS + std::max(0.0, extraUp) * sA;
  vs.yMid = ys + D * sA / 2;

  const TopoDS_Shape bar = barShape(p, loops, box);
  auto drawView = [&](const View& v, bool front) {
    QVector<QVector<QPointF>> vis, hid;
    if (!bar.IsNull()) {
      const gp_Ax2 ax = front ? gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, -1), gp_Dir(1, 0, 0)) : gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
      Fab::viewEdges(bar, ax, vis, &hid);
    }
    auto map = [&](const QVector<QPointF>& l) {
      QVector<QPointF> q;
      for (const QPointF& a : l) q << QPointF(v.X(a.x()), v.Y(front ? -a.y() : a.y()));
      return q;
    };
    if (vis.isEmpty()) {
      d.rect(QRectF(QPointF(v.X(0), v.top()), QPointF(v.X(p.len), v.bottom())), Outline);
    } else {
      for (const auto& l : hid) d.poly(map(l), Hidden);
      for (const auto& l : vis) d.poly(map(l), Outline);
    }
    // its middle line along
    d.line({v.X(0) - 3, v.yMid}, {v.X(p.len) + 3, v.yMid}, Centre);
    // the ends
    d.text({v.X(0) - 3, v.yMid}, "A", 3, 2, 1, 0, true);
    d.text({v.X(p.len) + 3, v.yMid}, "B", 3, 0, 1, 0, true);
  };
  drawView(vf, true);
  drawView(vs, false);
  // ---- the end section beside each view, as seen from end A (third angle: on its left), lined up with the view
  // across, and an arrow on the side the view is looked at from: the front view from the glass, the side view from
  // the side (section x small)
  {
    const double colL = views.left() + 2;
    auto endSection = [&](const View& v, bool front) {
      // front: up = section x, right = section y · side: up = section y, right = -section x
      const double wPaper = (front ? D : W) * sA;
      const double cx = front ? colL + 12 + wPaper / 2 : colL + 2 + wPaper / 2;
      auto toPaper = [&](QPointF s) {
        return front ? QPointF(cx + (s.y() - box.center().y()) * v.sA, v.Y(s.x())) : QPointF(cx - (s.x() - box.center().x()) * v.sA, v.Y(s.y()));
      };
      QVector<QVector<QPointF>> os;
      int big = 0;
      double bigA = 0;
      for (const SkShape& lp : loops) {
        QVector<QPointF> o;
        for (const QPointF& s : Build::loopPoints(lp)) o << toPaper(s);
        double a = 0;
        for (int i = 0; i < o.size(); ++i) a += o[i].x() * o[(i + 1) % o.size()].y() - o[(i + 1) % o.size()].x() * o[i].y();
        if (std::abs(a) > bigA) bigA = std::abs(a), big = os.size();
        os << o;
      }
      for (int i = 0; i < os.size(); ++i) d.fill(os[i], i == big ? QColor(0xc9, 0xce, 0xd6) : Qt::white);
      for (const auto& o : os) d.poly(o, Outline, true);
      // projection lines across to the view (its two faces)
      for (double yy : {v.top(), v.bottom()}) d.line({cx + wPaper / 2 + (front ? 0 : 10) + 1, yy}, {v.X(0) - (endA ? endW * sA + 6 : 5), yy}, Thin);
      // the arrow: from outside the section toward it, on the side the view is seen from
      const double ay = v.yMid, len = 8, head = 2.6;
      const double tip = front ? cx - wPaper / 2 - 1.5 : cx + wPaper / 2 + 1.5;
      const double tail = front ? tip - len : tip + len;
      const double dir = front ? 1 : -1;
      d.line({tail, ay}, {tip - dir * head, ay}, Outline);
      d.fill({{tip, ay}, {tip - dir * head, ay - head * 0.45}, {tip - dir * head, ay + head * 0.45}}, Qt::black, Outline);
      // the view's name boxed under the section
      const QString nm = front ? "FRONT" : "SIDE";
      const QPointF lc(cx, v.bottom() + 4.2);
      d.rect(QRectF(lc.x() - 7, lc.y() - 2.4, 14, 4.8), Thin);
      d.text(lc, nm, 2.4, 1, 1, 0, true);
    };
    endSection(vf, true);
    endSection(vs, false);
  }
  if (p.angA < 89.5) d.text({vs.X(0), vs.bottom() + 4}, QString("ตัด %1°").arg(n0(p.angA)), 2.4, 1, 2);
  if (p.angB < 89.5) d.text({vs.X(p.len), vs.bottom() + 4}, QString("ตัด %1°").arg(n0(p.angB)), 2.4, 1, 2);

  // ---- holes: circles where they are seen end on, hidden lines in the other view, centre marks
  auto holeShape = [&](const View& v, const Alu::Hole& h, double acrossC) {
    const QPointF c(v.X(h.at), v.Y(acrossC));
    const double r = std::max(0.5, h.dia / 2 * v.sA);
    if (h.dia > 0 && h.slot > 0) {
      const double half = h.slot / 2 * v.sA;
      const QPointF u = h.slotAlong ? QPointF(1, 0) : QPointF(0, -1), w(-u.y(), u.x());
      QVector<QPointF> o;
      for (int e = 0; e < 2; ++e)
        for (int i = 0; i <= 10; ++i) {
          const double a = M_PI * i / 10;
          const QPointF cc = c + u * (e ? -half : half);
          const QPointF dir = e ? -u : u;
          o << cc + w * (r * std::cos(a)) * (e ? -1 : 1) + dir * (r * std::sin(a));
        }
      d.poly(o, HoleLine, true);
      d.line(c - u * (half + r + 1.5), c + u * (half + r + 1.5), Centre);
      d.line(c - w * (r + 1.5), c + w * (r + 1.5), Centre);
    } else if (h.dia > 0) {
      d.circle(c, r, HoleLine);
      d.line(c - QPointF(r + 1.5, 0), c + QPointF(r + 1.5, 0), Centre);
      d.line(c - QPointF(0, r + 1.5), c + QPointF(0, r + 1.5), Centre);
    }
    return c;
  };
  auto holeHidden = [&](const View& v, const Alu::Hole& h) {
    if (h.dia <= 0) return;
    const double half = std::max(0.5, h.dia / 2 * v.sA) + (h.slot > 0 && h.slotAlong ? h.slot / 2 * v.sA : 0);
    const double x = v.X(h.at);
    d.line({x - half, v.top()}, {x - half, v.bottom()}, Hidden);
    d.line({x + half, v.top()}, {x + half, v.bottom()}, Hidden);
    d.line({x, v.top() - 1.5}, {x, v.bottom() + 1.5}, Centre);
  };
  QVector<QPointF> fC, sC;
  for (const Alu::Hole& h : fh) {
    fC << holeShape(vf, h, box.center().x() + h.off);
    holeHidden(vs, h);
  }
  for (const Alu::Hole& h : shh) {
    sC << holeShape(vs, h, box.center().y() + h.off);
    holeHidden(vf, h);
  }

  // ---- the members that meet it: their sections where they meet (front faces flush), phantom lines
  QMap<QString, QPair<QPointF, int>> buttLabel;
  for (const Alu::Butt& b : p.butts) {
    const Alu::SecProps& q = bsp[b.spec];
    if (!q.ok) continue;
    const QRectF bb = q.box;
    double xc;
    if (b.end) xc = b.at < p.len / 2 ? vs.X(0) - bb.width() / 2 * sA : vs.X(p.len) + bb.width() / 2 * sA;
    else {
      xc = vs.X(b.at);
      const double hw = bb.width() / 2 * sA;
      if (vs.X(p.len) - vs.X(0) > 2 * hw) xc = std::clamp(xc, vs.X(0) + hw, vs.X(p.len) - hw);
    }
    const double xTrue = b.end ? xc : vs.X(b.at);
    auto toPaper = [&](QPointF s) { return QPointF(xc + (s.x() - bb.center().x()) * sA, vs.Y(box.top() + (s.y() - bb.top()))); };
    {
      QVector<QVector<QPointF>> os;
      int big = 0;
      double bigA = 0;
      for (const SkShape& lp : q.loops) {
        QVector<QPointF> o;
        for (const QPointF& s : Build::loopPoints(lp)) o << toPaper(s);
        double a = 0;
        for (int i = 0; i < o.size(); ++i) a += o[i].x() * o[(i + 1) % o.size()].y() - o[(i + 1) % o.size()].x() * o[i].y();
        if (std::abs(a) > bigA) bigA = std::abs(a), big = os.size();
        os << o;
      }
      for (int i = 0; i < os.size(); ++i) d.fill(os[i], i == big ? QColor(0xf1, 0xe6, 0xd2) : Qt::white);
    }
    for (const SkShape& lp : q.loops) {
      QVector<QPointF> o;
      for (const QPointF& s : Build::loopPoints(lp)) o << toPaper(s);
      d.poly(o, Phantom, true);
    }
    if (!b.end) d.line({xTrue, vs.top() - 2 - std::max(0.0, bb.height() - D) * sA}, {xTrue, vs.bottom() + 2}, Centre);
    const QString key = b.spec + "|" + b.name;
    const QString side = b.end ? QString("ที่ปลาย") : b.side == 0 ? QString("ซ้าย+ขวา") : b.side < 0 ? QString("ซ้าย") : QString("ขวา");
    const QPointF anchor = toPaper(QPointF(bb.center().x(), bb.bottom()));
    if (!buttLabel.contains(key)) buttLabel.insert(key, {anchor, 1});
    else {
      if (std::abs(anchor.x() - vs.X(p.len / 2)) < std::abs(buttLabel[key].first.x() - vs.X(p.len / 2))) buttLabel[key].first = anchor;
      buttLabel[key].second++;
    }
    Q_UNUSED(side);
  }
  {
    int i = 0;
    for (auto it = buttLabel.cbegin(); it != buttLabel.cend(); ++it, ++i) {
      const QPointF a = it.value().first;
      const QPointF t(std::min(a.x() + 8 + i * 3, views.right() - 60), vs.top() - 4 - std::max(0.0, extraUp) * sA - i * 4.2);
      d.line(a, {a.x(), t.y()}, Thin);
      d.line({a.x(), t.y()}, {t.x() + 1, t.y()}, Thin);
      d.circle(a, 0.5, Thin);
      const QString nm = it.key().section('|', 1);
      d.text({t.x() + 2, t.y() + 0.9}, QString("%1 %2 (หน้าตัดที่มาชน · %3 จุด)").arg(nm, it.key().section('|', 0, 0)).arg(it.value().second), 2.2);
    }
  }

  // ---- running dimensions from end A (the origin a small circle), one row per view
  auto running = [&](const View& v, const QVector<double>& at, bool above, double yLine, const QString& head) {
    if (at.isEmpty()) return;
    const double edge = above ? v.top() : v.bottom(), sg = above ? -1 : 1;
    d.line({v.X(0), yLine}, {v.X(std::max(at.last(), 0.0)) + 2, yLine}, Thin);
    d.circle({v.X(0), yLine}, 0.8, Thin);
    d.line({v.X(0), edge + sg * 1.2}, {v.X(0), yLine + sg * 1}, Thin);
    d.text({v.X(0) - 1.5, yLine + sg * 0.5}, "0", 2.2, 2, above ? 0 : 2);
    double prev = -1e9;
    for (double a : at) {
      const double xp = v.X(a);
      const double tx = std::max(xp, prev + 3.0);
      prev = tx;
      d.line({xp, edge + sg * 1.2}, {xp, yLine}, Thin);
      d.arrow({xp, yLine}, {1, 0});
      if (std::abs(tx - xp) > 0.2) d.line({xp, yLine}, {tx, yLine + sg * 2}, Thin);
      d.text({tx + 0.8, yLine + sg * (std::abs(tx - xp) > 0.2 ? 2.4 : 0.6)}, n0(a), 2.2, 0, 1, above ? 90 : -90);
    }
    d.text({v.X(0) - 3, yLine + sg * 5}, head, 2, 2, 1);
  };
  running(vf, frontAt, true, vf.top() - 8, "จากหัว A");
  running(vs, sideAt, false, vs.bottom() + 8, "จากหัว A");

  // across: from the front face (bottom edge) to each row of holes, beside end B
  auto acrossDims = [&](const View& v, const QVector<Alu::Hole>& hs, double lo) {
    QVector<double> offs;
    for (const Alu::Hole& h : hs)
      if (h.dia > 0) offs << (v.mid + h.off) - lo;
    std::sort(offs.begin(), offs.end());
    QVector<double> u;
    for (double o : offs)
      if (u.isEmpty() || std::abs(o - u.last()) > 0.5) u << o;
    double x = v.X(p.len) + 11 + (endB ? endW * sA + 2 : 0);
    for (double o : u.mid(0, 4)) {
      d.dimV(v.bottom(), v.Y(lo + o), x, v.X(p.len), v.X(p.len), n0(o));
      x += 5;
    }
  };
  acrossDims(vf, fh, box.left());
  acrossDims(vs, shh, box.top());

  // callouts: alike holes together, a leader from the first one
  auto callouts = [&](const QVector<Alu::Hole>& hs, const QVector<QPointF>& at, double yText, bool up) {
    QMap<QString, QPair<int, int>> g;  // text -> count, first index
    for (int i = 0; i < hs.size(); ++i) {
      const QString t = holeText(hs[i]);
      if (!g.contains(t)) g.insert(t, {0, i});
      g[t].first++;
    }
    int k = 0;
    for (auto it = g.cbegin(); it != g.cend(); ++it, ++k) {
      const QPointF c = at.value(it.value().second);
      const double r = std::max(0.5, hs[it.value().second].dia / 2 * sA);
      const QPointF e = c + QPointF(r * 0.7, (up ? -1 : 1) * r * 0.7);
      const QPointF t(c.x() + 6 + k * 2, yText + (up ? -1 : 1) * k * 4.2);
      d.line(e, t, Thin);
      d.arrow(e, e - t);
      // a notch cut into one wall only is not through
      const QString s = QString(hs[it.value().second].deep > 0 ? "%1-%2" : "%1-%2 ทะลุ").arg(it.value().first).arg(it.key());
      const double w = s.size() * 1.25;
      d.line(t, t + QPointF(w, 0), Thin);
      d.text(t + QPointF(0.5, -0.7), s, 2.3);
    }
  };
  callouts(fh, fC, vf.top() - (frontAt.isEmpty() ? 3 : 15), true);
  callouts(shh, sC, vs.top() - 4 - std::max(0.0, extraUp) * sA - buttLabel.size() * 4.2, true);

  // overall length (long point to long point), and the short side when an end is sawn at an angle
  const double yL = vs.bottom() + (sideAt.isEmpty() ? 8 : 22);
  d.dimH(vs.X(0), vs.X(p.len), yL, vs.bottom(), vs.bottom(), QString("L = %1").arg(n0(p.len)), 3);
  if (p.angA < 89.5 || p.angB < 89.5) {
    const double cA = p.angA < 89.5 ? W / std::tan(p.angA * M_PI / 180) : 0, cB = p.angB < 89.5 ? W / std::tan(p.angB * M_PI / 180) : 0;
    d.dimH(vf.X(cA), vf.X(p.len - cB), vf.top() - (frontAt.isEmpty() ? 5 : 19), vf.top(), vf.top(),
           QString("ด้านสั้น %1").arg(n0(p.len - cA - cB)), 2.4);
  }
  if (nts) d.text({views.right(), vs.bottom() + (sideAt.isEmpty() ? 16 : 30)}, "รูปตามยาวไม่ได้ตามสเกล (NTS) · ใช้ตัวเลขขนาด", 2.2, 2, 0);

  // ---- the band: the section, the hole list, the notes
  {
    const QRectF sb(band.left(), band.top() + 4, std::min(78.0, band.width() * 0.4), band.height() - 6);
    d.text({sb.left(), sb.top()}, "หน้าตัด " + p.spec, 2.4, 0, 0, 0, true);
    const QRectF fit = sb.adjusted(10, 7, -2, -13);
    const double k = std::min(fit.width() / W, fit.height() / D);
    const QPointF o(fit.center().x() - box.center().x() * k, fit.center().y() + box.center().y() * k);
    auto at = [&](QPointF q) { return QPointF(o.x() + q.x() * k, o.y() - q.y() * k); };
    QVector<QVector<QPointF>> polys;
    double bigA = 0;
    int big = 0;
    for (const SkShape& lp : loops) {
      QVector<QPointF> q;
      for (const QPointF& s : Build::loopPoints(lp)) q << at(s);
      double a = 0;
      for (int i = 0; i < q.size(); ++i) a += q[i].x() * q[(i + 1) % q.size()].y() - q[(i + 1) % q.size()].x() * q[i].y();
      if (std::abs(a) > bigA) bigA = std::abs(a), big = polys.size();
      polys << q;
    }
    for (int i = 0; i < polys.size(); ++i) d.fill(polys[i], i == big ? QColor(0xc9, 0xce, 0xd6) : Qt::white);
    for (const auto& q : polys) d.poly(q, Outline, true);
    const QRectF pb(at(box.bottomLeft()), at(box.topRight()));
    d.dimH(pb.left(), pb.right(), pb.bottom() + 5, pb.bottom(), pb.bottom(), n0(W), 2.2);
    d.dimV(pb.bottom(), pb.top(), pb.left() - 5, pb.left(), pb.left(), n0(D), 2.2);
    d.text({pb.center().x(), pb.top() - 0.8}, "ด้านใน", 1.8, 1, 0);
    d.text({pb.right() + 2, pb.bottom()}, "ด้านกระจก", 1.8, 0, 0);

    // the hole list
    const QRectF tr(sb.right() + 6, band.top() + 4, band.right() - sb.right() - 6, band.height() - 6);
    if (!p.holes.isEmpty() && tr.width() > 60) {
      const double cw[5] = {0.08, 0.2, 0.2, 0.27, 0.25};
      const QStringList head{"รู", "จากหัว A", "จากหน้า", "ขนาด", "เจาะ"};
      double x = tr.left();
      const double rh = 4.0;
      const int rows = std::max(1, int((tr.height() - rh) / rh) - 1);
      for (int c = 0; c < 5; ++c) {
        d.text({x + 0.8, tr.top() + 3}, head[c], 2.1);
        x += cw[c] * tr.width();
      }
      d.line({tr.left(), tr.top() + rh}, {tr.right(), tr.top() + rh}, Thin);
      for (int i = 0; i < std::min<int>(rows, p.holes.size()); ++i) {
        const Alu::Hole& h = p.holes[i];
        const double fromFace = h.front ? box.center().x() + h.off - box.left() : box.center().y() + h.off - box.top();
        const QStringList cells{QString::number(i + 1), n0(h.at), n0(fromFace), holeText(h),
                                  h.deep > 0 ? (h.face.isEmpty() ? QString("ผนังเดียว") : h.face.section(' ', 0, 0)) + " ผนังเดียว"
                                  : h.front  ? "หน้า-หลัง"
                                             : "ข้าง ทะลุ"};
        x = tr.left();
        for (int c = 0; c < 5; ++c) {
          d.text({x + 0.8, tr.top() + rh * (i + 2) - 0.9}, cells[c], 2);
          x += cw[c] * tr.width();
        }
      }
      if (p.holes.size() > rows) d.text({tr.left(), tr.bottom()}, QString("… และอีก %1 รู").arg(p.holes.size() - rows), 2, 0, 0);
    } else if (tr.width() > 60) {
      d.text({tr.left(), tr.top() + 3}, p.holes.isEmpty() ? "ไม่มีรูเจาะ / ช่องบาก" : "", 2.2);
    }
    d.text({band.left(), band.bottom() + 0.5}, "หมายเหตุ: ขนาดเป็นมิลลิเมตร · ระยะรูวัดจากหัว A และจากหน้าด้านกระจก · L วัดปลายแหลมถึงปลายแหลม · "
                                                "เส้นประ = ขอบที่มองไม่เห็น · เส้นลูกโซ่ = แนวศูนย์ / ชิ้นที่มาชน",
           1.9, 0, 0);
  }

  // ---- the built-in title block
  if (!tb) {
    d.rect(title, Frame);
    const double kg = p.kgm * p.len / 1000;
    const double rh = title.height() / 6;
    for (int i = 1; i < 6; ++i) d.line({title.left(), title.top() + rh * i}, {title.right(), title.top() + rh * i}, TitleLine);
    const double mid = title.left() + title.width() * 0.55;
    d.line({mid, title.top() + rh * 2}, {mid, title.bottom()}, TitleLine);
    auto cell = [&](int row, bool right, const QString& k, const QString& v, double h = 2.6, bool bold = false) {
      const double x = right ? mid + 1.5 : title.left() + 1.5;
      d.text({x, title.top() + rh * row + 2.4}, k, 1.7, 0, 0);
      d.text({x, title.top() + rh * (row + 1) - 1.2}, v, h, 0, 0, 0, bold);
    };
    d.text({title.left() + 2, title.top() + rh - 2.2}, "CUTTING FORM · แบบตัด / เจาะชิ้นงาน", 3.4, 0, 0, 0, true);
    cell(1, false, "งาน", in.job);
    cell(2, false, "ชิ้น (MARK)", p.mark, 3.6, true);
    cell(2, true, "จำนวน", QString("%1 ท่อน").arg(p.qty), 3, true);
    cell(3, false, "หน้าตัด", p.spec);
    cell(3, true, "ยาวตัด", n0(p.len) + " มม.", 3, true);
    cell(4, false, "มุมตัด", QString("หัว A %1° · หัว B %2°").arg(n0(p.angA), n0(p.angB)));
    cell(4, true, "น้ำหนัก", p.kgm > 0 ? QString("%1 กก./ท่อน · รวม %2").arg(QString::number(kg, 'f', 2), QString::number(kg * p.qty, 'f', 1)) : QString("-"));
    cell(5, false, "วันที่ · เขียนโดย", QDate::currentDate().toString("dd/MM/yyyy") + " · ChangCAD");
    cell(5, true, "แผ่นที่", QString("%1 / %2").arg(in.page).arg(in.pages), 3, true);
  }
  Q_UNUSED(INK);
  Q_UNUSED(MUTED);
  return sh;
}

// ---------------------------------------------------------------- on screen / in a PDF
void paint(QPainter& g, const Sheet& s, const QRectF& target) {
  const double k = std::min(target.width() / s.paper.width(), target.height() / s.paper.height());
  g.save();
  g.translate(target.topLeft());
  g.scale(k, k);
  g.fillRect(QRectF(QPointF(0, 0), s.paper), Qt::white);
  g.setRenderHint(QPainter::Antialiasing);
  auto pen = [&](int st) {
    QColor c(0x14, 0x18, 0x1f);
    double w = 0.18;
    QVector<qreal> dash;
    switch (st) {
      case Outline: w = 0.4; break;
      case Hidden: w = 0.22, c = QColor(0x4a, 0x52, 0x5e), dash = {3 / w, 1.4 / w}; break;
      case Centre: w = 0.15, c = QColor(0x2b, 0x6c, 0xb0), dash = {8 / w, 1.2 / w, 1.2 / w, 1.2 / w}; break;
      case Thin: w = 0.15, c = QColor(0x1f, 0x3a, 0x93); break;
      case Phantom: w = 0.22, c = QColor(0x8a, 0x5a, 0x1e), dash = {7 / w, 1.2 / w, 1.2 / w, 1.2 / w, 1.2 / w, 1.2 / w}; break;
      case Frame: w = 0.5; break;
      case HoleLine: w = 0.3, c = QColor(0xc6, 0x28, 0x28); break;
      case TitleLine: w = 0.2; break;
    }
    QPen p(c, w);
    p.setCapStyle(Qt::FlatCap);
    p.setJoinStyle(Qt::RoundJoin);
    if (!dash.isEmpty()) p.setDashPattern(dash);
    return p;
  };
  for (const Ent& e : s.e) {
    switch (e.k) {
      case Ent::Line:
        g.setPen(pen(e.st));
        g.drawLine(e.p[0], e.p[1]);
        break;
      case Ent::Poly: {
        g.setPen(pen(e.st));
        g.setBrush(Qt::NoBrush);
        if (e.closed) g.drawPolygon(QPolygonF(e.p));
        else g.drawPolyline(QPolygonF(e.p));
        break;
      }
      case Ent::Circle:
        g.setPen(pen(e.st));
        g.setBrush(Qt::NoBrush);
        g.drawEllipse(e.p[0], e.r, e.r);
        break;
      case Ent::Solid:
        g.setPen(Qt::NoPen);
        g.setBrush(e.fill);
        g.drawPolygon(QPolygonF(e.p));
        break;
      case Ent::Label: {
        QFont f("IBM Plex Sans Thai");
        f.setPixelSize(std::max(1, int(std::lround(e.h * 1.45 * 20))));
        f.setBold(e.bold);
        const QFontMetricsF fm(f);
        g.save();
        g.translate(e.p[0]);
        g.rotate(-e.rot);
        g.scale(1.0 / 20, 1.0 / 20);  // fonts made 20× and drawn back down: no rounding of small sizes
        g.setFont(f);
        g.setPen(e.st == Thin ? QColor(0x1f, 0x3a, 0x93) : QColor(0x14, 0x18, 0x1f));
        const double w = fm.horizontalAdvance(e.s);
        const double x = e.ha == 0 ? 0 : e.ha == 1 ? -w / 2 : -w;
        const double y = e.va == 0 ? 0 : e.va == 1 ? fm.capHeight() / 2 : fm.ascent() * 0.82;
        g.drawText(QPointF(x, y), e.s);
        g.restore();
        break;
      }
    }
  }
  g.restore();
}

// ---------------------------------------------------------------- as a DXF (R12, mm, every sheet side by side)
bool saveDxf(const QVector<Sheet>& sheets, const QString& path, QString* err) {
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) {
    if (err) *err = file.errorString();
    return false;
  }
  QString out;
  QTextStream o(&out);
  auto num = [](double v) {
    QString s = QString::number(v, 'f', 4);
    while (s.endsWith('0')) s.chop(1);
    if (s.endsWith('.')) s.chop(1);
    return s == "-0" ? QString("0") : s;
  };
  auto g = [&](int c, const QString& v) { o << c << "\r\n" << v << "\r\n"; };
  // text: ASCII as it is, the rest as \U+XXXX (read by AutoCAD and most CAD programs)
  auto enc = [](const QString& s) {
    QString r;
    for (QChar c : s) r += c.unicode() < 128 ? QString(c) : QString("\\U+%1").arg(c.unicode(), 4, 16, QChar('0')).toUpper().replace("\\U+", "\\U+");
    return r;
  };
  const QStringList layers{"OUTLINE", "HIDDEN", "CENTER", "DIM", "BUTT", "FRAME", "HOLE", "TITLE"};
  const int colors[8] = {7, 8, 4, 5, 30, 7, 1, 7};
  const QStringList ltypes{"CONTINUOUS", "HIDDEN", "CENTER", "CONTINUOUS", "PHANTOM", "CONTINUOUS", "CONTINUOUS", "CONTINUOUS"};
  auto layerOf = [&](int st) {
    switch (st) {
      case Outline: return 0;
      case Hidden: return 1;
      case Centre: return 2;
      case Thin: return 3;
      case Phantom: return 4;
      case Frame: return 5;
      case HoleLine: return 6;
      default: return 7;
    }
  };
  g(0, "SECTION"), g(2, "HEADER"), g(9, "$ACADVER"), g(1, "AC1009"), g(9, "$INSUNITS"), g(70, "4"), g(9, "$LTSCALE"), g(40, "1"), g(0, "ENDSEC");
  g(0, "SECTION"), g(2, "TABLES");
  g(0, "TABLE"), g(2, "LTYPE"), g(70, "4");
  g(0, "LTYPE"), g(2, "CONTINUOUS"), g(70, "0"), g(3, "Solid line"), g(72, "65"), g(73, "0"), g(40, "0");
  auto lt = [&](const QString& name, const QString& desc, const QVector<double>& pat) {
    double tot = 0;
    for (double v : pat) tot += std::abs(v);
    g(0, "LTYPE"), g(2, name), g(70, "0"), g(3, desc), g(72, "65"), g(73, QString::number(pat.size())), g(40, num(tot));
    for (double v : pat) g(49, num(v));
  };
  lt("HIDDEN", "Hidden __ __ __", {3, -1.4});
  lt("CENTER", "Center ____ _ ____", {8, -1.2, 1.2, -1.2});
  lt("PHANTOM", "Phantom ____ _ _ ____", {7, -1.2, 1.2, -1.2, 1.2, -1.2});
  g(0, "ENDTAB");
  g(0, "TABLE"), g(2, "LAYER"), g(70, QString::number(layers.size() + 1));
  g(0, "LAYER"), g(2, "0"), g(70, "0"), g(62, "7"), g(6, "CONTINUOUS");
  for (int i = 0; i < layers.size(); ++i) g(0, "LAYER"), g(2, layers[i]), g(70, "0"), g(62, QString::number(colors[i])), g(6, ltypes[i]);
  g(0, "ENDTAB"), g(0, "ENDSEC");
  g(0, "SECTION"), g(2, "ENTITIES");
  double ox = 0;
  for (const Sheet& s : sheets) {
    const double H = s.paper.height();
    auto X = [&](QPointF p) { return num(ox + p.x()); };
    auto Y = [&](QPointF p) { return num(H - p.y()); };
    for (const Ent& e : s.e) {
      const QString L = layers[layerOf(e.st)];
      switch (e.k) {
        case Ent::Line:
          g(0, "LINE"), g(8, L), g(10, X(e.p[0])), g(20, Y(e.p[0])), g(30, "0"), g(11, X(e.p[1])), g(21, Y(e.p[1])), g(31, "0");
          break;
        case Ent::Poly:
          g(0, "POLYLINE"), g(8, L), g(66, "1"), g(10, "0"), g(20, "0"), g(30, "0"), g(70, e.closed ? "1" : "0");
          for (const QPointF& p : e.p) g(0, "VERTEX"), g(8, L), g(10, X(p)), g(20, Y(p)), g(30, "0");
          g(0, "SEQEND"), g(8, L);
          break;
        case Ent::Circle:
          g(0, "CIRCLE"), g(8, L), g(10, X(e.p[0])), g(20, Y(e.p[0])), g(30, "0"), g(40, num(e.r));
          break;
        case Ent::Solid:
          if (e.p.size() == 3 || e.p.size() == 4) {
            // arrowheads (filled); the light fills of sections are left out
            if (e.fill.lightness() > 200) break;
            const QPointF a = e.p[0], b = e.p[1], c = e.p[2], dd = e.p.size() == 4 ? e.p[3] : e.p[2];
            g(0, "SOLID"), g(8, L), g(10, X(a)), g(20, Y(a)), g(30, "0"), g(11, X(b)), g(21, Y(b)), g(31, "0"), g(12, X(dd)), g(22, Y(dd)),
                g(32, "0"), g(13, X(c)), g(23, Y(c)), g(33, "0");
          }
          break;
        case Ent::Label: {
          const int ha = e.ha, va = e.va == 0 ? 0 : e.va == 1 ? 2 : 3;
          g(0, "TEXT"), g(8, L), g(10, X(e.p[0])), g(20, Y(e.p[0])), g(30, "0"), g(40, num(e.h)), g(1, enc(e.s));
          if (std::abs(e.rot) > 1e-6) g(50, num(e.rot));
          if (ha || va) g(72, QString::number(ha)), g(73, QString::number(va)), g(11, X(e.p[0])), g(21, Y(e.p[0])), g(31, "0");
          break;
        }
      }
    }
    ox += s.paper.width() + 30;
  }
  g(0, "ENDSEC"), g(0, "EOF");
  o.flush();
  file.write(out.toLatin1());
  if (!file.commit()) {
    if (err) *err = file.errorString();
    return false;
  }
  return true;
}

}  // namespace FabSheet
