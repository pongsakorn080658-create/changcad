// ChangCAD - DXF plans: reading, layers, snapping.
#include "Plan.h"

#include <QLineF>
#include <QMap>
#include <QRegularExpression>
#include <QSet>
#include <QTransform>

#include <algorithm>
#include <cmath>
#include <functional>

namespace {

// ---------------------------------------------------------------- raw DXF
struct Ent {
  QByteArray type;
  QVector<QPair<int, QByteArray>> g;
  double num(int code, double def = 0) const {
    for (const auto& p : g)
      if (p.first == code) {
        bool ok;
        double v = p.second.trimmed().toDouble(&ok);
        return ok ? v : def;
      }
    return def;
  }
  bool has(int code) const {
    for (const auto& p : g) if (p.first == code) return true;
    return false;
  }
  QByteArray raw(int code) const {
    for (const auto& p : g) if (p.first == code) return p.second;
    return QByteArray();
  }
};

struct Block {
  QPointF base;
  QVector<Ent> ents;
};

// DXF text: UTF-8 from AutoCAD 2007, otherwise the drawing's code page (Thai = ANSI_874)
struct Decoder {
  bool utf8 = true;
  QString operator()(const QByteArray& b) const {
    QString s;
    if (utf8) {
      s = QString::fromUtf8(b);
    } else {
      s.reserve(b.size());
      for (unsigned char c : b) {
        if (c >= 0xA1 && c <= 0xFB) s.append(QChar(0x0E00 + (c - 0xA0)));
        else if (c < 0x80) s.append(QChar(c));
        else s.append(QChar(c));
      }
    }
    // \U+0E01 escapes
    static const QRegularExpression esc("\\\\U\\+([0-9A-Fa-f]{4})");
    if (s.contains("\\U+") || s.contains("\\u+")) {
      QString out;
      int last = 0;
      auto it = esc.globalMatch(s);
      while (it.hasNext()) {
        auto m = it.next();
        out += s.mid(last, m.capturedStart() - last);
        out += QChar(m.captured(1).toUShort(nullptr, 16));
        last = m.capturedEnd();
      }
      out += s.mid(last);
      s = out;
    }
    return s.trimmed();
  }
};

QString cleanText(QString s, bool mtext) {
  s.replace("%%c", "Ø", Qt::CaseInsensitive);
  s.replace("%%d", "°", Qt::CaseInsensitive);
  s.replace("%%p", "±", Qt::CaseInsensitive);
  s.replace("%%u", "", Qt::CaseInsensitive);
  s.replace("%%o", "", Qt::CaseInsensitive);
  if (!mtext) return s;
  QString o;
  for (int i = 0; i < s.size(); ++i) {
    QChar c = s[i];
    if (c == '{' || c == '}') continue;
    if (c == '\\' && i + 1 < s.size()) {
      QChar k = s[i + 1];
      if (k == 'P' || k == 'p') { o += ' '; ++i; continue; }
      if (k == '~') { o += ' '; ++i; continue; }
      if (k == '\\' || k == '{' || k == '}') { o += k; ++i; continue; }
      if (k == 'S') {  // stacked fraction a^b; -> a/b
        int e = s.indexOf(';', i);
        if (e < 0) e = s.size();
        QString f = s.mid(i + 2, e - i - 2);
        f.replace('^', '/').replace('#', '/');
        o += f;
        i = e;
        continue;
      }
      if (QString("LlOoKk").contains(k)) { ++i; continue; }
      // \f...; \H...; \W...; \C...; \A...; \Q...; \T...;
      int e = s.indexOf(';', i);
      if (e < 0) break;
      i = e;
      continue;
    }
    o += c;
  }
  return o.simplified();
}

double norm(double a) {
  while (a < 0) a += 2 * M_PI;
  while (a >= 2 * M_PI) a -= 2 * M_PI;
  return a;
}

Seg mkLine(QPointF a, QPointF b) {
  Seg s;
  s.t = 'L';
  s.a[0] = a.x();
  s.a[1] = a.y();
  s.a[2] = b.x();
  s.a[3] = b.y();
  return s;
}
Seg mkArc(QPointF c, double r, double a0, double a1) {
  Seg s;
  s.t = 'A';
  a0 = norm(a0);
  a1 = norm(a1);
  while (a1 <= a0 + 1e-12) a1 += 2 * M_PI;
  s.a[0] = c.x();
  s.a[1] = c.y();
  s.a[2] = std::abs(r);
  s.a[3] = a0;
  s.a[4] = a1;
  return s;
}

// one entity's look, after BYLAYER / BYBLOCK are resolved
struct Ctx {
  QTransform T;          // block -> drawing
  QString layer = "0";   // layer of the INSERT (for entities on layer 0)
  QColor color;          // colour of the INSERT (for BYBLOCK), invalid = by layer
  QString ltype;         // line type of the INSERT (for BYBLOCK)
  int depth = 0;
};

class Reader {
public:
  PlanData& out;
  Decoder dec;
  double unit = 1;
  QMap<QString, int> layerIdx;
  QMap<QString, QString> layerLtype;
  QHash<QByteArray, Block> blocks;
  QMap<QString, int> ltypeKind;

  explicit Reader(PlanData& o) : out(o) {}

  static int ltypeOf(const QString& name) {
    QString n = name.toUpper();
    if (n.isEmpty() || n == "CONTINUOUS" || n == "BYLAYER" || n == "BYBLOCK") return 0;
    if (n.contains("CENTER") || n.contains("CENTRE") || n.contains("DASHDOT") || n.contains("PHANTOM") || n.contains("ISO04") ||
        n.contains("ISO08") || n.contains("ISO10") || n.contains("CHAIN") || n.contains("GRID") || n.contains("AXIS"))
      return 3;
    if (n.contains("DOT") || n.contains("ISO07")) return 2;
    if (n.contains("DASH") || n.contains("HIDDEN") || n.contains("ISO02") || n.contains("ISO03") || n.contains("ACAD_ISO")) return 1;
    return 0;
  }

  int layer(const QString& name) {
    QString n = name.isEmpty() ? QString("0") : name;
    auto it = layerIdx.find(n.toUpper());
    if (it != layerIdx.end()) return it.value();
    PlanLayer L;
    L.name = n;
    L.color = QColor(Qt::black);
    out.layers.push_back(L);
    int i = out.layers.size() - 1;
    layerIdx[n.toUpper()] = i;
    return i;
  }

  QVector<Seg>* target(const Ent& e, const Ctx& c, int* layerOut) {
    QString ln = dec(e.raw(8));
    if (ln.isEmpty() || ln == "0") ln = c.depth > 0 ? c.layer : QString("0");
    int li = layer(ln);
    PlanLayer& L = out.layers[li];
    QColor col = L.color;
    if (e.has(420)) {
      int v = int(e.num(420));
      col = QColor((v >> 16) & 255, (v >> 8) & 255, v & 255);
    } else if (e.has(62)) {
      int ci = int(e.num(62));
      if (ci == 0) col = c.color.isValid() ? c.color : L.color;  // BYBLOCK
      else if (ci > 0 && ci < 256) col = Plan::aci(ci);
    } else if (c.depth > 0 && (dec(e.raw(8)).isEmpty() || dec(e.raw(8)) == "0") && c.color.isValid()) {
      col = c.color;
    }
    int lt = L.ltype;
    if (e.has(6)) {
      QString n = dec(e.raw(6)).toUpper();
      if (n == "BYBLOCK") lt = ltypeOf(c.ltype);
      else if (n != "BYLAYER") lt = ltypeOf(n);
    }
    for (PlanGroup& g : L.groups)
      if (g.color == col && g.ltype == lt) {
        if (layerOut) *layerOut = li;
        ++L.count;
        return &g.segs;
      }
    PlanGroup g;
    g.color = col;
    g.ltype = lt;
    L.groups.push_back(g);
    ++L.count;
    if (layerOut) *layerOut = li;
    return &L.groups.last().segs;
  }

  // ---- transforms
  static bool conformal(const QTransform& T, double* scale) {
    double a = T.m11(), b = T.m12(), c = T.m21(), d = T.m22();
    double s1 = std::hypot(a, b), s2 = std::hypot(c, d);
    if (s1 < 1e-12) return false;
    *scale = s1;
    return std::abs(s1 - s2) < 1e-6 * s1 && std::abs(a * c + b * d) < 1e-6 * s1 * s1;
  }
  QPointF P(const QTransform& T, QPointF p) const { return T.map(p) * unit; }

  void addLine(QVector<Seg>* t, const QTransform& T, QPointF a, QPointF b) {
    QPointF p = P(T, a), q = P(T, b);
    if (QLineF(p, q).length() < 1e-9) return;
    t->push_back(mkLine(p, q));
  }
  void addArc(QVector<Seg>* t, const QTransform& T, QPointF c, double r, double a0, double a1, QVector<Seg>* loop = nullptr) {
    if (r <= 0) return;
    while (a1 <= a0) a1 += 2 * M_PI;
    double s;
    if (conformal(T, &s)) {
      double th = std::atan2(T.m12(), T.m11());
      bool mirror = T.determinant() < 0;
      Seg g = mirror ? mkArc(P(T, c), r * s * unit, th - a1, th - a0) : mkArc(P(T, c), r * s * unit, a0 + th, a1 + th);
      if (a1 - a0 >= 2 * M_PI - 1e-9) {
        g.a[3] = 0;
        g.a[4] = 2 * M_PI;
      }
      t->push_back(g);
      if (loop) loop->push_back(g);
      return;
    }
    int n = std::max(8, int((a1 - a0) / (M_PI / 24)));
    QPointF prev = c + r * QPointF(std::cos(a0), std::sin(a0));
    for (int k = 1; k <= n; ++k) {
      double a = a0 + (a1 - a0) * k / n;
      QPointF q = c + r * QPointF(std::cos(a), std::sin(a));
      Seg g = mkLine(P(T, prev), P(T, q));
      t->push_back(g);
      if (loop) loop->push_back(g);
      prev = q;
    }
  }
  struct V {
    double x, y, b;
  };
  void addPoly(QVector<Seg>* t, const QTransform& T, const QVector<V>& vs, bool closed, int li) {
    if (vs.size() < 2) return;
    QVector<Seg> loop;
    int n = closed ? vs.size() : vs.size() - 1;
    for (int i = 0; i < n; ++i) {
      const V& a = vs[i];
      const V& b = vs[(i + 1) % vs.size()];
      QPointF p(a.x, a.y), q(b.x, b.y);
      if (QLineF(p, q).length() < 1e-12) continue;
      if (std::abs(a.b) < 1e-12) {
        Seg g = mkLine(P(T, p), P(T, q));
        t->push_back(g);
        loop.push_back(g);
      } else {
        double th = 4 * std::atan(a.b), dx = q.x() - p.x(), dy = q.y() - p.y(), cl = std::hypot(dx, dy);
        double r = cl / (2 * std::sin(th / 2)), h = r * std::cos(th / 2);
        QPointF c((p.x() + q.x()) / 2 - dy / cl * h, (p.y() + q.y()) / 2 + dx / cl * h);
        double ap = std::atan2(p.y() - c.y(), p.x() - c.x()), aq = std::atan2(q.y() - c.y(), q.x() - c.x());
        if (a.b > 0) addArc(t, T, c, r, ap, aq, &loop);
        else addArc(t, T, c, r, aq, ap, &loop);
      }
    }
    if (closed && loop.size() >= 2) {
      out.closed.push_back(loop);
      out.closedLayer.push_back(li);
    }
  }

  // ---- one entity
  void entity(const Ent& e, const Ctx& c) {
    if (int(e.num(67)) == 1) return;  // paper space
    const QByteArray& t = e.type;
    // object coordinate system pointing down: the entity is drawn mirrored
    QTransform T = c.T;
    if (e.num(230, 1) < 0 && t != "LINE") T = QTransform(-1, 0, 0, 1, 0, 0) * c.T;
    ++out.entities;
    int li = 0;
    if (t == "LINE") {
      addLine(target(e, c, &li), c.T, {e.num(10), e.num(20)}, {e.num(11), e.num(21)});
    } else if (t == "ARC") {
      addArc(target(e, c, &li), T, {e.num(10), e.num(20)}, e.num(40), e.num(50) * M_PI / 180, e.num(51) * M_PI / 180);
    } else if (t == "CIRCLE") {
      QVector<Seg> loop;
      addArc(target(e, c, &li), T, {e.num(10), e.num(20)}, e.num(40), 0, 2 * M_PI, &loop);
      if (!loop.isEmpty()) {
        out.closed.push_back(loop);
        out.closedLayer.push_back(li);
      }
    } else if (t == "LWPOLYLINE") {
      QVector<V> vs;
      for (auto& g : e.g) {
        if (g.first == 10) vs.push_back({g.second.trimmed().toDouble(), 0, 0});
        else if (g.first == 20 && !vs.isEmpty()) vs.last().y = g.second.trimmed().toDouble();
        else if (g.first == 42 && !vs.isEmpty()) vs.last().b = g.second.trimmed().toDouble();
      }
      QVector<Seg>* tg = target(e, c, &li);
      addPoly(tg, T, vs, (int(e.num(70)) & 1) == 1, li);
    } else if (t == "ELLIPSE") {
      double cx = e.num(10), cy = e.num(20), mx = e.num(11), my = e.num(21), ra = e.num(40, 1);
      double s0 = e.num(41, 0), s1 = e.num(42, 2 * M_PI);
      while (s1 <= s0) s1 += 2 * M_PI;
      int n = std::max(12, int((s1 - s0) / (2 * M_PI) * 72));
      QVector<V> vs;
      for (int k = 0; k <= n; ++k) {
        double a = s0 + (s1 - s0) * k / n;
        vs.push_back({cx + mx * std::cos(a) - my * ra * std::sin(a), cy + my * std::cos(a) + mx * ra * std::sin(a), 0});
      }
      bool full = std::abs(s1 - s0 - 2 * M_PI) < 1e-6;
      if (full) vs.pop_back();
      addPoly(target(e, c, &li), c.T, vs, full, li);
    } else if (t == "SPLINE") {
      int deg = int(e.num(71, 3));
      QVector<double> knots;
      QVector<QPointF> ctrl, fit;
      for (auto& g : e.g) {
        if (g.first == 40) knots.push_back(g.second.trimmed().toDouble());
        else if (g.first == 10) ctrl.push_back({g.second.trimmed().toDouble(), 0});
        else if (g.first == 20 && !ctrl.isEmpty()) ctrl.last().setY(g.second.trimmed().toDouble());
        else if (g.first == 11) fit.push_back({g.second.trimmed().toDouble(), 0});
        else if (g.first == 21 && !fit.isEmpty()) fit.last().setY(g.second.trimmed().toDouble());
      }
      QVector<V> vs;
      if (ctrl.size() >= 2 && knots.size() >= ctrl.size() + deg + 1) {
        auto deboor = [&](double u) {
          int n = ctrl.size() - 1, s = deg;
          while (s < n && u >= knots[s + 1]) ++s;
          QVector<QPointF> d;
          for (int j = 0; j <= deg; ++j) d.push_back(ctrl[std::clamp(j + s - deg, 0, n)]);
          for (int r = 1; r <= deg; ++r)
            for (int j = deg; j >= r; --j) {
              int i = j + s - deg;
              double den = knots[i + deg - r + 1] - knots[i];
              double a = den != 0 ? (u - knots[i]) / den : 0;
              d[j] = d[j - 1] * (1 - a) + d[j] * a;
            }
          return d[deg];
        };
        double u0 = knots[deg], u1 = knots[ctrl.size()];
        int n = std::max(16, int(ctrl.size()) * 8);
        for (int k = 0; k <= n; ++k) {
          QPointF q = deboor(u0 + (u1 - u0) * k / n);
          vs.push_back({q.x(), q.y(), 0});
        }
      } else if (fit.size() >= 2) {
        for (const QPointF& q : fit) vs.push_back({q.x(), q.y(), 0});
      } else {
        out.skipped++;
        return;
      }
      bool closed = (int(e.num(70)) & 1) != 0;
      if (closed && vs.size() > 2) vs.pop_back();
      addPoly(target(e, c, &li), c.T, vs, closed, li);
    } else if (t == "SOLID" || t == "TRACE" || t == "3DFACE") {
      QVector<V> vs{{e.num(10), e.num(20), 0}, {e.num(11), e.num(21), 0}};
      if (t == "3DFACE") vs += {{e.num(12), e.num(22), 0}, {e.num(13), e.num(23), 0}};
      else vs += {{e.num(13), e.num(23), 0}, {e.num(12), e.num(22), 0}};
      addPoly(target(e, c, &li), t == "3DFACE" ? c.T : T, vs, true, li);
    } else if (t == "TEXT" || t == "ATTRIB" || t == "MTEXT") {
      if (t == "ATTRIB" && (int(e.num(70)) & 1)) return;  // invisible attribute
      QString s;
      if (t == "MTEXT") {
        QByteArray all;
        for (auto& g : e.g) if (g.first == 3) all += g.second;
        all += e.raw(1);
        s = cleanText(dec(all), true);
      } else {
        s = cleanText(dec(e.raw(1)), false);
      }
      if (s.isEmpty()) return;
      QPointF p(e.num(10), e.num(20));
      int h72 = int(e.num(72)), v73 = int(e.num(t == "ATTRIB" ? 74 : 73));
      if (t != "MTEXT" && (h72 != 0 || v73 != 0) && e.has(11)) p = QPointF(e.num(11), e.num(21));
      double rot = e.num(50) * M_PI / 180;
      if (t == "MTEXT" && e.has(11)) rot = std::atan2(e.num(21), e.num(11));
      double s0;
      QTransform TT = t == "MTEXT" ? c.T : T;
      if (!conformal(TT, &s0)) s0 = std::sqrt(std::abs(TT.determinant()));
      PlanText pt;
      pt.p = P(TT, p);
      pt.h = std::max(1e-3, e.num(40, 2.5)) * s0 * unit;
      pt.rot = rot + std::atan2(TT.m12(), TT.m11());
      pt.s = s;
      QString ln = dec(e.raw(8));
      if (ln.isEmpty() || ln == "0") ln = c.depth > 0 ? c.layer : QString("0");
      out.layers[layer(ln)].texts.push_back(pt);
      out.texts++;
    } else if (t == "INSERT" || t == "DIMENSION") {
      QByteArray name = e.raw(2).trimmed();
      auto it = blocks.find(name);
      if (it == blocks.end() || c.depth > 8) {
        out.skipped++;
        return;
      }
      Ctx k = c;
      k.depth = c.depth + 1;
      QString ln = dec(e.raw(8));
      if (ln.isEmpty() || ln == "0") ln = c.depth > 0 ? c.layer : QString("0");
      k.layer = ln;
      if (e.has(62)) {
        int ci = int(e.num(62));
        if (ci > 0 && ci < 256) k.color = Plan::aci(ci);
        else if (ci == 256) k.color = out.layers[layer(ln)].color;
      } else {
        k.color = out.layers[layer(ln)].color;
      }
      k.ltype = e.has(6) ? dec(e.raw(6)) : layerLtype.value(ln.toUpper());
      if (t == "DIMENSION") {
        // dimension blocks are drawn where they are
        for (const Ent& be : it->ents) entity(be, k);
        return;
      }
      double sx = e.num(41, 1), sy = e.num(42, 1), rot = e.num(50) * M_PI / 180;
      int cols = std::max(1, int(e.num(70, 1))), rows = std::max(1, int(e.num(71, 1)));
      double dc = e.num(44), dr = e.num(45);
      QPointF base = it->base;
      for (int ci = 0; ci < cols && ci < 100; ++ci)
        for (int ri = 0; ri < rows && ri < 100; ++ri) {
          QTransform B;
          B.translate(-base.x(), -base.y());
          QTransform S(sx, 0, 0, sy, 0, 0);
          QTransform R;
          R.rotateRadians(rot);
          QTransform M;
          M.translate(e.num(10) + std::cos(rot) * ci * dc - std::sin(rot) * ri * dr, e.num(20) + std::sin(rot) * ci * dc + std::cos(rot) * ri * dr);
          QTransform local = B * S * R * M;  // QTransform: p * A * B applies A first
          if (e.num(230, 1) < 0) local = local * QTransform(-1, 0, 0, 1, 0, 0);
          k.T = local * c.T;
          for (const Ent& be : it->ents) entity(be, k);
        }
    } else if (t == "POINT" || t == "HATCH" || t == "VIEWPORT" || t == "ATTDEF" || t == "SEQEND" || t == "VERTEX") {
      // fills, attribute templates and points are not lines to work on
      if (t == "HATCH") out.skipped++;
    } else {
      out.skipped++;
    }
  }

  // old style POLYLINE + VERTEX ... SEQEND into one LWPOLYLINE-like entity
  static QVector<Ent> joinPolylines(const QVector<Ent>& in) {
    QVector<Ent> outv;
    for (int i = 0; i < in.size(); ++i) {
      const Ent& e = in[i];
      if (e.type == "POLYLINE") {
        int fl = int(e.num(70));
        Ent lw;
        lw.type = (fl & (16 | 64)) ? QByteArray("SKIP") : QByteArray("LWPOLYLINE");
        for (auto& g : e.g)
          if (g.first == 8 || g.first == 62 || g.first == 6 || g.first == 67 || g.first == 230 || g.first == 420) lw.g.push_back(g);
        lw.g.push_back({70, QByteArray::number(fl & 1)});
        int j = i + 1;
        for (; j < in.size() && in[j].type == "VERTEX"; ++j) {
          lw.g.push_back({10, QByteArray::number(in[j].num(10), 'g', 17)});
          lw.g.push_back({20, QByteArray::number(in[j].num(20), 'g', 17)});
          lw.g.push_back({42, QByteArray::number(in[j].num(42), 'g', 17)});
        }
        if (j < in.size() && in[j].type == "SEQEND") ++j;
        i = j - 1;
        outv.push_back(lw);
      } else if (e.type == "INSERT" && int(e.num(66)) == 1) {
        outv.push_back(e);
        // attributes follow the insert (already in drawing coordinates)
        int j = i + 1;
        for (; j < in.size() && in[j].type == "ATTRIB"; ++j) outv.push_back(in[j]);
        if (j < in.size() && in[j].type == "SEQEND") ++j;
        i = j - 1;
      } else {
        outv.push_back(e);
      }
    }
    return outv;
  }
};

}  // namespace

// ---------------------------------------------------------------- public helpers
QColor Plan::aci(int i) {
  static const int base[10][3] = {{0, 0, 0},     {255, 0, 0},   {255, 255, 0},   {0, 255, 0},     {0, 255, 255},
                                  {0, 0, 255},   {255, 0, 255}, {255, 255, 255}, {128, 128, 128}, {192, 192, 192}};
  if (i >= 0 && i <= 9) return QColor(base[i][0], base[i][1], base[i][2]);
  if (i >= 250 && i <= 255) {
    static const int g[6] = {51, 80, 105, 130, 190, 255};
    return QColor(g[i - 250], g[i - 250], g[i - 250]);
  }
  if (i < 10 || i > 249) return QColor(Qt::black);
  int hueIdx = i / 10 - 1, k = i % 10;
  static const double V[5] = {1.0, 0.8, 0.6, 0.5, 0.3};
  QColor c;
  c.setHsvF(hueIdx * 15.0 / 360.0, (k % 2) ? 0.5 : 1.0, V[k / 2]);
  return c;
}

QPointF Plan::segStart(const Seg& s) {
  if (s.t == 'L') return {s.a[0], s.a[1]};
  return {s.a[0] + s.a[2] * std::cos(s.a[3]), s.a[1] + s.a[2] * std::sin(s.a[3])};
}
QPointF Plan::segEnd(const Seg& s) {
  if (s.t == 'L') return {s.a[2], s.a[3]};
  return {s.a[0] + s.a[2] * std::cos(s.a[4]), s.a[1] + s.a[2] * std::sin(s.a[4])};
}

QVector<QPointF> Plan::loopPoints(const QVector<Seg>& loop, double step) {
  // pieces may run either way round (lines chained from a drawing): put them head to tail
  QVector<QPointF> p;
  for (int i = 0; i < loop.size(); ++i) {
    const Seg& s = loop[i];
    QVector<QPointF> q;
    if (s.t == 'L') {
      q = {QPointF(s.a[0], s.a[1]), QPointF(s.a[2], s.a[3])};
    } else {
      int n = std::max(2, int((s.a[4] - s.a[3]) / step));
      for (int k = 0; k <= n; ++k) {
        double a = s.a[3] + (s.a[4] - s.a[3]) * k / n;
        q.push_back({s.a[0] + s.a[2] * std::cos(a), s.a[1] + s.a[2] * std::sin(a)});
      }
    }
    if (i == 1 && !p.isEmpty()) {
      double dEnd = std::min(QLineF(p.last(), q.first()).length(), QLineF(p.last(), q.last()).length());
      double dStart = std::min(QLineF(p.first(), q.first()).length(), QLineF(p.first(), q.last()).length());
      if (dStart < dEnd) std::reverse(p.begin(), p.end());
    }
    if (!p.isEmpty() && QLineF(p.last(), q.first()).length() > QLineF(p.last(), q.last()).length()) std::reverse(q.begin(), q.end());
    for (const QPointF& pt : q)
      if (p.isEmpty() || QLineF(p.last(), pt).length() > 1e-9) p.push_back(pt);
  }
  if (p.size() > 1 && QLineF(p.first(), p.last()).length() < 1e-6) p.pop_back();
  return p;
}

double Plan::loopArea(const QVector<Seg>& loop) {
  QVector<QPointF> p = loopPoints(loop);
  double a = 0;
  for (int i = 0; i < p.size(); ++i) {
    const QPointF& u = p[i];
    const QPointF& v = p[(i + 1) % p.size()];
    a += u.x() * v.y() - v.x() * u.y();
  }
  return std::abs(a) / 2;
}

bool Plan::insideLoop(const QVector<Seg>& loop, const QPointF& q) {
  QVector<QPointF> p = loopPoints(loop);
  bool in = false;
  for (int i = 0, j = p.size() - 1; i < p.size(); j = i++) {
    if (((p[i].y() > q.y()) != (p[j].y() > q.y())) &&
        (q.x() < (p[j].x() - p[i].x()) * (q.y() - p[i].y()) / (p[j].y() - p[i].y()) + p[i].x()))
      in = !in;
  }
  return in;
}

double Plan::fileUnit(const QByteArray& raw) {
  int i = raw.indexOf("$INSUNITS");
  if (i < 0) return 0;
  QList<QByteArray> L = raw.mid(i, 200).split('\n');
  if (L.size() < 3) return 0;
  int u = L[2].trimmed().toInt();
  static const QMap<int, double> U{{1, 25.4}, {2, 304.8}, {4, 1}, {5, 10}, {6, 1000}, {8, 2.54e-5}, {9, 0.0254}, {10, 914.4}, {14, 100}};
  return U.value(u, 0);
}

bool Plan::parse(const QByteArray& raw, double mmPerUnit, PlanData& out, QString* err) {
  out = PlanData();
  if (raw.startsWith("AutoCAD Binary DXF")) {
    if (err) *err = "ไฟล์นี้เป็น DXF แบบ Binary ให้บันทึกเป็น DXF แบบ ASCII";
    return false;
  }
  QList<QByteArray> L = raw.split('\n');
  QVector<QPair<int, QByteArray>> pr;
  pr.reserve(L.size() / 2 + 1);
  for (int i = 0; i + 1 < L.size(); i += 2) {
    QByteArray c = L[i].trimmed();
    QByteArray v = L[i + 1];
    if (v.endsWith('\r')) v.chop(1);
    bool ok;
    int code = c.toInt(&ok);
    if (!ok) {
      if (err) *err = "อ่านไฟล์ DXF ไม่ได้ (รูปแบบไม่ถูกต้อง)";
      return false;
    }
    pr.push_back({code, v});
  }
  Reader rd(out);
  rd.unit = mmPerUnit > 0 ? mmPerUnit : 1;
  // header: version and code page
  QByteArray ver, cp;
  for (int i = 0; i + 1 < pr.size() && i < 4000; ++i) {
    if (pr[i].first == 9 && pr[i].second.trimmed() == "$ACADVER") ver = pr[i + 1].second.trimmed();
    if (pr[i].first == 9 && pr[i].second.trimmed() == "$DWGCODEPAGE") cp = pr[i + 1].second.trimmed().toUpper();
    if (pr[i].first == 0 && pr[i].second.trimmed() == "ENDSEC" && !ver.isEmpty()) break;
  }
  bool newer = ver.size() >= 6 && ver.mid(2).toInt() >= 1021;
  rd.dec.utf8 = newer || cp.isEmpty() || cp.contains("UTF") || !QString(cp).contains("874");
  if (!newer && cp.contains("874")) rd.dec.utf8 = false;

  // split into sections and entities
  QVector<Ent> ents;
  QByteArray section;
  QByteArray curBlock;
  bool inBlock = false;
  Block blk;
  QVector<Ent> layerRecs;
  Ent* cur = nullptr;
  QVector<Ent> blockEnts;
  for (int i = 0; i < pr.size(); ++i) {
    const auto& p = pr[i];
    if (p.first == 0) {
      QByteArray t = p.second.trimmed();
      if (t == "SECTION") {
        if (i + 1 < pr.size()) section = pr[i + 1].second.trimmed();
        cur = nullptr;
        continue;
      }
      if (t == "ENDSEC") {
        section.clear();
        cur = nullptr;
        continue;
      }
      if (section == "TABLES") {
        if (t == "LAYER") {
          layerRecs.push_back(Ent{t, {}});
          cur = &layerRecs.last();
        } else {
          cur = nullptr;
        }
        continue;
      }
      if (section == "BLOCKS") {
        if (t == "BLOCK") {
          inBlock = true;
          blockEnts.clear();
          Ent b{t, {}};
          int j = i + 1;
          for (; j < pr.size() && pr[j].first != 0; ++j) b.g.push_back(pr[j]);
          curBlock = b.raw(2).trimmed();
          blk = Block();
          blk.base = QPointF(b.num(10), b.num(20));
          i = j - 1;
          cur = nullptr;
          continue;
        }
        if (t == "ENDBLK") {
          if (inBlock && !curBlock.isEmpty() && !curBlock.toUpper().startsWith("*PAPER_SPACE")) {
            blk.ents = Reader::joinPolylines(blockEnts);
            rd.blocks.insert(curBlock, blk);
          }
          inBlock = false;
          cur = nullptr;
          continue;
        }
        if (inBlock) {
          blockEnts.push_back(Ent{t, {}});
          cur = &blockEnts.last();
        }
        continue;
      }
      if (section == "ENTITIES") {
        ents.push_back(Ent{t, {}});
        cur = &ents.last();
        continue;
      }
      cur = nullptr;
      continue;
    }
    if (cur) cur->g.push_back(p);
  }
  // layers: colour, line type, on/off
  for (const Ent& e : layerRecs) {
    QString n = rd.dec(e.raw(2));
    if (n.isEmpty()) continue;
    int li = rd.layer(n);
    PlanLayer& Ly = out.layers[li];
    int ci = int(e.num(62, 7));
    Ly.off = ci < 0 || (int(e.num(70)) & 1);
    if (e.has(420)) {
      int v = int(e.num(420));
      Ly.color = QColor((v >> 16) & 255, (v >> 8) & 255, v & 255);
    } else {
      Ly.color = Plan::aci(std::abs(ci));
    }
    QString lt = rd.dec(e.raw(6));
    Ly.ltype = Reader::ltypeOf(lt);
    rd.layerLtype[n.toUpper()] = lt;
  }
  ents = Reader::joinPolylines(ents);
  Ctx c;
  for (const Ent& e : ents) {
    try {
      rd.entity(e, c);
    } catch (...) {
      out.skipped++;
    }
  }
  // drop empty layers
  for (int i = out.layers.size() - 1; i >= 0; --i) {
    const PlanLayer& Ly = out.layers[i];
    int n = Ly.texts.size();
    for (const PlanGroup& g : Ly.groups) n += g.segs.size();
    if (n == 0) {
      out.layers.remove(i);
      for (int& k : out.closedLayer)
        if (k > i) --k;
    }
  }
  // where most of the drawing is: ignore the 1% of points farthest out on each side
  QVector<double> xs, ys;
  for (const PlanLayer& Ly : out.layers)
    for (const PlanGroup& g : Ly.groups)
      for (const Seg& s : g.segs) {
        QPointF a = Plan::segStart(s), b = Plan::segEnd(s);
        xs << a.x() << b.x();
        ys << a.y() << b.y();
      }
  if (xs.isEmpty()) {
    if (err) *err = "ไม่พบเส้นในไฟล์นี้ (ต้องอยู่ใน Model space)";
    return false;
  }
  std::sort(xs.begin(), xs.end());
  std::sort(ys.begin(), ys.end());
  int lo = int(xs.size() * 0.01), hi = std::max(lo, int(xs.size() * 0.99) - 1);
  double x0 = xs[lo], x1 = xs[hi], y0 = ys[lo], y1 = ys[hi];
  double mx = std::max(1.0, (x1 - x0) * 0.05), my = std::max(1.0, (y1 - y0) * 0.05);
  out.bounds = QRectF(QPointF(x0 - mx, y0 - my), QPointF(x1 + mx, y1 + my));
  return true;
}

// ---------------------------------------------------------------- snapping index
struct PlanIndex {
  double cell = 500;
  QVector<QPointF> pts;
  QVector<uchar> kind;
  QVector<Seg> segs;
  QHash<qint64, QVector<int>> cp, cs;
  static qint64 key(int i, int j) { return (qint64(i) << 32) ^ (qint64(j) & 0xffffffff); }
  int ci(double v) const { return int(std::floor(v / cell)); }
  void addPt(QPointF p, PlanSnap::K k) {
    pts.push_back(p);
    kind.push_back(uchar(k));
    cp[key(ci(p.x()), ci(p.y()))].push_back(pts.size() - 1);
  }
  void addSeg(const Seg& s) {
    segs.push_back(s);
    int id = segs.size() - 1;
    QSet<qint64> ks;
    if (s.t == 'L') {
      QPointF a(s.a[0], s.a[1]), b(s.a[2], s.a[3]);
      double len = QLineF(a, b).length();
      int n = std::min(20000, int(len / (cell * 0.5)) + 1);
      for (int k = 0; k <= n; ++k) {
        QPointF q = a + (b - a) * (double(k) / n);
        ks.insert(key(ci(q.x()), ci(q.y())));
      }
    } else {
      double len = s.a[2] * (s.a[4] - s.a[3]);
      int n = std::min(20000, int(len / (cell * 0.5)) + 2);
      for (int k = 0; k <= n; ++k) {
        double a = s.a[3] + (s.a[4] - s.a[3]) * k / n;
        ks.insert(key(ci(s.a[0] + s.a[2] * std::cos(a)), ci(s.a[1] + s.a[2] * std::sin(a))));
      }
    }
    for (qint64 k : ks) cs[k].push_back(id);
  }
};

int PlanData::layerIndex(const QString& name) const {
  for (int i = 0; i < layers.size(); ++i) if (layers[i].name == name) return i;
  return -1;
}

static QPointF nearestOnSeg(const Seg& s, const QPointF& q) {
  if (s.t == 'L') {
    QPointF a(s.a[0], s.a[1]), b(s.a[2], s.a[3]);
    QPointF d = b - a;
    double l2 = QPointF::dotProduct(d, d);
    double t = l2 > 0 ? std::clamp(QPointF::dotProduct(q - a, d) / l2, 0.0, 1.0) : 0;
    return a + d * t;
  }
  QPointF c(s.a[0], s.a[1]);
  double ang = std::atan2(q.y() - c.y(), q.x() - c.x());
  double a = ang;
  while (a < s.a[3]) a += 2 * M_PI;
  while (a > s.a[3] + 2 * M_PI) a -= 2 * M_PI;
  if (a > s.a[4]) {
    QPointF p0 = Plan::segStart(s), p1 = Plan::segEnd(s);
    return QLineF(q, p0).length() < QLineF(q, p1).length() ? p0 : p1;
  }
  return c + s.a[2] * QPointF(std::cos(a), std::sin(a));
}

PlanSnap PlanData::snap(const QPointF& q, double r, const QStringList& hidden) {
  if (!indexBuilt || indexHidden != hidden) {
    auto ix = std::make_shared<PlanIndex>();
    double big = std::max(bounds.width(), bounds.height());
    ix->cell = std::max(50.0, big / 300.0);
    for (const PlanLayer& Ly : layers) {
      if (hidden.contains(Ly.name)) continue;
      for (const PlanGroup& g : Ly.groups)
        for (const Seg& s : g.segs) {
          ix->addSeg(s);
          ix->addPt(Plan::segStart(s), PlanSnap::End);
          if (s.t == 'L') {
            ix->addPt((Plan::segStart(s) + Plan::segEnd(s)) / 2, PlanSnap::Mid);
          } else {
            bool full = s.a[4] - s.a[3] >= 2 * M_PI - 1e-6;
            if (!full) {
              ix->addPt(Plan::segEnd(s), PlanSnap::End);
              double m = (s.a[3] + s.a[4]) / 2;
              ix->addPt(QPointF(s.a[0] + s.a[2] * std::cos(m), s.a[1] + s.a[2] * std::sin(m)), PlanSnap::Mid);
            }
            ix->addPt(QPointF(s.a[0], s.a[1]), PlanSnap::Center);
          }
          if (s.t == 'L') ix->addPt(Plan::segEnd(s), PlanSnap::End);
        }
    }
    // middle of closed outlines (column boxes, rooms): area centre of a polygon, box centre otherwise
    for (int c = 0; c < closed.size(); ++c) {
      if (c < closedLayer.size() && closedLayer[c] >= 0 && closedLayer[c] < layers.size() &&
          hidden.contains(layers[closedLayer[c]].name))
        continue;
      const QVector<Seg>& o = closed[c];
      if (o.size() < 3) continue;  // circles already have their centre
      bool lines = true;
      double A = 0, cx = 0, cy = 0;
      QRectF bb;
      for (const Seg& sg : o) {
        QPointF a = Plan::segStart(sg), b = Plan::segEnd(sg);
        bb = bb.isNull() ? QRectF(a, b).normalized() : bb.united(QRectF(a, b).normalized());
        if (sg.t != 'L') lines = false;
        double cr = a.x() * b.y() - b.x() * a.y();
        A += cr;
        cx += (a.x() + b.x()) * cr;
        cy += (a.y() + b.y()) * cr;
      }
      if (lines && std::abs(A) > 1e-9) ix->addPt(QPointF(cx / (3 * A), cy / (3 * A)), PlanSnap::Center);
      else ix->addPt(bb.center(), PlanSnap::Center);
    }
    index = ix;
    indexHidden = hidden;
    indexBuilt = true;
  }
  PlanIndex& ix = *index;
  PlanSnap best;
  double bestD = 1e300;
  int i0 = ix.ci(q.x() - r), i1 = ix.ci(q.x() + r), j0 = ix.ci(q.y() - r), j1 = ix.ci(q.y() + r);
  if ((i1 - i0 + 1) * (j1 - j0 + 1) > 400) return best;  // zoomed far out: nothing to snap to precisely
  // points: ends, middles, centres and crossings compete by distance, ends winning a near tie
  static const int prio[] = {9, 0, 0, 0, 0, 4};
  auto score = [r](int kind, double d) { return d - (kind == PlanSnap::End || kind == PlanSnap::Int ? 0.25 * r : 0.0); };
  int bestPrio = 99;
  QSet<int> segIds;
  for (int i = i0; i <= i1; ++i)
    for (int j = j0; j <= j1; ++j) {
      auto it = ix.cp.find(PlanIndex::key(i, j));
      if (it != ix.cp.end())
        for (int id : it.value()) {
          double d = QLineF(q, ix.pts[id]).length();
          if (d > r) continue;
          int pr = prio[ix.kind[id]];
          double sc = score(ix.kind[id], d);
          if (pr < bestPrio || (pr == bestPrio && sc < bestD)) {
            bestPrio = pr;
            bestD = sc;
            best.k = PlanSnap::K(ix.kind[id]);
            best.p = ix.pts[id];
          }
        }
      auto is = ix.cs.find(PlanIndex::key(i, j));
      if (is != ix.cs.end())
        for (int id : is.value()) segIds.insert(id);
    }
  // crossings of nearby lines (grid lines meet at the columns)
  QVector<int> nearIds;
  for (int id : segIds) {
    QPointF n = nearestOnSeg(ix.segs[id], q);
    if (QLineF(n, q).length() <= r) nearIds.push_back(id);
  }
  if (nearIds.size() > 80) nearIds.resize(80);
  for (int a = 0; a < nearIds.size(); ++a)
    for (int b = a + 1; b < nearIds.size(); ++b) {
      const Seg& s1 = ix.segs[nearIds[a]];
      const Seg& s2 = ix.segs[nearIds[b]];
      if (s1.t != 'L' || s2.t != 'L') continue;
      QLineF l1(s1.a[0], s1.a[1], s1.a[2], s1.a[3]), l2(s2.a[0], s2.a[1], s2.a[2], s2.a[3]);
      QPointF x;
      if (l1.intersects(l2, &x) != QLineF::BoundedIntersection) continue;
      double d = QLineF(q, x).length();
      if (d > r) continue;
      double sc = score(PlanSnap::Int, d);
      if (prio[PlanSnap::Int] < bestPrio || (prio[PlanSnap::Int] == bestPrio && sc < bestD)) {
        bestPrio = prio[PlanSnap::Int];
        bestD = sc;
        best.k = PlanSnap::Int;
        best.p = x;
      }
    }
  if (best.k != PlanSnap::None) return best;
  // on a line
  for (int id : nearIds) {
    QPointF n = nearestOnSeg(ix.segs[id], q);
    double d = QLineF(n, q).length();
    if (d < bestD) {
      bestD = d;
      best.k = PlanSnap::Near;
      best.p = n;
      const Seg& sg = ix.segs[id];
      best.line = sg.t == 'L';
      if (best.line) best.s0 = QPointF(sg.a[0], sg.a[1]), best.s1 = QPointF(sg.a[2], sg.a[3]);
    }
  }
  return best;
}

bool PlanData::chainAt(const QPointF& q, double r, const QStringList& hidden, bool whole, QVector<QPointF>& out) {
  out.clear();
  if (!index || !indexBuilt || indexHidden != hidden) snap(q, 1, hidden);
  if (!index) return false;
  PlanIndex& ix = *index;
  auto around = [&](const QPointF& p, double rr) {
    QSet<int> ids;
    const int i0 = ix.ci(p.x() - rr), i1 = ix.ci(p.x() + rr), j0 = ix.ci(p.y() - rr), j1 = ix.ci(p.y() + rr);
    if ((i1 - i0 + 1) * (j1 - j0 + 1) > 400) return ids;
    for (int i = i0; i <= i1; ++i)
      for (int j = j0; j <= j1; ++j) {
        auto it = ix.cs.find(PlanIndex::key(i, j));
        if (it != ix.cs.end())
          for (int id : it.value()) ids.insert(id);
      }
    return ids;
  };
  int best = -1;
  double bd = r;
  for (int id : around(q, r)) {
    const double d = QLineF(nearestOnSeg(ix.segs[id], q), q).length();
    if (d <= bd) bd = d, best = id;
  }
  if (best < 0) return false;
  // a piece as points from one end to the other (arcs in steps of at most 7.5°)
  auto ptsOf = [](const Seg& s, bool rev) {
    QVector<QPointF> p;
    if (s.t == 'L') {
      p << QPointF(s.a[0], s.a[1]) << QPointF(s.a[2], s.a[3]);
    } else {
      const double sweep = s.a[4] - s.a[3];
      const int n = std::max(2, int(std::ceil(std::abs(sweep) / (7.5 * M_PI / 180))));
      for (int k = 0; k <= n; ++k) {
        const double a = s.a[3] + sweep * k / n;
        p << QPointF(s.a[0] + s.a[2] * std::cos(a), s.a[1] + s.a[2] * std::sin(a));
      }
    }
    if (rev) std::reverse(p.begin(), p.end());
    return p;
  };
  QVector<QPointF> chain = ptsOf(ix.segs[best], false);
  if (whole && !(ix.segs[best].t == 'A' && ix.segs[best].a[4] - ix.segs[best].a[3] >= 2 * M_PI - 1e-6)) {
    QSet<int> used{best};
    for (int side = 0; side < 2; ++side) {
      for (int step = 0; step < 4000; ++step) {
        const QPointF e = side ? chain.first() : chain.last();
        const QPointF e1 = side ? chain[1] : chain[chain.size() - 2];
        const QLineF out0(e1, e);
        if (out0.length() < 1e-9) break;
        // pieces that start or end here, and how far each turns from the way the chain is going
        int pick = -1, count = 0;
        double bestTurn = 1e9;
        QVector<QPointF> pickPts;
        for (int id : around(e, 1.0)) {
          if (used.contains(id)) continue;
          const Seg& s = ix.segs[id];
          bool rev;
          if (QLineF(Plan::segStart(s), e).length() < 0.6) rev = false;
          else if (QLineF(Plan::segEnd(s), e).length() < 0.6) rev = true;
          else continue;
          const QVector<QPointF> p = ptsOf(s, rev);
          if (p.size() < 2) continue;
          ++count;
          double turn = std::abs(out0.angleTo(QLineF(p[0], p[1])));
          if (turn > 180) turn = 360 - turn;
          if (turn < bestTurn) bestTurn = turn, pick = id, pickPts = p;
        }
        // one piece goes on through any corner short of turning back; where lines branch, only the one going straight
        if (pick < 0 || (count == 1 ? bestTurn > 100 : bestTurn > 30)) break;
        used.insert(pick);
        if (side) {
          std::reverse(pickPts.begin(), pickPts.end());
          pickPts.removeLast();
          chain = pickPts + chain;
        } else {
          pickPts.removeFirst();
          chain += pickPts;
        }
        if (QLineF(chain.first(), chain.last()).length() < 0.6) break;  // came round to where it started
      }
      if (QLineF(chain.first(), chain.last()).length() < 0.6) break;
    }
  }
  // points on one straight run joined (a line drawn in pieces is one member, not many)
  QVector<QPointF> tidy;
  for (const QPointF& p : chain) {
    if (!tidy.isEmpty() && QLineF(tidy.last(), p).length() < 0.5) continue;
    if (tidy.size() >= 2) {
      const QLineF a(tidy[tidy.size() - 2], tidy.last()), b(tidy.last(), p);
      const double cr = std::abs(a.dx() * b.dy() - a.dy() * b.dx()) / std::max(1e-9, a.length() * b.length());
      if (cr < 1e-6 && a.dx() * b.dx() + a.dy() * b.dy() > 0) {
        tidy.last() = p;
        continue;
      }
    }
    tidy << p;
  }
  out = tidy;
  return out.size() >= 2;
}

bool PlanData::loopAt(const QPointF& q, const QStringList& hidden, QVector<Seg>& out) {
  double bestA = 1e300;
  for (int i = 0; i < closed.size(); ++i) {
    if (i < closedLayer.size() && closedLayer[i] < layers.size() && hidden.contains(layers[closedLayer[i]].name)) continue;
    const QVector<Seg>& lp = closed[i];
    if (!Plan::insideLoop(lp, q)) continue;
    double a = Plan::loopArea(lp);
    if (a < bestA && a > 1) {
      bestA = a;
      out = lp;
    }
  }
  // lines that close up around the point (e.g. a column drawn with 4 lines)
  if (!index || !indexBuilt || indexHidden != hidden) snap(q, 1, hidden);
  if (index) {
    PlanIndex& ix = *index;
    QSet<int> ids;
    int R = 6;
    int ic = ix.ci(q.x()), jc = ix.ci(q.y());
    for (int i = ic - R; i <= ic + R; ++i)
      for (int j = jc - R; j <= jc + R; ++j) {
        auto it = ix.cs.find(PlanIndex::key(i, j));
        if (it != ix.cs.end())
          for (int id : it.value()) ids.insert(id);
      }
    QVector<int> segIds(ids.begin(), ids.end());
    if (segIds.size() <= 3000) {
      // end points -> segments
      auto pk = [](QPointF p) { return qMakePair(qint64(std::llround(p.x() * 2)), qint64(std::llround(p.y() * 2))); };
      QMap<QPair<qint64, qint64>, QVector<int>> at;
      for (int id : segIds) {
        at[pk(Plan::segStart(ix.segs[id]))].push_back(id);
        at[pk(Plan::segEnd(ix.segs[id]))].push_back(id);
      }
      QSet<int> used;
      for (int start : segIds) {
        if (used.contains(start)) continue;
        QVector<Seg> chain{ix.segs[start]};
        QSet<int> inChain{start};
        QPointF s0 = Plan::segStart(ix.segs[start]), e = Plan::segEnd(ix.segs[start]);
        bool closedUp = false;
        for (int step = 0; step < 400; ++step) {
          if (QLineF(s0, e).length() < 0.6) { closedUp = chain.size() >= 2 || chain[0].t == 'A'; break; }
          const QVector<int>& nb = at.value(pk(e));
          int next = -1;
          for (int id : nb)
            if (!inChain.contains(id)) { next = id; break; }
          if (next < 0) break;
          Seg sg = ix.segs[next];
          if (QLineF(Plan::segStart(sg), e).length() < 0.6) {
            e = Plan::segEnd(sg);
          } else {
            // reverse the piece so the chain runs on
            if (sg.t == 'L') {
              std::swap(sg.a[0], sg.a[2]);
              std::swap(sg.a[1], sg.a[3]);
            }
            e = sg.t == 'L' ? QPointF(sg.a[2], sg.a[3]) : Plan::segStart(ix.segs[next]);
          }
          chain.push_back(sg);
          inChain.insert(next);
        }
        for (int id : inChain) used.insert(id);
        if (!closedUp) continue;
        if (!Plan::insideLoop(chain, q)) continue;
        double a = Plan::loopArea(chain);
        if (a < bestA && a > 1) {
          bestA = a;
          out = chain;
        }
      }
    }
  }
  return bestA < 1e299;
}
