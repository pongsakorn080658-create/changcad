// ChangCAD - COLLADA (.dae) and OBJ readers for models exported from SketchUp and other modellers.
#include "MeshImport.h"

#include <utility>

#include <QFile>
#include <QFileInfo>
#include <QDir>
#include <QHash>
#include <QSet>
#include <QTextStream>
#include <QPointF>
#include <QRegularExpression>
#include <QXmlStreamReader>

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include <gp_GTrsf.hxx>
#include <QSaveFile>

#include <numeric>
#include <QDateTime>
#include <QTextStream>
#include <gp_Ax1.hxx>
#include <gp_Vec.hxx>
#include <Bnd_Box.hxx>
#include <QColor>

namespace MeshImport {

// ---------------------------------------------------------------- welding
namespace {
struct Key3 {
  long long x, y, z;
  bool operator==(const Key3& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct Key3Hash {
  size_t operator()(const Key3& k) const {
    return size_t(k.x * 73856093LL) ^ size_t(k.y * 19349663LL) ^ size_t(k.z * 83492791LL);
  }
};
}  // namespace

void weld(Mesh& m, double tol) {
  if (m.pts.isEmpty()) return;
  std::unordered_map<Key3, int, Key3Hash> at;
  at.reserve(size_t(m.pts.size()));
  QVector<int> map(m.pts.size());
  QVector<gp_Pnt> pts;
  pts.reserve(m.pts.size());
  for (int i = 0; i < m.pts.size(); ++i) {
    const gp_Pnt& p = m.pts[i];
    Key3 k{std::llround(p.X() / tol), std::llround(p.Y() / tol), std::llround(p.Z() / tol)};
    auto it = at.find(k);
    if (it == at.end()) {
      at.emplace(k, int(pts.size()));
      map[i] = int(pts.size());
      pts.push_back(p);
    } else {
      map[i] = it->second;
    }
  }
  QSet<QByteArray> seen;
  QVector<std::array<int, 3>> tris;
  QVector<int> face;
  const bool faces = m.face.size() == m.tris.size();
  tris.reserve(m.tris.size());
  for (int i = 0; i < m.tris.size(); ++i) {
    const auto& t = m.tris[i];
    std::array<int, 3> n{map[t[0]], map[t[1]], map[t[2]]};
    if (n[0] == n[1] || n[1] == n[2] || n[0] == n[2]) continue;
    std::array<int, 3> s = n;
    std::sort(s.begin(), s.end());  // the same corners either way round: a face and its back
    QByteArray key(reinterpret_cast<const char*>(s.data()), sizeof(s));
    if (seen.contains(key)) continue;
    seen.insert(key);
    tris.push_back(n);
    if (faces) face.push_back(m.face[i]);
  }
  m.pts = pts;
  m.tris = tris;
  m.face = face;
}

// ---------------------------------------------------------------- COLLADA
namespace {
struct XNode {
  QString tag;
  QHash<QString, QString> attr;
  QString text;
  QVector<int> kids;
};

struct Dae {
  std::vector<XNode> n;
  QHash<QString, int> byId;
  double toMm = 1000;  // metres by default
  bool yUp = false;

  bool load(const QString& path, QString* err) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
      if (err) *err = "เปิดไฟล์ไม่ได้";
      return false;
    }
    QXmlStreamReader x(&f);
    QVector<int> stack;
    while (!x.atEnd()) {
      x.readNext();
      if (x.isStartElement()) {
        XNode e;
        e.tag = x.name().toString();
        for (const QXmlStreamAttribute& a : x.attributes()) e.attr.insert(a.name().toString(), a.value().toString());
        n.push_back(e);
        const int id = int(n.size()) - 1;
        if (!stack.isEmpty()) n[size_t(stack.last())].kids.push_back(id);
        const QString sid = n[size_t(id)].attr.value("id");
        if (!sid.isEmpty()) byId.insert(sid, id);
        stack.push_back(id);
      } else if (x.isEndElement()) {
        if (!stack.isEmpty()) stack.pop_back();
      } else if (x.isCharacters() && !x.isWhitespace() && !stack.isEmpty()) {
        n[size_t(stack.last())].text += x.text();
      }
    }
    if (x.hasError() && n.empty()) {
      if (err) *err = "อ่านไฟล์ COLLADA ไม่ได้: " + x.errorString();
      return false;
    }
    if (n.empty() || n[0].tag != "COLLADA") {
      if (err) *err = "ไม่ใช่ไฟล์ COLLADA (.dae)";
      return false;
    }
    if (int a = child(0, "asset"); a >= 0) {
      if (int u = child(a, "unit"); u >= 0) {
        bool ok = false;
        double m = n[size_t(u)].attr.value("meter").toDouble(&ok);
        if (ok && m > 0) toMm = m * 1000;
      }
      if (int up = child(a, "up_axis"); up >= 0) yUp = n[size_t(up)].text.trimmed() == "Y_UP";
    }
    return true;
  }
  int child(int p, const char* tag) const {
    for (int k : n[size_t(p)].kids)
      if (n[size_t(k)].tag == QLatin1String(tag)) return k;
    return -1;
  }
  QVector<int> children(int p, const char* tag) const {
    QVector<int> out;
    for (int k : n[size_t(p)].kids)
      if (n[size_t(k)].tag == QLatin1String(tag)) out.push_back(k);
    return out;
  }
  int ref(const QString& url) const {
    QString id = url.startsWith('#') ? url.mid(1) : url;
    return byId.value(id, -1);
  }
  static QVector<double> nums(const QString& s) {
    QVector<double> v;
    const auto parts = QStringView(s).split(QChar(' '), Qt::SkipEmptyParts);
    v.reserve(parts.size());
    for (QStringView p : parts) {
      p = p.trimmed();
      if (!p.isEmpty()) v.push_back(p.toDouble());
    }
    return v;
  }
  static QVector<int> ints(const QString& s) {
    QString t = s;
    t.replace('\n', ' ').replace('\r', ' ').replace('\t', ' ');
    QVector<int> v;
    const auto parts = QStringView(t).split(QChar(' '), Qt::SkipEmptyParts);
    v.reserve(parts.size());
    for (QStringView p : parts) v.push_back(p.toInt());
    return v;
  }
  // the transform written on a <node>: matrix / translate / rotate / scale, in order
  gp_GTrsf nodeTrsf(int node) const {
    gp_GTrsf t;
    for (int k : n[size_t(node)].kids) {
      const XNode& e = n[size_t(k)];
      QString s = e.text;
      s.replace('\n', ' ').replace('\r', ' ').replace('\t', ' ');
      const QVector<double> v = nums(s);
      gp_Trsf m;
      if (e.tag == "matrix" && v.size() >= 16) {
        t = t * gp_GTrsf(gp_Mat(v[0],v[1],v[2], v[4],v[5],v[6], v[8],v[9],v[10]), gp_XYZ(v[3],v[7],v[11]));
        continue;
      } else if (e.tag == "translate" && v.size() >= 3) {
        m.SetTranslation(gp_Vec(v[0], v[1], v[2]));
      } else if (e.tag == "rotate" && v.size() >= 4) {
        gp_Vec a(v[0], v[1], v[2]);
        if (a.Magnitude() < 1e-12) continue;
        m.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(a)), v[3] * M_PI / 180);
      } else if (e.tag == "scale" && v.size() >= 3) {
        t = t * gp_GTrsf(gp_Mat(v[0],0,0, 0,v[1],0, 0,0,v[2]), gp_XYZ(0,0,0));
        continue;
      } else {
        continue;
      }
      t = t * gp_GTrsf(m.VectorialPart(), m.TranslationPart());
    }
    return t;
  }
  // colour of a material (through its effect's diffuse colour)
  QColor matColor(const QString& matId) const {
    int m = ref(matId);
    if (m < 0) return QColor();
    int ie = child(m, "instance_effect");
    if (ie < 0) return QColor();
    int fx = ref(n[size_t(ie)].attr.value("url"));
    if (fx < 0) return QColor();
    // effect / profile_COMMON / technique / lambert|phong|blinn / diffuse / color
    std::vector<int> todo{fx};
    while (!todo.empty()) {
      int c = todo.back();
      todo.pop_back();
      if (n[size_t(c)].tag == "diffuse") {
        int col = child(c, "color");
        if (col < 0) return QColor(200, 200, 200);  // a texture: light grey
        const QVector<double> v = nums(n[size_t(col)].text.simplified());
        if (v.size() >= 3) {
          QColor q = QColor::fromRgbF(float(std::clamp(v[0], 0.0, 1.0)), float(std::clamp(v[1], 0.0, 1.0)),
                                      float(std::clamp(v[2], 0.0, 1.0)));
          if (v.size() >= 4) q.setAlphaF(float(std::clamp(v[3], 0.0, 1.0)));
          return q;
        }
      }
      if (n[size_t(c)].tag == "transparency") {
        // handled by the alpha of the colour; most exporters write both
      }
      for (int k : n[size_t(c)].kids) todo.push_back(k);
    }
    return QColor();
  }
  // triangles of one <geometry>, put through t into the mesh
  void addGeometry(int geo, const gp_GTrsf& t, const QHash<QString, QString>& bind, Mesh& out, QColor& col) const {
    int mesh = child(geo, "mesh");
    if (mesh < 0) return;
    // positions
    int verts = child(mesh, "vertices");
    QVector<double> pos;
    int stride = 3;
    if (verts >= 0) {
      for (int in : children(verts, "input")) {
        if (n[size_t(in)].attr.value("semantic") != "POSITION") continue;
        int src = ref(n[size_t(in)].attr.value("source"));
        if (src < 0) continue;
        int fa = child(src, "float_array");
        if (fa < 0) continue;
        QString s = n[size_t(fa)].text;
        s.replace('\n', ' ').replace('\r', ' ').replace('\t', ' ');
        pos = nums(s);
        if (int tc = child(src, "technique_common"); tc >= 0)
          if (int acc = child(tc, "accessor"); acc >= 0) stride = std::max(3, n[size_t(acc)].attr.value("stride", "3").toInt());
      }
    }
    if (pos.isEmpty()) return;
    const int nv = int(pos.size()) / stride;
    const int base = int(out.pts.size());
    for (int i = 0; i < nv; ++i) {
      gp_XYZ point(pos[i*stride], pos[i*stride+1], pos[i*stride+2]);
      t.Transforms(point);
      out.pts.push_back(gp_Pnt(point));
    }
    const bool mirrored = t.IsNegative();
    for (int k : n[size_t(mesh)].kids) {
      const QString& tag = n[size_t(k)].tag;
      if (tag != "triangles" && tag != "polylist" && tag != "polygons" && tag != "trifans" && tag != "tristrips") continue;
      int voff = 0, nin = 0;
      for (int in : children(k, "input")) {
        const int off = n[size_t(in)].attr.value("offset").toInt();
        nin = std::max(nin, off + 1);
        if (n[size_t(in)].attr.value("semantic") == "VERTEX") voff = off;
      }
      nin = std::max(nin, 1);
      if (!col.isValid()) {
        const QString sym = n[size_t(k)].attr.value("material");
        if (!sym.isEmpty()) col = matColor(bind.value(sym, sym));
      }
      auto vi = [&](const QVector<int>& p, int corner) {
        const int at = corner * nin + voff;
        return at < p.size() ? p[at] : -1;
      };
      auto tri = [&](int a, int b, int c) {
        if (a < 0 || b < 0 || c < 0 || a >= nv || b >= nv || c >= nv) return;
        if (mirrored) std::swap(b, c);
        out.tris.push_back({base + a, base + b, base + c});
      };
      // a polygon of more than 3 corners: cut into triangles by clipping ears in its own plane, so a polygon that
      // goes in somewhere (an L, a face round a notch) comes out right; a fan only when that fails
      auto poly = [&](const QVector<int>& v) {
        const int m = int(v.size());
        for (int a : v)
          if (a < 0 || a >= nv) return;
        if (m < 3) return;
        if (m == 3 || m > 500) {
          for (int j = 1; j + 1 < m; ++j) tri(v[0], v[j], v[j + 1]);
          return;
        }
        gp_XYZ nrm(0, 0, 0);
        for (int i = 0; i < m; ++i) {
          const gp_Pnt &p = out.pts[base + v[i]], &q = out.pts[base + v[(i + 1) % m]];
          nrm += gp_XYZ((p.Y() - q.Y()) * (p.Z() + q.Z()), (p.Z() - q.Z()) * (p.X() + q.X()), (p.X() - q.X()) * (p.Y() + q.Y()));
        }
        if (nrm.Modulus() < 1e-12) {
          for (int j = 1; j + 1 < m; ++j) tri(v[0], v[j], v[j + 1]);
          return;
        }
        const gp_Dir N(nrm);
        const gp_Dir X = std::abs(N.X()) < 0.9 ? gp_Dir(gp_Vec(N).Crossed(gp_Vec(1, 0, 0))) : gp_Dir(gp_Vec(N).Crossed(gp_Vec(0, 1, 0)));
        const gp_Dir Y = N.Crossed(X);
        QVector<double> px(m), py(m);
        for (int i = 0; i < m; ++i) {
          const gp_XYZ q = out.pts[base + v[i]].XYZ();
          px[i] = q.Dot(X.XYZ()), py[i] = q.Dot(Y.XYZ());
        }
        auto cross = [&](int a, int b, int c) { return (px[b] - px[a]) * (py[c] - py[a]) - (py[b] - py[a]) * (px[c] - px[a]); };
        QVector<int> left(m);
        for (int i = 0; i < m; ++i) left[i] = i;
        QVector<std::array<int, 3>> got;
        int guard = 0;
        while (left.size() > 3 && guard++ < 4 * m * m) {
          bool cut = false;
          for (int i = 0; i < left.size(); ++i) {
            const int a = left[(i + left.size() - 1) % left.size()], b = left[i], c = left[(i + 1) % left.size()];
            if (cross(a, b, c) <= 1e-12) continue;  // a corner that goes in
            bool inside = false;
            for (int o : left) {
              if (o == a || o == b || o == c) continue;
              if (cross(a, b, o) >= 0 && cross(b, c, o) >= 0 && cross(c, a, o) >= 0) {
                inside = true;
                break;
              }
            }
            if (inside) continue;
            got.push_back({a, b, c});
            left.removeAt(i);
            cut = true;
            break;
          }
          if (!cut) break;
        }
        if (left.size() == 3) {
          got.push_back({left[0], left[1], left[2]});
          for (const auto& t : got) tri(v[t[0]], v[t[1]], v[t[2]]);
        } else {
          for (int j = 1; j + 1 < m; ++j) tri(v[0], v[j], v[j + 1]);
        }
      };
      if (tag == "triangles") {
        int pe = child(k, "p");
        if (pe < 0) continue;
        const QVector<int> p = ints(n[size_t(pe)].text);
        const int corners = int(p.size()) / nin;
        for (int c = 0; c + 2 < corners; c += 3) tri(vi(p, c), vi(p, c + 1), vi(p, c + 2));
      } else if (tag == "polylist") {
        int pe = child(k, "p"), vc = child(k, "vcount");
        if (pe < 0 || vc < 0) continue;
        const QVector<int> p = ints(n[size_t(pe)].text), cnt = ints(n[size_t(vc)].text);
        int c = 0;
        for (int m : cnt) {
          QVector<int> v;
          for (int j = 0; j < m; ++j) v << vi(p, c + j);
          poly(v);
          c += m;
        }
      } else {
        // polygons / trifans: one <p> per polygon, fanned; tristrips: alternate
        for (int pe : children(k, "p")) {
          const QVector<int> p = ints(n[size_t(pe)].text);
          const int m = int(p.size()) / nin;
          if (tag == "tristrips") {
            for (int j = 0; j + 2 < m; ++j)
              if (j % 2 == 0) tri(vi(p, j), vi(p, j + 1), vi(p, j + 2));
              else tri(vi(p, j + 1), vi(p, j), vi(p, j + 2));
          } else if (tag == "polygons") {
            QVector<int> v;
            for (int j = 0; j < m; ++j) v << vi(p, j);
            poly(v);
          } else {
            for (int j = 1; j + 1 < m; ++j) tri(vi(p, 0), vi(p, j), vi(p, j + 1));
          }
        }
      }
    }
  }
  // everything under a node (its geometry, its child nodes, the components it places)
  void collect(int node, const gp_GTrsf& parent, Mesh& out, QColor& col, int depth) const {
    if (depth > 64) return;
    const gp_GTrsf t = parent * nodeTrsf(node);
    for (int k : n[size_t(node)].kids) {
      const XNode& e = n[size_t(k)];
      if (e.tag == "instance_geometry") {
        int g = ref(e.attr.value("url"));
        if (g < 0) continue;
        QHash<QString, QString> bind;
        if (int bm = child(k, "bind_material"); bm >= 0)
          if (int tc = child(bm, "technique_common"); tc >= 0)
            for (int im : children(tc, "instance_material"))
              bind.insert(n[size_t(im)].attr.value("symbol"), n[size_t(im)].attr.value("target"));
        addGeometry(g, t, bind, out, col);
      } else if (e.tag == "instance_node") {
        int r = ref(e.attr.value("url"));
        if (r >= 0) collect(r, t, out, col, depth + 1);
      } else if (e.tag == "node") {
        collect(k, t, out, col, depth + 1);
      }
    }
  }
  bool hasGeometry(int node) const {
    for (int k : n[size_t(node)].kids)
      if (n[size_t(k)].tag == "instance_geometry") return true;
    return false;
  }
};
}  // namespace

bool readDae(const QString& path, QVector<Mesh>& out, QString* err) {
  Dae d;
  if (!d.load(path, err)) return false;
  // the scene: the one named in <scene>, else the first
  int vs = -1;
  if (int sc = d.child(0, "scene"); sc >= 0)
    if (int iv = d.child(sc, "instance_visual_scene"); iv >= 0) vs = d.ref(d.n[size_t(iv)].attr.value("url"));
  if (vs < 0)
    if (int lib = d.child(0, "library_visual_scenes"); lib >= 0) vs = d.child(lib, "visual_scene");
  if (vs < 0) {
    if (err) *err = "ไม่พบฉาก (visual_scene) ในไฟล์";
    return false;
  }
  // units and up axis for every point
  gp_Trsf top;
  top.SetScale(gp_Pnt(0, 0, 0), d.toMm);
  if (d.yUp) {
    gp_Trsf r;
    r.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp::DX()), M_PI / 2);
    top = r * top;
  }
  // go down through single wrapper nodes ("SketchUp") to where the groups sit
  QVector<int> roots = d.children(vs, "node");
  gp_GTrsf at(top.VectorialPart(), top.TranslationPart());
  while (roots.size() == 1 && d.children(roots[0], "instance_node").isEmpty()) {
    const QVector<int> kids = d.children(roots[0], "node");
    if (kids.isEmpty()) break;
    at = at * d.nodeTrsf(roots[0]);
    roots = kids;
  }
  // loose geometry on the wrapper itself
  auto parentOf = [&](int node) {
    for (size_t i = 0; i < d.n.size(); ++i)
      for (int k : d.n[i].kids)
        if (k == node) return int(i);
    return -1;
  };
  if (!roots.isEmpty()) {
    const int wrap = parentOf(roots[0]);
    if (wrap >= 0 && d.n[size_t(wrap)].tag == "node" && d.hasGeometry(wrap)) {
      Mesh loose;
      loose.name = "ผิวหลัก";
      QColor c;
      gp_GTrsf noKids = at;
      for (int k : d.n[size_t(wrap)].kids) {
        if (d.n[size_t(k)].tag != "instance_geometry") continue;
        QHash<QString, QString> bind;
        if (int bm = d.child(k, "bind_material"); bm >= 0)
          if (int tc = d.child(bm, "technique_common"); tc >= 0)
            for (int im : d.children(tc, "instance_material"))
              bind.insert(d.n[size_t(im)].attr.value("symbol"), d.n[size_t(im)].attr.value("target"));
        int g = d.ref(d.n[size_t(k)].attr.value("url"));
        if (g >= 0) d.addGeometry(g, noKids, bind, loose, c);
      }
      loose.color = c;
      if (!loose.tris.isEmpty()) out.push_back(loose);
    }
  }
  int idx = 0;
  for (int r : roots) {
    ++idx;
    Mesh m;
    m.name = d.n[size_t(r)].attr.value("name");
    // a placed component ("instance_3") is named after the component itself
    const QVector<int> inst = d.children(r, "instance_node");
    if ((m.name.isEmpty() || m.name.startsWith("instance")) && inst.size() == 1) {
      const int c = d.ref(d.n[size_t(inst[0])].attr.value("url"));
      if (c >= 0 && !d.n[size_t(c)].attr.value("name").isEmpty()) m.name = d.n[size_t(c)].attr.value("name");
    }
    if (m.name.isEmpty()) m.name = d.n[size_t(r)].attr.value("id");
    if (m.name.isEmpty()) m.name = QString("ชิ้น %1").arg(idx);
    QColor c;
    d.collect(r, at, m, c, 0);
    m.color = c;
    if (!m.tris.isEmpty()) out.push_back(m);
  }
  for (Mesh& m : out) weld(m, 1e-3);
  out.erase(std::remove_if(out.begin(), out.end(), [](const Mesh& m) { return m.tris.isEmpty(); }), out.end());
  if (out.isEmpty()) {
    if (err) *err = "ไม่พบผิว (สามเหลี่ยม) ในไฟล์";
    return false;
  }
  return true;
}

// ---------------------------------------------------------------- OBJ
static QHash<QString, QColor> readMtl(const QString& path) {
  QHash<QString, QColor> out;
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return out;
  QTextStream ts(&f);
  QString cur;
  while (!ts.atEnd()) {
    const QString line = ts.readLine().trimmed();
    const QStringList w = line.split(' ', Qt::SkipEmptyParts);
    if (w.isEmpty()) continue;
    if (w[0] == "newmtl" && w.size() > 1) cur = line.mid(7).trimmed();
    else if (w[0] == "Kd" && w.size() >= 4 && !cur.isEmpty())
      out[cur] = QColor::fromRgbF(float(std::clamp(w[1].toDouble(), 0.0, 1.0)), float(std::clamp(w[2].toDouble(), 0.0, 1.0)),
                                  float(std::clamp(w[3].toDouble(), 0.0, 1.0)));
    else if ((w[0] == "d" || w[0] == "Tr") && w.size() >= 2 && !cur.isEmpty() && out.contains(cur)) {
      double a = w[1].toDouble();
      if (w[0] == "Tr") a = 1 - a;
      QColor c = out[cur];
      c.setAlphaF(float(std::clamp(a, 0.0, 1.0)));
      out[cur] = c;
    }
  }
  return out;
}

bool objExtent(const QString& path, double& dx, double& dy, double& dz, QString* err) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
    if (err) *err = "เปิดไฟล์ไม่ได้";
    return false;
  }
  double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
  int n = 0;
  while (!f.atEnd()) {
    const QByteArray line = f.readLine().trimmed();
    if (!line.startsWith("v ")) continue;
    const QList<QByteArray> w = line.simplified().split(' ');
    if (w.size() < 4) continue;
    for (int i = 0; i < 3; ++i) {
      const double v = w[i + 1].toDouble();
      lo[i] = std::min(lo[i], v);
      hi[i] = std::max(hi[i], v);
    }
    ++n;
  }
  if (!n) {
    if (err) *err = "ไม่พบจุดในไฟล์ OBJ";
    return false;
  }
  dx = hi[0] - lo[0];
  dy = hi[1] - lo[1];
  dz = hi[2] - lo[2];
  return true;
}

bool readObj(const QString& path, double scale, bool yUp, QVector<Mesh>& out, QString* err) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
    if (err) *err = "เปิดไฟล์ไม่ได้";
    return false;
  }
  QVector<gp_Pnt> v;
  QHash<QString, QColor> mtl;
  Mesh cur;
  QHash<int, int> local;  // file vertex -> index in cur
  auto flush = [&] {
    if (!cur.tris.isEmpty()) out.push_back(cur);
    cur = Mesh();
    local.clear();
  };
  int unnamed = 0;
  while (!f.atEnd()) {
    const QByteArray raw = f.readLine();
    const QByteArray line = raw.simplified();
    if (line.isEmpty() || line[0] == '#') continue;
    const QList<QByteArray> w = line.split(' ');
    const QByteArray& k = w[0];
    if (k == "v" && w.size() >= 4) {
      const double x = w[1].toDouble() * scale, y = w[2].toDouble() * scale, z = w[3].toDouble() * scale;
      v.push_back(yUp ? gp_Pnt(x, -z, y) : gp_Pnt(x, y, z));
    } else if ((k == "o" || k == "g") && w.size() >= 2) {
      const QString name = QString::fromUtf8(line.mid(2)).trimmed();
      if (cur.tris.isEmpty()) {
        cur.name = name;  // o then g for the same block: keep one
      } else if (name != cur.name) {
        flush();
        cur.name = name;
      }
    } else if (k == "mtllib" && w.size() >= 2) {
      const QString lib = QFileInfo(path).dir().filePath(QString::fromUtf8(line.mid(7)).trimmed());
      mtl.insert(readMtl(lib));
    } else if (k == "usemtl" && w.size() >= 2) {
      if (!cur.color.isValid()) cur.color = mtl.value(QString::fromUtf8(line.mid(7)).trimmed());
    } else if (k == "f" && w.size() >= 4) {
      QVector<int> idx;
      for (int i = 1; i < w.size(); ++i) {
        int vi = w[i].split('/').value(0).toInt();
        if (vi < 0) vi = int(v.size()) + vi + 1;
        if (vi < 1 || vi > v.size()) {
          idx.clear();
          break;
        }
        auto it = local.find(vi);
        if (it == local.end()) {
          it = local.insert(vi, int(cur.pts.size()));
          cur.pts.push_back(v[vi - 1]);
        }
        idx.push_back(it.value());
      }
      for (int j = 1; j + 1 < idx.size(); ++j) cur.tris.push_back({idx[0], idx[j], idx[j + 1]});
    }
  }
  flush();
  for (Mesh& m : out) {
    if (m.name.isEmpty()) m.name = QString("ชิ้น %1").arg(++unnamed);
    weld(m, 1e-3);
  }
  out.erase(std::remove_if(out.begin(), out.end(), [](const Mesh& m) { return m.tris.isEmpty(); }), out.end());
  if (out.isEmpty()) {
    if (err) *err = "ไม่พบผิว (f) ในไฟล์ OBJ";
    return false;
  }
  return true;
}

}  // namespace MeshImport

namespace MeshImport {

int tidyForExport(Mesh& m, double tol, bool slivers) {
  const int n = int(m.pts.size());
  if (n == 0) return 0;
  QVector<int> up(n);
  for (int i = 0; i < n; ++i) up[i] = i;
  auto root = [&](int a) {
    while (up[a] != a) a = up[a] = up[up[a]];
    return a;
  };
  auto join = [&](int a, int b) {
    a = root(a), b = root(b);
    if (a != b) up[std::max(a, b)] = std::min(a, b);
  };
  // points closer than tol: a grid of tol cells, each point checked against its own and the 26 cells round it
  std::unordered_map<Key3, QVector<int>, Key3Hash> grid;
  grid.reserve(size_t(n));
  const double t2 = tol * tol;
  for (int i = 0; i < n; ++i) {
    const gp_Pnt& p = m.pts[i];
    const Key3 k{(long long)std::floor(p.X() / tol), (long long)std::floor(p.Y() / tol), (long long)std::floor(p.Z() / tol)};
    for (long long dx = -1; dx <= 1; ++dx)
      for (long long dy = -1; dy <= 1; ++dy)
        for (long long dz = -1; dz <= 1; ++dz) {
          auto it = grid.find(Key3{k.x + dx, k.y + dy, k.z + dz});
          if (it == grid.end()) continue;
          for (int j : it->second)
            if (m.pts[j].SquareDistance(p) < t2) join(i, j);
        }
    grid[k].push_back(i);
  }
  // keep the first point of each joined group (it stays on the surface), and number them again
  QVector<int> map(n, -1);
  QVector<gp_Pnt> pts;
  for (int i = 0; i < n; ++i) {
    const int r = root(i);
    if (map[r] < 0) {
      map[r] = int(pts.size());
      pts.push_back(m.pts[r]);
    }
    map[i] = map[r];
  }
  QSet<QByteArray> seen;
  QVector<std::array<int, 3>> tris;
  QVector<int> face;
  const bool faces = m.face.size() == m.tris.size();
  tris.reserve(m.tris.size());
  int dropped = 0;
  for (int ti = 0; ti < m.tris.size(); ++ti) {
    const auto& t = m.tris[ti];
    const std::array<int, 3> k{map[t[0]], map[t[1]], map[t[2]]};
    if (k[0] == k[1] || k[1] == k[2] || k[0] == k[2]) {
      ++dropped;
      continue;
    }
    const gp_Pnt &a = pts[k[0]], &b = pts[k[1]], &c = pts[k[2]];
    const double longest = std::max({a.Distance(b), b.Distance(c), c.Distance(a)});
    const double area2 = gp_Vec(a, b).Crossed(gp_Vec(a, c)).Magnitude();
    if (longest <= 0 || (slivers && area2 / longest < tol)) {  // a sliver: its tip lies within tol of its long side
      ++dropped;
      continue;
    }
    std::array<int, 3> s = k;
    std::sort(s.begin(), s.end());
    const QByteArray key(reinterpret_cast<const char*>(s.data()), sizeof(s));
    if (seen.contains(key)) {
      ++dropped;
      continue;
    }
    seen.insert(key);
    tris.push_back(k);
    if (faces) face.push_back(m.face[ti]);
  }
  m.face = face;
  // points no triangle uses any more are left out
  QVector<int> used(pts.size(), -1);
  QVector<gp_Pnt> keep;
  for (auto& t : tris)
    for (int& v : t) {
      if (used[v] < 0) {
        used[v] = int(keep.size());
        keep.push_back(pts[v]);
      }
      v = used[v];
    }
  m.pts = keep;
  m.tris = tris;
  return dropped;
}

int splitHoledFaces(Mesh& m) {
  if (m.face.size() != m.tris.size() || m.tris.isEmpty()) return 0;
  const int nF = int(m.flat.size());
  if (m.surf.size() != nF) {
    m.surf.resize(nF);
    for (int i = 0; i < nF; ++i) m.surf[i] = i;
  }
  auto ekey = [](int a, int b) { return (quint64(quint32(std::min(a, b))) << 32) | quint32(std::max(a, b)); };
  QHash<int, QVector<int>> byFace;
  for (int i = 0; i < m.tris.size(); ++i)
    if (m.face[i] >= 0 && m.face[i] < nF && m.flat[m.face[i]]) byFace[m.face[i]] << i;
  QSet<int> drop;
  QVector<std::array<int, 3>> addT;
  QVector<int> addF;
  int split = 0;
  for (auto it = byFace.cbegin(); it != byFace.cend(); ++it) {
    const QVector<int>& T = it.value();
    if (T.size() < 4) continue;
    // the face's edge: sides used by one triangle, in the triangles' own direction
    QHash<quint64, int> uses;
    for (int t : T)
      for (int k = 0; k < 3; ++k) ++uses[ekey(m.tris[t][k], m.tris[t][(k + 1) % 3])];
    QHash<int, int> next;
    bool ok = true;
    gp_XYZ nrm(0, 0, 0);
    for (int t : T) {
      const gp_Pnt& a = m.pts[m.tris[t][0]];
      nrm += gp_Vec(a, m.pts[m.tris[t][1]]).Crossed(gp_Vec(a, m.pts[m.tris[t][2]])).XYZ();
      for (int k = 0; k < 3; ++k) {
        const int a0 = m.tris[t][k], b0 = m.tris[t][(k + 1) % 3];
        if (uses.value(ekey(a0, b0)) != 1) continue;
        if (next.contains(a0)) ok = false;  // the edge touches itself: leave this face as it is
        next[a0] = b0;
      }
    }
    if (!ok || nrm.Modulus() < 1e-9) continue;
    const gp_Dir n(nrm);
    QVector<QVector<int>> loops;
    QSet<int> seen;
    for (auto e = next.cbegin(); e != next.cend() && ok; ++e) {
      if (seen.contains(e.key())) continue;
      QVector<int> L;
      int v = e.key();
      while (!seen.contains(v)) {
        seen.insert(v);
        L << v;
        v = next.value(v, -1);
        if (v < 0) {
          ok = false;
          break;
        }
      }
      if (ok && v == e.key() && L.size() >= 3) loops << L;
    }
    if (!ok || loops.size() < 2) continue;
    auto area = [&](const QVector<int>& L) {
      gp_XYZ s(0, 0, 0);
      for (int i = 0; i < L.size(); ++i) s += m.pts[L[i]].XYZ().Crossed(m.pts[L[(i + 1) % L.size()]].XYZ());
      return 0.5 * s.Dot(n.XYZ());
    };
    // across the face: level on a standing face (the cuts then stand upright, as panel joints do), else along its
    // longest side
    gp_Dir u;
    if (std::abs(n.Z()) < 0.95) {
      u = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(n)));
    } else {
      double best = -1;
      for (const QVector<int>& L : loops)
        if (area(L) > 0)
          for (int i = 0; i < L.size(); ++i) {
            const gp_Vec e(m.pts[L[i]], m.pts[L[(i + 1) % L.size()]]);
            const gp_Vec ip = e - gp_Vec(n) * e.Dot(gp_Vec(n));
            if (ip.Magnitude() > best && ip.Magnitude() > 1e-6) best = ip.Magnitude(), u = gp_Dir(ip);
          }
      if (best < 0) continue;
    }
    auto U = [&](int i) { return m.pts[i].XYZ().Dot(u.XYZ()); };
    double u0 = 1e300, u1 = -1e300;
    for (int t : T)
      for (int k = 0; k < 3; ++k) u0 = std::min(u0, U(m.tris[t][k])), u1 = std::max(u1, U(m.tris[t][k]));
    QVector<double> cuts;
    for (const QVector<int>& L : loops) {
      if (area(L) >= 0) continue;  // the outside of the face (or a second piece of it), not a hole
      double a = 1e300, b = -1e300;
      for (int v : L) a = std::min(a, U(v)), b = std::max(b, U(v));
      if (L.size() <= 8) cuts << a << b;  // a window: along both its sides
      else cuts << (a + b) / 2;           // a round hole: through its middle
    }
    std::sort(cuts.begin(), cuts.end());
    QVector<double> c;
    for (double x : cuts)
      if (x > u0 + 0.5 && x < u1 - 0.5 && (c.isEmpty() || x - c.last() > 0.5)) c << x;
    if (c.isEmpty()) continue;
    // each triangle clipped into the strips between the cuts; a point made on a side is shared by both triangles
    QHash<QPair<quint64, int>, int> made;
    auto cross = [&](int a, int b, int ci) {
      const int lo = std::min(a, b), hi = std::max(a, b);
      const auto key = qMakePair(ekey(lo, hi), ci);
      if (auto f = made.constFind(key); f != made.cend()) return f.value();
      const double ua = U(lo), ub = U(hi);
      const double s = std::abs(ub - ua) < 1e-12 ? 0.5 : std::clamp((c[ci] - ua) / (ub - ua), 0.0, 1.0);
      m.pts.push_back(gp_Pnt(m.pts[lo].XYZ() + (m.pts[hi].XYZ() - m.pts[lo].XYZ()) * s));
      const int id = int(m.pts.size()) - 1;
      made.insert(key, id);
      return id;
    };
    auto clip = [&](const QVector<int>& P, int ci, bool keepAbove) {
      QVector<int> out;
      const double x = c[ci];
      auto in = [&](int v) { return keepAbove ? U(v) >= x - 1e-9 : U(v) <= x + 1e-9; };
      for (int i = 0; i < P.size(); ++i) {
        const int a = P[i], b = P[(i + 1) % P.size()];
        const bool ia = in(a), ib = in(b);
        if (ia) out << a;
        if (ia != ib) {
          const double da = U(a) - x, db = U(b) - x;
          if (std::abs(da) > 1e-9 && std::abs(db) > 1e-9) out << cross(a, b, ci);
        }
      }
      return out;
    };
    const int base = int(m.flat.size());
    for (int s = 0; s <= c.size(); ++s) {
      m.flat.push_back(true);
      m.surf.push_back(m.surf[it.key()]);
    }
    for (int t : T) {
      for (int s = 0; s <= c.size(); ++s) {
        QVector<int> P{m.tris[t][0], m.tris[t][1], m.tris[t][2]};
        if (s > 0) P = clip(P, s - 1, true);
        if (s < c.size() && P.size() >= 3) P = clip(P, s, false);
        if (P.size() < 3) continue;
        for (int k = 1; k + 1 < P.size(); ++k) {
          if (P[0] == P[k] || P[k] == P[k + 1] || P[0] == P[k + 1]) continue;
          const gp_Vec ar = gp_Vec(m.pts[P[0]], m.pts[P[k]]).Crossed(gp_Vec(m.pts[P[0]], m.pts[P[k + 1]]));
          if (ar.Magnitude() < 1e-8) continue;
          addT.push_back({P[0], P[k], P[k + 1]});
          addF.push_back(base + s);
        }
      }
      drop.insert(t);
    }
    ++split;
  }
  if (!split) return 0;
  QVector<std::array<int, 3>> tris;
  QVector<int> face;
  for (int i = 0; i < m.tris.size(); ++i)
    if (!drop.contains(i)) tris << m.tris[i], face << m.face[i];
  tris += addT;
  face += addF;
  m.tris = tris;
  m.face = face;
  return split;
}

void facePolygons(const Mesh& m, QVector<QVector<int>>& polys, QVector<int>& loose) {
  polys.clear(), loose.clear();
  if (m.face.size() != m.tris.size()) {
    for (int i = 0; i < m.tris.size(); ++i) loose << i;
    return;
  }
  // curved faces too: there only triangles in one plane join (the flat strips of a rounded corner become 4-sided faces)
  QHash<int, QVector<int>> byFace;
  for (int i = 0; i < m.tris.size(); ++i) byFace[m.face[i]] << i;
  auto ekey = [](int a, int b) { return (quint64(quint32(std::min(a, b))) << 32) | quint32(std::max(a, b)); };
  for (auto it = byFace.cbegin(); it != byFace.cend(); ++it) {
    const QVector<int>& T = it.value();
    QHash<quint64, QVector<int>> edge;  // the triangles (of this face) on each side
    for (int t : T)
      for (int k = 0; k < 3; ++k) edge[ekey(m.tris[t][k], m.tris[t][(k + 1) % 3])] << t;
    QSet<int> done;
    const int fid = it.key();
    const bool curved = !(fid >= 0 && fid < m.flat.size() && m.flat[fid]);
    for (int seed : T) {
      if (done.contains(seed)) continue;
      const gp_Pnt& s0 = m.pts[m.tris[seed][0]];
      gp_Vec n0 = gp_Vec(s0, m.pts[m.tris[seed][1]]).Crossed(gp_Vec(s0, m.pts[m.tris[seed][2]]));
      if (n0.Magnitude() > 1e-12) n0.Normalize();
      // grow a region that stays one piece without holes: a triangle joins over one shared side when its far corner
      // is new to the region, or over two sides (filling a notch)
      QSet<int> in{seed}, verts;
      for (int k = 0; k < 3; ++k) verts.insert(m.tris[seed][k]);
      done.insert(seed);
      QVector<int> queue;
      auto push = [&](int t) {
        for (int k = 0; k < 3; ++k)
          for (int o : edge.value(ekey(m.tris[t][k], m.tris[t][(k + 1) % 3])))
            if (!done.contains(o)) queue << o;
      };
      push(seed);
      while (!queue.isEmpty()) {
        const int t = queue.takeLast();
        if (done.contains(t)) continue;
        int shared = 0, apex = -1;  // apex: the corner across from the shared side (one shared)
        for (int k = 0; k < 3; ++k)
          for (int o : edge.value(ekey(m.tris[t][k], m.tris[t][(k + 1) % 3])))
            if (o != t && in.contains(o)) {
              ++shared;
              apex = m.tris[t][(k + 2) % 3];
              break;
            }
        if (shared == 1) {
          if (verts.contains(apex)) continue;  // would pinch the region into a ring
          if (curved && std::abs(gp_Vec(s0, m.pts[apex]).Dot(n0)) > 0.005) continue;  // off the plane
          verts.insert(apex);
        } else if (shared != 2) {
          continue;
        }
        in.insert(t);
        done.insert(t);
        push(t);
      }
      // the loop round the region: its sides used by one triangle, in the triangles' own direction
      QHash<int, int> next;
      int sides = 0;
      bool ok = true;
      for (int t : in)
        for (int k = 0; k < 3; ++k) {
          const int a = m.tris[t][k], b = m.tris[t][(k + 1) % 3];
          int n = 0;
          for (int o : edge.value(ekey(a, b)))
            if (in.contains(o)) ++n;
          if (n != 1) continue;
          if (next.contains(a)) ok = false;
          next[a] = b;
          ++sides;
        }
      QVector<int> loop;
      if (ok && sides >= 3) {
        const int start = next.cbegin().key();
        int v = start;
        do {
          loop << v;
          v = next.value(v, -1);
        } while (v >= 0 && v != start && loop.size() <= sides);
        ok = v == start && loop.size() == sides;
      }
      // flat enough for programs that refuse a face whose corners are off its plane
      if (ok) {
        gp_XYZ nrm(0, 0, 0), c(0, 0, 0);
        for (int i = 0; i < loop.size(); ++i) {
          const gp_Pnt &p = m.pts[loop[i]], &q = m.pts[loop[(i + 1) % loop.size()]];
          nrm += gp_XYZ((p.Y() - q.Y()) * (p.Z() + q.Z()), (p.Z() - q.Z()) * (p.X() + q.X()), (p.X() - q.X()) * (p.Y() + q.Y()));
          c += p.XYZ();
        }
        c /= loop.size();
        if (nrm.Modulus() < 1e-12) ok = false;
        else {
          nrm.Normalize();
          for (int v : loop)
            if (std::abs((m.pts[v].XYZ() - c).Dot(nrm)) > 0.01) ok = false;
        }
      }
      if (ok && loop.size() > 3) polys << loop;
      else
        for (int t : in) loose << t;
    }
  }
}

namespace {
QString xmlText(const QString& s) { return s.toHtmlEscaped(); }
QString num(double v) {
  if (std::abs(v) < 5e-7) return "0";
  QString s = QString::number(v, 'f', 6);
  while (s.endsWith('0')) s.chop(1);
  if (s.endsWith('.')) s.chop(1);
  return s;
}
QColor partColor(const Mesh& m) { return m.color.isValid() ? m.color : QColor(0xb9bec4); }
QString partKey(const Mesh& m) {
  const QColor c = partColor(m);
  return m.mat.isEmpty() ? "rgb" + c.name(QColor::HexArgb).mid(1) : m.mat;
}
}  // namespace

bool writeDae(const QString& path, const QVector<Mesh>& parts, QString* err) {
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) {
    if (err) *err = file.errorString();
    return false;
  }
  // one material per material key: the same material always has the same name and colour, so importing
  // again (or another part) reuses it instead of mixing colours up
  QStringList keys;
  QHash<QString, int> matOf;
  QVector<const Mesh*> first;
  for (const Mesh& m : parts) {
    const QString k = partKey(m);
    if (!matOf.contains(k)) {
      matOf.insert(k, int(keys.size()));
      keys << k;
      first << &m;
    }
  }
  QTextStream out(&file);
  out.setEncoding(QStringConverter::Utf8);
  const QString now = QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
  out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
         "<COLLADA xmlns=\"http://www.collada.org/2005/11/COLLADASchema\" version=\"1.4.1\">\n"
         "<asset><contributor><authoring_tool>ChangCAD</authoring_tool></contributor><created>"
      << now << "</created><modified>" << now
      << "</modified><unit name=\"millimeter\" meter=\"0.001\"/><up_axis>Z_UP</up_axis></asset>\n<library_effects>\n";
  for (int i = 0; i < keys.size(); ++i) {
    const QColor c = partColor(*first[i]);
    const double a = std::clamp(double(c.alphaF()), 0.0, 1.0);
    out << "<effect id=\"fx" << i << "\"><profile_COMMON><technique sid=\"common\"><lambert><diffuse><color>" << num(c.redF())
        << ' ' << num(c.greenF()) << ' ' << num(c.blueF()) << " 1</color></diffuse>";
    // see-through: A_ONE with the colour's alpha at 1, so the opacity is the transparency value
    if (a < 0.999)
      out << "<transparent opaque=\"A_ONE\"><color>1 1 1 1</color></transparent><transparency><float>" << num(a)
          << "</float></transparency>";
    out << "</lambert></technique><extra><technique profile=\"GOOGLEEARTH\"><double_sided>1</double_sided></technique></extra>"
           "</profile_COMMON></effect>\n";
  }
  out << "</library_effects>\n<library_materials>\n";
  for (int i = 0; i < keys.size(); ++i) {
    const QString name = first[i]->matName.isEmpty() ? keys[i] : first[i]->matName;
    out << "<material id=\"mat" << i << "\" name=\"" << xmlText(name) << "\"><instance_effect url=\"#fx" << i << "\"/></material>\n";
  }
  out << "</library_materials>\n<library_geometries>\n";
  for (int i = 0; i < parts.size(); ++i) {
    const Mesh& m = parts[i];
    out << "<geometry id=\"g" << i << "\" name=\"" << xmlText(m.name) << "\"><mesh><source id=\"g" << i << "-pos\"><float_array id=\"g"
        << i << "-arr\" count=\"" << 3 * m.pts.size() << "\">";
    for (int k = 0; k < m.pts.size(); ++k) {
      const gp_Pnt& p = m.pts[k];
      out << (k ? " " : "") << num(p.X()) << ' ' << num(p.Y()) << ' ' << num(p.Z());
    }
    out << "</float_array><technique_common><accessor source=\"#g" << i << "-arr\" count=\"" << m.pts.size()
        << "\" stride=\"3\"><param name=\"X\" type=\"float\"/><param name=\"Y\" type=\"float\"/><param name=\"Z\" type=\"float\"/>"
           "</accessor></technique_common></source><vertices id=\"g"
        << i << "-vtx\"><input semantic=\"POSITION\" source=\"#g" << i << "-pos\"/></vertices><polylist material=\"surface\" count=\"";
    // each flat face one polygon (no lines across it), curved faces in triangles
    QVector<QVector<int>> polys;
    QVector<int> loose;
    facePolygons(m, polys, loose);
    out << polys.size() + loose.size() << "\"><input semantic=\"VERTEX\" source=\"#g" << i << "-vtx\" offset=\"0\"/><vcount>";
    bool firstOut = true;
    for (const QVector<int>& p : polys) out << (std::exchange(firstOut, false) ? "" : " ") << p.size();
    for (int k = 0; k < loose.size(); ++k) out << (std::exchange(firstOut, false) ? "" : " ") << 3;
    out << "</vcount><p>";
    firstOut = true;
    for (const QVector<int>& p : polys)
      for (int v : p) out << (std::exchange(firstOut, false) ? "" : " ") << v;
    for (int k : loose) {
      const auto& t = m.tris[k];
      out << (std::exchange(firstOut, false) ? "" : " ") << t[0] << ' ' << t[1] << ' ' << t[2];
    }
    out << "</p></polylist></mesh></geometry>\n";
  }
  out << "</library_geometries>\n<library_visual_scenes><visual_scene id=\"Scene\" name=\"ChangCAD\">\n";
  // every part keeps its place: its points are already where they are in the model (no node matrix). The pieces of one
  // part (each a closed solid) are groups inside the part's group, so SketchUp sees each piece as a solid
  auto pieceNode = [&](int i) {
    // its kind's CAD layer as the COLLADA layer (programs that read layers make a tag / layer of it)
    static const QRegularExpression plain("^[A-Za-z][A-Za-z0-9_-]*$");
    const QString layer = plain.match(parts[i].cad).hasMatch() ? QString(" layer=\"%1\"").arg(parts[i].cad) : QString();
    out << "<node id=\"n" << i << "\" name=\"" << xmlText(parts[i].name) << "\"" << layer << " type=\"NODE\"><instance_geometry url=\"#g" << i
        << "\"><bind_material><technique_common><instance_material symbol=\"surface\" target=\"#mat" << matOf.value(partKey(parts[i]))
        << "\"/></technique_common></bind_material></instance_geometry></node>\n";
  };
  for (int i = 0; i < parts.size();) {
    int j = i + 1;
    while (parts[i].group >= 0 && j < parts.size() && parts[j].group == parts[i].group) ++j;
    if (j - i == 1) pieceNode(i);
    else {
      // the part, then a group per kind in it (mullions, transoms, brackets ...) when it has more than one kind
      out << "<node id=\"p" << i << "\" name=\"" << xmlText(parts[i].part.isEmpty() ? parts[i].name : parts[i].part) << "\" type=\"NODE\">\n";
      QStringList kinds;
      for (int k = i; k < j; ++k)
        if (!kinds.contains(parts[k].kind)) kinds << parts[k].kind;
      for (int q = 0; q < kinds.size(); ++q) {
        if (kinds.size() > 1)
          out << "<node id=\"p" << i << "k" << q << "\" name=\"" << xmlText(kinds[q].isEmpty() ? QString("ชิ้น") : kinds[q]) << "\" type=\"NODE\">\n";
        for (int k = i; k < j; ++k)
          if (parts[k].kind == kinds[q]) pieceNode(k);
        if (kinds.size() > 1) out << "</node>\n";
      }
      out << "</node>\n";
    }
    i = j;
  }
  out << "</visual_scene></library_visual_scenes>\n<scene><instance_visual_scene url=\"#Scene\"/></scene>\n</COLLADA>\n";
  out.flush();
  if (out.status() == QTextStream::Ok && file.commit()) return true;
  if (err) *err = file.errorString();
  return false;
}

namespace {
// AutoCAD colour index nearest to a colour (the standard 256 colours, 10..249 laid out by hue, value and grey)
int aciNear(const QColor& c) {
  static QVector<QColor> tab;
  if (tab.isEmpty()) {
    tab.resize(256);
    const QColor base[10] = {QColor(0, 0, 0),       QColor(255, 0, 0),   QColor(255, 255, 0), QColor(0, 255, 0),     QColor(0, 255, 255),
                             QColor(0, 0, 255),     QColor(255, 0, 255), QColor(255, 255, 255), QColor(128, 128, 128), QColor(192, 192, 192)};
    for (int i = 0; i < 10; ++i) tab[i] = base[i];
    for (int i = 10; i < 250; ++i) {
      const int hue = (i - 10) / 10 * 15, k = (i - 10) % 10;
      const double v = std::array<double, 5>{1.0, 0.8, 0.6, 0.5, 0.3}[k / 2];
      const double s = k % 2 ? 0.5 : 1.0;
      tab[i] = QColor::fromHsvF(hue / 360.0, s, v);
    }
    const int grey[6] = {51, 80, 105, 130, 190, 255};
    for (int i = 0; i < 6; ++i) tab[250 + i] = QColor(grey[i], grey[i], grey[i]);
  }
  int best = 7;
  double bd = 1e18;
  for (int i = 1; i < 256; ++i) {
    const double dr = c.red() - tab[i].red(), dg = c.green() - tab[i].green(), db = c.blue() - tab[i].blue();
    const double d = 2 * dr * dr + 4 * dg * dg + 3 * db * db;
    if (d < bd) bd = d, best = i;
  }
  return best;
}
// R12 names: letters, digits, $ - _ only
QString dxfName(const QString& s) {
  QString o;
  for (QChar ch : s) o += (ch.isLetterOrNumber() && ch.unicode() < 128) || ch == '-' || ch == '_' || ch == '$' ? ch.toUpper() : QChar('_');
  return o.isEmpty() ? "PART" : o.left(31);
}
}  // namespace

bool writeDxf3d(const QString& path, const QVector<Mesh>& parts, QString* err) {
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) {
    if (err) *err = file.errorString();
    return false;
  }
  QStringList layers;
  QHash<QString, int> layerColor;
  QVector<QString> layerOf;
  for (const Mesh& m : parts) {
    // the piece's kind (mullion, transom, glass ...) as its layer: a tag of its own in SketchUp
    QString l = dxfName(m.cad);
    if (m.cad.isEmpty() || l.count('_') == l.size()) l = dxfName(m.mat.isEmpty() ? "CHANGCAD" : m.mat);
    if (!layerColor.contains(l)) {
      layers << l;
      layerColor.insert(l, aciNear(partColor(m)));
    }
    layerOf << l;
  }
  QTextStream out(&file);
  out.setEncoding(QStringConverter::Latin1);
  auto g = [&](int code, const QString& v) { out << code << "\r\n" << v << "\r\n"; };
  auto gn = [&](int code, double v) { g(code, num(v)); };
  Bnd_Box all;
  for (const Mesh& m : parts)
    for (const gp_Pnt& p : m.pts) all.Add(p);
  g(0, "SECTION"), g(2, "HEADER");
  g(9, "$ACADVER"), g(1, "AC1009");
  g(9, "$INSUNITS"), g(70, "4");  // millimetres
  if (!all.IsVoid()) {
    g(9, "$EXTMIN"), gn(10, all.CornerMin().X()), gn(20, all.CornerMin().Y()), gn(30, all.CornerMin().Z());
    g(9, "$EXTMAX"), gn(10, all.CornerMax().X()), gn(20, all.CornerMax().Y()), gn(30, all.CornerMax().Z());
  }
  g(0, "ENDSEC");
  g(0, "SECTION"), g(2, "TABLES");
  g(0, "TABLE"), g(2, "LTYPE"), g(70, "1");
  g(0, "LTYPE"), g(2, "CONTINUOUS"), g(70, "0"), g(3, "Solid line"), g(72, "65"), g(73, "0"), g(40, "0");
  g(0, "ENDTAB");
  g(0, "TABLE"), g(2, "LAYER"), g(70, QString::number(layers.size() + 1));
  g(0, "LAYER"), g(2, "0"), g(70, "0"), g(62, "7"), g(6, "CONTINUOUS");
  for (const QString& l : layers) g(0, "LAYER"), g(2, l), g(70, "0"), g(62, QString::number(layerColor.value(l))), g(6, "CONTINUOUS");
  g(0, "ENDTAB");
  g(0, "ENDSEC");
  // each part a block (a component in SketchUp), its faces on layer 0 so they take the insert's layer and colour
  QStringList blocks;
  g(0, "SECTION"), g(2, "BLOCKS");
  for (int i = 0; i < parts.size(); ++i) {
    const QString b = QString("P%1_%2").arg(i + 1, 3, 10, QChar('0')).arg(dxfName(layerOf[i])).left(31);
    blocks << b;
    g(0, "BLOCK"), g(8, "0"), g(2, b), g(70, "0"), gn(10, 0), gn(20, 0), gn(30, 0), g(3, b);
    // sides between two triangles of one face of the solid are hidden (edge flags), so only the real edges show
    const Mesh& pm = parts[i];
    const bool known = pm.face.size() == pm.tris.size();
    auto surfOf = [&pm](int f) { return f >= 0 && f < pm.surf.size() ? pm.surf[f] : f; };
    QHash<quint64, QVector<int>> side;
    auto ekey = [](int a, int b) { return (quint64(quint32(std::min(a, b))) << 32) | quint32(std::max(a, b)); };
    if (known)
      for (int k = 0; k < pm.tris.size(); ++k)
        for (int e = 0; e < 3; ++e) side[ekey(pm.tris[k][e], pm.tris[k][(e + 1) % 3])] << k;
    for (int k = 0; k < pm.tris.size(); ++k) {
      const auto& t = pm.tris[k];
      const gp_Pnt &a = pm.pts[t[0]], &bb = pm.pts[t[1]], &c = pm.pts[t[2]];
      int hide = 0;
      if (known)
        for (int e = 0; e < 3; ++e) {
          bool inner = false;
          for (int o : side.value(ekey(t[e], t[(e + 1) % 3])))
            if (o != k && surfOf(pm.face[o]) == surfOf(pm.face[k])) inner = true;
          if (inner) hide |= e == 0 ? 1 : e == 1 ? 2 : 8;  // a-b, b-c, and c-a (the 4th side: the 3rd is c-c)
        }
      g(0, "3DFACE"), g(8, "0"), g(62, "0");  // colour by block
      if (hide) g(70, QString::number(hide));
      gn(10, a.X()), gn(20, a.Y()), gn(30, a.Z());
      gn(11, bb.X()), gn(21, bb.Y()), gn(31, bb.Z());
      gn(12, c.X()), gn(22, c.Y()), gn(32, c.Z());
      gn(13, c.X()), gn(23, c.Y()), gn(33, c.Z());
    }
    g(0, "ENDBLK"), g(8, "0");
  }
  // the pieces of one part (each a closed solid) as blocks inside the part's block: SketchUp sees each piece as a solid
  QVector<QPair<int, int>> runs;  // [first, last) pieces of each part
  for (int i = 0; i < parts.size();) {
    int j = i + 1;
    while (parts[i].group >= 0 && j < parts.size() && parts[j].group == parts[i].group) ++j;
    runs.push_back({i, j});
    i = j;
  }
  QStringList outer;
  for (const auto& r : runs) {
    if (r.second - r.first == 1) {
      outer << blocks[r.first];
      continue;
    }
    const QString b = QString("G%1_%2").arg(r.first + 1, 3, 10, QChar('0')).arg(dxfName(parts[r.first].part.isEmpty() ? parts[r.first].name : parts[r.first].part)).left(31);
    outer << b;
    g(0, "BLOCK"), g(8, "0"), g(2, b), g(70, "0"), gn(10, 0), gn(20, 0), gn(30, 0), g(3, b);
    for (int k = r.first; k < r.second; ++k) g(0, "INSERT"), g(8, layerOf[k]), g(62, "256"), g(2, blocks[k]), gn(10, 0), gn(20, 0), gn(30, 0);
    g(0, "ENDBLK"), g(8, "0");
  }
  g(0, "ENDSEC");
  g(0, "SECTION"), g(2, "ENTITIES");
  for (int k = 0; k < runs.size(); ++k)
    g(0, "INSERT"), g(8, runs[k].second - runs[k].first == 1 ? layerOf[runs[k].first] : QString("0")), g(62, "256"), g(2, outer[k]), gn(10, 0), gn(20, 0),
        gn(30, 0);
  g(0, "ENDSEC");
  g(0, "EOF");
  out.flush();
  if (out.status() == QTextStream::Ok && file.commit()) return true;
  if (err) *err = file.errorString();
  return false;
}

}  // namespace MeshImport

// ---------------------------------------------------------------- SketchUp through the ChangCAD import extension
namespace MeshImport {

void faceLoops(const Mesh& m, QVector<QVector<QVector<int>>>& flat, QVector<QVector<int>>& tris, QVector<QVector<int>>& curved) {
  flat.clear(), tris.clear(), curved.clear();
  auto all = [&](const QVector<int>& T) {
    QVector<int> v;
    v.reserve(3 * T.size());
    for (int t : T) v << m.tris[t][0] << m.tris[t][1] << m.tris[t][2];
    return v;
  };
  if (m.face.size() != m.tris.size()) {
    QVector<int> T(m.tris.size());
    std::iota(T.begin(), T.end(), 0);
    if (!T.isEmpty()) curved << all(T);
    return;
  }
  QMap<int, QVector<int>> byFace;
  for (int i = 0; i < m.tris.size(); ++i) byFace[m.face[i]] << i;
  auto ekey = [](int a, int b) { return (quint64(quint32(std::min(a, b))) << 32) | quint32(std::max(a, b)); };
  for (auto it = byFace.cbegin(); it != byFace.cend(); ++it) {
    const QVector<int>& T = it.value();
    const int fid = it.key();
    if (!(fid >= 0 && fid < m.flat.size() && m.flat[fid])) {
      curved << all(T);
      continue;
    }
    // the sides used by one triangle of the face: its edge, in the triangles' own direction
    QHash<quint64, int> uses;
    gp_XYZ N(0, 0, 0);
    for (int t : T) {
      const auto& tr = m.tris[t];
      for (int k = 0; k < 3; ++k) ++uses[ekey(tr[k], tr[(k + 1) % 3])];
      N += gp_Vec(m.pts[tr[0]], m.pts[tr[1]]).Crossed(gp_Vec(m.pts[tr[0]], m.pts[tr[2]])).XYZ();
    }
    QHash<int, QVector<int>> next;
    int sides = 0;
    for (int t : T) {
      const auto& tr = m.tris[t];
      for (int k = 0; k < 3; ++k)
        if (uses.value(ekey(tr[k], tr[(k + 1) % 3])) == 1) next[tr[k]] << tr[(k + 1) % 3], ++sides;
    }
    QVector<QVector<int>> loops;
    bool ok = N.Modulus() > 1e-12 && sides >= 3;
    while (ok && !next.isEmpty()) {
      const int start = next.cbegin().key();
      QVector<int> loop;
      int v = start;
      do {
        loop << v;
        auto nx = next.find(v);
        if (nx == next.end() || nx->isEmpty()) {
          ok = false;
          break;
        }
        const int w = nx->takeLast();
        if (nx->isEmpty()) next.erase(nx);
        v = w;
      } while (v != start && loop.size() <= sides);
      if (!ok || v != start || loop.size() < 3) {
        ok = false;
        break;
      }
      loops << loop;
    }
    if (!ok || loops.isEmpty()) {
      curved << all(T);  // as triangles (smoothed: no lines across it)
      continue;
    }
    // outer loops turn about the face's normal, holes the other way; each hole goes with the outer loop round it
    N.Normalize();
    auto area = [&](const QVector<int>& l) {
      gp_XYZ a(0, 0, 0);
      for (int i = 0; i < l.size(); ++i) a += m.pts[l[i]].XYZ().Crossed(m.pts[l[(i + 1) % l.size()]].XYZ());
      return a.Dot(N) / 2;
    };
    // a plane to test "inside" in: drop the normal's biggest axis
    const int ax = std::abs(N.X()) > std::abs(N.Y()) ? (std::abs(N.X()) > std::abs(N.Z()) ? 0 : 2) : (std::abs(N.Y()) > std::abs(N.Z()) ? 1 : 2);
    auto uv = [&](int v) {
      const gp_Pnt& p = m.pts[v];
      return ax == 0 ? QPointF(p.Y(), p.Z()) : ax == 1 ? QPointF(p.Z(), p.X()) : QPointF(p.X(), p.Y());
    };
    auto inside = [&](const QVector<int>& poly, const QPointF& q) {
      bool in = false;
      for (int i = 0, j = int(poly.size()) - 1; i < poly.size(); j = i++) {
        const QPointF a = uv(poly[i]), b = uv(poly[j]);
        if ((a.y() > q.y()) != (b.y() > q.y()) && q.x() < (b.x() - a.x()) * (q.y() - a.y()) / (b.y() - a.y()) + a.x()) in = !in;
      }
      return in;
    };
    QVector<QVector<int>> outers, holes;
    for (const QVector<int>& l : loops) (area(l) > 0 ? outers : holes) << l;
    if (outers.isEmpty()) {
      curved << all(T);
      continue;
    }
    QVector<QVector<QVector<int>>> faces;
    for (const QVector<int>& o : outers) faces << QVector<QVector<int>>{o};
    bool placed = true;
    for (const QVector<int>& h : holes) {
      int at = -1;
      if (faces.size() == 1) at = 0;
      else {
        // the hole's middle side point, a little way into the face
        const QPointF q = (uv(h[0]) + uv(h[1])) / 2;
        for (int k = 0; k < faces.size() && at < 0; ++k)
          if (inside(faces[k][0], q)) at = k;
      }
      if (at < 0) placed = false;
      else faces[at] << h;
    }
    if (!placed) {
      curved << all(T);
      continue;
    }
    for (const auto& f : faces) {
      flat << f;
      tris << (f.size() > 1 ? all(T) : QVector<int>());
    }
  }
}

namespace {
QString jsonText(const QString& s) {
  QString o;
  o.reserve(s.size() + 2);
  o += '"';
  for (QChar ch : s) {
    if (ch == '"' || ch == '\\') o += '\\', o += ch;
    else if (ch.unicode() < 32) o += QString("\\u%1").arg(ch.unicode(), 4, 16, QChar('0'));
    else o += ch;
  }
  o += '"';
  return o;
}
QString mm3(double v) {
  if (std::abs(v) < 5e-4) return "0";
  QString s = QString::number(v, 'f', 3);
  while (s.endsWith('0')) s.chop(1);
  if (s.endsWith('.')) s.chop(1);
  return s;
}
}  // namespace

bool writeCcsu(const QString& path, const QVector<Mesh>& parts, QString* err) {
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly)) {
    if (err) *err = file.errorString();
    return false;
  }
  QTextStream out(&file);
  out.setEncoding(QStringConverter::Utf8);
  // materials (one per material key) and tags (one per kind), each coloured as its first piece
  QStringList keys, tags;
  QHash<QString, int> matOf;
  QVector<QColor> matColor, tagColor;
  QStringList matNames;
  for (const Mesh& m : parts) {
    const QString k = partKey(m);
    if (!matOf.contains(k)) {
      matOf.insert(k, int(keys.size()));
      keys << k;
      matNames << (m.matName.isEmpty() ? k : m.matName);
      matColor << partColor(m);
    }
    if (!m.kind.isEmpty() && !tags.contains(m.kind)) tags << m.kind, tagColor << partColor(m);
  }
  auto rgba = [](const QColor& c) { return QString("[%1,%2,%3,%4]").arg(c.red()).arg(c.green()).arg(c.blue()).arg(c.alpha()); };
  out << "{\"format\":\"changcad-sketchup\",\"version\":1,\"unit\":\"mm\",\n\"materials\":[";
  for (int i = 0; i < keys.size(); ++i) out << (i ? ",\n" : "\n") << "{\"name\":" << jsonText(matNames[i]) << ",\"rgba\":" << rgba(matColor[i]) << "}";
  out << "],\n\"tags\":[";
  for (int i = 0; i < tags.size(); ++i) out << (i ? ",\n" : "\n") << "{\"name\":" << jsonText(tags[i]) << ",\"rgba\":" << rgba(tagColor[i]) << "}";
  out << "],\n\"parts\":[";
  for (int i = 0; i < parts.size();) {
    int j = i + 1;
    while (parts[i].group >= 0 && j < parts.size() && parts[j].group == parts[i].group) ++j;
    out << (i ? ",\n" : "\n") << "{\"name\":" << jsonText(parts[i].part.isEmpty() ? parts[i].name : parts[i].part) << ",\"pieces\":[";
    for (int k = i; k < j; ++k) {
      const Mesh& m = parts[k];
      QVector<QVector<QVector<int>>> flat;
      QVector<QVector<int>> tri, curved;
      faceLoops(m, flat, tri, curved);
      out << (k > i ? ",\n" : "\n") << "{\"name\":" << jsonText(m.name) << ",\"tag\":" << jsonText(m.kind) << ",\"mat\":" << matOf.value(partKey(m))
          << ",\"v\":[";
      for (int v = 0; v < m.pts.size(); ++v) out << (v ? "," : "") << mm3(m.pts[v].X()) << ',' << mm3(m.pts[v].Y()) << ',' << mm3(m.pts[v].Z());
      out << "],\"f\":[";
      auto list = [&](const QVector<int>& l) {
        out << '[';
        for (int q = 0; q < l.size(); ++q) out << (q ? "," : "") << l[q];
        out << ']';
      };
      for (int f = 0; f < flat.size(); ++f) {
        out << (f ? "," : "") << '[';
        for (int l = 0; l < flat[f].size(); ++l) out << (l ? "," : ""), list(flat[f][l]);
        out << ']';
      }
      out << "],\"ft\":{";
      bool first = true;
      for (int f = 0; f < flat.size(); ++f)
        if (!tri[f].isEmpty()) out << (std::exchange(first, false) ? "" : ",") << '"' << f << "\":", list(tri[f]);
      out << "},\"c\":[";
      for (int c = 0; c < curved.size(); ++c) out << (c ? "," : ""), list(curved[c]);
      out << "]}";
    }
    out << "]}";
    i = j;
  }
  out << "]}\n";
  out.flush();
  if (out.status() == QTextStream::Ok && file.commit()) return true;
  if (err) *err = file.errorString();
  return false;
}

}  // namespace MeshImport
