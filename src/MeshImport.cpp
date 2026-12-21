// ChangCAD - COLLADA (.dae) and OBJ readers for models exported from SketchUp and other modellers.
#include "MeshImport.h"

#include <QFile>
#include <QFileInfo>
#include <QDir>
#include <QHash>
#include <QSet>
#include <QTextStream>
#include <QXmlStreamReader>

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include <gp_Trsf.hxx>
#include <gp_Ax1.hxx>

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
  tris.reserve(m.tris.size());
  for (const auto& t : m.tris) {
    std::array<int, 3> n{map[t[0]], map[t[1]], map[t[2]]};
    if (n[0] == n[1] || n[1] == n[2] || n[0] == n[2]) continue;
    std::array<int, 3> s = n;
    std::sort(s.begin(), s.end());  // the same corners either way round: a face and its back
    QByteArray key(reinterpret_cast<const char*>(s.data()), sizeof(s));
    if (seen.contains(key)) continue;
    seen.insert(key);
    tris.push_back(n);
  }
  m.pts = pts;
  m.tris = tris;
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
  gp_Trsf nodeTrsf(int node) const {
    gp_Trsf t;
    for (int k : n[size_t(node)].kids) {
      const XNode& e = n[size_t(k)];
      QString s = e.text;
      s.replace('\n', ' ').replace('\r', ' ').replace('\t', ' ');
      const QVector<double> v = nums(s);
      gp_Trsf m;
      if (e.tag == "matrix" && v.size() >= 16) {
        m.SetValues(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
      } else if (e.tag == "translate" && v.size() >= 3) {
        m.SetTranslation(gp_Vec(v[0], v[1], v[2]));
      } else if (e.tag == "rotate" && v.size() >= 4) {
        gp_Vec a(v[0], v[1], v[2]);
        if (a.Magnitude() < 1e-12) continue;
        m.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(a)), v[3] * M_PI / 180);
      } else if (e.tag == "scale" && v.size() >= 3) {
        if (std::abs(v[0] - v[1]) < 1e-9 && std::abs(v[1] - v[2]) < 1e-9) {
          m.SetScale(gp_Pnt(0, 0, 0), v[0]);
        } else {
          m.SetValues(v[0], 0, 0, 0, 0, v[1], 0, 0, 0, 0, v[2], 0);
        }
      } else {
        continue;
      }
      t = t * m;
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
  void addGeometry(int geo, const gp_Trsf& t, const QHash<QString, QString>& bind, Mesh& out, QColor& col) const {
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
    for (int i = 0; i < nv; ++i) out.pts.push_back(gp_Pnt(pos[i * stride], pos[i * stride + 1], pos[i * stride + 2]).Transformed(t));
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
        out.tris.push_back({base + a, base + b, base + c});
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
          for (int j = 1; j + 1 < m; ++j) tri(vi(p, c), vi(p, c + j), vi(p, c + j + 1));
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
          } else {
            for (int j = 1; j + 1 < m; ++j) tri(vi(p, 0), vi(p, j), vi(p, j + 1));
          }
        }
      }
    }
  }
  // everything under a node (its geometry, its child nodes, the components it places)
  void collect(int node, const gp_Trsf& parent, Mesh& out, QColor& col, int depth) const {
    if (depth > 64) return;
    const gp_Trsf t = parent * nodeTrsf(node);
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
  gp_Trsf at = top;
  while (roots.size() == 1 && d.children(roots[0], "instance_node").isEmpty()) {
    const QVector<int> kids = d.children(roots[0], "node");
    if (kids.isEmpty()) break;
    at = at * d.nodeTrsf(roots[0]);
    roots = kids;
  }
  // loose geometry on the wrapper itself
  const bool many = roots.size() > 400;  // a huge scene comes in as one part
  Mesh all;
  all.name = QFileInfo(path).completeBaseName();
  QColor allCol;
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
      gp_Trsf noKids = at;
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
    if (many) {
      d.collect(r, at, all, allCol, 0);
      continue;
    }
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
  if (many && !all.tris.isEmpty()) {
    all.color = allCol;
    out.push_back(all);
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
  // very many small objects: join into one part so the model stays light
  if (out.size() > 400) {
    Mesh all;
    all.name = QFileInfo(path).completeBaseName();
    for (const Mesh& m : out) {
      const int base = int(all.pts.size());
      all.pts += m.pts;
      for (const auto& t : m.tris) all.tris.push_back({t[0] + base, t[1] + base, t[2] + base});
      if (!all.color.isValid()) all.color = m.color;
    }
    out = {all};
  }
  return true;
}

}  // namespace MeshImport
