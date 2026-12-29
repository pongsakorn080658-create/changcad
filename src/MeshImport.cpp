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

#include <gp_GTrsf.hxx>
#include <QSaveFile>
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

int tidyForExport(Mesh& m, double tol) {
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
  tris.reserve(m.tris.size());
  int dropped = 0;
  for (const auto& t : m.tris) {
    const std::array<int, 3> k{map[t[0]], map[t[1]], map[t[2]]};
    if (k[0] == k[1] || k[1] == k[2] || k[0] == k[2]) {
      ++dropped;
      continue;
    }
    const gp_Pnt &a = pts[k[0]], &b = pts[k[1]], &c = pts[k[2]];
    const double longest = std::max({a.Distance(b), b.Distance(c), c.Distance(a)});
    const double area2 = gp_Vec(a, b).Crossed(gp_Vec(a, c)).Magnitude();
    if (longest <= 0 || area2 / longest < tol) {  // a sliver: its tip lies within tol of its long side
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
  }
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
        << i << "-vtx\"><input semantic=\"POSITION\" source=\"#g" << i << "-pos\"/></vertices><triangles material=\"surface\" count=\""
        << m.tris.size() << "\"><input semantic=\"VERTEX\" source=\"#g" << i << "-vtx\" offset=\"0\"/><p>";
    for (int k = 0; k < m.tris.size(); ++k) {
      const auto& t = m.tris[k];
      out << (k ? " " : "") << t[0] << ' ' << t[1] << ' ' << t[2];
    }
    out << "</p></triangles></mesh></geometry>\n";
  }
  out << "</library_geometries>\n<library_visual_scenes><visual_scene id=\"Scene\" name=\"ChangCAD\">\n";
  // every part keeps its place: its points are already where they are in the model (no node matrix)
  for (int i = 0; i < parts.size(); ++i)
    out << "<node id=\"n" << i << "\" name=\"" << xmlText(parts[i].name) << "\" type=\"NODE\"><instance_geometry url=\"#g" << i
        << "\"><bind_material><technique_common><instance_material symbol=\"surface\" target=\"#mat" << matOf.value(partKey(parts[i]))
        << "\"/></technique_common></bind_material></instance_geometry></node>\n";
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
    const QString l = dxfName(m.mat.isEmpty() ? "CHANGCAD" : m.mat);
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
    for (const auto& t : parts[i].tris) {
      const gp_Pnt &a = parts[i].pts[t[0]], &bb = parts[i].pts[t[1]], &c = parts[i].pts[t[2]];
      g(0, "3DFACE"), g(8, "0"), g(62, "0");  // colour by block
      gn(10, a.X()), gn(20, a.Y()), gn(30, a.Z());
      gn(11, bb.X()), gn(21, bb.Y()), gn(31, bb.Z());
      gn(12, c.X()), gn(22, c.Y()), gn(32, c.Z());
      gn(13, c.X()), gn(23, c.Y()), gn(33, c.Z());
    }
    g(0, "ENDBLK"), g(8, "0");
  }
  g(0, "ENDSEC");
  g(0, "SECTION"), g(2, "ENTITIES");
  for (int i = 0; i < parts.size(); ++i) g(0, "INSERT"), g(8, layerOf[i]), g(62, "256"), g(2, blocks[i]), gn(10, 0), gn(20, 0), gn(30, 0);
  g(0, "ENDSEC");
  g(0, "EOF");
  out.flush();
  if (out.status() == QTextStream::Ok && file.commit()) return true;
  if (err) *err = file.errorString();
  return false;
}

}  // namespace MeshImport
