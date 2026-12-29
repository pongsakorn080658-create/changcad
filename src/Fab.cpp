#include "Fab.h"

#include <QFileInfo>
#include <QMap>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QSaveFile>
#include <QTextStream>
#include <algorithm>
#include <cmath>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GProp_GProps.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>

namespace Fab {
namespace {

bool structure(const QString& mat) {
  const QString m = mat.toLower();
  return m.contains("concrete") || m.contains("plaster") || m.contains("brick") || m.contains("ground") || m.contains("soil");
}
QString prefixOf(const QString& mat) {
  const QString m = mat.toLower();
  if (m.contains("glass")) return "G";
  if (m.contains("acp")) return "P";
  if (m.contains("steel") || m.contains("iron")) return "S";
  if (m.contains("alu")) return "A";
  if (m.contains("wood")) return "W";
  return "X";
}
double density(const QString& mat) {  // g/cm³
  const QString m = mat.toLower();
  if (m.contains("steel") || m.contains("iron")) return 7.85;
  if (m.contains("glass")) return 2.5;
  if (m.contains("acp")) return 1.4;
  if (m.contains("wood")) return 0.6;
  return 2.7;
}
QString n0(double v) { return QString::number(v, 'f', v == std::round(v) ? 0 : 1); }

using Poly = QVector<QPointF>;

// the edges seen along the projector as 2D polylines: the visible ones, and the hidden ones if asked
void hlr(const TopoDS_Shape& s, const HLRAlgo_Projector& P, QVector<Poly>& vis, QVector<Poly>* hid) {
  Bnd_Box bb;
  BRepBndLib::Add(s, bb);
  if (bb.IsVoid()) return;
  const double defl = std::clamp(std::sqrt(bb.SquareExtent()) * 0.0008, 0.05, 5.0);
  BRepMesh_IncrementalMesh(s, defl, Standard_False, 0.3, Standard_True);
  Handle(HLRBRep_PolyAlgo) a = new HLRBRep_PolyAlgo();
  a->Load(s);
  a->Projector(P);
  a->Update();
  HLRBRep_PolyHLRToShape h;
  h.Update(a);
  auto take = [&](const TopoDS_Shape& c, QVector<Poly>& out) {
    if (c.IsNull()) return;
    for (TopExp_Explorer e(c, TopAbs_EDGE); e.More(); e.Next()) {
      try {
        BRepAdaptor_Curve cv(TopoDS::Edge(e.Current()));
        Poly p;
        if (cv.GetType() == GeomAbs_Line) {
          const gp_Pnt a0 = cv.Value(cv.FirstParameter()), a1 = cv.Value(cv.LastParameter());
          p << QPointF(a0.X(), a0.Y()) << QPointF(a1.X(), a1.Y());
        } else {
          GCPnts_TangentialDeflection d(cv, 0.2, defl);
          for (int i = 1; i <= d.NbPoints(); ++i) p << QPointF(d.Value(i).X(), d.Value(i).Y());
        }
        if (p.size() >= 2) out << p;
      } catch (...) {
      }
    }
  };
  take(h.VCompound(), vis);
  take(h.OutLineVCompound(), vis);
  if (hid) {
    take(h.HCompound(), *hid);
    take(h.OutLineHCompound(), *hid);
  }
}

QRectF extent(const QVector<Poly>& ps) {
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  for (const Poly& p : ps)
    for (const QPointF& q : p) x0 = std::min(x0, q.x()), y0 = std::min(y0, q.y()), x1 = std::max(x1, q.x()), y1 = std::max(y1, q.y());
  return x1 < x0 ? QRectF() : QRectF(x0, y0, x1 - x0, y1 - y0);
}

HLRAlgo_Projector projector(const gp_Dir& eye, const gp_Dir& up) {
  gp_Vec r = gp_Vec(eye).Crossed(gp_Vec(up));
  if (r.Magnitude() < 1e-9) r = gp_Vec(eye).Crossed(std::abs(eye.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0));
  return HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), eye.Reversed(), gp_Dir(r)));
}

// a little DXF (R12, mm)
struct Dxf {
  QString out;
  QTextStream o{&out};
  Dxf() {
    o.setRealNumberPrecision(3);
    o.setRealNumberNotation(QTextStream::FixedNotation);
  }
  void line(const QString& l, QPointF a, QPointF b) {
    o << "0\nLINE\n8\n" << l << "\n10\n" << a.x() << "\n20\n" << a.y() << "\n30\n0.0\n11\n" << b.x() << "\n21\n" << b.y() << "\n31\n0.0\n";
  }
  void circle(const QString& l, QPointF c, double r) { o << "0\nCIRCLE\n8\n" << l << "\n10\n" << c.x() << "\n20\n" << c.y() << "\n30\n0.0\n40\n" << r << "\n"; }
  void text(const QString& l, QPointF p, double h, const QString& s, bool mid = false) {
    o << "0\nTEXT\n8\n" << l << "\n10\n" << p.x() << "\n20\n" << p.y() << "\n30\n0.0\n40\n" << h << "\n1\n" << s << "\n";
    if (mid) o << "72\n1\n73\n2\n11\n" << p.x() << "\n21\n" << p.y() << "\n31\n0.0\n";
  }
  bool save(const QString& path, QString* err) {
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
      if (err) *err = f.errorString();
      return false;
    }
    QTextStream t(&f);
    t << "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n";
    t << "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n3\n";
    int col = 7;
    for (const char* l : {"OUTLINE", "MARK", "TABLE"}) t << "0\nLAYER\n2\n" << l << "\n70\n0\n62\n" << col++ << "\n6\nCONTINUOUS\n";
    t << "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" << out << "0\nENDSEC\n0\nEOF\n";
    t.flush();
    if (!f.commit()) {
      if (err) *err = f.errorString();
      return false;
    }
    return true;
  }
};

QString sizeText(const Group& g) { return QString("%1 × %2 × %3").arg(n0(g.L), n0(g.W), n0(g.T)); }

}  // namespace

QVector<Group> markSolids(const Model& m, const QVector<int>& ids) {
  QVector<Group> gs;
  QMap<QString, int> at;
  for (const Body& b : m.bodies) {
    if (ids.isEmpty() ? !m.bodyShown(b) : !ids.contains(b.id)) continue;
    if (structure(b.mat) || !m.shape.contains(b.id)) continue;
    const TopoDS_Shape s = m.placedShape(b.id);
    if (s.IsNull()) continue;
    for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) {
      const TopoDS_Shape so = e.Current();
      GProp_GProps g;
      BRepGProp::VolumeProperties(so, g);
      const double v = std::abs(g.Mass());
      if (v < 1) continue;
      Bnd_OBB obb;
      BRepBndLib::AddOBB(so, obb, Standard_True, Standard_True, Standard_False);
      double d[3] = {2 * obb.XHSize(), 2 * obb.YHSize(), 2 * obb.ZHSize()};
      std::sort(d, d + 3, std::greater<double>());
      // alike: the same material, box (to 1 mm, thickness to 0.5 mm) and volume (to 1 cm³)
      const QString key = QString("%1|%2|%3|%4|%5").arg(b.mat).arg(std::lround(d[0])).arg(std::lround(d[1])).arg(std::lround(d[2] * 2)).arg(std::lround(v / 1000));
      int k = at.value(key, -1);
      if (k < 0) {
        Group ng;
        ng.mat = b.mat;
        ng.name = b.name;
        ng.L = std::round(d[0]), ng.W = std::round(d[1]), ng.T = std::round(d[2] * 2) / 2;
        ng.vol = v;
        ng.kg = v * density(b.mat) / 1e6;
        k = gs.size();
        at[key] = k;
        gs.push_back(ng);
      }
      gs[k].items.push_back({b.id, so});
      ++gs[k].qty;
    }
  }
  // marks: by material, the longest first
  std::stable_sort(gs.begin(), gs.end(), [](const Group& a, const Group& b) {
    const QString pa = prefixOf(a.mat), pb = prefixOf(b.mat);
    if (pa != pb) return pa < pb;
    if (std::abs(a.L - b.L) > 0.5) return a.L > b.L;
    if (std::abs(a.W - b.W) > 0.5) return a.W > b.W;
    return a.T > b.T;
  });
  QMap<QString, int> count;
  for (Group& g : gs) {
    const QString p = prefixOf(g.mat);
    g.mark = p + QString::number(++count[p]);
  }
  return gs;
}

bool exportElevation(const QVector<Group>& gs, const gp_Dir& eye, const gp_Dir& up, const QString& path, QString* err) {
  if (gs.isEmpty()) {
    if (err) *err = "ไม่มีชิ้นงานให้ทำรูปด้าน";
    return false;
  }
  const HLRAlgo_Projector P = projector(eye, up);
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  for (const Group& g : gs)
    for (const Item& it : g.items) bb.Add(all, it.s);
  QVector<Poly> vis;
  hlr(all, P, vis, nullptr);
  // each piece's mark at its middle
  struct Label {
    QPointF at;
    QString mark;
  };
  QVector<Label> labels;
  for (const Group& g : gs)
    for (const Item& it : g.items) {
      Bnd_Box b;
      BRepBndLib::Add(it.s, b);
      if (b.IsVoid()) continue;
      double x0, y0, z0, x1, y1, z1, u = 0, v = 0, wz = 0;
      b.Get(x0, y0, z0, x1, y1, z1);
      P.Project(gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), u, v, wz);
      labels.push_back({QPointF(u, v), g.mark});
    }
  const QRectF ext = extent(vis);
  if (ext.isNull()) {
    if (err) *err = "ทำเส้นรูปด้านไม่สำเร็จ";
    return false;
  }
  const double span = std::max(ext.width(), ext.height());
  if (QFileInfo(path).suffix().toLower() == "dxf") {
    Dxf d;
    for (const Poly& p : vis)
      for (int i = 0; i + 1 < p.size(); ++i) d.line("OUTLINE", p[i], p[i + 1]);
    const double th = std::clamp(span / 150, 20.0, 400.0);
    for (const Label& l : labels) {
      d.circle("MARK", l.at, th);
      d.text("MARK", l.at, th * 0.8, l.mark, true);
    }
    // the schedule to the right
    double y = ext.bottom();
    const double x = ext.right() + th * 4;
    d.text("TABLE", QPointF(x, y), th, "MARK  QTY  MATERIAL  SIZE L x W x T (mm)  KG EACH");
    for (const Group& g : gs) {
      y -= th * 1.6;
      d.text("TABLE", QPointF(x, y), th, QString("%1  %2  %3  %4  %5").arg(g.mark).arg(g.qty).arg(g.mat, sizeText(g)).arg(g.kg, 0, 'f', 2));
    }
    return d.save(path, err);
  }
  // PDF, A3 across: the drawing on the left, the schedule on the right
  QPdfWriter w(path);
  w.setPageSize(QPageSize(QPageSize::A3));
  w.setPageOrientation(QPageLayout::Landscape);
  w.setPageMargins(QMarginsF(8, 8, 8, 8), QPageLayout::Millimeter);
  w.setTitle("Elevation with piece marks");
  QPainter pt;
  if (!pt.begin(&w)) {
    if (err) *err = "เขียน PDF ไม่ได้";
    return false;
  }
  const double mm = w.width() / (420.0 - 16);
  const QRectF area(4 * mm, 14 * mm, 290 * mm, w.height() - 30 * mm);
  const double s = std::min(area.width() / std::max(1.0, ext.width()), area.height() / std::max(1.0, ext.height()));
  auto map = [&](QPointF q) { return QPointF(area.left() + (q.x() - ext.left()) * s, area.bottom() - (q.y() - ext.top()) * s); };
  QFont f = pt.font();
  f.setPixelSize(int(4.2 * mm));
  f.setBold(true);
  pt.setFont(f);
  const double scaleN = 1 / (s / mm);
  pt.drawText(QPointF(4 * mm, 8 * mm), QString("รูปด้านพร้อมเบอร์ชิ้น (สำหรับผลิต) · มาตราส่วนประมาณ 1:%1 · %2 ชิ้น %3 เบอร์")
                                         .arg(std::lround(scaleN))
                                         .arg(labels.size())
                                         .arg(gs.size()));
  pt.setPen(QPen(Qt::black, 0.18 * mm));
  for (const Poly& p : vis) {
    QPolygonF q;
    for (const QPointF& a : p) q << map(a);
    pt.drawPolyline(q);
  }
  f.setPixelSize(int(2.2 * mm));
  pt.setFont(f);
  const double r = 2.6 * mm;
  for (const Label& l : labels) {
    const QPointF c = map(l.at);
    pt.setPen(QPen(QColor(0xc0, 0x26, 0x26), 0.25 * mm));
    pt.setBrush(Qt::white);
    pt.drawEllipse(c, r, r);
    pt.drawText(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r), Qt::AlignCenter, l.mark);
  }
  // the schedule
  pt.setBrush(Qt::NoBrush);
  pt.setPen(QPen(Qt::black, 0.2 * mm));
  double x = 300 * mm, y = 14 * mm;
  const double rowH = 5.2 * mm;
  const double cw[5] = {14 * mm, 12 * mm, 26 * mm, 36 * mm, 16 * mm};
  auto row = [&](const QStringList& cells, bool head) {
    QFont rf = pt.font();
    rf.setBold(head);
    rf.setPixelSize(int(2.6 * mm));
    pt.setFont(rf);
    double cx = x;
    for (int i = 0; i < 5; ++i) {
      pt.drawRect(QRectF(cx, y, cw[i], rowH));
      pt.drawText(QRectF(cx + 1 * mm, y, cw[i] - 2 * mm, rowH), Qt::AlignVCenter | Qt::AlignLeft, cells.value(i));
      cx += cw[i];
    }
    y += rowH;
  };
  row({"เบอร์", "จำนวน", "วัสดุ", "ขนาด ย×ก×น มม.", "กก./ชิ้น"}, true);
  for (const Group& g : gs) {
    if (y + rowH > w.height() - 6 * mm) {
      w.newPage();
      y = 14 * mm;
      row({"เบอร์", "จำนวน", "วัสดุ", "ขนาด ย×ก×น มม.", "กก./ชิ้น"}, true);
    }
    row({g.mark, QString::number(g.qty), g.mat, sizeText(g), QString::number(g.kg, 'f', 2)}, false);
  }
  pt.end();
  return true;
}

bool exportPieceSheets(const QVector<Group>& gs, const QString& path, QString* err) {
  if (gs.isEmpty()) {
    if (err) *err = "ไม่มีชิ้นงาน";
    return false;
  }
  QPdfWriter w(path);
  w.setPageSize(QPageSize(QPageSize::A4));
  w.setPageOrientation(QPageLayout::Landscape);
  w.setPageMargins(QMarginsF(8, 8, 8, 8), QPageLayout::Millimeter);
  w.setTitle("Piece drawings");
  QPainter pt;
  if (!pt.begin(&w)) {
    if (err) *err = "เขียน PDF ไม่ได้";
    return false;
  }
  const double mm = w.width() / (297.0 - 16);
  bool first = true;
  for (const Group& g : gs) {
    if (!first) w.newPage();
    first = false;
    const TopoDS_Shape& s = g.items.first().s;
    // the piece's own axes: along its length, its width, its thickness
    Bnd_OBB obb;
    BRepBndLib::AddOBB(s, obb, Standard_True, Standard_True, Standard_False);
    struct Ax {
      gp_Dir d;
      double h;
    };
    Ax ax[3] = {{gp_Dir(obb.XDirection()), obb.XHSize()}, {gp_Dir(obb.YDirection()), obb.YHSize()}, {gp_Dir(obb.ZDirection()), obb.ZHSize()}};
    std::sort(ax, ax + 3, [](const Ax& a, const Ax& b) { return a.h > b.h; });
    const gp_Dir aL = ax[0].d, aW = ax[1].d, aT = ax[2].d;
    // front: across its face (L across, W up) · top: L across, T up · end: W across, T up
    struct View {
      QString name;
      HLRAlgo_Projector P;
      QVector<Poly> vis, hid;
      QRectF ext;
    };
    View vs[3] = {{"ด้านหน้า", HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), aT, aL)), {}, {}, {}},
                  {"ด้านบน", HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), aW.Reversed(), aL)), {}, {}, {}},
                  {"ด้านข้าง", HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), aL, aW.Reversed())), {}, {}, {}}};
    for (View& v : vs) {
      hlr(s, v.P, v.vis, &v.hid);
      QVector<Poly> both = v.vis;
      both += v.hid;
      v.ext = extent(both);
    }
    // one scale for all three: front top-left, top under it, end to the right
    const QRectF fr(10 * mm, 24 * mm, 190 * mm, 95 * mm), tr(10 * mm, 135 * mm, 190 * mm, 50 * mm), sr(215 * mm, 24 * mm, 60 * mm, 95 * mm);
    const QRectF boxes[3] = {fr, tr, sr};
    // front and top on one scale (they line up along the length); the end view on its own, as large as it fits
    double sc = 1e300, scEnd = 1e300;
    for (int i = 0; i < 2; ++i)
      if (!vs[i].ext.isNull())
        sc = std::min({sc, boxes[i].width() / std::max(1.0, vs[i].ext.width()), boxes[i].height() / std::max(1.0, vs[i].ext.height())});
    if (!vs[2].ext.isNull()) scEnd = std::min(boxes[2].width() / std::max(1.0, vs[2].ext.width()), boxes[2].height() / std::max(1.0, vs[2].ext.height()));
    if (sc > 1e299) sc = scEnd;
    if (sc > 1e299) continue;
    if (scEnd > 1e299) scEnd = sc;
    const double sc0 = sc;
    QFont f = pt.font();
    f.setPixelSize(int(4.2 * mm));
    f.setBold(true);
    pt.setFont(f);
    pt.setPen(Qt::black);
    pt.drawText(QPointF(0, 6 * mm), QString("ชิ้น %1 · จำนวน %2 ชิ้น · %3").arg(g.mark).arg(g.qty).arg(g.mat));
    f.setPixelSize(int(3 * mm));
    f.setBold(false);
    pt.setFont(f);
    pt.drawText(QPointF(0, 12 * mm), QString("ขนาด %1 มม. · เนื้อ %2 ซม³ · %3 กก./ชิ้น · รวม %4 กก. · จาก %5 · มาตราส่วนประมาณ 1:%6")
                                       .arg(sizeText(g))
                                       .arg(g.vol / 1000, 0, 'f', 0)
                                       .arg(g.kg, 0, 'f', 2)
                                       .arg(g.kg * g.qty, 0, 'f', 1)
                                       .arg(g.name)
                                       .arg(std::lround(1 / (sc / mm))));
    for (int i = 0; i < 3; ++i) {
      const View& v = vs[i];
      if (v.ext.isNull()) continue;
      const QRectF& bx = boxes[i];
      const double sc = i == 2 ? scEnd : sc0;
      const QPointF o(bx.left() + (bx.width() - v.ext.width() * sc) / 2, bx.top() + (bx.height() + v.ext.height() * sc) / 2);
      auto map = [&](QPointF q) { return QPointF(o.x() + (q.x() - v.ext.left()) * sc, o.y() - (q.y() - v.ext.top()) * sc); };
      pt.setPen(QPen(QColor(0x9a, 0xa3, 0xae), 0.15 * mm, Qt::DashLine));
      for (const Poly& p : v.hid) {
        QPolygonF q;
        for (const QPointF& a : p) q << map(a);
        pt.drawPolyline(q);
      }
      pt.setPen(QPen(Qt::black, 0.25 * mm));
      for (const Poly& p : v.vis) {
        QPolygonF q;
        for (const QPointF& a : p) q << map(a);
        pt.drawPolyline(q);
      }
      // overall sizes: across under the view, up on its left
      const QPointF a = map(v.ext.bottomLeft()), b = map(v.ext.topRight());  // y flipped: bottomLeft is the top on paper
      const double x0 = std::min(a.x(), b.x()), x1 = std::max(a.x(), b.x()), y0 = std::min(a.y(), b.y()), y1 = std::max(a.y(), b.y());
      pt.setPen(QPen(QColor(0x25, 0x63, 0xeb), 0.15 * mm));
      const double dy = y1 + 5 * mm, dx = x0 - 5 * mm;
      pt.drawLine(QPointF(x0, dy), QPointF(x1, dy));
      pt.drawLine(QPointF(x0, dy - 1.5 * mm), QPointF(x0, dy + 1.5 * mm));
      pt.drawLine(QPointF(x1, dy - 1.5 * mm), QPointF(x1, dy + 1.5 * mm));
      pt.drawLine(QPointF(dx, y0), QPointF(dx, y1));
      pt.drawLine(QPointF(dx - 1.5 * mm, y0), QPointF(dx + 1.5 * mm, y0));
      pt.drawLine(QPointF(dx - 1.5 * mm, y1), QPointF(dx + 1.5 * mm, y1));
      f.setPixelSize(int(2.8 * mm));
      pt.setFont(f);
      pt.drawText(QRectF(x0, dy + 0.5 * mm, x1 - x0, 4 * mm), Qt::AlignHCenter | Qt::AlignTop, n0(std::round(v.ext.width())));
      pt.save();
      pt.translate(dx - 1 * mm, (y0 + y1) / 2);
      pt.rotate(-90);
      pt.drawText(QRectF(-30 * mm, -4 * mm, 60 * mm, 4 * mm), Qt::AlignHCenter | Qt::AlignBottom, n0(std::round(v.ext.height())));
      pt.restore();
      pt.setPen(Qt::black);
      pt.drawText(QPointF(bx.left(), bx.top() - 2 * mm), i == 2 && std::abs(scEnd - sc0) > 1e-9 ? QString("%1 (ขยาย 1:%2)").arg(v.name).arg(std::max(1L, std::lround(1 / (scEnd / mm)))) : v.name);
    }
  }
  pt.end();
  return true;
}

void viewEdges(const TopoDS_Shape& s, const gp_Ax2& view, QVector<QVector<QPointF>>& vis, QVector<QVector<QPointF>>* hid) {
  hlr(s, HLRAlgo_Projector(view), vis, hid);
}

}  // namespace Fab
