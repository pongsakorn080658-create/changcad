// ChangCAD - aluminium windows: production (cut list with saw angles and holes, bar cutting plans, composite sheet
// nesting, hardware and glass, shop drawings per piece, exported as PDF / DXF / CSV), the profile library with
// weights, the wind check for mullions, and the frame divider and corner commands.
#include "MainWindow.h"
#include "Alu.h"
#include "Build.h"
#include "Kits.h"
#include "Viewer.h"

#include <QApplication>
#include <QComboBox>
#include <QDate>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSettings>
#include <QSplitter>
#include <QStandardPaths>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

namespace {

QString n0(double v) { return QString::number(v, 'f', std::abs(v - std::round(v)) < 0.05 ? 0 : 1); }
QString nf(double v, int d) { return QString::number(v, 'f', d); }

const QColor INK(0x22, 0x26, 0x2e), MUTED(0x6b, 0x72, 0x80), DIMC(0x25, 0x46, 0xf0), BAD(0xc6, 0x28, 0x28), GOOD(0x1b, 0x87, 0x4b);

QFont px(double size, bool bold = false) {
  QFont f("IBM Plex Sans Thai");
  f.setPixelSize(std::max(1, int(std::lround(size))));
  f.setBold(bold);
  return f;
}

// A4 landscape at 96 dpi: every printed page is drawn in these units, on screen and in the PDF
const QSizeF PAGE(1123, 794);

// ---------------------------------------------------------------- a widget that draws with a function
class Canvas : public QWidget {
 public:
  std::function<double(double)> heightFor = [](double) { return 400.0; };
  std::function<void(QPainter&, double)> draw;
  void refresh() {
    setMinimumHeight(int(std::ceil(heightFor(std::max(200, width())))));
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter g(this);
    g.setRenderHint(QPainter::Antialiasing);
    g.fillRect(rect(), QColor(0xf4, 0xf5, 0xf7));
    if (draw) draw(g, width());
  }
  void resizeEvent(QResizeEvent*) override { setMinimumHeight(int(std::ceil(heightFor(std::max(200, width()))))); }
};

QScrollArea* scrolled(Canvas* c) {
  QScrollArea* s = new QScrollArea;
  s->setWidget(c);
  s->setWidgetResizable(true);
  s->setFrameShape(QFrame::NoFrame);
  return s;
}

// ---------------------------------------------------------------- dimension lines
void dimH(QPainter& g, double x0, double x1, double y, const QString& t, double fs = 11) {
  g.save();
  g.setPen(QPen(DIMC, 0.8));
  g.drawLine(QPointF(x0, y), QPointF(x1, y));
  for (double x : {x0, x1}) {
    g.drawLine(QPointF(x, y - 5), QPointF(x, y + 5));
    g.drawLine(QPointF(x - 3, y + 3), QPointF(x + 3, y - 3));
  }
  g.setFont(px(fs));
  g.drawText(QRectF(std::min(x0, x1) - 40, y - fs - 6, std::abs(x1 - x0) + 80, fs + 4), Qt::AlignHCenter | Qt::AlignBottom, t);
  g.restore();
}
void dimV(QPainter& g, double y0, double y1, double x, const QString& t, double fs = 11) {
  g.save();
  g.setPen(QPen(DIMC, 0.8));
  g.drawLine(QPointF(x, y0), QPointF(x, y1));
  for (double y : {y0, y1}) {
    g.drawLine(QPointF(x - 5, y), QPointF(x + 5, y));
    g.drawLine(QPointF(x - 3, y + 3), QPointF(x + 3, y - 3));
  }
  g.setFont(px(fs));
  g.translate(x - 4, (y0 + y1) / 2);
  g.rotate(-90);
  g.drawText(QRectF(-80, -fs - 4, 160, fs + 4), Qt::AlignHCenter | Qt::AlignBottom, t);
  g.restore();
}

// ---------------------------------------------------------------- sections
QPainterPath sectionPath(const QVector<SkShape>& loops) {
  QPainterPath p;
  p.setFillRule(Qt::OddEvenFill);
  for (const SkShape& s : loops) {
    QVector<QPointF> pts = Build::loopPoints(s);
    if (pts.size() < 3) continue;
    p.addPolygon(QPolygonF(pts));
    p.closeSubpath();
  }
  return p;
}

// the section fitted in r (y up), with its overall sizes
void drawSection(QPainter& g, const QRectF& r, const QVector<SkShape>& loops, bool dims, const QColor& fill = QColor(0xb9, 0xc0, 0xc9)) {
  QPainterPath p = sectionPath(loops);
  QRectF b = p.boundingRect();
  if (b.width() <= 0 || b.height() <= 0) return;
  const double m = dims ? 30 : 3;
  QRectF area = r.adjusted(m, 6, -6, -m);
  const double s = std::min(area.width() / b.width(), area.height() / b.height());
  QTransform t;
  t.translate(area.center().x(), area.center().y());
  t.scale(s, -s);
  t.translate(-b.center().x(), -b.center().y());
  g.save();
  g.setPen(QPen(INK, dims ? 1.0 : 0.6));
  g.setBrush(fill);
  g.drawPath(t.map(p));
  if (dims) {
    QRectF tb = t.mapRect(b);
    dimH(g, tb.left(), tb.right(), tb.bottom() + 18, n0(b.width()));
    dimV(g, tb.top(), tb.bottom(), tb.left() - 18, n0(b.height()));
  }
  g.restore();
}

QPixmap sectionIcon(const QVector<SkShape>& loops, int size) {
  QPixmap pm(size, size);
  pm.fill(Qt::transparent);
  QPainter g(&pm);
  g.setRenderHint(QPainter::Antialiasing);
  drawSection(g, QRectF(0, 0, size, size), loops, false, QColor(0x9a, 0xa3, 0xae));
  return pm;
}

// ---------------------------------------------------------------- a small DXF writer (R12, mm)
struct Dxf {
  QString out;
  QStringList layers;
  QTextStream o{&out};
  Dxf(const QStringList& ls) : layers(ls) {
    o.setRealNumberPrecision(4);
    o.setRealNumberNotation(QTextStream::FixedNotation);
  }
  void line(const QString& l, QPointF a, QPointF b) {
    o << "0\nLINE\n8\n" << l << "\n10\n" << a.x() << "\n20\n" << a.y() << "\n30\n0.0\n11\n" << b.x() << "\n21\n" << b.y() << "\n31\n0.0\n";
  }
  void poly(const QString& l, const QVector<QPointF>& p, bool closed = true) {
    for (int i = 0; i + 1 < p.size() + (closed ? 1 : 0); ++i) line(l, p[i], p[(i + 1) % p.size()]);
  }
  void rect(const QString& l, const QRectF& r) { poly(l, {r.topLeft(), r.topRight(), r.bottomRight(), r.bottomLeft()}); }
  void circle(const QString& l, QPointF c, double r) {
    o << "0\nCIRCLE\n8\n" << l << "\n10\n" << c.x() << "\n20\n" << c.y() << "\n30\n0.0\n40\n" << r << "\n";
  }
  void text(const QString& l, QPointF p, double h, const QString& s) {
    o << "0\nTEXT\n8\n" << l << "\n10\n" << p.x() << "\n20\n" << p.y() << "\n30\n0.0\n40\n" << h << "\n1\n" << s << "\n";
  }
  bool save(const QString& path, QString* err) {
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
      if (err) *err = f.errorString();
      return false;
    }
    QTextStream t(&f);
    t << "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n";
    t << "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n" << layers.size() << "\n";
    int col = 1;
    for (const QString& l : layers) t << "0\nLAYER\n2\n" << l << "\n70\n0\n62\n" << (l == "CUT" ? 7 : col++) << "\n6\nCONTINUOUS\n";
    t << "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" << out << "0\nENDSEC\n0\nEOF\n";
    t.flush();
    if (!f.commit()) {
      if (err) *err = f.errorString();
      return false;
    }
    return true;
  }
};

// ASCII only in DXF text: Thai names become the section spec / mark
QString ascii(QString s) {
  s.replace(QChar(0x00d7), 'x');
  s.replace(QChar(0x00b0), "d");
  QString o;
  for (QChar c : s) o += c.unicode() < 128 ? c : QChar('_');
  return o;
}

// ---------------------------------------------------------------- a printed table with page breaks
struct Table {
  QStringList head;
  QVector<double> widths;  // fractions
  QVector<QStringList> rows;
  QVector<int> right;      // right-aligned columns
};
// draws rows from `from` that fit in r; returns the next row
int drawTable(QPainter& g, const QRectF& r, const Table& t, int from, double rowH = 21) {
  double sum = 0;
  for (double w : t.widths) sum += w;
  QVector<double> xs{r.left()};
  for (double w : t.widths) xs.push_back(xs.last() + r.width() * w / sum);
  double y = r.top();
  auto row = [&](const QStringList& cells, bool head, int k) {
    if (head) g.fillRect(QRectF(r.left(), y, r.width(), rowH), QColor(0xe6, 0xe9, 0xee));
    else if (k % 2) g.fillRect(QRectF(r.left(), y, r.width(), rowH), QColor(0xf6, 0xf7, 0xf9));
    g.setFont(px(head ? 11.5 : 11.5, head));
    g.setPen(head ? INK : INK);
    for (int c = 0; c < cells.size() && c + 1 < xs.size(); ++c) {
      const bool rt = t.right.contains(c);
      g.drawText(QRectF(xs[c] + 5, y, xs[c + 1] - xs[c] - 10, rowH), (rt ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter,
                 g.fontMetrics().elidedText(cells[c], Qt::ElideRight, int(xs[c + 1] - xs[c] - 10)));
    }
    g.setPen(QPen(QColor(0xd5, 0xd9, 0xe0), 0.6));
    g.drawLine(QPointF(r.left(), y + rowH), QPointF(r.right(), y + rowH));
    y += rowH;
  };
  row(t.head, true, 0);
  int i = from;
  for (; i < t.rows.size() && y + rowH <= r.bottom(); ++i) row(t.rows[i], false, i);
  return i;
}

void pageFrame(QPainter& g, const QString& title, const QString& job, int page) {
  g.fillRect(QRectF(QPointF(0, 0), PAGE), Qt::white);
  g.setPen(QPen(INK, 1.0));
  g.setBrush(Qt::NoBrush);
  g.drawRect(QRectF(18, 18, PAGE.width() - 36, PAGE.height() - 36));
  g.setFont(px(18, true));
  g.drawText(QRectF(36, 26, 700, 32), Qt::AlignLeft | Qt::AlignVCenter, title);
  g.setFont(px(11));
  g.setPen(MUTED);
  g.drawText(QRectF(PAGE.width() - 536, 26, 500, 32), Qt::AlignRight | Qt::AlignVCenter,
             QString("%1 · %2 · หน้า %3").arg(job, QDate::currentDate().toString("dd/MM/yyyy")).arg(page));
}

// ---------------------------------------------------------------- shop drawing of one piece
void drawPiece(QPainter& g, const Alu::Piece& p, const Alu::SecProps& sp, const QString& job, int page, int pages) {
  g.fillRect(QRectF(QPointF(0, 0), PAGE), Qt::white);
  const QRectF fr(18, 18, PAGE.width() - 36, PAGE.height() - 36);
  g.setPen(QPen(INK, 1.2));
  g.setBrush(Qt::NoBrush);
  g.drawRect(fr);
  g.setFont(px(34, true));
  g.drawText(QRectF(fr.left() + 18, fr.top() + 10, 140, 50), Qt::AlignLeft | Qt::AlignVCenter, p.mark);
  g.setFont(px(16, true));
  g.drawText(QRectF(fr.left() + 130, fr.top() + 10, 700, 26), Qt::AlignLeft | Qt::AlignVCenter, p.sec);
  g.setFont(px(12));
  g.setPen(MUTED);
  g.drawText(QRectF(fr.left() + 130, fr.top() + 34, 900, 22), Qt::AlignLeft | Qt::AlignVCenter,
             QString("%1 · ตัด %2 ท่อน · จากชิ้น: %3").arg(p.spec).arg(p.qty).arg(p.from.join(", ")));

  // elevation: true length across the page, depth drawn at a readable size
  const double secH = sp.ok ? std::max(1.0, sp.box.height()) : 50, secW = sp.ok ? std::max(1.0, sp.box.width()) : 50;
  const double x0 = fr.left() + 80, x1 = fr.right() - 80;
  const double sL = (x1 - x0) / std::max(1.0, p.len);
  const double dh = std::clamp(secH * sL, 40.0, 120.0), sD = dh / secH;
  const double yt = fr.top() + 170, yb = yt + dh, yc = (yt + yb) / 2;
  auto offOf = [&](double ang) { return ang < 89.5 && ang > 1 ? std::min(dh / std::tan(ang * M_PI / 180), (x1 - x0) / 2.5) : 0.0; };
  const double oa = offOf(p.angA), ob = offOf(p.angB);
  QPolygonF poly{QPointF(x0, yb), QPointF(x1, yb), QPointF(x1 - ob, yt), QPointF(x0 + oa, yt)};
  g.setPen(QPen(INK, 1.4));
  g.setBrush(QColor(0xe8, 0xeb, 0xef));
  g.drawPolygon(poly);
  // walls seen from the side (dashed)
  if (sp.ok && secH > 10) {
    const double tw = std::clamp(2.0 * sD, 2.0, dh / 4);
    g.setPen(QPen(MUTED, 0.7, Qt::DashLine));
    g.drawLine(QPointF(x0 + oa * (dh - tw) / dh, yt + tw), QPointF(x1 - ob * (dh - tw) / dh, yt + tw));
    g.drawLine(QPointF(x0 + oa * tw / dh, yb - tw), QPointF(x1 - ob * tw / dh, yb - tw));
  }
  g.setFont(px(12, true));
  g.setPen(INK);
  g.drawText(QRectF(x0 - 70, yc - 30, 64, 22), Qt::AlignRight | Qt::AlignVCenter, "หัว A");
  g.drawText(QRectF(x1 + 6, yc - 30, 64, 22), Qt::AlignLeft | Qt::AlignVCenter, "หัว B");
  g.setFont(px(13, true));
  g.setPen(p.angA < 89.5 ? BAD : INK);
  g.drawText(QRectF(x0 - 70, yc - 6, 64, 22), Qt::AlignRight | Qt::AlignVCenter, n0(p.angA) + "°");
  g.setPen(p.angB < 89.5 ? BAD : INK);
  g.drawText(QRectF(x1 + 6, yc - 6, 64, 22), Qt::AlignLeft | Qt::AlignVCenter, n0(p.angB) + "°");

  // holes and notches
  QVector<double> stops{0};
  for (int k = 0; k < p.holes.size(); ++k) {
    const Alu::Hole& h = p.holes[k];
    const double cx = x0 + h.at * sL, cy = std::clamp(yc - h.off * sD, yt + 3, yb - 3);
    g.setPen(QPen(BAD, 1.1));
    g.setBrush(Qt::white);
    if (h.dia > 0 && h.slot > 0) {
      // a slot: a rounded strip, along the piece or across it
      const double r = std::max(3.0, h.dia / 2 * sL), half = h.slot / 2 * (h.slotAlong ? sL : sD);
      const QRectF sr = h.slotAlong ? QRectF(cx - half - r, cy - r, 2 * (half + r), 2 * r) : QRectF(cx - r, cy - half - r, 2 * r, 2 * (half + r));
      g.drawRoundedRect(sr, r, r);
    } else if (h.dia > 0) {
      const double r = std::max(3.0, h.dia / 2 * sL);
      g.drawEllipse(QPointF(cx, cy), r, r);
      g.drawLine(QPointF(cx - r - 3, cy), QPointF(cx + r + 3, cy));
      g.drawLine(QPointF(cx, cy - r - 3), QPointF(cx, cy + r + 3));
    } else {
      const double w = std::max(4.0, h.w * sL), hh = std::clamp(h.h * sD, 4.0, dh);
      g.drawRect(QRectF(cx - w / 2, cy - hh / 2, w, hh));
    }
    g.setFont(px(10, true));
    g.drawText(QRectF(cx - 12, yb + 2, 24, 14), Qt::AlignCenter, QString::number(k + 1));
    if (stops.isEmpty() || std::abs(stops.last() - h.at) > 0.5) stops.push_back(h.at);
  }
  stops.push_back(p.len);
  // dimensions: positions from end A, then the overall length (long point to long point)
  if (stops.size() > 2) {
    if (stops.size() <= 14) {
      for (int k = 0; k + 1 < stops.size(); ++k)
        dimH(g, x0 + stops[k] * sL, x0 + stops[k + 1] * sL, yt - 26, n0(stops[k + 1] - stops[k]), stops.size() > 9 ? 9.5 : 11);
    } else {
      dimH(g, x0, x0 + stops[1] * sL, yt - 26, n0(stops[1]));
      dimH(g, x0 + stops[stops.size() - 2] * sL, x1, yt - 26, n0(p.len - stops[stops.size() - 2]));
      g.setFont(px(11));
      g.setPen(DIMC);
      g.drawText(QRectF(x0, yt - 60, x1 - x0, 18), Qt::AlignCenter, QString("รู %1 รู ระยะดูในตาราง").arg(p.holes.size()));
    }
  }
  dimH(g, x0, x1, yb + 44, QString("ยาวตัด %1 มม. (ปลายแหลมถึงปลายแหลม)").arg(n0(p.len)), 13);
  if (oa > 0.5 || ob > 0.5) {
    const double inner = p.len - (oa + ob) / sL;
    dimH(g, x0 + oa, x1 - ob, yt - (stops.size() > 2 ? 58 : 26), QString("ด้านสั้น %1").arg(n0(inner)), 11);
  }

  // the section
  const QRectF secBox(fr.left() + 40, yb + 90, 250, 250);
  g.setPen(QPen(QColor(0xd5, 0xd9, 0xe0), 0.8));
  g.setBrush(Qt::NoBrush);
  g.drawRect(secBox);
  g.setFont(px(12, true));
  g.setPen(INK);
  g.drawText(QRectF(secBox.left() + 8, secBox.top() + 4, secBox.width(), 20), Qt::AlignLeft | Qt::AlignVCenter, "หน้าตัด");
  if (sp.ok) drawSection(g, secBox.adjusted(6, 24, -6, -6), sp.loops, true);

  // hole table
  Table t;
  t.head = {"รู", "หน้า", "จากหัว A", "จากกลางหน้า", "ขนาด"};
  t.widths = {0.6, 1.4, 1.2, 1.4, 1.6};
  t.right = {2, 3};
  for (int k = 0; k < p.holes.size(); ++k) {
    const Alu::Hole& h = p.holes[k];
    t.rows.push_back({QString::number(k + 1), h.face, n0(h.at), n0(h.off),
                      h.dia > 0 && h.slot > 0 ? QString("สลอต %1×%2 %3").arg(n0(h.dia), n0(h.slot + h.dia), h.slotAlong ? "ตามยาว" : "ตามขวาง")
                      : h.dia > 0             ? QString("Ø%1").arg(n0(h.dia))
                                              : QString("%1×%2").arg(n0(h.w), n0(h.h))});
  }
  const QRectF tr(secBox.right() + 30, secBox.top(), 380, secBox.height());
  if (!t.rows.isEmpty()) {
    int next = drawTable(g, tr, t, 0, 19);
    if (next < t.rows.size()) {
      g.setFont(px(10.5));
      g.setPen(MUTED);
      g.drawText(QRectF(tr.left(), tr.bottom() + 2, tr.width(), 16), Qt::AlignLeft, QString("… และอีก %1 รู (ดูไฟล์ DXF)").arg(t.rows.size() - next));
    }
  } else {
    g.setFont(px(12));
    g.setPen(MUTED);
    g.drawText(tr.adjusted(0, 4, 0, 0), Qt::AlignLeft | Qt::AlignTop, "ไม่มีรูเจาะ / ช่องบาก");
  }

  // title block
  const QRectF tb(fr.right() - 330, fr.bottom() - 190, 330, 190);
  g.setPen(QPen(INK, 1.0));
  g.setBrush(Qt::NoBrush);
  g.drawRect(tb);
  const double kg = p.kgm * p.len / 1000;
  const QStringList lines{
      "แบบผลิตชิ้นอลูมิเนียม · ChangCAD",
      job,
      QString("ชิ้น %1 · จำนวน %2 ท่อน").arg(p.mark).arg(p.qty),
      QString("ยาวตัด %1 มม. · หัว A %2° · หัว B %3°").arg(n0(p.len), n0(p.angA), n0(p.angB)),
      p.kgm > 0 ? QString("น้ำหนัก %1 กก./ม. · %2 กก./ท่อน · รวม %3 กก.").arg(nf(p.kgm, 3), nf(kg, 2), nf(kg * p.qty, 2)) : QString("น้ำหนัก -"),
      QString("รูเจาะ / ช่องบาก %1 ตำแหน่ง · %2×%3 มม.").arg(p.holes.size()).arg(n0(secW), n0(secH)),
      QString("วันที่ %1 · แผ่นที่ %2 / %3").arg(QDate::currentDate().toString("dd/MM/yyyy")).arg(page).arg(pages)};
  double y = tb.top();
  for (int k = 0; k < lines.size(); ++k) {
    const double h = k == 0 ? 30 : 26;
    g.setFont(px(k == 0 ? 13 : 12, k <= 2));
    g.setPen(INK);
    g.drawText(QRectF(tb.left() + 10, y, tb.width() - 20, h), Qt::AlignLeft | Qt::AlignVCenter, lines[k]);
    y += h;
    if (k + 1 < lines.size()) {
      g.setPen(QPen(QColor(0xd5, 0xd9, 0xe0), 0.6));
      g.drawLine(QPointF(tb.left(), y), QPointF(tb.right(), y));
    }
  }
  g.setFont(px(10.5));
  g.setPen(MUTED);
  g.drawText(QRectF(fr.left() + 40, fr.bottom() - 30, 600, 20), Qt::AlignLeft | Qt::AlignVCenter,
             "ความยาววัดปลายแหลมถึงปลายแหลม · มุมคือมุมใบเลื่อยกับแนวชิ้น (90° = ตัดฉาก) · ขนาดเป็นมิลลิเมตร");
}

// ---------------------------------------------------------------- bar cutting plan
QColor markColor(const QString& mark) {
  const uint h = qHash(mark);
  return QColor::fromHsv(int((h * 47u) % 360u), 70, 245);
}

struct BarLine {
  bool head = false;
  QString text;
  int bar = -1, no = 0;
};

QVector<BarLine> barLines(const QVector<Alu::Bar>& bars, const QMap<QString, double>& kgm, double kerf) {
  QVector<BarLine> out;
  QString cur;
  int no = 0;
  for (int i = 0; i < bars.size(); ++i) {
    const Alu::Bar& b = bars[i];
    if (b.sec != cur) {
      cur = b.sec;
      no = 0;
      int n = 0, cuts = 0;
      double used = 0, waste = 0;
      for (const Alu::Bar& c : bars)
        if (c.sec == cur) {
          ++n;
          cuts += c.cuts.size();
          waste += c.left;
          for (const auto& k : c.cuts) used += k.second;
        }
      const double stock = b.stock * n;
      BarLine h;
      h.head = true;
      h.text = QString("%1 : ซื้อ %2 เส้น (ยาว %3) · ตัด %4 ท่อน · ใช้จริง %5 ม. · เศษ %6 ม. (%7%) · หนัก %8 กก.")
                   .arg(cur).arg(n).arg(n0(b.stock)).arg(cuts).arg(nf(used / 1000, 2)).arg(nf(waste / 1000, 2))
                   .arg(nf(stock > 0 ? waste / stock * 100 : 0, 1)).arg(nf(kgm.value(cur) * stock / 1000, 1));
      out.push_back(h);
    }
    BarLine l;
    l.bar = i;
    l.no = ++no;
    out.push_back(l);
  }
  Q_UNUSED(kerf);
  return out;
}

void drawBarLine(QPainter& g, double x, double y, double w, const BarLine& l, const QVector<Alu::Bar>& bars, double kerf) {
  if (l.head) {
    g.setFont(px(12.5, true));
    g.setPen(INK);
    g.drawText(QRectF(x, y + 6, w, 22), Qt::AlignLeft | Qt::AlignVCenter, l.text);
    return;
  }
  const Alu::Bar& b = bars[l.bar];
  g.setFont(px(11));
  g.setPen(MUTED);
  g.drawText(QRectF(x, y, 64, 28), Qt::AlignLeft | Qt::AlignVCenter, QString("เส้น %1").arg(l.no));
  const double bx = x + 64, bw = w - 64, s = bw / std::max(1.0, b.stock);
  double cur = 0;
  for (const auto& [mark, len] : b.cuts) {
    QRectF r(bx + cur * s, y + 2, len * s, 24);
    g.setPen(QPen(INK, 0.8));
    g.setBrush(markColor(mark));
    g.drawRect(r);
    g.setPen(INK);
    g.setFont(px(10.5, true));
    const QString t = QString("%1 · %2").arg(mark, n0(len));
    if (g.fontMetrics().horizontalAdvance(t) < r.width() - 4) g.drawText(r, Qt::AlignCenter, t);
    else if (g.fontMetrics().horizontalAdvance(mark) < r.width() - 2) g.drawText(r, Qt::AlignCenter, mark);
    cur += len + kerf;
  }
  if (b.left > 0.5) {
    QRectF r(bx + std::min(cur, b.stock) * s, y + 2, std::max(0.0, b.stock - cur) * s, 24);
    g.setPen(QPen(MUTED, 0.6));
    g.setBrush(QBrush(QColor(0xc8, 0xcc, 0xd2), Qt::BDiagPattern));
    g.drawRect(r);
    g.setPen(MUTED);
    g.setFont(px(10));
    if (r.width() > 50) g.drawText(r, Qt::AlignCenter, "เศษ " + n0(b.left));
  }
}

// ---------------------------------------------------------------- sheet nesting
struct FlatItem {
  QString name;
  Build::Flat fl;
};

QPointF onSheet(QPointF q, const Alu::Placed& p, const Build::Flat& fl) {
  if (!p.rot) return QPointF(p.x + q.x() - fl.box.left(), p.y + q.y() - fl.box.top());
  return QPointF(p.x + (q.y() - fl.box.top()), p.y + (fl.box.right() - q.x()));
}

double drawSheet(QPainter& g, double x, double y, double w, const Alu::Sheet& sh, int no, const QVector<FlatItem>& flats) {
  const double s = w / sh.W, h = sh.H * s;
  g.setFont(px(12.5, true));
  g.setPen(INK);
  g.drawText(QRectF(x, y, w, 22), Qt::AlignLeft | Qt::AlignVCenter,
             QString("แผ่นที่ %1 · %2 × %3 มม. · %4 ชิ้น · ใช้พื้นที่ %5%").arg(no).arg(n0(sh.H), n0(sh.W)).arg(sh.items.size()).arg(nf(sh.used * 100, 1)));
  const double top = y + 26;
  // sheet y down on paper
  auto P = [&](QPointF q) { return QPointF(x + q.x() * s, top + h - q.y() * s); };
  g.setPen(QPen(INK, 1.0));
  g.setBrush(QColor(0xee, 0xf0, 0xf3));
  g.drawRect(QRectF(x, top, w, h));
  for (const Alu::Placed& p : sh.items) {
    const FlatItem& it = flats[p.idx];
    QPolygonF out;
    for (QPointF q : it.fl.outline) out << P(onSheet(q, p, it.fl));
    g.setPen(QPen(INK, 0.9));
    g.setBrush(QColor(0xd9, 0xe6, 0xfb));
    g.drawPolygon(out);
    g.setPen(QPen(DIMC, 0.6, Qt::DashLine));
    for (const QLineF& b : it.fl.bends) g.drawLine(P(onSheet(b.p1(), p, it.fl)), P(onSheet(b.p2(), p, it.fl)));
    g.setPen(QPen(BAD, 0.7));
    g.setBrush(Qt::white);
    for (const QVector<QPointF>& hl : it.fl.holes) {
      QPolygonF q;
      for (QPointF v : hl) q << P(onSheet(v, p, it.fl));
      g.drawPolygon(q);
    }
    for (const auto& [c, r] : it.fl.circles) g.drawEllipse(P(onSheet(c, p, it.fl)), r * s, r * s);
    QRectF br(P(QPointF(p.x, p.y + p.h)), P(QPointF(p.x + p.w, p.y)));
    g.setPen(INK);
    g.setFont(px(std::clamp(br.height() / 5, 8.0, 12.0)));
    g.drawText(br, Qt::AlignCenter, QString("%1\n%2×%3%4").arg(it.name, n0(it.fl.box.width()), n0(it.fl.box.height()), p.rot ? " ↻" : ""));
  }
  return 26 + h + 18;
}

QString csvQ(QString s) { return "\"" + s.replace("\"", "\"\"") + "\""; }

}  // namespace

// ---------------------------------------------------------------- production window
void MainWindow::showProduction() {
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const QVector<Alu::Piece> ps = Alu::pieces(model);
  const QVector<Alu::HwRow> hw = Alu::hardware(model);
  QVector<FlatItem> flats;
  for (const Feature& f : model.feats) {
    if (f.type != FT::Panel || f.off) continue;
    const Body* b = model.body(f.body);
    if (b && !model.bodyShown(*b)) continue;
    const QVector<Build::Flat> all = Build::flatPieces(f, &model);
    const QString nm = b ? b->name : Model::featureTitle(f);
    for (int k = 0; k < all.size(); ++k) {
      if (all[k].outline.size() < 3 || all[k].box.width() <= 0) continue;
      flats.push_back({all.size() > 1 ? QString("%1-%2").arg(nm).arg(k + 1) : nm, all[k]});
    }
  }
  QMap<QString, double> kgm;
  QMap<QString, Alu::SecProps> secOf;
  for (const Alu::Piece& p : ps) {
    kgm[p.sec] = p.kgm;
    if (!secOf.contains(p.spec)) secOf[p.spec] = Alu::secProps(p.spec, model);
  }
  QApplication::restoreOverrideCursor();
  const QString job = filePath.isEmpty() ? QString("งานใหม่") : QFileInfo(filePath).completeBaseName();

  QDialog dlg(this);
  dlg.setWindowTitle("รายการผลิตอลูมิเนียม");
  dlg.resize(1180, 760);
  QVBoxLayout* v = new QVBoxLayout(&dlg);
  if (ps.isEmpty() && hw.isEmpty() && flats.isEmpty()) {
    QLabel* l = new QLabel("ยังไม่มีชิ้นอลูมิเนียม เหล็ก ชุดประตูหน้าต่าง หรือแผ่นคอมโพสิตในงานนี้<br>"
                           "วางโปรไฟล์ ผนังกระจก ชุดประตูหน้าต่าง หรือแผ่น ACP ก่อน แล้วเปิดรายการผลิตอีกครั้ง");
    l->setWordWrap(true);
    v->addWidget(l);
    QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Close);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    v->addWidget(bb);
    dlg.exec();
    return;
  }
  QSettings st;
  QTabWidget* tw = new QTabWidget;
  v->addWidget(tw, 1);

  // --- 1 cut list
  double totalKg = 0, totalLen = 0;
  int totalPcs = 0;
  {
    QWidget* w = new QWidget;
    QVBoxLayout* l = new QVBoxLayout(w);
    QTableWidget* t = new QTableWidget(ps.size(), 10);
    t->setHorizontalHeaderLabels({"ชิ้น", "หน้าตัด", "ยาวตัด (มม.)", "หัว A", "หัว B", "จำนวน", "รู/บาก", "กก./ม.", "รวม กก.", "จากชิ้น"});
    t->verticalHeader()->setVisible(false);
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    auto cell = [&](int r, int c, const QString& s, bool right = false) {
      QTableWidgetItem* it = new QTableWidgetItem(s);
      if (right) it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
      t->setItem(r, c, it);
    };
    for (int i = 0; i < ps.size(); ++i) {
      const Alu::Piece& p = ps[i];
      const double kg = p.kgm * p.len / 1000 * p.qty;
      totalKg += kg;
      totalLen += p.len * p.qty;
      totalPcs += p.qty;
      cell(i, 0, p.mark);
      cell(i, 1, p.sec);
      cell(i, 2, n0(p.len), true);
      cell(i, 3, n0(p.angA) + "°", true);
      cell(i, 4, n0(p.angB) + "°", true);
      cell(i, 5, QString::number(p.qty), true);
      cell(i, 6, p.holes.isEmpty() ? QString("-") : QString::number(p.holes.size()), true);
      cell(i, 7, p.kgm > 0 ? nf(p.kgm, 3) : QString("-"), true);
      cell(i, 8, p.kgm > 0 ? nf(kg, 2) : QString("-"), true);
      cell(i, 9, p.from.join(", "));
    }
    t->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    t->horizontalHeader()->setSectionResizeMode(9, QHeaderView::Stretch);
    l->addWidget(t, 1);
    QLabel* sum = new QLabel(QString("<b>รวม %1 ท่อน · ยาวรวม %2 ม. · น้ำหนักอลูมิเนียม/เหล็กรวม %3 กก.</b> · "
                                     "ความยาวปลายแหลมถึงปลายแหลม · มุมคือมุมใบเลื่อย (90° = ตัดฉาก)")
                                 .arg(totalPcs).arg(nf(totalLen / 1000, 2)).arg(nf(totalKg, 1)));
    sum->setWordWrap(true);
    l->addWidget(sum);
    tw->addTab(w, QString("รายการตัด (%1)").arg(ps.size()));
  }

  // --- 2 bar cutting plan
  QDoubleSpinBox* stock = new QDoubleSpinBox;
  QDoubleSpinBox* kerf = new QDoubleSpinBox;
  Canvas* barsView = new Canvas;
  auto barsNow = [&ps, stock, kerf] { return Alu::barPlan(ps, stock->value(), kerf->value()); };
  {
    QWidget* w = new QWidget;
    QVBoxLayout* l = new QVBoxLayout(w);
    QHBoxLayout* top = new QHBoxLayout;
    stock->setRange(1000, 12000);
    stock->setDecimals(0);
    stock->setSuffix(" มม.");
    stock->setValue(st.value("cut/stock", 6000).toDouble());
    kerf->setRange(0, 20);
    kerf->setDecimals(1);
    kerf->setSuffix(" มม.");
    kerf->setValue(st.value("cut/kerf", 4).toDouble());
    top->addWidget(new QLabel("ความยาวเส้น"));
    top->addWidget(stock);
    top->addSpacing(14);
    top->addWidget(new QLabel("เผื่อใบเลื่อย"));
    top->addWidget(kerf);
    top->addStretch(1);
    l->addLayout(top);
    barsView->heightFor = [&ps, barsNow, &kgm, kerf](double) {
      if (ps.isEmpty()) return 60.0;
      return barLines(barsNow(), kgm, kerf->value()).size() * 32.0 + 40;
    };
    barsView->draw = [&ps, barsNow, &kgm, kerf](QPainter& g, double w) {
      if (ps.isEmpty()) {
        g.setFont(px(13));
        g.setPen(MUTED);
        g.drawText(QRectF(20, 20, w - 40, 30), Qt::AlignLeft, "ยังไม่มีชิ้นอลูมิเนียม / เหล็กที่ต้องตัด");
        return;
      }
      const QVector<Alu::Bar> bars = barsNow();
      double y = 12;
      for (const BarLine& b : barLines(bars, kgm, kerf->value())) {
        drawBarLine(g, 16, y, w - 32, b, bars, kerf->value());
        y += 32;
      }
    };
    l->addWidget(scrolled(barsView), 1);
    auto upd = [barsView, stock, kerf] {
      QSettings().setValue("cut/stock", stock->value());
      QSettings().setValue("cut/kerf", kerf->value());
      barsView->refresh();
    };
    connect(stock, &QDoubleSpinBox::valueChanged, &dlg, upd);
    connect(kerf, &QDoubleSpinBox::valueChanged, &dlg, upd);
    tw->addTab(w, "ผังตัดเส้น");
  }

  // --- 3 sheet nesting
  QComboBox* sheetSize = new QComboBox;
  QDoubleSpinBox* gap = new QDoubleSpinBox;
  Canvas* sheetsView = new Canvas;
  QLabel* sheetSum = new QLabel;
  auto sheetWH = [sheetSize](double& W, double& H) {
    static const double sizes[][2] = {{2440, 1220}, {3050, 1220}, {4880, 1220}, {2440, 1250}, {3000, 1500}};
    const int i = std::clamp(sheetSize->currentIndex(), 0, 4);
    W = sizes[i][0], H = sizes[i][1];
  };
  auto sheetsNow = [&flats, sheetWH, gap](QVector<int>* tooBig) {
    QVector<QSizeF> sz;
    for (const FlatItem& f : flats) sz.push_back(f.fl.box.size());
    double W, H;
    sheetWH(W, H);
    return Alu::nest(sz, W, H, gap->value(), tooBig);
  };
  {
    QWidget* w = new QWidget;
    QVBoxLayout* l = new QVBoxLayout(w);
    QHBoxLayout* top = new QHBoxLayout;
    sheetSize->addItems({"1220 × 2440 (4×8 ฟุต)", "1220 × 3050 (4×10 ฟุต)", "1220 × 4880 (4×16 ฟุต)", "1250 × 2440", "1500 × 3000"});
    sheetSize->setCurrentIndex(st.value("nest/size", 0).toInt());
    gap->setRange(0, 100);
    gap->setDecimals(0);
    gap->setSuffix(" มม.");
    gap->setValue(st.value("nest/gap", 10).toDouble());
    top->addWidget(new QLabel("ขนาดแผ่น"));
    top->addWidget(sheetSize);
    top->addSpacing(14);
    top->addWidget(new QLabel("ระยะห่างระหว่างชิ้น"));
    top->addWidget(gap);
    top->addStretch(1);
    l->addLayout(top);
    sheetsView->heightFor = [&flats, sheetsNow](double w) {
      if (flats.isEmpty()) return 60.0;
      double h = 12;
      for (const Alu::Sheet& s : sheetsNow(nullptr)) h += 26 + s.H * (w - 32) / s.W + 18;
      return h + 20;
    };
    sheetsView->draw = [&flats, sheetsNow](QPainter& g, double w) {
      if (flats.isEmpty()) {
        g.setFont(px(13));
        g.setPen(MUTED);
        g.drawText(QRectF(20, 20, w - 40, 60), Qt::AlignLeft | Qt::TextWordWrap,
                   "ยังไม่มีแผ่นคอมโพสิต (ACP) หรือแผ่นชีทพับในงานนี้ · วางจากเครื่องมือ 'คอมโพสิต' หรือ 'แผ่นชีท' แล้วผังวางแผ่นจะขึ้นที่นี่");
        return;
      }
      double y = 12;
      int no = 0;
      for (const Alu::Sheet& s : sheetsNow(nullptr)) y += drawSheet(g, 16, y, w - 32, s, ++no, flats);
    };
    l->addWidget(scrolled(sheetsView), 1);
    sheetSum->setWordWrap(true);
    l->addWidget(sheetSum);
    auto upd = [sheetsView, sheetSum, sheetsNow, sheetSize, gap, &flats] {
      QSettings().setValue("nest/size", sheetSize->currentIndex());
      QSettings().setValue("nest/gap", gap->value());
      QVector<int> big;
      const QVector<Alu::Sheet> sh = sheetsNow(&big);
      double area = 0;
      for (const FlatItem& f : flats) area += f.fl.box.width() * f.fl.box.height();
      QString s = flats.isEmpty() ? QString()
                                  : QString("<b>ใช้ %1 แผ่น</b> · แผ่นคลี่ %2 ชิ้น พื้นที่รวม %3 ตร.ม.").arg(sh.size()).arg(flats.size()).arg(nf(area / 1e6, 2));
      if (!big.isEmpty()) {
        QStringList names;
        for (int i : big) names << flats[i].name;
        s += QString(" · <span style='color:#c62828'>ใหญ่กว่าแผ่น ต้องแบ่ง: %1</span>").arg(names.join(", "));
      }
      sheetSum->setText(s);
      sheetsView->refresh();
    };
    connect(sheetSize, &QComboBox::currentIndexChanged, &dlg, upd);
    connect(gap, &QDoubleSpinBox::valueChanged, &dlg, upd);
    upd();
    tw->addTab(w, QString("ผังวางแผ่น ACP (%1)").arg(flats.size()));
  }

  // --- 4 hardware and glass
  {
    QWidget* w = new QWidget;
    QVBoxLayout* l = new QVBoxLayout(w);
    QTableWidget* t = new QTableWidget(hw.size(), 6);
    t->setHorizontalHeaderLabels({"หมวด", "รายการ", "ขนาด / สเปค", "จำนวน", "หน่วย", "ใช้ที่"});
    t->verticalHeader()->setVisible(false);
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    for (int i = 0; i < hw.size(); ++i) {
      const Alu::HwRow& r = hw[i];
      t->setItem(i, 0, new QTableWidgetItem(r.group));
      t->setItem(i, 1, new QTableWidgetItem(r.item));
      t->setItem(i, 2, new QTableWidgetItem(r.spec));
      QTableWidgetItem* q = new QTableWidgetItem(r.qty == std::round(r.qty) ? QString::number(qlonglong(std::llround(r.qty))) : nf(r.qty, 2));
      q->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
      t->setItem(i, 3, q);
      t->setItem(i, 4, new QTableWidgetItem(r.unit));
      t->setItem(i, 5, new QTableWidgetItem(r.from));
    }
    t->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    t->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    t->horizontalHeader()->setSectionResizeMode(5, QHeaderView::Stretch);
    l->addWidget(t, 1);
    QLabel* i = new QLabel("นับจากชุดประตูหน้าต่าง (ตามชนิดแต่ละช่อง) ผนังกระจก จุดต่อมุม และกระจกในงาน · ยาง/ซิลิโคนคิดตามความยาวขอบจริง");
    i->setWordWrap(true);
    i->setObjectName("muted");
    l->addWidget(i);
    tw->addTab(w, QString("อุปกรณ์ && กระจก (%1)").arg(hw.size()));
  }

  // --- 5 shop drawings
  {
    QSplitter* sp = new QSplitter;
    QListWidget* list = new QListWidget;
    for (const Alu::Piece& p : ps) list->addItem(QString("%1 · %2 · %3 มม. × %4").arg(p.mark, p.sec, n0(p.len)).arg(p.qty));
    Canvas* sheet = new Canvas;
    sheet->heightFor = [](double w) { return w * PAGE.height() / PAGE.width(); };
    sheet->draw = [&ps, &secOf, list, job](QPainter& g, double w) {
      const int i = list->currentRow();
      if (i < 0 || i >= ps.size()) return;
      const double s = w / PAGE.width();
      g.scale(s, s);
      drawPiece(g, ps[i], secOf.value(ps[i].spec), job, i + 1, ps.size());
    };
    connect(list, &QListWidget::currentRowChanged, sheet, [sheet] { sheet->update(); });
    sp->addWidget(list);
    sp->addWidget(scrolled(sheet));
    sp->setStretchFactor(1, 1);
    sp->setSizes({300, 860});
    if (!ps.isEmpty()) list->setCurrentRow(0);
    tw->addTab(sp, "แบบผลิตรายชิ้น");
  }

  // --- export
  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Close);
  QPushButton* pdf = bb->addButton("ส่งออก PDF ทั้งชุด…", QDialogButtonBox::ActionRole);
  QPushButton* dxf = bb->addButton("ส่งออก DXF…", QDialogButtonBox::ActionRole);
  QPushButton* csv = bb->addButton("ส่งออก CSV (Excel)…", QDialogButtonBox::ActionRole);
  const QString docs = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);

  connect(pdf, &QPushButton::clicked, &dlg, [&] {
    QString path = QFileDialog::getSaveFileName(&dlg, "ส่งออกเอกสารผลิต (PDF)", docs + "/" + job + "-ผลิต.pdf", "PDF (*.pdf)");
    if (path.isEmpty()) return;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    QPdfWriter wr(path);
    wr.setPageSize(QPageSize(QPageSize::A4));
    wr.setPageOrientation(QPageLayout::Landscape);
    wr.setPageMargins(QMarginsF(0, 0, 0, 0));
    wr.setResolution(96);
    wr.setTitle(job + " - รายการผลิต");
    wr.setCreator("ChangCAD");
    QPainter g(&wr);
    if (!g.isActive()) {
      QApplication::restoreOverrideCursor();
      QMessageBox::warning(&dlg, "ส่งออก PDF", "เขียนไฟล์ไม่ได้: " + path);
      return;
    }
    g.setRenderHint(QPainter::Antialiasing);
    const double sx = wr.width() / PAGE.width(), sy = wr.height() / PAGE.height();
    g.scale(std::min(sx, sy), std::min(sx, sy));
    int page = 0;
    bool first = true;
    auto newPage = [&] {
      if (!first) wr.newPage();
      first = false;
      ++page;
    };
    const QRectF body(36, 70, PAGE.width() - 72, PAGE.height() - 110);
    // cut list
    if (!ps.isEmpty()) {
      Table t;
      t.head = {"ชิ้น", "หน้าตัด", "ยาวตัด", "หัว A", "หัว B", "จำนวน", "รู/บาก", "กก./ม.", "รวม กก.", "จากชิ้น"};
      t.widths = {0.6, 2.4, 1, 0.7, 0.7, 0.7, 0.7, 0.8, 0.9, 3};
      t.right = {2, 3, 4, 5, 6, 7, 8};
      for (const Alu::Piece& p : ps)
        t.rows.push_back({p.mark, p.sec, n0(p.len), n0(p.angA) + "°", n0(p.angB) + "°", QString::number(p.qty),
                          p.holes.isEmpty() ? QString("-") : QString::number(p.holes.size()), p.kgm > 0 ? nf(p.kgm, 3) : "-",
                          p.kgm > 0 ? nf(p.kgm * p.len / 1000 * p.qty, 2) : "-", p.from.join(", ")});
      int next = 0;
      do {
        newPage();
        pageFrame(g, "รายการตัด", job, page);
        next = drawTable(g, body, t, next);
      } while (next < t.rows.size());
      g.setFont(px(12, true));
      g.setPen(INK);
      g.drawText(QRectF(36, PAGE.height() - 44, 900, 20), Qt::AlignLeft | Qt::AlignVCenter,
                 QString("รวม %1 ท่อน · ยาวรวม %2 ม. · น้ำหนักรวม %3 กก.").arg(totalPcs).arg(nf(totalLen / 1000, 2)).arg(nf(totalKg, 1)));
      // bars
      const QVector<Alu::Bar> bars = barsNow();
      const QVector<BarLine> lines = barLines(bars, kgm, kerf->value());
      int k = 0;
      while (k < lines.size()) {
        newPage();
        pageFrame(g, QString("ผังตัดเส้น (เส้นยาว %1 มม. · เผื่อใบเลื่อย %2 มม.)").arg(n0(stock->value()), nf(kerf->value(), 1)), job, page);
        double y = body.top();
        for (; k < lines.size() && y + 32 <= body.bottom(); ++k, y += 32) drawBarLine(g, body.left(), y, body.width(), lines[k], bars, kerf->value());
      }
    }
    // sheets
    if (!flats.isEmpty()) {
      const QVector<Alu::Sheet> sh = sheetsNow(nullptr);
      for (int i = 0; i < sh.size(); ++i) {
        newPage();
        pageFrame(g, "ผังวางแผ่นคอมโพสิต / แผ่นชีท", job, page);
        const double w = std::min(body.width(), (body.height() - 50) * sh[i].W / sh[i].H);
        drawSheet(g, body.left(), body.top(), w, sh[i], i + 1, flats);
      }
    }
    // hardware
    if (!hw.isEmpty()) {
      Table t;
      t.head = {"หมวด", "รายการ", "ขนาด / สเปค", "จำนวน", "หน่วย", "ใช้ที่"};
      t.widths = {1.6, 2.4, 2, 0.8, 0.7, 3};
      t.right = {3};
      for (const Alu::HwRow& r : hw)
        t.rows.push_back({r.group, r.item, r.spec, r.qty == std::round(r.qty) ? QString::number(qlonglong(std::llround(r.qty))) : nf(r.qty, 2), r.unit, r.from});
      int next = 0;
      do {
        newPage();
        pageFrame(g, "อุปกรณ์ ยาง ซิลิโคน และกระจก", job, page);
        next = drawTable(g, body, t, next);
      } while (next < t.rows.size());
    }
    // shop drawings
    for (int i = 0; i < ps.size(); ++i) {
      newPage();
      drawPiece(g, ps[i], secOf.value(ps[i].spec), job, i + 1, ps.size());
    }
    g.end();
    QApplication::restoreOverrideCursor();
    toast(QString("ส่งออก PDF %1 หน้าแล้ว: %2").arg(page).arg(QFileInfo(path).fileName()));
  });

  connect(dxf, &QPushButton::clicked, &dlg, [&] {
    QString path = QFileDialog::getSaveFileName(&dlg, "ส่งออก DXF (แบบผลิตรายชิ้น + ผังวางแผ่น)", docs + "/" + job + "-ผลิต.dxf", "DXF (*.dxf)");
    if (path.isEmpty()) return;
    Dxf d({"CUT", "HOLE", "BEND", "SHEET", "TEXT", "DIM"});
    // pieces at 1:1, one under the other: the outline as seen from the side, holes, marks
    double y = 0;
    for (const Alu::Piece& p : ps) {
      const Alu::SecProps sp = secOf.value(p.spec);
      const double h = sp.ok ? sp.box.height() : 50;
      auto off = [&](double a) { return a < 89.5 && a > 1 ? h / std::tan(a * M_PI / 180) : 0.0; };
      const double oa = std::min(off(p.angA), p.len / 2.5), ob = std::min(off(p.angB), p.len / 2.5);
      d.poly("CUT", {QPointF(0, y), QPointF(p.len, y), QPointF(p.len - ob, y + h), QPointF(oa, y + h)});
      for (const Alu::Hole& k : p.holes) {
        const QPointF c(k.at, y + h / 2 + k.off);
        if (k.dia > 0 && k.slot > 0) {
          // a slot: two half circles joined, as one closed outline
          QVector<QPointF> o;
          const double r = k.dia / 2, half = k.slot / 2;
          const QPointF u = k.slotAlong ? QPointF(1, 0) : QPointF(0, 1), v(-u.y(), u.x());
          for (int e = 0; e < 2; ++e)
            for (int i = 0; i <= 12; ++i) {
              const double a = M_PI * i / 12 + (e ? M_PI : 0);
              const QPointF cc = c + u * (e ? -half : half);
              o.push_back(cc + v * (-r * std::cos(a)) + u * (r * std::sin(a)));
            }
          d.poly("HOLE", o);
        } else if (k.dia > 0) {
          d.circle("HOLE", c, k.dia / 2);
        } else {
          d.rect("HOLE", QRectF(c.x() - k.w / 2, c.y() - k.h / 2, k.w, k.h));
        }
      }
      d.text("TEXT", QPointF(0, y + h + 20), 25,
             ascii(QString("%1  %2  L=%3  A=%4  B=%5  x%6").arg(p.mark, p.spec, n0(p.len), n0(p.angA), n0(p.angB)).arg(p.qty)));
      y -= h + 160;
    }
    // nested sheets to the right
    if (!flats.isEmpty()) {
      double maxLen = 0;
      for (const Alu::Piece& p : ps) maxLen = std::max(maxLen, p.len);
      const double x0 = maxLen + 1000;
      double sy = 0;
      int no = 0;
      for (const Alu::Sheet& sh : sheetsNow(nullptr)) {
        const QPointF o(x0, sy);
        d.rect("SHEET", QRectF(o, QSizeF(sh.W, sh.H)));
        d.text("TEXT", o + QPointF(0, sh.H + 30), 40, QString("SHEET %1  %2 x %3").arg(++no).arg(n0(sh.W), n0(sh.H)));
        for (const Alu::Placed& p : sh.items) {
          const FlatItem& it = flats[p.idx];
          QVector<QPointF> out;
          for (QPointF q : it.fl.outline) out << o + onSheet(q, p, it.fl);
          d.poly("CUT", out);
          for (const QLineF& b : it.fl.bends) d.line("BEND", o + onSheet(b.p1(), p, it.fl), o + onSheet(b.p2(), p, it.fl));
          for (const QVector<QPointF>& hl : it.fl.holes) {
            QVector<QPointF> q;
            for (QPointF v2 : hl) q << o + onSheet(v2, p, it.fl);
            d.poly("CUT", q);
          }
          for (const auto& [c, r] : it.fl.circles) d.circle("CUT", o + onSheet(c, p, it.fl), r);
          d.text("TEXT", o + QPointF(p.x + 20, p.y + 20), 20, ascii(QString("P%1 %2x%3").arg(p.idx + 1).arg(n0(it.fl.box.width()), n0(it.fl.box.height()))));
        }
        sy -= sh.H + 300;
      }
    }
    QString err;
    if (!d.save(path, &err)) {
      QMessageBox::warning(&dlg, "ส่งออก DXF", err);
      return;
    }
    toast(QString("ส่งออก DXF แล้ว: %1 · ชิ้นตัด 1:1 (เลเยอร์ CUT / HOLE) และผังวางแผ่น").arg(QFileInfo(path).fileName()));
  });

  connect(csv, &QPushButton::clicked, &dlg, [&] {
    QString path = QFileDialog::getSaveFileName(&dlg, "บันทึกรายการผลิต", docs + "/" + job + "-ผลิต.csv", "CSV (*.csv)");
    if (path.isEmpty()) return;
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly)) return;
    QTextStream o(&f);
    o.setEncoding(QStringConverter::Utf8);
    o << QChar(0xFEFF);  // Excel reads Thai correctly with the byte order mark
    o << "รายการตัด\nชิ้น,หน้าตัด,สเปค,ยาวตัด มม.,หัว A,หัว B,จำนวน,รู/บาก,กก./ม.,รวม กก.,จากชิ้น\n";
    for (const Alu::Piece& p : ps)
      o << csvQ(p.mark) << "," << csvQ(p.sec) << "," << csvQ(p.spec) << "," << n0(p.len) << "," << n0(p.angA) << "," << n0(p.angB) << "," << p.qty << ","
        << p.holes.size() << "," << nf(p.kgm, 3) << "," << nf(p.kgm * p.len / 1000 * p.qty, 2) << "," << csvQ(p.from.join(", ")) << "\n";
    o << "\nผังตัดเส้น\nหน้าตัด,เส้นที่,ท่อนที่ตัด,เศษ มม.\n";
    {
      QString cur;
      int no = 0;
      for (const Alu::Bar& b : barsNow()) {
        if (b.sec != cur) cur = b.sec, no = 0;
        QStringList cuts;
        for (const auto& [m, l] : b.cuts) cuts << QString("%1=%2").arg(m, n0(l));
        o << csvQ(b.sec) << "," << ++no << "," << csvQ(cuts.join(" ")) << "," << n0(b.left) << "\n";
      }
    }
    o << "\nอุปกรณ์และกระจก\nหมวด,รายการ,ขนาด,จำนวน,หน่วย,ใช้ที่\n";
    for (const Alu::HwRow& r : hw)
      o << csvQ(r.group) << "," << csvQ(r.item) << "," << csvQ(r.spec) << "," << nf(r.qty, 2) << "," << csvQ(r.unit) << "," << csvQ(r.from) << "\n";
    o.flush();
    if (f.commit()) toast("บันทึกรายการผลิตแล้ว: " + QFileInfo(path).fileName());
  });
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  v->addWidget(bb);
  barsView->refresh();
  dlg.exec();
}

// ---------------------------------------------------------------- profile library
void MainWindow::showProfileLibrary(int body) {
  struct Row {
    QString spec, label, cat;
    Alu::SecProps sp;
  };
  QApplication::setOverrideCursor(Qt::WaitCursor);
  QVector<Row> rows;
  for (const Alu::LibItem& it : Alu::library()) rows.push_back({it.spec, it.label, it.cat, Alu::secProps(it.spec, model)});
  for (const ProfileDef& p : model.profiles) rows.push_back({"USER:" + p.name, p.name, "หน้าตัดของฉัน", Alu::secProps("USER:" + p.name, model)});
  QApplication::restoreOverrideCursor();

  // what the chosen section can go to
  const Alu::Axis ax = body ? Alu::axisOf(model, body) : Alu::Axis();
  const bool member = ax.ok && ax.group != "rc";
  int curtain = 0;
  for (const Feature& f : model.feats)
    if (f.type == FT::Curtain && !f.off && body && (f.body == body || f.body2 == body || f.body3 == body)) curtain = f.id;
  const Body* b = model.body(body);
  const QString cur = member ? ax.sec : QString();

  QDialog dlg(this);
  dlg.setWindowTitle("คลังหน้าตัดอลูมิเนียม");
  dlg.resize(1220, 700);
  QVBoxLayout* v = new QVBoxLayout(&dlg);
  QHBoxLayout* top = new QHBoxLayout;
  QLineEdit* search = new QLineEdit;
  search->setPlaceholderText("ค้นหา เช่น 2x4, บานเลื่อน, MUL");
  search->setClearButtonEnabled(true);
  top->addWidget(search, 1);
  v->addLayout(top);
  QSplitter* sp = new QSplitter;
  QListWidget* cats = new QListWidget;
  cats->addItem("ทั้งหมด");
  QStringList cl = Alu::libCats();
  if (!model.profiles.isEmpty()) cl << "หน้าตัดของฉัน";
  cats->addItems(cl);
  cats->setCurrentRow(0);
  cats->setMaximumWidth(220);
  QTableWidget* t = new QTableWidget(0, 7);
  t->setHorizontalHeaderLabels({"", "ชื่อ", "หน้าตัด", "กก./ม.", "พื้นที่ ตร.มม.", "Ix ซม.⁴", "Iy ซม.⁴"});
  t->verticalHeader()->setVisible(false);
  t->verticalHeader()->setDefaultSectionSize(46);
  t->setIconSize(QSize(42, 42));
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->setSelectionMode(QAbstractItemView::SingleSelection);
  t->setWordWrap(false);
  t->horizontalHeader()->setStretchLastSection(true);
  Canvas* pv = new Canvas;
  pv->setMinimumWidth(320);
  pv->heightFor = [](double) { return 420.0; };
  QVector<int> shown;
  auto selected = [&]() -> const Row* {
    const int r = t->currentRow();
    return r >= 0 && r < shown.size() ? &rows[shown[r]] : nullptr;
  };
  pv->draw = [&](QPainter& g, double w) {
    const Row* r = selected();
    if (!r) return;
    g.setPen(INK);
    g.setFont(px(15, true));
    g.drawText(QRectF(12, 8, w - 24, 24), Qt::AlignLeft | Qt::AlignVCenter, r->label);
    g.setFont(px(11.5));
    g.setPen(MUTED);
    g.drawText(QRectF(12, 30, w - 24, 20), Qt::AlignLeft | Qt::AlignVCenter, r->spec + " · " + r->cat);
    if (!r->sp.ok) {
      g.drawText(QRectF(12, 60, w - 24, 20), Qt::AlignLeft, "อ่านรูปหน้าตัดไม่ได้");
      return;
    }
    g.fillRect(QRectF(12, 56, w - 24, 260), Qt::white);
    drawSection(g, QRectF(12, 56, w - 24, 260), r->sp.loops, true);
    g.setFont(px(12));
    g.setPen(INK);
    const QStringList info{QString("น้ำหนัก %1 กก./ม. (อลูมิเนียม 2.70 ก./ซม.³)").arg(nf(r->sp.kgm, 3)),
                           QString("พื้นที่หน้าตัด %1 ตร.มม. · เส้น 6 ม. หนัก %2 กก.").arg(n0(r->sp.area), nf(r->sp.kgm * 6, 2)),
                           QString("Ix %1 ซม.⁴ (ดัดตามความลึก) · Iy %2 ซม.⁴").arg(nf(r->sp.ixx / 1e4, 2), nf(r->sp.iyy / 1e4, 2)),
                           QString("ขนาดรวม %1 × %2 มม.").arg(n0(r->sp.box.width()), n0(r->sp.box.height()))};
    for (int k = 0; k < info.size(); ++k) g.drawText(QRectF(14, 326 + k * 22, w - 28, 20), Qt::AlignLeft | Qt::AlignVCenter, info[k]);
  };
  auto fill = [&] {
    const QString cat = cats->currentRow() > 0 ? cats->currentItem()->text() : QString();
    const QString q = search->text().trimmed();
    QString qn = q;
    qn.replace(QChar(0x00d7), 'x');
    shown.clear();
    for (int i = 0; i < rows.size(); ++i) {
      if (!cat.isEmpty() && rows[i].cat != cat) continue;
      QString hay = rows[i].label + " " + rows[i].spec + " " + rows[i].cat;
      hay.replace(QChar(0x00d7), 'x');
      if (!qn.isEmpty() && !hay.contains(qn, Qt::CaseInsensitive)) continue;
      shown.push_back(i);
    }
    t->setRowCount(shown.size());
    int pick = shown.isEmpty() ? -1 : 0;
    for (int k = 0; k < shown.size(); ++k) {
      const Row& r = rows[shown[k]];
      QTableWidgetItem* ic = new QTableWidgetItem;
      if (r.sp.ok) ic->setIcon(QIcon(sectionIcon(r.sp.loops, 84)));
      t->setItem(k, 0, ic);
      t->setItem(k, 1, new QTableWidgetItem(r.label));
      t->setItem(k, 2, new QTableWidgetItem(r.spec));
      auto numCell = [&](int c, const QString& s) {
        QTableWidgetItem* it = new QTableWidgetItem(s);
        it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        t->setItem(k, c, it);
      };
      numCell(3, r.sp.ok ? nf(r.sp.kgm, 3) : "-");
      numCell(4, r.sp.ok ? n0(r.sp.area) : "-");
      numCell(5, r.sp.ok ? nf(r.sp.ixx / 1e4, 2) : "-");
      numCell(6, r.sp.ok ? nf(r.sp.iyy / 1e4, 2) : "-");
      if (r.spec == cur) pick = k;
    }
    t->resizeColumnsToContents();
    t->setColumnWidth(0, 52);
    if (pick >= 0) t->selectRow(pick);
    pv->update();
  };
  connect(cats, &QListWidget::currentRowChanged, &dlg, fill);
  connect(search, &QLineEdit::textChanged, &dlg, fill);
  connect(t, &QTableWidget::currentCellChanged, &dlg, [pv] { pv->update(); });
  sp->addWidget(cats);
  sp->addWidget(t);
  sp->addWidget(pv);
  sp->setStretchFactor(1, 1);
  sp->setSizes({180, 700, 340});
  v->addWidget(sp, 1);
  fill();

  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Close);
  auto setSec = [this](int feat, const QString& key, const QString& spec) {
    pushUndo();
    if (Feature* f = model.feat(feat)) f->S[key] = spec;
    rebuild();
  };
  if (member) {
    QPushButton* use = bb->addButton(QString("ใช้กับ %1").arg(b ? b->name : QString("ชิ้นที่เลือก")), QDialogButtonBox::AcceptRole);
    use->setObjectName("primary");
    connect(use, &QPushButton::clicked, &dlg, [&, setSec] {
      if (const Row* r = selected()) {
        setSec(ax.feat, "sec", r->spec);
        toast(QString("เปลี่ยนหน้าตัดเป็น %1 แล้ว · %2 กก./ม.").arg(r->label, nf(r->sp.kgm, 3)));
      }
      dlg.accept();
    });
  }
  if (curtain) {
    QPushButton* mu = bb->addButton("ใช้เป็นมัลเลียน", QDialogButtonBox::ActionRole);
    QPushButton* tr = bb->addButton("ใช้เป็นทรานซัม", QDialogButtonBox::ActionRole);
    connect(mu, &QPushButton::clicked, &dlg, [&, setSec, curtain] {
      if (const Row* r = selected()) setSec(curtain, "m", r->spec), toast("เปลี่ยนมัลเลียนเป็น " + r->label);
      dlg.accept();
    });
    connect(tr, &QPushButton::clicked, &dlg, [&, setSec, curtain] {
      if (const Row* r = selected()) setSec(curtain, "t", r->spec), toast("เปลี่ยนทรานซัมเป็น " + r->label);
      dlg.accept();
    });
  }
  QPushButton* draw = bb->addButton("วางหน้าตัดนี้…", QDialogButtonBox::ActionRole);
  draw->setToolTip("เปิดเครื่องมือโปรไฟล์ แล้วคลิกตามแนวบนแปลนเพื่อวางหน้าตัดนี้");
  connect(draw, &QPushButton::clicked, &dlg, [&] {
    if (const Row* r = selected()) {
      view->ts["alu.sec"] = r->spec;
      dlg.accept();
      QTimer::singleShot(0, this, [this] { setTool(Tool::AluProfile); });
    }
  });
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  v->addWidget(bb);
  dlg.exec();
}

// ---------------------------------------------------------------- wind check
void MainWindow::showWindCheck() {
  QDialog dlg(this);
  dlg.setWindowTitle("ตรวจแรงลม: มัลเลียน คานกลาง เสาอลูมิเนียม");
  dlg.resize(1180, 640);
  QVBoxLayout* v = new QVBoxLayout(&dlg);
  QFormLayout* fm = new QFormLayout;
  QHBoxLayout* top = new QHBoxLayout;
  QDoubleSpinBox* q = new QDoubleSpinBox;
  q->setRange(20, 1000);
  q->setDecimals(0);
  q->setSuffix(" กก./ตร.ม.");
  q->setValue(view->tp.value("wind.q", 150));
  QLabel* kpa = new QLabel;
  QComboBox* lim = new QComboBox;
  lim->addItems({"L/175 และไม่เกิน 19 มม. (ผนังกระจกทั่วไป)", "L/240", "L/360 (เข้มงวด)"});
  lim->setCurrentIndex(std::clamp(int(view->tp.value("wind.lim")), 0, 2));
  QComboBox* alloy = new QComboBox;
  const QVector<double> fys{110, 170, 240};
  alloy->addItems({"6063-T5 (Fy 110 MPa)", "6063-T6 (Fy 170 MPa)", "6061-T6 (Fy 240 MPa)"});
  alloy->setCurrentIndex(std::max(0, int(fys.indexOf(view->tp.value("wind.fy", 110)))));
  QDoubleSpinBox* trib = new QDoubleSpinBox;
  trib->setRange(100, 10000);
  trib->setDecimals(0);
  trib->setSuffix(" มม.");
  trib->setValue(view->tp.value("wind.trib", 1200));
  trib->setToolTip("ความกว้างกระจก/แผงที่ส่งแรงลมให้เสาอลูมิเนียมเดี่ยว (ผนังกระจกและชุดประตูหน้าต่างคิดจากระยะจริง)");
  QHBoxLayout* qrow = new QHBoxLayout;
  qrow->addWidget(q);
  qrow->addWidget(kpa);
  qrow->addStretch(1);
  fm->addRow("แรงลมออกแบบ", qrow);
  fm->addRow("การแอ่นตัวยอมให้", lim);
  fm->addRow("โลหะผสมอลูมิเนียม", alloy);
  fm->addRow("ความกว้างรับลม (เสาเดี่ยว)", trib);
  top->addLayout(fm);
  top->addStretch(1);
  v->addLayout(top);
  QTableWidget* t = new QTableWidget(0, 13);
  t->setHorizontalHeaderLabels({"ชิ้น", "หน้าตัด", "ช่วง L", "รับลมกว้าง", "I ซม.⁴", "แรง กก./ม.", "แอ่น มม.", "ยอมให้", "แอ่นตัว", "หน่วยแรง MPa",
                                "ยอมให้", "แรงดัด", "แนะนำ / แรงที่จุดยึด"});
  t->verticalHeader()->setVisible(false);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->horizontalHeader()->setSectionResizeMode(12, QHeaderView::Stretch);
  v->addWidget(t, 1);
  QLabel* sum = new QLabel;
  sum->setWordWrap(true);
  v->addWidget(sum);
  QLabel* note = new QLabel("คิดแบบคานช่วงเดียวรับแรงแผ่สม่ำเสมอ: แอ่น = 5wL⁴/384EI (E = 70,000 MPa) · หน่วยแรง = M·c/I เทียบ Fy/1.65 · "
                            "ชิ้นที่ใส่เหล็กเสริม (คำสั่ง Reinforce) คิดรวมกัน: EI = E อลู·I อลู + E เหล็ก·I เหล็ก (200,000 MPa) แบ่งโมเมนต์ตามความแข็ง "
                            "เหล็กเทียบ 0.6×245 MPa · เหล็กที่สั้นกว่า 90% ของช่วงไม่นับ · "
                            "แรงลม 1 กก./ตร.ม. = 9.81 Pa · เป็นการตรวจเบื้องต้นสำหรับเลือกหน้าตัด งานจริงควรให้วิศวกรรับรอง");
  note->setWordWrap(true);
  note->setObjectName("muted");
  v->addWidget(note);
  auto run = [&, t, sum, kpa] {
    view->tp["wind.q"] = q->value();
    view->tp["wind.lim"] = lim->currentIndex();
    view->tp["wind.fy"] = fys.value(alloy->currentIndex(), 110);
    view->tp["wind.trib"] = trib->value();
    const double qk = q->value() * 9.80665 / 1000;
    kpa->setText(QString("= %1 kPa").arg(nf(qk, 2)));
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const QVector<Alu::WindRow> rows = Alu::windCheck(model, qk, lim->currentIndex(), fys.value(alloy->currentIndex(), 110), trib->value());
    QApplication::restoreOverrideCursor();
    t->setRowCount(rows.size());
    int bad = 0;
    for (int i = 0; i < rows.size(); ++i) {
      const Alu::WindRow& r = rows[i];
      auto cell = [&](int c, const QString& s, bool right = true, QColor col = QColor()) {
        QTableWidgetItem* it = new QTableWidgetItem(s);
        if (right) it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        if (col.isValid()) it->setForeground(col);
        t->setItem(i, c, it);
      };
      cell(0, r.what, false);
      cell(1, r.sec, false);
      cell(2, n0(r.L));
      cell(3, n0(r.trib));
      // with steel inside: the whole member's I as if all aluminium (E steel / E aluminium ≈ 2.86)
      cell(4, nf((r.EI > 0 ? r.EI / 70000 : r.I) / 1e4, 1));
      cell(5, nf(r.w * 1000 / 9.80665, 1));
      cell(6, nf(r.delta, 1), true, r.okD ? QColor() : BAD);
      cell(7, nf(r.lim, 1));
      cell(8, r.okD ? "✓ ผ่าน" : "✗ ไม่ผ่าน", false, r.okD ? GOOD : BAD);
      cell(9, r.steel.isEmpty() ? nf(r.sigma, 1) : nf(r.sigma, 1) + " / เหล็ก " + nf(r.sigmaS, 1), true, r.okS ? QColor() : BAD);
      cell(10, r.steel.isEmpty() ? nf(r.allow, 1) : nf(r.allow, 1) + " / " + nf(r.allowS, 0));
      cell(11, r.okS ? "✓ ผ่าน" : "✗ ไม่ผ่าน", false, r.okS ? GOOD : BAD);
      const QString react = QString("แรงที่จุดยึด %1 กก.").arg(nf(r.reaction / 9.80665, 0));
      cell(12, (r.okD && r.okS) ? react : (r.better.isEmpty() ? QString("ลดช่วง/เพิ่มจุดยึด · ") + react
                                                  : (r.better.startsWith("ต้องการ") ? r.better : "ใช้ " + r.better) + " · " + react), false,
           (r.okD && r.okS) ? QColor() : BAD);
      if (!r.okD || !r.okS) ++bad;
    }
    t->resizeColumnsToContents();
    t->horizontalHeader()->setSectionResizeMode(12, QHeaderView::Stretch);
    if (rows.isEmpty())
      sum->setText("ยังไม่มีมัลเลียน ทรานซัม เสาอลูมิเนียมตั้ง หรือชุดประตูหน้าต่างที่แบ่งช่อง ให้ตรวจในงานนี้");
    else
      sum->setText(bad ? QString("<b style='color:#c62828'>ไม่ผ่าน %1 จาก %2 ชิ้น</b> · ดูหน้าตัดที่แนะนำ หรือเปลี่ยนจากคลังหน้าตัด").arg(bad).arg(rows.size())
                       : QString("<b style='color:#1b874b'>ผ่านทั้งหมด %1 ชิ้น</b>").arg(rows.size()));
  };
  connect(q, &QDoubleSpinBox::valueChanged, &dlg, run);
  connect(lim, &QComboBox::currentIndexChanged, &dlg, run);
  connect(alloy, &QComboBox::currentIndexChanged, &dlg, run);
  connect(trib, &QDoubleSpinBox::valueChanged, &dlg, run);
  run();
  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Close);
  QPushButton* lib = bb->addButton("เปิดคลังหน้าตัด…", QDialogButtonBox::ActionRole);
  connect(lib, &QPushButton::clicked, &dlg, [&] {
    dlg.accept();
    QTimer::singleShot(0, this, [this] { showProfileLibrary(selBody); });
  });
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  v->addWidget(bb);
  dlg.exec();
}

// ---------------------------------------------------------------- frame divider and corners
void MainWindow::onDivide(int feat, double x, double y) {
  Feature* f = model.feat(feat);
  if (!f) return;
  Feature g = *f;
  QString what;
  const int mode = std::clamp(int(view->tp.value("div.mode")), 0, 3);
  const QString cell = Alu::cellCodes().value(int(view->tp.value("div.cell")), "F");
  if (!Alu::gridEdit(g, mode, x, y, cell, view->tp.value("div.equal") > 0.5, view->tp.value("div.snap"), &what)) {
    toast(what.isEmpty() ? QString("ช่องนี้เป็นแบบนั้นอยู่แล้ว") : what, !what.isEmpty());
    return;
  }
  pushUndo();
  f = model.feat(feat);
  f->S = g.S;
  if (!f->body3) {
    f->body3 = model.addBody(nextName("บานและอุปกรณ์"), "alu_black");
    model.body(f->body3)->layer = "ประตูหน้าต่าง";
  }
  rebuild();
  toast(what + " · Ctrl+Z ย้อนได้");
}

void MainWindow::onStretch(int body, int end, double len) {
  int idx = -1;
  Feature nf;
  QString what;
  if (!Alu::stretchPlan(model, body, end, len, idx, nf, &what)) {
    toast(what, true);
    return;
  }
  pushUndo();
  model.feats[idx] = nf;
  rebuild();
  const Feature* f = model.feat(nf.id);
  if (f && !f->err.isEmpty()) toast(f->err, true);
  else toast(what + " · Ctrl+Z ย้อนได้");
}

void MainWindow::autoCorners() {
  QString report;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  QVector<Feature> fs = Alu::autoCorners(model, Alu::cornerKindKey(int(view->tp.value("cor.kind"))), view->tp.value("cor.cleat") > 0.5, &report);
  QApplication::restoreOverrideCursor();
  if (fs.isEmpty()) {
    toast(report.isEmpty() ? QString("ไม่พบจุดที่โปรไฟล์มาชนกันและยังไม่ได้ต่อมุม") : report, true);
    return;
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  onCommitMany(fs, report.isEmpty() ? QString("ต่อมุม %1 จุด").arg(fs.size()) : report);
  QApplication::restoreOverrideCursor();
}
