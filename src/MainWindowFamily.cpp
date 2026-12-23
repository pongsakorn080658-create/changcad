// ChangCAD - the window / door set (family) editor: everything a set is made of, with its front view and vertical
// section drawn as it is changed; saved sets go into any stick curtain wall cell from then on.
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>

#include "Build.h"
#include "MainWindow.h"

namespace {

QString n0(double v) { return QLocale(QLocale::English).toString(std::round(v), 'f', 0); }

// the set drawn: its front (outside view) with the sash, glass and how it opens, and a vertical section through it
class FamilyPreview : public QWidget {
 public:
  FamilyPreview(const Model& m) : model(m) { setMinimumSize(560, 420); }
  Build::VentFamily fam;
  double W = 1200, H = 900;  // the size it is drawn at (a door: its height)

  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(250, 251, 253));
    const Build::CwLayout::Vent& v = fam.v;
    const bool door = v.door();
    auto size = [&](const QString& s) {
      QVector<SkShape> l;
      QRectF b;
      return Build::section(s, model, nullptr, l, b) ? b.size() : QSizeF(45, 100);
    };
    const double fsw = size(v.fs).width(), ftw = size(v.ft).width(), fbw = door ? 0 : size(v.fb).width();
    const double ssw = size(v.ss).width(), stw = size(v.st).width(), sbw = size(v.sb).width();
    const double gap = v.gap;
    const double w = door && v.kind == 6 ? std::max(W, 1800.0) : W, h = door ? (fam.h > 0 ? fam.h : 2400) : (fam.h > 0 ? fam.h : H);
    const QRectF frontBox(16, 34, width() * 0.56 - 24, height() - 70);
    const QRectF secBox(width() * 0.56 + 8, 34, width() * 0.44 - 24, height() - 80);
    p.setPen(QColor(40, 48, 60));
    QFont bold = font();
    bold.setBold(true);
    p.setFont(bold);
    p.drawText(QPointF(frontBox.left(), 22), "รูปด้าน (มองจากภายนอก)");
    p.drawText(QPointF(secBox.left(), 22), "รูปตัดแนวตั้ง");
    p.setFont(font());
    // ---- front
    const double sc = std::min(frontBox.width() / (w + 300), frontBox.height() / (h + 300));
    const QPointF o(frontBox.center().x() - w * sc / 2, frontBox.center().y() + h * sc / 2);
    auto P = [&](double s, double z) { return QPointF(o.x() + s * sc, o.y() - z * sc); };
    auto poly = [&](const QVector<QPointF>& pts, const QColor& fill) {
      QPolygonF q;
      for (const QPointF& a : pts) q << P(a.x(), a.y());
      p.setBrush(fill);
      p.setPen(QPen(QColor(60, 70, 85), 1));
      p.drawPolygon(q);
    };
    // the wall's transoms round it (dashed) where the frame does not stand in for them
    p.setPen(QPen(QColor(120, 130, 150), 1, Qt::DashLine));
    p.setBrush(Qt::NoBrush);
    const double tw = 65;
    if (!(v.rep & 2)) p.drawRect(QRectF(P(-150, h + tw), P(w + 150, h)));
    if (!(v.rep & 1) && !door) p.drawRect(QRectF(P(-150, 0), P(w + 150, -tw)));
    // four members round a rectangle, butt or mitred
    auto frame4 = [&](double s0, double s1, double z0, double z1, double wS, double wT, double wB, bool mit, const QColor& col) {
      if (mit) {
        poly({{s0, z0}, {s0 + wS, z0 + wB}, {s0 + wS, z1 - wT}, {s0, z1}}, col);
        poly({{s1, z0}, {s1, z1}, {s1 - wS, z1 - wT}, {s1 - wS, z0 + wB}}, col);
        if (wB > 0) poly({{s0, z0}, {s1, z0}, {s1 - wS, z0 + wB}, {s0 + wS, z0 + wB}}, col);
        poly({{s0 + wS, z1 - wT}, {s1 - wS, z1 - wT}, {s1, z1}, {s0, z1}}, col);
      } else {
        poly({{s0, z0}, {s0 + wS, z0}, {s0 + wS, z1}, {s0, z1}}, col);
        poly({{s1 - wS, z0}, {s1, z0}, {s1, z1}, {s1 - wS, z1}}, col);
        if (wB > 0) poly({{s0 + wS, z0}, {s1 - wS, z0}, {s1 - wS, z0 + wB}, {s0 + wS, z0 + wB}}, col);
        poly({{s0 + wS, z1 - wT}, {s1 - wS, z1 - wT}, {s1 - wS, z1}, {s0 + wS, z1}}, col);
      }
    };
    const QColor frameC(196, 202, 212), sashC(168, 178, 194), glassC(170, 210, 235, 150);
    frame4(0, w, 0, h, fsw, ftw, fbw, v.joint & 1, frameC);
    QVector<QRectF> sashes;
    if (door) {
      const double a0 = fsw + gap, a1 = w - fsw - gap, c0 = 8, c1 = h - ftw - gap;
      if (v.kind == 6) sashes = {QRectF(a0, c0, (a1 - a0) / 2 - 1.5, c1 - c0), QRectF((a0 + a1) / 2 + 1.5, c0, (a1 - a0) / 2 - 1.5, c1 - c0)};
      else sashes = {QRectF(a0, c0, a1 - a0, c1 - c0)};
    } else {
      sashes = {QRectF(fsw + gap, fbw + gap, w - 2 * (fsw + gap), h - fbw - ftw - 2 * gap)};
    }
    for (int i = 0; i < sashes.size(); ++i) {
      const QRectF& r = sashes[i];
      frame4(r.left(), r.right(), r.top(), r.bottom(), ssw, stw, sbw, !door && (v.joint & 2), sashC);
      poly({{r.left() + ssw, r.top() + sbw}, {r.right() - ssw, r.top() + sbw}, {r.right() - ssw, r.bottom() - stw}, {r.left() + ssw, r.bottom() - stw}},
           glassC);
      // how it opens: lines meet at the hinge side
      p.setPen(QPen(QColor(200, 70, 50), 1.2, Qt::DashLine));
      const QPointF bl = P(r.left() + ssw, r.top() + sbw), br = P(r.right() - ssw, r.top() + sbw), tl = P(r.left() + ssw, r.bottom() - stw),
                    tr = P(r.right() - ssw, r.bottom() - stw);
      const bool hingeLeft = v.kind == 2 || v.kind == 4 || (v.kind == 6 && i == 0);
      if (v.kind == 1) {
        p.drawLine(bl, QPointF((tl.x() + tr.x()) / 2, tl.y()));
        p.drawLine(br, QPointF((tl.x() + tr.x()) / 2, tr.y()));
      } else {
        const QPointF mid = hingeLeft ? QPointF(bl.x(), (bl.y() + tl.y()) / 2) : QPointF(br.x(), (br.y() + tr.y()) / 2);
        p.drawLine(hingeLeft ? br : bl, mid);
        p.drawLine(hingeLeft ? tr : tl, mid);
      }
      // the handle(s)
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(50, 55, 65));
      const int nh = door ? 1 : std::max(1, v.hd);
      for (int q = 0; q < nh; ++q) {
        QPointF c;
        if (v.kind == 1) c = P(nh >= 2 ? r.left() + r.width() * (q == 0 ? 0.25 : 0.75) : r.center().x(), r.top() + sbw / 2);
        else {
          const double hs = hingeLeft ? r.right() - ssw / 2 : r.left() + ssw / 2;
          c = P(hs, door ? r.top() + 1050 : nh >= 2 ? r.top() + r.height() * (q == 0 ? 0.3 : 0.7) : r.center().y());
        }
        const bool flat = v.kind == 1;
        p.drawRoundedRect(QRectF(c.x() - (flat ? 14 : 3), c.y() - (flat ? 3 : 14), flat ? 28 : 6, flat ? 6 : 28), 2, 2);
      }
    }
    // dimensions
    p.setPen(QColor(40, 48, 60));
    p.drawText(QRectF(P(0, -40).x(), P(0, -40).y(), w * sc, 18), Qt::AlignCenter, n0(w));
    p.save();
    p.translate(P(w + 60, h / 2));
    p.rotate(-90);
    p.drawText(QRectF(-60, -9, 120, 18), Qt::AlignCenter, n0(h));
    p.restore();
    const QRectF s0 = sashes.value(0);
    QString info = door ? QString("วงกบ %1 × %2 · บาน %3 × %4").arg(n0(w), n0(h), n0(s0.width()), n0(s0.height()))
                        : QString("กรอบนอก %1 × %2 · บาน %3 × %4 · กระจกเห็น %5 × %6")
                              .arg(n0(w), n0(h), n0(s0.width()), n0(s0.height()), n0(s0.width() - 2 * ssw), n0(s0.height() - stw - sbw));
    p.drawText(QRectF(frontBox.left(), height() - 32, width() - 32, 16), Qt::AlignLeft, info);
    const QString joints = QString("มุมกรอบนอก: %1 · มุมบาน: %2 · %3")
                               .arg(v.joint & 1 ? "ตัดบาก 45°" : "ตัดฉาก", v.joint & 2 ? "ตัดบาก 45°" : "ตัดฉาก",
                                    v.rep == 0   ? "อยู่ในช่อง (ระหว่างทรานซัม)"
                                    : v.rep == 3 ? "กรอบบน-ล่างแทนทรานซัม"
                                    : v.rep == 1 ? "กรอบล่างแทนทรานซัม"
                                                 : "กรอบบนแทนทรานซัม");
    p.drawText(QRectF(frontBox.left(), height() - 16, width() - 32, 16), Qt::AlignLeft, joints);

    // ---- vertical section through the middle: outside on the left, the members' sections drawn as they are
    const Build::GlassSpec gs = v.gls.isEmpty() ? Build::GlassSpec::make(0, "10", 0) : Build::GlassSpec::read(v.gls, 10);
    const double gy = 15, gt = gs.total();
    double depth = 0;
    for (const QString& sp : {v.ft, v.fb, v.st, v.sb}) depth = std::max(depth, size(sp).height());
    const double hz = std::min(h, 1400.0);  // a tall one drawn shortened
    const double ss = std::min(secBox.width() / (depth + gy + gt + 140), secBox.height() / (hz + 220));
    const QPointF so(secBox.left() + (gy + gt + 70) * ss, secBox.center().y() + hz * ss / 2);
    auto S = [&](double y, double z) { return QPointF(so.x() + y * ss, so.y() - z * ss); };
    auto member = [&](const QString& sp, double zc, const QColor& col) {
      QVector<SkShape> loops;
      QRectF b;
      if (!Build::section(sp, model, nullptr, loops, b)) return;
      QPainterPath path;
      path.setFillRule(Qt::OddEvenFill);
      for (const SkShape& sh : loops) {
        const QVector<QPointF> pts = Build::loopPoints(sh);
        if (pts.size() < 2) continue;
        // the section's width runs up the wall, its depth into the building
        auto at = [&](const QPointF& q) { return S(q.y() - b.top(), zc + (q.x() - b.center().x())); };
        path.moveTo(at(pts[0]));
        for (int k = 1; k < pts.size(); ++k) path.lineTo(at(pts[k]));
        path.closeSubpath();
      }
      p.setBrush(col);
      p.setPen(QPen(QColor(50, 60, 75), 1));
      p.drawPath(path);
    };
    const double zb = 0, zt = hz;
    if (!door) member(v.fb, zb + fbw / 2, frameC);
    member(v.ft, zt - ftw / 2, frameC);
    const double c0 = door ? 8 : zb + fbw + gap, c1 = zt - ftw - gap;
    member(v.sb, c0 + sbw / 2, sashC);
    member(v.st, c1 - stw / 2, sashC);
    // the glass in front, layer by layer
    p.setPen(QPen(QColor(70, 120, 160), 1));
    p.setBrush(glassC);
    for (const auto& sl : gs.slabs()) {
      const double y0 = -(gy + gt) + sl.first, y1 = y0 + sl.second;
      p.drawRect(QRectF(S(y0, c1 - stw / 2 + 10), S(y1, c0 + sbw / 2 - 10)).normalized());
    }
    // the transom lines it stands in for / sits between
    p.setPen(QPen(QColor(120, 130, 150), 1, Qt::DashLine));
    for (double z : {zb, zt}) p.drawLine(S(-gy - gt - 40, z), S(depth + 40, z));
    p.setPen(QColor(40, 48, 60));
    p.drawText(QRectF(S(-gy - gt - 70, hz + 60), S(-gy, hz + 20)).normalized(), Qt::AlignLeft, "นอก");
    p.drawText(QRectF(S(depth - 40, hz + 60), S(depth + 60, hz + 20)).normalized(), Qt::AlignRight, "ใน");
    p.drawText(QRectF(secBox.left(), secBox.bottom() - 40, secBox.width(), 36), Qt::AlignLeft | Qt::TextWordWrap,
               gs.label() + (v.glz == 0 ? " · ซิลิโคนโครงสร้าง + spacer tape" : " · ยางอัด + คิ้วกดกระจก") + (h > hz ? " · ย่อความสูง" : ""));
  }

 private:
  const Model& model;
};

}  // namespace

// the set editor: start from a set (a new one, one of the list or the window clicked) and save it under a name
void MainWindow::familyEditor(const Build::VentFamily& start) {
  QDialog dlg(this);
  dlg.setWindowTitle("ชุดบาน / ประตู (แฟมิลี่)");
  dlg.resize(1120, 680);
  QHBoxLayout* top = new QHBoxLayout(&dlg);
  QScrollArea* sa = new QScrollArea;
  sa->setWidgetResizable(true);
  sa->setMinimumWidth(430);
  QWidget* fw = new QWidget;
  QFormLayout* form = new QFormLayout(fw);
  sa->setWidget(fw);
  top->addWidget(sa);
  QVBoxLayout* right = new QVBoxLayout;
  FamilyPreview* pv = new FamilyPreview(model);
  right->addWidget(pv, 1);
  QDialogButtonBox* bb = new QDialogButtonBox;
  QPushButton* save = bb->addButton("บันทึกชุด", QDialogButtonBox::AcceptRole);
  save->setObjectName("primary");
  bb->addButton("ยกเลิก", QDialogButtonBox::RejectRole);
  right->addWidget(bb);
  top->addLayout(right, 1);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

  Build::VentFamily fam = start;
  if (fam.name.isEmpty()) fam.name = "ชุดใหม่";
  pv->fam = fam;

  auto group = [&](const QString& t) {
    QLabel* l = new QLabel("<b>" + t + "</b>");
    l->setContentsMargins(0, 8, 0, 0);
    form->addRow(l);
  };
  QLineEdit* name = new QLineEdit(start.own || start.name.isEmpty() ? fam.name : fam.name + " (ของฉัน)");
  form->addRow("ชื่อชุด", name);

  group("ชนิดและการวางในช่อง");
  QComboBox* kind = new QComboBox;
  kind->addItems(Build::ventKinds());
  kind->setCurrentIndex(fam.v.kind - 1);
  form->addRow("ชนิด", kind);
  QComboBox* place = new QComboBox;
  place->addItems({"อยู่ในช่อง (ระหว่างทรานซัม)", "กรอบล่างแทนทรานซัมล่าง", "กรอบบนแทนทรานซัมบน", "กรอบบน-ล่างแทนทรานซัมทั้งสอง"});
  place->setCurrentIndex(fam.v.rep);
  place->setToolTip("อยู่ในช่อง: กรอบนอกอยู่ระหว่างทรานซัมของผนัง · แทนทรานซัม: กรอบนอกบน / ล่างเป็นทรานซัมของช่องนั้นเลย (ไม่มีทรานซัมซ้อน)");
  form->addRow("วางในช่อง", place);
  QComboBox* align = new QComboBox;
  align->addItems({"กึ่งกลางกรอบตรงแนวทรานซัม", "ผิวบนเสมอทรานซัม", "ผิวล่างเสมอทรานซัม"});
  align->setCurrentIndex(fam.v.al);
  align->setToolTip("กรอบที่แทนทรานซัม วางให้แนวตรงกับทรานซัมช่องข้างๆ: กึ่งกลางตรงกัน หรือผิวบน / ผิวล่างเสมอกัน");
  form->addRow("แนวกรอบเทียบทรานซัม", align);

  group("โปรไฟล์ 6 ตัว");
  auto prof = [&](const QString& label, const QString& cur) {
    QComboBox* pc = new QComboBox;
    pc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    pc->setMinimumContentsLength(8);
    pc->setEditable(true);
    pc->setInsertPolicy(QComboBox::NoInsert);
    for (const Build::Preset& p : Build::presets("alu")) pc->addItem(p.label, p.name);
    for (const ProfileDef& p : model.profiles) pc->addItem("หน้าตัดของฉัน: " + p.name, "USER:" + p.name);
    int ci = pc->findData(cur);
    if (ci < 0) {
      pc->addItem(cur, cur);
      ci = pc->count() - 1;
    }
    pc->setCurrentIndex(ci);
    pc->setToolTip("เลือกจากคลัง หรือหน้าตัดที่วาดเอง (หน้าตัดของฉัน) หรือพิมพ์ เช่น ALU 44.5x101.6x1.6");
    form->addRow(label, pc);
    return pc;
  };
  QComboBox* pfs = prof("กรอบนอก / วงกบ ข้าง", fam.v.fs);
  QComboBox* pft = prof("กรอบนอก / วงกบ บน", fam.v.ft);
  QComboBox* pfb = prof("กรอบนอก ล่าง", fam.v.fb);
  QComboBox* pss = prof("กรอบบาน ข้าง", fam.v.ss);
  QComboBox* pst = prof("กรอบบาน บน", fam.v.st);
  QComboBox* psb = prof("กรอบบาน ล่าง", fam.v.sb);

  group("รอยต่อและระยะ");
  QComboBox* jf = new QComboBox;
  jf->addItems({"ตัดฉาก (ข้างยาวเต็ม บน-ล่างชนระหว่าง)", "ตัดบาก 45° ทุกมุม"});
  jf->setCurrentIndex(fam.v.joint & 1 ? 1 : 0);
  form->addRow("มุมกรอบนอก", jf);
  QComboBox* js = new QComboBox;
  js->addItems({"ตัดฉาก (ข้างยาวเต็ม บน-ล่างชนระหว่าง)", "ตัดบาก 45° ทุกมุม"});
  js->setCurrentIndex(fam.v.joint & 2 ? 1 : 0);
  form->addRow("มุมกรอบบาน", js);
  QDoubleSpinBox* gap = new QDoubleSpinBox;
  gap->setRange(0, 50);
  gap->setDecimals(1);
  gap->setSuffix(" มม.");
  gap->setValue(fam.v.gap);
  form->addRow("ช่องว่างกรอบนอก-บาน", gap);

  group("กระจกและการยึดกระจก");
  QComboBox* gown = new QComboBox;
  gown->addItems({"ตามผนังกระจก", "กำหนดเองในชุดนี้"});
  gown->setCurrentIndex(fam.v.gls.isEmpty() ? 0 : 1);
  form->addRow("กระจก", gown);
  const Build::GlassSpec g0 = fam.v.gls.isEmpty() ? Build::GlassSpec::make(0, "10", 0) : Build::GlassSpec::read(fam.v.gls, 10);
  QComboBox* gk = new QComboBox;
  for (int k = 0; k < 3; ++k) gk->addItem(Build::glassKindName(k));
  gk->setCurrentIndex(g0.kind);
  QComboBox* gl = new QComboBox;
  gl->setEditable(true);
  gl->setInsertPolicy(QComboBox::NoInsert);
  gl->addItems(Build::glassMarket(g0.kind));
  gl->setCurrentText(g0.kind == 1 ? QString::number(g0.total(), 'g', 6) : g0.layers());
  gl->setToolTip("ความหนาตามตลาด หรือพิมพ์เอง เช่น 10 · 6.38 · 5+1.52+5 · 6+12+6");
  QComboBox* gtr = new QComboBox;
  for (int k = 0; k < 3; ++k) gtr->addItem(Build::glassTreatName(k));
  gtr->setCurrentIndex(g0.treat);
  form->addRow("ชนิดกระจก", gk);
  form->addRow("ความหนา / ชั้น", gl);
  form->addRow("การอบ", gtr);
  QComboBox* glz = new QComboBox;
  glz->addItems({"ซิลิโคนโครงสร้าง + spacer tape (SSG)", "ยางอัด + คิ้วกดกระจก"});
  glz->setCurrentIndex(fam.v.glz);
  form->addRow("ยึดกระจกกับบาน", glz);

  group("อุปกรณ์");
  QSpinBox* hd = new QSpinBox;
  hd->setRange(1, 4);
  hd->setValue(std::max(1, fam.v.hd));
  hd->setSuffix(" ชุด");
  form->addRow("มือจับ / ล็อค", hd);
  QComboBox* hw = new QComboBox;
  hw->addItems({"บานพับ + โช้คอัพ", "ฟลอร์สปริง"});
  hw->setCurrentIndex(fam.v.hw);
  form->addRow("อุปกรณ์ประตู", hw);

  group("ค่าหลัก (ใส่ช่องแล้วปรับให้อัตโนมัติ)");
  QCheckBox* hAuto = new QCheckBox("สูงตามช่อง");
  hAuto->setChecked(fam.h <= 0);
  QDoubleSpinBox* hh = new QDoubleSpinBox;
  hh->setRange(200, 6000);
  hh->setDecimals(0);
  hh->setSuffix(" มม.");
  hh->setValue(fam.h > 0 ? fam.h : (fam.v.door() ? 2400 : 900));
  hh->setToolTip("ความสูงกรอบนอก / วงกบ · ใส่ช่องแล้วทรานซัมของช่องเลื่อนให้พอดี");
  QWidget* hrow = new QWidget;
  QHBoxLayout* hl = new QHBoxLayout(hrow);
  hl->setContentsMargins(0, 0, 0, 0);
  hl->addWidget(hh, 1);
  hl->addWidget(hAuto);
  form->addRow("ความสูงกรอบ", hrow);
  QCheckBox* sAuto = new QCheckBox("ตามช่อง");
  sAuto->setChecked(fam.sill < 0);
  QDoubleSpinBox* sl = new QDoubleSpinBox;
  sl->setRange(0, 6000);
  sl->setDecimals(0);
  sl->setSuffix(" มม.");
  sl->setValue(fam.sill >= 0 ? fam.sill : 900);
  sl->setToolTip("ระยะจากระดับพื้นชั้นนั้นถึงใต้กรอบนอก");
  QWidget* srow = new QWidget;
  QHBoxLayout* sl2 = new QHBoxLayout(srow);
  sl2->setContentsMargins(0, 0, 0, 0);
  sl2->addWidget(sl, 1);
  sl2->addWidget(sAuto);
  form->addRow("ใต้กรอบสูงจากพื้น", srow);
  QLabel* note = new QLabel(
      "ใส่ชุดลงช่องผนังกระจก: บานปรับระดับและความสูงตามค่าหลักนี้ให้อัตโนมัติ (หรือเติมเต็มช่องถ้าเลือก \"ตามช่อง\") · "
      "ยืด / ปรับเองในช่องได้ แล้วโปรแกรมจำค่าหลักใหม่ไว้ใช้ครั้งต่อไป");
  note->setWordWrap(true);
  form->addRow(note);

  // read the form back into a set
  auto read = [=]() {
    Build::VentFamily x = start;
    x.name = name->text().trimmed();
    auto pv2 = [](QComboBox* pc) {
      QString v = pc->currentData().toString();
      if (pc->currentText() != pc->itemText(pc->currentIndex()) || v.isEmpty()) v = pc->currentText().trimmed();
      return v;
    };
    x.v.kind = kind->currentIndex() + 1;
    x.v.rep = place->currentIndex();
    if (x.v.door()) x.v.rep &= 2;
    x.v.al = align->currentIndex();
    x.v.fs = pv2(pfs), x.v.ft = pv2(pft), x.v.fb = pv2(pfb), x.v.ss = pv2(pss), x.v.st = pv2(pst), x.v.sb = pv2(psb);
    x.v.joint = (jf->currentIndex() ? 1 : 0) | (js->currentIndex() ? 2 : 0);
    x.v.gap = gap->value();
    x.v.gls = gown->currentIndex() ? Build::GlassSpec::make(gk->currentIndex(), gl->currentText(), gtr->currentIndex()).store() : QString();
    x.v.glz = glz->currentIndex();
    x.v.hd = hd->value();
    x.v.hw = hw->currentIndex();
    x.h = hAuto->isChecked() ? 0 : hh->value();
    x.sill = sAuto->isChecked() || x.v.door() ? -1 : sl->value();
    x.v.fam = x.name;
    return x;
  };
  auto refresh = [=]() {
    const Build::VentFamily x = read();
    const bool door = x.v.door();
    pfb->setEnabled(!door);
    align->setEnabled(x.v.rep != 0);
    hw->setEnabled(door);
    hd->setEnabled(!door);
    for (QWidget* w : {static_cast<QWidget*>(gk), static_cast<QWidget*>(gl), static_cast<QWidget*>(gtr)}) w->setEnabled(gown->currentIndex() == 1);
    hh->setEnabled(!hAuto->isChecked());
    sl->setEnabled(!sAuto->isChecked() && !door);
    sAuto->setEnabled(!door);
    pv->fam = x;
    pv->update();
  };
  for (QComboBox* c : {kind, place, align, pfs, pft, pfb, pss, pst, psb, jf, js, gown, gk, gtr, glz, hw})
    connect(c, &QComboBox::currentIndexChanged, &dlg, [refresh](int) { refresh(); });
  for (QComboBox* c : {pfs, pft, pfb, pss, pst, psb, gl}) connect(c->lineEdit(), &QLineEdit::editingFinished, &dlg, refresh);
  connect(gl, &QComboBox::currentTextChanged, &dlg, [refresh](const QString&) { refresh(); });
  connect(gk, &QComboBox::activated, &dlg, [gl](int k) {
    static const char* d[] = {"10", "10.76", "6+12+6"};
    gl->blockSignals(true);
    gl->clear();
    gl->addItems(Build::glassMarket(k));
    gl->setCurrentText(d[std::clamp(k, 0, 2)]);
    gl->blockSignals(false);
  });
  for (QDoubleSpinBox* s : {gap, hh, sl}) connect(s, &QDoubleSpinBox::valueChanged, &dlg, [refresh](double) { refresh(); });
  connect(hd, &QSpinBox::valueChanged, &dlg, [refresh](int) { refresh(); });
  for (QCheckBox* c : {hAuto, sAuto}) connect(c, &QCheckBox::toggled, &dlg, [refresh](bool) { refresh(); });
  refresh();

  connect(bb, &QDialogButtonBox::accepted, &dlg, [&] {
    Build::VentFamily x = read();
    if (x.name.isEmpty()) {
      QMessageBox::information(&dlg, "ชุดบาน / ประตู", "ตั้งชื่อชุดก่อนบันทึก");
      return;
    }
    // a name of the program's own sets stays theirs: the user's copy gets its own name
    for (const Build::VentFamily& b : Build::ventFamilies())
      if (!b.own && b.name == x.name) x.name += " (ของฉัน)";
    x.v.fam = x.name;
    Build::saveVentFamily(x);
    // pick it for the next cell clicked
    const QVector<Build::VentFamily> all = Build::ventFamilies();
    for (int k = 0; k < all.size(); ++k)
      if (all[k].name == x.name) view->tp["div.fam"] = k + 1;
    toast("บันทึกชุด \"" + x.name + "\" แล้ว · กด \"ใส่ชุดนี้\" แล้วคลิกช่องผนังกระจก");
    dlg.accept();
  });
  dlg.exec();
  QTimer::singleShot(0, this, [this] { fillProps(); });
}

// the user's sets kept in a file / read back from one (to another computer, or to keep)
void MainWindow::familiesFile(bool save) {
  if (save) {
    const QString fn = QFileDialog::getSaveFileName(this, "ส่งออกชุดบาน / ประตู", "ChangCAD-sets.ccfam", "ชุดบาน / ประตู (*.ccfam)");
    if (fn.isEmpty()) return;
    QFile f(fn);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
      toast("บันทึกไฟล์ไม่ได้");
      return;
    }
    QTextStream(&f) << Build::familiesText();
    toast("ส่งออกชุดของฉันแล้ว · " + fn);
    return;
  }
  const QString fn = QFileDialog::getOpenFileName(this, "นำเข้าชุดบาน / ประตู", QString(), "ชุดบาน / ประตู (*.ccfam *.txt)");
  if (fn.isEmpty()) return;
  QFile f(fn);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
    toast("เปิดไฟล์ไม่ได้");
    return;
  }
  const int n = Build::readFamiliesText(QTextStream(&f).readAll());
  toast(QString("นำเข้าชุด %1 ชุด").arg(n));
  QTimer::singleShot(0, this, [this] { fillProps(); });
}
