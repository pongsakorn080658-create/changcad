// ChangCAD - main window: building, aluminium and sheet work. CAD plans with their layers,
// object layers, moving / copying / deleting parts, tool settings, settings of the new steps,
// flat patterns of folded panels, and the tooltips of every tool.
#include "MainWindow.h"

#include "Build.h"
#include "Alu.h"
#include "Workshop.h"
#include "Fab.h"
#include "Kits.h"
#include "ToyKit.h"
#include "FileIO.h"
#include "Materials.h"
#include "Plan.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QSlider>
#include <QStandardPaths>
#include <QTimer>
#include <QTreeWidget>
#include <QToolButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QTableWidget>
#include <QHeaderView>
#include <QTextStream>
#include <QSaveFile>
#include <QDesktopServices>
#include <QUrl>
#include <QSettings>

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <gp_Quaternion.hxx>

QIcon mwIcon(const QString& name, int px);  // MainWindow.cpp

namespace {
// The section drawn as it will sit (a member: looking along its line from the first point; a post: from above, on the
// plan), turned as set, with 9 points to click: which point of the section is on the line / at the clicked point.
class AnchorPad : public QWidget {
 public:
  // src: the section now (loops, box), whether it stands up, its turn in degrees
  using Src = std::function<bool(QVector<SkShape>&, QRectF&, bool&, double&)>;
  AnchorPad(Src src, int av, int ah, std::function<void(int, int)> pick) : src_(std::move(src)), av_(av), ah_(ah), pick_(std::move(pick)) {
    setMinimumSize(150, 128);
    setMouseTracking(true);
    setCursor(Qt::PointingHandCursor);
    setToolTip("คลิกจุดบนหน้าตัด = จุดที่วางลงบนเส้น / จุดที่คลิก (มุม กึ่งกลางขอบ หรือศูนย์กลาง)");
  }
  QSize sizeHint() const override { return {190, 150}; }

 private:
  Src src_;
  int av_, ah_, hov_ = -1;
  std::function<void(int, int)> pick_;
  QVector<SkShape> loops_;
  QRectF box_;
  bool post_ = false;
  double roll_ = 0;
  double k_ = 1;
  QPointF c0_, cv_;
  bool load() {
    double deg = 0;
    if (!src_ || !src_(loops_, box_, post_, deg) || box_.width() <= 0 || box_.height() <= 0) return false;
    roll_ = deg * M_PI / 180;
    QRectF b;
    for (const QPointF& q : {box_.topLeft(), box_.topRight(), box_.bottomLeft(), box_.bottomRight()}) {
      const QPointF v = view(q.x(), q.y());
      b = b.isNull() ? QRectF(v, QSizeF(1e-9, 1e-9)) : b.united(QRectF(v, QSizeF(1e-9, 1e-9)));
    }
    k_ = std::min((width() - 36) / std::max(1.0, b.width()), (height() - 40) / std::max(1.0, b.height()));
    cv_ = b.center();
    c0_ = QPointF(width() / 2.0, (height() - 14) / 2.0);
    return true;
  }
  // section x, y -> view (right, up): x runs left of the line looking along it, or east on the plan for a post
  QPointF view(double x, double y) const {
    const double c = std::cos(roll_), s = std::sin(roll_);
    return QPointF((post_ ? 1 : -1) * (x * c - y * s), x * s + y * c);
  }
  QPointF screen(double x, double y) const {
    const QPointF v = view(x, y);
    return QPointF(c0_.x() + (v.x() - cv_.x()) * k_, c0_.y() - (v.y() - cv_.y()) * k_);
  }
  QPointF dot(int av, int ah) const {
    const double y = av == 1 ? box_.bottom() : av == 2 ? box_.top() : box_.center().y();
    const double xl = post_ ? box_.left() : box_.right(), xr = post_ ? box_.right() : box_.left();
    return screen(ah == 1 ? xl : ah == 2 ? xr : box_.center().x(), y);
  }
  int nearest(const QPointF& m) const {
    int best = -1;
    double bd = 16;
    for (int i = 0; i < 9; ++i) {
      const double d = QLineF(dot(i / 3, i % 3), m).length();
      if (d < bd) bd = d, best = i;
    }
    return best;
  }
  static QString name(int av, int ah) {
    static const char* v[] = {"กลาง", "บน", "ล่าง"};
    static const char* h[] = {"กึ่งกลาง", "ซ้าย", "ขวา"};
    if (av == 0 && ah == 0) return "ศูนย์กลางหน้าตัด";
    return QString("ขอบ%1 %2").arg(v[av], h[ah]);
  }
  void paintEvent(QPaintEvent*) override {
    QPainter g(this);
    g.setRenderHint(QPainter::Antialiasing);
    g.fillRect(rect(), palette().base());
    if (!load()) {
      g.drawText(rect(), Qt::AlignCenter, "เลือกหน้าตัดก่อน");
      return;
    }
    QPainterPath path;
    path.setFillRule(Qt::OddEvenFill);
    for (const SkShape& s : loops_) {
      const QVector<QPointF> pts = Build::loopPoints(s);
      if (pts.size() < 2) continue;
      QPolygonF poly;
      for (const QPointF& q : pts) poly << screen(q.x(), q.y());
      path.addPolygon(poly);
      path.closeSubpath();
    }
    g.setPen(QPen(palette().text().color(), 1.2));
    g.setBrush(QColor(140, 155, 175, 110));
    g.drawPath(path);
    QPolygonF frame;
    for (const QPointF& q : {box_.topLeft(), box_.topRight(), box_.bottomRight(), box_.bottomLeft()}) frame << screen(q.x(), q.y());
    g.setPen(QPen(QColor(120, 120, 120), 1, Qt::DashLine));
    g.setBrush(Qt::NoBrush);
    g.drawPolygon(frame);
    for (int i = 0; i < 9; ++i) {
      const bool on = i / 3 == av_ && i % 3 == ah_;
      g.setPen(QPen(Qt::white, 1));
      g.setBrush(on ? QColor(255, 130, 20) : i == hov_ ? QColor(255, 190, 120) : QColor(70, 130, 220));
      const double r = on ? 6.5 : 4.5;
      g.drawEllipse(dot(i / 3, i % 3), r, r);
    }
    g.setPen(palette().text().color());
    g.drawText(QRectF(0, height() - 16, width(), 16), Qt::AlignCenter,
               QString("%1 · %2").arg(name(av_, ah_), post_ ? QString("มองจากบน") : QString("มองตามแนวที่วาด")));
  }
  void mouseMoveEvent(QMouseEvent* e) override {
    if (!load()) return;
    const int h = nearest(e->position());
    if (h != hov_) hov_ = h, update();
  }
  void leaveEvent(QEvent*) override {
    hov_ = -1;
    update();
  }
  void mousePressEvent(QMouseEvent* e) override {
    if (!load()) return;
    const int i = nearest(e->position());
    if (i < 0) return;
    av_ = i / 3, ah_ = i % 3;
    update();
    if (pick_) pick_(av_, ah_);
  }
};
}  // namespace

static QString num(double v) {
  QString s = QString::number(v, 'f', 2);
  while (s.contains('.') && (s.endsWith('0') || s.endsWith('.'))) s.chop(1);
  return s == "-0" ? "0" : s;
}

// the glass rows: its kind, the make-up (the market sizes listed, or typed: "10", "6.38", "5+1.52+5", "6+12+6"), how it
// is toughened; done() gets the new glass after the event that changed it has finished
static void glassRows(QFormLayout* form, QObject* ctx, const Build::GlassSpec& cur, std::function<void(const Build::GlassSpec&)> done) {
  QComboBox* kc = new QComboBox;
  for (int k = 0; k < 3; ++k) kc->addItem(Build::glassKindName(k));
  kc->setCurrentIndex(cur.kind);
  kc->setToolTip("กระจกธรรมดาแผ่นเดียว · ลามิเนต (กระจก + ฟิล์ม PVB + กระจก) · อินซูเลท (กระจก + ช่องอากาศ + กระจก)");
  QComboBox* lc = new QComboBox;
  lc->setEditable(true);
  lc->setInsertPolicy(QComboBox::NoInsert);
  lc->addItems(Build::glassMarket(cur.kind));
  const QString now = cur.kind == 1 ? QString::number(cur.total(), 'g', 6) : cur.layers();
  if (lc->findText(now) < 0) lc->addItem(now);
  lc->setCurrentText(now);
  lc->setToolTip("ความหนาตามท้องตลาด หรือพิมพ์เอง (มม.) เช่น 10 · 6.38 · 5+1.52+5 (ลามิเนต) · 6+12+6 (อินซูเลท) · 6+12+6.38 · 6+12+6+12+6");
  QComboBox* tc = new QComboBox;
  for (int k = 0; k < 3; ++k) tc->addItem(Build::glassTreatName(k));
  tc->setCurrentIndex(cur.treat);
  QLabel* info = new QLabel(QString("%1 · หนารวม %2 มม.").arg(cur.label()).arg(cur.total(), 0, 'g', 6));
  info->setWordWrap(true);
  form->addRow("ชนิดกระจก", kc);
  form->addRow("ความหนา / ชั้น", lc);
  form->addRow("การอบ", tc);
  form->addRow(info);
  auto send = [ctx, done](const Build::GlassSpec& g) { QTimer::singleShot(0, ctx, [done, g] { done(g); }); };
  QObject::connect(kc, &QComboBox::activated, ctx, [kc, tc, send, cur](int k) {
    if (k == cur.kind) return;
    // a new kind starts from its usual size
    static const char* d[] = {"10", "10.76", "6+12+6"};
    send(Build::GlassSpec::make(k, d[std::clamp(k, 0, 2)], tc->currentIndex()));
  });
  auto typed = [kc, lc, tc, send, cur] {
    const Build::GlassSpec g = Build::GlassSpec::make(kc->currentIndex(), lc->currentText(), tc->currentIndex());
    if (!(g == cur)) send(g);
  };
  QObject::connect(lc, &QComboBox::activated, ctx, [typed](int) { typed(); });
  QObject::connect(lc->lineEdit(), &QLineEdit::editingFinished, ctx, typed);
  QObject::connect(tc, &QComboBox::activated, ctx, [typed](int) { typed(); });
}

// ---------------------------------------------------------------- tooltips
QString MainWindow::toolTipFor(Tool t, const QString& label, const QString& key) {
  static const QMap<Tool, const char*> D{
      {Tool::Select, "คลิกชิ้นงานเพื่อเลือก · ลากกรอบเลือกหลายชิ้นแบบแคด · ลากชิ้นงาน = ย้าย · คลิกขวา = เมนู · Shift + กดล้อเมาส์ลาก = หมุนมุมมอง"},
      {Tool::Rect, "วาดสี่เหลี่ยมบนพื้นหรือบนหน้าชิ้นงาน: คลิกมุมแรก แล้วคลิกมุมตรงข้าม · พิมพ์ 80,60 ได้ขนาดเป๊ะ"},
      {Tool::Circle, "คลิกจุดศูนย์กลางแล้วลากออก · พิมพ์เส้นผ่านศูนย์กลางแล้ว Enter"},
      {Tool::Poly, "รูปหลายเหลี่ยมด้านเท่า เช่น หกเหลี่ยมหัวน็อต · พิมพ์ 20,6 = รัศมี 20 หกเหลี่ยม"},
      {Tool::Line, "คลิกทีละจุดเป็นรูปปิด กลับมาคลิกจุดแรกเพื่อจบ"},
      {Tool::Push, "ดึงพื้นที่ที่วาดหรือหน้าชิ้นงานขึ้นเป็นเนื้อ ลากลง = เจาะ · พิมพ์ระยะได้"},
      {Tool::Revolve, "หมุนครึ่งหน้าตัดรอบแกน ได้ชิ้นกลมแบบงานกลึง"},
      {Tool::Fillet, "ลบมุมมน: คลิกขอบ (หรือคลิกหน้า = ทุกขอบรอบหน้า) แล้วพิมพ์รัศมี"},
      {Tool::Chamfer, "ลบเหลี่ยม: คลิกขอบแล้วพิมพ์ระยะ"},
      {Tool::Shell, "ทำเปลือกบาง: คลิกหน้าที่จะเปิด แล้วพิมพ์ความหนาผนัง"},
      {Tool::Hole, "คลิกบนหน้าชิ้นงานเพื่อเจาะรูทะลุ · พิมพ์ขนาดก่อนคลิกได้"},
      {Tool::Cut, "ตัดช่องเปิดหรือเจาะรู ผนัง อลูมิเนียม แผ่น ACP: เลือกชิ้นก่อน (หรือกดคำสั่งแล้วคลิกเลือก) แล้วคลิกหน้าชิ้นนั้น วาดสี่เหลี่ยมหรือวงกลม ทะลุชั้นที่ซ้อนกันให้ · รูบน ACP ขึ้นในแผ่นคลี่"},
      {Tool::Gear, "วางเฟืองฟันอินโวลูต แก้จำนวนฟันและโมดูลในแผงค่า"},
      {Tool::Brick, "วางตัวต่อ ปรับจำนวนปุ่มในแผงค่า"},
      {Tool::Wall, "คลิกจุดต่อกันเป็นแนวผนัง Enter จบ · ตั้งความหนาและความสูงได้"},
      {Tool::Paint, "เลือกวัสดุจากแผงขวา แล้วคลิกชิ้นงานที่จะใส่"},
      {Tool::Measure, "วัดระยะและบอกขนาด: คลิก 2 จุด (สแนปทุกจุด) แล้ววางเส้นบอกขนาด (D)"},
      {Tool::Move, "ย้ายชิ้นงาน: คลิกชิ้นงาน คลิกจุดจับ แล้วคลิกจุดวาง (สแนปมุม กึ่งกลาง จุดตัด) · พิมพ์ระยะได้ · ลูกศรล็อคแกน"},
      {Tool::Copy, "คัดลอกชิ้นงาน: เหมือนย้ายแต่ได้ชิ้นใหม่ · พิมพ์ 3000*4 = สำเนา 4 ชิ้นห่างกัน 3000 มม."},
      {Tool::Rotate, "หมุนชิ้นงาน: คลิกชิ้นงาน จุดหมุน จุดเริ่มมุม แล้วหมุนเมาส์ ได้ทุกองศา · พิมพ์มุมเช่น 37.5 · 45*8 = หมุนคัดลอก 8 ชิ้น"},
      {Tool::Mirror, "สะท้อนชิ้นงาน (Mirror): คลิกชิ้นงาน แล้วคลิก 2 จุดของเส้นสะท้อน · เก็บชิ้นเดิมไว้ให้ กด Ctrl สลับ"},
      {Tool::Mate, "ประกบหน้าชิ้นงานเข้าด้วยกัน หรือสวมแกนเดียวกัน"},
      {Tool::JRevolve, "ให้ชิ้นงานหมุนรอบแกน (มีมอเตอร์ ตั้งความเร็วได้)"},
      {Tool::JSlide, "ให้ชิ้นงานเลื่อนไปกลับตามแนว"},
      {Tool::JFix, "ยึดชิ้นงานให้ติดไปกับอีกชิ้น"},
      {Tool::Couple, "ให้สองชิ้นขบกัน เช่น เฟืองกับเฟือง"},
      {Tool::Column, "เสาคอนกรีต: คลิกในกรอบเสาบนแปลน ได้เสาตามรูปเลย หรือคลิกจุดใดก็ได้ ได้เสาตามขนาดที่ตั้ง"},
      {Tool::Beam, "คานคอนกรีต: คลิกต้นคาน แล้วปลายคาน คลิกต่อได้หลายช่วง · หลังคานอยู่ที่ระดับที่ตั้ง"},
      {Tool::TieCol, "เสาเอ็น (ค.ส.ล. ในผนังก่อ) ขนาดตั้งต้น 100×100: คลิกปลายผนัง มุมผนัง หรือในกรอบเล็กบนแปลน"},
      {Tool::SteelCol, "เสาเหล็ก H / I / กล่อง / ท่อ: คลิกจุดตั้งเสา (จุดตัดกริดบนแปลนสแนปให้) · เลือกหน้าตัดจากคลัง"},
      {Tool::SteelBeam, "คานเหล็ก H / I / ตัวซี / กล่อง: คลิกต้นแล้วปลาย · ใช้ 'ตัดชนเชื่อม' ตัดหัวคานชนเสาพอดี"},
      {Tool::Plate, "แผ่นเหล็กพร้อมรูและน็อต (แหวน + หัวน็อต): คลิกบนหน้าชิ้นงาน เช่น หัวเสา ปลายคาน หรือบนพื้น"},
      {Tool::Weld, "ตัดชนเชื่อม: คลิกชิ้นหลักก่อน แล้วคลิกชิ้นที่จะตัดหัวให้ชนพอดีและเชื่อมติดกัน"},
      {Tool::Slab, "พื้น: คลิกในกรอบบนแปลน ได้พื้นทั้งกรอบ หรือคลิกมุมทีละจุด · ตั้งความหนาและคานขอบได้"},
      {Tool::Drop, "ดรอปพื้น: คลิกบนพื้น แล้วคลิกในกรอบบนแปลนหรือวาดบริเวณที่จะลดระดับ · ตั้งระยะดรอปได้"},
      {Tool::AluProfile, "วางหน้าตัดอลูมิเนียมเรียงตามแนวบนแปลน: เลือกจากคลัง หรือสร้างหน้าตัดเองจากภาพร่าง / DXF"},
      {Tool::Curtain, "ผนังกระจก Curtain wall: คลิกตามแนวหน้ากระจกบนแปลน ได้เสา ทรานซัม กระจก และเหล็กฉากยึด (สติ๊ก) หรือขอเกี่ยว (ยูนิไทซ์)"},
      {Tool::Glass, "กระจกตามแนวที่คลิก ตั้งความหนาและความสูงได้"},
      {Tool::Stair, "บันไดตรง / หักฉาก (L) / ตัวยู (U): คลิกจุดเริ่มแล้วคลิกทิศขึ้น ได้ขั้นบันได ชานพัก ผนังราวหรือราวเหล็กครบชุด · แก้ความสูง ความกว้าง ลูกตั้งลูกนอนได้ตลอด"},
      {Tool::Spiral, "บันไดวน: คลิกจุดศูนย์กลาง ได้ขั้นบันไดรอบเสากลาง ราวจับเกลียว และชานพักบนสุด · ตั้งรัศมี องศาที่หมุน ทิศหมุนได้"},
      {Tool::DoorWin, "ชุดประตูหน้าต่าง: คลิกบนผนัง ระบบเจาะช่องผนังและใส่วงกบ บาน กระจก มือจับให้ครบ · บานเปิดเดี่ยว/คู่ บานเลื่อน บานกระทุ้ง ช่องแสง"},
      {Tool::Clad, "หุ้มคอมโพสิต: คลิกชิ้นใดก็ได้ (ผนังราวบันได เสา คาน ปลายโค้งตัวยู ทางลาด) ได้แผ่น ACP หุ้มรอบตามรูปทรงจริง พร้อมร่องรอยต่อแบ่งแผ่น"},
      {Tool::Notch, "บากอลูมิเนียม: คลิกหน้าโปรไฟล์ใกล้ปลายที่จะบาก ได้ช่องบากตามขนาดที่ตั้ง (บากปลายเดียวหรือสองปลาย)"},
      {Tool::Drill, "เจาะรูอลูมิเนียม: คลิกหน้าโปรไฟล์ ได้รูเรียงตามยาวตามระยะที่ตั้ง หรือรูเดียวตรงจุดคลิก · ทะลุทั้งชิ้นหรือแค่ผนังเดียว"},
      {Tool::CutList, "รายการผลิต: รายการตัดทุกท่อนพร้อมมุมตัดและรู ผังตัดเส้น 6 ม. ผังวางแผ่น ACP อุปกรณ์และกระจก แบบผลิตรายชิ้น · ส่งออก PDF DXF CSV"},
      {Tool::Corner, "ต่อมุมอลูมิเนียม: คลิกชิ้นหลักแล้วคลิกชิ้นที่มาชน ตัดมุม 45° ชนฉาก หรือบากตามรูปหน้าตัด พร้อมฉากยึดและสกรู · กดต่อมุมทุกจุดอัตโนมัติได้"},
      {Tool::Roof, "หลังคาโครงเหล็ก: คลิกมุมหนึ่งแล้วคลิกมุมตรงข้าม ได้โครงถักสำเร็จรูป (ตามองศาลาด) แป แผ่นหลังคามีลอน ครอบสัน และรางน้ำบนโครงเหล็ก · แก้ได้ทุกค่าภายหลัง"},
      {Tool::Section, "ตัด Section (Shift+X): คลิกหน้าชิ้นงานแล้วเลื่อนเข้าไป หรือคลิก 2 จุดเป็นแนวตัด หรือพิมพ์ความสูงเพื่อตัดนอนดูแปลน"},
      {Tool::Reinf, "เหล็กเสริม: คลิกมัลเลียน ทรานซัม หรือโปรไฟล์อลูมิเนียมที่กลวง ได้เหล็กเสริมในช่องพอดีขนาด เผื่อรอบตัว · แก้หน้าตัด ตำแหน่ง ความยาวได้"},
      {Tool::Arm, "ขาเหล็ก: คลิกจุดบนโครงเหล็กคอมโพสิต แล้วคลิกหน้าผนัง / เสา ได้ขาเหล็กตั้งฉากเข้าผนัง + ฉากยึด + พุก + น็อต เจาะรูให้เลย"},
      {Tool::Angle, "เหล็กฉาก: เลือกขนาดตามมาตรฐาน คลิกที่เสา ได้ฉากคู่หนีบเสา วางบนพื้น/คาน ใต้คาน หรือหน้าตั้ง · เลื่อน หมุน ทำซ้ำไปทุกเสาชนิดเดียวกันระดับเดียวกันได้"},
      {Tool::CutAround, "ตัดหลบ: คลิกแผ่น (Ctrl+คลิก เพิ่มหลายแผ่น) แล้วคลิกเสา ส่วนที่โดนเสาถูกตัดออก เผื่อระยะรอบเสา · แผ่นคลี่มีรูตาม"},
      {Tool::Stretch, "ยืด/หด (S): คลิกชิ้นเหล็ก / อลูมิเนียม / เสา / คาน ใกล้ปลายที่จะยืด แล้วคลิกจุดใหม่ หรือพิมพ์ความยาว · แผ่น ACP / ชีท / ผนัง / ชิ้นงานอื่น: คลิกขอบ (หน้า) ที่จะดึง แล้วเลื่อนออก / เข้า หรือพิมพ์ระยะ · ยืดจริง ปีกพับ รู ไม่เสียสัดส่วน"},
      {Tool::Divide, "แบ่งช่องกรอบ: คลิกบนกรอบประตูหน้าต่างเพื่อเพิ่มเสากลาง คานกลาง แล้วเลือกแต่ละช่องเป็น ช่องแสง บานเลื่อน บานเปิด บานกระทุ้ง หรือประตู"},
      {Tool::ProfLib, "คลังหน้าตัด: กล่อง มัลเลียน ทรานซัม ซีรีส์บานเลื่อน บานเปิด ประตู ฉาก ราง ท่อ พร้อมน้ำหนัก กก./ม. และค่า Ix Iy · กดใช้กับชิ้นที่เลือก"},
      {Tool::Wind, "ตรวจแรงลม: คำนวณการแอ่นตัวและหน่วยแรงของมัลเลียน คานกลาง เสาอลูมิเนียม ตามแรงลมที่ตั้ง บอกผ่าน/ไม่ผ่าน และแนะนำหน้าตัดที่ผ่าน"},
      {Tool::Panel, "แผ่นคอมโพสิต (ACP): คลิกบนผนังหรือพื้น · คลิกมุมในกรอบ 4 จุดได้แผ่นเต็มกรอบ · วาดหน้าตัดตามเส้นแคดได้ 3D ทันที แก้หน้าตัดทีหลังได้ · ดูแผ่นคลี่ ส่งออก DXF ไปตัด CNC"},
      {Tool::Sheet, "แผ่นชีทอลูมิเนียมพับ: พับได้หลายทบ คิดค่าเผื่อพับ (K-factor) ให้ · คลิกมุมในกรอบ 4 จุดได้แผ่นเต็มกรอบ เว้นรอบตัวตามที่ตั้ง · วาดหน้าตัดได้ · ดูแผ่นคลี่และส่งออก DXF ได้"},
  };
  QString desc = QString::fromUtf8(D.value(t, ""));
  // "พื้น: คลิก..." under the title "พื้น" says the name twice
  int colon = desc.indexOf(": ");
  if (colon > 0 && colon < 28) desc = desc.mid(colon + 2);
  QString k = key.isEmpty() ? QString() : QString(" <span style='color:#7a7f87'>(%1)</span>").arg(key);
  return QString("<table width=320><tr><td><b>%1</b>%2<br>%3</td></tr></table>").arg(label.toHtmlEscaped(), k, desc);
}

// ---------------------------------------------------------------- parts of a new step
QString MainWindow::nextName(const QString& base) const {
  int n = 1;
  for (const Body& b : model.bodies)
    if (b.name == base || b.name.startsWith(base + " ")) ++n;
  return QString("%1 %2").arg(base).arg(n);
}

bool MainWindow::assignParts(Feature& f) {
  // by value: addBody may grow model.bodies and move what a reference points into
  auto mk = [&](QString name, QString mat, QString layer) {
    int id = model.addBody(nextName(name), mat);
    model.body(id)->layer = layer;
    return id;
  };
  switch (f.type) {
    case FT::Member: {
      if (f.body) return true;
      QString g = f.s("group"), k = f.s("kind");
      if (g == "rc") {
        const QString n = k == "column" ? "เสา" : k == "tiecol" ? "เสาเอ็น" : "คาน";
        f.body = mk(n, "concrete", n);
      }
      else if (g == "steel" && k == "reinf") f.body = mk("เหล็กเสริม", "steel_galv", "เหล็กเสริมในโปรไฟล์");
      else if (g == "steel" && k == "arm") {
        f.body = mk("ขาเหล็ก", "steel_white", "ขาเหล็กยึดผนัง");
        f.body2 = mk("ฉากยึดขาเหล็ก", "steel_galv", "ขาเหล็กยึดผนัง");
        f.body3 = mk("พุก / น็อต", "steel_galv", "ขาเหล็กยึดผนัง");
      }
      else if (g == "steel" && k == "truss")
        f.body = mk(f.s("role") == "web" ? "เหล็กโครงถัก (ค้ำ)" : "เหล็กโครงถัก (คอร์ด)", "steel_primer", "โครงถัก Truss");
      else if (g == "steel") f.body = mk(k == "column" ? "เสาเหล็ก" : "คานเหล็ก", "steel_primer", "เหล็กรูปพรรณ");
      else f.body = mk("อลูมิเนียม", "alu_white", "อลูมิเนียม");
      return true;
    }
    case FT::Plate:
      f.body = mk("แผ่นเหล็ก", "steel_primer", "แผ่นเหล็ก");
      f.body2 = mk("น็อต", "steel_galv", "น็อต");
      return true;
    case FT::Slab:
      f.body = mk("พื้น", "concrete", "พื้น");
      return true;
    case FT::Roof:
      if (f.body) return true;
      f.body = mk("โครงถักหลังคา", "steel_galv", "โครงหลังคา");
      f.body2 = mk("แป", "steel_galv", "โครงหลังคา");
      f.body3 = mk("แผ่นหลังคา", "roof_red", "หลังคา");
      return true;
    case FT::Gutter:
      if (f.body) return true;
      f.body = mk("โครงรางน้ำ", "steel_primer", "รางน้ำ");
      f.body2 = mk("รางน้ำ", "steel_galv", "รางน้ำ");
      return true;
    case FT::Curtain: {
      bool unit = f.p("sys") > 0.5;
      f.body = mk(unit ? "โครงยูนิต" : "โครงผนังกระจก", "alu_silver", "อลูมิเนียม");
      f.body2 = mk("กระจก", "glass_blue", "กระจก");
      f.body3 = mk(unit ? "ขายึดยูนิต" : "เหล็กฉากยึด", "steel_galv", "ขายึดเหล็ก");
      return true;
    }
    case FT::Panel:
      if (f.s("kind") == "sheet") f.body = mk("แผ่นชีท", "alu_raw", "แผ่นชีท");
      else f.body = mk("แผ่นคอมโพสิต", "acp_silver", "แผ่นคอมโพสิต");
      if (f.p("frame") > 0.5) f.body2 = mk("โครงเหล็กคอมโพสิต", "steel_primer", "โครงเหล็กคอมโพสิต");
      return true;
    case FT::Wall:
      if (f.s("group") != "glass") return false;
      f.body = mk("กระจก", "glass_clear", "กระจก");
      return true;
    case FT::Copy: {
      const Body* s = model.body(f.src);
      if (!s) return false;
      QString base = s->name, mat = s->mat, layer = s->layer;
      base.remove(QRegularExpression("\\s*\\d+$"));
      f.body = mk(base.isEmpty() ? QString("สำเนา") : base, mat, layer);
      return true;
    }
    case FT::Stair: {
      if (f.body) return true;
      const int kind = int(f.p("kind"));
      const bool steel = kind == 3 || f.p("style") > 0.5;
      f.body = mk(kind == 3 ? "บันไดวน" : "บันได", steel ? "steel_primer" : "concrete", "บันได");
      if (f.p("par", kind == 3 ? 1 : 2) > 0.5)
        f.body2 = int(f.p("par")) == 2 ? mk("ผนังราวบันได", "plaster", "บันได") : mk("ราวบันได", "ss_hairline", "บันได");
      if (kind == 3) f.body3 = mk("เสากลางบันไดวน", "steel_primer", "บันได");
      return true;
    }
    case FT::Opening: {
      if (f.body) return true;
      const bool door = Build::openingIsDoor(int(f.p("kind")));
      f.body = mk(door ? "วงกบประตู" : "วงกบหน้าต่าง", "alu_black", "ประตูหน้าต่าง");
      f.body2 = mk("กระจก", "glass_tint", "กระจก");
      if (int(f.p("kind")) <= 1) f.body3 = mk("บานประตู", "teak", "ประตูหน้าต่าง");
      else if (Alu::hasGrid(f)) f.body3 = mk("บานและอุปกรณ์", "alu_black", "ประตูหน้าต่าง");
      return true;
    }
    case FT::Corner:
      if (f.p("cleat") > 0.5 && !f.body) {
        f.body = mk("ฉากยึด", "alu_raw", "อุปกรณ์อลูมิเนียม");
        f.body2 = mk("สกรู", "ss_hairline", "อุปกรณ์อลูมิเนียม");
      }
      return true;
    case FT::Clad:
      if (!f.body) f.body = mk("หุ้มคอมโพสิต", "acp_silver", "แผ่นคอมโพสิต");
      return true;
    case FT::Weld:
    case FT::Drop:
    case FT::Move:
    case FT::Boolean:
    case FT::Pattern: return true;
    case FT::Part: {
      if (f.body) return true;
      if (f.s("kind") == "rc") {  // a toy vehicle kit part: its own name and colour; printed or bought
        f.body = model.addBody(f.s("title", "ชิ้นรถ"), Kit::colourOf(f));
        model.body(f.body)->layer = f.p("printed", 1) > 0.5 ? "ชิ้นพิมพ์ 3D" : "อิเล็กทรอนิกส์ / ของซื้อ";
        return true;
      }
      if (f.s("kind") == "angle") {
        // each size its own name and layer (a different piece is a different type)
        const QString sz = f.s("asz", QString("L%1x%2x%3").arg(f.p("a", 100)).arg(f.p("b", 100)).arg(f.p("t", 8)));
        f.body = mk("เหล็กฉาก " + sz, "steel_galv", "เหล็กฉากยึด " + sz);
        // its bolts / anchors a part of their own (the angle's fab sheet stays the angle alone)
        f.body2 = 0;
        if (f.p("bolts", 1) > 0.5) f.body2 = mk("น็อต / พุก ยึดเหล็กฉาก", "steel_galv", "น็อต / พุก"), f.P["bolts"] = 1;
      }
      else if (f.s("kind") == "grille") f.body = mk(Model::featureTitle(f), "pla_gunmetal", "ชิ้นส่วน");
      else if (f.s("kind") == "ball") f.body = mk(Model::featureTitle(f), "abs_red", "ชิ้นส่วน");
      else f.body = mk(Model::featureTitle(f), defaultMat(), "ชิ้นส่วน");
      return true;
    }
    default: return false;
  }
}

// copies made parts of their own unless the copy tool is set to follow the original; why: the reason they stay linked
bool MainWindow::copyOwn(const QVector<int>& copyFeats, QString* why) {
  if (model.stopAt >= 0 || view->tp.value("copy.link") > 0.5) return false;
  QString w;
  if (model.unlinkCopies(copyFeats, &w)) return true;
  if (why) *why = w;
  freezeLater += copyFeats;  // made a part of its own all the same once built (not tied to the original)
  return false;
}

void MainWindow::onCommitMany(QVector<Feature> fs, QString what) {
  if (fs.isEmpty()) return;
  // parts moved together: their own placement moved (no move steps)
  {
    QVector<int> ids;
    bool moves = model.stopAt < 0;
    for (const Feature& f : fs) {
      moves = moves && f.type == FT::Move && f.trsf.TranslationPart().IsEqual(fs[0].trsf.TranslationPart(), 1e-6) &&
              std::abs(f.trsf.GetRotation().GetRotationAngle() - fs[0].trsf.GetRotation().GetRotationAngle()) < 1e-9 &&
              f.trsf.IsNegative() == fs[0].trsf.IsNegative();
      ids.push_back(f.body);
    }
    if (moves && model.movePlacement(ids, fs[0].trsf, nullptr, false)) {
      pushUndo();
      model.movePlacement(ids, fs[0].trsf);
      followAngles(ids, fs[0].trsf);
      selFeature = 0;
      rebuild();
      toast(what + " · Ctrl+Z ย้อนได้ทีเดียว");
      return;
    }
  }
  pushUndo();
  QMap<QString, int> setOf;  // parts copied together (frame + glass + brackets) stay together
  for (Feature& f : fs) {
    f.id = model.newId();
    assignParts(f);
    if (f.S.contains("grp")) {  // copied together, or made together (a truss): one group
      int& sid = setOf[f.S["grp"]];
      if (!sid) sid = model.newSetId();
      if (Body* b = model.body(f.body)) b->set = sid;
      f.S.remove("grp");
    }
    model.feats.push_back(f);
  }
  // copies: parts of their own, copy by copy (a set copied together is repeated together)
  QString linkWhy;
  bool own = false;
  {
    QMap<int, QVector<int>> bySet;  // copies of one placement (same move) are done together
    QVector<int> order;
    for (const Feature& f : fs)
      if (f.type == FT::Copy) {
        int key = -1;
        for (int k : order)
          if (const Feature* g = model.feat(bySet[k].first()))
            if (g->trsf.TranslationPart().IsEqual(f.trsf.TranslationPart(), 1e-6) &&
                std::abs(g->trsf.GetRotation().GetRotationAngle() - f.trsf.GetRotation().GetRotationAngle()) < 1e-9)
              key = k;
        if (key < 0) {
          key = order.size();
          order.push_back(key);
        }
        bySet[key].push_back(f.id);
      }
    for (int k : order) own = copyOwn(bySet[k], &linkWhy) || own;
  }
  selFeature = 0;
  rebuild();
  if (!freezeLater.isEmpty()) {
    if (model.freezeCopies(freezeLater)) rebuild();
    freezeLater.clear();
    own = true;
  }
  if (own) what += " เป็นชิ้นใหม่ แก้ได้อิสระ ไม่ผูกกับต้นแบบ";
  toast(what + " · Ctrl+Z ย้อนได้ทีเดียว");
}

// ---------------------------------------------------------------- delete
void MainWindow::deleteBody(int id) {
  Body* b = model.body(id);
  if (!b) return;
  QString name = b->name;
  pushUndo();
  model.deleteBody(id);
  if (selBody == id) selBody = 0;
  selMany.removeAll(id);
  selFeature = 0;
  rebuild();
  toast(QString("ลบ %1 แล้ว · กด Ctrl+Z เพื่อเอาคืน").arg(name));
}

// several parts in one undo step (newest first, so copies go before the parts they came from)
void MainWindow::deleteBodies(QVector<int> ids, const QString& what) {
  for (int i = ids.size() - 1; i >= 0; --i)
    if (!model.body(ids[i])) ids.remove(i);
  if (ids.isEmpty()) return;
  if (ids.size() == 1) {
    deleteBody(ids[0]);
    return;
  }
  pushUndo();
  std::sort(ids.begin(), ids.end(), std::greater<int>());
  for (int id : ids) model.deleteBody(id);
  selMany.clear();
  selBody = 0;
  selFeature = 0;
  rebuild();
  toast(QString("ลบ %1 แล้ว · กด Ctrl+Z เพื่อเอาคืน").arg(what.isEmpty() ? QString("%1 ชิ้น").arg(ids.size()) : what));
}

void MainWindow::deleteSelection() {
  // a mullion / short upright picked on a curtain wall: it goes, the cells either side become one
  if (view->cwSelF && view->cwSelUp && view->cwBrkK < 0 && selMany.size() <= 1) {
    if (const Feature* cw = model.feat(view->cwSelF)) {
      Feature g = *cw;
      QString w;
      if (Build::curtainRemoveUpright(g, model, view->cwUpS, view->cwUpZ, &w)) {
        view->cwSelF = 0;
        view->cwSelUp = false;
        emit view->editFeature(g, w);
      } else {
        toast(w.isEmpty() ? QString("ลบเสานี้ไม่ได้") : w, true);
      }
      return;
    }
  }
  // the glass of one cell picked on a curtain wall: only that pane goes
  if (view->cwSelF && view->cwSelPane && view->cwBrkK < 0 && selMany.size() <= 1) {
    if (const Feature* cw = model.feat(view->cwSelF); cw && selBody && selBody == cw->body2) {
      Feature g = *cw;
      Build::curtainSetPane(g, view->cwSelSide, view->cwSelBay, view->cwSelOrg, false);
      view->cwSelF = 0;
      view->cwSelPane = false, view->cwSelUp = false;
      emit view->editFeature(g, "ลบกระจกบานนี้ (ลบทั้งผนัง: แผงค่า > กระจก > ไม่ใส่)");
      return;
    }
  }
  if (selMany.size() > 1) {
    deleteBodies(selMany);
    return;
  }
  // only a piece type shown picked in a part of many pieces: the part goes only when asked
  if (view->typeHiBody && view->typeHiBody == selBody && selMany.size() <= 1) {
    const Body* b = model.body(selBody);
    if (QMessageBox::question(this, "ลบ", QString("ที่เลือกอยู่คือ %1\nในชิ้น «%2»\n\nลบทั้งชิ้น «%2» ไหม?")
                                            .arg(view->typeHiWhat.section(" · ", 0, 1), b ? b->name : QString())) != QMessageBox::Yes)
      return;
  }
  const Feature* f = selFeature ? model.feat(selFeature) : nullptr;
  // without the step bar a step is never picked on purpose (it is just the last thing made):
  // Delete takes away the whole part with every step of it, so nothing is left showing
  if (f && !showSteps && f->type != FT::Sketch && f->body && model.body(f->body)) deleteBody(f->body);
  else if (f) deleteFeature(selFeature);
  else if (selBody) deleteBody(selBody);
  else toast("คลิกเลือกชิ้นงานก่อน แล้วกด Delete");
}

// ---------------------------------------------------------------- groups: parts that move together
void MainWindow::groupSelection() {
  QVector<int> ids;
  for (int id : selMany.isEmpty() && selBody ? QVector<int>{selBody} : selMany)
    for (int k : model.partSet(id))
      if (!ids.contains(k)) ids.push_back(k);
  if (ids.size() < 2) {
    toast("เลือกชิ้นงานอย่างน้อย 2 ชิ้น (Ctrl+คลิก หรือลากกรอบ) แล้วกด Ctrl+G", true);
    return;
  }
  pushUndo();
  const int sid = model.newSetId();
  for (int id : ids)
    if (Body* b = model.body(id)) b->set = sid;
  setTitle();
  if (undoBtn) undoBtn->setEnabled(true);
  fillTree();
  fillProps();
  toast(QString("รวมเป็นกลุ่มแล้ว %1 ชิ้น · ย้าย / หมุน / คัดลอก ไปด้วยกัน · แยกกลุ่ม: Ctrl+Shift+G").arg(ids.size()));
}

void MainWindow::ungroupSelection() {
  QVector<int> ids = selMany.isEmpty() && selBody ? QVector<int>{selBody} : selMany;
  QSet<int> sets;
  QVector<int> makers;
  for (int id : ids) {
    const QString g = model.groupKey(id);
    if (g.startsWith('s')) sets.insert(g.mid(1).toInt());
    else if (g.startsWith('f')) makers.push_back(g.mid(1).toInt());
  }
  if (sets.isEmpty() && makers.isEmpty()) {
    toast("ชิ้นที่เลือกไม่ได้อยู่ในกลุ่ม · ย้ายทีละชิ้นได้อยู่แล้ว");
    return;
  }
  pushUndo();
  int n = 0;
  for (Body& b : model.bodies)
    if (b.set && sets.contains(b.set)) b.set = 0, ++n;
  for (int fid : makers)
    if (Feature* f = model.feat(fid)) {
      f->P["loose"] = 1;
      n += 1 + (f->body2 ? 1 : 0) + (f->body3 ? 1 : 0);
    }
  setTitle();
  if (undoBtn) undoBtn->setEnabled(true);
  fillTree();
  fillProps();
  toast(QString("แยกกลุ่มแล้ว (%1 ชิ้น) · ย้ายทีละชิ้นได้ · รวมใหม่: เลือกแล้วกด Ctrl+G").arg(n));
}

// ---------------------------------------------------------------- picking several parts
void MainWindow::setSelection(const QVector<int>& ids) {
  QSet<int> available;
  for (const auto& b:model.bodies) available.insert(b.id);
  QVector<int> selected;
  for(int id:ids) if(available.remove(id)) selected.push_back(id);
  selMany=selected;
  selBody = selMany.isEmpty() ? 0 : selMany.last();
  if (selBody) selFeature = 0;
  view->setSelectedBodies(selMany);
  fillTree();
  fillProps();
  if (selMany.size() > 1) toast(QString("เลือกไว้ %1 ชิ้น · Delete = ลบ · M = ย้าย · คลิกขวา = เมนู").arg(selMany.size()));
}

void MainWindow::onPickMany(QVector<int> ids, int mode) {
  if (asmStage) {
    if (!ids.isEmpty()) selectBody(ids.last());
    return;
  }
  QVector<int> now = mode == 0 ? QVector<int>() : selMany;
  const bool groups = view->tool() == Tool::Select && !(QApplication::keyboardModifiers() & Qt::AltModifier);
  QHash<int,int> groupOf;
  QHash<int,QVector<int>> members;
  if(groups) for(const auto& body:model.bodies) if(body.set && model.shape.contains(body.id)){
    groupOf.insert(body.id,body.set);
    members[body.set].push_back(body.id);
  }
  QSet<int> visited, current(now.begin(),now.end());
  auto pick=[&](int id) {
    if(mode==2) current.remove(id);
    else if(!current.contains(id)){current.insert(id);now.push_back(id);}
  };
  for(int hit:ids){
    int group=groupOf.value(hit);
    if(!group) pick(hit);
    else if(!visited.contains(group)){
      visited.insert(group);
      for(int id:members[group]) pick(id);
    }
  }
  if(mode==2) now.erase(std::remove_if(now.begin(),now.end(),[&](int id){return !current.contains(id);}),now.end());
  if (mode && now == selMany) { fillTree(); return; }
  if (mode || now.size() > 1) view->cwSelF = 0;
  setSelection(now);
}

QString MainWindow::kindOf(int id) const {
  for (int guard = 0; guard < 64; ++guard) {
    const Feature* make = nullptr;
    int role = 1;
    for (const Feature& f : model.feats) {
      if (f.type == FT::Sketch || f.type == FT::Move) continue;
      if (f.body == id) make = &f, role = 1;
      else if (f.body2 == id) make = &f, role = 2;
      else if (f.body3 == id) make = &f, role = 3;
      if (make) break;
    }
    if (!make) return QString();
    if (make->type == FT::Copy && make->src && make->src != id) {
      id = make->src;  // a copy is the same kind of part as the one it came from
      continue;
    }
    QString t = Model::featureTitle(*make);
    if (role > 1) {
      QString base;
      for (const Body& bb : model.bodies)
        if (bb.id == id) base = bb.name;
      base.remove(QRegularExpression("\\s*\\d+$"));
      t = base + " · " + t;
    }
    return t;
  }
  return QString();
}

QVector<int> MainWindow::bodiesOfLayer(const QString& layer) const {
  QVector<int> out;
  for (const Body& b : model.bodies)
    if (b.layer == layer && model.shape.contains(b.id)) out.push_back(b.id);
  return out;
}

QVector<int> MainWindow::bodiesOfKind(const QString& kind) const {
  QVector<int> out;
  if (kind.isEmpty()) return out;
  for (const Body& b : model.bodies)
    if (model.shape.contains(b.id) && kindOf(b.id) == kind) out.push_back(b.id);
  return out;
}

// "the whole layer" and "every part of this kind" for the parts picked
void MainWindow::addGroupMenus(QMenu& m, const QVector<int>& sel) {
  // the same piece type (same fab mark: same section, length, cuts and holes) · a different piece is a different type
  {
    QStringList marks;
    for (int id : sel)
      if (const QString k = fabTypeOf(id); !k.isEmpty() && !marks.contains(k) && marks.size() < 4) marks << k;
    for (const QString& k : marks) {
      QVector<int> ids;
      for (const Body& b : model.bodies)
        if (model.shape.contains(b.id) && fabTypeOf(b.id) == k) ids.push_back(b.id);
      QString name;
      for (const Alu::Piece& p : markList())
        if (p.mark == k) name = QString("%1 ยาว %2").arg(p.sec).arg(p.len, 0, 'f', 0);
      QMenu* sm = m.addMenu(QString("ไทปเดียวกัน · เบอร์ %1 %2 (%3 ชิ้น)").arg(k, name).arg(ids.size()));
      sm->addAction(QString("เลือกทุกชิ้นไทปนี้ (%1 ชิ้น)").arg(ids.size()), this, [this, ids] { setSelection(ids); });
      sm->addAction(QString("ลบทุกชิ้นไทปนี้ (%1 ชิ้น)").arg(ids.size()), this,
                    [this, ids, k] { deleteBodies(ids, QString("ไทป %1 ทั้งหมด %2 ชิ้น").arg(k).arg(ids.size())); });
    }
  }
  QStringList layers, kinds;
  for (int id : sel) {
    const Body* b = model.body(id);
    if (!b) continue;
    if (!layers.contains(b->layer) && layers.size() < 4) layers << b->layer;
    const QString k = kindOf(id);
    if (!k.isEmpty() && !kinds.contains(k) && kinds.size() < 4) kinds << k;
  }
  for (const QString& L : layers) {
    const QVector<int> ids = bodiesOfLayer(L);
    const QString nm = L.isEmpty() ? QString("ชิ้นงาน") : L;
    QMenu* sm = m.addMenu(QString("เลเยอร์ «%1» (%2 ชิ้น)").arg(nm).arg(ids.size()));
    sm->addAction(QString("เลือกทั้งเลเยอร์ (%1 ชิ้น)").arg(ids.size()), this, [this, ids] { setSelection(ids); });
    sm->addAction(QString("ลบทั้งเลเยอร์ (%1 ชิ้น)").arg(ids.size()), this,
                  [this, ids, nm] { deleteBodies(ids, QString("เลเยอร์ %1 (%2 ชิ้น)").arg(nm).arg(ids.size())); });
  }
  for (const QString& k : kinds) {
    const QVector<int> ids = bodiesOfKind(k);
    if (ids.size() < 2) continue;
    QMenu* sm = m.addMenu(QString("แบบเดียวกัน «%1» (%2 ชิ้น)").arg(k).arg(ids.size()));
    sm->addAction(QString("เลือกทุกชิ้นแบบนี้ (%1 ชิ้น)").arg(ids.size()), this, [this, ids] { setSelection(ids); });
    sm->addAction(QString("ลบทุกชิ้นแบบนี้ (%1 ชิ้น)").arg(ids.size()), this,
                  [this, ids, k] { deleteBodies(ids, QString("%1 ทั้งหมด %2 ชิ้น").arg(k).arg(ids.size())); });
  }
}

Feature* MainWindow::memberOf(int body) {
  for (Feature& f : model.feats)
    if (f.type == FT::Member && f.body == body && !f.off) return &f;
  return nullptr;
}

void MainWindow::cutMember(int body, const gp_Pnt& at) {
  Feature* f = memberOf(body);
  if (!f) return;
  Feature a, b;
  QString why;
  if (!Build::memberSplit(*f, at, a, b, &why)) {
    toast(why.isEmpty() ? QString("ตัดท่อนนี้ไม่ได้") : why, true);
    return;
  }
  pushUndo();
  *f = a;
  if (b.type == FT::Member && b.p3.size() >= 2) {
    b.id = model.newId();
    assignParts(b);
    if (const Body* src = model.body(body))
      if (Body* nb = model.body(b.body)) nb->mat = src->mat, nb->layer = src->layer, nb->set = src->set;
    model.feats.push_back(b);
    selMany = {body, b.body};
    selBody = b.body;
  }
  selFeature = 0;
  rebuild();
  toast(why + " · ตัด/ต่อซ้ำได้อีก · Ctrl+Z ย้อน");
}

void MainWindow::cutMemberEqual(int body, int pieces) {
  Feature* f = memberOf(body);
  if (!f || pieces < 2) return;
  const double L = Build::memberLength(*f);
  pushUndo();
  QVector<int> made{body};
  // from the far end back, so each cut leaves the first piece to cut again
  for (int k = pieces - 1; k >= 1; --k) {
    Feature* cur = memberOf(body);
    if (!cur) break;
    Feature a, b;
    if (!Build::memberSplit(*cur, Build::memberPointAt(*cur, L * k / pieces), a, b) || b.p3.size() < 2) continue;
    *cur = a;
    b.id = model.newId();
    assignParts(b);
    if (const Body* src = model.body(body))
      if (Body* nb = model.body(b.body)) nb->mat = src->mat, nb->layer = src->layer, nb->set = src->set;
    model.feats.push_back(b);
    made << b.body;
  }
  selMany = made;
  selBody = body;
  selFeature = 0;
  rebuild();
  toast(QString("ตัดแบ่ง %1 ท่อน ท่อนละ %2 มม. · Ctrl+Z ย้อน").arg(made.size()).arg(L / pieces, 0, 'f', 0));
}

void MainWindow::joinMembers(const QVector<int>& bodies) {
  QVector<int> left;
  for (int id : bodies)
    if (memberOf(id)) left << id;
  if (left.size() < 2) {
    toast("เลือกท่อนเหล็กอย่างน้อย 2 ท่อนที่ปลายชนกัน (หรืออยู่แนวเดียวกัน) แล้วสั่งต่อ", true);
    return;
  }
  pushUndo();
  // grow the first piece by whichever piece meets one of its ends, until nothing more joins
  const int keep = left.takeFirst();
  int joined = 0;
  QString why;
  for (bool more = true; more && !left.isEmpty();) {
    more = false;
    for (int i = 0; i < left.size(); ++i) {
      Feature out;
      if (!Build::memberJoin(*memberOf(keep), *memberOf(left[i]), out, &why)) continue;
      *memberOf(keep) = out;
      model.deleteBody(left[i]);
      left.remove(i);
      ++joined;
      more = true;
      break;
    }
  }
  if (!joined) {
    if (!undoStack.isEmpty()) undoStack.pop_back();
    toast(why.isEmpty() ? QString("ต่อไม่ได้: ปลายไม่ชนกัน") : "ต่อไม่ได้: " + why, true);
    return;
  }
  selMany = {keep};
  selBody = keep;
  selFeature = 0;
  rebuild();
  toast(QString("ต่อ %1 ท่อนเป็นท่อนเดียว ยาว %2 มม.%3 · Ctrl+Z ย้อน")
            .arg(joined + 1)
            .arg(memberOf(keep) ? Build::memberLength(*memberOf(keep)) : 0, 0, 'f', 0)
            .arg(left.isEmpty() ? QString() : QString(" · อีก %1 ท่อนไม่ชนกัน ไม่ได้ต่อ").arg(left.size())));
}

int MainWindow::detachPiece(int body, const TopoDS_Shape& piece) {
  const Body* b = model.body(body);
  if (!b || piece.IsNull()) return 0;
  const QString name = QString("%1 · ท่อนที่แยก %2").arg(b->name).arg(b->gone.size() + 1);
  pushUndo();
  const int nb = model.detachPiece(body, piece, name);
  if (!nb) {
    if (!undoStack.isEmpty()) undoStack.pop_back();
    return 0;
  }
  selBody = nb;
  selMany = {nb};
  rebuild();
  toast(QString("แยกท่อนนี้ออกมาเป็นชิ้นใหม่แล้ว («%1») · ย้าย หมุน ลบ ได้ทีละท่อน · ส่วนที่เหลือยังแก้ตามผนังเดิม · "
                "คืนท่อนกลับ: คลิกขวาที่แผงเดิม > คืนท่อนที่แยกออก · Ctrl+Z ย้อน").arg(name));
  return nb;
}

void MainWindow::exportFab(bool sheets, bool selectedOnly) {
  const QVector<int> ids = selectedOnly ? selMany : QVector<int>();
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const QVector<Fab::Group> gs = Fab::markSolids(model, ids);
  QApplication::restoreOverrideCursor();
  if (gs.isEmpty()) {
    toast("ไม่มีชิ้นงานให้ทำแบบ (ผนังปูน / พื้น ไม่นับ)", true);
    return;
  }
  const QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
  const QString base = filePath.isEmpty() ? QString("งาน") : QFileInfo(filePath).completeBaseName();
  const QString path = QFileDialog::getSaveFileName(this, sheets ? "แบบผลิตทีละเบอร์ชิ้น" : "รูปด้านพร้อมเบอร์ชิ้น",
                                                    dir + "/" + base + (sheets ? " แบบผลิต.pdf" : " รูปด้านเบอร์ชิ้น.pdf"),
                                                    sheets ? "PDF (*.pdf)" : "PDF (*.pdf);;DXF (*.dxf)");
  if (path.isEmpty()) return;
  QString err;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  bool ok = false;
  if (sheets) {
    ok = Fab::exportPieceSheets(gs, path, &err);
  } else {
    gp_Dir eye(0, 1, 0), up(0, 0, 1);
    view->viewDirs(eye, up);
    ok = Fab::exportElevation(gs, eye, up, path, &err);
  }
  QApplication::restoreOverrideCursor();
  int n = 0;
  for (const Fab::Group& g : gs) n += g.qty;
  if (ok) toast(QString("ส่งออกแล้ว: %1 · %2 ชิ้น %3 เบอร์ (ชิ้นเหมือนกันเบอร์เดียวกัน)").arg(QFileInfo(path).fileName()).arg(n).arg(gs.size()));
  else toast("ส่งออกไม่สำเร็จ: " + err, true);
}

// right click in the 3D view
void MainWindow::viewMenu(int body, const QPoint& global) {
  if (asmStage) return;
  if (body && !selMany.contains(body)) setSelection({body});
  // the side panel was refilled: clear the old one away before the menu holds the screen
  QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
  const QVector<int> sel = selMany;
  QMenu m;
  if (!sel.isEmpty()) {
    m.addAction("โครงเหล็ก / ผนังกระจก…",this,[this]{workshop();});
    if(sel.size()>1) m.addAction("ตรวจชนในชุดที่เลือก…",this,[this]{checkInterference();});
    const QString one = sel.size() == 1 && model.body(sel[0]) ? model.body(sel[0])->name : QString();
    m.addAction(sel.size() > 1 ? QString("ลบที่เลือก (%1 ชิ้น)\tDelete").arg(sel.size()) : QString("ลบ %1\tDelete").arg(one), this,
                [this, sel] { deleteBodies(sel); });
    if (body) {
      const QVector<int> set = model.partSet(body);
      if (set.size() > 1) {
        m.addAction(QString("เลือกทั้งกลุ่ม (%1 ชิ้น)").arg(set.size()), this, [this, set] { setSelection(set); });
        m.addAction(QString("ลบทั้งกลุ่ม (%1 ชิ้น)").arg(set.size()), this, [this, set] { deleteBodies(set); });
      }
    }
    if (sel.size() > 1) m.addAction(QString("รวมเป็นกลุ่ม (%1 ชิ้น) · ย้ายไปด้วยกัน\tCtrl+G").arg(sel.size()), this, [this] { groupSelection(); });
    if (body && sel.size() == 1 && model.groupKey(body).isEmpty()) {
      // the parts one step made (a curtain wall's frame, glass and brackets): not grouped until asked
      const QVector<int> made = model.stepSet(body);
      if (made.size() > 1) {
        m.addAction(QString("เลือกทั้งชุดที่สร้างมาด้วยกัน (%1 ชิ้น)").arg(made.size()), this, [this, made] { setSelection(made); });
        m.addAction(QString("รวมเป็นกลุ่ม: ทั้งชุด (%1 ชิ้น) · ย้ายไปด้วยกัน").arg(made.size()), this, [this, made] {
          setSelection(made);
          groupSelection();
        });
      } else {
        m.addAction("รวมเป็นกลุ่ม… (Ctrl+คลิกชิ้นอื่นเพิ่ม แล้วคลิกขวาอีกครั้ง)", this,
                    [this] { toast("Ctrl+คลิกเลือกชิ้นที่จะรวมเพิ่ม (หรือลากกรอบ) แล้วคลิกขวา > รวมเป็นกลุ่ม หรือกด Ctrl+G"); });
      }
    }
    bool inGroup = false;
    for (int id : sel) inGroup = inGroup || !model.groupKey(id).isEmpty();
    if (inGroup) m.addAction("แยกกลุ่ม (ย้ายทีละชิ้น)\tCtrl+Shift+G", this, [this] { ungroupSelection(); });
    // steel / aluminium members: cut and join (again and again)
    if (body && memberOf(body)) {
      gp_Pnt at;
      const bool onIt = view->pointOnBody(body, view->mapFromGlobal(global), at);
      const Feature mf = *memberOf(body);
      const double L = Build::memberLength(mf);
      QMenu* cm = m.addMenu(QString("ตัด / ต่อเหล็ก (ยาว %1 มม.)").arg(L, 0, 'f', 0));
      if (onIt) {
        double s = 0, best = 1e300, here = 0;
        for (int i = 1; i < mf.p3.size(); ++i) {
          const gp_Vec d(mf.p3[i - 1], mf.p3[i]);
          const double L2 = d.SquareMagnitude();
          if (L2 < 1e-12) continue;
          const double t = std::clamp(gp_Vec(mf.p3[i - 1], at).Dot(d) / L2, 0.0, 1.0);
          const gp_Pnt q(mf.p3[i - 1].XYZ() + d.XYZ() * t);
          if (q.Distance(at) < best) best = q.Distance(at), here = s + std::sqrt(L2) * t;
          s += std::sqrt(L2);
        }
        cm->addAction(QString("ตัดตรงที่คลิก (ห่างต้น %1 · ห่างปลาย %2 มม.)").arg(here, 0, 'f', 0).arg(L - here, 0, 'f', 0), this,
                      [this, body, at] { cutMember(body, at); });
      }
      cm->addAction("ตัดที่ระยะจากต้นท่อน…", this, [this, body, L] {
        bool ok = false;
        const double d = QInputDialog::getDouble(this, "ตัดเหล็ก", QString("ระยะจากต้นท่อน (มม.) · ยาวทั้งท่อน %1").arg(L, 0, 'f', 0), L / 2, 1, L - 1, 0, &ok);
        if (ok)
          if (Feature* f = memberOf(body)) cutMember(body, Build::memberPointAt(*f, d));
      });
      cm->addAction("ตัดแบ่งเท่าๆ กัน…", this, [this, body, L] {
        bool ok = false;
        const int n = QInputDialog::getInt(this, "ตัดแบ่งเหล็ก", QString("แบ่งเป็นกี่ท่อน · ยาวทั้งท่อน %1 มม.").arg(L, 0, 'f', 0), 2, 2, 200, 1, &ok);
        if (ok) cutMemberEqual(body, n);
      });
      int members = 0;
      for (int id : sel) members += memberOf(id) ? 1 : 0;
      QAction* jn = cm->addAction(members >= 2 ? QString("ต่อท่อนที่เลือก (%1 ท่อน) เป็นท่อนเดียว").arg(members)
                                               : QString("ต่อเหล็ก: Ctrl+คลิกเลือกท่อนที่ปลายชนกัน แล้วสั่งที่นี่"),
                                  this, [this, sel] { joinMembers(sel); });
      jn->setEnabled(members >= 2);
    }
    if (body) {
      // a part made of many pieces (a curtain wall's frame, its brackets, glass, ACP panels): one piece out on its own
      const TopoDS_Shape piece = view->pieceAt(body, view->mapFromGlobal(global));
      if (!piece.IsNull())
        m.addAction("แยกท่อนที่คลิกออกมา (ย้าย / หมุน / ลบ ทีละท่อน)", this, [this, body, piece] {
          const int nb = detachPiece(body, piece);
          if (!nb) toast("แยกท่อนนี้ไม่ได้");
        });
      const Body* bb = model.body(body);
      if (bb && !bb->gone.isEmpty())
        m.addAction(QString("คืนท่อนที่แยกออกกลับเข้าแผง (%1 ท่อน)").arg(bb->gone.size()), this, [this, body] {
          pushUndo();
          const int n = model.restorePieces(body);
          rebuild();
          toast(QString("คืนแล้ว %1 ท่อน (ชิ้นที่แยกไว้ถูกลบ ท่อนกลับไปอยู่ที่เดิมในแผง)").arg(n));
        });
    }
    m.addSeparator();
    {
      // the pieces picked: to 3D files and to fabrication drawings
      QMenu* xm = m.addMenu(QString("ส่งออก / แบบผลิต (%1 ชิ้นที่เลือก)").arg(sel.size()));
      xm->addAction("ไฟล์ 3D: STEP (ส่งต่อ CAD / CNC 3 แกน)", this, [this] { exportFile("step", true); });
      xm->addAction("ไฟล์ 3D: STL", this, [this] { exportFile("stl", true); });
      xm->addAction("แบบผลิต 2D ทีละเบอร์ชิ้น (3 ด้าน + ขนาด) PDF", this, [this] { exportFab(true, true); });
      xm->addAction("รูปด้านพร้อมเบอร์ชิ้น ตามมุมมองนี้ (PDF / DXF)", this, [this] { exportFab(false, true); });
    }
    addGroupMenus(m, sel);
    m.addSeparator();
    m.addAction("ย้าย\tM", this, [this] { setTool(Tool::Move); });
    m.addAction("คัดลอก\tCtrl+C", this, [this] { setTool(Tool::Copy); });
    m.addAction("หมุน\tQ", this, [this] { setTool(Tool::Rotate); });
    m.addAction("สะท้อน\tShift+M", this, [this] { setTool(Tool::Mirror); });
    if (sel.size() == 2) {
      QMenu* bm = m.addMenu("รวม / ตัดชิ้นงาน (Boolean)");
      auto addBool = [&](const QString& label, const QString& op) {
        bm->addAction(label, this, [this, sel, op, label] {
          Feature f;
          f.type = FT::Boolean;
          f.body = sel[0];
          f.src = sel[1];
          f.S["op"] = op;
          f.P["keep"] = 0;
          onCommitMany({f}, label);
        });
      };
      addBool("รวมเนื้อชิ้นงาน (Union)", "union");
      addBool("ตัดเนื้อชิ้นงาน (Subtract: ชิ้นแรก − ชิ้นสอง)", "subtract");
      addBool("เก็บเฉพาะส่วนซ้อนทับ (Intersect)", "intersect");
    }
    if (sel.size() == 1) {
      QMenu* pm = m.addMenu("ทำซ้ำ (Pattern)");
      auto addPat = [&](const QString& label, const QString& kind, int axis) {
        pm->addAction(label, this, [this, sel, kind, axis, label] {
          Feature f;
          f.type = FT::Pattern;
          f.body = sel[0];
          f.S["kind"] = kind;
          f.P["n"] = 4;
          f.P["axis"] = axis;
          f.P["step"] = 100;
          f.P["ang"] = kind == "circular" ? 90 : 30;
          f.P["pitch"] = 20;
          onCommitMany({f}, label + " · ปรับจำนวน/ระยะได้ที่แผงขวา");
        });
      };
      addPat("ทำซ้ำตามแนวแกน (Linear Pattern)", "linear", 0);
      addPat("ทำซ้ำรอบวง (Circular Pattern)", "circular", 2);
      addPat("ทำซ้ำแบบเกลียว (Helical Pattern)", "helical", 2);
    }
    m.addAction(sel.size() > 1 ? QString("ซ่อนที่เลือก (%1 ชิ้น)").arg(sel.size()) : QString("ซ่อนชิ้นนี้"), this, [this, sel] {
      pushUndo();
      for (int id : sel)
        if (Body* b = model.body(id)) b->visible = false;
      setSelection({});
      view->refresh();
      setTitle();
    });
    m.addSeparator();
    m.addAction("เลิกเลือก\tEsc", this, [this] { setSelection({}); });
  } else {
    m.addAction("เลือกทั้งหมด\tCtrl+A", this, [this] {
      QVector<int> all;
      for (const Body& b : model.bodies)
        if (model.bodyShown(b) && model.shape.contains(b.id)) all.push_back(b.id);
      setSelection(all);
    });
    bool hidden = false;
    for (const Body& b : model.bodies) hidden |= !b.visible;
    QAction* show = m.addAction("แสดงชิ้นที่ซ่อนไว้ทั้งหมด", this, [this] {
      pushUndo();
      for (Body& b : model.bodies) b.visible = true;
      view->refresh();
      fillTree();
      setTitle();
    });
    show->setEnabled(hidden);
    QAction* dims = m.addAction(QString("ลบเส้นบอกขนาดทั้งหมด (%1)").arg(model.dims.size()), this, [this] {
      pushUndo();
      model.dims.clear();
      view->showDims();
      view->update();
      setTitle();
    });
    dims->setEnabled(!model.dims.isEmpty());
  }
  m.exec(global);
}

// ---------------------------------------------------------------- plans
void MainWindow::importDxf(const QString& path) {
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly)) {
    QMessageBox::warning(this, "นำเข้า DXF", "เปิดไฟล์ไม่ได้");
    return;
  }
  QByteArray raw = file.readAll();
  FileIO::DxfResult r;
  QString err;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  bool shapesOk = FileIO::importDxf(path, r, &err);
  double unit = Plan::fileUnit(raw);
  PlanData pd;
  QString perr;
  bool planOk = Plan::parse(raw, unit > 0 ? unit : 1, pd, &perr);
  QApplication::restoreOverrideCursor();
  if (!shapesOk && !planOk) {
    QMessageBox::warning(this, "นำเข้า DXF", err.isEmpty() ? perr : err);
    return;
  }
  // a drawing with many layers or the size of a building is a plan
  bool looksLikePlan = planOk && (pd.layers.size() >= 4 || std::max(pd.bounds.width(), pd.bounds.height()) > 5000 || !shapesOk);

  QDialog dlg(this);
  dlg.setWindowTitle("นำเข้า DXF");
  QVBoxLayout* l = new QVBoxLayout(&dlg);
  QLabel* head = new QLabel(QString("<b>%1</b>").arg(QFileInfo(path).fileName().toHtmlEscaped()));
  l->addWidget(head);
  QRadioButton* asPlan = new QRadioButton("วางเป็นแปลนอ้างอิง – ใช้เส้นเป็นเส้นช่วยวาด แยกเลเยอร์ให้อัตโนมัติ");
  QLabel* planInfo = new QLabel(planOk ? QString("%1 เลเยอร์ · %2 เส้น · %3 ข้อความ · ขนาดราว %4 × %5 ม.")
                                             .arg(pd.layers.size())
                                             .arg(pd.entities)
                                             .arg(pd.texts)
                                             .arg(num(pd.bounds.width() / 1000), num(pd.bounds.height() / 1000))
                                       : QString("อ่านเป็นแปลนไม่ได้: %1").arg(perr));
  planInfo->setObjectName("muted");
  QComboBox* unitBox = new QComboBox;
  unitBox->addItem(unit > 0 ? QString("ตามไฟล์ (1 หน่วย = %1 มม.)").arg(num(unit)) : QString("ไฟล์ไม่ระบุ – ใช้มิลลิเมตร"), unit > 0 ? unit : 1.0);
  unitBox->addItem("มิลลิเมตร", 1.0);
  unitBox->addItem("เซนติเมตร", 10.0);
  unitBox->addItem("เมตร", 1000.0);
  unitBox->addItem("นิ้ว", 25.4);
  QDoubleSpinBox* level = new QDoubleSpinBox;
  level->setRange(-1e6, 1e6);
  level->setDecimals(0);
  level->setSuffix(" มม.");
  double lastZ = 0;
  for (const PlanRef& p : model.plans) lastZ = std::max(lastZ, p.z + 3000);
  level->setValue(model.plans.isEmpty() ? 0 : lastZ);
  QComboBox* placeBox = new QComboBox;
  placeBox->addItem("แปลน · วางนอน", 0);
  placeBox->addItem("รูปตัด / รูปด้าน · ตั้งตามแนวแกน X (มองจากด้านหน้า)", 1);
  placeBox->addItem("รูปตัด / รูปด้าน · ตั้งตามแนวแกน Y (มองจากด้านข้าง)", 2);
  placeBox->setToolTip("แปลนวางนอนที่ระดับที่ตั้ง · รูปตัด/รูปด้านวางตั้งขึ้น · วางแล้วคลิกขวาที่ชื่อแบบในแผงซ้าย "
                       "เพื่อขยับด้วยการคลิก 2 จุดให้ตรงกับแปลน หรือแก้ตำแหน่ง/ระนาบได้ทุกเมื่อ");
  connect(placeBox, &QComboBox::currentIndexChanged, &dlg, [level](int i) {
    if (i > 0) level->setValue(0);
  });
  QFormLayout* pf = new QFormLayout;
  pf->addRow("หน่วยในไฟล์", unitBox);
  pf->addRow("วางแบบ", placeBox);
  pf->addRow("วางที่ระดับ", level);
  QRadioButton* asSolid = new QRadioButton("ขึ้นรูปรูปปิดเป็นชิ้นงานเลย หนา");
  QRadioButton* asSketch = new QRadioButton("วางรูปปิดเป็นภาพร่าง แล้วค่อยดึงเอง");
  QDoubleSpinBox* th = new QDoubleSpinBox;
  th->setRange(0.01, 100000);
  th->setValue(10);
  th->setSuffix(" มม.");
  // a whole building plan has thousands of outlines: making them all parts takes minutes
  const int manyLoops = 400;
  const bool tooMany = r.loops.size() > manyLoops;
  QLabel* shapeInfo = new QLabel(!shapesOk ? QString("ไม่มีรูปปิดให้ขึ้นรูป")
                                 : tooMany ? QString("พบรูปปิด %1 รูป – เยอะเกินจะขึ้นรูปทีเดียว (ช้ามาก) แนะนำวางเป็นแปลนอ้างอิง "
                                                     "แล้วใช้เครื่องมือ เสา / พื้น / ผนัง คลิกเฉพาะส่วนที่ต้องการ").arg(r.loops.size())
                                           : QString("พบรูปปิด %1 รูป · ขนาด %2 × %3 มม.").arg(r.loops.size()).arg(num(r.w), num(r.h)));
  shapeInfo->setWordWrap(true);
  shapeInfo->setObjectName("muted");
  l->addWidget(asPlan);
  l->addWidget(planInfo);
  l->addLayout(pf);
  l->addSpacing(6);
  QHBoxLayout* row = new QHBoxLayout;
  row->addWidget(asSolid);
  row->addWidget(th);
  l->addLayout(row);
  l->addWidget(asSketch);
  l->addWidget(shapeInfo);
  asPlan->setEnabled(planOk);
  asSolid->setEnabled(shapesOk);
  asSketch->setEnabled(shapesOk);
  (looksLikePlan || !shapesOk || (tooMany && planOk) ? asPlan : asSolid)->setChecked(true);
  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  l->addWidget(bb);
  if (dlg.exec() != QDialog::Accepted) return;
  if (!asPlan->isChecked() && tooMany &&
      QMessageBox::question(this, "นำเข้า DXF",
                            QString("ไฟล์นี้มีรูปปิด %1 รูป การขึ้นรูปทั้งหมดอาจใช้เวลาหลายนาทีและกินหน่วยความจำมาก\n\n"
                                    "ทำต่อเลยไหม? (แนะนำ: กด No แล้วนำเข้าใหม่เป็นแปลนอ้างอิง)")
                                .arg(r.loops.size())) != QMessageBox::Yes)
    return;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  struct RestoreCursor {
    ~RestoreCursor() { QApplication::restoreOverrideCursor(); }
  } restoreCursor;

  if (asPlan->isChecked()) {
    double u = unitBox->currentData().toDouble();
    std::shared_ptr<PlanBlob> blob = std::make_shared<PlanBlob>();
    blob->dxf = raw;
    blob->data = std::make_shared<PlanData>();
    if (std::abs(u - (unit > 0 ? unit : 1)) < 1e-12) *blob->data = std::move(pd);
    else if (!Plan::parse(raw, u, *blob->data, &perr)) {
      QMessageBox::warning(this, "นำเข้าแปลน", perr);
      return;
    }
    pushUndo();
    PlanRef ref;
    ref.id = model.newId();
    ref.name = QFileInfo(path).completeBaseName();
    ref.unit = u;
    ref.z = level->value();
    const int place = placeBox->currentData().toInt();
    if (place > 0) {
      // a section / elevation stands up; its own base point is its bottom left corner, put at the origin
      ref.kind = 1;
      ref.ang = place == 2 ? 90 : 0;
      ref.based = true;
      ref.bx = blob->data->bounds.left();
      ref.by = blob->data->bounds.top();
    }
    for (const PlanLayer& L : blob->data->layers)
      if (L.off) ref.hidden << L.name;
    // the first plan sets where the model origin is: keep the drawing's own origin when it is near
    if (!model.planOrigin && ref.kind == 0) {
      QRectF b = blob->data->bounds;
      if (std::abs(b.left()) < 100000 && std::abs(b.top()) < 100000) {
        model.planOx = model.planOy = 0;
      } else {
        model.planOx = std::floor(b.left() / 1000) * 1000;
        model.planOy = std::floor(b.top() / 1000) * 1000;
      }
      model.planOrigin = true;
    }
    model.planStore[ref.id] = blob;
    model.plans.push_back(ref);
    if (model.ws != "arch" && model.ws != "alu") setWorkspace("arch");
    rebuild();
    view->plansChanged();
    view->fitAll();
    if (ref.kind == 1)
      toast(QString("วางแบบ %1 ตั้งขึ้นแล้ว · คลิกขวาที่ชื่อแบบในแผงซ้าย → 'ขยับด้วยการคลิก 2 จุด' เพื่อให้ตรงกับแปลน").arg(ref.name));
    else
      toast(QString("วางแปลน %1 แล้ว · %2 เลเยอร์ อยู่ในแผงซ้าย · เลื่อนเมาส์บนเส้นแปลนจะสแนปจุดให้").arg(ref.name).arg(blob->data->layers.size()));
    return;
  }
  pushUndo();
  Feature sk;
  sk.type = FT::Sketch;
  sk.id = model.newId();
  sk.shapes = r.loops;
  sk.name = QFileInfo(path).completeBaseName();
  model.feats.push_back(sk);
  if (asSolid->isChecked()) {
    Feature ex;
    ex.type = FT::Extrude;
    ex.id = model.newId();
    ex.sketch = sk.id;
    ex.picks = FileIO::solidPicks(sk);
    ex.dist = th->value();
    ex.body = model.addBody(QFileInfo(path).completeBaseName(), defaultMat());
    model.feats.push_back(ex);
  } else {
    setTool(Tool::Push);
  }
  rebuild();
  view->fitAll();
}

void MainWindow::importPlan(const QString& path) { importDxf(path); }

void MainWindow::fillLayerTree() {
  if (model.plans.isEmpty()) return;
  QTreeWidgetItem* top = new QTreeWidgetItem(tree, {QString("แปลน CAD (%1)").arg(model.plans.size())});
  top->setFlags(Qt::ItemIsEnabled);
  QFont bf = top->font(0);
  bf.setWeight(QFont::DemiBold);
  top->setFont(0, bf);
  for (const PlanRef& r : model.plans) {
    PlanData* d = model.planData(r.id);
    const QString where = r.kind == 0 ? QString("แปลน ระดับ %1").arg(num(r.z))
                          : std::abs(std::remainder(r.ang, 180)) < 1e-6 ? QString("ตั้งแนว X")
                          : std::abs(std::remainder(r.ang - 90, 180)) < 1e-6 ? QString("ตั้งแนว Y")
                                                                            : QString("ตั้ง %1°").arg(num(r.ang));
    QTreeWidgetItem* pi = new QTreeWidgetItem(top, {QString("%1  · %2").arg(r.name, where)});
    pi->setIcon(0, mwIcon("planicon", 18));
    pi->setData(0, Qt::UserRole + 3, r.id);
    pi->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
    pi->setCheckState(0, r.visible ? Qt::Checked : Qt::Unchecked);
    pi->setToolTip(0, "แบบ CAD อ้างอิง · คลิกขวา: ขยับด้วย 2 จุด ตั้งตำแหน่ง/ระนาบ (แปลน รูปตัด รูปด้าน) ซ่อน/แสดงเลเยอร์ หรือลบ");
    if (!d) continue;
    for (const PlanLayer& L : d->layers) {
      QTreeWidgetItem* li = new QTreeWidgetItem(pi, {QString("%1 (%2)").arg(L.name).arg(L.count + L.texts.size())});
      QPixmap sw(14, 14);
      sw.fill(Qt::transparent);
      {
        QPainter p(&sw);
        p.setRenderHint(QPainter::Antialiasing);
        QColor c = L.color;
        if (c.lightnessF() > 0.85) c = QColor(0x3a3d45);
        p.setPen(QPen(QColor(0, 0, 0, 60), 1));
        p.setBrush(c);
        p.drawRoundedRect(QRectF(1.5, 1.5, 11, 11), 3, 3);
      }
      li->setIcon(0, QIcon(sw));
      li->setData(0, Qt::UserRole + 3, r.id);
      li->setData(0, Qt::UserRole + 4, L.name);
      li->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
      li->setCheckState(0, r.hidden.contains(L.name) ? Qt::Unchecked : Qt::Checked);
    }
  }
}

bool MainWindow::treeItemChanged(QTreeWidgetItem* it) {
  bool on = it->checkState(0) == Qt::Checked;
  QVariant layer = it->data(0, Qt::UserRole + 2);
  if (layer.isValid()) {
    QString L = layer.toString() == QString("\x01") ? QString() : layer.toString();
    if (on) model.hiddenLayers.removeAll(L);
    else if (!model.hiddenLayers.contains(L)) model.hiddenLayers << L;
    dirty = true;
    view->refresh();
    setTitle();
    return true;
  }
  int pid = it->data(0, Qt::UserRole + 3).toInt();
  if (!pid) return false;
  PlanRef* r = model.plan(pid);
  if (!r) return true;
  QVariant pl = it->data(0, Qt::UserRole + 4);
  if (pl.isValid()) {
    QString L = pl.toString();
    if (on) r->hidden.removeAll(L);
    else if (!r->hidden.contains(L)) r->hidden << L;
  } else {
    r->visible = on;
  }
  dirty = true;
  view->plansChanged();
  setTitle();
  return true;
}

void MainWindow::planMenu(QTreeWidgetItem* it, const QPoint& gp) {
  int pid = it->data(0, Qt::UserRole + 3).toInt();
  QString layer = it->data(0, Qt::UserRole + 4).toString();
  PlanRef* r = model.plan(pid);
  if (!r) return;
  QMenu m;
  if (!layer.isEmpty()) {
    m.addAction(QString("แสดงเฉพาะเลเยอร์ %1").arg(layer), [this, pid, layer] {
      PlanRef* p = model.plan(pid);
      PlanData* d = model.planData(pid);
      if (!p || !d) return;
      p->hidden.clear();
      for (const PlanLayer& L : d->layers)
        if (L.name != layer) p->hidden << L.name;
      view->plansChanged();
      fillTree();
    });
  }
  m.addAction("แสดงทุกเลเยอร์", [this, pid] {
    if (PlanRef* p = model.plan(pid)) p->hidden.clear();
    view->plansChanged();
    fillTree();
  });
  m.addAction("ซ่อนทุกเลเยอร์", [this, pid] {
    PlanRef* p = model.plan(pid);
    PlanData* d = model.planData(pid);
    if (!p || !d) return;
    p->hidden.clear();
    for (const PlanLayer& L : d->layers) p->hidden << L.name;
    view->plansChanged();
    fillTree();
  });
  m.addSeparator();
  m.addAction("ขยับด้วยการคลิก 2 จุด (ให้ตรงกับแบบอื่น)…", [this, pid] { view->startPlanMove(pid); });
  m.addAction("ตำแหน่งและระนาบ (แปลน / รูปตัด / รูปด้าน)…", [this, pid] { planPlaceDialog(pid); });
  m.addAction("หมุน 90° รอบจุดฐาน", [this, pid] {
    pushUndo();
    if (PlanRef* p = model.plan(pid)) p->ang = std::fmod(p->ang + 90, 360);
    view->plansChanged();
    fillTree();
  });
  m.addAction("ตั้งระดับแปลน…", [this, pid] {
    PlanRef* p = model.plan(pid);
    if (!p) return;
    bool ok;
    double z = QInputDialog::getDouble(this, "ระดับแปลน", "วางแปลนที่ระดับ (มม. จาก ±0.00)", p->z, -1e6, 1e6, 0, &ok);
    if (!ok) return;
    const bool flat = p->kind == 0;
    pushUndo();
    if (PlanRef* q = model.plan(pid)) q->z = z;
    rebuild();
    view->plansChanged();
    // drawing on it: the drawing level goes there too (still counted from ±0.00, the drawing is not the datum)
    if (drawLvBox && flat) drawLvBox->setValue(z);
  });
  m.addAction("ซูมดูทั้งแปลน", [this] { view->fitAll(); });
  m.addAction("ลบแปลนนี้", [this, pid] {
    pushUndo();
    for (int i = 0; i < model.plans.size(); ++i)
      if (model.plans[i].id == pid) model.plans.remove(i--);
    if (model.plans.isEmpty()) model.planOrigin = false;
    rebuild();
    view->plansChanged();
    toast("ลบแปลนแล้ว · กด Ctrl+Z เพื่อเอาคืน");
  });
  m.exec(gp);
}

// where a CAD drawing sits: lying flat or standing, turned, and where its base point is
void MainWindow::planPlaceDialog(int pid) {
  PlanRef* r = model.plan(pid);
  if (!r) return;
  QDialog dlg(this);
  dlg.setWindowTitle("ตำแหน่งและระนาบของแบบ " + r->name);
  QVBoxLayout* l = new QVBoxLayout(&dlg);
  QFormLayout* f = new QFormLayout;
  QComboBox* kind = new QComboBox;
  kind->addItem("แปลน · วางนอน", 0);
  kind->addItem("รูปตัด / รูปด้าน · ตั้งขึ้น", 1);
  kind->setCurrentIndex(r->kind == 1 ? 1 : 0);
  auto spin = [&](double v, double lo, double hi, const QString& suffix) {
    QDoubleSpinBox* s = new QDoubleSpinBox;
    s->setRange(lo, hi);
    s->setDecimals(suffix == "°" ? 2 : 0);
    s->setValue(v);
    s->setSuffix(suffix == "°" ? suffix : " " + suffix);
    return s;
  };
  QDoubleSpinBox* ang = spin(r->ang, -360, 360, "°");
  QDoubleSpinBox* x = spin(r->ox, -1e7, 1e7, "มม.");
  QDoubleSpinBox* y = spin(r->oy, -1e7, 1e7, "มม.");
  QDoubleSpinBox* z = spin(r->z, -1e7, 1e7, "มม.");
  f->addRow("วางแบบ", kind);
  f->addRow("หมุน / แนวที่วาง", ang);
  f->addRow("จุดฐานอยู่ที่ X", x);
  f->addRow("จุดฐานอยู่ที่ Y", y);
  f->addRow("ระดับ Z", z);
  l->addLayout(f);
  QLabel* help = new QLabel("<b>แปลน</b>: วางนอนที่ระดับ Z · หมุน = หมุนแปลนรอบจุดฐาน<br>"
                            "<b>รูปตัด/รูปด้าน</b>: ตั้งขึ้น · 0° = ตามแนวแกน X (มองจากด้านหน้า) · 90° = ตามแนวแกน Y (มองจากด้านข้าง) · "
                            "ระดับ Z = ระดับของจุดฐาน<br>จุดฐานของแบบ = จุด (0,0) ของไฟล์ หรือมุมล่างซ้ายของรูปตัด · "
                            "ง่ายที่สุดคือคลิกขวา → 'ขยับด้วยการคลิก 2 จุด' แล้วคลิกจุดเดียวกันบนสองแบบ");
  help->setWordWrap(true);
  help->setObjectName("muted");
  l->addWidget(help);
  QHBoxLayout* quick = new QHBoxLayout;
  QPushButton* qx = new QPushButton("ตั้งแนว X");
  QPushButton* qy = new QPushButton("ตั้งแนว Y");
  QPushButton* qp = new QPushButton("วางนอน");
  connect(qx, &QPushButton::clicked, &dlg, [kind, ang] { kind->setCurrentIndex(1), ang->setValue(0); });
  connect(qy, &QPushButton::clicked, &dlg, [kind, ang] { kind->setCurrentIndex(1), ang->setValue(90); });
  connect(qp, &QPushButton::clicked, &dlg, [kind, ang] { kind->setCurrentIndex(0), ang->setValue(0); });
  quick->addWidget(qx);
  quick->addWidget(qy);
  quick->addWidget(qp);
  l->addLayout(quick);
  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  l->addWidget(bb);
  if (dlg.exec() != QDialog::Accepted) return;
  pushUndo();
  r = model.plan(pid);
  if (!r) return;
  r->kind = kind->currentData().toInt();
  r->ang = ang->value();
  r->ox = x->value();
  r->oy = y->value();
  r->z = z->value();
  view->plansChanged();
  fillTree();
  toast("วางแบบ " + r->name + " ตามที่ตั้งแล้ว · Ctrl+Z ย้อนได้");
}

void MainWindow::onPlanMoved(int pid, gp_Vec by) {
  if (!model.plan(pid)) return;
  pushUndo();
  PlanRef* r = model.plan(pid);
  r->ox += by.X();
  r->oy += by.Y();
  r->z += by.Z();
  view->plansChanged();
  fillTree();
  toast(QString("ขยับแบบ %1 แล้ว (X %2 Y %3 Z %4) · Ctrl+Z ย้อนได้").arg(r->name, num(by.X()), num(by.Y()), num(by.Z())));
}

// ---------------------------------------------------------------- flat pattern preview
namespace {
class FlatView : public QWidget {
public:
  Build::Flat fl;
  bool acp = true;
  explicit FlatView(QWidget* parent = nullptr) : QWidget(parent) { setMinimumHeight(220); }
  QSize sizeHint() const override { return QSize(260, 240); }

protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(0xfbfbf9));
    p.setPen(QColor(0xdedcd6));
    p.drawRect(rect().adjusted(0, 0, -1, -1));
    if (fl.outline.size() < 3 || fl.box.width() <= 0 || fl.box.height() <= 0) return;
    QPainterPath path;
    path.moveTo(fl.outline[0]);
    for (int i = 1; i < fl.outline.size(); ++i) path.lineTo(fl.outline[i]);
    path.closeSubpath();
    for (const QVector<QPointF>& hl : fl.holes) {
      path.moveTo(hl[0]);
      for (int i = 1; i < hl.size(); ++i) path.lineTo(hl[i]);
      path.closeSubpath();
    }
    for (const auto& [c, r] : fl.circles) path.addEllipse(c, r, r);
    // draws the part of the flat pattern inside `win` (drawing mm) into `r` (pixels)
    auto draw = [&](const QRectF& win, const QRectF& r) {
      double s = std::min(r.width() / win.width(), r.height() / win.height());
      double ox = r.left() + (r.width() - win.width() * s) / 2, oy = r.top() + (r.height() - win.height() * s) / 2;
      QTransform t(s, 0, 0, -s, ox - win.left() * s, oy + win.bottom() * s);   // y up
      p.save();
      p.setClipRect(r);
      p.setBrush(QColor(0xe4e9f7));
      p.setPen(QPen(QColor(0x16181d), 1.4));
      p.drawPath(t.map(path));
      p.setPen(QPen(QColor(acp ? 0xd62828 : 0x2546f0), 1.1, Qt::DashLine));
      for (const QLineF& b : fl.bends) p.drawLine(t.map(b));
      p.restore();
    };
    // the flanges are small next to the panel: show one corner enlarged beside it
    double depth = 0;
    for (const QLineF& b : fl.bends)
      if (std::abs(b.x1() - b.x2()) < 1e-6 && b.x1() < fl.box.center().x()) depth = std::max(depth, b.x1() - fl.box.left());
    bool inset = depth > 0 && depth < 0.08 * std::min(fl.box.width(), fl.box.height());
    const double m = 12, textH = 34;
    QRectF main(m, m, width() - 2 * m - (inset ? 104 : 0), height() - 2 * m - textH);
    draw(fl.box, main);
    if (inset) {
      double d = depth * 1.8;
      QRectF r(width() - m - 96, m + 4, 96, 96);
      p.setPen(QColor(0xdedcd6));
      p.setBrush(Qt::white);
      p.drawRect(r);
      draw(QRectF(fl.box.left() - d * 0.1, fl.box.top() - d * 0.1, d, d), r.adjusted(1, 1, -1, -1));
      p.setPen(QColor(0x7a7f87));
      p.drawText(QRectF(r.left(), r.bottom() + 2, r.width(), 18), Qt::AlignCenter, "ขยายมุมล่างซ้าย");
    }
    p.setPen(QColor(0x55585f));
    p.drawText(QRectF(4, height() - textH - 4, width() - 8, textH), Qt::AlignCenter | Qt::TextWordWrap,
               QString("แผ่นคลี่ %1 × %2 มม.\nเส้นประ = %3").arg(num(fl.box.width()), num(fl.box.height()), acp ? "เส้นเซาะร่อง (ด้านหลัง)" : "เส้นพับ"));
  }
};
}  // namespace

void MainWindow::exportFlat(int featureId) {
  QVector<QPair<QString, Build::Flat>> flats;
  bool acp = true, first = true;
  for (const Feature& f : model.feats) {
    if (f.type != FT::Panel || f.off || (featureId && f.id != featureId)) continue;
    const Body* b = model.body(f.body);
    if (b && !model.bodyShown(*b) && !featureId) continue;
    const QVector<Build::Flat> all = Build::flatPieces(f, &model);
    if (all.isEmpty()) continue;
    if (first) acp = f.s("kind") != "sheet", first = false;
    const QString nm = b ? b->name : Model::featureTitle(f);
    for (int k = 0; k < all.size(); ++k)
      if (all[k].outline.size() >= 3) flats.push_back({all.size() > 1 ? QString("%1-%2").arg(nm).arg(k + 1) : nm, all[k]});
  }
  if (flats.isEmpty()) {
    toast("ยังไม่มีแผ่นคอมโพสิตหรือแผ่นชีทให้คลี่", true);
    return;
  }
  QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
  QString path = QFileDialog::getSaveFileName(this, "ส่งออกแผ่นคลี่", dir + "/แผ่นคลี่.dxf", "DXF (*.dxf)");
  if (path.isEmpty()) return;
  QString err;
  if (!Build::writeFlatDxf(path, flats, acp, &err)) {
    QMessageBox::warning(this, "ส่งออกแผ่นคลี่", err);
    return;
  }
  toast(QString("ส่งออกแผ่นคลี่ %1 แผ่นแล้ว · เลเยอร์ CUT = ตัดขาด, %2 = %3").arg(flats.size()).arg(acp ? "GROOVE" : "BEND", acp ? "เซาะร่อง" : "เส้นพับ"));
}

// ---------------------------------------------------------------- custom sections
void MainWindow::addProfileFrom(bool fromDxf) {
  QVector<SkShape> loops;
  QString name;
  if (fromDxf) {
    QString path = QFileDialog::getOpenFileName(this, "หน้าตัดจาก DXF", QString(), "DXF (*.dxf)");
    if (path.isEmpty()) return;
    FileIO::DxfResult r;
    QString err;
    if (!FileIO::importDxf(path, r, &err)) {
      QMessageBox::warning(this, "หน้าตัดจาก DXF", err);
      return;
    }
    loops = r.loops;
    name = QFileInfo(path).completeBaseName();
  } else {
    const Feature* sk = nullptr;
    if (const Feature* f = model.feat(selFeature))
      if (f->type == FT::Sketch) sk = f;
    if (!sk)
      for (const Feature& f : model.feats)
        if (f.type == FT::Sketch && !f.off) sk = &f;
    if (!sk || sk->shapes.isEmpty()) {
      toast("วาดรูปหน้าตัดก่อน (สี่เหลี่ยม เส้น วงกลม) แล้วกดใหม่", true);
      return;
    }
    loops = sk->shapes;
    name = "หน้าตัด";
  }
  bool ok;
  name = QInputDialog::getText(this, "ตั้งชื่อหน้าตัด", "ชื่อหน้าตัด", QLineEdit::Normal, name, &ok).trimmed();
  if (!ok || name.isEmpty()) return;
  name.replace(':', ' ');
  pushUndo();
  bool replaced = false;
  for (ProfileDef& p : model.profiles)
    if (p.name == name) p.loops = loops, replaced = true;
  if (!replaced) model.profiles.push_back(ProfileDef{name, loops});
  view->ts["alu.sec"] = "USER:" + name;
  if (view->tool() != Tool::AluProfile) setTool(Tool::AluProfile);
  else fillProps();
  view->refreshHint();
  toast(QString("เพิ่มหน้าตัด %1 แล้ว · คลิกตามแนวบนแปลนเพื่อวาง").arg(name));
}

// ---------------------------------------------------------------- tool settings (no undo: they apply to the next part)
void MainWindow::fillToolSettings() {
  Tool t = view->tool();
  static const QMap<Tool, const char*> names{{Tool::Move, "ย้าย"}, {Tool::Copy, "คัดลอก"}, {Tool::Rotate, "หมุน"}, {Tool::Mirror, "สะท้อน (Mirror)"}, {Tool::Measure, "วัดระยะ / บอกขนาด"}, {Tool::Cut, "ตัดเจาะ"}, {Tool::Column, "เสา"}, {Tool::TieCol, "เสาเอ็น"}, {Tool::Beam, "คาน"},
                                             {Tool::SteelCol, "เสาเหล็ก"}, {Tool::SteelBeam, "คานเหล็ก"}, {Tool::Plate, "แผ่นเหล็ก + น็อต"},
                                             {Tool::Weld, "ตัดชนเชื่อม"}, {Tool::Slab, "พื้น"}, {Tool::Drop, "ดรอปพื้น"},
                                             {Tool::AluProfile, "โปรไฟล์อลูมิเนียม"}, {Tool::Curtain, "ผนังกระจก (Curtain wall)"},
                                             {Tool::Glass, "กระจก"}, {Tool::Panel, "แผ่นคอมโพสิต (ACP)"}, {Tool::Sheet, "แผ่นชีทอลูมิเนียม"},
                                             {Tool::Stair, "บันได"}, {Tool::Spiral, "บันไดวน"}, {Tool::DoorWin, "ชุดประตูหน้าต่าง"},
                                             {Tool::Clad, "หุ้มคอมโพสิต"}, {Tool::Notch, "บากอลูมิเนียม"}, {Tool::Drill, "เจาะรูอลูมิเนียม"},
                                             {Tool::Corner, "ต่อมุมอลูมิเนียม"}, {Tool::Divide, "แบ่งช่องกรอบ"}, {Tool::Wall, "ผนัง"}, {Tool::Stretch, "ยืด/หดชิ้นงาน"}, {Tool::Section, "ตัด Section"}, {Tool::Roof, "หลังคาโครงเหล็ก"}, {Tool::Reinf, "เหล็กเสริมในโปรไฟล์"}, {Tool::Arm, "ขาเหล็กยึดผนัง"}, {Tool::CutAround, "ตัดหลบ"}, {Tool::Angle, "เหล็กฉาก"}};
  QLabel* h = new QLabel(QString("ตั้งค่า: %1").arg(QString::fromUtf8(names.value(t, ""))));
  h->setObjectName("h2");
  propsLay->addWidget(h);
  QLabel* sub = new QLabel(QString("ใช้กับชิ้นที่จะวางต่อไป · ระดับนับจาก ±0.00%1")
                               .arg(std::abs(view->tp.value("work.z")) > 0.5 ? QString(" + ระดับวาด %1").arg(Build::levelText(view->tp.value("work.z"))) : QString()));
  sub->setObjectName("muted");
  sub->setWordWrap(true);
  propsLay->addWidget(sub);
  QFormLayout* form = new QFormLayout;
  form->setHorizontalSpacing(10);
  form->setVerticalSpacing(7);
  auto changed = [this] { view->refreshHint(); };
  auto tnum = [&](const QString& label, const QString& key, double lo, double hi, int dec, const QString& suffix) {
    QDoubleSpinBox* sb = new QDoubleSpinBox;
    sb->setRange(lo, hi);
    sb->setDecimals(dec);
    sb->setValue(view->tp.value(key));
    sb->setSuffix(suffix);
    sb->setKeyboardTracking(false);
    connect(sb, &QDoubleSpinBox::valueChanged, this, [this, key, changed](double v) {
      view->tp[key] = v;
      changed();
    });
    form->addRow(label, sb);
  };
  auto tcheck = [&](const QString& label, const QString& key) {
    QCheckBox* c = new QCheckBox(label);
    c->setChecked(view->tp.value(key) > 0.5);
    connect(c, &QCheckBox::toggled, this, [this, key, changed](bool on) {
      view->tp[key] = on ? 1 : 0;
      changed();
    });
    form->addRow(c);
  };
  auto tchoice = [&](const QString& label, const QString& key, const QStringList& items, const QVector<double>& vals, bool refill = false) {
    QComboBox* cb = new QComboBox;
    cb->addItems(items);
    int cur = 0;
    for (int i = 0; i < vals.size(); ++i)
      if (std::abs(view->tp.value(key) - vals[i]) < 1e-9) cur = i;
    cb->setCurrentIndex(cur);
    connect(cb, &QComboBox::currentIndexChanged, this, [this, key, vals, changed, refill](int i) {
      if (i < 0 || i >= vals.size()) return;
      view->tp[key] = vals[i];
      changed();
      if (refill) QTimer::singleShot(0, this, [this] { fillProps(); });
    });
    form->addRow(label, cb);
  };
  auto ttext = [&](const QString& label, const QString& key, const QString& tip) {
    QLineEdit* e = new QLineEdit(view->ts.value(key));
    e->setToolTip(tip);
    connect(e, &QLineEdit::editingFinished, this, [this, key, e, changed] {
      view->ts[key] = e->text().trimmed();
      changed();
    });
    form->addRow(label, e);
  };
  // the point of the section on the line / at the clicked point, picked on a drawing of the section
  auto tanchor = [&](const QString& secKey, const QString& avKey, const QString& ahKey, bool post, const QString& rollKey) {
    QLabel* hd = new QLabel("<b>จุดยึดบนหน้าตัด</b> · คลิกจุดสีฟ้า = จุดที่วางลงบนเส้น / จุดที่คลิก");
    hd->setWordWrap(true);
    form->addRow(hd);
    AnchorPad::Src src = [this, secKey, post, rollKey](QVector<SkShape>& loops, QRectF& box, bool& standing, double& roll) {
      standing = post;
      roll = rollKey.isEmpty() ? 0 : view->tp.value(rollKey);
      return Build::section(view->ts.value(secKey), model, nullptr, loops, box);
    };
    AnchorPad* pad = new AnchorPad(src, int(std::lround(view->tp.value(avKey))), int(std::lround(view->tp.value(ahKey))),
                                   [this, avKey, ahKey, changed](int av, int ah) {
                                     view->tp[avKey] = av;
                                     view->tp[ahKey] = ah;
                                     changed();
                                   });
    form->addRow(pad);
  };
  auto tsec = [&](const QString& label, const QString& key, const QString& group) {
    QComboBox* cb = new QComboBox;
    cb->setEditable(true);
    cb->setInsertPolicy(QComboBox::NoInsert);
    QString cur = view->ts.value(key);
    for (const Build::Preset& p : Build::presets(group)) cb->addItem(p.label, p.name);
    if (group == "alu" || group == "mullion" || group == "transom")
      for (const ProfileDef& p : model.profiles) cb->addItem("หน้าตัดของฉัน: " + p.name, "USER:" + p.name);
    int i = cb->findData(cur);
    if (i < 0) {
      cb->addItem(cur, cur);
      i = cb->count() - 1;
    }
    cb->setCurrentIndex(i);
    cb->setToolTip("เลือกจากคลัง หรือพิมพ์เอง เช่น H 200x100x5.5x8 · BOX 100x100x3.2 · RECT 300x600 · PIPE 114.3x4.5 · "
                   "C 150x50x20x3.2 · L 65x65x6 · ALU 44.5x101.6x1.6");
    auto apply = [this, key, cb, changed] {
      QString v = cb->currentData().toString();
      if (cb->currentText() != cb->itemText(cb->currentIndex()) || v.isEmpty()) v = cb->currentText().trimmed();
      if (v.isEmpty()) return;
      QVector<SkShape> loops;
      QRectF box;
      QString err;
      Feature probe;
      if (!Build::section(v, model, &probe, loops, box, &err)) {
        toast(err.isEmpty() ? "อ่านขนาดหน้าตัดไม่ได้" : err, true);
        return;
      }
      view->ts[key] = v;
      changed();
    };
    connect(cb, &QComboBox::activated, this, apply);
    connect(cb->lineEdit(), &QLineEdit::editingFinished, this, apply);
    form->addRow(label, cb);
  };
  const QString mm = " มม.";
  switch (t) {
    case Tool::Move:
    case Tool::Copy: {
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>1. คลิกชิ้นงาน (หรือเลือกไว้ก่อน)<br>2. คลิกจุดจับ เช่น มุม กึ่งกลาง ศูนย์กลาง<br>3. คลิกจุดวาง "
                             "หรือพิมพ์ระยะแล้ว Enter<br><br><b>ล็อคแกน</b> กดลูกศร → แกนแดง X · ← แกนเขียว Y · ↑ แกนน้ำเงิน Z · ↓ ปลดล็อค · "
                             "หรือกด Shift ค้างเพื่อล็อคแนวที่ขึ้นอยู่<br><br><b>พิมพ์</b> 1500 = ระยะตามแนวเมาส์ · 1000,500,0 = ระยะ X,Y,Z · "
                             "r90 = หมุน 90° รอบแกน Z · rx90 = รอบแกน X · ry90 = รอบแกน Y (หมุนรอบจุดจับ)" +
                             QString(t == Tool::Copy ? " · 3000*4 = สำเนา 4 ชิ้น" : "") +
                             QString(t == Tool::Copy ? "<br><br>ชิ้นที่คัดลอกเป็นชิ้นใหม่ของมันเอง แก้ขนาด หน้าตัด ช่องแบ่ง ได้อิสระ"
                                                     : "<br><br>ย้ายแล้วแก้ต่อได้ทุกอย่างตรงที่ใหม่ (คลิกทรานซัม แบ่งช่อง ฯลฯ)"));
      i->setObjectName("muted");
      i->setWordWrap(true);
      if (t == Tool::Move) {
        tcheck("เฉพาะท่อนที่คลิก (แยกออกจากแผง)", "mv.piece");
        propsLay->addLayout(form);
        form = nullptr;
        QLabel* w = new QLabel("ติ๊กไว้ (ค่าเริ่มต้น): คลิกท่อนไหน ย้ายเฉพาะท่อนนั้น (เสา 1 ต้น เหล็กฉาก 1 ตัว แผ่น ACP 1 แผ่น) แยกออกมาเป็นชิ้นของมันเอง · "
                               "ย้ายทั้งแผง/ทั้งชุด: เลือกก่อน (คลิก หรือลากกรอบ หรือคลิกขวา > เลือกทั้งชุด) แล้วกด M · ชิ้นที่รวมกลุ่มไว้ (คลิกขวา > รวมเป็นกลุ่ม) ไปด้วยกัน · "
                               "ถ้าจะเลื่อนเหล็กยึดหรือทรานซัมแต่ยังให้แก้ตามผนัง ใช้ แบ่งช่อง > เหล็กยึด / เลือกทรานซัม ดีกว่า");
        w->setObjectName("muted");
        w->setWordWrap(true);
        propsLay->addWidget(w);
      }
      propsLay->addWidget(i);
      if (t == Tool::Copy) {
        tcheck("คัดลอกแบบตามต้นแบบ (แก้ต้นแบบแล้วสำเนาเปลี่ยนตาม)", "copy.link");
        propsLay->addLayout(form);
        return;
      }
      delete form;
      return;
    }
    case Tool::Measure: {
      QLabel* i = new QLabel(
          "<b>วิธีใช้</b><br>1. คลิกจุดแรก (สแนปมุม กึ่งกลาง ศูนย์กลาง จุดตัด ทั้งชิ้นงานและแปลน)<br>"
          "2. คลิกจุดที่สอง เห็นระยะทันที (บอก X Y Z ที่แถบล่าง)<br>3. เลื่อนเมาส์วางเส้นบอกขนาดแล้วคลิกเก็บ · Esc = ไม่เก็บ<br><br>"
          "<b>พิมพ์</b> หลังจุดแรก = ความยาวตามแนวเมาส์ · หลังจุดที่สอง = ระยะห่างเส้นบอกขนาด<br>"
          "<b>ล็อคแกน</b> ลูกศร → ← ↑ หรือ Shift ค้าง");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      QPushButton* last = new QPushButton(QString("ลบเส้นบอกขนาดล่าสุด"));
      QPushButton* all = new QPushButton(QString("ลบเส้นบอกขนาดทั้งหมด (%1)").arg(model.dims.size()));
      all->setObjectName("danger");
      last->setEnabled(!model.dims.isEmpty());
      all->setEnabled(!model.dims.isEmpty());
      connect(last, &QPushButton::clicked, this, [this] {
        if (model.dims.isEmpty()) return;
        pushUndo();
        model.dims.removeLast();
        view->showDims();
        view->update();
        setTitle();
        QTimer::singleShot(0, this, [this] { fillProps(); });
      });
      connect(all, &QPushButton::clicked, this, [this] {
        if (model.dims.isEmpty()) return;
        pushUndo();
        model.dims.clear();
        view->showDims();
        view->update();
        setTitle();
        QTimer::singleShot(0, this, [this] { fillProps(); });
      });
      propsLay->addWidget(last);
      propsLay->addWidget(all);
      delete form;
      return;
    }
    case Tool::Rotate:
    case Tool::Mirror: {
      QString how = t == Tool::Rotate
                        ? "<b>วิธีใช้</b><br>1. คลิกชิ้นงาน (หรือเลือกไว้ก่อน)<br>2. คลิกจุดหมุน เช่น มุม ศูนย์กลาง<br>3. คลิกจุดเริ่มมุม<br>"
                          "4. หมุนเมาส์ไปมุมที่ต้องการแล้วคลิก ได้ทุกองศา (ใกล้ 15° 30° 45° 90° จะดูดเข้าให้)<br><br>"
                          "<b>พิมพ์</b> 37.5 = หมุน 37.5° · -90 = หมุนตามเข็ม · 45*8 = หมุนคัดลอก 8 ชิ้นทีละ 45°<br><br>"
                          "<b>หมุนตามเส้นแคด</b> ดูรูปตัด / รูปด้านที่มีเส้นแคด · คลิกจุดหมุนที่ปลายเส้น · คลิกจุดเริ่มมุมบนขอบชิ้นงาน · "
                          "แล้วคลิกบนเส้นแคดเส้นไหนก็ได้ ชิ้นงานจะหมุนไปทับเส้นนั้นพอดี (ได้มุมจริงของเส้น ไม่ปัดเศษ)<br>"
                          "<b>แกนหมุน</b> เลือกด้านบน (หรือลูกศร → X · ← Y · ↑ Z) · ตั้งฉากกับหน้า = คลิกหน้าของชิ้นงานตรงจุดหมุน · "
                          "ตาม 2 จุด = คลิกจุดแรกและจุดที่สองของแกน (เช่น ตามขอบชิ้นงาน) ได้ทุกทิศ<br><b>Ctrl</b> = เก็บชิ้นเดิมไว้ (คัดลอก)"
                        : "<b>วิธีใช้</b><br>1. คลิกชิ้นงาน (หรือเลือกไว้ก่อน)<br>2. คลิกจุดแรกของเส้นสะท้อน<br>3. คลิกจุดที่สอง "
                          "(สแนปมุม กึ่งกลาง · ลูกศรล็อคแกน)<br><br>เส้นที่ลากบนแปลนจะพลิกซ้าย-ขวาเหมือนในแคด · ในมุมมองหน้า/ข้าง พลิกบน-ล่างได้<br><br>"
                          "<b>พิมพ์</b> มุมของเส้น เช่น 0 = แนว X · 90 = แนว Y<br><b>Ctrl</b> = สลับเก็บ / ไม่เก็บชิ้นเดิม";
      if (t == Tool::Rotate) {
        // the axis the part turns about: any of the three, square to a face, or along two points
        QComboBox* ax = new QComboBox;
        ax->addItems({"ตามมุมมอง (แปลน = แกน Z · รูปด้าน / รูปตัด = หมุนในแผ่นที่ดู)", "แกน Z (หมุนบนแปลน)", "แกน X (แดง)", "แกน Y (เขียว)",
                      "ตั้งฉากกับหน้าที่คลิก", "ตามเส้น 2 จุดที่คลิก (ทุกทิศ)"});
        ax->setToolTip("ตามมุมมอง: ดูรูปตัด / รูปด้าน (ปุ่ม หน้า ข้าง หรือโหมด 2D) แล้วหมุน ชิ้นงานจะหมุนในแผ่นที่เห็น ให้ไปตามเส้นแคดได้");
        static const int vals[] = {5, 2, 0, 1, 3, 4};
        const int cur = std::clamp(int(std::lround(view->tp.value("rot.axis", 5))), 0, 5);
        for (int k = 0; k < 6; ++k)
          if (vals[k] == cur) ax->setCurrentIndex(k);
        connect(ax, &QComboBox::activated, this, [this](int k) {
          static const int v[] = {5, 2, 0, 1, 3, 4};
          view->setRotAxis(v[std::clamp(k, 0, 5)]);
          view->setFocus();
        });
        QFormLayout* fl = new QFormLayout;
        fl->addRow("แกนหมุน", ax);
        QCheckBox* pc = new QCheckBox("เฉพาะท่อนที่คลิก (แยกออกจากแผง)");
        pc->setChecked(view->tp.value("mv.piece") > 0.5);
        pc->setToolTip("ผนังกระจก / แผ่น ACP สร้างทั้งแผงเป็นชุดเดียว · ติ๊กแล้วคลิกท่อนที่ต้องการ ท่อนนั้นแยกออกมาแล้วหมุนได้ท่อนเดียว");
        connect(pc, &QCheckBox::toggled, this, [this](bool on) { view->tp["mv.piece"] = on ? 1 : 0; });
        fl->addRow(pc);
        propsLay->addLayout(fl);
      }
      QLabel* i = new QLabel(how + "<br><br>ชิ้นที่สร้างมาด้วยกัน (โครง + กระจก + ขายึด, แผ่นเหล็ก + น็อต) จะไปด้วยกันทั้งชุด · "
                                   "ชิ้นที่คัดลอกเป็นชิ้นใหม่แก้ได้อิสระ (ชิ้นที่สะท้อนยังตามต้นแบบ)");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      if (t == Tool::Mirror) {
        QCheckBox* c = new QCheckBox("ลบชิ้นเดิม (ไม่เก็บไว้)");
        c->setChecked(view->tp.value("mir.del") > 0.5);
        connect(c, &QCheckBox::toggled, this, [this](bool on) {
          view->tp["mir.del"] = on ? 1 : 0;
          view->setTool(Tool::Mirror);
        });
        propsLay->addWidget(c);
      }
      delete form;
      return;
    }
    case Tool::Roof: {
      sub->setText("หลังคาโครงถักเหล็กสำเร็จรูป แป แผ่นหลังคา รางน้ำ");
      tnum("วางบนระดับ +", "roof.z", -1e5, 1e6, 0, mm);
      tchoice("แบบหลังคา", "roof.kind", Build::roofKinds(), {0, 1});
      tnum("องศาลาด", "roof.sl", 2, 60, 1, "°");
      tchoice("แนวสันหลังคา", "roof.dir", {"ตามด้านยาว", "ตามแกน X", "ตามแกน Y"}, {0, 1, 2});
      tnum("หมุนผังหลังคา", "roof.rot", -360, 360, 1, "°");
      tnum("ระยะโครงถัก", "roof.ts", 500, 10000, 0, mm);
      tnum("ช่องโครงถัก (ระยะเสาค้ำ)", "roof.pw", 400, 3000, 0, mm);
      tnum("ความลึกโครงถักที่หัวเสา", "roof.hd", 0, 2000, 0, mm);
      tnum("ระยะแป", "roof.ps", 300, 3000, 0, mm);
      tnum("ชายคา", "roof.oh", 0, 3000, 0, mm);
      tnum("ยื่นหน้าจั่ว", "roof.og", 0, 3000, 0, mm);
      ttext("หน้าตัดคอร์ดโครงถัก", "roof.tc", "เช่น C 100x50x20x2.3 หรือ BOX 50x100x2.3");
      ttext("หน้าตัดเสาค้ำ / ค้ำยัน", "roof.tw", "เช่น C 75x45x15x2.3");
      ttext("หน้าตัดแป", "roof.pu", "เช่น C 100x50x20x2.3 หรือ C 75x45x15x2.3");
      tcheck("ใส่รางน้ำเหล็กที่ชายคา", "roof.gut");
      tnum("รางน้ำกว้าง", "roof.gw", 60, 1000, 0, mm);
      tnum("รางน้ำลึก", "roof.gd", 60, 1000, 0, mm);
      tnum("ระยะโครงรับราง", "roof.bs", 300, 3000, 0, mm);
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>คลิกมุมหนึ่งของหลังคา แล้วคลิกมุมตรงข้าม (จับมุมผนัง / เสา / แปลน CAD ได้) · "
                             "สันหลังคาวิ่งตามด้านยาว · ได้โครงถักทุกตัวตามระยะ แป แผ่นหลังคามีลอน ครอบสัน และรางน้ำบนโครงเหล็กครบชุด<br><br>"
                             "คลิกหลังคาภายหลังเพื่อแก้ทุกค่า · จำนวนชิ้น ความยาวเหล็ก แผ่นหลังคา สกรู ขึ้นในรายการผลิต");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Stair:
      tchoice("แบบ", "st.kind", {"บันไดตรง", "หักฉาก (L) มีชานพัก", "ตัวยู (U) มีชานพัก"}, {0, 1, 2});
      tnum("ความสูงรวม (พื้นถึงพื้น)", "st.H", 300, 20000, 0, mm);
      tnum("กว้าง", "st.w", 500, 5000, 0, mm);
      tnum("ลูกตั้งไม่เกิน", "st.rh", 100, 250, 0, mm);
      tnum("ลูกนอน", "st.g", 150, 450, 0, mm);
      tchoice("เลี้ยว", "st.turn", {"ซ้าย", "ขวา"}, {1, -1});
      tnum("ช่องว่างระหว่างช่วง (ตัวยู)", "st.gap", 0, 3000, 0, mm);
      tchoice("โครงสร้าง", "st.style", {"คอนกรีต ท้องเรียบ", "เหล็ก ลูกนอนลอย"}, {0, 1});
      tnum("ความหนาท้องบันได/ชานพัก", "st.t", 80, 400, 0, mm);
      tchoice("ราวกันตก", "st.par", {"ไม่มี", "ราวเหล็ก", "ผนังราวทึบ (หุ้มคอมโพสิตต่อได้)"}, {0, 1, 2});
      tnum("ราวสูง", "st.hp", 300, 1500, 0, mm);
      tnum("ผนังราวหนา", "st.pt", 50, 300, 0, mm);
      tnum("ตีนบันไดที่ระดับ +", "st.z0", -1e6, 1e6, 0, mm);
      break;
    case Tool::Spiral:
      tnum("ความสูงรวม", "sp.H", 300, 20000, 0, mm);
      tnum("รัศมีบันได", "sp.R", 500, 3000, 0, mm);
      tnum("หมุนรวม", "sp.sweep", 90, 1080, 0, "°");
      tnum("ชานพักบนสุด", "sp.land", 0, 270, 0, "°");
      tnum("ลูกตั้งไม่เกิน", "sp.rh", 120, 250, 0, mm);
      tchoice("ทิศหมุนขึ้น", "sp.turn", {"ทวนเข็มนาฬิกา", "ตามเข็มนาฬิกา"}, {1, -1});
      tnum("รัศมีเสากลาง", "sp.rp", 20, 300, 0, mm);
      tchoice("ราว", "sp.par", {"ไม่มี", "ราวเหล็ก + ราวจับเกลียว"}, {0, 1});
      tnum("ราวสูง", "sp.hp", 300, 1500, 0, mm);
      tnum("หมุนจุดเริ่ม", "sp.rot", -360, 360, 0, "°");
      tnum("ฐานที่ระดับ +", "sp.z0", -1e6, 1e6, 0, mm);
      break;
    case Tool::DoorWin: {
      QVector<double> v;
      for (int i = 0; i < Build::openingKinds().size(); ++i) v.push_back(i);
      tchoice("แบบ", "dw.kind", Build::openingKinds(), v, true);
      const bool door = Build::openingIsDoor(int(view->tp.value("dw.kind")));
      tnum("กว้าง", "dw.w", 300, 8000, 0, mm);
      tnum("สูง", "dw.h", 300, 5000, 0, mm);
      if (!door) tnum("ขอบล่างสูงจากโคนผนัง", "dw.sill", 0, 4000, 0, mm);
      tnum("วงกบ หน้ากว้าง", "dw.fw", 20, 150, 1, mm);
      tnum("วงกบ ลึก", "dw.fd", 30, 300, 1, mm);
      tnum("กระจกหนา", "dw.gl", 3, 30, 0, mm);
      tchoice("วงกบอยู่", "dw.pos", {"กลางผนัง", "ชิดผิวนอก", "ชิดผิวใน"}, {0, 1, 2});
      break;
    }
    case Tool::Clad:
      tnum("แผ่นหนา", "clad.t", 1, 50, 1, mm);
      tnum("ห่างจากผิว (โครงเคร่า)", "clad.gap", 0, 300, 0, mm);
      tnum("ร่องรอยต่อ", "clad.jw", 0, 40, 0, mm);
      tnum("แบ่งแผ่นทุก (ตามยาว, 0 = ไม่แบ่ง)", "clad.pw", 0, 6000, 0, mm);
      tnum("แบ่งแผ่นทุก (ตามสูง, 0 = ไม่แบ่ง)", "clad.ph", 0, 6000, 0, mm);
      tcheck("หุ้มด้านบน (ทับหลัง)", "clad.top");
      tcheck("หุ้มใต้ท้อง", "clad.bot");
      break;
    case Tool::Notch:
      tnum("ยาวบาก (ตามยาวชิ้น)", "notch.l", 1, 2000, 0, mm);
      tnum("ลึกบาก", "notch.d", 1, 500, 1, mm);
      tnum("กว้างบาก (0 = เต็มหน้า)", "notch.w", 0, 500, 1, mm);
      tcheck("บากทั้งสองปลาย", "notch.both");
      break;
    case Tool::Drill:
      tnum("รูโต Ø", "drill.d", 1, 100, 1, mm);
      tchoice("วิธีเจาะ", "drill.mode", {"เรียงตามยาว", "รูเดียวตรงจุดคลิก"}, {0, 1}, true);
      if (view->tp.value("drill.mode") < 0.5) {
        tnum("รูแรกห่างปลาย", "drill.e", 0, 2000, 0, mm);
        tnum("ระยะห่างรู", "drill.s", 10, 5000, 0, mm);
      }
      tcheck("รูอยู่กึ่งกลางหน้า", "drill.mid");
      tnum("ลึก (0 = ทะลุทั้งชิ้น)", "drill.depth", 0, 500, 1, mm);
      break;
    case Tool::Wall: {
      auto wnum = [&](const QString& label, double* v, double lo, double hi) {
        QDoubleSpinBox* sb = new QDoubleSpinBox;
        sb->setRange(lo, hi);
        sb->setDecimals(0);
        sb->setValue(*v);
        sb->setSuffix(mm);
        sb->setKeyboardTracking(false);
        connect(sb, &QDoubleSpinBox::valueChanged, this, [v, changed](double x) {
          *v = x;
          changed();
        });
        form->addRow(label, sb);
      };
      wnum("ความหนา", &view->vWallTh, 1, 1e4);
      wnum("ความสูง", &view->vWallH, 1, 1e5);
      tchoice("แนวที่คลิก", "wall.just", {"เซนเตอร์ (กึ่งกลางผนัง)", "ริม · ผนังอยู่ซ้ายของแนว", "ริม · ผนังอยู่ขวาของแนว"}, {0, 1, -1});
      QLabel* i = new QLabel("คลิกจุดต่อกันเป็นแนวผนัง กด Enter หรือดับเบิลคลิกเพื่อจบ · เส้นฟ้าบอกผิวผนังทั้งสองด้านก่อนวาง · "
                             "เลือก <b>ริม</b> เมื่อคลิกตามผิวผนังในแปลน (ผิวที่คลิกจะตรงเส้นพอดี ไม่ว่าผนังหนาเท่าไร)");
      i->setWordWrap(true);
      i->setObjectName("muted");
      propsLay->addLayout(form);
      form = nullptr;
      propsLay->addWidget(i);
      break;
    }
    case Tool::Column:
      tsec("หน้าตัด", "col.sec", "concrete");
      tnum("ความสูง", "col.h", 10, 1e6, 0, mm);
      tnum("โคนเสาที่ระดับ +", "col.z0", -1e6, 1e6, 0, mm);
      tcheck("คลิกในกรอบบนแปลน = เสาตามรูปในแปลน", "col.auto");
      break;
    case Tool::TieCol:
      tsec("หน้าตัด", "tcol.sec", "concrete");
      tnum("ความสูง", "tcol.h", 10, 1e6, 0, mm);
      tnum("โคนเสาที่ระดับ +", "tcol.z0", -1e6, 1e6, 0, mm);
      tcheck("คลิกในกรอบเล็กบนแปลน = เสาเอ็นตามรูปในแปลน", "tcol.auto");
      break;
    case Tool::SteelCol:
      tsec("หน้าตัด", "scol.sec", "steel");
      tnum("ความสูง", "scol.h", 10, 1e6, 0, mm);
      tnum("โคนเสาที่ระดับ +", "scol.z0", -1e6, 1e6, 0, mm);
      tchoice("หันปีก", "scol.roll", {"ปีกขนานแกน X", "ปีกขนานแกน Y"}, {0, 90}, true);
      tanchor("scol.sec", "scol.av", "scol.ah", true, "scol.roll");
      break;
    case Tool::Beam:
      tsec("หน้าตัด", "beam.sec", "concrete");
      tnum("หลังคานที่ระดับ +", "beam.z", -1e6, 1e6, 0, mm);
      break;
    case Tool::SteelBeam:
      tsec("หน้าตัด", "sbeam.sec", "steel");
      tchoice("สร้าง", "sbeam.kind", {"ท่อนเหล็ก (คาน / ค้ำ)", "โครงถัก Truss (คอร์ดบน-ล่าง + ค้ำซิกแซก)"}, {0, 1}, true);
      if (view->tp.value("sbeam.kind") > 0.5) {
        tsec("คอร์ดบน-ล่าง", "truss.chord", "steel");
        tsec("ค้ำ (web)", "truss.web", "steel");
        tnum("ความลึกโครงถัก (ศูนย์ถึงศูนย์)", "truss.d", 100, 1e4, 0, mm);
        tnum("ระยะช่อง (panel)", "truss.p", 100, 1e4, 0, mm);
        tchoice("แบบค้ำ", "truss.web", {"ซิกแซก (Warren)", "ซิกแซก + ตั้ง", "Pratt", "Howe", "ตั้งอย่างเดียว (Vierendeel)"}, {0, 1, 2, 3, 4});
        tchoice("ปลายโครงถัก", "truss.end", {"มีเสาตั้งปิดปลาย", "ไม่มี"}, {1, 0});
        tchoice("เส้นที่คลิก / วาด", "truss.down", {"คอร์ดล่าง (โครงอยู่เหนือเส้น)", "คอร์ดบน (โครงอยู่ใต้เส้น)"}, {0, 1});
      }
      tchoice("วาดโดย", "sbeam.cad", {"คลิกจุดต้น-ปลาย", "คลิกเส้น CAD ให้วิ่งตามเส้น"}, {0, 1}, true);
      if (view->tp.value("sbeam.cad") > 0.5) {
        tchoice("ตามเส้น", "sbeam.chain", {"ทั้งแนวที่ต่อกัน (ผ่านมุม)", "เฉพาะเส้นที่คลิก"}, {1, 0});
        if (view->tp.value("sbeam.kind") < 0.5)
          tcheck("เส้นบนรูปตัด/รูปด้าน = กึ่งกลางหน้าตัดเสมอ", "sbeam.cadmid");
      }
      tnum("ระดับเส้นที่วาด (จาก ±0.00)", "sbeam.z", -1e6, 1e6, 0, mm);
      if (view->tp.value("sbeam.kind") < 0.5) tanchor("sbeam.sec", "sbeam.av", "sbeam.ah", false, "");
      break;
    case Tool::Plate:
      tnum("กว้าง", "plate.w", 10, 1e5, 0, mm);
      tnum("ยาว", "plate.h", 10, 1e5, 0, mm);
      tnum("หนา", "plate.t", 1, 500, 1, mm);
      tnum("น็อตแนวกว้าง", "plate.nx", 0, 20, 0, " ตัว");
      tnum("น็อตแนวยาว", "plate.ny", 0, 20, 0, " ตัว");
      tnum("ระยะรูจากขอบ", "plate.e", 5, 1e4, 0, mm);
      tnum("น็อต Ø (M)", "plate.bd", 4, 64, 0, mm);
      tnum("ความยาวน็อต", "plate.bl", 10, 3000, 0, mm);
      tnum("หมุนแผ่น", "plate.rot", -360, 360, 1, "°");
      tcheck("ใส่น็อต แหวน และหัวน็อต", "plate.bolts");
      tcheck("วางกลางหน้าที่คลิกให้อัตโนมัติ", "plate.center");
      break;
    case Tool::Weld: {
      QLabel* i = new QLabel("คลิก <b>ชิ้นหลัก</b> (เช่น เสา) ก่อน แล้วคลิก <b>ชิ้นที่จะตัด</b> (เช่น คานที่ยื่นเข้าไปในเสา) "
                             "ระบบตัดส่วนที่ทะลุออกให้ชนพอดีผิวและเชื่อมติด · แก้ทีหลังได้โดยคลิกชิ้นงานนั้น");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      delete form;
      return;
    }
    case Tool::Slab:
      tnum("ความหนาพื้น", "slab.t", 10, 5000, 0, mm);
      tnum("ผิวบนพื้นที่ระดับ +", "slab.z", -1e6, 1e6, 0, mm);
      tnum("คานขอบ กว้าง (0 = ไม่มี)", "slab.bw", 0, 5000, 0, mm);
      tnum("คานขอบ ลึกจากผิวบน", "slab.bd", 0, 5000, 0, mm);
      tcheck("คลิกในกรอบบนแปลน = พื้นทั้งกรอบ", "slab.auto");
      break;
    case Tool::Drop:
      tnum("ระยะดรอป", "drop.d", 1, 5000, 0, mm);
      tcheck("คลิกในกรอบบนแปลน = ดรอปทั้งกรอบ", "drop.auto");
      break;
    case Tool::AluProfile: {
      tsec("หน้าตัด", "alu.sec", "alu");
      tchoice("วาง", "alu.dir", {"เรียงตามแนวที่คลิก", "เสาตั้ง ณ จุดที่คลิก"}, {0, 1}, true);
      if (view->tp.value("alu.dir") > 0.5) tnum("ความสูงเสา", "alu.h", 10, 1e5, 0, mm);
      tnum("ที่ระดับ +", "alu.z", -1e6, 1e6, 0, mm);
      tchoice("หมุนหน้าตัด", "alu.roll", {"0°", "90°", "180°", "270°"}, {0, 90, 180, 270}, true);
      tanchor("alu.sec", "alu.anchor", "alu.ah", view->tp.value("alu.dir") > 0.5, "alu.roll");
      propsLay->addLayout(form);
      form = nullptr;
      QHBoxLayout* row = new QHBoxLayout;
      QPushButton* a = new QPushButton("หน้าตัดจากภาพร่าง");
      QPushButton* b = new QPushButton("หน้าตัดจาก DXF…");
      a->setToolTip("วาดรูปหน้าตัด (สี่เหลี่ยม วงกลม เส้น รวมรูด้านใน) ก่อน แล้วกดเพื่อเก็บเป็นหน้าตัดของฉัน");
      connect(a, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { addProfileFrom(false); }); });
      connect(b, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { addProfileFrom(true); }); });
      row->addWidget(a);
      row->addWidget(b);
      propsLay->addLayout(row);
      break;
    }
    case Tool::Curtain: {
      bool unit = view->tp.value("cw.sys") > 0.5;
      tchoice("ระบบ", "cw.sys", {"สติ๊ก (ประกอบหน้างาน + เหล็กฉาก)", "ยูนิไทซ์ (ยูนิตสำเร็จ + ขอเกี่ยว)"}, {0, 1}, true);
      if (!unit)
        tchoice("ชนิดผนังสติ๊ก", "cw.sty", {"4-sided (ทรานซัมบากจมูกชนจมูกเสา)", "stick cover (เพรสเชอร์เพลท + ฝาครอบ)"}, {0, 1});
      tnum("ความสูงรวม", "cw.h", 300, 1e6, 0, mm);
      tchoice("แบ่งช่อง", "cw.lay", {"หารเท่ากัน", "ตามระยะเสา · vary ซ้าย-ขวา", "ตามระยะเสา · vary ซ้าย", "ตามระยะเสา · vary ขวา"}, {0, 1, 2, 3}, true);
      tnum("ระยะเสา (มัลเลียน)", "cw.sp", 200, 1e5, 0, mm);
      tnum("จำนวนช่อง (0 = ตามระยะเสา)", "cw.nb", 0, 500, 0, " ช่อง");
      tnum("ช่องซ้ายสุดกว้าง (0 = ไม่กำหนด)", "cw.first", 0, 1e5, 0, mm);
      tnum("ช่องขวาสุดกว้าง (0 = ไม่กำหนด)", "cw.last", 0, 1e5, 0, mm);
      tnum("ความสูงชั้น (จุดยึด)", "cw.fh", 500, 1e5, 0, mm);
      ttext("ทรานซัมที่ระดับ", "cw.tr", "ระดับทรานซัมนับจากล่างของแต่ละชั้น เช่น 1200 หรือ 900, 2400");
      tnum("กระจกหนา", "cw.gt", 3, 100, 1, mm);
      tnum(unit ? "ระยะยึดจากขอบพื้น" : "ระยะเสาถึงขอบพื้น", "cw.gs", 0, 2000, 0, mm);
      tchoice("ด้านในอาคาร", "cw.side", {"ซ้ายของแนวที่คลิก", "ขวาของแนวที่คลิก"}, {1, -1});
      tcheck(unit ? "ใส่ขายึด / ขอเกี่ยว" : "ใส่เหล็กฉากยึด + น็อต", "cw.br");
      tsec("มัลเลียน", unit ? "cw.mu" : "cw.ms", "mullion");
      tchoice("หมุนหน้าตัดมัลเลียน", "cw.mrot", {"0°", "90°", "180°", "270°"}, {0, 90, 180, 270});
      tcheck("กลับด้านมัลเลียน (ซ้าย ↔ ขวา)", "cw.mflip");
      tsec("ทรานซัม", "cw.t", "transom");
      tchoice("หมุนหน้าตัดทรานซัม", "cw.trot", {"0°", "90°", "180°", "270°"}, {0, 90, 180, 270});
      tcheck("กลับด้านทรานซัม (บน ↔ ล่าง)", "cw.tflip");
      if (!unit)
        tchoice("บากปลายทรานซัมบน-ล่าง", "cw.en", {"ไม่บาก", "บากทั้งบนและล่าง", "บากเฉพาะทรานซัมล่าง", "บากเฉพาะทรานซัมบน"}, {0, 1, 2, 3});
      tchoice("มุมของแนว (เมื่อคลิกหักมุม)", "cw.corner", Build::cornerKinds(), {0, 1, 2}, true);
      tnum("ที่ระดับ +", "cw.z", -1e6, 1e6, 0, mm);
      break;
    }
    case Tool::Glass:
      tnum("ความหนา", "glass.t", 3, 100, 1, mm);
      tnum("ความสูง", "glass.h", 10, 1e5, 0, mm);
      tnum("ขอบล่างที่ระดับ +", "glass.z", -1e6, 1e6, 0, mm);
      break;
    case Tool::Cut: {
      sub->setText("ตัดช่องเปิด / เจาะรู ผนัง อลูมิเนียม แผ่น ACP แผ่นชีท และชิ้นงานทุกแบบ");
      const bool line = std::lround(view->tp.value("cut.kind")) == 2;
      tchoice("แบบตัด", "cut.kind", {"ช่องสี่เหลี่ยม", "รูกลม", "ตัดแนวเส้น ทุกองศา (ตัดทิ้งด้านหนึ่ง)"}, {0, 1, 2}, true);
      if (line) {
        tchoice("แนวตัด", "cut.axis", {"ตามเส้นที่คลิก 2 จุด (ทุกมุม)", "ตั้งฉากแนวชิ้นงาน (ตัดหัว / ท้าย)", "ตั้งฉากแกน X", "ตั้งฉากแกน Y", "ตั้งฉากแกน Z (ตัดระดับ)"},
                {0, 1, 2, 3, 4}, true);
        if (std::lround(view->tp.value("cut.axis")) > 0) {
          tcheck("ตัดตรงที่เมาส์ชี้ (ไม่ใช้ระยะ)", "cut.free");
          if (view->tp.value("cut.free") < 0.5) {
            tnum("ระยะจากขอบ", "cut.off", 0, 1e6, 1, mm);
            tchoice("วัดจากขอบ", "cut.from", {"ขอบที่ใกล้เมาส์", "ขอบต้น (น้อย)", "ขอบปลาย (มาก)"}, {0, 1, 2});
            tchoice("ตัดทิ้ง", "cut.drop", {"ส่วนที่อยู่ฝั่งขอบ", "อีกฝั่ง (เหลือส่วนฝั่งขอบไว้)"}, {0, 1});
            if (!view->tp.contains("cut.off")) view->tp["cut.off"] = 50;
          }
        }
        tnum("เอียงใบตัด (0 = ตั้งฉากกับหน้า, 45 = ตัดเฉียงชนมุม)", "cut.bevel", -89, 89, 1, "°");
      } else {
        tnum("หมุนช่อง", "cut.ang", -360, 360, 1, "°");
        tnum("ความลึก (0 = ทะลุ)", "cut.depth", 0, 1e6, 1, mm);
        tcheck("ทะลุชิ้นอื่นที่ซ้อนอยู่ด้วย (ไม่ต้องเลือก)", "cut.stack");
        tnum("ชั้นห่างกันไม่เกิน", "cut.gap", 0, 5000, 0, mm);
      }
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel(
          line ? "<b>วิธีใช้</b> (ตัดเฉพาะชิ้นที่เลือก)<br>0. เลือกชิ้นที่จะตัด: เลือกไว้ก่อนกดคำสั่ง หรือกดคำสั่งแล้วคลิกชิ้นนั้น (คลิกนี้แค่เลือก)<br>"
                 "1. คลิกจุดแรกบนหน้าของชิ้นที่เลือก (จับจุดได้ มีชิ้นอื่นบังก็ไม่โดน)<br>2. คลิกจุดที่สอง หรือพิมพ์ <b>มุม</b> เช่น 30 แล้ว Enter (ได้ทุกองศา)<br>"
                 "3. เลื่อนเมาส์ไปฝั่งที่จะทิ้ง (เห็นเป็นสีแดง) แล้วคลิก<br><br>"
                 "ใช้ตัดปลายโปรไฟล์อลูมิเนียม/เหล็กเฉียง ตัดมุมผนัง ตัดแผ่น ACP เป็นรูปคางหมู · Ctrl+คลิกเลือกหลายชิ้นไว้ก่อน = ตัดทุกชิ้นที่เลือก<br>"
                 "แผ่น ACP / ชีท: แนวตัดขึ้นในแผ่นคลี่และ DXF ให้ด้วย"
               : "<b>วิธีใช้</b> (ตัดเฉพาะชิ้นที่เลือก)<br>0. เลือกชิ้นที่จะตัด: เลือกไว้ก่อนกดคำสั่ง หรือกดคำสั่งแล้วคลิกชิ้นนั้น (คลิกนี้แค่เลือก)<br>"
                 "1. คลิกหน้าของชิ้นที่เลือก ที่มุมแรกของช่อง (จับจุดมุม กึ่งกลาง เส้นแปลนได้ · มีชิ้นอื่นบังก็ไม่โดน)<br>"
                 "2. คลิกมุมตรงข้าม หรือพิมพ์ <b>กว้าง,สูง</b> เช่น 1200,1500 แล้ว Enter · วงกลมพิมพ์เส้นผ่านศูนย์กลาง<br><br>"
                 "หมุนช่อง = ช่องเอียงได้ทุกองศา · คลิกที่ว่าง = เลือกชิ้นใหม่ · Ctrl+คลิก เลือกหลายชิ้นตัดพร้อมกัน · "
                 "ติ๊ก 'ทะลุชิ้นอื่น' = ทะลุชั้นที่ติดกันด้วย แต่ไม่ไปโดนผนังฝั่งตรงข้าม<br>แผ่น ACP / ชีท: รูขึ้นในแผ่นคลี่และไฟล์ DXF (เลเยอร์ CUT) ให้ด้วย");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Corner: {
      sub->setText("ต่อโปรไฟล์อลูมิเนียม / เหล็กที่มาชนกัน: ตัดหัว ยืด/ตัดให้พอดี ใส่ฉากยึดและสกรู");
      tchoice("แบบต่อมุม", "cor.kind", Alu::cornerKinds(), {0, 1, 2});
      tcheck("ใส่ฉากยึดด้านใน + สกรู", "cor.cleat");
      propsLay->addLayout(form);
      form = nullptr;
      QPushButton* all = new QPushButton("ต่อมุมทุกจุดอัตโนมัติ");
      all->setObjectName("primary");
      all->setToolTip("หาทุกจุดที่โปรไฟล์อลูมิเนียม / เหล็กมาชนกันและยังไม่ได้ต่อ แล้วต่อมุมให้ทั้งหมดในขั้นเดียว (Ctrl+Z ย้อนได้)");
      connect(all, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { autoCorners(); }); });
      propsLay->addWidget(all);
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>1. คลิกชิ้นหลัก (ชิ้นที่วิ่งผ่าน เช่น เสาข้าง)<br>2. คลิกชิ้นที่มาชน (เช่น คานบน)<br><br>"
                             "<b>ตัดมุม 45°</b> ตัดเฉียงทั้งสองชิ้นให้ประกบกันพอดี (มุมอื่นก็ได้ แบ่งครึ่งมุมให้)<br>"
                             "<b>ชนฉาก</b> ตัดตรงชิ้นที่มาชนให้ชนผิวชิ้นหลัก<br><b>บากตามรูป</b> บากปลายตามรูปหน้าตัดชิ้นหลัก (เช่น ท่อกลม)<br><br>"
                             "ชิ้นที่สั้น/ยาวไปจะยืด/ตัดให้พอดีเอง · ความยาวและมุมตัดขึ้นในรายการผลิตและแบบผลิต");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Arm: {
      tsec("ขาเหล็ก", "arm.sec", "steel");
      tnum("ห่างผนัง (ปลายขา)", "arm.gap", 0, 200, 0, mm);
      tnum("ฉากยึด ขาติดผนัง", "arm.a", 20, 500, 0, mm);
      tnum("ฉากยึด ขายึดขาเหล็ก", "arm.b", 20, 500, 0, mm);
      tnum("ฉากยึด หนา", "arm.t", 2, 30, 1, mm);
      tnum("ฉากยึด ยาว", "arm.h", 30, 1000, 0, mm);
      tnum("พุกเข้าผนัง (ตัว)", "arm.na", 0, 10, 0, QString());
      tnum("รูพุก Ø", "arm.da", 4, 40, 1, mm);
      tnum("น็อตยึดขาเหล็ก (ตัว)", "arm.nb", 0, 10, 0, QString());
      tnum("รูน็อต Ø", "arm.db", 4, 40, 1, mm);
      tcheck("ฉากยึดสองข้างของขาเหล็ก", "arm.two");
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>1. คลิกจุดบนโครงเหล็กคอมโพสิต (สแนปปลาย / กึ่งกลาง / จุดตัด ของท่อเหล็ก)<br>"
                             "2. คลิกหน้าผนัง เสา หรือคาน ที่จะยึด<br><br>"
                             "ได้ขาเหล็ก (สีขาว) วิ่งตั้งฉากเข้าผนัง หยุดห่างผนังตามระยะ · ฉากยึดติดผนังข้างขาเหล็ก เจาะรูพุกและรูน็อตให้เลย "
                             "· ขาเหล็กเจาะรูตรงน็อต · พุกและน็อตขึ้นในรายการอุปกรณ์ ฉากยึดขึ้นในรายการผลิตพร้อมตำแหน่งรู · "
                             "เจาะรูเพิ่มที่ขาเหล็กได้ด้วยเครื่องมือ <b>เจาะรู</b> · คลิกขาเหล็กทีหลังเพื่อแก้ขนาด");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::CutAround: {
      tnum("เผื่อระยะรอบชิ้นที่มาชน", "ca.gap", 0, 200, 0, mm);
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>1. คลิกแผ่น / ชิ้นที่จะถูกตัด (Ctrl+คลิก เพิ่มหลายแผ่น)<br>2. คลิกเสา / ชิ้นที่มาชน<br><br>"
                             "ส่วนที่โดนเสาถูกตัดออกจากแผ่นทุกแผ่นที่เลือก เผื่อระยะรอบเสาตามที่ตั้ง · เสาอยู่ที่เดิม · "
                             "แผ่นคลี่และไฟล์ DXF มีรูตามรอยตัด · ย้ายเสาทีหลัง รอยตัดตามไปเอง · ลบรอยตัดได้ที่ประวัติการทำงาน");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Angle: {
      QStringList names;
      QVector<double> idx;
      for (int k = 0; k < Build::angleSizes().size(); ++k) names << Build::angleSizes()[k].name, idx << k;
      tchoice("ขนาด (มอก. / JIS)", "ang.size", names, idx);
      tnum("ความยาวฉาก", "ang.h", 40, 2000, 0, mm);
      tchoice("การยึด", "ang.mode", {"วางบนหน้าพื้น / คาน (หนีบด้านบน)", "ใต้ท้องคาน / พื้น (หนีบด้านล่าง)", "ยึดหน้าตั้งพื้น / คาน"}, {0, 1, 2});
      tchoice("จำนวน", "ang.pair", {"คู่ หนีบสองข้างเสา", "ข้างซ้ายของเสา", "ข้างขวาของเสา"}, {0, -1, 1});
      tnum("ทับเสา (ระยะฉากบนข้างเสา)", "ang.ov", 10, 500, 0, mm);
      tnum("หมุน", "ang.rot", -360, 360, 0, "°");
      tchoice("เจาะรูเสาอลูมิเนียม", "ang.drill", {"เจาะทะลุเสา ใส่น็อตยึด", "ไม่เจาะ"}, {1, 0});
      tchoice("ขนาดรูที่เสา", "ang.mdd", {"Ø9 (M8)", "Ø11 (M10)", "Ø13 (M12)", "Ø14 (M12)", "Ø16 (M14)", "Ø18 (M16)", "Ø22 (M20)"}, {9, 11, 13, 14, 16, 18, 22});
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>คลิกที่เสา (มัลเลียน) ใกล้ระดับพื้นหรือคาน · โปรแกรมหาพื้น/คานที่อยู่หลังเสาให้ "
                             "แล้ววางฉากชิดผิวนั้น ยาวพอวางบนพื้น 80 มม. · ขาบนพื้นเป็นสลอตปรับเข้า-ออก ขาข้างเสาเป็นรูน็อตทะลุเสา<br><br>"
                             "คลิกเหล็กฉากที่วางแล้ว: เลื่อนขึ้น-ลง เข้า-ออก หมุน เปลี่ยนขนาด รูน็อต · "
                             "<b>ทำซ้ำไปทุกเสาชนิดเดียวกัน ระดับเดียวกัน</b> ได้ในคลิกเดียว · ออกในรายการผลิตและแบบผลิตเป็นชิ้นเหล็กฉาก");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Reinf: {
      tchoice("ชนิดเหล็กเสริม", "rf.kind", {"กล่องเหล็กเต็มช่อง", "เหล็กแบน (ตั้งตามด้านยาวของช่อง)", "กำหนดหน้าตัดเอง"}, {0, 1, 2}, true);
      const int rk = int(std::lround(view->tp.value("rf.kind")));
      tnum("ระยะเผื่อรอบตัว", "rf.clr", 0, 50, 1, mm);
      if (rk == 1) tnum("ความหนาเหล็กแบน", "rf.ft", 2, 50, 1, mm);
      if (rk == 2) ttext("หน้าตัด", "rf.spec", "เช่น BOX 40x80x3.2 · FLAT 10x80 · C 75x40x15x2.3 · RECT 30x60");
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>คลิกมัลเลียนหรือทรานซัมของผนังกระจก (ช่องไหนก็ได้) หรือโปรไฟล์อลูมิเนียมที่กลวง · "
                             "โปรแกรมหาช่องกลวงที่ใหญ่ที่สุดแล้วใส่เหล็กให้อยู่ในช่องพอดี · หลังวาง คลิกเหล็กเสริมเพื่อเปลี่ยนหน้าตัด "
                             "เลื่อนตำแหน่งในหน้าตัด ตั้งระยะเริ่มและความยาว · ตรวจให้ว่าอยู่ในช่องหรือชนผนังโปรไฟล์ · ออกในรายการผลิตเป็นชิ้นเหล็ก");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Stretch: {
      tcheck("ปัดความยาวเป็นมม. เต็ม", "stretch.round");
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>1. ลากใกล้ปลายที่ต้องการแล้วปล่อย หรือคลิกเลือกปลายก่อนพิมพ์<br>"
                             "2. เลื่อนเมาส์ไปตามแนวชิ้น แล้วคลิก (สแนปกับมุม ขอบ หน้าของชิ้นอื่นได้ เช่น ยืดคานไปชนเสา)<br>"
                             "หรือพิมพ์ <b>2400</b> = ยาวใหม่ · <b>+200</b> = ยืดอีก · <b>-150</b> = หดลง แล้ว Enter<br><br>"
                             "ใช้ได้กับโปรไฟล์อลูมิเนียม เหล็กรูปพรรณ เสา คาน (ทั้งชิ้นที่ย้ายหรือคัดลอกมา) · "
                             "มุมที่ต่อไว้ ระยะในรายการตัด และแบบผลิตเปลี่ยนตามให้เอง");
      i->setWordWrap(true);
      i->setObjectName("muted");
      propsLay->addWidget(i);
      break;
    }
    case Tool::Section: {
      sub->setText("ตัดผ่าดูข้างใน ตรงไหนก็ได้ · งานจริงไม่ถูกตัด แค่ซ่อนส่วนหน้าแนวตัด");
      if (form) {
        propsLay->addLayout(form);
        form = nullptr;
      }
      QHBoxLayout* row = new QHBoxLayout;
      QPushButton* flip = new QPushButton("กลับด้าน");
      flip->setToolTip("ดูอีกฝั่งของแนวตัด");
      connect(flip, &QPushButton::clicked, this, [this] { view->flipSection(); });
      QPushButton* off = new QPushButton("ปิดการตัด");
      connect(off, &QPushButton::clicked, this, [this] {
        view->setSectionCut(0, 0.5);
        emit view->sectionChanged(0, 50);
      });
      row->addWidget(flip);
      row->addWidget(off);
      propsLay->addLayout(row);
      QHBoxLayout* lv = new QHBoxLayout;
      for (int z : {1200, 3000 + 1200, 6000 + 1200}) {
        QPushButton* b = new QPushButton(QString("ตัดนอน +%1").arg(z));
        b->setToolTip("ตัดนอนที่ระดับนี้ (ดูแบบแปลนชั้นนั้น)");
        connect(b, &QPushButton::clicked, this, [this, z] { view->setCustomSection(gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, -1)), false); });
        lv->addWidget(b);
      }
      propsLay->addLayout(lv);
      QLabel* i = new QLabel("<b>วิธีใช้</b><br>"
                             "<b>ตัดจากหน้า</b> คลิกหน้าผนัง/พื้น/เสา แล้วเลื่อนเมาส์เข้าไปในชิ้นงานแล้วคลิก (หรือพิมพ์ระยะลึก เช่น 500)<br>"
                             "<b>ตัดตามเส้น</b> คลิก 2 จุดบนพื้นหรือแปลน ได้รูปตัดตั้งตามเส้นนั้น (สแนปกับแปลนได้)<br>"
                             "<b>ตัดนอน</b> พิมพ์ความสูง เช่น 1200 แล้ว Enter ได้แปลนที่ระดับนั้น<br><br>"
                             "จะเห็นฝั่งที่อยู่ไกลตาเสมอ · กด 'กลับด้าน' ดูอีกฝั่ง · เลื่อนแนวตัดต่อได้ที่แถบล่าง (ตัดตามที่คลิก + แถบเลื่อน) · "
                             "การตัดยังอยู่หลังเปลี่ยนเครื่องมือ จนกด 'ปิดการตัด'");
      i->setWordWrap(true);
      i->setObjectName("muted");
      propsLay->addWidget(i);
      break;
    }
    case Tool::Divide: {
      sub->setText("แบ่งกรอบประตูหน้าต่าง / ผนังกระจก เป็นช่อง");
      tchoice("คลิกแล้ว", "div.mode",
              {"เพิ่มเสากลาง (แบ่งแนวตั้ง)", "เพิ่มคานกลาง / ทรานซัม", "เปลี่ยนชนิดช่อง", "ลบเส้นแบ่ง / ทรานซัม", "ลากทรานซัม 2 จุด (ผนังกระจก)",
               "เลือกทรานซัม เปลี่ยนโปรไฟล์ / ระดับ (ผนังกระจก)", "เหล็กยึด: เลือกและปรับตำแหน่ง (ผนังกระจก)"},
              {0, 1, 2, 3, 4, 5, 6}, true);
      const int dm = int(std::lround(view->tp.value("div.mode")));
      const Feature* bwf = dm == 6 && view->cwSelF ? model.feat(view->cwSelF) : nullptr;
      if (bwf && view->cwBrkK >= 0) {
        // the picked bracket: its two angles, moved up / down, this level or every level of the line
        const Build::CwLayout c = Build::curtainLayout(*bwf, model);
        const QVector<Build::CwLayout::Brk> bs = c.bracketsAt(view->cwSelSide, view->cwBrkK);
        if (view->cwBrkLv >= 0 && view->cwBrkLv < bs.size()) {
          const Build::CwLayout::Brk b = bs[view->cwBrkLv];
          const int fid = bwf->id, sd = view->cwSelSide, k = view->cwBrkK, lv = view->cwBrkLv;
          Build::CwLayout::BrkSet cur;
          cur.side = sd, cur.k = k, cur.lv = lv;
          for (const Build::CwLayout::BrkSet& o : c.brkSets)
            if (o.side == sd && o.k == k && o.lv == lv) cur = o;
          const bool post = c.corner == 2 && k == 0 && c.sides[sd].c0;
          QLabel* hd = new QLabel(QString(b.lying ? "<b>เหล็กยึดที่เลือก</b> ด้าน %1 %2 ระดับที่ %3 · ท่านอน วางบนพื้นที่ %4%5"
                                                  : "<b>เหล็กยึดที่เลือก</b> ด้าน %1 %2 ระดับที่ %3 · ล่างเหล็กที่ %4%5")
                                      .arg(sd + 1).arg(post ? QString("เสามุม") : QString("เสาเส้นที่ %1").arg(k + 1)).arg(lv + 1)
                                      .arg(Build::levelText((b.lying ? b.zf : b.z0) + Build::curtainBase(*bwf))).arg(b.moved ? QString(" (หลบทรานซัม)") : QString()));
          hd->setWordWrap(true);
          form->addRow(hd);
          QCheckBox* lc = new QCheckBox(post ? (b.lying ? "ฉากฝั่งด้านก่อนมุม" : "เพลทฝั่งด้านก่อนมุม") : "ฉากฝั่งซ้าย (ก่อนเสา)");
          QCheckBox* rc = new QCheckBox(post ? (b.lying ? "ฉากฝั่งด้านหลังมุม" : "เพลทฝั่งด้านหลังมุม") : "ฉากฝั่งขวา (หลังเสา)");
          if (b.miss || b.hitsTr) {
            QLabel* wn = new QLabel(b.miss ? "⚠ ขาหนีบไม่ถึงเสา (น็อตไม่ทะลุเสา) · เลื่อนออกหาเสา (+) หรือยืดขาหนีบ"
                                           : "⚠ เหล็กฉากชนทรานซัมที่ระดับนี้ · เลื่อนเข้า (−) ให้พ้นทรานซัม หรือเปลี่ยนเป็นท่าตั้ง");
            wn->setWordWrap(true);
            wn->setStyleSheet("color:#c0392b;");
            form->addRow(wn);
          }
          lc->setChecked(b.left);
          rc->setChecked(b.right);
          form->addRow(lc);
          form->addRow(rc);
          QDoubleSpinBox* dz = new QDoubleSpinBox;
          dz->setRange(-5000, 5000);
          dz->setDecimals(0);
          dz->setSuffix(mm);
          dz->setValue(cur.dz);
          dz->setToolTip("เลื่อนเหล็กยึดขึ้น (+) / ลง (−) จากที่โปรแกรมวางให้");
          form->addRow("เลื่อนขึ้น / ลง", dz);
          {
            // its level typed at the steel's middle (from ±0.00): the same as moving it up / down
            const double base = Build::curtainBase(*bwf), mid = (b.zMin + b.zMax) / 2 + base, dz0 = cur.dz;
            QDoubleSpinBox* cz = new QDoubleSpinBox;
            cz->setRange(-100000, 100000);
            cz->setDecimals(0);
            cz->setSuffix(mm);
            cz->setValue(mid);
            cz->setToolTip("ระดับกึ่งกลางเหล็กฉาก จาก ±0.00 · พิมพ์แล้วกด ใช้ = ย้ายเหล็กไประดับนั้น");
            form->addRow("ระดับเซนเตอร์เหล็ก", cz);
            connect(cz, &QDoubleSpinBox::valueChanged, this, [dz, mid, dz0](double v) {
              QSignalBlocker q(dz);
              dz->setValue(dz0 + v - mid);
            });
            connect(dz, &QDoubleSpinBox::valueChanged, this, [cz, mid, dz0](double v) {
              QSignalBlocker q(cz);
              cz->setValue(mid + v - dz0);
            });
            QPushButton* mv = new QPushButton("ย้าย: คลิกระดับใหม่บนผนัง");
            mv->setToolTip("กดแล้วคลิกบนผนังตรงระดับที่ต้องการ (กึ่งกลางเหล็กไปที่นั่น ปัดตามระยะปัด) · หรือพิมพ์ระดับด้านบน");
            connect(mv, &QPushButton::clicked, this, [this] {
              view->tp["brk.move"] = 1;
              toast("คลิกบนผนังที่ระดับใหม่ของเหล็กฉาก (กึ่งกลางเหล็ก) · Esc ยกเลิก");
            });
            form->addRow(mv);
          }
          QComboBox* pz = new QComboBox;
          pz->addItems({QString("ตามผนัง (%1)").arg(c.bpose ? "นอน" : "ตั้ง"), "ตั้ง · แนบหน้าคาน", "นอน · วางบนพื้น"});
          pz->setCurrentIndex(cur.pose + 1);
          pz->setToolTip(post ? "เสามุม: ท่าตั้ง = เพลทพับแนบหน้าคานสองฝั่ง · ท่านอน = เหล็กฉาก 90° วางบนพื้นสองข้างเสามุม หนีบด้วยน็อตทะลุ"
                              : "หมุนเหล็กฉากตัวนี้เป็นท่าตั้ง (แนบหน้าคาน) หรือท่านอน (วางบนพื้น ขาตั้งหนีบข้างเสา)");
          form->addRow("ท่าเหล็กฉาก", pz);
          QDoubleSpinBox* dy = new QDoubleSpinBox;
          dy->setRange(-2000, 2000);
          dy->setDecimals(1);
          dy->setSuffix(mm);
          dy->setValue(cur.dy);
          dy->setEnabled(b.lying || !post);
          dy->setToolTip("เลื่อนเข้า-ออก จากที่โปรแกรมวางให้ (รวมกับค่าทั้งผนัง) · + ออกหาเสา/กระจก · − เข้าในอาคาร\n"
                         "ท่านอน: เลื่อนทั้งตัวบนพื้น · ท่าตั้ง: ยืด/หดขาหนีบ (ขาแนบหน้าคานอยู่ที่เดิม) · น็อตทะลุเลื่อนตามรูสลอต");
          form->addRow(b.lying ? "เลื่อนเข้า-ออก (+ ออกหาเสา)" : "ชดเชยขาหนีบ (ยืด/หด)", dy);
          QDoubleSpinBox* slide = new QDoubleSpinBox;
          slide->setDecimals(1);
          slide->setRange(-2000, 2000);
          slide->setSuffix(mm);
          slide->setValue(cur.slide);
          slide->setToolTip("เลื่อนฉากตั้งพร้อมพุกและน็อต · + ออกหากระจก · − เข้าอาคาร");
          form->addRow("เลื่อนทั้งตัว · ท่าตั้ง", slide);
          slide->setEnabled(!b.lying);
          connect(pz, &QComboBox::currentIndexChanged, slide, [slide, lying = b.lying](int pose) {
            slide->setEnabled(pose == 0 ? !lying : pose == 1);
          });
          if (!b.lying && std::abs(b.slide) > 0.01) {
            auto warning = new QLabel(QString("เลื่อนรวม %1 มม. · ตรวจระยะพุกและหน้าแนบคานก่อนผลิต").arg(b.slide));
            warning->setWordWrap(true);
            form->addRow(warning);
          }
          QComboBox* dc = new QComboBox;
          dc->addItems({"อัตโนมัติ", "ขาลง · ห้อยใต้ระดับพื้น / ใต้คาน", "ขาขึ้น · ตั้งเหนือระดับพื้น / วางบนพื้น"});
          dc->setCurrentIndex(cur.dir + 1);
          dc->setToolTip("ทิศทางเหล็กฉาก · ท่าตั้ง: ห้อยลงจากระดับพื้น (ปกติ) หรือตั้งขึ้นเหนือระดับ · ท่านอน: วางบนพื้นขาตั้งชี้ขึ้น หรือห้อยใต้พื้นขาชี้ลง");
          form->addRow("ทิศทาง", dc);
          // its own size and bolts (shown as it is now)
          auto spin = [&](double v, double lo, double hi, const QString& suf, int dec = 0) {
            QDoubleSpinBox* x = new QDoubleSpinBox;
            x->setRange(lo, hi);
            x->setDecimals(dec);
            x->setSuffix(suf);
            x->setValue(v);
            return x;
          };
          QDoubleSpinBox* sa = spin(b.ba, 30, 500, mm);
          QDoubleSpinBox* sb = spin(b.bb, 30, 1000, mm);
          QDoubleSpinBox* st = spin(b.bt, 2, 40, mm, 1);
          QDoubleSpinBox* sh = spin(b.bh, 40, 1000, mm);
          QDoubleSpinBox* na = spin(b.na, 1, 6, " ตัว");
          QDoubleSpinBox* nt = spin(b.nt, 1, 4, " ตัว");
          sa->setToolTip("ขาที่ยึดกับคอนกรีต (แนบหน้าคาน / วางบนพื้น)");
          sb->setToolTip("ขาที่หนีบข้างเสา (มัลเลียน)");
          form->addRow(b.lying ? "ขาวางบนพื้น (กว้าง)" : "ขาแนบหน้าคาน", sa);
          form->addRow(b.lying ? "ขาตั้งหนีบเสา (สูง)" : "ขาหนีบเสา", sb);
          form->addRow("หนา", st);
          QDoubleSpinBox* sl = spin(b.lying ? b.yB - b.yF : c.bly, 40, 3000, mm);
          sl->setToolTip("ความยาวเหล็กฉากท่านอน (ทั้งตัว ตั้งแต่ปลายที่หนีบเสาถึงปลายบนพื้น)");
          if (!b.lying) {
            form->addRow("ยาว (สูง)", sh);
            sl->deleteLater();
          } else {
            sh->deleteLater();
            form->addRow("ยาว (วางบนพื้น)", sl);
          }
          form->addRow("พุกยึดปูน ต่อเหล็กฉาก", na);
          form->addRow("น็อตทะลุเสา", nt);
          QComboBox* sc = new QComboBox;
          static const char* rows[] = {"แถวล่าง", "แถวกลาง", "แถวบน", "แถวที่เพิ่ม"};
          sc->addItems({"เฉพาะตัวนี้", "ทุกระดับของเสาเส้นนี้", "ทั้งแถวระดับนี้ (ทุกเสา)",
                        QString("ทุก%1 ทุกเสา").arg(QString::fromUtf8(rows[std::clamp(b.kind, 0, 3)])), "ทั้งผนัง ทุกตัว"});
          sc->setToolTip("ใช้ค่าที่แก้กับตัวนี้ตัวเดียว ทั้งแนวเสา ทั้งแถว หรือทั้งผนัง · ตัวที่แก้ทีละตัวไว้แล้วจะถูกแทนด้วยค่าใหม่ของแถว / ผนัง");
          form->addRow("ใช้กับ", sc);
          QWidget* bw = new QWidget;
          QHBoxLayout* bl = new QHBoxLayout(bw);
          bl->setContentsMargins(0, 0, 0, 0);
          QPushButton* ap = new QPushButton("ใช้");
          ap->setObjectName("primary");
          QPushButton* rs = new QPushButton("คืนค่าเดิม");
          bl->addWidget(ap);
          bl->addWidget(rs);
          form->addRow(bw);
          const Build::CwLayout::Brk b0 = b;
          auto apply = [this, fid, sd, k, lv, lc, rc, dz, sc, pz, dc, sa, sb, st, sh, na, nt, b0, dy, slide, sl](bool reset) {
            Feature* g0 = model.feat(fid);
            if (!g0) return;
            Feature g = *g0;
            const Build::CwLayout c = Build::curtainLayout(g, model);
            const int scope = sc->currentIndex();
            Build::CwLayout::BrkSet n;
            n.side = scope <= 1 ? sd : -1;
            n.k = scope <= 1 ? k : -1;
            n.lv = scope == 0 || scope == 2 ? lv : scope == 3 ? -2 - b0.kind : -1;
            // the changes inside this one give way to it
            auto inside = [&](const Build::CwLayout::BrkSet& e) {
              if (e.specific() <= n.specific()) return false;
              if ((n.side >= 0 && e.side != n.side) || (n.k >= 0 && e.k != n.k)) return false;
              if (n.lv == -1) return true;
              if (n.lv >= 0) return e.lv == n.lv;
              return e.lv == n.lv || (e.lv >= 0 && e.lv < c.brkKind.size() && -2 - c.brkKind[e.lv] == n.lv);
            };
            Build::CwLayout::BrkSet same = n;  // the change already made for this very scope (its fields kept unless changed)
            bool had = false;
            for (const Build::CwLayout::BrkSet& o : c.brkSets)
              if (o.side == n.side && o.k == n.k && o.lv == n.lv) same = o, had = true;
            for (const Build::CwLayout::BrkSet& o : c.brkSets)
              if (inside(o)) {
                Build::CwLayout::BrkSet gone = o;
                gone.left = gone.right = gone.pose = gone.dir = gone.na = gone.nt = -1;
                gone.ba = gone.bb = gone.bt = gone.bh = gone.ly = -1;
                gone.dz = gone.dy = gone.slide = 0;
                Build::curtainSetBracket(g, gone);
              }
            if (!reset) {
              auto pick = [](double now, double was, double kept) { return std::abs(now - was) > 0.05 ? now : kept; };
              n.left = lc->isChecked() != b0.left ? (lc->isChecked() ? 1 : 0) : (had ? same.left : -1);
              n.right = rc->isChecked() != b0.right ? (rc->isChecked() ? 1 : 0) : (had ? same.right : -1);
              n.dz = dz->value();
              n.pose = pz->currentIndex() - 1;
              n.dir = dc->currentIndex() - 1;
              n.ba = pick(sa->value(), b0.ba, had ? same.ba : -1);
              n.bb = pick(sb->value(), b0.bb, had ? same.bb : -1);
              n.bt = pick(st->value(), b0.bt, had ? same.bt : -1);
              n.bh = b0.lying ? (had ? same.bh : -1) : pick(sh->value(), b0.bh, had ? same.bh : -1);
              n.na = int(std::lround(pick(na->value(), b0.na, had ? same.na : -1)));
              n.nt = int(std::lround(pick(nt->value(), b0.nt, had ? same.nt : -1)));
              n.dy = dy->value();
              n.slide = slide->value();
              // its length on the slab: from the slab edge (as the wall's setting) for the length shown
              n.ly = b0.lying && std::abs(sl->value() - (b0.yB - b0.yF)) > 0.5 ? std::max(40.0, sl->value() - (b0.ySlab - (b0.yF + b0.dy)))
                                                                                 : (had ? same.ly : -1);
            } else {
              n.left = n.right = n.pose = n.dir = n.na = n.nt = -1;
              n.ba = n.bb = n.bt = n.bh = n.ly = -1;
              n.dz = n.dy = 0;
            }
            Build::curtainSetBracket(g, n);
            static const char* sn[] = {"", " ทุกระดับของเสานี้", " ทั้งแถว", " ทุกแถวแบบเดียวกัน", " ทั้งผนัง"};
            emit view->editFeature(g, reset ? QString("คืนเหล็กยึดเป็นค่าเดิม%1").arg(QString::fromUtf8(sn[scope]))
                                            : QString("แก้เหล็กยึด%1").arg(QString::fromUtf8(sn[scope])));
          };
          connect(ap, &QPushButton::clicked, this, [apply] { apply(false); });
          connect(rs, &QPushButton::clicked, this, [apply] { apply(true); });
        }
      }
      if (dm == 6 && view->cwSelF && model.feat(view->cwSelF) && !model.feat(view->cwSelF)->s("brk").isEmpty()) {
        const int fid = view->cwSelF;
        QPushButton* all = new QPushButton("คืนเหล็กยึดทั้งผนังเป็นค่าเดิม");
        connect(all, &QPushButton::clicked, this, [this, fid] {
          Feature* g0 = model.feat(fid);
          if (!g0) return;
          Feature g = *g0;
          g.S.remove("brk");
          emit view->editFeature(g, "คืนเหล็กยึดทั้งผนังเป็นค่าเดิม");
        });
        form->addRow(all);
      }
      if (dm == 5 && view->cwSelF && model.feat(view->cwSelF)) transomEditor(view->cwSelF, view->cwSelSide, view->cwSelBay, view->cwSelOrg, form);
      if (dm == 2) {
        tchoice("ชนิดช่อง (กรอบประตูหน้าต่าง)", "div.cell", Alu::cellNames(), {0, 1, 2, 3, 4});
        const QVector<Build::VentFamily> fams = Build::ventFamilies();
        QStringList fn{"ช่องเปิดโล่ง (เอากระจกออก โครงอยู่ครบ)", "ช่องเปิดโล่ง + เอาคานล่างออก (เดินผ่านได้)", "ช่องแสงติดตาย (เอาบาน / ประตูออก)"};
        QVector<double> fv{-1, -2, 0};
        for (int k = 0; k < fams.size(); ++k) fn << fams[k].name + (fams[k].own ? "  · ของฉัน" : ""), fv << k + 1;
        tchoice("ชุดที่ใส่ในผนังกระจก", "div.fam", fn, fv, true);
        const int fi = int(std::lround(view->tp.value("div.fam", 1)));
        familyRows(form, fi >= 1 && fi <= fams.size() ? &fams[fi - 1] : nullptr);
      }
      if (dm == 2 && view->cwSelF && model.feat(view->cwSelF)) ventEditor(view->cwSelF, view->cwSelSide, view->cwSelBay, view->cwSelOrg, form);
      if (dm < 2) tcheck("แบ่งช่องเท่ากันทั้งแถว (ประตูหน้าต่าง)", "div.equal");
      if (dm == 0) {
        tchoice("ผนังกระจก: แบ่งซ้าย-ขวา", "div.vfull",
                {"เฉพาะช่องที่คลิก (เสาย่อยระหว่างทรานซัม)", "ทั้งแนวตั้ง (เพิ่มเสาเต็มความสูง)", "เสายืดหลายช่อง (คลิกช่องแรก แล้วช่องสุดท้าย)"}, {0, 1, 2}, true);
        tchoice("ตำแหน่งเสา", "div.vpos", {"กึ่งกลางช่อง", "ตามที่คลิก (ปัดระยะ)", "ระยะจากเสาซ้ายที่พิมพ์"}, {0, 1, 2}, true);
        if (std::lround(view->tp.value("div.vpos")) == 2) tnum("ห่างจากเสาซ้าย", "div.vx", 50, 20000, 0, " มม.");
        if (!view->tp.contains("div.vx")) view->tp["div.vx"] = 600;
      }
      if (dm == 4) {
        tcheck("ยืดตามเส้นจนสุดผนังทั้งสองข้าง", "div.ext");
        QLabel* h = new QLabel("คลิก 2 จุดบนเส้นแคด (รูปด้าน / รูปตัดที่นำเข้า สแนปปลายเส้น จุดตัด กึ่งกลาง บนเส้น) หรือบนผนัง · "
                               "ทรานซัมเอียงตามเส้นนั้น และวิ่งไปชนเสาเองทุกช่องที่เส้นผ่าน · จุดที่สแนปได้ใช้ค่าจริง ไม่ปัดระดับ");
        h->setObjectName("muted");
        h->setWordWrap(true);
        form->addRow(h);
      }
      if (dm == 1) {
        tchoice("ทรานซัมผนังกระจก", "div.bay", {"ยาวทั้งแนว", "เฉพาะช่องที่คลิก (ทีละตัว)"}, {0, 1});
        tchoice("ระดับที่ใส่", "div.zm", {"ตามจุดที่คลิก", "ตามระดับที่พิมพ์"}, {0, 1}, true);
        if (view->tp.value("div.zm") > 0.5) tnum("ระดับ (อ้างอิง ±0.00)", "div.z", -1e5, 1e6, 0, " มม.");
        tnum("เอียง (ผนังกระจก)", "div.ang", -60, 60, 1, "°");
      }
      if (dm < 2 || dm == 4) tnum("ปัดระยะทุก", "div.snap", 0, 500, 0, mm);
      propsLay->addLayout(form);
      form = nullptr;
      QLabel* i = new QLabel("<b>ประตูหน้าต่าง</b> คลิกบนกรอบหรือกระจกของชุดประตูหน้าต่าง · เห็นเส้นแบ่งตัวอย่างก่อนคลิก · "
                             "แต่ละช่องเป็น ช่องแสงติดตาย บานเลื่อน บานเปิด บานกระทุ้ง หรือบานประตู (แถวล่าง)<br><br>"
                             "<b>ผนังกระจก</b> เพิ่มคานกลาง = คลิกที่ความสูงที่ต้องการ (ทั้งแนว หรือเฉพาะช่อง ใส่มุมเอียงได้) · "
                             "ลากทรานซัม 2 จุด = คลิกต้นและปลาย ได้ทรานซัมเอียงตามเส้น · ลบ = ชี้ที่ทรานซัมแล้วคลิก · "
                             "เลือกทรานซัม = คลิกทรานซัมช่องไหนก็ได้ (คานบน/ล่างด้วย) แล้วเปลี่ยนโปรไฟล์ (เช่น กรอบบานกระทุ้งแทนทรานซัม) และระดับ · "
                             "เหล็กยึด = คลิกฉากเพื่อแก้ระยะ เลือกฝั่งที่ใช้ แล้วกด ใช้ · Ctrl+Z ย้อนได้");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addWidget(i);
      break;
    }
    case Tool::Panel:
    case Tool::Sheet: {
      QString pre = t == Tool::Panel ? "acp." : "sheet.";
      tchoice("วิธีวาง", pre + "mode", {"คลิกผิวด้านใน 4 ด้านของช่อง (คิดระนาบให้)", "คลิก 4 มุมในกรอบ (ได้แผ่นเต็มกรอบ)", "คลิกวางตามขนาด", "วาดหน้าตัดตามเส้นแคด → 3D"}, {3, 1, 0, 2}, true);
      const int mode = int(std::lround(view->tp.value(pre + "mode", 3)));
      tnum("ความหนา", pre + "t", 0.3, 50, 2, mm);
      if (mode == 3) {
        tnum("หน้าแผ่นห่างจากหน้ากระจก (+ ถอยเข้าใน)", pre + "gf", -500, 2000, 1, mm);
        tnum("ระยะห่างจากกรอบ (รอบตัว)", pre + "gap", 0, 500, 1, mm);
        tcheck("พับปีก (ตามค่าปีกด้านล่าง)", pre + "fold4");
        QLabel* i = new QLabel("คลิกที่ผิวด้านในของช่อง 4 ด้าน คลิกตรงไหนของผิวก็ได้: ผิวข้างเสาซ้าย-ขวา ผิวบนทรานซัมล่าง ผิวล่างทรานซัมบน "
                               "(หรือผิวคาน) ลำดับไหนก็ได้ · ได้แผ่นเต็มช่องตามระนาบของช่องเอง ช่องเอียงก็ได้ · "
                               "หน้าแผ่นอยู่ห่างหน้ากระจกของผนังตามที่ตั้ง (0 = แนวเดียวกับหน้ากระจก) · แก้ระยะทีหลังได้ที่แผ่น");
        i->setObjectName("muted");
        i->setWordWrap(true);
        form->addRow(i);
      } else if (mode == 1) {
        tnum("ระยะห่างจากกรอบ (รอบตัว)", pre + "gap", 0, 500, 1, mm);
        tnum("ถอยลึกจากหน้ากรอบ", pre + "in", -500, 500, 1, mm);
        tcheck("พับปีก (ตามค่าปีกด้านล่าง)", pre + "fold4");
      } else if (mode == 2) {
        tnum("ความยาว (ดันออกจากหน้าตัด)", pre + "len", 1, 1e6, 0, mm);
        tchoice("พับปีก / ด้านหลังแผ่น อยู่ทาง", pre + "tside", {"ซ้ายของเส้นที่วาด", "ขวาของเส้นที่วาด"}, {1, -1});
        tnum("ปีกพับ (0 = ไม่พับ)", pre + "sfe", 0, 500, 1, mm);
        tnum("แบ่งแผ่นกว้างไม่เกิน (0 = ไม่แบ่ง)", pre + "spw", 0, 1e5, 0, mm);
        tnum("แบ่งแผ่นสูงไม่เกิน (0 = ไม่แบ่ง)", pre + "sph", 0, 1e5, 0, mm);
        tnum("ร่องรอยต่อ", pre + "sjw", 0, 200, 1, mm);
        tcheck("โครงเหล็กอัตโนมัติตามร่องแผ่น", pre + "sframe");
        ttext("เหล็กโครง", pre + "fsec", "เหล็กกล่อง กว้าง x ลึก x หนา เช่น BOX 38x38x1.6, BOX 25x50x1.6");
        tnum("ระยะโครงไม่เกิน (0 = ตามร่อง)", pre + "sfsp", 0, 1e5, 0, mm);
        QLabel* i = new QLabel("คลิกตามเส้น DXF ที่นำเข้า (สแนปปลายเส้น จุดตัด กึ่งกลาง) หรือพิมพ์ความยาวแล้ว Enter · กลับมาคลิกจุดแรก = รูปปิด · "
                               "Enter จบ ได้แผ่น 3D เลย แบ่งแผ่นตามร่อง ปีกพับไปด้านที่เลือก และโครงเหล็กกล่องวิ่งหลังร่องทุกแนว (ตั้ง + นอน) ขอบแผ่น และมุมพับ · "
                               "คลิกแผ่นทีหลังเพื่อแก้ความยาวแต่ละช่วง มุมพับ ปีก ร่อง โครง ดูแผ่นคลี่ทีละแผ่น ส่งออก DXF · "
                               "ยึดโครงเข้าผนังด้วยเครื่องมือ <b>ขาเหล็ก</b>");
        i->setObjectName("muted");
        i->setWordWrap(true);
        propsLay->addLayout(form);
        form = nullptr;
        propsLay->addWidget(i);
        break;
      }
      if (mode == 0) {
        tnum("กว้าง (ด้านหน้า)", pre + "w", 10, 1e5, 1, mm);
        tnum("สูง (ด้านหน้า)", pre + "h", 10, 1e5, 1, mm);
      }
      tnum("มุมพับ", pre + "fa", 1, 179, 1, "°");
      ttext("ปีกพับทุกด้าน", pre + "e",
            "ความยาวปีกนอก เช่น 25 · พับหลายทบ: 25, 15 · กำหนดมุม: 25@90, 15@-90 · ไม่พับ: 0 · แก้แต่ละด้านได้หลังวาง");
      QLabel* i = new QLabel("ปีกเขียนแบบ <b>25</b> = พับ 90° ยาว 25 · <b>25, 15</b> = พับสองทบ · <b>25@90, 15@-90</b> = กำหนดมุมเอง · "
                             "หลังวาง คลิกแผ่นเพื่อแก้ปีกทีละด้าน ดูแผ่นคลี่ และส่งออก DXF");
      i->setObjectName("muted");
      i->setWordWrap(true);
      propsLay->addLayout(form);
      form = nullptr;
      propsLay->addWidget(i);
      break;
    }
    default:
      break;
  }
  if (form) propsLay->addLayout(form);
  QFrame* line = new QFrame;
  line->setFrameShape(QFrame::HLine);
  line->setObjectName("sep");
  propsLay->addWidget(line);
}

// ---------------------------------------------------------------- settings of the building steps
// the set chosen for the cells: how it goes in, what size it remembers, and the buttons that make / change / keep sets
void MainWindow::familyRows(QFormLayout* form, const Build::VentFamily* fam) {
  QComboBox* rc = new QComboBox;
  rc->addItems({"ตามชุด", "อยู่ในช่อง (ระหว่างทรานซัม)", "กรอบล่างแทนทรานซัมล่าง", "กรอบบนแทนทรานซัมบน", "กรอบบน-ล่างแทนทรานซัมทั้งสอง"});
  rc->setCurrentIndex(std::clamp(int(std::lround(view->tp.value("vent.rep", -1))) + 1, 0, 4));
  rc->setToolTip("ใส่ชุดลงช่อง: กรอบนอกอยู่ในช่อง หรือกรอบบน / ล่างแทนทรานซัมของช่องนั้น");
  connect(rc, &QComboBox::activated, this, [this](int i) { view->tp["vent.rep"] = i - 1; });
  form->addRow("วางในช่อง", rc);
  QCheckBox* row = new QCheckBox("ปรับทรานซัมทั้งแนวให้ตรงกัน");
  row->setChecked(view->tp.value("vent.row", 1) > 0.5);
  row->setToolTip("ชุดที่มีค่าหลัก (ความสูง / ระดับ): ทรานซัมที่ต้องเลื่อนเลื่อนทั้งแนวทุกช่อง แนวทรานซัมตรงกันทั้งผนัง · ไม่ติ๊ก: เฉพาะช่องที่ใส่");
  connect(row, &QCheckBox::toggled, this, [this](bool on) { view->tp["vent.row"] = on ? 1 : 0; });
  form->addRow(row);
  if (fam) {
    QString keys;
    if (fam->h > 0) keys += QString("สูง %1").arg(num(fam->h));
    if (fam->sill >= 0) keys += QString("%1ใต้กรอบ +%2 จากพื้น").arg(keys.isEmpty() ? "" : " · ").arg(num(fam->sill));
    QLabel* k = new QLabel(keys.isEmpty() ? QString("ค่าหลัก: เต็มช่อง (ยืดเองในช่องแล้วจะจำไว้)")
                                          : QString("ค่าหลัก%1: %2").arg(fam->kept ? " (จำจากที่ยืดล่าสุด)" : "", keys));
    k->setWordWrap(true);
    form->addRow(k);
    if (fam->kept) {
      QPushButton* fg = new QPushButton("ลืมขนาดที่จำไว้ (กลับเป็นค่าของชุด)");
      connect(fg, &QPushButton::clicked, this, [this, name = fam->name] {
        Build::forgetFamilyKeys(name);
        QTimer::singleShot(0, this, [this] { fillProps(); });
      });
      form->addRow(fg);
    }
  }
  QWidget* w = new QWidget;
  QHBoxLayout* h = new QHBoxLayout(w);
  h->setContentsMargins(0, 0, 0, 0);
  h->setSpacing(4);
  auto btn = [&](const QString& t, std::function<void()> fn) {
    QPushButton* b = new QPushButton(t);
    b->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    b->setToolTip(t);
    connect(b, &QPushButton::clicked, this, [this, fn] { QTimer::singleShot(0, this, fn); });
    h->addWidget(b);
  };
  btn("สร้างชุดใหม่…", [this] {
    Build::VentFamily x = Build::ventFamilies().value(0);
    x.name = "ชุดใหม่", x.own = true, x.kept = false;
    familyEditor(x);
  });
  if (fam) btn(fam->own ? "แก้ชุดนี้…" : "คัดลอกไปแก้…", [this, x = *fam] { familyEditor(x); });
  if (fam && fam->own)
    btn("ลบชุดนี้", [this, name = fam->name] {
      if (QMessageBox::question(this, "ลบชุด", "ลบชุด \"" + name + "\" ออกจากรายการ? (บานที่ใส่ในผนังแล้วยังอยู่)") != QMessageBox::Yes) return;
      Build::removeVentFamily(name);
      view->tp["div.fam"] = 1;
      fillProps();
    });
  form->addRow(w);
  QWidget* w2 = new QWidget;
  QHBoxLayout* h2 = new QHBoxLayout(w2);
  h2->setContentsMargins(0, 0, 0, 0);
  h2->setSpacing(4);
  for (int k = 0; k < 2; ++k) {
    QPushButton* b = new QPushButton(k == 0 ? "ส่งออกชุดของฉัน…" : "นำเข้าชุด…");
    b->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    b->setToolTip(k == 0 ? "เก็บชุดของฉันทั้งหมดไว้ในไฟล์ .ccfam (ย้ายไปเครื่องอื่น / สำรอง)" : "อ่านชุดจากไฟล์ .ccfam");
    connect(b, &QPushButton::clicked, this, [this, k] { QTimer::singleShot(0, this, [this, k] { familiesFile(k == 0); }); });
    h2->addWidget(b);
  }
  form->addRow(w2);
}

bool MainWindow::ventEditor(int fid, int sd, int bay, double org, QFormLayout* form) {
  const Feature* vwf = model.feat(fid);
  if (!vwf) return false;
  // the window of the picked cell: its kind, the six members' profiles, its height and level
  const Build::CwLayout c = Build::curtainLayout(*vwf, model);
  const Build::CwLayout::VentGeo* vg = nullptr;
  const QVector<Build::CwLayout::VentGeo> geos = c.ventGeos();
  for (const Build::CwLayout::VentGeo& g : geos)
    if (g.v->side == sd && g.v->bay == bay && std::abs(g.v->z - org) < 1) vg = &g;
  if (!vg) return false;
  const Build::CwLayout::Vent v0 = *vg->v;
  // the cell's transoms now (to move them for a new height / level, in this bay only)
  Build::CwCut bot, top;
  {
    const QVector<Build::CwCut> cc = c.cuts(v0.side, v0.bay, -1);
    for (int j = 0; j + 1 < cc.size(); ++j)
      if (std::abs(cc[j].org - v0.z) < 1) bot = cc[j], top = cc[j + 1];
  }
  auto setV = [this, fid](std::function<void(Build::CwLayout::Vent&)> fn, const QString& what, Build::CwLayout::Vent base) {
    Feature* g0 = model.feat(fid);
    if (!g0) return;
    Feature g = *g0;
    fn(base);
    Build::curtainSetVent(g, base);
    emit view->editFeature(g, what);
  };
  const bool door = v0.door();
  QLabel* hd = new QLabel(
      door ? QString("<b>ประตูในช่องที่เลือก</b> ด้านที่ %1 ช่องที่ %2 · วงกบ %3×%4 · บาน %5 × %6×%7%8")
                 .arg(v0.side + 1).arg(v0.bay + 1).arg(num(std::round(vg->m1 - vg->m0)), num(std::round(vg->zt - vg->zb)))
                 .arg(vg->leaf.size()).arg(num(std::round(vg->leaf.value(0).second - vg->leaf.value(0).first)), num(std::round(vg->c1 - vg->c0)))
                 .arg(v0.fam.isEmpty() ? QString() : "<br>ชุด: " + v0.fam.toHtmlEscaped())
           : QString("<b>บานในช่องที่เลือก</b> ด้านที่ %1 ช่องที่ %2 · กรอบนอก %3×%4 · บาน %5×%6 · กระจก %7×%8%9")
                 .arg(v0.side + 1).arg(v0.bay + 1).arg(num(std::round(vg->m1 - vg->m0)), num(std::round(vg->zt - vg->zb)))
                 .arg(num(std::round(vg->a1 - vg->a0)), num(std::round(vg->c1 - vg->c0)))
                 .arg(num(std::round(vg->glass.width())), num(std::round(vg->glass.height())))
                 .arg(v0.fam.isEmpty() ? QString() : "<br>ชุด: " + v0.fam.toHtmlEscaped()));
  hd->setWordWrap(true);
  form->addRow(hd);
  if (!vg->why.isEmpty()) {
    QLabel* w = new QLabel("<span style='color:#d23c2c'>" + vg->why + "</span>");
    w->setWordWrap(true);
    form->addRow(w);
  }
  QComboBox* kc = new QComboBox;
  kc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  kc->setMinimumContentsLength(6);
  kc->addItems(Build::ventKinds());
  kc->setCurrentIndex(v0.kind - 1);
  connect(kc, &QComboBox::activated, this, [setV, v0](int i) { setV([i](Build::CwLayout::Vent& v) { v.kind = i + 1; }, "เปลี่ยนชนิดบาน", v0); });
  form->addRow("ชนิดบาน", kc);
  auto prof = [&](const QString& label, QString Build::CwLayout::Vent::*field) {
    QComboBox* pc = new QComboBox;
    pc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    pc->setMinimumContentsLength(6);
    pc->setEditable(true);
    pc->setInsertPolicy(QComboBox::NoInsert);
    for (const Build::Preset& p : Build::presets("alu")) pc->addItem(p.label, p.name);
    for (const ProfileDef& p : model.profiles) pc->addItem("หน้าตัดของฉัน: " + p.name, "USER:" + p.name);
    const QString cur = v0.*field;
    int ci = pc->findData(cur);
    if (ci < 0) {
      pc->addItem(cur, cur);
      ci = pc->count() - 1;
    }
    pc->setCurrentIndex(ci);
    pc->setToolTip("หน้าตัดวาดตามหน้ากว้าง × ความลึก เช่น ALU 44.5x101.6x1.6 · เลือกจากคลัง (วงกบ/บานเปิด CSF CSS) หรือพิมพ์เอง");
    auto apply = [setV, v0, pc, field, cur, label] {
      QString v = pc->currentData().toString();
      if (pc->currentText() != pc->itemText(pc->currentIndex()) || v.isEmpty()) v = pc->currentText().trimmed();
      if (v.isEmpty() || v == cur) return;
      setV([field, v](Build::CwLayout::Vent& x) { x.*field = v; }, "เปลี่ยน" + label, v0);
    };
    connect(pc, &QComboBox::activated, this, apply);
    connect(pc->lineEdit(), &QLineEdit::editingFinished, this, apply);
    form->addRow(label, pc);
  };
  prof(door ? "วงกบข้าง" : "กรอบนอกข้าง", &Build::CwLayout::Vent::fs);
  prof(door ? "วงกบบน" : "กรอบนอกบน", &Build::CwLayout::Vent::ft);
  if (!door) prof("กรอบนอกล่าง", &Build::CwLayout::Vent::fb);
  prof(door ? "ขอบบานข้าง" : "กรอบบานข้าง", &Build::CwLayout::Vent::ss);
  prof(door ? "ขอบบานบน" : "กรอบบานบน", &Build::CwLayout::Vent::st);
  prof(door ? "ขอบบานล่าง" : "กรอบบานล่าง", &Build::CwLayout::Vent::sb);
  if (door) {
    QComboBox* hc = new QComboBox;
    hc->addItems({"บานพับ + โช้คอัพ", "ฟลอร์สปริง"});
    hc->setCurrentIndex(v0.hw);
    connect(hc, &QComboBox::activated, this, [setV, v0](int i) { setV([i](Build::CwLayout::Vent& v) { v.hw = i; }, "เปลี่ยนอุปกรณ์ประตู", v0); });
    form->addRow("อุปกรณ์บาน", hc);
  }
  // where its frame goes: in the cell, or its top / bottom standing in for the transom (lined up with the next cells')
  QComboBox* pc = new QComboBox;
  if (door) pc->addItems({"อยู่ในช่อง (ใต้ทรานซัม)", "วงกบบนแทนทรานซัม"});
  else pc->addItems({"อยู่ในช่อง (ระหว่างทรานซัม)", "กรอบล่างแทนทรานซัมล่าง", "กรอบบนแทนทรานซัมบน", "กรอบบน-ล่างแทนทรานซัมทั้งสอง"});
  pc->setCurrentIndex(door ? (v0.rep & 2 ? 1 : 0) : v0.rep);
  connect(pc, &QComboBox::activated, this, [setV, v0, door](int i) {
    setV([i, door](Build::CwLayout::Vent& v) { v.rep = door ? (i ? 2 : 0) : i; }, "เปลี่ยนการวางกรอบในช่อง", v0);
  });
  form->addRow("วางในช่อง", pc);
  if (v0.rep) {
    QComboBox* ac = new QComboBox;
    ac->addItems({"กึ่งกลางกรอบตรงแนวทรานซัม", "ผิวบนเสมอทรานซัม", "ผิวล่างเสมอทรานซัม"});
    ac->setCurrentIndex(v0.al);
    ac->setToolTip("กรอบที่แทนทรานซัมวางให้แนวตรงกับทรานซัมช่องข้างๆ");
    connect(ac, &QComboBox::activated, this, [setV, v0](int i) { setV([i](Build::CwLayout::Vent& v) { v.al = i; }, "แนวกรอบเทียบทรานซัม", v0); });
    form->addRow("แนวกรอบ", ac);
  }
  if (!door) {
    QComboBox* jc = new QComboBox;
    jc->addItems({"ตัดฉากทั้งกรอบนอกและบาน", "กรอบนอกตัดบาก 45°", "บานตัดบาก 45°", "ตัดบาก 45° ทั้งกรอบนอกและบาน"});
    jc->setCurrentIndex(v0.joint);
    connect(jc, &QComboBox::activated, this, [setV, v0](int i) { setV([i](Build::CwLayout::Vent& v) { v.joint = i; }, "เปลี่ยนรอยต่อมุมบาน", v0); });
    form->addRow("มุมกรอบ", jc);
    QDoubleSpinBox* gp = new QDoubleSpinBox;
    gp->setRange(0, 50);
    gp->setDecimals(1);
    gp->setSuffix(" มม.");
    gp->setValue(v0.gap);
    gp->setKeyboardTracking(false);
    connect(gp, &QDoubleSpinBox::valueChanged, this, [setV, v0](double x) { setV([x](Build::CwLayout::Vent& v) { v.gap = x; }, "ช่องว่างกรอบนอก-บาน", v0); });
    form->addRow("ช่องว่างกรอบนอก-บาน", gp);
    QComboBox* zc = new QComboBox;
    zc->addItems({"ซิลิโคนโครงสร้าง + spacer tape", "ยางอัด + คิ้วกดกระจก"});
    zc->setCurrentIndex(v0.glz);
    connect(zc, &QComboBox::activated, this, [setV, v0](int i) { setV([i](Build::CwLayout::Vent& v) { v.glz = i; }, "เปลี่ยนการยึดกระจกบาน", v0); });
    form->addRow("ยึดกระจกกับบาน", zc);
    QSpinBox* hc = new QSpinBox;
    hc->setRange(1, 4);
    hc->setValue(std::max(1, v0.hd));
    hc->setSuffix(" ชุด");
    connect(hc, &QSpinBox::valueChanged, this, [setV, v0](int n) { setV([n](Build::CwLayout::Vent& v) { v.hd = n; }, "จำนวนมือจับ", v0); });
    form->addRow("มือจับ / ล็อค", hc);
  }
  {
    // its own glass, or the wall's
    QComboBox* go = new QComboBox;
    go->addItems({"ตามผนังกระจก", "กำหนดเองเฉพาะบานนี้"});
    go->setCurrentIndex(v0.gls.isEmpty() ? 0 : 1);
    connect(go, &QComboBox::activated, this, [setV, v0, gt = c.glass](int i) {
      setV([i, gt](Build::CwLayout::Vent& v) { v.gls = i ? gt.store() : QString(); }, i ? "บานนี้ใช้กระจกของตัวเอง" : "บานนี้ใช้กระจกตามผนัง", v0);
    });
    form->addRow(door ? "กระจกบานประตู" : "กระจกบาน", go);
    if (!v0.gls.isEmpty())
      glassRows(form, this, Build::GlassSpec::read(v0.gls, c.gt), [setV, v0](const Build::GlassSpec& gs) {
        setV([gs](Build::CwLayout::Vent& v) { v.gls = gs.store(); }, "เปลี่ยนกระจกบาน " + gs.label(), v0);
      });
  }
  QDoubleSpinBox* ob = new QDoubleSpinBox;
  ob->setRange(0, 80);
  ob->setDecimals(0);
  ob->setSuffix("°");
  ob->setValue(v0.open);
  ob->setKeyboardTracking(false);
  ob->setToolTip("แสดงบานเปิดออกในแบบ 3D (ไม่มีผลกับรายการผลิต)");
  connect(ob, &QDoubleSpinBox::valueChanged, this, [setV, v0](double a) { setV([a](Build::CwLayout::Vent& v) { v.open = a; }, "แสดงบานเปิด", v0); });
  form->addRow("แสดงเปิด", ob);
  // height and level: the cell's transoms move (this bay, or the whole line so the transoms stay straight); the window
  // follows (members keep their sizes) and the set remembers the size for the next one put in
  QCheckBox* rowc = new QCheckBox("ปรับทรานซัมทั้งแนว (ทุกช่องระดับเดียวกันตรงกัน)");
  rowc->setChecked(view->tp.value("vent.row", 1) > 0.5);
  rowc->setToolTip("ติ๊ก: ทรานซัมที่ระดับนั้นเลื่อนทุกช่องพร้อมกัน แนวทรานซัมตรงกันทั้งผนัง · ไม่ติ๊ก: เลื่อนเฉพาะช่องนี้");
  connect(rowc, &QCheckBox::toggled, this, [this](bool on) { view->tp["vent.row"] = on ? 1 : 0; });
  form->addRow(rowc);
  QCheckBox* keep = new QCheckBox("จำขนาดนี้ไว้ในชุด (ครั้งต่อไปใส่ตามนี้)");
  keep->setChecked(view->tp.value("vent.keep", 1) > 0.5 && !v0.fam.isEmpty());
  keep->setEnabled(!v0.fam.isEmpty());
  connect(keep, &QCheckBox::toggled, this, [this](bool on) { view->tp["vent.keep"] = on ? 1 : 0; });
  form->addRow(keep);
  const double floor0 = Build::curtainFloorBelow(c, (bot.zL + bot.zR) / 2 + 1);
  auto fit = [this, fid, v0, rowc, keep, door, floor0](double zb, double zt, const QString& what) {
    Feature* g0 = model.feat(fid);
    if (!g0) return;
    Feature g = *g0;
    QString done;
    double org = v0.z;
    if (!Build::curtainFitVent(g, model, v0.side, v0.bay, v0.z, zb, zt, rowc->isChecked(), &done, &org)) return;
    if (view->cwSelF == fid) view->cwSelOrg = org;
    if (keep->isChecked() && !v0.fam.isEmpty()) {
      // the size as it comes out now
      const Build::CwLayout L = Build::curtainLayout(g, model);
      for (const Build::CwLayout::VentGeo& vg2 : L.ventGeos())
        if (vg2.v->side == v0.side && vg2.v->bay == v0.bay && std::abs(vg2.v->z - org) < 1)
          Build::rememberFamilyKeys(v0.fam, std::round(vg2.zt - vg2.zb), door ? -1 : std::round(vg2.zb - floor0));
    }
    emit view->editFeature(g, what + (done.isEmpty() ? QString() : " · " + done));
  };
  QDoubleSpinBox* hb = new QDoubleSpinBox;
  hb->setRange(100, 1e5);
  hb->setDecimals(0);
  hb->setSuffix(" มม.");
  hb->setValue(std::round(vg->zt - vg->zb));
  hb->setKeyboardTracking(false);
  hb->setToolTip("ความสูงกรอบนอก · ทรานซัมบนของช่องเลื่อนตาม (หรือเพิ่มทรานซัมถ้าช่องถึงขอบบนผนัง) · ขนาดหน้าตัดทุกตัวคงเดิม");
  connect(hb, &QDoubleSpinBox::valueChanged, this, [fit, zb = vg->zb](double h) { fit(std::nan(""), zb + h, "ปรับความสูงบาน"); });
  form->addRow(door ? "ความสูงวงกบ" : "ความสูงกรอบนอก", hb);
  QDoubleSpinBox* lb = new QDoubleSpinBox;
  lb->setRange(-1e5, 1e6);
  lb->setDecimals(0);
  lb->setSuffix(" มม.");
  lb->setValue(std::round(vg->zb - floor0));
  lb->setKeyboardTracking(false);
  lb->setToolTip("ใต้กรอบนอกสูงจากระดับพื้นชั้นนี้ · ทั้งบานเลื่อนขึ้นลง (ความสูงคงเดิม) ทรานซัมบน-ล่างเลื่อนตาม");
  connect(lb, &QDoubleSpinBox::valueChanged, this, [fit, floor0, h = vg->zt - vg->zb](double z) { fit(floor0 + z, floor0 + z + h, "ปรับระดับบาน"); });
  if (!door) form->addRow("ใต้กรอบสูงจากพื้น", lb);
  else lb->deleteLater();
  QPushButton* sv = new QPushButton("บันทึกเป็นชุด / แก้รายละเอียดชุด…");
  sv->setToolTip("เปิดหน้าสร้างชุด: ชนิด โปรไฟล์ 6 ตัว มุมตัด 45° กระจก อุปกรณ์ ค่าหลัก (ความสูง ระดับ) · บันทึกไว้ใช้ทุกงาน");
  connect(sv, &QPushButton::clicked, this, [this, v0, door, floor0, h = std::round(vg->zt - vg->zb), zb = vg->zb] {
    Build::VentFamily x;
    x.name = v0.fam.isEmpty() ? Build::ventKinds().value(v0.kind - 1) : v0.fam;
    x.v = v0;
    x.h = h;
    x.sill = door ? -1 : std::round(zb - floor0);
    for (const Build::VentFamily& f : Build::ventFamilies())
      if (f.name == x.name) x.own = f.own;
    QTimer::singleShot(0, this, [this, x] { familyEditor(x); });
  });
  form->addRow(sv);
  QPushButton* rm = new QPushButton(door ? "เอาประตูออก (เป็นกระจกติดตาย)" : "เอาบานออก (เป็นกระจกติดตาย)");
  connect(rm, &QPushButton::clicked, this, [setV, v0] { setV([](Build::CwLayout::Vent& v) { v.kind = 0; }, "เอาบานออกแล้ว", v0); });
  form->addRow(rm);
  return true;
}

bool MainWindow::transomEditor(int fid, int sd, int bay, double org0, QFormLayout* form) {
  const Feature* cwf = model.feat(fid);
  if (!cwf) return false;
  const QString mm = " มม.";
  const Build::CwLayout c = Build::curtainLayout(*cwf, model);
  Build::CwCut cut;
  bool found = false;
  if (sd >= 0 && sd < c.sides.size())
    for (int bnd = 0; bnd < c.bands() && !found; ++bnd)
      for (const Build::CwCut& q : c.cuts(sd, bay, c.unit ? bnd : -1))
        if (std::abs(q.org - org0) < 1 && q.kind < 2) {
          cut = q;
          found = true;
          break;
        }
  if (!found) return false;
  const QVector<Build::CwCut> all = c.cuts(sd, bay, -1);
  const bool end = !all.isEmpty() && (std::abs(all.first().org - cut.org) < 1 || std::abs(all.last().org - cut.org) < 1);
  const double org = cut.org;
  const QString wallT = cwf->s("t", "TR 65x100x2.2");
  const double base = Build::curtainBase(*cwf);
  QLabel* what = new QLabel(QString("<b>ทรานซัมที่เลือก</b> ด้านที่ %1 ช่องที่ %2 · ตอนนี้ %3%4%5")
                                .arg(sd + 1).arg(bay + 1).arg(Build::levelText((cut.zL + cut.zR) / 2 + base))
                                .arg(cut.changed ? QString(" (เดิม %1)").arg(Build::levelText(org + base)) : QString())
                                .arg(end ? QString(" · คานล่าง / คานบน") : QString()));
  what->setWordWrap(true);
  form->addRow(what);
  QComboBox* pc = new QComboBox;
  pc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  pc->setMinimumContentsLength(6);
  pc->setEditable(true);
  pc->setInsertPolicy(QComboBox::NoInsert);
  pc->addItem("ตามผนัง · " + wallT, QString());
  for (const Build::Preset& p : Build::presets("transom")) pc->addItem(p.label, p.name);
  for (const Build::Preset& p : Build::presets("alu")) pc->addItem(p.label, p.name);
  for (const ProfileDef& p : model.profiles) pc->addItem("หน้าตัดของฉัน: " + p.name, "USER:" + p.name);
  int ci = pc->findData(cut.prof);
  if (ci < 0) {
    pc->addItem(cut.prof, cut.prof);
    ci = pc->count() - 1;
  }
  pc->setCurrentIndex(ci);
  pc->setToolTip("เช่น กรอบบน/ล่างของบานกระทุ้งแทนทรานซัม · เลือกจากคลัง หรือพิมพ์เอง เช่น ALU 50x100x2");
  form->addRow("โปรไฟล์", pc);
  QDoubleSpinBox* zb = new QDoubleSpinBox;
  zb->setRange(-1e5, 1e6);
  zb->setDecimals(0);
  zb->setSuffix(mm);
  zb->setValue(std::round((cut.zL + cut.zR) / 2 + base));
  zb->setToolTip("ระดับกึ่งกลางทรานซัม อ้างอิง ±0.00");
  form->addRow("ระดับ (กึ่งกลาง)", zb);
  // its section turned / flipped on top of the wall's, and how the glass meets it
  QComboBox* rc = new QComboBox;
  rc->addItems({"0° (ตามผนัง)", "90°", "180°", "270°"});
  rc->setCurrentIndex(std::clamp(int(std::lround(cut.opt.rot / 90.0)) & 3, 0, 3));
  rc->setToolTip("หมุนหน้าตัดทรานซัมตัวนี้ (เพิ่มจากที่ตั้งไว้ทั้งผนัง) เช่น โปรไฟล์ที่วาดไว้ตะแคง");
  form->addRow("หมุนหน้าตัด", rc);
  QCheckBox* fc = new QCheckBox("กลับด้านหน้าตัด (Flip บน-ล่าง)");
  fc->setChecked(cut.opt.flip);
  form->addRow(fc);
  QDoubleSpinBox* ob = new QDoubleSpinBox;
  ob->setRange(-500, 500);
  ob->setDecimals(1);
  ob->setSuffix(mm);
  ob->setValue(cut.opt.off);
  ob->setToolTip(QString("เลื่อนทรานซัมตัวนี้เข้าไปทางอาคาร (+) หรือออกมาทางกระจก (−) เพิ่มจากที่ตั้งทั้งผนัง (ตอนนี้ทั้งผนัง %1 มม.)")
                     .arg(c.dyT, 0, 'f', 1));
  form->addRow("เลื่อนเข้า (+) / ออก (−)", ob);
  QComboBox* gc = new QComboBox;
  gc->addItems({"กระจกแบ่งช่องปกติ (ขอบตามหน้าตัดทรานซัม)", "กระจกวิ่งผ่านทรานซัม (แผ่นเดียวต่อเนื่อง)", "กระจกเข้าร่องในโปรไฟล์ (กินเนื้อตามที่ตั้ง)"});
  gc->setCurrentIndex(std::clamp(cut.opt.gl, 0, 2));
  gc->setEnabled(!end && !c.unit);
  gc->setToolTip(end ? "คานล่าง / คานบนของผนัง กระจกจบที่นี่เสมอ"
                     : "แบ่งช่องปกติ: กระจกบน-ล่างแยกแผ่น ขอบกระจกคำนวณจากหน้าตัดใหม่ (จมูกของโปรไฟล์ ถ้ามี) · "
                       "วิ่งผ่าน: กระจกช่องบนและล่างรวมเป็นแผ่นเดียว ทรานซัมอยู่หลังกระจก (ไม่มีฝาครอบ) · "
                       "เข้าร่อง: ขอบกระจกเข้าไปในโปรไฟล์ห่างจากขอบหน้าตัดตามระยะกินเนื้อ");
  form->addRow("กระจกที่ทรานซัมนี้", gc);
  QDoubleSpinBox* bt = new QDoubleSpinBox;
  bt->setRange(0, 100);
  bt->setDecimals(0);
  bt->setSuffix(mm);
  bt->setValue(cut.opt.bite);
  bt->setToolTip("กระจกเข้าร่อง: ขอบกระจกอยู่ลึกจากขอบหน้าตัดทรานซัมเท่านี้");
  form->addRow("ระยะกินเนื้อกระจก", bt);
  bt->setEnabled(gc->currentIndex() == 2);
  connect(gc, &QComboBox::currentIndexChanged, bt, [bt](int k) { bt->setEnabled(k == 2); });
  {
    // the glass at it now: how far its edges are from the transom's centre, and the panes' heights next to it
    const double ge = cut.opt.gl == 1 ? -1 : cut.ge >= 0 ? cut.ge : c.edge();
    QString t = cut.opt.gl == 1 ? QString("ตอนนี้ กระจกวิ่งผ่าน ไม่มีรอยต่อที่ทรานซัมนี้")
                                : QString("ตอนนี้ ขอบกระจกห่างกึ่งกลางทรานซัม ±%1 มม. · รอยต่อกระจก %2 มม. · ทรานซัมสูง %3 มม.")
                                      .arg(ge, 0, 'f', 0).arg(2 * ge, 0, 'f', 0).arg(2 * cut.half, 0, 'f', 0);
    QLabel* gl = new QLabel(t);
    gl->setObjectName("muted");
    gl->setWordWrap(true);
    form->addRow(gl);
  }
  QComboBox* sc = new QComboBox;
  sc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  sc->setMinimumContentsLength(6);
  sc->addItems({"เฉพาะช่องนี้", "ทุกช่องที่ระดับเดียวกัน (ทั้งแนว)"});
  form->addRow("ใช้กับ", sc);
  QWidget* bw = new QWidget;
  QHBoxLayout* bl = new QHBoxLayout(bw);
  bl->setContentsMargins(0, 0, 0, 0);
  QPushButton* ap = new QPushButton("ใช้");
  ap->setObjectName("primary");
  QPushButton* rs = new QPushButton("คืนค่าเดิม");
  QPushButton* del = new QPushButton(end ? "ลบคานล่าง / คานบนนี้ (ช่องเปิดถึงพื้น)" : "ลบทรานซัมนี้");
  del->setToolTip(end ? "เอาคานล่าง / คานบนของช่องนี้ออก (เช่น ทางเดินผ่าน) กระจกช่องนี้ลงไปถึงขอบผนัง · คืนได้ด้วย คืนค่าเดิม"
                      : "ลบเฉพาะช่องนี้ หรือทั้งแนว ตาม \"ใช้กับ\" · กระจกต่อเป็นแผ่นเดียว");
  bl->addWidget(ap);
  bl->addWidget(rs);
  form->addRow(bw);
  form->addRow(del);
  auto apply = [this, fid, sd, bay, org, pc, zb, sc, base, rc, fc, gc, bt, ob](int act) {
    Feature* g0 = model.feat(fid);
    if (!g0) return;
    Feature g = *g0;
    QString prof = pc->currentData().toString();
    if (pc->currentText() != pc->itemText(pc->currentIndex())) prof = pc->currentText().trimmed();
    const bool row = sc->currentIndex() == 1;
    if (act == 1) {
      Build::curtainSetTransom(g, sd, bay, org, org, QString());
      Build::curtainSetTransom(g, -1, -1, org, org, QString());
    } else if (act == 2) {
      Build::curtainSetTransom(g, row ? -1 : sd, row ? -1 : bay, org, org, "-");
      if (view->cwSelF == fid) view->cwSelF = 0;
    } else {
      Build::CwTrOpt o;
      o.rot = rc->currentIndex() * 90.0;
      o.flip = fc->isChecked();
      o.gl = gc->isEnabled() ? gc->currentIndex() : 0;
      o.bite = bt->value();
      o.off = ob->value();
      Build::curtainSetTransom(g, row ? -1 : sd, row ? -1 : bay, org, zb->value() - base, prof, o);
    }
    emit view->editFeature(g, act == 1   ? QString("คืนทรานซัมเป็นค่าเดิม")
                              : act == 2 ? QString("ลบทรานซัม%1").arg(row ? " ทั้งแนวระดับนี้" : "ช่องนี้")
                                         : QString("แก้ทรานซัม%1").arg(row ? " ทุกช่องระดับนี้" : "ช่องนี้"));
  };
  connect(ap, &QPushButton::clicked, this, [apply] { apply(0); });
  connect(rs, &QPushButton::clicked, this, [apply] { apply(1); });
  connect(del, &QPushButton::clicked, this, [apply] { apply(2); });
  return true;
}

void MainWindow::fillBuildProps(const Feature& f, QFormLayout*& form) {
  const int id = f.id;
  auto later = [this](std::function<void()> fn) {
    QTimer::singleShot(0, this, [this, fn] {
      pushUndo();
      fn();
      rebuild();
    });
  };
  auto num2 = [&](const QString& label, double val, double lo, double hi, int dec, const QString& suffix, std::function<void(Feature&, double)> set) {
    QDoubleSpinBox* sb = new QDoubleSpinBox;
    sb->setRange(lo, hi);
    sb->setDecimals(dec);
    sb->setValue(val);
    sb->setSuffix(suffix);
    sb->setKeyboardTracking(false);
    sb->setAccelerated(true);
    connect(sb, &QDoubleSpinBox::valueChanged, this, [this, id, set, later](double v) {
      later([this, id, set, v] {
        if (Feature* g = model.feat(id)) set(*g, v);
      });
    });
    form->addRow(label, sb);
  };
  auto pnum = [&](const QString& label, const QString& key, double def, double lo, double hi, int dec, const QString& suffix) {
    num2(label, f.p(key, def), lo, hi, dec, suffix, [key](Feature& g, double v) { g.P[key] = v; });
  };
  auto choice = [&](const QString& label, const QStringList& items, int cur, std::function<void(Feature&, int)> set) {
    QComboBox* cb = new QComboBox;
    cb->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    cb->setMinimumContentsLength(6);
    cb->addItems(items);
    for (int k = 0; k < items.size(); ++k) cb->setItemData(k, items[k], Qt::ToolTipRole);
    cb->setCurrentIndex(cur);
    connect(cb, &QComboBox::currentIndexChanged, this, [this, id, set, later](int v) {
      later([this, id, set, v] {
        if (Feature* g = model.feat(id)) set(*g, v);
      });
    });
    form->addRow(label, cb);
  };
  auto text = [&](const QString& label, const QString& val, const QString& tip, std::function<void(Feature&, const QString&)> set) {
    QLineEdit* e = new QLineEdit(val);
    e->setToolTip(tip);
    connect(e, &QLineEdit::editingFinished, this, [this, id, set, later, e, val] {
      QString v = e->text().trimmed();
      if (v == val) return;
      later([this, id, set, v] {
        if (Feature* g = model.feat(id)) set(*g, v);
      });
    });
    form->addRow(label, e);
  };
  auto section = [&](const QString& label, const QString& key, const QString& group, const QString& def) {
    QComboBox* cb = new QComboBox;
    cb->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    cb->setMinimumContentsLength(6);
    cb->setEditable(true);
    cb->setInsertPolicy(QComboBox::NoInsert);
    QString cur = f.s(key, def);
    for (const Build::Preset& p : Build::presets(group)) cb->addItem(p.label, p.name);
    for (const ProfileDef& p : model.profiles) cb->addItem("หน้าตัดของฉัน: " + p.name, "USER:" + p.name);
    int i = cb->findData(cur);
    if (i < 0) {
      cb->addItem(cur == "LOOP" ? QString("ตามรูปในแปลน") : cur, cur);
      i = cb->count() - 1;
    }
    cb->setCurrentIndex(i);
    cb->setToolTip("เลือกจากคลัง หรือพิมพ์เอง เช่น H 200x100x5.5x8 · BOX 100x100x3.2 · RECT 300x600 · PIPE 114.3x4.5");
    auto apply = [this, id, key, cb, cur, later] {
      QString v = cb->currentData().toString();
      if (cb->currentText() != cb->itemText(cb->currentIndex()) || v.isEmpty()) v = cb->currentText().trimmed();
      if (v.isEmpty() || v == cur) return;
      later([this, id, key, v] {
        if (Feature* g = model.feat(id)) g->S[key] = v;
      });
    };
    connect(cb, &QComboBox::activated, this, apply);
    connect(cb->lineEdit(), &QLineEdit::editingFinished, this, apply);
    form->addRow(label, cb);
  };
  auto info = [&](const QString& s) {
    QLabel* l = new QLabel(s);
    l->setObjectName("muted");
    l->setWordWrap(true);
    form->addRow(l);
  };
  const QString mm = " มม.";
  switch (f.type) {
    case FT::Member: {
      QString g = f.s("group");
      if (f.s("kind") == "arm" && f.p3.size() == 2) {
        // steel arm from the composite frame into the wall: its section and length, the angle, the anchors and bolts
        info("<b>ขาเหล็กยึดผนัง</b> · ฉากยึด พุก น็อต เจาะรูให้แล้ว");
        section("หน้าตัดขาเหล็ก", "sec", "steel", "BOX 50x50x2.3");
        const gp_Pnt p0 = f.p3[0], p1 = f.p3[1];
        num2("ความยาวขาเหล็ก", p0.Distance(p1), 20, 1e5, 0, mm, [p0, p1](Feature& g, double v) {
          const gp_Vec d(p0, p1);
          if (d.Magnitude() > 1e-6 && g.p3.size() == 2) g.p3[0] = p1.Translated(gp_Vec(gp_Dir(d)) * -v);  // the wall end stays
        });
        pnum("ห่างผนัง (ปลายขา)", "gap", 10, 0, 200, 0, mm);
        pnum("ฉากยึด ขาติดผนัง", "a", 75, 20, 500, 0, mm);
        pnum("ฉากยึด ขายึดขาเหล็ก", "b", 75, 20, 500, 0, mm);
        pnum("ฉากยึด หนา", "t", 6, 2, 30, 1, mm);
        pnum("ฉากยึด ยาว", "h", 100, 30, 1000, 0, mm);
        pnum("พุก (ตัว)", "na", 2, 0, 10, 0, QString());
        pnum("รูพุก Ø", "da", 12, 4, 40, 1, mm);
        pnum("ระยะห่างพุก", "pa", 60, 10, 1000, 0, mm);
        pnum("น็อตยึดขาเหล็ก (ตัว)", "nb", 1, 0, 10, 0, QString());
        pnum("รูน็อต Ø", "db", 12, 4, 40, 1, mm);
        pnum("รูน็อตห่างผนัง", "eb", 45, 5, 500, 0, mm);
        choice("รูเป็น", {"รูกลม", "รูสลอต (ปรับได้)"}, f.p("sa") > 0 ? 1 : 0, [](Feature& g, int v) {
          g.P["sa"] = v ? 20 : 0;
          g.P["sb"] = v ? 20 : 0;
        });
        choice("ฉากยึด", {"ข้างเดียว", "สองข้างของขาเหล็ก"}, f.p("two") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["two"] = v; });
        choice("ฉากอยู่ข้าง", {"ขวา", "ซ้าย"}, f.p("bside", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["bside"] = v ? -1 : 1; });
        break;
      }
      if (f.s("kind") == "reinf") {
        // steel inside a profile: its section, where it sits in the chamber, its start and length
        info(QString("<b>เหล็กเสริมใน%1</b>").arg(f.s("in")));
        section("หน้าตัดเหล็กเสริม", "sec", "steel", "BOX 40x80x3.2");
        pnum("ตำแหน่งในหน้าตัด แนวขวาง", "ox", 0, -1e4, 1e4, 1, mm);
        pnum("ตำแหน่งในหน้าตัด แนวลึก", "oy", 0, -1e4, 1e4, 1, mm);
        const QStringList ax = f.s("ax").split(',');
        double L = 0;
        if (ax.size() >= 6) {
          L = gp_Pnt(ax[0].toDouble(), ax[1].toDouble(), ax[2].toDouble()).Distance(gp_Pnt(ax[3].toDouble(), ax[4].toDouble(), ax[5].toDouble()));
          num2("เริ่มห่างจากปลาย", f.p("a0"), 0, L, 0, mm, [](Feature& g, double v) {
            g.P["a0"] = v;
            Build::reinfPlace(g);
          });
          num2("ความยาวเหล็กเสริม", f.p("len", L), 1, L, 0, mm, [](Feature& g, double v) {
            g.P["len"] = v;
            Build::reinfPlace(g);
          });
          QPushButton* full = new QPushButton("ยาวเต็มชิ้น");
          connect(full, &QPushButton::clicked, this, [later, id, this, L] {
            later([this, id, L] {
              if (Feature* g = model.feat(id)) {
                g->P["a0"] = 0;
                g->P["len"] = L;
                Build::reinfPlace(*g);
              }
            });
          });
          form->addRow(full);
        }
        const QStringList fit = f.s("fit").split(',');
        if (fit.size() >= 4) {
          QPushButton* mid = new QPushButton("จัดกลางช่อง");
          const double cx = (fit[0].toDouble() + fit[2].toDouble()) / 2, cy = (fit[1].toDouble() + fit[3].toDouble()) / 2;
          connect(mid, &QPushButton::clicked, this, [later, id, this, cx, cy] {
            later([this, id, cx, cy] {
              if (Feature* g = model.feat(id)) g->P["ox"] = cx, g->P["oy"] = cy;
            });
          });
          form->addRow(mid);
          double room[4];
          const bool in = Build::reinfFit(f, model, room);
          info(QString("ช่องในโปรไฟล์ %1×%2 มม. · ").arg(num(fit[2].toDouble() - fit[0].toDouble()), num(fit[3].toDouble() - fit[1].toDouble())) +
               (in ? QString("<span style='color:#1f8f4e'><b>อยู่ในช่อง</b></span> เหลือระยะ ซ้าย %1 ขวา %2 หน้า %3 หลัง %4 มม.")
                         .arg(num(room[0]), num(room[1]), num(room[2]), num(room[3]))
                   : QString("<span style='color:#d23c2c'><b>ชนผนังโปรไฟล์ / ล้นออกนอกช่อง</b></span> เกิน %1 มม. · ลดขนาดหรือเลื่อนตำแหน่ง")
                         .arg(num(-std::min({room[0], room[1], room[2], room[3]})))));
        }
        const Alu::SecProps sp = Alu::secProps(f.s("sec"), model, 7.85);
        double len = 0;
        for (int i = 0; i + 1 < f.p3.size(); ++i) len += f.p3[i].Distance(f.p3[i + 1]);
        if (sp.ok) info(QString("ยาว %1 มม. · %2 กก./ม. · หนัก %3 กก. · อยู่ในรายการผลิตเป็นชิ้นเหล็ก").arg(num(len)).arg(sp.kgm, 0, 'f', 2).arg(sp.kgm * len / 1000, 0, 'f', 2));
        break;
      }
      section("หน้าตัด", "sec", g == "rc" ? "concrete" : g == "steel" ? "steel" : "alu", "RECT 200x400");
      bool vertical = f.p3.size() == 2 && std::abs(f.p3[0].X() - f.p3[1].X()) < 1e-6 && std::abs(f.p3[0].Y() - f.p3[1].Y()) < 1e-6;
      double L = 0;
      for (int i = 0; i + 1 < f.p3.size(); ++i) L += f.p3[i].Distance(f.p3[i + 1]);
      if (f.p("closed") < 0.5 && f.p3.size() >= 2) {
        QComboBox* anchor = new QComboBox;
        anchor->addItems({"ตรึงต้น · ขยับปลาย", "ตรึงปลาย · ขยับต้น", "ตรึงกลาง · ยืดสองด้าน"});
        anchor->setCurrentIndex(property("lengthAnchor").toInt());
        connect(anchor, &QComboBox::currentIndexChanged, this, [this](int index) { setProperty("lengthAnchor", index); });
        form->addRow("เมื่อแก้ความยาว", anchor);
        for (int i = 1; i < f.p3.size(); ++i) {
          const double len = f.p3[i-1].Distance(f.p3[i]);
          if (len < 1e-6) continue;
          QDoubleSpinBox* box = new QDoubleSpinBox;
          box->setDecimals(2);
          box->setRange(0.01, std::max(len, 1e6));
          box->setSuffix(mm);
          box->setValue(len);
          box->setKeyboardTracking(false);
          connect(box, &QDoubleSpinBox::valueChanged, this, [this, id, i, later, anchor](double v) {
            const double share = anchor->currentIndex() == 2 ? 0.5 : anchor->currentIndex();
            later([this, id, i, share, v] {
              Feature* member = model.feat(id);
              if (!member || member->p3.size() <= i) return;
              auto& pts = member->p3;
              gp_Vec axis(pts[i-1], pts[i]);
              if (axis.Magnitude() < 1e-6) return;
              const gp_Vec delta = axis * (v / axis.Magnitude() - 1);
              for (int j = 0; j < pts.size(); ++j)
                pts[j].Translate(delta * ((j < i ? 0.0 : 1.0) - share));
            });
          });
          form->addRow(f.p3.size() == 2 ? QString("ความยาว") : QString("ความยาวช่วง %1").arg(i), box);
        }
      }
      // which point of the section is on the member's line: picked on a drawing of the section as it sits
      auto anchorPad = [&](bool post) {
        QLabel* hd = new QLabel("<b>จุดยึดบนหน้าตัด</b> · คลิกจุด = จุดที่อยู่บนแนวของท่อน");
        hd->setWordWrap(true);
        form->addRow(hd);
        const QString sec = f.s("sec");
        const double roll = f.p("roll");
        AnchorPad::Src src = [this, sec, post, roll](QVector<SkShape>& loops, QRectF& box, bool& standing, double& r) {
          standing = post;
          r = roll;
          return Build::section(sec, model, nullptr, loops, box);
        };
        form->addRow(new AnchorPad(src, std::clamp(int(std::lround(f.p("anchor"))), 0, 2), std::clamp(int(std::lround(f.p("ah"))), 0, 2),
                                   [this, id, later](int av, int ah) {
                                     later([this, id, av, ah] {
                                       if (Feature* g = model.feat(id)) g->P["anchor"] = av, g->P["ah"] = ah;
                                     });
                                   }));
      };
      if (vertical) {
        num2("ความสูง", f.p3[1].Z() - f.p3[0].Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) {
          if (g.p3.size() == 2 && std::abs(v) > 1e-6) g.p3[1].SetZ(g.p3[0].Z() + v);
        });
        num2("โคนที่ระดับ", f.p3[0].Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) {
          if (g.p3.size() != 2) return;
          double h = g.p3[1].Z() - g.p3[0].Z();
          g.p3[0].SetZ(v);
          g.p3[1].SetZ(v + h);
        });
        choice("หมุนหน้าตัด", {"0°", "90°", "180°", "270°"}, int(std::round(f.p("roll") / 90.0)) & 3,
               [](Feature& g, int v) { g.P["roll"] = v * 90; });
        anchorPad(true);
      } else {
        bool level = true;
        for (const gp_Pnt& p : f.p3) level &= std::abs(p.Z() - f.p3[0].Z()) < 1e-6;
        if (level && !f.p3.isEmpty())
          num2(f.p("anchor") == 1 ? "หลังคานที่ระดับ" : "แนวที่ระดับ", f.p3[0].Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) {
            for (gp_Pnt& p : g.p3) p.SetZ(v);
          });
        choice("หมุนหน้าตัด", {"0°", "90°", "180°", "270°"}, int(std::round(f.p("roll") / 90.0)) & 3,
               [](Feature& g, int v) { g.P["roll"] = v * 90; });
        anchorPad(false);
        if (f.p3.size() >= 3)
          choice("ปลายต่อกันเป็นกรอบปิด", {"ไม่", "ใช่ (ตัดมุม 45°)"}, f.p("closed") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["closed"] = v; });
      }
      pnum("เลื่อนหน้าตัดแนวขวาง", "ox", 0, -1e5, 1e5, 1, mm);
      pnum("เลื่อนหน้าตัดแนวตั้ง", "oy", 0, -1e5, 1e5, 1, mm);
      if (g != "rc") {
        QPushButton* lib = new QPushButton("เลือกหน้าตัดจากคลัง…");
        lib->setToolTip("ดูรูปหน้าตัด น้ำหนัก กก./ม. และค่า Ix Iy แล้วเปลี่ยนหน้าตัดของชิ้นนี้");
        const int body = f.body;
        connect(lib, &QPushButton::clicked, this, [this, body] { QTimer::singleShot(0, this, [this, body] { showProfileLibrary(body); }); });
        form->addRow(lib);
        const QString sec = f.s("sec");
        Alu::SecProps sp = Alu::secProps(sec, model, Alu::densityOf(sec, g));
        if (sp.ok)
          info(QString("ความยาวรวม %1 มม. · %2 ช่วง · หน้าตัด %3 ตร.มม. · <b>%4 กก./ม.</b> · ชิ้นนี้หนัก %5 กก.")
                   .arg(num(L)).arg(std::max(0, int(f.p3.size()) - 1)).arg(num(std::round(sp.area)))
                   .arg(sp.kgm, 0, 'f', 3).arg(sp.kgm * L / 1000, 0, 'f', 2));
        else
          info(QString("ความยาวรวม %1 มม. · %2 ช่วง").arg(num(L)).arg(std::max(0, int(f.p3.size()) - 1)));
      } else {
        info(QString("ความยาวรวม %1 มม. · %2 ช่วง").arg(num(L)).arg(std::max(0, int(f.p3.size()) - 1)));
      }
      break;
    }
    case FT::Corner: {
      const Body* a = model.body(int(f.p("a")));
      const Body* b = model.body(int(f.p("b")));
      info(QString("ต่อ <b>%1</b> (ชิ้นหลัก) กับ <b>%2</b>").arg(a ? a->name : "?", b ? b->name : "?"));
      choice("แบบต่อมุม", Alu::cornerKinds(), Alu::cornerKindIndex(f.s("kind", "miter")),
             [](Feature& g, int v) { g.S["kind"] = Alu::cornerKindKey(v); });
      choice("ฉากยึด + สกรู", {"ไม่ใส่", "ใส่ด้านในมุม"}, f.p("cleat") > 0.5 ? 1 : 0, [this](Feature& g, int v) {
        g.P["cleat"] = v;
        if (v && !g.body) {
          g.body = model.addBody(nextName("ฉากยึด"), "alu_raw");
          model.body(g.body)->layer = "อุปกรณ์อลูมิเนียม";
          g.body2 = model.addBody(nextName("สกรู"), "ss_hairline");
          model.body(g.body2)->layer = "อุปกรณ์อลูมิเนียม";
        }
      });
      choice("ชิ้นหลัก (ชิ้นที่วิ่งผ่าน)", {a ? a->name : QString("ชิ้นแรก"), b ? b->name : QString("ชิ้นที่สอง")}, 0, [](Feature& g, int v) {
        if (v == 1) std::swap(g.P["a"], g.P["b"]);
      });
      Alu::CornerGeo cg = Alu::cornerGeo(model, f, model.indexOf(f.id));
      if (cg.ok) {
        auto cut = [](const Alu::EndCut& e) { return e.kind == 0 ? QString("วิ่งผ่าน") : e.kind == 2 ? QString("บากตามรูป") : QString("ตัด %1°").arg(num(e.angle)); };
        info(QString("%1: %2 · %3: %4%5").arg(a ? a->name : "?", cut(cg.cutA), b ? b->name : "?", cut(cg.cutB),
                                             cg.cleats ? QString(" · ฉากยึด %1 ตัว สกรู %2 ตัว").arg(cg.cleats).arg(cg.screws) : QString()));
      }
      break;
    }
    case FT::Plate:
      pnum("กว้าง", "w", 300, 10, 1e5, 0, mm);
      pnum("ยาว", "h", 300, 10, 1e5, 0, mm);
      pnum("หนา", "t", 12, 1, 500, 1, mm);
      pnum("น็อตแนวกว้าง", "nx", 2, 0, 20, 0, " ตัว");
      pnum("น็อตแนวยาว", "ny", 2, 0, 20, 0, " ตัว");
      pnum("ระยะรูจากขอบ", "e", 50, 5, 1e4, 0, mm);
      pnum("น็อต Ø (M)", "bd", 16, 4, 64, 0, mm);
      pnum("ความยาวน็อต", "bl", 300, 10, 3000, 0, mm);
      pnum("หมุนแผ่น", "rot", 0, -360, 360, 1, "°");
      choice("น็อต", {"ไม่ใส่ (รูอย่างเดียว)", "ใส่น็อต แหวน หัวน็อต"}, f.p("bolts", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["bolts"] = v; });
      info(QString("รูเจาะ Ø%1 มม. (น็อต + 2)").arg(num(f.p("bd", 16) + 2)));
      break;
    case FT::Weld: {
      const Body* a = model.body(f.body);
      const Body* b = model.body(f.src);
      choice("ชนิดแนวเชื่อม", {"ยังไม่ระบุ","เชื่อมมุม","เชื่อมชน","เชื่อมปลั๊ก"}, std::clamp(int(f.p("weldType")),0,3),
             [](Feature& g,int k){g.P["weldType"]=k;});
      pnum("ขนาดแนวเชื่อม","weldSize",0,0,200,1,mm);
      pnum("ความยาวรวมแนวเชื่อม","weldLength",0,0,1e6,1,mm);
      info("ข้อมูลกำกับใน Excel · 0 หมายถึงยังไม่ระบุ · ไม่สร้างเนื้อเชื่อมเพิ่ม");
      info(QString("ตัด <b>%1</b> ให้ชนผิว <b>%2</b> แล้วเชื่อมติด").arg(b ? b->name : "?", a ? a->name : "?"));
      break;
    }
    case FT::Stair: {
      const int kind = int(f.p("kind"));
      auto needGuard = [this](Feature& g) {
        if (g.p("par") > 0.5 && !g.body2) {
          g.body2 = model.addBody(nextName(int(g.p("par")) == 2 ? "ผนังราวบันได" : "ราวบันได"), int(g.p("par")) == 2 ? "plaster" : "ss_hairline");
          model.body(g.body2)->layer = "บันได";
        }
      };
      if (kind == 3) {
        pnum("รัศมีบันได", "R", 1000, 500, 3000, 0, mm);
        pnum("หมุนรวม", "sweep", 360, 90, 1080, 0, "°");
        pnum("ชานพักบนสุด", "land", 90, 0, 270, 0, "°");
        pnum("ลูกตั้งไม่เกิน", "rh", 190, 120, 250, 0, mm);
        choice("ทิศหมุนขึ้น", {"ทวนเข็มนาฬิกา", "ตามเข็มนาฬิกา"}, f.p("turn", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["turn"] = v ? -1 : 1; });
        pnum("รัศมีเสากลาง", "rp", 60, 20, 300, 0, mm);
        choice("ราว", {"ไม่มี", "ราวเหล็ก + ราวจับเกลียว"}, f.p("par", 1) > 0.5 ? 1 : 0, [needGuard](Feature& g, int v) {
          g.P["par"] = v;
          needGuard(g);
        });
      } else {
        choice("แบบ", {"บันไดตรง", "หักฉาก (L) มีชานพัก", "ตัวยู (U) มีชานพัก"}, std::clamp(kind, 0, 2), [](Feature& g, int v) { g.P["kind"] = v; });
        pnum("กว้าง", "w", 1000, 500, 5000, 0, mm);
        pnum("ลูกตั้งไม่เกิน", "rh", 175, 100, 250, 0, mm);
        pnum("ลูกนอน", "g", 250, 150, 450, 0, mm);
        choice("เลี้ยว", {"ซ้าย", "ขวา"}, f.p("turn", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["turn"] = v ? -1 : 1; });
        if (kind == 2) pnum("ช่องว่างระหว่างช่วง", "gap", 100, 0, 3000, 0, mm);
        choice("โครงสร้าง", {"คอนกรีต ท้องเรียบ", "เหล็ก ลูกนอนลอย"}, f.p("style") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["style"] = v; });
        pnum("ความหนาท้องบันได/ชานพัก", "t", 150, 80, 400, 0, mm);
        choice("ราวกันตก", {"ไม่มี", "ราวเหล็ก", "ผนังราวทึบ"}, std::clamp(int(f.p("par", 2)), 0, 2), [needGuard](Feature& g, int v) {
          g.P["par"] = v;
          needGuard(g);
        });
        pnum("ผนังราวหนา", "pt", 100, 50, 300, 0, mm);
      }
      pnum("ความสูงรวม", "H", 3000, 300, 20000, 0, mm);
      pnum("ราวสูง", "hp", 900, 300, 1500, 0, mm);
      num2("ตีนบันไดที่ระดับ", f.pl.o.Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) { g.pl.o.SetZ(v); });
      const double H = f.p("H", 3000), rh = f.p("rh", kind == 3 ? 190 : 175);
      const int n = std::max(kind == 3 ? 3 : 2, int(std::lround(H / std::max(kind == 3 ? 120.0 : 100.0, rh))));
      info(QString("%1 ขั้น · ลูกตั้งจริง %2 มม.%3").arg(n).arg(H / n, 0, 'f', 1)
               .arg(kind == 3 ? QString() : QString(" · 2 × ลูกตั้ง + ลูกนอน = %1 (ควร 600-640)").arg(2 * H / n + f.p("g", 250), 0, 'f', 0)));
      break;
    }
    case FT::Opening: {
      const int kind = int(f.p("kind"));
      choice("แบบ", Build::openingKinds(), kind, [this](Feature& g, int v) {
        g.P["kind"] = v;
        if (v <= 1 && !g.body3) {
          g.body3 = model.addBody(nextName("บานประตู"), "teak");
          model.body(g.body3)->layer = "ประตูหน้าต่าง";
        }
      });
      pnum("กว้าง", "w", 900, 300, 8000, 0, mm);
      pnum("สูง", "h", 2000, 300, 5000, 0, mm);
      num2("ขอบล่างที่ระดับ", f.pl.o.Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) { g.pl.o.SetZ(v); });
      pnum("เลื่อนตามแนวผนัง", "off", 0, -1e5, 1e5, 0, mm);
      pnum("ผนังหนา", "wt", 200, 50, 2000, 0, mm);
      pnum("วงกบ หน้ากว้าง", "fw", 50, 20, 150, 1, mm);
      pnum("วงกบ ลึก", "fd", 100, 30, 300, 1, mm);
      pnum("กระจกหนา", "gl", 6, 3, 30, 0, mm);
      choice("วงกบอยู่", {"กลางผนัง", "ชิดผิวนอก", "ชิดผิวใน"}, std::clamp(int(f.p("pos")), 0, 2), [](Feature& g, int v) { g.P["pos"] = v; });
      auto needLeaf = [this](Feature& g) {
        if (!g.body3) {
          g.body3 = model.addBody(nextName("บานและอุปกรณ์"), "alu_black");
          model.body(g.body3)->layer = "ประตูหน้าต่าง";
        }
      };
      choice("แบ่งช่อง", {"ตามแบบที่เลือก", "แบ่งช่องเอง (เสากลาง คานกลาง ชนิดแต่ละช่อง)"}, Alu::hasGrid(f) ? 1 : 0, [needLeaf](Feature& g, int v) {
        if (v) {
          Alu::setGrid(g, Alu::gridOf(g));
          needLeaf(g);
        } else {
          for (const char* k : {"grid", "rows", "cols", "cells"}) g.S.remove(k);
        }
      });
      if (Alu::hasGrid(f)) {
        const Alu::Grid gr = Alu::gridOf(f);
        auto join = [](const QVector<double>& v) {
          QStringList l;
          for (double x : v) l << num(x);
          return l.join(", ");
        };
        text("คานกลางที่ระดับ", join(gr.rows), "ระยะจากล่างวงกบ (มม.) คั่นด้วย , เช่น 900, 2100 · เว้นว่าง = ไม่มีคานกลาง",
             [](Feature& g, const QString& v) { g.S["rows"] = v; });
        for (int r = gr.rows.size(); r >= 0; --r) {
          const QString row = gr.rows.isEmpty() ? QString() : QString("แถว %1 ").arg(r + 1);
          text(row + "เสากลางที่", join(gr.cols[r]), "ระยะจากซ้ายวงกบ (มม.) คั่นด้วย , เช่น 600, 1200 · เว้นว่าง = ช่องเดียว", [r](Feature& g, const QString& v) {
            QStringList cols = g.s("cols").split('|');
            while (cols.size() <= r) cols << QString();
            cols[r] = QString(v).replace(" ", "");
            g.S["cols"] = cols.join("|");
          });
          for (int c = 0; c < gr.cells[r].size(); ++c) {
            const int k = std::max(0, int(Alu::cellCodes().indexOf(gr.cells[r][c])));
            choice(QString("  %1ช่อง %2").arg(row).arg(c + 1), Alu::cellNames(), k, [r, c, needLeaf](Feature& g, int v) {
              Alu::Grid q = Alu::gridOf(g);
              if (r < q.cells.size() && c < q.cells[r].size()) q.cells[r][c] = Alu::cellCodes().value(v, "F");
              Alu::setGrid(g, q);
              needLeaf(g);
            });
          }
        }
        QPushButton* eq = new QPushButton("จัดเสากลาง/คานกลางให้ห่างเท่ากัน");
        connect(eq, &QPushButton::clicked, this, [this, id, later] {
          later([this, id] {
            if (Feature* g = model.feat(id)) Alu::gridSpread(*g);
          });
        });
        form->addRow(eq);
        info("แบ่งช่องด้วยการคลิกบนกรอบได้ที่เครื่องมือ 'แบ่งช่อง' · บานพับ มือจับ ล็อค ยางขึ้นใน 'รายการผลิต' เอง");
      } else {
        info("ช่องในผนังเจาะให้อัตโนมัติ · ลบขั้นนี้ ช่องผนังก็ปิดคืน · แบ่งช่องด้วยเครื่องมือ 'แบ่งช่อง' · ดูความยาวใน 'รายการผลิต'");
      }
      break;
    }
    case FT::Clad:
      pnum("แผ่นหนา", "t", 4, 1, 50, 1, mm);
      pnum("ห่างจากผิว (โครงเคร่า)", "gap", 0, 0, 300, 0, mm);
      pnum("ร่องรอยต่อ", "jw", 10, 0, 40, 0, mm);
      pnum("แบ่งแผ่นทุก (ตามยาว)", "pw", 1220, 0, 6000, 0, mm);
      pnum("แบ่งแผ่นทุก (ตามสูง)", "ph", 0, 0, 6000, 0, mm);
      choice("ด้านบน (ทับหลัง)", {"ไม่หุ้ม", "หุ้ม"}, f.p("top", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["top"] = v; });
      choice("ใต้ท้อง", {"ไม่หุ้ม", "หุ้ม"}, f.p("bot") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["bot"] = v; });
      info("แผ่นตามรูปทรงจริงของชิ้น: โค้ง เอียง ปลายตัวยู · ชิ้นข้างในเปลี่ยน แผ่นหุ้มตามให้เอง");
      break;
    case FT::Slab:
      num2("ความหนา", f.th, 10, 5000, 0, mm, [](Feature& g, double v) { g.th = v; });
      num2("ผิวบนที่ระดับ", f.pl.o.Z(), -1e6, 1e6, 0, mm, [](Feature& g, double v) { g.pl.o.SetZ(v); });
      pnum("คานขอบ กว้าง (0 = ไม่มี)", "bw", 0, 0, 5000, 0, mm);
      pnum("คานขอบ ลึกจากผิวบน", "bd", 0, 0, 5000, 0, mm);
      break;
    case FT::Drop:
      pnum("ระยะดรอป", "d", 50, 1, 5000, 0, mm);
      pnum("ความหนาพื้นส่วนที่ดรอป", "t", 150, 10, 5000, 0, mm);
      break;
    case FT::Roof: {
      choice("แบบหลังคา", Build::roofKinds(), f.p("kind") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["kind"] = v; });
      pnum("กว้าง (ตามแกน X ของผัง)", "w", 8000, 500, 1e6, 0, mm);
      pnum("ยาว", "d", 12000, 500, 1e6, 0, mm);
      choice("แนวสันหลังคา", {"ตามด้านยาว", "ตามแกน X", "ตามแกน Y"}, std::clamp(int(f.p("dir")), 0, 2), [](Feature& g, int v) { g.P["dir"] = v; });
      pnum("องศาลาด", "sl", 15, 2, 60, 1, "°");
      pnum("ระยะโครงถัก", "ts", 3000, 500, 1e4, 0, mm);
      pnum("ช่องโครงถัก (ระยะเสาค้ำ)", "pw", 1200, 400, 3000, 0, mm);
      pnum("ความลึกโครงถักที่หัวเสา", "hd", 200, 0, 2000, 0, mm);
      pnum("ระยะแป", "ps", 1000, 300, 3000, 0, mm);
      pnum("ชายคา", "oh", 600, 0, 3000, 0, mm);
      pnum("ยื่นหน้าจั่ว", "og", 300, 0, 3000, 0, mm);
      text("หน้าตัดคอร์ดโครงถัก", f.s("tc", "C 100x50x20x2.3"), "เช่น C 100x50x20x2.3", [](Feature& g, const QString& v) { g.S["tc"] = v; });
      text("หน้าตัดเสาค้ำ / ค้ำยัน", f.s("tw", "C 75x45x15x2.3"), "เช่น C 75x45x15x2.3", [](Feature& g, const QString& v) { g.S["tw"] = v; });
      text("หน้าตัดแป", f.s("pu", "C 100x50x20x2.3"), "เช่น C 100x50x20x2.3", [](Feature& g, const QString& v) { g.S["pu"] = v; });
      pnum("แผ่นหลังคาหนา", "st", 0.5, 0.3, 5, 2, mm);
      choice("ลอนแผ่นหลังคา", {"ไม่มีลอน", "มีลอน"}, f.p("rib", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["rib"] = v; });
      pnum("ระยะลอน", "rs", 250, 100, 1000, 0, mm);
      break;
    }
    case FT::Gutter: {
      pnum("รางน้ำกว้าง", "gw", 150, 60, 1000, 0, mm);
      pnum("รางน้ำลึก", "gd", 150, 60, 1000, 0, mm);
      pnum("ความหนาแผ่นราง", "gt", 1.2, 0.4, 5, 1, mm);
      pnum("ระยะโครงรับราง", "bs", 1000, 300, 3000, 0, mm);
      text("หน้าตัดโครงรับราง", f.s("fs", "BOX 40x40x2"), "เช่น BOX 40x40x2 หรือ L 40x40x4", [](Feature& g, const QString& v) { g.S["fs"] = v; });
      choice("ด้านราง", {"ออกด้านซ้ายของแนว", "ออกด้านขวาของแนว"}, f.p("side", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["side"] = v == 0 ? 1 : -1; });
      break;
    }
    case FT::Curtain: {
      const bool unit = f.p("sys") > 0.5;
      const Build::CwLayout L = Build::curtainLayout(f, model);
      if(f.p("supportBody")>0) {
        info("ผนังตามแนวคาน · แก้ระยะจากคานได้ที่นี่");
        pnum("เยื้องข้าง", "supportY", 0,-1e6,1e6,2,mm);
        pnum("ต่างระดับ", "supportZ", 0,-1e6,1e6,2,mm);
        pnum("เยื้องต้นตามแนว", "supportA", 0,-1e6,1e6,2,mm);
        pnum("เยื้องปลายตามแนว", "supportB", 0,-1e6,1e6,2,mm);
      }
      // clear sections, each folds away (remembered while the program runs)
      // sections stay folded until clicked open (the one for what was just clicked on the wall opens by itself),
      // and stay as they were left
      static QSet<QString> shut, opened;
      bool inBox = false;
      auto head = [&](const QString& title, const QString& key) {
        if (!inBox) propsLay->addLayout(form);
        inBox = true;
        const bool open = key.startsWith("cw.pick") ? !shut.contains(key) : opened.contains(key);
        QToolButton* b = new QToolButton;
        b->setText(title);
        b->setCheckable(true);
        b->setChecked(open);
        b->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
        b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        b->setObjectName("secHead");
        b->setStyleSheet("QToolButton#secHead{font-weight:600;border:none;border-bottom:1px solid #c9ced6;padding:7px 2px 5px 2px;text-align:left;}");
        QWidget* box = new QWidget;
        box->setVisible(open);
        form = new QFormLayout(box);
        form->setContentsMargins(6, 2, 0, 8);
        form->setRowWrapPolicy(QFormLayout::WrapLongRows);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        connect(b, &QToolButton::toggled, box, [b, box, key](bool on) {
          box->setVisible(on);
          b->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
          if (on) shut.remove(key), opened.insert(key);
          else shut.insert(key), opened.remove(key);
        });
        propsLay->addWidget(b);
        propsLay->addWidget(box);
      };
      // buttons that start a tool on this wall
      auto toolRow = [&](const QVector<QPair<QString, std::function<void()>>>& bs) {
        QWidget* w = new QWidget;
        QHBoxLayout* h = new QHBoxLayout(w);
        h->setContentsMargins(0, 0, 0, 0);
        h->setSpacing(4);
        for (const auto& b : bs) {
          QPushButton* p = new QPushButton(b.first);
          p->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
          p->setToolTip(b.first);
          auto fn = b.second;
          connect(p, &QPushButton::clicked, this, [this, fn] { QTimer::singleShot(0, this, fn); });
          h->addWidget(p);
        }
        form->addRow(w);
      };
      auto divide = [this](int mode) {
        return [this, mode] {
          view->tp["div.mode"] = mode;
          setTool(Tool::Divide);
        };
      };
      auto setDirect = [this, id](std::function<void(Feature&)> fn, const QString& what) {
        Feature* g0 = model.feat(id);
        if (!g0) return;
        Feature g = *g0;
        fn(g);
        emit view->editFeature(g, what);
      };

      // ---- the pane / transom clicked with Select (or picked by the divide tool)
      if (view->cwSelF == f.id && view->cwBrkK < 0 && view->cwSelUp) {
        head("เสาที่คลิก", "cw.picku");
        info("Delete = ลบเสานี้ (ช่องซ้ายและขวารวมเป็นช่องเดียว กระจกต่อเป็นแผ่นเดียว) · เสาริม / เสามุมลบไม่ได้ · Ctrl+Z ย้อน");
        const double us = view->cwUpS, uz = view->cwUpZ;
        // a short upright: stretched / shrunk over cells, or made a mullion the full height; a mullion made one in this
        // cell only
        int inBay = 0;
        const int cells = Build::curtainUprightCells(f, model, us, uz, &inBay);
        auto act = [this, setDirect, us, uz](std::function<bool(Feature&, QString*)> fn) {
          QString w;
          Feature probe = *model.feat(view->cwSelF);
          if (!fn(probe, &w)) {
            toast(w.isEmpty() ? QString("ทำไม่ได้") : w, true);
            return;
          }
          view->cwSelF = 0, view->cwSelUp = false;
          setDirect([fn](Feature& g) { fn(g, nullptr); }, w);
        };
        if (cells > 0) {
          info(cells > 1 ? QString("เสายืดผ่าน %1 ช่อง (จาก %2 ช่องในแนวนี้) · ทรานซัมระหว่างทางขาดที่เสา").arg(cells).arg(inBay)
                         : QString("เสาย่อยในช่องเดียว (แนวนี้มี %1 ช่อง) · ยืดขึ้น / ลงผ่านทรานซัมได้").arg(inBay));
          auto st = [this, act, us, uz](int down, int up) {
            return [this, act, us, uz, down, up] {
              act([this, us, uz, down, up](Feature& g, QString* w) { return Build::curtainStretchUpright(g, model, us, uz, down, up, w); });
            };
          };
          toolRow({{"ยืดขึ้น 1 ช่อง", st(0, 1)}, {"หดบนลง 1 ช่อง", st(0, -1)}});
          toolRow({{"ยืดลง 1 ช่อง", st(1, 0)}, {"หดล่างขึ้น 1 ช่อง", st(-1, 0)}});
          toolRow({{"ยืดเต็มแนว (ทุกช่อง ยังเป็นเสาย่อย)", st(inBay, inBay)},
                   {"ทำเป็นเสาเต็มความสูง", [this, act, us, uz] {
                      act([this, us, uz](Feature& g, QString* w) { return Build::curtainUprightFull(g, model, us, uz, w); });
                    }}});
        } else {
          for(int side=0; side<L.sides.size(); ++side) {
            const auto& face=L.sides[side];
            for(int k=1;k+1<face.pos.size();++k) {
              if(std::abs(face.s+face.pos[k]-us)>L.wM/2+8)continue;
              const double lo=face.pos[k-1]+L.wM+21,hi=face.pos[k+1]-L.wM-21;
              if(lo>=hi)continue;
              info("ปรับเสาเต็มความสูงโดยคงลำดับช่อง · เมื่อกำหนดตำแหน่งเอง เสากลางด้านนี้จะตรึงระยะจากต้นด้าน");
              num2("ศูนย์เสาจากต้นด้าน",face.pos[k],lo,hi,2,mm,[this,side,k,base=face.s](Feature& g,double value){
                if(Workshop::mullion(g,model,side,k,value,false))view->cwUpS=base+value;
                else toast("ตำแหน่งชนแนวเสาย่อยหรือช่องแคบเกินไป",true);
              });
              toolRow({{"แบ่งช่องด้านนี้เท่ากัน", [this,act,side,k]{
                act([this,side,k](Feature& g,QString* note){
                  bool ok=Workshop::mullion(g,model,side,k,0,true);
                  if(note)*note=ok?"แบ่งช่องเท่ากันแล้ว":"ตรวจแนวเสาย่อยและระยะช่อง";
                  return ok;
                });
              }}});
            }
          }
          toolRow({{"ทำเป็นเสาย่อยเฉพาะช่องนี้ (แล้วยืดได้)", [this, act, us, uz] {
                      act([this, us, uz](Feature& g, QString* w) { return Build::curtainUprightToCell(g, model, us, uz, w); });
                    }}});
          // this mullion's own ends: cut it to sit on the beam under it / stop under the one over it, or levels by hand
          int msd = -1, mk = -1;
          if (!L.unit && Build::mullionAt(L, us, msd, mk) && std::abs(us - (L.sides[msd].s + L.sides[msd].pos[mk])) <= L.wM / 2 + 8) {
            const double base = Build::curtainBase(f), lo = L.mullLo(msd, mk), hi = L.mullHi(msd, mk);
            const bool own = L.mendAt(msd, mk) != nullptr;
            info(QString("ปลายเสาต้นนี้: ล่าง %1 · บน %2 · ยาว %3 มม.%4 · คลิกเสาตรงเหนือคานแล้วกด \"นั่งบนคาน\" โปรแกรมหาคาน / พื้นใต้จุดที่คลิกเอง")
                     .arg(Build::levelText(lo + base), Build::levelText(hi + base))
                     .arg(hi - lo, 0, 'f', 0)
                     .arg(own ? " (ตั้งเฉพาะต้นนี้)" : " (ตามผนัง)"));
            auto sup = [this, act, us, uz](bool bottom) {
              return [this, act, us, uz, bottom] {
                act([this, us, uz, bottom](Feature& g, QString* w) { return Build::curtainMullToSupport(g, model, us, uz, bottom, w); });
              };
            };
            toolRow({{"ตัดล่าง: นั่งบนคาน / พื้นที่อยู่ใต้", sup(true)}, {"ตัดบน: ชนใต้คานที่อยู่เหนือ", sup(false)}});
            num2("ปลายล่างเสาต้นนี้ (ระดับ)", lo + base, -1e5, 1e5, 0, mm, [this, us, base](Feature& g, double v) {
              QString w;
              if (!Build::curtainMullEnds(g, model, us, v - base, NAN, &w)) toast(w, true);
            });
            num2("ปลายบนเสาต้นนี้ (ระดับ)", hi + base, -1e5, 1e5, 0, mm, [this, us, base](Feature& g, double v) {
              QString w;
              if (!Build::curtainMullEnds(g, model, us, NAN, v - base, &w)) toast(w, true);
            });
            if (own)
              toolRow({{"คืนปลายเสาต้นนี้ตามผนัง", [this, act, us] {
                          act([this, us](Feature& g, QString* w) {
                            const bool ok = Build::curtainMullEnds(g, model, us, NAN, NAN, w);
                            if (ok && w) *w = "ปลายเสาต้นนี้กลับไปตามผนังแล้ว";
                            return ok;
                          });
                        }}});
          }
        }
        toolRow({{"ลบเสานี้", [this, setDirect, us, uz] {
                    QString w;
                    Feature probe = *model.feat(view->cwSelF);
                    if (!Build::curtainRemoveUpright(probe, model, us, uz, &w)) {
                      toast(w.isEmpty() ? QString("ลบเสานี้ไม่ได้") : w, true);
                      return;
                    }
                    view->cwSelF = 0, view->cwSelUp = false;
                    setDirect([us, uz, this](Feature& g) { Build::curtainRemoveUpright(g, model, us, uz, nullptr); }, w);
                  }}});
      }
      if (view->cwSelF == f.id && view->cwBrkK < 0 && view->cwSelPane) {
        head("กระจกที่คลิก", "cw.pickg");
        const int sd = view->cwSelSide, bay = view->cwSelBay;
        const double org = view->cwSelOrg;
        info(QString("ด้าน %1 ช่องที่ %2 · ล่างบานที่ %3 · Delete = ลบกระจกบานนี้").arg(sd + 1).arg(bay + 1).arg(Build::levelText(org + Build::curtainBase(f))));
        {
          // a point in the middle of this cell (for the split / open buttons)
          const Build::CwLayout L = Build::curtainLayout(f, model);
          double ms = 0, mz = org + 100;
          if (sd >= 0 && sd < L.sides.size() && bay + 1 < L.sides[sd].pos.size()) {
            const Build::CwSide& S = L.sides[sd];
            ms = S.s + (S.pos[bay] + S.pos[bay + 1]) / 2;
            const QVector<Build::CwCut> cc = L.cuts(sd, bay, -1);
            for (int j = 0; j + 1 < cc.size(); ++j)
              if (std::abs(cc[j].org - org) < 1) mz = (cc[j].zL + cc[j].zR + cc[j + 1].zL + cc[j + 1].zR) / 4;
          }
          toolRow({{"แบ่งช่องนี้ซ้าย-ขวา", [this, setDirect, ms, mz] {
                      Feature probe = *model.feat(view->cwSelF);
                      QString w;
                      if (!Build::curtainAddUpright(probe, model, ms, mz, true, 0, 0, 0, &w)) {
                        toast(w, true);
                        return;
                      }
                      view->cwSelF = 0, view->cwSelPane = false;
                      setDirect([this, ms, mz](Feature& g) { Build::curtainAddUpright(g, model, ms, mz, true, 0, 0, 0, nullptr); }, w);
                    }},
                   {"เปิดช่องโล่ง (เอาคานล่างออกด้วย)", [this, setDirect, ms, mz] {
                      view->cwSelF = 0, view->cwSelPane = false;
                      setDirect([this, ms, mz](Feature& g) { Build::curtainOpenCell(g, model, ms, mz, true, nullptr); }, "เปิดช่องโล่งแล้ว");
                    }}});
        }
        {
          // this pane's own glass (or the wall's)
          const Build::CwLayout pl = Build::curtainLayout(f, model);
          const Build::GlassSpec pg = pl.glassAt(sd, bay, org);
          bool own = false;
          for (const auto& q : pl.paneGlass) own = own || (q.side == sd && q.bay == bay && std::abs(q.org - org) < 1);
          info(own ? "บานนี้ตั้งกระจกแยกจากผนัง" : "บานนี้ใช้กระจกตามผนัง · เปลี่ยนด้านล่างเพื่อใช้กระจกอื่นเฉพาะบานนี้");
          glassRows(form, this, pg, [setDirect, sd, bay, org](const Build::GlassSpec& gs) {
            setDirect([sd, bay, org, gs](Feature& g) { Build::curtainSetPaneGlass(g, sd, bay, org, &gs); }, "เปลี่ยนกระจกบานนี้ " + gs.label());
          });
          toolRow({{"ทั้งแนวตั้งใช้กระจกแบบนี้", [this, setDirect, sd, bay, id, pg] {
                      const Feature* g0 = model.feat(id);
                      if (!g0) return;
                      const Build::CwLayout c = Build::curtainLayout(*g0, model);
                      setDirect(
                          [c, sd, bay, pg](Feature& g) {
                            for (const Build::CwLayout::Pane& p : c.panes(true))
                              if (p.side == sd && p.bay == bay) Build::curtainSetPaneGlass(g, sd, bay, p.org, c.glass == pg ? nullptr : &pg);
                          },
                          "กระจกทั้งแนวตั้ง " + pg.label());
                    }},
                   {"คืนตามผนัง", [setDirect, sd, bay, org] {
                      setDirect([sd, bay, org](Feature& g) { Build::curtainSetPaneGlass(g, sd, bay, org, nullptr); }, "บานนี้ใช้กระจกตามผนัง");
                    }}});
        }
        toolRow({{"ลบบานนี้", [this, setDirect, sd, bay, org] {
                    view->cwSelF = 0;
                    setDirect([sd, bay, org](Feature& g) { Build::curtainSetPane(g, sd, bay, org, false); }, "ลบกระจกบานนี้");
                  }},
                 {"ลบทั้งแนวตั้ง", [this, setDirect, sd, bay, id] {
                    const Feature* g0 = model.feat(id);
                    if (!g0) return;
                    const Build::CwLayout c = Build::curtainLayout(*g0, model);
                    view->cwSelF = 0;
                    setDirect(
                        [c, sd, bay](Feature& g) {
                          for (const Build::CwLayout::Pane& p : c.panes())
                            if (p.side == sd && p.bay == bay) Build::curtainSetPane(g, sd, bay, p.org, false);
                        },
                        "ลบกระจกทั้งช่องแนวตั้ง");
                  }}});
      } else if (view->cwSelF == f.id && view->cwBrkK < 0 && view->cwSelVent) {
        head("บาน / ประตูที่คลิก", "cw.pickv");
        if (!ventEditor(f.id, view->cwSelSide, view->cwSelBay, view->cwSelOrg, form)) info("คลิกที่บานหรือประตูของผนังนี้เพื่อแก้");
      } else if (view->cwSelF == f.id && view->cwBrkK < 0) {
        head("ทรานซัมที่คลิก", "cw.pick");
        if (!transomEditor(f.id, view->cwSelSide, view->cwSelBay, view->cwSelOrg, form)) info("คลิกที่ทรานซัมของผนังนี้เพื่อแก้ทีละตัว");
      }

      // ---- the system
      head("ระบบ", "cw.sys");
      choice("ระบบ", {"สติ๊ก (เหล็กฉากยึด)", "ยูนิไทซ์ (ขอเกี่ยว)"}, unit ? 1 : 0, [](Feature& g, int v) {
        g.P["sys"] = v;
        g.P.remove("gs");
        g.S.remove("m");
      });
      if (!unit) {
        choice("ชนิดผนังสติ๊ก", {"4-sided (กระจกยึดซิลิโคนโครงสร้าง)", "stick cover (เพรสเชอร์เพลท + ฝาครอบ)"}, L.sty,
               [](Feature& g, int v) { g.P["sty"] = v; g.P.remove("notch"); });
        choice("ทรานซัมบากจมูกชนจมูกเสา", {"ไม่บาก (ชนข้างเสา)", "บาก"}, L.notch ? 1 : 0, [](Feature& g, int v) { g.P["notch"] = v; });
        if (L.sty == 1) {
          pnum("เพรสเชอร์เพลท กว้าง", "ppw", 50, 20, 200, 0, mm);
          pnum("เพรสเชอร์เพลท หนา", "ppt", 3, 1, 20, 1, mm);
          pnum("ฝาครอบลึก", "capd", 15, 3, 200, 0, mm);
          pnum("ยางอัดกระจก", "gk", 3, 0, 30, 1, mm);
        }
      }
      {
        // the whole height to the mullions' ends: with what they stand out under the bottom and over the top transom
        const double me = unit ? 0.0 : std::max(0.0, f.p("me0")) + std::max(0.0, f.p("me1"));
        num2(me > 0.5 ? "ความสูงรวม (รวมเสายื่น)" : "ความสูงรวม", f.h + me, 300 + me, 1e6, 0, mm,
             [me](Feature& g, double v) { g.h = std::max(300.0, v - me); });
        if (me > 0.5)
          info(QString("กรอบถึงทรานซัมบน %1 มม. · เสายื่นใต้ทรานซัมล่าง %2 · เหนือทรานซัมบน %3 มม.")
                   .arg(f.h, 0, 'f', 0).arg(f.p("me0"), 0, 'f', 0).arg(f.p("me1"), 0, 'f', 0));
      }
      {
        // floor levels (from ±0.00): each its own row, change or take out, add more (a wall 20 m high, floors not alike);
        // they split the mullions, carry the brackets and set the span in the wind check
        const double base = Build::curtainBase(f), H = std::max(300.0, f.h);
        const QVector<double> fl = Build::curtainFloors(f);
        auto setFloors = [](Feature& g, QVector<double> v) {
          std::sort(v.begin(), v.end());
          QStringList s;
          for (double z : v)
            if (z > 1) s << QString::number(std::round(z), 'f', 0);
          g.P["lvlset"] = 1;
          g.S["lvls"] = s.join(", ");
        };
        QLabel* b0 = new QLabel(QString("%1 (ฐานผนัง)").arg(Build::levelText(base)));
        form->addRow("ระดับชั้น 1", b0);
        for (int k = 1; k < fl.size(); ++k) {
          QWidget* w = new QWidget;
          QHBoxLayout* h = new QHBoxLayout(w);
          h->setContentsMargins(0, 0, 0, 0);
          QDoubleSpinBox* zb = new QDoubleSpinBox;
          zb->setRange(base + 100, base + H - 100);
          zb->setDecimals(0);
          zb->setSuffix(mm);
          zb->setValue(base + fl[k]);
          zb->setKeyboardTracking(false);
          zb->setToolTip(QString("ระดับพื้นชั้น %1 อ้างอิง ±0.00 · ชั้นล่างสูง %2 มม.").arg(k + 1).arg(fl[k] - fl[k - 1], 0, 'f', 0));
          QToolButton* x = new QToolButton;
          x->setText("✕");
          x->setToolTip("ลบระดับชั้นนี้");
          h->addWidget(zb, 1);
          h->addWidget(x);
          connect(zb, &QDoubleSpinBox::valueChanged, this, [setDirect, setFloors, fl, k, base](double v) {
            QVector<double> nv = fl;
            nv[k] = v - base;
            setDirect([setFloors, nv](Feature& g) { setFloors(g, nv); }, "เลื่อนระดับชั้น");
          });
          connect(x, &QToolButton::clicked, this, [setDirect, setFloors, fl, k] {
            QVector<double> nv = fl;
            nv.remove(k);
            setDirect([setFloors, nv](Feature& g) { setFloors(g, nv); }, "ลบระดับชั้น");
          });
          form->addRow(QString("ระดับชั้น %1").arg(k + 1), w);
        }
        QPushButton* addF = new QPushButton("+ เพิ่มระดับชั้น");
        addF->setToolTip("เพิ่มชั้นถัดไปสูงเท่าชั้นบนสุด (ถ้าเกินความสูงผนัง: ใส่กลางช่วงที่สูงที่สุด) · ตั้งความสูงรวมก่อน เช่น 20,000 มม.");
        connect(addF, &QPushButton::clicked, this, [setDirect, setFloors, fl, H, fh = f.p("fh", 3500)] {
          const double step = fl.size() >= 2 ? fl.last() - fl[fl.size() - 2] : std::min(fh, H / 2);
          double z = fl.last() + step;
          if (z > H - 100) {
            QVector<double> v = fl;
            v << H;
            double gap = 0;
            for (int i = 0; i + 1 < v.size(); ++i)
              if (v[i + 1] - v[i] > gap) gap = v[i + 1] - v[i], z = std::round((v[i] + v[i + 1]) / 2 / 10) * 10;
          }
          QVector<double> nv = fl;
          nv << z;
          setDirect([setFloors, nv](Feature& g) { setFloors(g, nv); }, "เพิ่มระดับชั้น");
        });
        form->addRow("", addF);
        info(QString("%1 ชั้น · ระดับชั้นใช้แบ่งท่อนเสา วางขาเหล็กยึด และเป็นช่วงเสาในการคำนวณแรงลม").arg(fl.size()));
      }
      choice("ด้านในอาคาร", {"ซ้ายของแนว", "ขวาของแนว"}, f.p("side", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["side"] = v == 0 ? 1 : -1; });

      // ---- mullions and the bays between them
      head("เสา (มัลเลียน) · แบ่งช่อง", "cw.mul");
      static const QStringList lays{"หารเท่ากัน", "ตามระยะเสา · เศษแบ่ง 2 ข้าง (vary ซ้าย-ขวา)", "ตามระยะเสา · เศษไว้ช่องซ้าย (vary ซ้าย)",
                                    "ตามระยะเสา · เศษไว้ช่องขวา (vary ขวา)"};
      const int lay = std::clamp(int(std::lround(f.p("lay", 0))), 0, 3);
      choice("แบ่งช่อง", lays, lay, [](Feature& g, int v) { g.P["lay"] = v; });
      pnum("ระยะเสา", "sp", 1500, 200, 1e5, 0, mm);
      pnum("จำนวนช่อง (0 = ตามระยะเสา)", "nb", 0, 0, 500, 0, " ช่อง");
      // end bays of a set width; the rest goes to the bays that vary (or is divided equally)
      pnum("ช่องซ้ายสุดกว้าง (0 = ไม่กำหนด)", "first", 0, 0, 1e5, 0, mm);
      pnum("ช่องขวาสุดกว้าง (0 = ไม่กำหนด)", "last", 0, 0, 1e5, 0, mm);
      {
        // each side's bays as they come out
        QStringList rows;
        for (int i = 0; i < L.sides.size(); ++i) {
          const Build::CwSide& S = L.sides[i];
          QStringList w;
          for (int k = 0; k + 1 < S.pos.size(); ++k) w << num(std::round(S.pos[k + 1] - S.pos[k]));
          QStringList packed;
          for (int k = 0; k < w.size();) {
            int n = 1;
            while (k + n < w.size() && w[k + n] == w[k]) ++n;
            packed << (n > 1 ? QString("%1×%2").arg(w[k]).arg(n) : w[k]);
            k += n;
          }
          rows << QString("ด้าน %1 (ยาว %2): %3").arg(i + 1).arg(num(std::round(S.L))).arg(packed.join(" · "));
        }
        info(rows.join("<br>"));
      }
      if (f.pts.size() >= 3) {
        // a corner wall: each side its own spacing / number / way of dividing
        for (int i = 0; i + 1 < f.pts.size(); ++i) {
          const QString si = QString::number(i);
          QWidget* w = new QWidget;
          QHBoxLayout* h = new QHBoxLayout(w);
          h->setContentsMargins(0, 0, 0, 0);
          h->setSpacing(4);
          QComboBox* lc = new QComboBox;
          lc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
          lc->setMinimumContentsLength(4);
          lc->addItems({"ตามผนัง", "เท่ากัน", "vary 2 ข้าง", "vary ซ้าย", "vary ขวา"});
          lc->setCurrentIndex(f.p("lay." + si, -1) < 0 ? 0 : int(std::lround(f.p("lay." + si))) + 1);
          lc->setToolTip("วิธีแบ่งช่องของด้านนี้");
          QDoubleSpinBox* sb = new QDoubleSpinBox;
          sb->setRange(0, 1e5);
          sb->setDecimals(0);
          sb->setSpecialValueText("ระยะเดิม");
          sb->setSuffix(mm);
          sb->setValue(f.p("sp." + si, 0));
          sb->setKeyboardTracking(false);
          sb->setToolTip("ระยะเสาของด้านนี้ (0 = ตามผนัง)");
          QSpinBox* nb = new QSpinBox;
          nb->setRange(-1, 500);
          nb->setSpecialValueText("เดิม");
          nb->setSuffix(" ช่อง");
          nb->setValue(f.p("nb." + si, -1) < 0 ? -1 : int(std::lround(f.p("nb." + si))));
          nb->setKeyboardTracking(false);
          nb->setToolTip("จำนวนช่องของด้านนี้ (−1 = ตามผนัง, 0 = ตามระยะเสา)");
          for (QWidget* x : {static_cast<QWidget*>(lc), static_cast<QWidget*>(sb), static_cast<QWidget*>(nb)}) x->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
          h->addWidget(lc, 4);
          h->addWidget(sb, 4);
          h->addWidget(nb, 3);
          auto later2 = [this, id](std::function<void(Feature&)> fn) {
            QTimer::singleShot(0, this, [this, id, fn] {
              pushUndo();
              if (Feature* g = model.feat(id)) fn(*g);
              rebuild();
            });
          };
          connect(lc, &QComboBox::activated, this, [later2, si](int v) {
            later2([si, v](Feature& g) {
              if (v == 0) g.P.remove("lay." + si);
              else g.P["lay." + si] = v - 1;
            });
          });
          connect(sb, &QDoubleSpinBox::valueChanged, this, [later2, si](double v) {
            later2([si, v](Feature& g) {
              if (v < 200) g.P.remove("sp." + si);
              else g.P["sp." + si] = v;
            });
          });
          connect(nb, &QSpinBox::valueChanged, this, [later2, si](int v) {
            later2([si, v](Feature& g) {
              if (v < 0) g.P.remove("nb." + si);
              else g.P["nb." + si] = v;
            });
          });
          QLabel* t = new QLabel(QString("ด้าน %1 · แบ่ง · ระยะเสา · จำนวนช่อง").arg(i + 1));
          t->setStyleSheet("color:#555;");
          form->addRow(t);
          form->addRow(w);
        }
      }
      section("มัลเลียน", "m", "mullion", unit ? "MUL 75x200x3" : "MUL 65x150x2.5");
      static const QStringList turns{"0°", "90°", "180°", "270°"};
      choice("หมุนหน้าตัดมัลเลียน", turns, (int(std::lround(f.p("mrot") / 90.0)) % 4 + 4) % 4, [](Feature& g, int v) { g.P["mrot"] = v * 90; });
      choice("กลับด้านมัลเลียน", {"ปกติ", "กลับซ้าย ↔ ขวา"}, f.p("mflip") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["mflip"] = v; });
      if (!unit) {
        // a nose drawn in the profile: used as it is (none added), turned to the glass, transoms notched to it
        choice("จมูกของหน้าตัด", {"ตามที่วาด", "หันเข้าหากระจกอัตโนมัติ"}, f.p("nauto", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["nauto"] = v; });
        if (L.noseM > 0)
          info(QString("ใช้จมูกของหน้าตัดมัลเลียน: ยื่น %1 กว้าง %2 มม.%3 · โปรแกรมไม่สร้างจมูกเพิ่ม · ทรานซัมบากชนจมูกนี้")
                   .arg(QString::number(L.noseM, 'f', 1), QString::number(L.gb, 'f', 1),
                        L.quarterM ? QString(" (หมุนหน้าตัดให้ %1° ให้จมูกหันเข้ากระจกแล้ว)").arg(L.quarterM * 90)
                        : L.turnM  ? QString(" (กลับหน้าตัดให้จมูกหันเข้ากระจกแล้ว)")
                                   : QString()));
        else
          info("หน้าตัดมัลเลียนนี้ไม่มีจมูก: โปรแกรมเติมจมูกให้ (กว้างตาม \"จมูกกรอบรับกระจก\" ในหัวข้อกระจก)");
        pnum("เสายื่นใต้ทรานซัมล่าง", "me0", 0, 0, 5000, 0, mm);
        pnum("เสายื่นเหนือทรานซัมบน", "me1", 0, 0, 5000, 0, mm);
      }
      if (f.pts.size() >= 3) {
        const int ck = std::clamp(int(std::lround(f.p("corner", 0))), 0, 2);
        choice("มุมของแนว", Build::cornerKinds(), ck, [](Feature& g, int v) { g.P["corner"] = v; });
        if (ck == 2) {
          // the corner mullion stands on the corner's bisector, glass meets glass in front of it, a bent plate from
          // each slab face clamps it with one bolt across
          const bool own = !f.s("cp").trimmed().isEmpty();
          choice("เสามุม", {"มัลเลียนมุม (ตามมุมผนัง)", "โปรไฟล์ของตัวเอง"}, own ? 1 : 0, [](Feature& g, int v) {
            if (v == 0) g.S.remove("cp");
            else if (g.s("cp").trimmed().isEmpty()) g.S["cp"] = QString("CPOST %1x%2x%3x90").arg(std::round(g.p("cpw", 65))).arg(std::round(g.p("cpd", 150))).arg(g.p("cpt", 3));
          });
          if (!own) {
            pnum("เสามุม: กว้าง (ขวางแนวมุม)", "cpw", L.wM, 20, 500, 0, mm);
            pnum("เสามุม: ลึก (ตามแนวมุม)", "cpd", L.dM, 40, 1000, 0, mm);
            pnum("เสามุม: หนา", "cpt", 3, 1, 12, 1, mm);
          } else {
            section("โปรไฟล์เสามุม (หน้าเสาชี้ออกนอกมุม)", "cp", "mullion", "CPOST 65x150x3x90");
            choice("หมุนเสามุม", turns, (int(std::lround(f.p("cprot") / 90.0)) % 4 + 4) % 4, [](Feature& g, int v) { g.P["cprot"] = v * 90; });
            choice("กลับด้านเสามุม", {"ปกติ", "กลับซ้าย ↔ ขวา"}, f.p("cpflip") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["cpflip"] = v; });
          }
          choice("ทรานซัมที่เสามุม", {"ตัดเฉียงชนกันที่มุม (บากหลบเสา)", "ตัดชนข้างเสา"}, f.p("cpj", 0) > 0.5 ? 1 : 0,
                 [](Feature& g, int v) { g.P["cpj"] = v; });
          info(QString("เสาตั้งตามแนวแบ่งครึ่งมุม กระจกสองด้านชนกันที่มุม ") +
               (f.p("cpj", 0) > 0.5 ? "ทรานซัมตัดเฉียงชนข้างเสา" : "ทรานซัมสองด้านวิ่งไปชนกันที่แนวมุม (ตัดเฉียง) บากหลบตัวเสา") +
               " ยึดด้วยเพลทเหล็กพับจากหน้าคานด้านละแผ่น + น็อตทะลุเสา");
        }
      }

      // ---- transoms
      head("ทรานซัม", "cw.tr");
      section("ทรานซัม", "t", "transom", "TR 65x100x2.2");
      choice("หมุนหน้าตัดทรานซัม", turns, (int(std::lround(f.p("trot") / 90.0)) % 4 + 4) % 4, [](Feature& g, int v) { g.P["trot"] = v * 90; });
      choice("กลับด้านทรานซัม", {"ปกติ", "กลับบน ↔ ล่าง"}, f.p("tflip") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["tflip"] = v; });
      // in / out: first its glass face put on the mullions' (the profile turned to the glass above), then moved by hand
      if (!unit)
        choice("หน้ากระจกทรานซัม", {"ตามที่วาด (ตัวทรานซัมชิดหน้าเสา)", "ให้ตรงหน้ากระจกเสาอัตโนมัติ"}, f.p("talign", 1) > 0.5 ? 1 : 0,
               [](Feature& g, int v) { g.P["talign"] = v; });
      pnum("เลื่อนทรานซัม เข้า (+) / ออก (−)", "toff", 0, -500, 500, 1, mm);
      {
        QStringList t;
        if (L.quarterT) t << QString("โปรแกรมหมุนหน้าตัดให้ %1° ให้จมูกหันเข้ากระจก").arg(L.quarterT * 90);
        if (std::abs(L.dyT) > 0.05) t << QString("ทรานซัม%1 %2 มม. จากหน้าเสา").arg(L.dyT > 0 ? "อยู่ลึกเข้าไป" : "ยื่นออกมา").arg(std::abs(L.dyT), 0, 'f', 1);
        const double back = L.dyT + L.dT - L.dM;
        const double front = -L.nose - (L.noseT > 0 ? L.dyT - L.noseT : std::min(L.dyT, -L.nose));
        if (back > 0.5) t << QString("⚠ ทรานซัมลึกกว่าเสา ยื่นเลยหลังเสา %1 มม.").arg(back, 0, 'f', 1);
        if (front > 0.5) t << QString("⚠ ทรานซัมยื่นเลยหน้ากระจกเสา %1 มม. (ชนกระจก) · เลื่อนเข้า (+)").arg(front, 0, 'f', 1);
        if (back <= 0.5 && front <= 0.5) t << "ทรานซัมอยู่ในความลึกของเสา ไม่ล้นหน้า-หลัง";
        info(t.join(" · "));
      }
      if (!unit) {
        // the wall's bottom / top transoms notched on a face: at each end (dropped onto the cleats) or a leg routed off
        // their whole length; where, how wide and how deep
        const int en = std::clamp(int(std::lround(f.p("en", 0))), 0, 3);
        choice("บากปลายทรานซัมบน-ล่าง", {"ไม่บาก", "บากทั้งบนและล่าง", "บากเฉพาะทรานซัมล่าง", "บากเฉพาะทรานซัมบน"}, en, [](Feature& g, int v) { g.P["en"] = v; });
        if (en > 0) {
          const int enp = std::clamp(int(std::lround(f.p("enp", 0))), 0, 1);
          choice("รูปแบบบาก", {"บากปลายสองข้าง", "โกรกออกตลอดเส้น"}, enp, [](Feature& g, int v) { g.P["enp"] = v; });
          choice("หน้าที่บาก", {"ด้านล่าง", "ด้านบน", "ด้านนอกขอบผนัง (ล่าง: ทรานซัมล่าง · บน: ทรานซัมบน)"}, std::clamp(int(std::lround(f.p("enf", 0))), 0, 2),
                 [](Feature& g, int v) { g.P["enf"] = v; });
          pnum("ห่างจากหน้าโปรไฟล์ (ด้านกระจก)", "ena", 11, 0, 1000, 1, mm);
          pnum("ห่างจากหลังโปรไฟล์", "enb", 16, 0, 1000, 1, mm);
          if (enp == 0) pnum("ยาวจากปลายแต่ละข้าง", "enl", 90, 1, 5000, 0, mm);
          pnum("ลึกจากผิว (0 = ทะลุผนังโปรไฟล์)", "enh", 0, 0, 500, 1, mm);
          Build::CwSec cs;
          QRectF nr;
          if (Build::cwSection(L.wallT, model, f, f.p("trot"), f.p("tflip") > 0.5, f.p("nauto", 1) > 0.5, true, cs)) {
            Build::shiftSec(cs, L.trShift(cs.nose, 0));
            if (L.endNotch(cs, en == 3, f.p("side", 1) >= 0 ? 1 : -1, nr))
              info(QString("ทรานซัม %1: บากกว้าง %2 ลึก %3 มม.%4 · แสดงใน 3 มิติ แบบ Fab และรายการตัด")
                       .arg(L.wallT, QString::number(nr.height(), 'f', 1), QString::number(nr.width() - 1, 'f', 1),
                            enp == 0 ? QString(" ยาวปลายละ %1").arg(QString::number(f.p("enl", 90), 'f', 0)) : QString(" ตลอดเส้น")));
            else
              info("⚠ ระยะห่างหน้า + หลังเกินความลึกโปรไฟล์ ไม่มีที่ให้บาก");
          }
        }
      }
      if (!unit && L.noseT > 0)
        info(QString("ใช้จมูกของหน้าตัดทรานซัม: ยื่น %1 มม.%2 · %3").arg(QString::number(L.noseT, 'f', 1), L.turnT ? QString(" (กลับหน้าตัดให้จมูกหันเข้ากระจกแล้ว)") : QString(),
                                                                  L.notch ? QString("ตัดตัวทรานซัมถอยถึงข้างเสา เหลือจมูกวิ่งไปชนจมูกเสา") : QString("ไม่บาก: ชนข้างเสา")));
      {
        // the level transoms (every bay, every floor): each its own row, change or take out; add one
        QStringList lv = f.s("tr", "1200").split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts);
        QVector<double> levels;
        for (const QString& t : lv)
          if (t.toDouble() > 0) levels << t.toDouble();
        auto setLevels = [](Feature& g, QVector<double> v) {
          std::sort(v.begin(), v.end());
          QStringList p;
          for (double z : v) p << QString::number(z, 'f', 0);
          g.S["tr"] = p.isEmpty() ? QString("0") : p.join(", ");
        };
        // shown and typed as levels from ±0.00 of the job; kept as heights up the wall
        const double base = Build::curtainBase(f);
        if (std::abs(base) > 0.5) info(QString("ระดับทรานซัมอ้างอิง ±0.00 · ล่างผนังอยู่ที่ %1").arg(Build::levelText(base)));
        for (int j = 0; j < levels.size(); ++j) {
          QWidget* w = new QWidget;
          QHBoxLayout* h = new QHBoxLayout(w);
          h->setContentsMargins(0, 0, 0, 0);
          QDoubleSpinBox* zb = new QDoubleSpinBox;
          zb->setRange(base + 1, base + 1e5);
          zb->setDecimals(0);
          zb->setSuffix(mm);
          zb->setValue(levels[j] + base);
          zb->setKeyboardTracking(false);
          zb->setToolTip("ระดับกึ่งกลางทรานซัม อ้างอิง ±0.00 (ทุกช่องตลอดแนว)");
          QToolButton* x = new QToolButton;
          x->setText("✕");
          x->setToolTip("ลบทรานซัมระดับนี้ (ทุกช่อง)");
          h->addWidget(zb, 1);
          h->addWidget(x);
          connect(zb, &QDoubleSpinBox::valueChanged, this, [setDirect, setLevels, levels, j, base](double v) {
            QVector<double> nv = levels;
            nv[j] = v - base;
            setDirect([setLevels, nv](Feature& g) { setLevels(g, nv); }, "เลื่อนทรานซัมทั้งแนว");
          });
          connect(x, &QToolButton::clicked, this, [setDirect, setLevels, levels, j] {
            QVector<double> nv = levels;
            nv.remove(j);
            setDirect([setLevels, nv](Feature& g) { setLevels(g, nv); }, "ลบทรานซัมทั้งแนว");
          });
          form->addRow(QString("ทรานซัมทั้งแนว %1").arg(j + 1), w);
        }
        QPushButton* add = new QPushButton("+ เพิ่มทรานซัมทั้งแนว");
        connect(add, &QPushButton::clicked, this, [setDirect, setLevels, levels, fh = f.p("fh", 3500)] {
          // half way up the biggest gap of the floor
          QVector<double> v = levels;
          v << 0 << fh;
          std::sort(v.begin(), v.end());
          double z = fh / 2, gap = 0;
          for (int k = 0; k + 1 < v.size(); ++k)
            if (v[k + 1] - v[k] > gap) gap = v[k + 1] - v[k], z = std::round((v[k] + v[k + 1]) / 2 / 10) * 10;
          QVector<double> nv = levels;
          nv << z;
          setDirect([setLevels, nv](Feature& g) { setLevels(g, nv); }, "เพิ่มทรานซัมทั้งแนว");
        });
        form->addRow(add);
      }
      text("ทรานซัมเส้น / เอียง", f.s("tl"), "ทรานซัมที่ลากหรือเอียง: ระยะตามแนว ความสูง ระยะตามแนว ความสูง; ... (ใช้เครื่องมือแบ่งช่องคลิกบนผนังได้)",
           [](Feature& g, const QString& v) { g.S["tl"] = v; });
      {
        // a sloped transom from an angle: its height at the start of the wall and the slope, the rest follows
        QWidget* w = new QWidget;
        QHBoxLayout* h = new QHBoxLayout(w);
        h->setContentsMargins(0, 0, 0, 0);
        const double base = Build::curtainBase(f);
        QDoubleSpinBox* z = new QDoubleSpinBox;
        z->setRange(base, base + 1e6);
        z->setDecimals(0);
        z->setValue(base + 2400);
        z->setSuffix(mm);
        z->setToolTip("ระดับที่ต้นแนว อ้างอิง ±0.00");
        QDoubleSpinBox* a = new QDoubleSpinBox;
        a->setRange(-80, 80);
        a->setDecimals(1);
        a->setValue(3);
        a->setSuffix("°");
        a->setToolTip("องศาเอียง (+ ขึ้นไปทางปลายแนว)");
        QPushButton* add = new QPushButton("ทั้งแนว");
        add->setToolTip("เพิ่มทรานซัมเอียงยาวตลอดแนว ระบบคำนวณระยะแต่ละช่องและตัดกระจกให้");
        QPushButton* one = new QPushButton("คลิกทีละช่อง");
        one->setToolTip("คลิกที่ช่องบนผนัง: ใส่ทรานซัมเอียงองศานี้เฉพาะช่องที่คลิก ผ่านจุดที่คลิก");
        connect(one, &QPushButton::clicked, this, [this, a] {
          view->tp["div.mode"] = 1;
          view->tp["div.bay"] = 1;
          view->tp["div.zm"] = 0;
          view->tp["div.ang"] = a->value();
          QTimer::singleShot(0, this, [this] { setTool(Tool::Divide); });
        });
        connect(add, &QPushButton::clicked, this, [this, id, z, a, later, base] {
          const double z0 = z->value() - base, ang = a->value();
          later([this, id, z0, ang] {
            Feature* g = model.feat(id);
            if (!g) return;
            double Lw = 0;
            for (int i = 0; i + 1 < g->pts.size(); ++i) Lw += QLineF(g->pts[i], g->pts[i + 1]).length();
            Build::addTransomLine(*g, 0, z0, Lw, z0 + std::tan(ang * M_PI / 180) * Lw);
          });
        });
        h->addWidget(z, 1);
        h->addWidget(a, 1);
        h->addWidget(add);
        h->addWidget(one);
        form->addRow("ทรานซัมเอียงตามองศา", w);
      }
      auto addBy = [this](bool bay) {
        return [this, bay] {
          view->tp["div.mode"] = 1;
          view->tp["div.bay"] = bay ? 1 : 0;
          view->tp["div.ang"] = 0;
          setTool(Tool::Divide);
        };
      };
      toolRow({{"คลิกเพิ่มทีละช่อง", addBy(true)}, {"คลิกเพิ่มทั้งแนว", addBy(false)}, {"วาด 2 จุด", divide(4)}});
      toolRow({{"คลิกลบ", divide(3)}, {"คลิกเลือกแก้", divide(5)}});
      if (!f.s("to").isEmpty()) {
        const int n = f.s("to").split(';', Qt::SkipEmptyParts).size();
        QPushButton* rs = new QPushButton(QString("คืนทรานซัมที่แก้ทีละช่อง (%1 จุด) เป็นค่าเดิม").arg(n));
        connect(rs, &QPushButton::clicked, this, [setDirect] { setDirect([](Feature& g) { g.S.remove("to"); }, "คืนทรานซัมที่แก้ทีละช่อง"); });
        form->addRow(rs);
      }
      info("แก้ทีละตัว: ใช้เครื่องมือเลือก (Select) คลิกที่ทรานซัมบนผนัง แล้วแก้โปรไฟล์ / ระดับ / ลบ ได้ที่หัวข้อ \"ทรานซัมที่คลิก\" ด้านบน");

      // ---- glass
      head("กระจก", "cw.glass");
      choice("กระจก", {"ไม่ใส่", "ใส่"}, f.p("glass", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["glass"] = v; });
      glassRows(form, this, L.glass, [this, id](const Build::GlassSpec& gs) {
        Feature* g0 = model.feat(id);
        if (!g0) return;
        Feature g = *g0;
        g.S["gls"] = gs.store();
        g.P["gt"] = gs.total();
        emit view->editFeature(g, "เปลี่ยนกระจก " + gs.label());
      });
      if (!L.paneGlass.isEmpty()) {
        info(QString("กระจกที่ตั้งแยกทีละบาน %1 บาน").arg(L.paneGlass.size()));
        toolRow({{"ทุกบานใช้กระจกตามผนัง", [setDirect] { setDirect([](Feature& g) { g.S.remove("gsp"); }, "ทุกบานใช้กระจกตามผนัง"); }}});
      }
      pnum("กระจกเข้า-ออก (หลังกระจกถึงหน้าเสา)", "gy", 15, -500, 500, 1, mm);
      pnum(unit ? "กระจกห่างร่องยูนิต" : "กระจกห่างจากกรอบ (รอบตัว)", "gc", 6, 0, 100, 1, mm);
      if (!unit && L.noseM <= 0) pnum("จมูกกรอบรับกระจก (กว้าง)", "gb", 12, 0, 200, 1, mm);
      info(QString("กระจก %1 แผ่น").arg(L.panes().size()) +
           (L.noGlass.isEmpty() ? QString() : QString(" · เอาออก %1 แผ่น").arg(L.noGlass.size())) +
           " · ลบทีละบาน: คลิกที่กระจกแล้วกด Delete");
      if (!L.noGlass.isEmpty())
        toolRow({{"ใส่กระจกที่ลบกลับคืนทั้งหมด", [setDirect] { setDirect([](Feature& g) { g.S.remove("ng"); }, "ใส่กระจกคืนทั้งหมด"); }}});

      // ---- brackets / hooks
      head(unit ? "ขายึด / ขอเกี่ยว" : "เหล็กยึด", "cw.brk");
      choice(unit ? "ขายึด / ขอเกี่ยว" : "เหล็กฉากยึด", {"ไม่ใส่", "ใส่"}, f.p("br", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["br"] = v; });
      pnum(unit ? "ระยะยึดจากขอบพื้น" : "ระยะหน้าเสาถึงหน้าคาน / ขอบพื้น", "gs", unit ? 250 : 200, 0, 2000, 0, mm);
      if (unit) {
        pnum("ร่องระหว่างยูนิต", "ug", 12, 2, 100, 0, mm);
        choice("เสายูนิต", {"กล่องธรรมดา", "ตัวผู้ / ตัวเมีย (มีครีบสวม)"}, f.p("mf", 1) > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["mf"] = v; });
        pnum("สูงซิล (ล่างยูนิต)", "sh", 70, 30, 500, 0, mm);
        pnum("สูงกัตเตอร์ (บนยูนิต รับน้ำ)", "gh", 90, 30, 500, 0, mm);
        pnum("ระดับ hook เหนือพื้นแต่ละชั้น", "hk", 85, -1000, 1000, 0, mm);
        pnum("ระดับ bracket เหนือพื้นแต่ละชั้น", "bk", 0, -1000, 1000, 0, mm);
      } else if (f.p("br", 1) > 0.5) {
        // two angles on the beam face clamping the mullion (sizes and distances as on the detail)
        const bool lie = f.p("bpose", 0) > 0.5;
        choice("ท่าเหล็กฉาก (ทั้งผนัง)", {"ตั้ง · แนบหน้าคาน", "นอน · วางบนพื้น หนีบข้างเสา"}, lie ? 1 : 0, [](Feature& g, int v) { g.P["bpose"] = v; });
        {
          // the top / bottom angles clamp the mullion to the beam over / under / behind its end
          QPushButton* cb = new QPushButton("ฉากหัวท้าย: หนีบเสากับคานบน / ล่าง (หาคานเอง)");
          cb->setToolTip("หาคานเหล็กเหนือ / ใต้ / หลังปลายเสา แล้ว: คานเหนือเสา = ยืดเสาถึงท้องคาน ฉากห้อยใต้คานหนีบเสา · "
                         "คานหลังเสา = ฉากแนบหน้าคาน กึ่งกลางเหล็กที่กลางคาน · คานใต้เสา = ฉากวางบนคานหนีบเสา · Ctrl+Z ย้อน");
          const int fid = f.id;
          connect(cb, &QPushButton::clicked, this, [this, fid] {
            QTimer::singleShot(0, this, [this, fid] {
              const Feature* g0 = model.feat(fid);
              if (!g0) return;
              Feature g = *g0;
              QString w;
              if (!Build::curtainClampEnds(g, model, &w)) {
                toast(w, true);
                return;
              }
              emit view->editFeature(g, w);
            });
          });
          form->addRow(cb);
        }
        pnum(lie ? "เหล็กฉาก: ขาวางบนพื้น (กว้าง)" : "เหล็กฉาก: ขาแนบหน้าคาน", "ba", 100, 30, 500, 0, mm);
        pnum(lie ? "เหล็กฉาก: ขาตั้งหนีบเสา (สูง)" : "เหล็กฉาก: ขาหนีบเสา", "bb", 120, 30, 1000, 0, mm);
        pnum("เหล็กฉาก: หนา", "bt", 8, 2, 40, 1, mm);
        if (lie) pnum("เหล็กฉากท่านอน: ยาวเข้าไปบนพื้น (จากขอบพื้น)", "bly", 120, 40, 2000, 0, mm);
        pnum("เลื่อนเหล็กยึดเข้า-ออก ทุกตัว (+ ออกหาเสา)", "bdy", 0, -2000, 2000, 0, mm);
        pnum(lie ? "เหล็กฉากท่าตั้ง (ที่ตั้งทีละตัว): ยาว (สูง)" : "เหล็กฉาก: ยาว (สูง)", "bh", 150, 40, 1000, 0, mm);
        pnum("ระดับบนเหล็กฉาก จากระดับพื้นแต่ละชั้น", "bz", -25, -2000, 2000, 0, mm);
        pnum("ระยะรอง (EPDM) เสาถึงเหล็กฉาก", "bp", 2, 0, 50, 1, mm);
        pnum("น็อตทะลุเสา M", "bd", 12, 4, 48, 0, "");
        pnum("น็อตทะลุ: ระยะจากหน้าคาน", "bo", 85, 10, 1000, 0, mm);
        pnum("รูสลอตขาหนีบ (0 = รูกลม)", "bsl", 30, 0, 300, 0, mm);
        pnum("พุก M", "bad", 10, 4, 40, 0, "");
        pnum("พุก: ระยะจากมุมเหล็กฉาก", "bae", 60, 5, 500, 0, mm);
        pnum("พุก: จำนวนต่อเหล็กฉาก", "bn", 1, 1, 6, 0, " ตัว");
        pnum("น็อตทะลุเสา: จำนวนต่อจุด", "bnt", 1, 1, 4, 0, " ตัว");
        if (f.p("bnt", 1) > 1.5) pnum("น็อตทะลุเสา: ระยะห่าง", "bnp", 70, 20, 500, 0, mm);
        {
          // rows added by hand: levels from ±0.00
          const double base = Build::curtainBase(f);
          QStringList cur;
          for (const QString& t : f.s("bxz").split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts)) cur << QString::number(std::round(t.toDouble() + base));
          text("เพิ่มแถวเหล็กยึดที่ระดับ", cur.join(", "), "ระดับอ้างอิง ±0.00 คั่นด้วย , เช่น 1800, 5300 (คานกลางชั้น) · แต่ละแถวแก้ทีละตัว / ทั้งแถวได้เหมือนแถวอื่น",
               [base](Feature& g, const QString& v) {
                 QStringList out;
                 for (const QString& t : v.split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts)) {
                   bool ok = false;
                   const double z = t.toDouble(&ok);
                   if (ok) out << QString::number(z - base, 'f', 0);
                 }
                 if (out.isEmpty()) g.S.remove("bxz");
                 else g.S["bxz"] = out.join(";");
               });
        }
        pnum("รูสลอตพุก แนวตั้ง (0 = รูกลม)", "bsa", 0, 0, 300, 0, mm);
        int angles = 0, off = 0;
        for (int i = 0; i < L.sides.size(); ++i)
          for (int k = 0; k < L.sides[i].pos.size(); ++k)
            for (const Build::CwLayout::Brk& b : L.bracketsAt(i, k)) angles += (b.left ? 1 : 0) + (b.right ? 1 : 0), off += b.left && b.right ? 0 : 1;
        info(QString("หนีบหัวและท้ายเสาทุกต้น (เสายื่นไม่พอ: อยู่ใต้ / เหนือทรานซัม ไม่ทะลุ) · เสาริมหนีบเฉพาะฝั่งใน · ตอนนี้ %1 ตัว").arg(angles));
        toolRow({{"คลิกแก้ทีละตัว / ทั้งแถว (ขนาด น็อต พุก ทิศทาง)", divide(6)}});
        if (!f.s("brk").isEmpty()) {
          QPushButton* rs = new QPushButton("คืนเหล็กยึดทั้งผนังเป็นค่าเดิม");
          connect(rs, &QPushButton::clicked, this, [setDirect] { setDirect([](Feature& g) { g.S.remove("brk"); }, "คืนเหล็กยึดทั้งผนัง"); });
          form->addRow(rs);
        }
      }

      // ---- steel inside mullions / transoms (the reinforce tool's parts on this wall)
      if (!unit) {
        head("เหล็กเสริมในเสา / ทรานซัม", "cw.reinf");
        int n = 0;
        for (const Feature& r : model.feats) {
          if (r.off || r.s("kind") != "reinf" || int(std::lround(r.p("host"))) != f.id) continue;
          ++n;
          QPushButton* b = new QPushButton(QString("%1 · %2 ยาว %3").arg(r.s("in"), r.s("sec"), num(std::round(r.p("len")))));
          b->setToolTip("เลือกเหล็กชิ้นนี้ แก้หน้าตัด ตำแหน่ง ความยาว");
          b->setStyleSheet("text-align:left;");
          const int rb = r.body;
          connect(b, &QPushButton::clicked, this, [this, rb] { QTimer::singleShot(0, this, [this, rb] { selectBody(rb); }); });
          form->addRow(b);
        }
        if (!n) info("ยังไม่มี");
        toolRow({{"ใส่เหล็กเสริม (คลิกที่เสา / ทรานซัม)", [this] { setTool(Tool::Reinf); }}});
        info("การตรวจแรงลมคิดเหล็กเสริมด้วย: ความแข็ง EI ของอลูมิเนียมกับเหล็กรวมกัน");
      }

      // ---- windows and doors in cells
      if (!unit) {
        head("บานกระทุ้ง / บานเปิด / ประตู ในช่อง", "cw.vent");
        int n = 0;
        for (const Build::CwLayout::VentGeo& g : L.ventGeos()) {
          ++n;
          QPushButton* b = new QPushButton(QString("ด้าน %1 ช่อง %2 · %3 %4×%5%6")
                                               .arg(g.v->side + 1).arg(g.v->bay + 1).arg(Build::ventKinds().value(g.v->kind - 1))
                                               .arg(num(std::round(g.m1 - g.m0)), num(std::round(g.zt - g.zb)))
                                               .arg(g.why.isEmpty() ? QString() : " · " + g.why));
          b->setStyleSheet("text-align:left;");
          b->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
          b->setToolTip((g.v->fam.isEmpty() ? QString() : "ชุด: " + g.v->fam + "\n") + "คลิกเพื่อแก้ ชนิด โปรไฟล์ อุปกรณ์ ความสูง ระดับ");
          const int sd = g.v->side, bay = g.v->bay;
          const double z = g.v->z;
          connect(b, &QPushButton::clicked, this, [this, id, sd, bay, z] {
            QTimer::singleShot(0, this, [this, id, sd, bay, z] {
              view->cwSelF = id, view->cwSelSide = sd, view->cwSelBay = bay, view->cwSelOrg = z, view->cwSelVent = true, view->cwSelPane = false, view->cwSelUp = false, view->cwBrkK = -1;
              view->showCwSel();
              fillProps();
            });
          });
          form->addRow(b);
        }
        if (!n) info("ยังไม่มี");
        // the set to put in: the program's ones, then the user's own (saved from a window / door already put in)
        const QVector<Build::VentFamily> fams = Build::ventFamilies();
        QComboBox* fc = new QComboBox;
        fc->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        fc->setMinimumContentsLength(6);
        for (int k = 0; k < fams.size(); ++k) {
          fc->addItem(fams[k].name + (fams[k].own ? "  · ของฉัน" : ""), k + 1);
          fc->setItemData(k, fams[k].name, Qt::ToolTipRole);
        }
        fc->setCurrentIndex(std::clamp(int(std::lround(view->tp.value("div.fam", 1))) - 1, 0, int(fams.size()) - 1));
        connect(fc, &QComboBox::activated, this, [this, fc](int) {
          view->tp["div.fam"] = fc->currentData().toInt();
          QTimer::singleShot(0, this, [this] { fillProps(); });
        });
        form->addRow("ชุด", fc);
        {
          const int fi = int(std::lround(view->tp.value("div.fam", 1)));
          familyRows(form, fi >= 1 && fi <= fams.size() ? &fams[fi - 1] : nullptr);
        }
        toolRow({{"ใส่ชุดนี้ (คลิกช่อง)", [this, fc] {
                    view->tp["div.fam"] = fc->currentData().toInt();
                    view->tp["div.mode"] = 2;
                    setTool(Tool::Divide);
                  }},
                 {"ทำช่องเป็นกระจกติดตาย", [this] {
                    view->tp["div.fam"] = 0;
                    view->tp["div.mode"] = 2;
                    setTool(Tool::Divide);
                  }}});
        info("เลือกชุดแล้วกด \"ใส่ชุดนี้\" คลิกกลางช่องกระจก · บานปรับความสูง / ระดับตามค่าหลักของชุด (หรือเต็มช่อง) · ประตูลงช่องล่างสุดของแนวนั้น "
             "· ยืด / ปรับเองได้ที่แผงค่าของบาน แล้วโปรแกรมจำขนาดไว้ใช้ครั้งต่อไป · \"สร้างชุดใหม่\" เปิดหน้าสร้างชุดพร้อมรูปด้านและรูปตัด");
      }
      // the caller adds this (empty) form after the sections
      form = new QFormLayout;
      break;
    }
    case FT::Panel: {
      bool sheet = f.s("kind") == "sheet";
      if (f.S.contains("sec")) {
        // drawn by its section: each run's length and the fold between runs can be changed, or the points themselves
        const QVector<QPointF> pts = Build::panelSection(f);
        const bool closed = f.p("closed") > 0.5 && pts.size() >= 3;
        QVector<double> lens, turns;
        Build::sectionRuns(pts, closed, lens, turns);
        pnum("ความยาว (ตามแนวดัน)", "len", 3000, 1, 1e6, 0, mm);
        pnum("ความหนา", "t", sheet ? 1.5 : 4, 0.3, 50, 2, mm);
        choice("พับปีก / ด้านหลังแผ่น อยู่ทาง", {"ซ้ายของเส้นที่วาด", "ขวาของเส้นที่วาด"}, f.p("tside", 1) >= 0 ? 0 : 1,
               [](Feature& g, int v) { g.P["tside"] = v == 0 ? 1 : -1; });
        pnum("ปีกพับ (0 = ไม่พับ)", "fe", 0, 0, 500, 1, mm);
        if (f.p("fe") > 0 && f.p("closed") < 0.5)
          choice("ปลายเส้นทั้งสองข้าง", {"ตรงตามเส้น ไม่พับปีก", "พับปีกปิดปลาย"}, f.p("fend") > 0.5 ? 1 : 0, [](Feature& g, int v) { g.P["fend"] = v; });
        pnum("แบ่งแผ่นกว้างไม่เกิน (0 = ไม่แบ่ง)", "pw", 0, 0, 1e5, 0, mm);
        pnum("แบ่งแผ่นสูงไม่เกิน (0 = ไม่แบ่ง)", "ph", 0, 0, 1e5, 0, mm);
        pnum("ร่องรอยต่อ", "jw", 10, 0, 200, 1, mm);
        choice("โครงเหล็กตามร่องแผ่น", {"ไม่มี", "มี (เหล็กกล่องหลังร่อง ขอบ มุมพับ)"}, f.p("frame") > 0.5 ? 1 : 0, [this](Feature& g, int v) {
          g.P["frame"] = v;
          if (v && !g.body2) {
            g.body2 = model.addBody(nextName("โครงเหล็กคอมโพสิต"), "steel_primer");
            model.body(g.body2)->layer = "โครงเหล็กคอมโพสิต";
          }
        });
        if (f.p("frame") > 0.5) {
          text("เหล็กโครง", f.s("fsec", "BOX 38x38x1.6"), "เหล็กกล่อง กว้าง x ลึก x หนา เช่น BOX 38x38x1.6",
               [](Feature& g, const QString& v) { g.S["fsec"] = v; });
          pnum("ระยะโครงไม่เกิน (0 = ตามร่อง)", "fsp", 0, 0, 1e5, 0, mm);
          QString spec;
          const QVector<Build::FrameBar> bars = Build::acpFrameBars(f, &spec);
          double up = 0, rail = 0;
          int nu = 0, nr = 0;
          for (const Build::FrameBar& b : bars) (b.vertical ? up : rail) += b.len, ++(b.vertical ? nu : nr);
          info(QString("โครง %1: เสาตั้ง %2 ท่อน รวม %3 ม. · คานนอน %4 ท่อน รวม %5 ม.")
                   .arg(spec).arg(nu).arg(num(std::round(up / 100) / 10)).arg(nr).arg(num(std::round(rail / 100) / 10)));
        }
        choice("ดันไปทาง", {"ด้านหน้าระนาบ", "ด้านหลังระนาบ"}, f.p("dir", 1) >= 0 ? 0 : 1, [](Feature& g, int v) { g.P["dir"] = v == 0 ? 1 : -1; });
        choice("รูปหน้าตัด", {"เปิด", "ปิดรอบ"}, closed ? 1 : 0, [](Feature& g, int v) { g.P["closed"] = v; });
        QStringList ls, as;
        for (int i = 0; i < lens.size() - (closed ? 1 : 0); ++i) ls << num(std::round(lens[i] * 10) / 10);
        for (int i = 0; i < turns.size() - (closed ? 2 : 0); ++i) as << num(std::round(turns[i] * 10) / 10);
        const QPointF p0 = pts.isEmpty() ? QPointF() : pts[0];
        const double a0 = pts.size() >= 2 ? std::atan2(pts[1].y() - p0.y(), pts[1].x() - p0.x()) * 180 / M_PI : 0;
        auto rebuildRuns = [p0, a0](Feature& g, const QVector<double>& L, const QVector<double>& A) {
          if (L.isEmpty()) return;
          g.S["sec"] = Build::panelSectionText(Build::sectionFromRuns(p0, a0, L, A));
        };
        auto numsOf = [](const QString& v) {
          QVector<double> out;
          for (const QString& part : v.split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts)) {
            bool ok;
            const double d = part.toDouble(&ok);
            if (ok) out.push_back(d);
          }
          return out;
        };
        const QVector<double> T0 = turns.mid(0, std::max<int>(0, turns.size() - (closed ? 2 : 0)));
        const QVector<double> L0 = lens.mid(0, lens.size() - (closed ? 1 : 0));
        text("ความยาวแต่ละช่วง", ls.join(", "), "ความยาวช่วงของหน้าตัดตามลำดับที่วาด แก้ตัวเลขแล้ว Enter ช่วงถัดไปเลื่อนตามให้ มุมคงเดิม",
             [rebuildRuns, numsOf, T0](Feature& g, const QString& v) { rebuildRuns(g, numsOf(v), T0); });
        text("มุมพับแต่ละจุด", as.join(", "), "มุมเลี้ยวที่แต่ละจุดต่อ (+ เลี้ยวซ้าย, − เลี้ยวขวา) เช่น 90, -90",
             [rebuildRuns, numsOf, L0](Feature& g, const QString& v) { rebuildRuns(g, L0, numsOf(v)); });
        text("จุดหน้าตัด (x,y)", f.s("sec"), "พิกัดบนระนาบที่วาด x,y; x,y; ...", [](Feature& g, const QString& v) { g.S["sec"] = v; });
        if (sheet) {
          pnum("รัศมีพับใน", "r", f.p("t", 1.5), 0, 100, 2, mm);
          pnum("K-factor", "k", 0.33, 0, 1, 2, QString());
        }
        propsLay->addLayout(form);
        form = nullptr;
        FlatView* fv = new FlatView;
        const QVector<Build::Flat> all = Build::flatPieces(f, &model);
        fv->fl = all.isEmpty() ? Build::flatPattern(f, &model) : all[0];
        fv->acp = !sheet;
        propsLay->addWidget(fv);
        QString many;
        if (all.size() > 1) {
          // the sizes to cut, the same ones counted together
          QMap<QString, int> sizes;
          for (const Build::Flat& x : all) ++sizes[QString("%1 × %2").arg(num(std::round(x.box.width())), num(std::round(x.box.height())))];
          QStringList parts;
          for (auto it = sizes.begin(); it != sizes.end(); ++it) parts << QString("%1 ×%2").arg(it.key()).arg(it.value());
          many = QString("<br>แบ่งเป็น %1 แผ่น (แผ่นคลี่รวมปีก): %2 · ภาพบน = แผ่นแรก").arg(all.size()).arg(parts.join(" · "));
        }
        QLabel* fi = new QLabel(QString("แผ่นคลี่ %1 × %2 มม. · %3 %4").arg(num(std::round(fv->fl.box.width() * 10) / 10), num(fv->fl.box.height()))
                                    .arg(fv->fl.bends.size())
                                    .arg(sheet ? "เส้นพับ" : "ร่องเซาะ (V-groove) ด้านหลัง") + many);
        fi->setObjectName("muted");
        fi->setWordWrap(true);
        propsLay->addWidget(fi);
        QHBoxLayout* row = new QHBoxLayout;
        QPushButton* one = new QPushButton("ส่งออกแผ่นคลี่ DXF…");
        one->setObjectName("primary");
        connect(one, &QPushButton::clicked, this, [this, id] { exportFlat(id); });
        row->addWidget(one);
        propsLay->addLayout(row);
        form = new QFormLayout;  // the caller adds `form` again
        return;
      }
      pnum("กว้าง (ด้านหน้า)", "w", 600, 10, 1e5, 1, mm);
      pnum("สูง (ด้านหน้า)", "h", 1200, 10, 1e5, 1, mm);
      pnum("ความหนา", "t", sheet ? 1.5 : 4, 0.3, 50, 2, mm);
      if (f.P.contains("gf")) {
        // placed in an opening by its faces: slide it in or out, keeping its distance from the wall's glass
        num2("หน้าแผ่นห่างจากหน้ากระจก (+ ถอยเข้าใน)", f.p("gf"), -500, 2000, 1, mm, [](Feature& g, double v) {
          const gp_Vec in(g.p("gfx"), g.p("gfy"), g.p("gfz", 0));
          if (in.Magnitude() > 0.5) g.pl.o.Translate(in.Normalized() * (v - g.p("gf")));
          g.P["gf"] = v;
        });
      }
      static const char* side[] = {"ปีกล่าง", "ปีกขวา", "ปีกบน", "ปีกซ้าย"};
      for (int i = 0; i < 4; ++i) {
        QString key = QString("e%1").arg(i);
        text(QString::fromUtf8(side[i]), f.s(key, "25"), "เช่น 25 · 25, 15 · 25@90, 15@-90 · 0 = ไม่พับ",
             [key](Feature& g, const QString& v) { g.S[key] = v; });
      }
      // one angle for every fold of every edge (90 square, 45 ...)
      {
        QComboBox* ac = new QComboBox;
        ac->addItems({"เลือก…", "90°", "45°", "135°", "30°", "60°"});
        ac->setToolTip("ตั้งมุมพับให้ทุกปีกทีเดียว · แก้ทีละปีกได้ด้วย 25@45");
        connect(ac, &QComboBox::activated, this, [this, id, ac, later](int i) {
          static const double angs[] = {0, 90, 45, 135, 30, 60};
          if (i <= 0 || i > 5) return;
          double a = angs[i];
          later([this, id, a] {
            Feature* g = model.feat(id);
            if (!g) return;
            for (int k = 0; k < 4; ++k) {
              QString key = QString("e%1").arg(k);
              QStringList parts;
              for (QString part : g->s(key, "25").split(QRegularExpression("[,;/]+"), Qt::SkipEmptyParts)) {
                part = part.trimmed().section('@', 0, 0).trimmed();
                parts << (part == "0" ? part : (std::abs(a - 90) < 1e-9 ? part : part + "@" + num(a)));
              }
              g->S[key] = parts.join(", ");
            }
          });
        });
        form->addRow("มุมพับทุกปีก", ac);
      }
      // fold: 0 = flat, 100 = fully folded
      {
        QSlider* sl = new QSlider(Qt::Horizontal);
        sl->setRange(0, 100);
        sl->setValue(int(std::round(f.p("fold", 1) * 100)));
        sl->setToolTip("เลื่อนดูการพับ 0% = แผ่นคลี่ · 100% = พับเสร็จ");
        connect(sl, &QSlider::sliderReleased, this, [this, id, sl, later] {
          double v = sl->value() / 100.0;
          later([this, id, v] {
            if (Feature* g = model.feat(id)) g->P["fold"] = v;
          });
        });
        form->addRow("พับ", sl);
      }
      pnum("รัศมีพับใน", "r", sheet ? f.p("t", 1.5) : 0.5, 0, 100, 2, mm);
      pnum("K-factor", "k", sheet ? 0.33 : 0.5, 0, 1, 2, QString());
      pnum("หักค่าพับ (−1 อัตโนมัติ)", "bd", -1, -1, 100, 2, mm);
      propsLay->addLayout(form);
      FlatView* fv = new FlatView;
      fv->fl = Build::flatPattern(f, &model);
      fv->acp = !sheet;
      propsLay->addWidget(fv);
      QString cuts;
      if (int nh = fv->fl.holes.size() + fv->fl.circles.size()) cuts += QString(" · ช่องตัด/รูเจาะ %1 จุด อยู่ในแผ่นคลี่แล้ว").arg(nh);
      if (fv->fl.skipped) cuts += QString(" · มี %1 ช่องอยู่บนปีกหรือไม่ทะลุ จึงไม่ได้ใส่ในแผ่นคลี่").arg(fv->fl.skipped);
      QLabel* fi = new QLabel(QString("ค่าหักต่อการพับ 90° = %1 มม. · %2%3")
                                  .arg(num(fv->fl.bendDeduction))
                                  .arg(sheet ? "คิดจากรัศมีพับและ K-factor" : "แผ่นคอมโพสิต: เซาะร่องด้านหลังแล้วพับ", cuts));
      fi->setObjectName("muted");
      fi->setWordWrap(true);
      propsLay->addWidget(fi);
      QHBoxLayout* row = new QHBoxLayout;
      QPushButton* one = new QPushButton("ส่งออกแผ่นคลี่ DXF…");
      one->setObjectName("primary");
      QPushButton* all = new QPushButton("ทุกแผ่น…");
      connect(one, &QPushButton::clicked, this, [this, id] { exportFlat(id); });
      connect(all, &QPushButton::clicked, this, [this] { exportFlat(0); });
      row->addWidget(one);
      row->addWidget(all);
      propsLay->addLayout(row);
      // the caller adds `form` again: give it a fresh empty one
      form = new QFormLayout;
      return;
    }
    case FT::Move:
    case FT::Copy: {
      gp_XYZ t = f.trsf.TranslationPart();
      auto setT = [](int k) {
        return [k](Feature& g, double v) {
          gp_XYZ c = g.trsf.TranslationPart();
          c.SetCoord(k + 1, v);
          gp_Trsf r = g.trsf;
          r.SetTranslationPart(gp_Vec(c));
          g.trsf = r;
        };
      };
      num2("ระยะ X", t.X(), -1e7, 1e7, 1, mm, setT(0));
      num2("ระยะ Y", t.Y(), -1e7, 1e7, 1, mm, setT(1));
      num2("ระยะ Z", t.Z(), -1e7, 1e7, 1, mm, setT(2));
      double ang = f.trsf.GetRotation().GetRotationAngle() * 180 / M_PI;
      if (std::abs(ang) > 1e-6) info(QString("หมุน %1°").arg(num(ang)));
      if (f.type == FT::Copy) {
        // a copy that follows its original: made a part of its own (with the parts copied with it)
        info("สำเนาแบบตามต้นแบบ: ขนาดและหน้าตัดแก้ที่ชิ้นต้นแบบ แล้วสำเนาเปลี่ยนตาม");
        QPushButton* un = new QPushButton("แยกเป็นชิ้นอิสระ (แก้ได้เอง)");
        connect(un, &QPushButton::clicked, this, [this, id] {
          QTimer::singleShot(0, this, [this, id] {
            const Feature* c = model.feat(id);
            if (!c) return;
            QVector<int> ids{id};
            const Body* cb = model.body(c->body);
            for (const Feature& g : model.feats) {
              const Body* gb = g.type == FT::Copy && g.id != id ? model.body(g.body) : nullptr;
              if (gb && cb && cb->set && gb->set == cb->set && g.trsf.TranslationPart().IsEqual(c->trsf.TranslationPart(), 1e-6)) ids.push_back(g.id);
            }
            QString why;
            if (!model.unlinkCopies(ids, &why, false)) {
              toast("แยกไม่ได้: " + why, true);
              return;
            }
            pushUndo();
            model.unlinkCopies(ids);
            selFeature = 0;
            rebuild();
            toast("แยกเป็นชิ้นอิสระแล้ว แก้ได้เอง · Ctrl+Z ย้อน");
          });
        });
        form->addRow(un);
      }
      break;
    }
    case FT::Boolean: {
      QString op = f.s("op", "union");
      int cur = op == "subtract" ? 1 : op == "intersect" ? 2 : 0;
      choice("โหมด", {"รวมเนื้อ (Union)", "ตัดเนื้อ (Subtract)", "เก็บส่วนซ้อนทับ (Intersect)"}, cur,
             [](Feature& g, int v) { g.S["op"] = v == 1 ? "subtract" : v == 2 ? "intersect" : "union"; });
      choice("ชิ้นที่นำมาตัด/รวม", {"ซ่อนไว้", "เก็บชิ้นเดิมไว้ด้วย"}, f.p("keep", 0) > 0.5 ? 1 : 0,
             [](Feature& g, int v) { g.P["keep"] = v; });
      if (op == "subtract") pnum("เผื่อระยะรอบชิ้นที่ตัด", "gap", 0, 0, 500, 0, mm);
      break;
    }
    case FT::Pattern: {
      QString kind = f.s("kind", "linear");
      int cur = kind == "circular" ? 1 : kind == "helical" ? 2 : 0;
      choice("รูปแบบ", {"ตามแนวแกน (Linear)", "รอบวง (Circular)", "แบบเกลียว (Helical)"}, cur,
             [](Feature& g, int v) { g.S["kind"] = v == 1 ? "circular" : v == 2 ? "helical" : "linear"; });
      choice("แกน", {"แกน X", "แกน Y", "แกน Z"}, std::clamp(int(std::lround(f.p("axis", 0))), 0, 2),
             [](Feature& g, int v) { g.P["axis"] = v; });
      pnum("จำนวนชิ้น", "n", 4, 1, 200, 0, " ชิ้น");
      if (kind == "linear") {
        pnum("ระยะห่างต่อชิ้น", "step", 100, -1e6, 1e6, 1, mm);
      } else if (kind == "circular") {
        pnum("มุมห่างต่อชิ้น", "ang", 90, -360, 360, 1, "°");
      } else {
        pnum("มุมหมุนต่อชั้น", "ang", 30, -360, 360, 1, "°");
        pnum("ระยะยกต่อชั้น", "pitch", 20, -1e5, 1e5, 1, mm);
      }
      break;
    }
    case FT::Part: {
      QString k = f.s("kind", "shaft");
      if (k == "rc") {
        fillKitProps(f, form);
        break;
      }
      if (k == "shaft") {
        pnum("Ø ช่วง 1", "d1", 20, 2, 1000, 1, mm); pnum("ยาว ช่วง 1", "l1", 40, 2, 5000, 1, mm);
        pnum("Ø ช่วง 2 (กลาง)", "d2", 30, 2, 1000, 1, mm); pnum("ยาว ช่วง 2", "l2", 60, 2, 5000, 1, mm);
        pnum("Ø ช่วง 3", "d3", 20, 2, 1000, 1, mm); pnum("ยาว ช่วง 3", "l3", 40, 2, 5000, 1, mm);
      } else if (k == "bolt") {
        pnum("ขนาดเกลียว (M)", "d", 10, 2, 100, 1, mm); pnum("ความยาวก้าน", "len", 40, 5, 1000, 1, mm);
      } else if (k == "bearing") {
        pnum("รูใน (ID)", "id", 20, 4, 500, 1, mm); pnum("ขอบนอก (OD)", "od", 47, 10, 1000, 1, mm);
        pnum("ความหนา", "w", 14, 4, 200, 1, mm);
      } else if (k == "spring") {
        pnum("รัศมีขด", "r", 15, 3, 500, 1, mm); pnum("ขนาดลวด", "wire", 2.5, 0.5, 50, 2, mm);
        pnum("ระยะพิตช์", "pitch", 8, 2, 200, 1, mm); pnum("จำนวนรอบ", "turns", 6, 1, 30, 0, " รอบ");
      } else if (k == "handle") {
        pnum("ระยะห่างขา", "span", 100, 20, 1000, 1, mm); pnum("ความสูง", "h", 35, 10, 300, 1, mm);
        pnum("ความหนาจับ", "d", 12, 4, 80, 1, mm);
      } else if (k == "lid") {
        pnum("เส้นผ่านศูนย์กลาง", "d", 80, 10, 1000, 1, mm); pnum("ความหนาฝา", "t", 4, 1, 50, 1, mm);
        pnum("ความลึกบ่าสวม", "lip", 8, 2, 100, 1, mm);
      } else if (k == "text") {
        pnum("กว้างป้าย", "w", 80, 10, 2000, 1, mm); pnum("สูงป้าย", "h", 28, 10, 1000, 1, mm);
        pnum("ความหนา", "t", 4, 1, 50, 1, mm);
      } else if (k == "loft") {
        pnum("รัศมีฐาน (กลม)", "r1", 30, 2, 1000, 1, mm); pnum("ครึ่งกว้างยอด (เหลี่ยม)", "r2", 18, 2, 1000, 1, mm);
        pnum("ความสูง", "h", 60, 5, 2000, 1, mm);
      } else if (k == "divider") {
        pnum("กว้าง", "w", 120, 20, 2000, 1, mm); pnum("ลึก", "d", 80, 20, 2000, 1, mm);
        pnum("สูง", "h", 40, 10, 1000, 1, mm); pnum("หนาผนัง", "t", 3, 1, 30, 1, mm);
        pnum("ช่องแนวกว้าง", "nx", 3, 1, 10, 0, " ช่อง"); pnum("ช่องแนวลึก", "ny", 2, 1, 10, 0, " ช่อง");
      } else if (k == "wheel") {
        pnum("เส้นผ่านศูนย์กลางล้อ", "d", 40, 10, 500, 1, mm); pnum("ความกว้างหน้าล้อ", "w", 14, 4, 200, 1, mm);
        pnum("ขนาดเพลา", "axle", 6, 2, 100, 1, mm);
      } else if (k == "joint") {
        pnum("ความกว้างปีก", "w", 30, 10, 300, 1, mm); pnum("ความยาวบานพับ", "d", 10, 6, 300, 1, mm);
      } else if (k == "snap") {
        pnum("ความยาวขา", "l", 20, 8, 200, 1, mm); pnum("ความกว้าง", "w", 8, 3, 100, 1, mm);
        pnum("ความหนา", "t", 2.5, 1, 20, 1, mm);
      } else if (k == "angle") {
        if (f.S.contains("acw")) {
          // held to a curtain wall mullion: where it sits, worked out again from the wall on every change
          auto place = [this](Feature& g) { Build::angleOnMullion(model, g); };
          QStringList names{"กำหนดเอง"};
          int cur = 0;
          for (int q = 0; q < Build::angleSizes().size(); ++q) {
            const Build::AngleSize& z = Build::angleSizes()[q];
            names << z.name;
            if (std::abs(z.a - f.p("a")) < 0.01 && std::abs(z.b - f.p("b")) < 0.01 && std::abs(z.t - f.p("t")) < 0.01) cur = q + 1;
          }
          choice("ขนาด (มอก. / JIS)", names, cur, [place](Feature& g, int v) {
            if (v <= 0) return;
            const Build::AngleSize& z = Build::angleSizes()[v - 1];
            g.P["a"] = z.a, g.P["b"] = z.b, g.P["t"] = z.t;
            g.S["asz"] = z.name;
            place(g);
          });
          choice("การยึด", {"วางบนหน้าพื้น / คาน (หนีบด้านบน)", "ใต้ท้องคาน / พื้น (หนีบด้านล่าง)", "ยึดหน้าตั้งพื้น / คาน"},
                 std::clamp(int(std::lround(f.p("amode"))), 0, 2), [place](Feature& g, int v) { g.P["amode"] = v; place(g); });
          choice("ข้างเสา", {"ซ้าย", "ขวา"}, f.p("aface", 1) >= 0 ? 1 : 0, [place](Feature& g, int v) { g.P["aface"] = v ? 1 : -1; place(g); });
          {
            // its level from ±0.00 (kept from the wall's base inside)
            const Feature* cwf = model.feat(f.s("acw").toInt());
            const double base = cwf ? Build::curtainBase(*cwf) : 0;
            num2("ระดับ (อ้างอิง ±0.00)", f.p("az") + base, -1e6, 1e6, 0, mm, [place, base](Feature& g, double v) { g.P["az"] = v - base; place(g); });
          }
          num2(f.p("amode") > 1.5 ? "หน้าพื้น/คาน ห่างแนวผนัง" : "เริ่มฉาก ห่างแนวผนัง (เข้า-ออก)", f.p("ay"), -1000, 3000, 0, mm,
               [place](Feature& g, double v) { g.P["ay"] = v; place(g); });
          num2("หมุน", f.p("arot"), -360, 360, 0, "°", [place](Feature& g, double v) { g.P["arot"] = v; place(g); });
          num2("ความยาวฉาก", f.p("h", 200), 10, 6000, 0, mm, [place](Feature& g, double v) { g.P["h"] = v; place(g); });
          // the mullion drilled for the bolts through it (on its fab sheet), and the hole's size
          choice("เจาะรูเสาอลูมิเนียม", {"ไม่เจาะ", "เจาะทะลุเสา ใส่น็อตยึด"}, f.p("mdrill", 1) > 0.5 ? 1 : 0,
                 [](Feature& g, int v) { g.P["mdrill"] = v; });
          if (f.p("mdrill", 1) > 0.5) {
            static const double sizes[] = {9, 11, 13, 14, 16, 18, 22};
            static const char* bolts[] = {"M8", "M10", "M12", "M12", "M14", "M16", "M20"};
            QStringList names{"กำหนดเอง"};
            int cur = 0;
            const double dd = f.p("mdd", f.p("db", 14));
            for (int q = 0; q < 7; ++q) {
              names << QString("Ø%1 (น็อต %2)").arg(sizes[q]).arg(bolts[q]);
              if (std::abs(dd - sizes[q]) < 0.01) cur = q + 1;
            }
            choice("ขนาดรูที่เสา", names, cur, [](Feature& g, int v) {
              if (v > 0) g.P["mdd"] = sizes[v - 1];
            });
            num2("รูที่เสา Ø (กำหนดเอง)", dd, 3, 60, 1, mm, [](Feature& g, double v) { g.P["mdd"] = v; });
          }
          // the same on every mullion of this kind at this level
          auto repeat = [this, id](bool anyKind) {
            const Feature* src = model.feat(id);
            if (!src) return;
            const Feature* cw = model.feat(src->s("acw").toInt());
            if (!cw) return;
            const Build::CwLayout L = Build::curtainLayout(*cw, model);
            const int s0 = int(std::lround(src->p("aside"))), l0 = int(std::lround(src->p("aline")));
            const int kind = Build::mullionKind(L, s0, l0);
            QVector<Feature> fs;
            for (int i = 0; i < L.sides.size(); ++i)
              for (int j = 0; j < L.sides[i].pos.size(); ++j) {
                if (j < L.sides[i].mull.size() && !L.sides[i].mull[j]) continue;
                if (i == s0 && j == l0) continue;
                if (!anyKind && Build::mullionKind(L, i, j) != kind) continue;
                bool there = false;
                for (const Feature& o : model.feats)
                  there |= o.type == FT::Part && o.s("acw") == src->s("acw") && int(std::lround(o.p("aside"))) == i &&
                           int(std::lround(o.p("aline"))) == j && std::abs(o.p("aface", 1) - src->p("aface", 1)) < 0.5 &&
                           std::abs(o.p("amode") - src->p("amode")) < 0.5 && std::abs(o.p("az") - src->p("az")) < 1;
                if (there) continue;
                Feature q = *src;
                q.id = 0;
                q.body = 0;
                q.P["aside"] = i, q.P["aline"] = j;
                if (Build::angleOnMullion(model, q).isEmpty()) fs.push_back(q);
              }
            if (fs.isEmpty()) {
              toast("ทุกเสาที่ระดับนี้มีเหล็กฉากแบบนี้แล้ว");
              return;
            }
            onCommitMany(fs, QString("ทำซ้ำเหล็กฉาก %1 ตัว").arg(fs.size()));
            toast(QString("ทำซ้ำเหล็กฉากไป %1 เสา%2 ระดับเดียวกัน · Ctrl+Z ย้อนได้ทีเดียว").arg(fs.size()).arg(anyKind ? QString() : QString(" ชนิดเดียวกัน")));
          };
          QPushButton* same = new QPushButton("ทำซ้ำไปทุกเสาชนิดเดียวกัน · ระดับเดียวกัน");
          same->setObjectName("primary");
          connect(same, &QPushButton::clicked, this, [repeat] { repeat(false); });
          form->addRow(same);
          QPushButton* all = new QPushButton("ทำซ้ำไปทุกเสา (ทุกชนิด) · ระดับเดียวกัน");
          connect(all, &QPushButton::clicked, this, [repeat] { repeat(true); });
          form->addRow(all);
          QLabel* hd = new QLabel("<b>ขนาดฉากและรู</b>");
          form->addRow(hd);
        }
        pnum("ขา A กว้าง", "a", 100, 15, 1000, 1, mm); pnum("ขา B กว้าง", "b", 100, 15, 1000, 1, mm);
        pnum("ความหนา", "t", 8, 1, 50, 1, mm); pnum("ความยาวฉาก", "h", 150, 10, 6000, 1, mm);
        for (const char* leg : {"a", "b"}) {
          const QString L = QString(leg).toUpper();
          QLabel* hd = new QLabel(QString("<b>รูบนขา %1</b>").arg(L));
          form->addRow(hd);
          pnum("จำนวนรู", QString("n") + leg, 1, 0, 50, 0, " รู");
          pnum("ขนาดรู Ø", QString("d") + leg, 14, 1, 100, 1, mm);
          pnum("ห่างจากมุม (ถึงศูนย์รู)", QString("e") + leg, (QString(leg) == "a" ? f.p("a", 100) : f.p("b", 100)) * 0.6, 1, 1000, 1, mm);
          pnum("ระยะห่างรู (ตามยาว)", QString("p") + leg, 80, 5, 6000, 1, mm);
          pnum("กึ่งกลางกลุ่มรู ห่างปลายฉาก", QString("c") + leg, f.p("h", 150) / 2, 0, 6000, 1, mm);
          pnum("ยาวสลอต (0 = รูกลม)", QString("s") + leg, 0, 0, 500, 1, mm);
          const QString vk = QString("v") + leg;
          choice("แนวสลอต", {"ขวางขา (ปรับเข้า-ออก)", "ตามยาวฉาก (ปรับขึ้น-ลง)"}, f.p(vk) > 0.5 ? 1 : 0, [vk](Feature& g, int v) { g.P[vk] = v; });
        }
        {
          // bolts in the holes: anchors through leg A, bolts through leg B; the size by hand (the holes follow) or by the hole
          QLabel* hb = new QLabel("<b>น็อต / พุก ตามรู</b>");
          form->addRow(hb);
          choice("ใส่น็อต / พุก", {"ไม่ใส่", "ใส่ทุกรู (ขา A พุก · ขา B น็อต)"}, f.p("bolts", 1) > 0.5 ? 1 : 0, [this](Feature& g, int v) {
            g.P["bolts"] = v;
            if (v && !g.body2) {
              g.body2 = model.addBody("น็อต / พุก ยึดเหล็กฉาก", "steel_galv");
              if (Body* b = model.body(g.body2)) b->layer = "น็อต / พุก";
            }
          });
          if (f.p("bolts", 1) > 0.5) {
            static const double Ms[] = {8, 10, 12, 16, 20, 24};
            for (const char* leg : {"a", "b"}) {
              const QString mk = QString("m") + leg, dk = QString("d") + leg;
              const double hole = f.p(dk, 14);
              QStringList names{QString("ตามรู Ø%1 (M%2)").arg(hole).arg(Build::boltForHole(hole))};
              int cur = 0;
              for (int q = 0; q < 6; ++q) {
                names << QString("M%1 (รู Ø%2)").arg(Ms[q]).arg(Ms[q] + (Ms[q] >= 12 ? 2 : 1));
                if (std::abs(f.p(mk) - Ms[q]) < 0.01) cur = q + 1;
              }
              choice(QString(leg) == "a" ? "ขนาดพุก ขา A" : "ขนาดน็อต ขา B", names, cur, [mk, dk](Feature& g, int v) {
                if (v <= 0) {
                  g.P.remove(mk);
                  return;
                }
                g.P[mk] = Ms[v - 1];
                g.P[dk] = Ms[v - 1] + (Ms[v - 1] >= 12 ? 2 : 1);  // the holes made to suit
              });
            }
            const Build::AngleBolts ab = Build::angleBolts(f);
            pnum("พุกฝังลึก", "la", std::max(60.0, 8 * (ab.mA > 0 ? ab.mA : 12)), 20, 1000, 0, mm);
            if (!f.S.contains("acw")) pnum("ความหนาชิ้นที่ขา B ยึด", "lg", 10, 1, 500, 0, mm);
            QStringList parts;
            if (ab.nA) parts << QString("พุก M%1 × %2 จำนวน %3 ตัว").arg(ab.mA).arg(ab.lenA).arg(ab.nA);
            if (ab.nB)
              parts << QString("%1 M%2 × %3 จำนวน %4 ชุด").arg(ab.through ? "น็อตทะลุเสา" : "น็อต + แหวน + หัวน็อต").arg(ab.mB).arg(ab.lenB).arg(ab.nB);
            else if (f.S.contains("acw"))
              parts << "ขา B: ไม่ได้เจาะเสา จึงไม่ใส่น็อต (เปิด 'เจาะรูเสาอลูมิเนียม' ด้านบน)";
            info(parts.join(" · ") + " · นับในรายการอุปกรณ์ (BOM) ให้แล้ว · เลือกขนาดน็อตแล้วรูปรับตาม");
          }
        }
        QLabel* fab = new QLabel("อยู่ในรายการผลิต (Cut list) เป็นชิ้นเหล็กฉาก พร้อมตำแหน่งรู/สลอตทุกรู · พิมพ์แบบผลิต PDF / ส่งออก DXF ได้ · ย้ายด้วยเครื่องมือย้าย/หมุน");
        fab->setObjectName("muted");
        fab->setWordWrap(true);
        form->addRow(fab);
      } else if (k == "pip") {
        pnum("เส้นผ่านศูนย์กลางห่วง", "d", 30, 12, 300, 1, mm); pnum("ระยะเผื่อขยับ", "gap", 0.5, 0.3, 5, 2, mm);
      } else if (k == "ball") {
        const bool jack = std::abs(f.p("d", 30) - 30) < 1e-6 && std::abs(f.p("target") - 15) < 1e-6;
        choice("แบบสำเร็จรูป", {"กำหนดเอง", "ลูกแก่นเปตอง Ø30 มม. (10–18 กรัม)"}, jack ? 1 : 0, [](Feature& g, int v) {
          if (v == 1) {
            g.P["d"] = 30;
            g.P["target"] = 15;
            if (Build::ballWeight(g).infillFor(15) >= 0) g.P["infill"] = std::round(Build::ballWeight(g).infillFor(15));
          }
        });
        pnum("เส้นผ่านศูนย์กลาง", "d", 30, 2, 1000, 1, mm);
        choice("พิมพ์แบบ", {"ทั้งลูก (ต้องใช้ซัพพอร์ต)", "สองซีก วางด้านเรียบ (ไม่ใช้ซัพพอร์ต)"}, f.p("halves") > 0.5 ? 1 : 0,
               [](Feature& g, int v) { g.P["halves"] = v; });
        if (f.p("halves") > 0.5) {
          choice("หมุดจัดแนว", {"ไม่มี", "1 รู (กลาง)", "2 รู", "4 รู"}, std::clamp(int(std::lround(f.p("pins", 2))), 0, 3),
                 [](Feature& g, int v) { g.P["pins"] = v == 3 ? 4 : v; });
          pnum("รูหมุด Ø", "pin", 1.9, 0.5, 20, 2, mm);
          pnum("รูลึก", "pdepth", 4, 1, 100, 1, mm);
        }
        QLabel* wh = new QLabel("<b>น้ำหนักเมื่อพิมพ์</b>");
        form->addRow(wh);
        choice("เส้นพลาสติก", Build::filaments(), std::clamp(int(std::lround(f.p("fil", 0))), 0, 5), [](Feature& g, int v) { g.P["fil"] = v; });
        choice("หัวฉีด", Build::nozzles(), std::clamp(int(std::lround(f.p("noz", 1))), 0, 2), [](Feature& g, int v) { g.P["noz"] = v; });
        pnum("จำนวนผนัง (walls)", "walls", 3, 1, 20, 0, " ชั้น");
        pnum("Infill", "infill", 80, 0, 100, 0, " %");
        pnum("น้ำหนักที่ต้องการ (0 = ไม่กำหนด)", "target", 0, 0, 100000, 1, " กรัม");
        const Build::BallWeight bw = Build::ballWeight(f);
        QString info = QString("ประมาณ <b>%1 กรัม</b> · พิมพ์ตัน 100% = %2 กรัม").arg(bw.grams, 0, 'f', 1).arg(bw.solid, 0, 'f', 1);
        const double target = f.p("target");
        if (target > 0) {
          const double inf = bw.infillFor(target);
          info += inf >= 0 ? QString("<br>ได้ %1 กรัม ใช้ infill ≈ <b>%2%</b>").arg(target, 0, 'f', 1).arg(std::round(inf))
                           : QString("<br><span style='color:#c0392b'>%1 กรัม ทำไม่ได้ด้วยวัสดุและขนาดนี้ (ได้ระหว่าง %2–%3 กรัม)</span>")
                                 .arg(target, 0, 'f', 1).arg(bw.rho * bw.shell, 0, 'f', 1).arg(bw.solid, 0, 'f', 1);
        }
        if (std::abs(f.p("d", 30) - 30) <= 1.0)
          info += bw.grams >= 10 && bw.grams <= 18 ? "<br><span style='color:#1d7a47'>✓ ขนาดและน้ำหนักอยู่ในเกณฑ์ลูกแก่นเปตอง (29–31 มม. · 10–18 กรัม)</span>"
                                                   : "<br><span style='color:#c0392b'>น้ำหนักยังไม่อยู่ในเกณฑ์ลูกแก่นเปตอง 10–18 กรัม · ปรับ infill</span>";
        info += f.p("halves") > 0.5 ? "<br>ประกบสองซีกด้วยเส้นพลาสติกตัดสั้นใส่รูหมุด แล้วทากาว · ขัดรอยต่อตรงกลาง"
                                    : "<br>ทั้งลูกต้องเปิดซัพพอร์ตใต้ลูก · ใช้ชั้นบางลงที่หัวท้าย (Variable layer height) ผิวจะเนียน";
        info += "<br>ตัวเลขเป็นค่าประมาณ ±5% · ดูน้ำหนักจริงในโปรแกรมสไลซ์ แล้วชั่งหลังพิมพ์";
        QLabel* wl = new QLabel(info);
        wl->setObjectName("muted");
        wl->setWordWrap(true);
        form->addRow(wl);
      } else if (k == "grille") {
        pnum("กว้าง", "w", 200, 20, 3000, 1, mm); pnum("สูง", "h", 80, 20, 3000, 1, mm);
        pnum("หนาขอบ", "t", 5, 1, 100, 1, mm); pnum("หนาตะแกรง", "mt", 3, 0.6, 100, 1, mm);
        pnum("กว้างขอบ", "fw", 8, 1, 500, 1, mm); pnum("รัศมีมุม", "rc", 6, 0, 500, 1, mm);
        const int pat = std::clamp(int(std::lround(f.p("pat", 0))), 0, 3);
        choice("ลาย", Build::grillePatterns(), pat, [](Feature& g, int v) { g.P["pat"] = v; });
        pnum(pat == 1 ? "ช่องกว้าง" : pat == 3 ? "ระยะร่อง (แนวตั้ง)" : "ขนาดช่อง", "c", 10, 2, 500, 1, mm);
        if (pat == 1) pnum("ช่องสูง", "dh", 6, 2, 500, 1, mm);
        if (pat == 3) pnum("ร่องยาว", "sl", 30, 2, 3000, 1, mm);
        pnum("ซี่ตะแกรงหนา", "rib", 1.6, 0.4, 100, 2, mm);
        pnum("รูยึดมุม Ø (0 = ไม่มี)", "hd", 0, 0, 100, 1, mm);
        QLabel* gl = new QLabel("วางราบกับพื้น พิมพ์ได้โดยไม่ใช้ซัพพอร์ต · ซี่ควรหนาอย่างน้อย 2 เท่าของหัวฉีด (เช่น 0.8 มม. สำหรับหัว 0.4)");
        gl->setObjectName("muted");
        gl->setWordWrap(true);
        form->addRow(gl);
      }
      break;
    }
    default:
      break;
  }
}

// ---------------------------------------------------------------- 1-click yellow toolbar parts & safety check
void MainWindow::quickPart(const QString& kind) {
  Feature f;
  f.type = FT::Part;
  f.S["kind"] = kind;
  onCommitMany({f}, QString("วาง %1 แล้ว · ปรับขนาดได้ที่แผงขวา").arg(Model::featureTitle(f)));
  if (!model.bodies.isEmpty()) selectBody(model.bodies.last().id);
}

void MainWindow::checkToySafety() {
  QStringList warns;
  int checked = 0;
  for (const Body& b : model.bodies) {
    if (!model.bodyShown(b) || !model.shape.contains(b.id) || model.shape[b.id].IsNull()) continue;
    ++checked;
    Bnd_Box bb;
    BRepBndLib::Add(model.placedShape(b.id), bb);
    if (bb.IsVoid()) continue;
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    double maxDim = std::max({dx, dy, dz}), minDim = std::min({dx, dy, dz});
    if (maxDim < 31.7)
      warns << QString("• %1: ขนาดเล็กกว่า 31.7 มม. (%2×%3×%4 มม.) เสี่ยงติดคอเด็กเล็ก")
                   .arg(b.name, num(dx), num(dy), num(dz));
    else if (minDim < 1.5)
      warns << QString("• %1: มีด้านบางมาก (%2 มม.) อาจแตกหักหรือคม").arg(b.name, num(minDim));
  }
  if (checked == 0) {
    toast("ยังไม่มีชิ้นงานให้ตรวจความปลอดภัย", true);
    return;
  }
  QString msg = warns.isEmpty()
                    ? QString("ตรวจแล้วทั้งหมด %1 ชิ้น — ผ่านเกณฑ์ขนาดปลอดภัยเบื้องต้นทั้งหมดครับ").arg(checked)
                    : QString("ตรวจแล้ว %1 ชิ้น พบจุดที่ควรระวัง:\n\n%2").arg(checked).arg(warns.join("\n"));
  QMessageBox::information(this, "ตรวจความปลอดภัยของเล่น", msg);
}
