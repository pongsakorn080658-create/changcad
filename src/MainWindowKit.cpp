// ChangCAD - toy vehicle kits in the main window: put a kit in, change its settings, joints for the play page,
// the parts list and assembly steps, print files and the Arduino code.
#include "MainWindow.h"

#include "Materials.h"
#include "ToyKit.h"
#include "Viewer.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QPushButton>
#include <QSaveFile>
#include <QSettings>
#include <QTextBrowser>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <BRepMesh_IncrementalMesh.hxx>
#include <StlAPI_Writer.hxx>

#include <algorithm>
#include <functional>

QIcon mwIcon(const QString& name, int px);  // MainWindow.cpp

namespace {

QString roleKey(const QString& role, int i) { return role + "#" + QString::number(i); }
QString roleKey(const Feature& f) { return roleKey(f.s("role"), int(std::lround(f.p("i")))); }

// colour choices of the kit panel: body, trim (grille, mirrors) and rims
const QStringList& paintChoices() {
  static const QStringList v = {"abs_red",    "pla_bronze", "pla_purple", "pla_teal",   "pla_navy",   "abs_blue",  "abs_green",
                                "abs_yellow", "pla_orange", "pla_pearl",  "abs_white",  "pla_silver", "pla_gunmetal",
                                "abs_grey",   "pla_matte_black", "abs_black", "pla_carbon", "pla_gold"};
  return v;
}
const QStringList& trimChoices() {
  static const QStringList v = {"pla_matte_black", "pla_carbon", "pla_chrome", "pla_silver", "pla_gunmetal", "abs_white", "abs_red", "pla_bronze"};
  return v;
}
const QStringList& rimChoices() {
  static const QStringList v = {"pla_gunmetal", "pla_bronze", "pla_chrome", "pla_silver", "pla_gold", "pla_matte_black", "abs_white", "abs_red"};
  return v;
}

}  // namespace

int MainWindow::kitOf(const Feature& f) {
  return f.type == FT::Part && f.s("kind") == "rc" ? std::max(1, int(std::lround(f.p("kit", 1)))) : 0;
}

QVector<int> MainWindow::kitSteps(int kitNo) const {
  QVector<int> out;
  for (int i = 0; i < model.feats.size(); ++i)
    if (kitOf(model.feats[i]) == kitNo) out << i;
  return out;
}

// a kit part step from the kit settings and one item
static Feature kitStep(const Feature& base, const Kit::Item& it) {
  Feature f = base;
  f.id = 0;
  f.body = f.body2 = f.body3 = 0;
  f.err.clear();
  f.S["role"] = it.role;
  f.P["i"] = it.i;
  f.S["title"] = it.title;
  f.S["mat"] = it.mat;
  f.P["printed"] = it.printed ? 1 : 0;
  f.S["slot"] = it.slot;
  return f;
}

void MainWindow::kitMenu(QWidget* under) {
  QMenu m;
  m.setToolTipsVisible(true);
  for (const QString& v : Kit::vehicleIds()) {
    QAction* a = m.addAction(mwIcon("rc_" + v, 22), Kit::vehicleName(v));
    a->setToolTip("ชุดชิ้นส่วนให้พิมพ์ 3 มิติแล้วประกอบเอง · เลือกแผงวงจรบังคับได้ที่แผงขวา");
    connect(a, &QAction::triggered, this, [this, v] { addVehicleKit(v); });
  }
  m.exec(under ? under->mapToGlobal(QPoint(0, under->height())) : QCursor::pos());
}

void MainWindow::addVehicleKit(const QString& veh) {
  int kitNo = 1;
  double yNext = 0;
  for (const Feature& f : model.feats)
    if (int k = kitOf(f)) {
      kitNo = std::max(kitNo, k + 1);
      yNext = std::min(yNext, f.pl.o.Y() - 300 * f.p("sc", 100) / 100.0);
    }
  Feature base = Kit::defaults(veh);
  base.P["kit"] = kitNo;
  base.pl.o = gp_Pnt(0, yNext, 0);  // a second kit stands beside the first
  QApplication::setOverrideCursor(Qt::WaitCursor);
  pushUndo();
  const int set = model.newSetId();
  int first = 0;
  for (const Kit::Item& it : Kit::items(base)) {
    Feature f = kitStep(base, it);
    f.id = model.newId();
    assignParts(f);
    if (Body* b = model.body(f.body)) b->set = set;
    if (!first) first = f.body;
    model.feats.push_back(f);
  }
  makeKitJoints(kitNo);
  selFeature = 0;
  rebuild(kitNo > 1);
  QApplication::restoreOverrideCursor();
  if (first) selectBody(first);
  toast(QString("วาง%1แล้ว · ตั้งแผงวงจร ขนาด สี ที่แผงขวา · กด \"เล่น\" ในหน้าประกอบเพื่อดูล้อหมุน").arg(Kit::vehicleName(veh)));
}

// the joints of a kit, from its settings, placed where each part's step stands
void MainWindow::makeKitJoints(int kitNo) {
  QHash<QString, const Feature*> byRole;
  const Feature* first = nullptr;
  QSet<int> bodies;
  for (const Feature& f : model.feats)
    if (kitOf(f) == kitNo) {
      byRole.insert(roleKey(f), &f);
      bodies.insert(f.body);
      if (!first) first = &f;
    }
  model.joints.erase(std::remove_if(model.joints.begin(), model.joints.end(), [&](const Joint& j) { return bodies.contains(j.body); }),
                     model.joints.end());
  if (!first) return;
  QHash<QString, int> jointOf;
  QVector<QPair<int, QString>> follows;
  QSet<int> done;
  for (const Kit::JointSpec& s : Kit::joints(*first)) {
    const Feature* f = byRole.value(roleKey(s.role, s.i));
    if (!f || !f->body || done.contains(f->body)) continue;  // one joint per part
    done.insert(f->body);
    const gp_Trsf T = Kit::placeOf(*f);
    Joint j;
    j.id = model.newId();
    j.type = s.type;
    j.body = f->body;
    if (!s.baseRole.isEmpty())
      if (const Feature* b = byRole.value(roleKey(s.baseRole, s.baseI))) j.base = b->body;
    j.o = s.o.Transformed(T);
    j.d = s.d.Transformed(T);
    j.drive = s.drive;
    j.speed = s.speed;
    j.swingLo = s.lo;
    j.swingHi = s.hi;
    j.ratio = s.ratio;
    j.stroke = 0;
    model.joints.push_back(j);
    jointOf.insert(roleKey(s.role, s.i), j.id);
    if (!s.followRole.isEmpty()) follows.push_back({int(model.joints.size()) - 1, roleKey(s.followRole, s.followI)});
  }
  for (const auto& fw : follows) {
    Joint& j = model.joints[fw.first];
    j.follow = jointOf.value(fw.second);
    if (j.follow) j.drive = false;
  }
}

// new settings for a whole kit: parts that stay keep their bodies (name, colour, group); parts that the new
// settings no longer have go; new ones come in; the joints are made again
void MainWindow::editKit(int kitNo, const std::function<void(Feature&)>& edit, const QString& what) {
  const QVector<int> idx = kitSteps(kitNo);
  if (idx.isEmpty()) return;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  pushUndo();
  Feature base = model.feats[idx[0]];
  edit(base);
  const QString veh = base.s("veh");
  const QVector<Kit::Item> items = Kit::items(base);
  QHash<QString, Kit::Item> want;
  for (const Kit::Item& it : items) want.insert(roleKey(it.role, it.i), it);
  int set = 0;
  if (const Body* b = model.body(model.feats[idx[0]].body)) set = b->set;
  QSet<QString> have;
  QVector<int> drop;
  for (int i : idx) {
    Feature& f = model.feats[i];
    const QString k = roleKey(f);
    if (!want.contains(k) || have.contains(k)) {
      drop << i;
      continue;
    }
    have.insert(k);
    const Kit::Item& it = want[k];
    const QString oldTitle = f.s("title"), oldColour = Kit::colourOf(f);
    const Plane3 pl = f.pl;
    Feature g = kitStep(base, it);
    g.id = f.id;
    g.body = f.body;
    g.pl = pl;
    g.off = f.off;
    if (Body* b = model.body(f.body)) {
      if (b->name == oldTitle) b->name = it.title;
      // the colour follows the settings unless the user painted this part by hand
      if (b->mat == oldColour) b->mat = Kit::colourOf(g);
    }
    f = g;
  }
  std::sort(drop.begin(), drop.end());
  for (int k = drop.size() - 1; k >= 0; --k) model.feats.removeAt(drop[k]);
  int at = 0;
  for (int i = 0; i < model.feats.size(); ++i)
    if (kitOf(model.feats[i]) == kitNo) at = i + 1;
  for (const Kit::Item& it : items) {
    if (have.contains(roleKey(it.role, it.i))) continue;
    Feature f = kitStep(base, it);
    f.id = model.newId();
    assignParts(f);
    if (Body* b = model.body(f.body)) b->set = set;
    model.feats.insert(at++, f);
  }
  makeKitJoints(kitNo);
  model.pruneJoints();
  rebuild();
  QApplication::restoreOverrideCursor();
  toast(what);
}

void MainWindow::deleteKit(int kitNo) {
  const QVector<int> idx = kitSteps(kitNo);
  if (idx.isEmpty()) return;
  pushUndo();
  for (int k = idx.size() - 1; k >= 0; --k) model.feats.removeAt(idx[k]);
  selFeature = 0;
  selBody = 0;
  selMany.clear();
  rebuild();
  model.pruneJoints();
  toast("ลบชุดรถแล้ว · Ctrl+Z ย้อนได้");
}

// ---------------------------------------------------------------- the kit panel
void MainWindow::fillKitProps(const Feature& f, QFormLayout*& form) {
  const int kitNo = kitOf(f);
  const QString veh = f.s("veh", "car");
  const int ctl = int(std::lround(f.p("ctl", 1)));
  auto later = [this, kitNo](const QString& what, std::function<void(Feature&)> edit) {
    QTimer::singleShot(0, this, [this, kitNo, what, edit] { editKit(kitNo, edit, what); });
  };
  QLabel* head = new QLabel(QString("<b>%1</b> · ชุดที่ %2<br><span style='color:#7a7f87'>ชิ้นนี้: %3 · %4</span>")
                                .arg(Kit::vehicleName(veh))
                                .arg(kitNo)
                                .arg(f.s("title").toHtmlEscaped(), f.p("printed", 1) > 0.5 ? "พิมพ์ 3 มิติ" : "ซื้อสำเร็จ"));
  head->setWordWrap(true);
  form->addRow(head);
  auto combo = [&](const QString& label, const QStringList& items, int cur, std::function<void(Feature&, int)> set, const QString& tip = QString()) {
    QComboBox* cb = new QComboBox;
    cb->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    cb->setMinimumContentsLength(8);
    cb->addItems(items);
    cb->setCurrentIndex(cur);
    cb->setToolTip(tip);
    connect(cb, &QComboBox::currentIndexChanged, this, [later, label, set](int v) {
      later("เปลี่ยน" + label + "แล้ว", [set, v](Feature& g) { set(g, v); });
    });
    form->addRow(label, cb);
    return cb;
  };
  auto spin = [&](const QString& label, const QString& key, double def, double lo, double hi, int dec, const QString& suffix, const QString& tip) {
    QDoubleSpinBox* sb = new QDoubleSpinBox;
    sb->setRange(lo, hi);
    sb->setDecimals(dec);
    sb->setValue(f.p(key, def));
    sb->setSuffix(suffix);
    sb->setKeyboardTracking(false);
    sb->setToolTip(tip);
    connect(sb, &QDoubleSpinBox::valueChanged, this, [later, label, key](double v) {
      later("แก้" + label + "แล้ว", [key, v](Feature& g) { g.P[key] = v; });
    });
    form->addRow(label, sb);
  };
  auto check = [&](const QString& label, const QString& key, const QString& tip) {
    QCheckBox* c = new QCheckBox(label);
    c->setChecked(f.p(key, 1) > 0.5);
    c->setToolTip(tip);
    connect(c, &QCheckBox::toggled, this, [later, label, key](bool on) {
      later(label + (on ? " · เปิด" : " · ปิด"), [key, on](Feature& g) { g.P[key] = on ? 1 : 0; });
    });
    form->addRow(QString(), c);
  };
  QStringList vnames;
  for (const QString& v : Kit::vehicleIds()) vnames << Kit::vehicleName(v);
  combo("แบบรถ", vnames, std::max(0, int(Kit::vehicleIds().indexOf(veh))),
        [](Feature& g, int v) {
          g.S["veh"] = Kit::vehicleIds().value(v, "car");
          g.S.remove("paint");
          g.S.remove("trim");
          g.S.remove("rimc");
        },
        "เปลี่ยนแบบรถ: ชิ้นทั้งชุดทำใหม่");
  combo("แผงวงจร", Kit::controlNames(), std::clamp(ctl, 0, 3), [](Feature& g, int v) { g.P["ctl"] = v; },
        "ไม่ใส่: เข็นเล่น · วิทยุ: รีโมทพร้อมตัวรับ 2.4GHz + ESC · ESP32: คุมผ่าน Wi-Fi จากมือถือ (เว็บ) · Nano: คุมผ่านแอปบลูทูธ");
  spin("ขนาด", "sc", 100, 100, 150, 0, " %", "ขยายทั้งคันแต่ชิ้นซื้อ (มอเตอร์ บอร์ด) ขนาดเดิม · ขยายแล้วมีที่ใส่ของมากขึ้น");
  spin("ระยะเผื่อสวม", "tol", 0.2, 0, 0.8, 2, " มม.", "ช่องว่างระหว่างชิ้นที่สวมกัน: เครื่องพิมพ์ละเอียด 0.15 · ทั่วไป 0.2-0.3");
  spin("ฐานพิมพ์", "bed", 220, 100, 1000, 0, " มม.", "ขนาดฐานพิมพ์ของเครื่อง ใช้ตรวจว่าชิ้นใหญ่เกินไหม");
  if (veh == "pickup")
    combo("ทรงรถ", {"ซิ่ง โหลดเตี้ย ล้อล้น", "เดิมๆ จากโรงงาน", "ยกสูง ออฟโรด"}, std::clamp(int(std::lround(f.p("style"))), 0, 2),
          [](Feature& g, int v) { g.P["style"] = v; },
          "ซิ่ง: ซุ้มล้อโป่ง ล้อก้านถี่ลึก ยางแก้มเตี้ย · เดิม: ล้อ 5 ก้าน · ยกสูง: ยางดอกบั้งใหญ่ ล้อ 6 ก้าน ตัวรถยกสูง");
  if (veh == "truck") check("กระบะดั๊ม (ยกเทได้)", "dump", "ปิด = กระบะคอกไม้ข้างสูง");
  if (veh == "moto" || veh == "bike") check("ล้อพยุงข้าง", "trainer", "รถสองล้อตั้งเองไม่ได้ ใส่ล้อพยุงให้วิ่งได้จริง" + QString(veh == "bike" ? " · ปิด = ได้ขาตั้งยกล้อหลังไว้ตั้งโชว์" : ""));
  {
    QCheckBox* c = new QCheckBox("แยกชิ้นให้ดู (ภาพระเบิด)");
    c->setChecked(f.p("exp") > 0.5);
    c->setToolTip("ดึงชิ้นออกจากกันเพื่อดูว่าประกอบยังไง · ไม่เปลี่ยนรูปชิ้น");
    connect(c, &QCheckBox::toggled, this, [later](bool on) {
      later(on ? "แยกชิ้นให้ดูแล้ว" : "ประกอบกลับแล้ว", [on](Feature& g) { g.P["exp"] = on ? 1 : 0; });
    });
    form->addRow(QString(), c);
  }
  {
    // colours: body, trim (grille, mirrors) and rims, each only when the vehicle has such parts
    bool hasTrim = false, hasRim = false;
    QString trimDef, rimDef;
    for (const Kit::Item& it : Kit::items(f)) {
      if (it.slot == "trim" && !hasTrim) hasTrim = true, trimDef = it.mat;
      if (it.slot == "rim" && !hasRim) hasRim = true, rimDef = it.mat;
    }
    auto colourBox = [&](const QString& label, const QString& key, QStringList mats, const QString& def, const QString& tip) {
      if (!mats.contains(def)) mats.prepend(def);
      QComboBox* cb = new QComboBox;
      const QString cur = f.s(key, def);
      if (!mats.contains(cur)) mats.prepend(cur);
      for (const QString& m : mats) {
        const Mat* mt = MatLib::get().find(m);
        cb->addItem(mt ? MatLib::get().swatch(*mt, 16) : QIcon(), mt ? mt->name : m, m);
      }
      cb->setCurrentIndex(std::max(0, int(mats.indexOf(cur))));
      cb->setToolTip(tip);
      connect(cb, &QComboBox::currentIndexChanged, this, [later, cb, key, label](int) {
        const QString m = cb->currentData().toString();
        later("เปลี่ยน" + label + "แล้ว", [m, key](Feature& g) { g.S[key] = m; });
      });
      form->addRow(label, cb);
    };
    colourBox("สีตัวรถ", "paint", paintChoices(), Kit::mainMat(veh), "สีเส้นพลาสติกที่ใช้พิมพ์ตัวรถ · PLA ซิลค์/เมทัลลิกพิมพ์ออกมาเงาเหมือนสีรถ");
    if (hasTrim) colourBox("สีชิ้นตกแต่ง", "trim", trimChoices(), trimDef, "กระจังหน้า ช่องลม กระจกมองข้าง · ใช้สีต่างจากตัวรถได้ (ทูโทน)");
    if (hasRim) colourBox("สีล้อ", "rimc", rimChoices(), rimDef, "สีแม็ก/กระทะล้อ");
  }
  propsLay->addLayout(form);
  form = new QFormLayout;

  // what the kit needs, at a glance
  const QStringList pr = Kit::problems(f);
  int prints = 0, bought = 0;
  for (const Kit::Item& it : Kit::items(f)) (it.printed ? prints : bought)++;
  QLabel* sum = new QLabel(QString("ชิ้นพิมพ์ %1 ชิ้น · ของซื้อ %2 รายการ%3")
                               .arg(prints)
                               .arg(bought)
                               .arg(pr.isEmpty() ? QString(" · <span style='color:#1a7f37'>พิมพ์ได้ทุกชิ้นบนฐาน %1 มม.</span>").arg(int(f.p("bed", 220)))
                                                 : "<br><span style='color:#b42318'>⚠ " + pr.join("<br>⚠ ").toHtmlEscaped().replace("&lt;br&gt;⚠ ", "<br>⚠ ") + "</span>"));
  sum->setWordWrap(true);
  propsLay->addWidget(sum);
  auto button = [&](const QString& text, const QString& tip, std::function<void()> fn, bool primary = false) {
    QPushButton* b = new QPushButton(text);
    b->setToolTip(tip);
    if (primary) b->setObjectName("primary");
    connect(b, &QPushButton::clicked, this, fn);
    propsLay->addWidget(b);
    return b;
  };
  const int fid = f.id;
  button("รายการชิ้น · ต่อสายไฟ · วิธีประกอบ", "ชิ้นที่ต้องพิมพ์ ของที่ต้องซื้อ ผังต่อสาย และขั้นตอนประกอบทีละข้อ", [this, fid] { showKitReport(fid); }, true);
  button("ส่งออกไฟล์พิมพ์ทั้งชุด (STL)", "ทุกชิ้นพิมพ์ วางในท่าที่พิมพ์ได้ทันที + วิธีประกอบ + โค้ด Arduino ในโฟลเดอร์เดียว",
         [this, fid] { exportKit(fid); });
  if (ctl >= 2)
    button("บันทึกโค้ด Arduino (.ino)", ctl == 2 ? "ESP32-C3: ปล่อย Wi-Fi ให้มือถือต่อแล้วเปิดหน้าเว็บบังคับ" : "Arduino Nano + HC-05: บังคับด้วยแอปบลูทูธ",
           [this, fid] { exportKitSketch(fid); });
  button("ดูการขยับ (หน้าประกอบ)", "ล้อหมุน พวงมาลัยเลี้ยว บูมแขนขุดขยับ ตามข้อต่อที่ตั้งให้แล้ว", [this] { setStage(true); });
  QPushButton* del = button("ลบทั้งชุด", "ลบทุกชิ้นของรถคันนี้", [this, kitNo] { deleteKit(kitNo); });
  del->setObjectName("danger");
}

// ---------------------------------------------------------------- parts list, wiring, steps
void MainWindow::showKitReport(int featureId) {
  const Feature* f = model.feat(featureId);
  if (!f) return;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const QString html = Kit::report(*f);
  QApplication::restoreOverrideCursor();
  QDialog d(this);
  d.setWindowTitle("ชุดประกอบ: " + Kit::vehicleName(f->s("veh")));
  d.resize(760, 820);
  QVBoxLayout* l = new QVBoxLayout(&d);
  QTextBrowser* tb = new QTextBrowser;
  tb->setOpenExternalLinks(true);
  tb->setHtml(html);
  l->addWidget(tb, 1);
  QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Close);
  bb->button(QDialogButtonBox::Close)->setText("ปิด");
  QPushButton* save = bb->addButton("บันทึกเป็นไฟล์ (HTML)", QDialogButtonBox::ActionRole);
  connect(save, &QPushButton::clicked, &d, [this, html, f] {
    QSettings st;
    const QString dir = st.value("kitDir", QDir::homePath()).toString();
    QString p = QFileDialog::getSaveFileName(this, "บันทึกวิธีประกอบ", QDir(dir).filePath(f->s("veh") + "_วิธีประกอบ.html"), "HTML (*.html)");
    if (p.isEmpty()) return;
    QSaveFile o(p);
    if (o.open(QIODevice::WriteOnly)) {
      o.write("<!doctype html><meta charset='utf-8'>" + html.toUtf8());
      if (o.commit()) {
        st.setValue("kitDir", QFileInfo(p).absolutePath());
        toast("บันทึกแล้ว: " + QFileInfo(p).fileName());
        return;
      }
    }
    toast("บันทึกไม่สำเร็จ", true);
  });
  connect(bb, &QDialogButtonBox::rejected, &d, &QDialog::reject);
  l->addWidget(bb);
  d.exec();
}

bool MainWindow::writeKitSketch(const Feature& f, const QString& path) {
  const QString code = Kit::sketch(f);
  if (code.isEmpty()) return false;
  QSaveFile o(path);
  if (!o.open(QIODevice::WriteOnly)) return false;
  o.write(code.toUtf8());
  return o.commit();
}

void MainWindow::exportKitSketch(int featureId) {
  const Feature* f = model.feat(featureId);
  if (!f) return;
  QSettings st;
  const QString dir = st.value("kitDir", QDir::homePath()).toString();
  // the Arduino IDE wants a sketch in a folder of the same name
  const QString name = Kit::sketchName(*f);
  QString p = QFileDialog::getSaveFileName(this, "บันทึกโค้ด Arduino", QDir(dir).filePath(QFileInfo(name).completeBaseName() + "/" + name),
                                           "Arduino (*.ino)");
  if (p.isEmpty()) return;
  QDir().mkpath(QFileInfo(p).absolutePath());
  if (writeKitSketch(*f, p)) {
    st.setValue("kitDir", QFileInfo(QFileInfo(p).absolutePath()).absolutePath());
    toast("บันทึกโค้ดแล้ว: " + QFileInfo(p).fileName() + " · เปิดด้วย Arduino IDE แล้วอัปโหลด");
  } else {
    toast("บันทึกโค้ดไม่สำเร็จ", true);
  }
}

// every printed part lying the way it prints, one STL each, with the steps and the code beside them
void MainWindow::exportKit(int featureId) {
  const Feature* f0 = model.feat(featureId);
  if (!f0) return;
  const Feature kit = *f0;
  QSettings st;
  const QString base = st.value("kitDir", QDir::homePath()).toString();
  QString dir = QFileDialog::getExistingDirectory(this, "เลือกโฟลเดอร์ที่จะเก็บไฟล์พิมพ์", base);
  if (dir.isEmpty()) return;
  st.setValue("kitDir", dir);
  const QString sub = QString("ChangCAD_%1_%2").arg(kit.s("veh")).arg(int(std::lround(kit.p("sc", 100))));
  QDir out(QDir(dir).filePath(sub));
  out.mkpath(".");
  QApplication::setOverrideCursor(Qt::WaitCursor);
  int n = 0, bad = 0;
  for (const Kit::Item& it : Kit::items(kit)) {
    if (!it.printed) continue;
    Feature g = kit;
    g.S["role"] = it.role;
    g.P["i"] = it.i;
    TopoDS_Shape s = Kit::printShape(g);
    if (s.IsNull()) {
      ++bad;
      continue;
    }
    BRepMesh_IncrementalMesh mesh(s, 0.04, Standard_False, 0.25, Standard_True);
    const QString file = QString("%1_%2_%3.stl").arg(++n, 2, 10, QChar('0')).arg(it.role).arg(it.i + 1);
    StlAPI_Writer w;
    w.ASCIIMode() = Standard_False;
    if (!w.Write(s, out.filePath(file).toLocal8Bit().constData())) ++bad;
  }
  {
    QSaveFile o(out.filePath("วิธีประกอบ.html"));
    if (o.open(QIODevice::WriteOnly)) {
      o.write("<!doctype html><meta charset='utf-8'>" + Kit::report(kit).toUtf8());
      o.commit();
    }
  }
  if (!Kit::sketchName(kit).isEmpty()) {
    const QString name = Kit::sketchName(kit);
    const QString sd = out.filePath(QFileInfo(name).completeBaseName());
    QDir().mkpath(sd);
    writeKitSketch(kit, QDir(sd).filePath(name));
  }
  QApplication::restoreOverrideCursor();
  if (bad) toast(QString("ส่งออก %1 ชิ้น · ไม่สำเร็จ %2 ชิ้น").arg(n - bad).arg(bad), true);
  else toast(QString("ส่งออก %1 ชิ้นแล้ว + วิธีประกอบ ใน %2").arg(n).arg(sub));
  QDesktopServices::openUrl(QUrl::fromLocalFile(out.absolutePath()));
}
