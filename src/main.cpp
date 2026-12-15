// ChangCAD - entry point.
#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFontDatabase>
#include <QJsonDocument>
#include <QScreen>
#include <QTemporaryDir>
#include <QTextStream>
#include <QTimer>

#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <QFileInfo>

#include "FileIO.h"
#include "MainWindow.h"
#include "Materials.h"

static const char* kStyle = R"(
* { font-family: "Prompt", "Leelawadee UI", "Noto Sans Thai", "Tahoma", sans-serif; font-size: 13px; color: #16181d; }
QWidget#root, QWidget#side, QTabWidget#rtabs, QScrollArea, QScrollArea > QWidget > QWidget { background: #ffffff; }
QWidget#header { background: #ffffff; border-bottom: 1px solid #e2e0db; }
QLabel#brand { font-size: 20px; font-weight: 600; }
QFrame#pill { background: #f4f3f0; border-radius: 13px; }
QToolButton#ws, QToolButton#seg, QToolButton#stage, QToolButton#stageOn { border: 0; border-radius: 10px; padding: 7px 12px; font-size: 14px; background: transparent; }
QToolButton#seg { font-size: 13px; padding: 5px 10px; }
QToolButton#ws:hover, QToolButton#seg:hover { background: #e9e7e2; }
QToolButton#ws:checked { background: #2546f0; color: #ffffff; }
QToolButton#stageOn { background: #16181d; color: #ffffff; }
QToolButton#stage:disabled { color: #9aa0ab; }
QToolButton#flat { border: 0; border-radius: 8px; padding: 5px; background: transparent; }
QToolButton#flat:hover { background: #eef0f6; }
QPushButton#import { background: #f4f3f0; border: 1px solid #e2e0db; border-radius: 12px; padding: 9px 14px; font-size: 14px; }
QPushButton#export { background: #ffc82e; border: 0; border-radius: 12px; padding: 9px 18px; font-size: 14px; font-weight: 600; }
QPushButton#export::menu-indicator { width: 0; image: none; }
QWidget#ribbon { background: #ffffff; border-bottom: 1px solid #e2e0db; }
QFrame#grp { background: #f7f6f3; border-radius: 12px; }
QFrame#grpY { background: #fff3c4; border-radius: 12px; }
QLabel#grpLabel { font-size: 11px; font-weight: 600; color: #5b6070; padding-bottom: 2px; }
QLabel#grpLabelY { font-size: 11px; font-weight: 600; color: #8a6400; padding-bottom: 2px; }
QToolButton#tb { border: 0; border-radius: 10px; padding: 4px 5px; min-width: 54px; font-size: 12px; background: transparent; }
QToolButton#tb:hover { background: #e9ecf5; }
QToolButton#tb:checked { background: #2546f0; color: #ffffff; }
QToolButton#tb:disabled { color: #a9adb8; }
QLabel#h2 { font-size: 15px; font-weight: 600; }
QLabel#h3 { font-size: 13px; font-weight: 600; }
QLabel#muted { color: #5b6070; font-size: 12px; }
QLabel#tipbox { background: #f4f3f0; border-radius: 10px; padding: 9px; color: #5b6070; font-size: 12px; }
QLabel#error { background: #fdecee; color: #b00020; border-radius: 8px; padding: 8px; }
QWidget#viewbar { background: #fbfaf8; border-bottom: 1px solid #e2e0db; }
QWidget#hintbar { background: #ffffff; border-top: 1px solid #e2e0db; }
QLabel#hintTitle { font-weight: 600; }
QLabel#hintText { color: #3f4452; }
QLabel#status { font-size: 12px; }
QLineEdit#value { border: 2px solid #e2e0db; background: #f4f3f0; border-radius: 10px; padding: 6px 10px; font-size: 15px; }
QLineEdit#value:focus { border-color: #2546f0; background: #ffffff; }
QWidget#timeline, QWidget#chips { background: #f9f8f6; }
QWidget#timeline { border-top: 1px solid #e2e0db; }
QToolButton#chip { border: 1px solid #d9d6cf; background: #ffffff; border-radius: 10px; padding: 6px 10px; }
QToolButton#chip:hover { border-color: #2546f0; }
QToolButton#chip:checked { border: 2px solid #2546f0; background: #edf1ff; }
QToolButton#chip[err="true"] { border-color: #e63946; color: #b00020; background: #fff5f5; }
QToolButton#chip[off="true"] { color: #9aa0ab; background: #f2f2f0; }
QTreeWidget { border: 0; background: #ffffff; outline: 0; }
QTreeWidget::item { min-height: 28px; border-radius: 6px; }
QTreeWidget::item:selected { background: #edf1ff; color: #16181d; }
QTabWidget::pane { border: 0; border-left: 1px solid #e2e0db; }
QTabBar::tab { padding: 9px 18px; background: transparent; border: 0; font-weight: 600; color: #5b6070; }
QTabBar::tab:selected { color: #16181d; border-bottom: 2px solid #2546f0; }
QSplitter::handle { background: #e2e0db; }
QDoubleSpinBox, QSpinBox, QComboBox, QLineEdit { border: 1px solid #d9d6cf; border-radius: 8px; padding: 4px 8px; background: #ffffff; min-height: 26px; }
QComboBox::drop-down { border: 0; width: 18px; }
QPushButton { border: 1px solid #d9d6cf; border-radius: 10px; padding: 7px 12px; background: #ffffff; }
QPushButton:hover { border-color: #2546f0; }
QPushButton#primary { background: #2546f0; color: #ffffff; border: 0; font-weight: 600; }
QPushButton#danger { color: #b00020; }
QListWidget { border: 1px solid #ecebe7; border-radius: 10px; background: #ffffff; outline: 0; }
QListWidget::item { border-radius: 8px; padding: 4px; color: #16181d; font-size: 11px; }
QListWidget::item:selected { background: #edf1ff; border: 1px solid #2546f0; }
QMenu { background: #ffffff; border: 1px solid #e2e0db; padding: 6px; }
QMenu::item { padding: 7px 18px; border-radius: 6px; }
QMenu::item:selected { background: #edf1ff; }
QToolTip { background: #16181d; color: #ffffff; border: 0; padding: 6px; }
)";

// Headless checks of the modelling kernel and file formats (used in CI on Windows too).
static int selftest(const QString& outDir) {
  QDir().mkpath(outDir);
  // a Windows GUI program has no console, so the result also goes to selftest.log
  QFile logFile(outDir + "/selftest.log");
  logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text);
  QTextStream out(stdout), log(&logFile);
  log.setEncoding(QStringConverter::Utf8);
  MatLib::get().init();
  int fails = 0;
  auto check = [&](bool ok, const QString& what) {
    QString line = QString(ok ? "ok   " : "FAIL ") + what + "\n";
    out << line;
    out.flush();
    log << line;
    log.flush();
    if (!ok) ++fails;
  };
  Model m;
  // box 80 x 60 x 20 with a Ø20 hole, filleted top edges
  Feature sk;
  sk.type = FT::Sketch;
  sk.id = m.newId();
  SkShape r;
  r.t = "rect";
  r.v[0] = -40; r.v[1] = -30; r.v[2] = 80; r.v[3] = 60; r.v[4] = 5;
  SkShape c;
  c.t = "circle";
  c.v[2] = 10;
  sk.shapes = {r, c};
  m.feats.push_back(sk);
  Feature ex;
  ex.type = FT::Extrude;
  ex.id = m.newId();
  ex.sketch = sk.id;
  ex.picks = FileIO::solidPicks(sk);
  ex.dist = 20;
  ex.body = m.addBody("test", "steel");
  m.feats.push_back(ex);
  m.rebuild();
  check(ex.picks.size() == 1, "solid region of rectangle-with-hole sketch");
  check(m.shape.contains(ex.body), "extrude creates a body");
  GProp_GProps g;
  BRepGProp::VolumeProperties(m.shape[ex.body], g);
  double expect = (80.0 * 60 - (4 - M_PI) * 25 - M_PI * 100) * 20;
  check(std::abs(g.Mass() - expect) < 1, QString("volume %1 ~ %2").arg(g.Mass()).arg(expect));

  Feature sh;
  sh.type = FT::Shell;
  sh.id = m.newId();
  sh.body = ex.body;
  // open the top face
  m.rebuild();
  TopoDS_Face top;
  for (TopExp_Explorer e(m.shape[ex.body], TopAbs_FACE); e.More(); e.Next()) {
    FaceRef fr = Model::faceRef(TopoDS::Face(e.Current()));
    if (fr.n.Z() > 0.99 && std::abs(fr.c.Z() - 20) < 1e-6) top = TopoDS::Face(e.Current());
  }
  check(!top.IsNull(), "find top face");
  Feature fl;
  fl.type = FT::Fillet;
  fl.id = m.newId();
  fl.body = ex.body;
  fl.r = 2;
  for (TopExp_Explorer e(top, TopAbs_EDGE); e.More(); e.Next()) fl.edges.push_back(Model::edgeRef(TopoDS::Edge(e.Current())));
  m.feats.push_back(fl);
  Feature hole;
  hole.type = FT::Hole;
  hole.id = m.newId();
  hole.body = ex.body;
  hole.pl.o = gp_Pnt(30, 20, 20);
  hole.dia = 5;
  m.feats.push_back(hole);
  Feature gear;
  gear.type = FT::Gear;
  gear.id = m.newId();
  gear.pl.o = gp_Pnt(100, 0, 0);
  gear.body = m.addBody("gear", "brass");
  m.feats.push_back(gear);
  Feature brick;
  brick.type = FT::Brick;
  brick.id = m.newId();
  brick.pl.o = gp_Pnt(0, 60, 0);
  brick.body = m.addBody("brick", "abs_red");
  m.feats.push_back(brick);
  Feature rv;
  rv.type = FT::Sketch;
  rv.id = m.newId();
  rv.pl.o = gp_Pnt(0, -100, 0);
  rv.pl.n = gp_Dir(0, -1, 0);
  rv.pl.x = gp_Dir(1, 0, 0);
  SkShape half;
  half.t = "rect";
  half.v[0] = 0; half.v[1] = 0; half.v[2] = 30; half.v[3] = 40;
  rv.shapes = {half};
  m.feats.push_back(rv);
  Feature rev;
  rev.type = FT::Revolve;
  rev.id = m.newId();
  rev.sketch = rv.id;
  rev.picks = {QPointF(15, 20)};
  rev.body = m.addBody("cup", "ceramic");
  m.feats.push_back(rev);
  m.rebuild();
  for (const Feature& f : m.feats) check(f.err.isEmpty(), QString("feature %1 %2 %3").arg(f.id).arg(Model::featureTitle(f), f.err));
  GProp_GProps gr;
  BRepGProp::VolumeProperties(m.shape[rev.body], gr);
  check(std::abs(gr.Mass() - M_PI * 900 * 40) < 5, QString("revolve volume %1").arg(gr.Mass()));

  // shell the revolved cylinder from its top face
  Feature sh2;
  sh2.type = FT::Shell;
  sh2.id = m.newId();
  sh2.body = rev.body;
  sh2.r = 3;
  for (TopExp_Explorer e(m.shape[rev.body], TopAbs_FACE); e.More(); e.Next()) {
    FaceRef fr = Model::faceRef(TopoDS::Face(e.Current()));
    if (fr.n.Z() > 0.99) sh2.faces.push_back(fr);
  }
  m.feats.push_back(sh2);
  m.rebuild();
  check(m.feats.last().err.isEmpty(), "shell " + m.feats.last().err);

  // assembly: two gears in mesh, a sliding part and a part fixed on top of it
  Feature gear2;
  gear2.type = FT::Gear;
  gear2.id = m.newId();
  gear2.z = 10;
  gear2.pl.o = gp_Pnt(100 + 2.0 * (20 + 10) / 2, 0, 0);
  gear2.body = m.addBody("pinion", "steel");
  m.feats.push_back(gear2);
  m.rebuild();
  check(m.gearTeeth(gear.body) == 20 && m.gearTeeth(gear2.body) == 10, "gear teeth lookup");
  Joint j1;
  j1.id = m.newId();
  j1.body = gear.body;
  j1.o = gp_Pnt(100, 0, 0);
  j1.speed = 60;
  m.joints.push_back(j1);
  Joint j2;
  j2.id = m.newId();
  j2.body = gear2.body;
  j2.o = gear2.pl.o;
  j2.drive = false;
  j2.follow = j1.id;
  j2.ratio = -20.0 / 10.0;
  m.joints.push_back(j2);
  Joint js;
  js.id = m.newId();
  js.type = Joint::Slider;
  js.body = brick.body;
  js.d = gp_Dir(1, 0, 0);
  js.speed = 40;
  js.stroke = 20;
  m.joints.push_back(js);
  Joint jf;
  jf.id = m.newId();
  jf.type = Joint::Fixed;
  jf.body = ex.body;
  jf.base = brick.body;
  m.joints.push_back(jf);
  check(std::abs(m.jointValue(m.joints[0], 0.5) - M_PI) < 1e-9, "motor 60 rpm turns half a turn in 0.5 s");
  check(std::abs(m.jointValue(m.joints[1], 0.5) + 2 * M_PI) < 1e-9, "pinion follows at -2x");
  gp_Pnt tip = gp_Pnt(130, 0, 0).Transformed(m.placed(gear.body, 0.5));
  check(tip.Distance(gp_Pnt(70, 0, 0)) < 1e-6, "gear rotates about its own axis");
  check(std::abs(m.jointValue(m.joints[2], 0.5) - 20) < 1e-6, "slider reaches its full stroke after half a cycle");
  gp_Pnt onBox = gp_Pnt(0, 0, 0).Transformed(m.placed(ex.body, 0.5));
  check(onBox.Distance(gp_Pnt(20, 0, 0)) < 1e-6, "fixed part rides on the slider");
  gp_Trsf up;
  up.SetTranslation(gp_Vec(0, 0, 5));
  m.moveBody(brick.body, up);
  check(m.placedShape(ex.body).Location().Transformation().TranslationPart().Z() > 4.99, "moving a part moves what is fixed to it");

  // save / load round trip keeps the result
  QByteArray json = QJsonDocument(m.toJson()).toJson();
  Model m2;
  QString err;
  check(m2.fromJson(QJsonDocument::fromJson(json).object(), &err), "load .ccad");
  m2.rebuild();
  GProp_GProps g2;
  BRepGProp::VolumeProperties(m2.shape[ex.body], g2);
  GProp_GProps g1;
  BRepGProp::VolumeProperties(m.shape[ex.body], g1);
  check(std::abs(g1.Mass() - g2.Mass()) < 1e-6, "round trip volume");
  check(m2.joints.size() == 4 && std::abs(m2.jointValue(m2.joints[1], 0.5) + 2 * M_PI) < 1e-9 &&
            gp_Pnt(0, 0, 0).Transformed(m2.placed(ex.body, 0)).Distance(gp_Pnt(0, 0, 5)) < 1e-6,
        "round trip joints and placement");

  QDir().mkpath(outDir);
  for (QString f : {"step", "iges", "stl", "obj", "glb", "brep"}) {
    QString p = outDir + "/selftest." + (f == "iges" ? "igs" : f);
    QString e;
    bool ok = FileIO::exportModel(m, p, f, {}, &e);
    check(ok && QFileInfo(p).size() > 0, QString("export %1 (%2 bytes) %3").arg(f).arg(QFileInfo(p).size()).arg(e));
  }
  for (QString f : {"step", "igs", "stl", "brep"}) {
    TopoDS_Shape s;
    QString e;
    bool ok = FileIO::importShape(outDir + "/selftest." + f, s, &e);
    check(ok && !s.IsNull(), QString("import %1 %2").arg(f, e));
  }
  // DXF with a rectangle (lines) and a circle hole
  QString dxf = outDir + "/selftest.dxf";
  {
    QFile f(dxf);
    f.open(QIODevice::WriteOnly);
    QTextStream t(&f);
    t << "0\nSECTION\n2\nENTITIES\n";
    double P[5][2] = {{0, 0}, {100, 0}, {100, 50}, {0, 50}, {0, 0}};
    for (int i = 0; i < 4; ++i)
      t << "0\nLINE\n8\n0\n10\n" << P[i][0] << "\n20\n" << P[i][1] << "\n11\n" << P[i + 1][0] << "\n21\n" << P[i + 1][1] << "\n";
    t << "0\nCIRCLE\n8\n0\n10\n50\n20\n25\n40\n10\n0\nENDSEC\n0\nEOF\n";
  }
  FileIO::DxfResult dr;
  bool dxfOk = FileIO::importDxf(dxf, dr, &err);
  check(dxfOk && dr.loops.size() == 2 && std::abs(dr.w - 100) < 1e-6, QString("dxf loops %1 size %2").arg(dr.loops.size()).arg(dr.w));
  out << (fails ? "SELFTEST FAILED " : "SELFTEST PASSED ") << fails << "\n";
  log << (fails ? "SELFTEST FAILED " : "SELFTEST PASSED ") << fails << "\n";
  return fails ? 1 : 0;
}

int main(int argc, char** argv) {
  QStringList args;
  for (int i = 1; i < argc; ++i) args << QString::fromLocal8Bit(argv[i]);
  bool test = args.contains("--selftest");
  if (test) qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication::setAttribute(Qt::AA_DontCreateNativeWidgetSiblings);
  QApplication app(argc, argv);
  app.setApplicationName("ChangCAD");
  app.setOrganizationName("ChangCAD");
  app.setApplicationDisplayName("ช่างแคด");
  app.setApplicationVersion(CHANGCAD_VERSION);
  for (const char* f : {":/fonts/Prompt-Regular.ttf", ":/fonts/Prompt-Medium.ttf", ":/fonts/Prompt-SemiBold.ttf"}) QFontDatabase::addApplicationFont(f);
  if (test) {
    int i = args.indexOf("--selftest");
    QString dir = i + 1 < args.size() && !args[i + 1].startsWith("--") ? args[i + 1] : QDir::tempPath() + "/changcad-selftest";
    return selftest(dir);
  }
  app.setStyle("Fusion");
  app.setStyleSheet(kStyle);

  MainWindow w;
  QString shot;
  int si = args.indexOf("--shot");
  if (si >= 0 && si + 1 < args.size()) shot = args[si + 1];
  int sz = args.indexOf("--size");
  if (sz >= 0 && sz + 1 < args.size()) {
    QStringList p = args[sz + 1].split('x');
    if (p.size() == 2) w.resize(p[0].toInt(), p[1].toInt());
  } else {
    w.resize(1500, 920);
  }
  if (shot.isEmpty() && sz < 0) w.showMaximized();
  else w.show();
  int di = args.indexOf("--demo");
  QString demo = di >= 0 && di + 1 < args.size() ? args[di + 1] : QString();
  for (const QString& a : args)
    if (!a.startsWith("--") && a.endsWith(".ccad", Qt::CaseInsensitive) && QFile::exists(a)) {
      QTimer::singleShot(0, &w, [&w, a] { w.openFile(a); });
      break;
    }
  if (!demo.isEmpty()) QTimer::singleShot(50, &w, [&w, demo] { w.loadDemo(demo); });
  int ti = args.indexOf("--tool");
  if (ti >= 0 && ti + 1 < args.size()) {
    int t = args[ti + 1].toInt();
    QTimer::singleShot(400, &w, [&w, t] { w.viewer()->setTool(Tool(t)); });
  }
  int ai = args.indexOf("--asm");
  if (ai >= 0) {
    // --asm [seconds] [--explode 0..1] [--play]
    double t = ai + 1 < args.size() && !args[ai + 1].startsWith("--") ? args[ai + 1].toDouble() : 0;
    int ei = args.indexOf("--explode");
    double ex = ei >= 0 && ei + 1 < args.size() ? args[ei + 1].toDouble() : 0;
    bool play = args.contains("--play");
    QTimer::singleShot(300, &w, [&w, t, ex, play] { w.showAssembly(t, ex, play); });
  }
  if (!shot.isEmpty()) {
    QTimer::singleShot(2500, &w, [&w, shot] {
      QApplication::processEvents();
      QPixmap pm = w.screen()->grabWindow(0, w.x(), w.y(), w.width(), w.height());
      pm.save(shot);
      QApplication::quit();
    });
  }
  return app.exec();
}
