// ChangCAD - entry point.
#include <QThread>
#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFontDatabase>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QScreen>
#include <QTemporaryDir>
#include <QTextStream>
#include <QTimer>
#include <QMouseEvent>
#include <QElapsedTimer>

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <QPolygonF>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <QFileInfo>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <gp_Lin.hxx>

#include "Build.h"
#include "Fab.h"
#include "FileIO.h"
#include "FabSheet.h"
#include "MeshImport.h"
#include "Plan.h"
#include "MainWindow.h"
#include <OSD.hxx>
#include <Standard_Failure.hxx>
#include <QPointer>
#include <new>
#include <stdexcept>
#include "Materials.h"
#include "IconArt.h"
#include "Kits.h"
#include "Alu.h"
#include "ToyKit.h"
#include "Edition.h"
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <StlAPI_Writer.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <QSet>
#include <QSvgRenderer>
#include <QPainter>
#include <QImage>

static const char* kStyle = R"(
* { font-family: "IBM Plex Sans Thai", "Leelawadee UI", "Noto Sans Thai", "Segoe UI", sans-serif; font-size: 13px; color: #1f2328; }
QWidget#root, QWidget#side, QTabWidget#rtabs, QScrollArea, QScrollArea > QWidget > QWidget { background: #ffffff; }
QWidget#header { background: #23272e; }
QWidget#header QLabel { color: #e6e8eb; }
QLabel#brand { font-family: "IBM Plex Sans Thai SemiBold"; font-size: 14px; color: #ffffff; }
QLabel#fileLbl { color: #b9bfc7; font-size: 12px; }
QFrame#hsep { background: #454c57; }
QToolButton#hdr { border: 0; border-radius: 4px; padding: 4px; background: transparent; }
QToolButton#hdr:hover { background: #363c46; }
QToolButton#hdr::menu-indicator { image: none; width: 0; }
QToolButton#hdrBtn { border: 1px solid #4a515c; border-radius: 4px; padding: 3px 10px; background: transparent; color: #e6e8eb; font-size: 12px; }
QToolButton#hdrBtn:hover { background: #363c46; }
QToolButton#hdrAccent { border: 0; border-radius: 4px; padding: 4px 14px; background: #2f7ff0; color: #ffffff; font-family: "IBM Plex Sans Thai Medium"; font-size: 12px; }
QToolButton#hdrAccent:hover { background: #2a71d6; }
QToolButton#hdrAccent::menu-indicator { image: none; width: 0; }
QWidget#wsbar { background: #eef0f3; border-bottom: 1px solid #d5dae0; }
QToolButton#wstab { border: 0; border-bottom: 2px solid transparent; padding: 5px 16px 4px 16px; background: transparent; color: #4d5560; font-family: "IBM Plex Sans Thai Medium"; font-size: 12px; }
QToolButton#wstab:hover { color: #1f2328; background: #e3e7ec; }
QToolButton#wstab:checked { color: #1565d8; border-bottom: 2px solid #2f7ff0; background: #ffffff; }
QWidget#ribbon { background: #ffffff; border-bottom: 1px solid #d5dae0; }
QFrame#vsep { background: #e1e5ea; }
QFrame#grp, QFrame#grpW { background: transparent; border: 0; border-right: 1px solid #e6e9ed; }
QToolButton#grpLabel { border: 0; border-radius: 3px; padding: 0px 16px 1px 6px; background: transparent; color: #55606d; font-family: "IBM Plex Sans Thai Medium"; font-size: 11px; }
QToolButton#grpLabel:hover { background: #eaeef3; color: #1f2328; }
QToolButton#grpLabel::menu-indicator { image: url(:/icons/chev-down.svg); width: 8px; height: 8px; subcontrol-origin: padding; subcontrol-position: right center; right: 4px; }
QToolButton#tb, QToolButton#tbFold { border: 1px solid transparent; border-radius: 4px; padding: 3px; background: transparent; font-size: 11px; }
QToolButton#tbFold:hover { background: #edf3fb; border-color: #c9daef; }
QToolButton#tbFold::menu-indicator { subcontrol-position: bottom right; width: 7px; }
QToolButton#tb:hover { background: #edf3fb; border-color: #c9daef; }
QToolButton#tb:checked { background: #d7e7fc; border-color: #5b9cec; }
QToolButton#tb:disabled { color: #a9adb8; }
QToolButton#stageDrop { border: 1px solid #d2d8df; border-radius: 4px; padding: 2px 10px 1px 10px; background: #f7f8fa; font-family: "IBM Plex Sans Thai SemiBold"; font-size: 11px; color: #1f2328; }
QToolButton#stageDrop:hover { border-color: #2f7ff0; background: #ffffff; }
QToolButton#stageDrop::menu-indicator { image: url(:/icons/chev-down.svg); width: 8px; height: 8px; subcontrol-position: bottom right; right: 3px; bottom: 4px; }
QToolButton#seg { border: 0; border-radius: 4px; padding: 4px 9px; font-size: 12px; background: transparent; }
QToolButton#seg:hover { background: #e3e7ec; }
QToolButton#seg:checked { background: #ffffff; color: #1565d8; }
QFrame#pill { background: #eef0f3; border-radius: 5px; }
QToolButton#flat { border: 0; border-radius: 4px; padding: 4px; background: transparent; }
QToolButton#flat:hover { background: #e9edf2; }
QLabel#h2 { font-family: "IBM Plex Sans Thai SemiBold"; font-size: 13px; }
QLabel#h3 { font-family: "IBM Plex Sans Thai SemiBold"; font-size: 12px; color: #39414b; }
QFrame#hline { border: none; border-top: 1px solid #e3e6ea; max-height: 1px; margin: 6px 0 2px 0; }
QLabel#muted { color: #5f6873; font-size: 12px; }
QLabel#tipbox { background: #f3f5f8; border: 1px solid #e3e7ec; border-radius: 4px; padding: 8px; color: #4d5560; font-size: 12px; }
QLabel#error { background: #fdecee; color: #b00020; border-radius: 4px; padding: 8px; }
QWidget#viewbar { background: #f7f8fa; border-bottom: 1px solid #dde1e6; }
QWidget#hintbar { background: #f7f8fa; border-top: 1px solid #dde1e6; }
QLabel#hintTitle { font-family: "IBM Plex Sans Thai SemiBold"; }
QLabel#hintText { color: #3f4752; }
QLabel#status { font-size: 12px; color: #4d5560; }
QLineEdit#value { border: 1px solid #cdd3da; background: #ffffff; border-radius: 4px; padding: 4px 8px; font-size: 14px; }
QLineEdit#value:focus { border-color: #2f7ff0; }
QWidget#timeline, QWidget#chips { background: #f7f8fa; }
QWidget#timeline { border-top: 1px solid #d5dae0; }
QToolButton#chip { border: 1px solid #d3d8de; background: #ffffff; border-radius: 4px; padding: 3px 8px; font-size: 12px; }
QToolButton#chip:hover { border-color: #2f7ff0; }
QToolButton#chip:checked { border: 1px solid #2f7ff0; background: #e3eefc; }
QToolButton#chip[err="true"] { border-color: #e5484d; color: #b00020; background: #fff5f5; }
QToolButton#chip[off="true"] { color: #9aa0ab; background: #f2f3f5; }
QTreeWidget { border: 0; background: #ffffff; outline: 0; }
QTreeWidget::item { min-height: 24px; border-radius: 3px; }
QTreeWidget::item:hover { background: #f1f5fa; }
QTreeWidget::item:selected { background: #d7e7fc; color: #1f2328; }
QTreeWidget::indicator { width: 16px; height: 16px; }
QTreeWidget::indicator:checked { image: url(:/icons/eye.svg); }
QTreeWidget::indicator:unchecked { image: url(:/icons/eye-off.svg); }
QTreeWidget::indicator:indeterminate { image: url(:/icons/eye-part.svg); }
QTabWidget::pane { border: 0; border-left: 1px solid #dde1e6; }
QTabBar::tab { padding: 7px 14px; background: transparent; border: 0; border-bottom: 2px solid transparent; font-family: "IBM Plex Sans Thai Medium"; font-size: 12px; color: #5f6873; }
QTabBar::tab:hover { color: #1f2328; }
QTabBar::tab:selected { color: #1f2328; border-bottom: 2px solid #2f7ff0; }
QSplitter::handle { background: #dde1e6; }
QSplitter::handle:horizontal { background: transparent; border-left: 1px solid #dde1e6; }
QSplitter::handle:horizontal:hover { background: #c9daef; }
QDoubleSpinBox, QSpinBox, QComboBox, QLineEdit { border: 1px solid #cdd3da; border-radius: 3px; padding: 2px 6px; background: #ffffff; min-height: 24px; }
QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus, QLineEdit:focus { border-color: #2f7ff0; }
QComboBox::drop-down { border: 0; width: 20px; }
QComboBox::down-arrow { image: url(:/icons/chev-down.svg); width: 9px; height: 9px; }
QAbstractSpinBox { padding-right: 20px; }
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button { subcontrol-origin: border; width: 20px; border: 0; background: transparent; }
QAbstractSpinBox::up-button { subcontrol-position: top right; border-top-right-radius: 3px; }
QAbstractSpinBox::down-button { subcontrol-position: bottom right; border-bottom-right-radius: 3px; }
QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover { background: #e3eefc; }
QAbstractSpinBox::up-arrow { image: url(:/icons/chev-up.svg); width: 9px; height: 9px; }
QAbstractSpinBox::down-arrow { image: url(:/icons/chev-down.svg); width: 9px; height: 9px; }
QPushButton { border: 1px solid #cdd3da; border-radius: 4px; padding: 5px 12px; background: #ffffff; }
QPushButton:hover { border-color: #2f7ff0; background: #f5f9ff; }
QPushButton#primary { background: #2f7ff0; color: #ffffff; border: 0; font-family: "IBM Plex Sans Thai Medium"; }
QPushButton#primary:hover { background: #2a71d6; }
QPushButton#danger { color: #b00020; }
QCheckBox::indicator, QRadioButton::indicator { width: 15px; height: 15px; }
QListWidget { border: 1px solid #e3e7ec; border-radius: 4px; background: #ffffff; outline: 0; }
QListWidget::item { border-radius: 3px; padding: 4px; color: #1f2328; font-size: 11px; }
QListWidget::item:selected { background: #e3eefc; border: 1px solid #2f7ff0; }
QMenu { background: #ffffff; border: 1px solid #cfd5dc; padding: 4px; }
QMenu::item { padding: 6px 26px 6px 10px; border-radius: 3px; }
QMenu::item:selected { background: #e3eefc; }
QMenu::item:disabled { color: #9aa0ab; }
QMenu::icon { padding-left: 6px; }
QMenu::separator { height: 1px; background: #e3e7ec; margin: 4px 6px; }
QToolTip { background: #23272e; color: #ffffff; border: 0; padding: 6px; }
QScrollBar:vertical { width: 10px; background: transparent; margin: 0; }
QScrollBar:horizontal { height: 10px; background: transparent; margin: 0; }
QScrollBar::handle { background: #c7cdd4; border-radius: 4px; min-height: 24px; min-width: 24px; margin: 2px; }
QScrollBar::handle:hover { background: #a9b1ba; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }
)";

// Headless checks of the modelling kernel and file formats (used in CI on Windows too).
static void kitTest(const QString& outDir, const std::function<void(bool, const QString&)>& check, QTextStream& out, bool full) {
  // toy RC kits: every vehicle with every control builds, parts are valid solids, joints point at real parts
  QElapsedTimer kt;
  kt.start();
  const QString only = qEnvironmentVariable("CHANG_KIT_ONLY");  // e.g. "pickup" while working on one vehicle
  for (const QString& veh : Kit::vehicleIds())
    for (int run : {0, 1, 2, 3, 4, 5}) {
      // radio shares its parts with Wi-Fi; the quick run (selftest) takes no electronics and the most boards (Nano);
      // runs 4 and 5 are the pickup's other two styles (stock, lifted) with radio control
      const int ctl = run > 3 ? 1 : run, style = run > 3 ? run - 3 : 0;
      if (!only.isEmpty() && veh != only) continue;
      if (run > 3 && (veh != "pickup" || !full)) continue;
      if (run <= 3 && (full ? (ctl == 1 && veh != "car" && veh != "digger") : (ctl == 1 || (ctl == 2 && veh != "car" && veh != "digger")))) continue;
      Feature kit = Kit::defaults(veh);
      kit.P["ctl"] = ctl;
      kit.P["style"] = style;
      const QVector<Kit::Item> its = Kit::items(kit);
      QVector<Feature> steps;
      for (const Kit::Item& it : its) {
        Feature f = kit;
        f.S["role"] = it.role;
        f.P["i"] = it.i;
        steps << f;
      }
      const bool trace = qEnvironmentVariableIsSet("CHANG_KIT_TRACE");  // one part at a time, each printed as it starts
      QElapsedTimer wt;
      wt.start();
      if (!trace) Kit::warm(steps);
      const qint64 warmMs = wt.restart();
      int bad = 0, prints = 0, bought = 0;
      QStringList badNames;
      TopoDS_Compound all;
      BRep_Builder bb;
      bb.MakeCompound(all);
      const QString onlyRole = qEnvironmentVariable("CHANG_KIT_ROLE");
      for (const Kit::Item& it : its) {
        if (!onlyRole.isEmpty() && !onlyRole.split(',').contains(it.role)) continue;
        Feature f = kit;
        f.S["role"] = it.role;
        f.P["i"] = it.i;
        QString err;
        QElapsedTimer pt;
        pt.start();
        if (trace) fprintf(stderr, "  %s %s.%d ...", qPrintable(veh), qPrintable(it.role), it.i), fflush(stderr);
        TopoDS_Shape sh = Kit::shape(f, &err);
        if (trace) {
          Bnd_Box tb;
          if (!sh.IsNull()) BRepBndLib::AddOptimal(sh, tb, Standard_False, Standard_False);
          double a0 = 0, b0 = 0, c0 = 0, a1 = 0, b1 = 0, c1 = 0;
          if (!tb.IsVoid()) tb.Get(a0, b0, c0, a1, b1, c1);
          fprintf(stderr, " %lld ms  x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f\n", (long long)pt.elapsed(), a0, a1, b0, b1, c0, c1);
        }
        if (pt.elapsed() > 700) out << "  slow " << veh << " " << it.role << "." << it.i << " " << pt.elapsed() << " ms\n";
        GProp_GProps g;
        if (!sh.IsNull()) BRepGProp::VolumeProperties(sh, g);
        const bool ok = !sh.IsNull() && err.isEmpty() && std::abs(g.Mass()) > 1 && BRepCheck_Analyzer(sh).IsValid();
        if (!ok) {
          ++bad;
          badNames << QString("%1.%2 %3").arg(it.role).arg(it.i).arg(err);
        } else
          bb.Add(all, sh);
        (it.printed ? prints : bought)++;
      }
      check(bad == 0 && prints > 5, QString("kit %1 ctl %2: %3 printed + %4 bought parts, bad: %5").arg(veh + (style ? QString(" style %1").arg(style) : QString())).arg(ctl).arg(prints).arg(bought).arg(badNames.join(", ")));
      bool jok = true;
      QSet<QString> have;
      for (const Kit::Item& it : its) have.insert(it.role + "#" + QString::number(it.i));
      for (const Kit::JointSpec& j : Kit::joints(kit)) {
        jok = jok && have.contains(j.role + "#" + QString::number(j.i));
        if (!j.baseRole.isEmpty()) jok = jok && have.contains(j.baseRole + "#" + QString::number(j.baseI));
        if (!j.followRole.isEmpty()) jok = jok && have.contains(j.followRole + "#" + QString::number(j.followI));
      }
      QHash<QString, int> perPart;
      for (const Kit::JointSpec& j : Kit::joints(kit)) jok = jok && ++perPart[j.role + "#" + QString::number(j.i)] == 1;
      check(jok, QString("kit %1 ctl %2: joints point at real parts, one per part").arg(veh + (style ? QString(" style %1").arg(style) : QString())).arg(ctl));
      const qint64 partsMs = wt.restart();
      const QStringList pr = Kit::problems(kit);
      out << QString("  time %1 ctl %2 style %3: build %4 ms, parts %5 ms, check %6 ms\n")
                 .arg(veh).arg(ctl).arg(style).arg(warmMs).arg(partsMs).arg(wt.elapsed());
      check(pr.isEmpty(), QString("kit %1 ctl %2 fits a 220 bed: %3").arg(veh + (style ? QString(" style %1").arg(style) : QString())).arg(ctl).arg(pr.join(" | ")));
      if (ctl >= 2) check(Kit::sketch(kit).contains("setup()"), QString("kit %1 ctl %2 has Arduino code").arg(veh).arg(ctl));
      check(Kit::report(kit).contains("<h"), QString("kit %1 ctl %2 report").arg(veh + (style ? QString(" style %1").arg(style) : QString())).arg(ctl));
    }
  {
    // a kit in a model: every part step builds; joints with a swing range survive save and load; a part prints to STL
    Model km;
    Feature base = Kit::defaults("truck");
    base.P["ctl"] = 0;
    base.P["kit"] = 1;
    for (const Kit::Item& it : Kit::items(base)) {
      Feature f = base;
      f.id = km.newId();
      f.S["role"] = it.role;
      f.P["i"] = it.i;
      f.S["title"] = it.title;
      f.body = km.addBody(it.title, it.mat);
      km.feats.push_back(f);
    }
    km.rebuild();
    int errs = 0, shapes = 0;
    for (const Feature& f : km.feats) {
      errs += !f.err.isEmpty();
      shapes += km.shape.contains(f.body) && !km.shape[f.body].IsNull();
    }
    check(errs == 0 && shapes == km.feats.size(), QString("kit truck in a model: %1 of %2 parts, %3 errors").arg(shapes).arg(km.feats.size()).arg(errs));
    QHash<QString, int> seen;
    bool one = true;
    for (const Kit::JointSpec& j : Kit::joints(base)) one = one && ++seen[j.role + "#" + QString::number(j.i)] == 1;
    check(one, "kit truck: one joint per part");
    Joint jt;
    jt.id = km.newId();
    jt.body = km.feats[0].body;
    jt.swingLo = -10;
    jt.swingHi = 25;
    jt.speed = 15;
    km.joints.push_back(jt);
    Model back;
    QString e;
    back.fromJson(km.toJson(), &e);
    const Joint* bj = back.jointOf(jt.body);
    check(bj && bj->swingLo == -10 && bj->swingHi == 25, "joint swing range saved and loaded");
    double lo = 1e9, hi = -1e9;
    for (int k = 0; k < 400; ++k) {
      const double v = km.jointValue(jt, k * 0.01) * 180 / M_PI;
      lo = std::min(lo, v), hi = std::max(hi, v);
    }
    check(std::abs(lo + 10) < 0.5 && std::abs(hi - 25) < 0.5, QString("joint swings between -10 and 25: %1 .. %2").arg(lo).arg(hi));
    Feature g = base;
    g.S["role"] = "chassis";
    g.P["i"] = 0;
    TopoDS_Shape ps = Kit::printShape(g);
    Bnd_Box pb;
    if (!ps.IsNull()) BRepBndLib::Add(ps, pb);
    double x0 = 0, y0 = 0, z0 = 1, x1 = 0, y1 = 0, z1 = 0;
    if (!pb.IsVoid()) pb.Get(x0, y0, z0, x1, y1, z1);
    check(!ps.IsNull() && std::abs(z0) < 0.01, QString("kit part lies on the bed to print: z from %1").arg(z0));
    const QString stl = QDir(outDir).filePath("kit_chassis.stl");
    BRepMesh_IncrementalMesh(ps, 0.05, Standard_False, 0.25, Standard_True);
    check(StlAPI_Writer().Write(ps, stl.toLocal8Bit().constData()) && QFileInfo(stl).size() > 10000, "kit part exported to STL");
  }
  out << "kits " << kt.elapsed() << " ms\n";
}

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
  {
    // deleting the part takes its drawing along (nothing is left showing)
    Model dm = m;
    dm.deleteBody(ex.body);
    dm.rebuild();
    check(dm.feats.isEmpty() && dm.bodies.isEmpty(), QString("delete a part with its sketch: %1 steps left").arg(dm.feats.size()));
  }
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

  // ---- plans: layers, blocks, text, snapping, closed outlines
  {
    QFile pf(":/sample-plan.dxf");
    pf.open(QIODevice::ReadOnly);
    QByteArray raw = pf.readAll();
    PlanData pd;
    bool ok = Plan::parse(raw, Plan::fileUnit(raw), pd, &err);
    check(ok, "plan parse " + err);
    int li = pd.layerIndex("S-COLUMN"), gi = pd.layerIndex("A-GRID");
    check(li >= 0 && gi >= 0 && pd.layers.size() >= 7, QString("plan layers %1").arg(pd.layers.size()));
    check(gi >= 0 && pd.layers[gi].ltype == 3 && pd.layers[gi].color == QColor(255, 0, 0), "grid layer red centre line");
    check(gi >= 0 && pd.layers[gi].texts.size() == 4, QString("grid bubble letters from block attributes %1").arg(gi >= 0 ? pd.layers[gi].texts.size() : -1));
    bool thai = false;
    for (const PlanLayer& L : pd.layers)
      for (const PlanText& t : L.texts) if (t.s.contains("แปลนพื้นชั้น")) thai = true;
    check(thai, "Thai MTEXT decoded");
    check(pd.bounds.width() < 30000, QString("paper space ignored, bounds %1").arg(pd.bounds.width()));
    PlanSnap sn = pd.snap(QPointF(5030, 25), 100, {});
    check(sn.k == PlanSnap::Int || sn.k == PlanSnap::End, QString("snap near grid crossing kind %1 at %2,%3").arg(sn.k).arg(sn.p.x()).arg(sn.p.y()));
    PlanSnap s2 = pd.snap(QPointF(5160, 3), 30, {});
    check(s2.k != PlanSnap::None && std::abs(s2.p.x() - 5150) < 1e-6, QString("snap to column corner/edge %1").arg(s2.p.x()));
    QVector<Seg> loop;
    check(pd.loopAt(QPointF(5010, 6020), {}, loop) && std::abs(Plan::loopArea(loop) - 90000) < 1, "click inside a column outline (polyline)");
    loop.clear();
    check(pd.loopAt(QPointF(10020, -30), {}, loop) && std::abs(Plan::loopArea(loop) - 90000) < 1,
          QString("click inside a column drawn with 4 lines (area %1)").arg(loop.isEmpty() ? 0 : Plan::loopArea(loop)));
  }
  // ---- building, aluminium and sheet steps
  {
    Model b;
    auto vol = [&](int body) {
      if (!b.shape.contains(body)) return -1.0;
      GProp_GProps gp;
      BRepGProp::VolumeProperties(b.shape[body], gp);
      return std::abs(gp.Mass());
    };
    auto solids = [&](int body) {
      int n = 0;
      if (b.shape.contains(body))
        for (TopExp_Explorer ex(b.shape[body], TopAbs_SOLID); ex.More(); ex.Next()) ++n;
      return n;
    };
    auto add = [&](Feature f) {
      f.id = b.newId();
      b.feats.push_back(f);
      return b.feats.last().id;
    };
    Feature beam;
    beam.type = FT::Member;
    beam.S["sec"] = "H 200x100x5.5x8";
    beam.S["kind"] = "steel";
    beam.p3 = {gp_Pnt(0, 0, 3000), gp_Pnt(1000, 0, 3000)};
    beam.P["anchor"] = 1;
    beam.body = b.addBody("beam", "steel");
    add(beam);
    Feature frame;
    frame.type = FT::Member;
    frame.S["sec"] = "RECT 100x100";
    frame.p3 = {gp_Pnt(0, 2000, 0), gp_Pnt(1000, 2000, 0), gp_Pnt(1000, 3000, 0)};
    frame.body = b.addBody("frame", "steel");
    add(frame);
    Feature col;
    col.type = FT::Member;
    col.S["sec"] = "H 200x200x8x12";
    col.p3 = {gp_Pnt(1000, 0, 0), gp_Pnt(1000, 0, 3500)};
    col.body = b.addBody("column", "steel");
    add(col);
    Feature pl;
    pl.type = FT::Plate;
    pl.pl.o = gp_Pnt(5000, 0, 0);
    pl.P["w"] = 300;
    pl.P["h"] = 300;
    pl.P["t"] = 12;
    pl.P["bd"] = 16;
    pl.body = b.addBody("plate", "steel");
    pl.body2 = b.addBody("bolts", "steel");
    add(pl);
    Feature sl;
    sl.type = FT::Slab;
    sl.pl.o = gp_Pnt(0, 10000, 3000);
    sl.th = 150;
    sl.pts = {{0, 0}, {4000, 0}, {4000, 3000}, {0, 3000}};
    sl.body = b.addBody("slab", "concrete");
    add(sl);
    Feature dr;
    dr.type = FT::Drop;
    dr.pl = sl.pl;
    dr.pts = {{1000, 1000}, {2000, 1000}, {2000, 2000}, {1000, 2000}};
    dr.P["d"] = 50;
    dr.P["t"] = 150;
    dr.body = sl.body;
    add(dr);
    Feature sl2 = sl;
    sl2.pl.o = gp_Pnt(0, 20000, 3000);
    sl2.P["bw"] = 200;
    sl2.P["bd"] = 500;
    sl2.body = b.addBody("slab+beam", "concrete");
    add(sl2);
    Feature cw;
    cw.type = FT::Curtain;
    cw.pl.o = gp_Pnt(0, -5000, 0);
    cw.pts = {{0, 0}, {3000, 0}};
    cw.h = 3500;
    cw.P["sp"] = 1500;
    cw.body = b.addBody("cw frame", "alu_white");
    cw.body2 = b.addBody("cw glass", "glass_clear");
    cw.body3 = b.addBody("cw brackets", "steel");
    add(cw);
    Feature cu = cw;
    cu.pl.o = gp_Pnt(0, -9000, 0);
    cu.P["sys"] = 1;
    cu.h = 7000;
    cu.body = b.addBody("unit frame", "alu_white");
    cu.body2 = b.addBody("unit glass", "glass_clear");
    cu.body3 = b.addBody("unit anchors", "steel");
    add(cu);
    Feature pn;
    pn.type = FT::Panel;
    pn.pl.o = gp_Pnt(-3000, 0, 0);
    pn.P["w"] = 600;
    pn.P["h"] = 1200;
    pn.P["t"] = 4;
    pn.S["kind"] = "acp";
    pn.S["e0"] = pn.S["e1"] = pn.S["e2"] = pn.S["e3"] = "25, 15";
    pn.body = b.addBody("acp", "acp_silver");
    add(pn);
    Feature pf = pn;
    pf.pl.o = gp_Pnt(-6000, 0, 0);
    pf.P["fold"] = 0;
    pf.body = b.addBody("acp flat", "acp_silver");
    add(pf);
    Feature mv;
    mv.type = FT::Move;
    mv.body = beam.body;
    mv.trsf.SetTranslation(gp_Vec(0, 500, 0));
    add(mv);
    Feature cp;
    cp.type = FT::Copy;
    cp.src = col.body;
    cp.trsf.SetTranslation(gp_Vec(5000, 0, 0));
    cp.body = b.addBody("column 2", "steel");
    add(cp);
    Feature bm2;
    bm2.type = FT::Member;
    bm2.S["sec"] = "H 200x100x5.5x8";
    bm2.p3 = {gp_Pnt(0, 0, 2000), gp_Pnt(1500, 0, 2000)};  // runs into the column
    bm2.P["anchor"] = 1;
    bm2.body = b.addBody("beam into column", "steel");
    add(bm2);
    double before = 0;
    {
      Model tmp = b;
      tmp.rebuild();
      if (tmp.shape.contains(bm2.body)) {
        GProp_GProps gp;
        BRepGProp::VolumeProperties(tmp.shape[bm2.body], gp);
        before = std::abs(gp.Mass());
      }
    }
    Feature wd;
    wd.type = FT::Weld;
    wd.body = col.body;
    wd.src = bm2.body;
    add(wd);
    b.rebuild();
    for (const Feature& f : b.feats) check(f.err.isEmpty(), QString("build step %1 %2").arg(Model::featureTitle(f), f.err));
    double hArea = 2 * 100 * 8 + (200 - 16) * 5.5;
    check(std::abs(vol(beam.body) - hArea * 1000) < 1, QString("H beam volume %1 ~ %2").arg(vol(beam.body)).arg(hArea * 1000));
    check(std::abs(vol(frame.body) - 1e4 * 2000) < 10, QString("mitred frame volume %1 ~ 2e7").arg(vol(frame.body)));
    double plateV = 300 * 300 * 12 - 4 * M_PI * 81 * 12;
    check(std::abs(vol(pl.body) - plateV) < 5, QString("plate with 4 holes %1 ~ %2").arg(vol(pl.body)).arg(plateV));
    check(solids(pl.body2) == 12, QString("4 bolts with washers and nuts (%1 solids)").arg(solids(pl.body2)));
    double slabV = 4000.0 * 3000 * 150 + (1300.0 * 1300 - 1e6) * 50;  // the step walls around the drop
    check(std::abs(vol(sl.body) - slabV) < slabV * 1e-4, QString("slab with drop %1 ~ %2").arg(vol(sl.body)).arg(slabV));
    double beamV = 4000.0 * 3000 * 150 + (12e6 - 3600.0 * 2600) * 350;
    check(std::abs(vol(sl2.body) - beamV) < beamV * 1e-4, QString("slab with edge beam %1 ~ %2").arg(vol(sl2.body)).arg(beamV));
    check(solids(cw.body) == 3 + 6, QString("stick curtain wall: 3 mullions + 6 transoms (%1)").arg(solids(cw.body)));
    check(solids(cw.body2) == 4, QString("stick curtain wall: 4 glass panes (%1)").arg(solids(cw.body2)));
    // top and bottom of each mullion: angle + anchor with nut each side (inside only at the ends) and a bolt with two nuts
    check(solids(cw.body3) == 2 * (6 + 9 + 6), QString("stick curtain wall: brackets top and bottom, end mullions from the inside only (%1)").arg(solids(cw.body3)));
    check(solids(cu.body2) == 6, QString("unitized: 6 glass panes (%1)").arg(solids(cu.body2)));
    check(solids(cu.body3) == 3 * 2 * 2 + 3 * 2 * 2 * 2, QString("unitized: anchors with 2 bolts + nuts at 2 levels (%1)").arg(solids(cu.body3)));
    check(solids(cu.body) > 20, QString("unitized: split mullions, transoms and hooks (%1)").arg(solids(cu.body)));
    // the cutting form of a mullion: two views from its real shape with hidden walls dashed, the transoms that meet
    // it drawn as their sections, holes dimensioned from end A with callouts, a title block; and as a DXF
    {
      Model fm;
      Alu::Piece p;
      p.mark = "A1";
      p.sec = "MUL 65x150x2.5";
      p.spec = "MUL 65x150x2.5";
      p.len = 3600;
      p.qty = 6;
      p.from << "ผนังกระจก 1";
      p.kgm = 2.1;
      for (double z : {600.0, 650.0, 3000.0, 3050.0}) {
        Alu::Hole h;
        h.at = z;
        h.off = 20;
        h.dia = 14;
        h.face = "ข้าง";
        p.holes << h;
      }
      Alu::Hole f;
      f.at = 1800, f.dia = 8, f.front = true;
      p.holes << f;
      for (double z : {1200.0, 2400.0}) {
        Alu::Butt b;
        b.at = z, b.spec = "TR 65x100x2.2", b.name = "ทรานซัม", b.side = 0;
        p.butts << b;
      }
      FabSheet::Info in;
      in.job = "ทดสอบ";
      const FabSheet::Sheet sh = FabSheet::pieceSheet(p, fm, in);
      int hidden = 0, outline = 0, circles = 0, phantom = 0, texts = 0;
      bool len = false;
      for (const FabSheet::Ent& e : sh.e) {
        if (e.st == FabSheet::Hidden) ++hidden;
        if (e.st == FabSheet::Outline) ++outline;
        if (e.k == FabSheet::Ent::Circle && e.st == FabSheet::HoleLine) ++circles;
        if (e.st == FabSheet::Phantom) ++phantom;
        if (e.k == FabSheet::Ent::Label) ++texts, len |= e.s == "L = 3600";
      }
      QImage img(2380, 1683, QImage::Format_RGB32);
      img.fill(Qt::white);
      {
        QPainter g(&img);
        FabSheet::paint(g, sh, QRectF(0, 0, img.width(), img.height()));
      }
      img.save(outDir + "/fabsheet.png");
      QString e;
      const bool dxf = FabSheet::saveDxf({sh, sh}, outDir + "/fabsheet.dxf", &e) && QFileInfo(outDir + "/fabsheet.dxf").size() > 20000;
      // which side each view is seen from (the sheet's arrows say so): an L along X, its section x along world Y and y
      // along world Z; the corner line inside the L is hidden from the outside of the leg in front of it
      {
        const double a = 60, b = 40, t = 5;
        BRepBuilderAPI_MakePolygon lp;
        for (const gp_Pnt& q : {gp_Pnt(0, 0, 0), gp_Pnt(0, a, 0), gp_Pnt(0, a, t), gp_Pnt(0, t, t), gp_Pnt(0, t, b), gp_Pnt(0, 0, b)}) lp.Add(q);
        lp.Close();
        const TopoDS_Shape fuShape = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(lp.Wire()).Face(), gp_Vec(100, 0, 0)).Shape();
        auto has = [](const QVector<QVector<QPointF>>& ls, double y) {
          for (const auto& l : ls)
            if (l.size() >= 2 && std::abs(l.first().y() - y) < 0.01 && std::abs(l.last().y() - y) < 0.01 && std::abs(l.last().x() - l.first().x()) > 50) return true;
          return false;
        };
        QVector<QVector<QPointF>> vs, hs, vf, hf;
        Fab::viewEdges(fuShape, gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)), vs, &hs);
        Fab::viewEdges(fuShape, gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, -1), gp_Dir(1, 0, 0)), vf, &hf);
        // side: the line at section y = t is hidden when seen from section x min; front: at 2D y = -t, from section y min
        const bool sideFromXmin = has(hs, t) && !has(vs, t), frontFromYmin = has(hf, -t) && !has(vf, -t);
        check(sideFromXmin && frontFromYmin, QString("fab views seen from: side %1 (x min), front %2 (y min, the glass)").arg(sideFromXmin).arg(frontFromYmin));
      }
      // from a real wall: a mullion met by transoms, a transom drawn between the mullion sections at its ends
      Model cm;
      Feature w;
      w.type = FT::Curtain;
      w.pts = {{0, 0}, {4500, 0}};
      w.h = 3500;
      w.P["sp"] = 1500;
      w.P["br"] = 1;
      w.body = cm.addBody("cw", "alu_white");
      w.body2 = cm.addBody("cw glass", "glass_clear");
      w.body3 = cm.addBody("cw br", "steel");
      w.id = cm.newId();
      cm.feats.push_back(w);
      cm.rebuild();
      int midButts = 0, endButts = 0;
      for (const Alu::Piece& q : Alu::pieces(cm)) {
        int mids = 0, ends = 0;
        for (const Alu::Butt& b : q.butts) (b.end ? ends : mids)++;
        const bool wantMid = mids > midButts && q.spec.startsWith("MUL"), wantEnd = ends == 2 && endButts == 0;
        if (!wantMid && !wantEnd) continue;
        if (wantMid) midButts = mids;
        if (wantEnd) endButts = ends;
        FabSheet::Info qi;
        qi.job = "ผนังทดสอบ";
        QImage im(2380, 1683, QImage::Format_RGB32);
        im.fill(Qt::white);
        QPainter g(&im);
        FabSheet::paint(g, FabSheet::pieceSheet(q, cm, qi), QRectF(0, 0, im.width(), im.height()));
        g.end();
        im.save(outDir + (wantMid ? "/fab_mullion.png" : "/fab_transom.png"));
      }
      // the user's own title block from a DXF: its words {MARK} {LENGTH} filled in, the views kept out of it
      {
        QString tdx;
        QTextStream t(&tdx);
        auto g = [&](int c, const QString& v) { t << c << "\n" << v << "\n"; };
        g(0, "SECTION"), g(2, "ENTITIES");
        const double R[5][4] = {{0, 0, 180, 0}, {180, 0, 180, 50}, {180, 50, 0, 50}, {0, 50, 0, 0}, {0, 25, 180, 25}};
        for (const auto& r : R) g(0, "LINE"), g(8, "TB"), g(10, QString::number(r[0])), g(20, QString::number(r[1])), g(11, QString::number(r[2])), g(21, QString::number(r[3]));
        g(0, "TEXT"), g(8, "TB"), g(10, "5"), g(20, "32"), g(40, "6"), g(1, "MY COMPANY {MARK}");
        g(0, "TEXT"), g(8, "TB"), g(10, "5"), g(20, "8"), g(40, "4"), g(1, "LEN {LENGTH}");
        g(0, "ENDSEC"), g(0, "EOF");
        t.flush();
        QFile tf(outDir + "/my_title.dxf");
        tf.open(QIODevice::WriteOnly);
        tf.write(tdx.toUtf8());
        tf.close();
        bool okC = false, okW = false;
        for (bool whole : {false, true}) {
          FabSheet::TitleBlock tb;
          QString te;
          if (!FabSheet::readTitle(outDir + "/my_title.dxf", whole, tb, &te)) continue;
          FabSheet::Info ti;
          ti.title = &tb;
          const FabSheet::Sheet ts = FabSheet::pieceSheet(p, fm, ti);
          bool mk = false, ln = false;
          double maxTitleX = 0, minTitleY = 1e9, viewMaxY = 0;
          for (const FabSheet::Ent& e : ts.e) {
            if (e.k == FabSheet::Ent::Label) mk |= e.s == "MY COMPANY A1", ln |= e.s == "LEN 3600";
            if (e.st == FabSheet::TitleLine)
              for (const QPointF& q : e.p) maxTitleX = std::max(maxTitleX, q.x()), minTitleY = std::min(minTitleY, q.y());
            if (e.st == FabSheet::Outline)
              for (const QPointF& q : e.p) viewMaxY = std::max(viewMaxY, q.y());
          }
          const bool ok = ts.ownTitle && mk && ln && (whole ? maxTitleX > 400 : (std::abs(maxTitleX - 410) < 0.5 && minTitleY > 230));
          (whole ? okW : okC) = ok;
          if (!whole) {
            QImage im(2380, 1683, QImage::Format_RGB32);
            im.fill(Qt::white);
            QPainter pg(&im);
            FabSheet::paint(pg, ts, QRectF(0, 0, im.width(), im.height()));
            pg.end();
            im.save(outDir + "/fab_mytitle.png");
          }
        }
        check(okC && okW, QString("own title block from a DXF: in the corner %1, as the whole sheet %2").arg(okC).arg(okW));
      }
      // pointing at a piece in the model gives its mark: a mullion half way up, a transom at its middle
      {
        const QVector<Alu::Piece> ps = Alu::pieces(cm);
        const int mi = Alu::pieceAt(ps, w.body, gp_Pnt(1500, 75, 2000));
        int ti = -1, want = -1;
        for (int i = 0; i < ps.size() && want < 0; ++i)
          if (ps[i].spec.startsWith("TR") && !ps[i].locs.isEmpty()) {
            want = i;
            const Alu::Loc& l = ps[i].locs.first();
            QVector<int> alike;
            Alu::pieceAt(ps, w.body, gp_Pnt((l.a.XYZ() + l.b.XYZ()) / 2), &alike);
            if (alike.contains(i)) ti = i;
          }
        int located = 0, all = 0;
        for (const Alu::Piece& q : ps)
          if (q.spec.startsWith("MUL") || q.spec.startsWith("TR")) all += q.qty, located += q.locs.size();
        check(mi >= 0 && ps[mi].spec.startsWith("MUL") && std::abs(ps[mi].len - 3500) < 0.5 && ti >= 0 && ti == want && located == all,
              QString("fab mark under the mouse: mullion %1 (%2 %3), transom %4, every copy placed %5 of %6")
                  .arg(mi >= 0 ? ps[mi].mark : QString("-"), mi >= 0 ? ps[mi].spec : QString()).arg(mi >= 0 ? ps[mi].len : 0)
                  .arg(ti >= 0 ? ps[ti].mark : QString("-")).arg(located).arg(all));
        // picking that mullion type: every copy of it as its own solid, each as long as the piece, and nothing else
        if (mi >= 0) {
          const QVector<TopoDS_Shape> ts = Alu::pieceShapes(ps[mi], cm);
          int right = 0;
          double maxLen = 0;
          for (const TopoDS_Shape& s : ts) {
            Bnd_Box bx;
            BRepBndLib::Add(s, bx);
            double x0, y0, z0, x1, y1, z1;
            bx.Get(x0, y0, z0, x1, y1, z1);
            const double L = std::max({x1 - x0, y1 - y0, z1 - z0});
            maxLen = std::max(maxLen, L);
            right += std::abs(L - ps[mi].len) < 30;
          }
          check(ts.size() == ps[mi].qty && right == ts.size(),
                QString("select by type: mullion %1 picks %2 solids of %3 copies, %4 of them %5 mm long (longest %6)")
                    .arg(ps[mi].mark).arg(ts.size()).arg(ps[mi].qty).arg(right).arg(ps[mi].len).arg(maxLen, 0, 'f', 0));
        }
      }
      check(midButts >= 2 && endButts == 2, QString("cutting forms from a wall: mullion met by %1 transoms, transom between %2 mullions").arg(midButts).arg(endButts));
      check(hidden >= 4 && outline >= 4 && circles == 5 && phantom >= 2 && len && texts > 30 && dxf,
            QString("cutting form: %1 hidden, %2 outline, %3 hole circles, %4 butting sections, %5 texts, DXF %6 %7")
                .arg(hidden).arg(outline).arg(circles).arg(phantom).arg(texts).arg(dxf).arg(e));
    }
    // steel angles put on a mullion with the angle tool: the slab behind found, a pair clamping the mullion on the slab
    // (or under it), clear of the mullion's sides, long enough to sit on the slab
    {
      Model am;
      Feature w;
      w.type = FT::Curtain;
      w.pts = {{0, 0}, {3000, 0}};
      w.h = 3500;
      w.P["sp"] = 1500;
      w.P["br"] = 0;
      w.body = am.addBody("cw", "alu_white");
      w.body2 = am.addBody("cw glass", "glass_clear");
      w.body3 = am.addBody("cw br", "steel");
      w.id = am.newId();
      am.feats.push_back(w);
      Feature sb;
      sb.type = FT::Slab;
      sb.pl.o = gp_Pnt(-500, 250, 3000);
      sb.th = 150;
      sb.pts = {{0, 0}, {4000, 0}, {4000, 3000}, {0, 3000}};
      sb.body = am.addBody("slab", "concrete");
      sb.id = am.newId();
      am.feats.push_back(sb);
      am.rebuild();
      const Build::CwLayout L = Build::curtainLayout(am.feats[0], am);
      int side = -1, line = -1;
      const bool at = Build::mullionAt(L, 1480, side, line);
      double top = 0, face = 0, bot = 0, face2 = 0;
      const bool s0 = Build::angleSupport(am, am.feats[0], side, line, 0, 2900, top, face);
      const bool s1 = Build::angleSupport(am, am.feats[0], side, line, 1, 2900, bot, face2);
      Bnd_Box sbb;
      BRepBndLib::Add(am.shape[sb.body], sbb);
      double sx0, sy0, sz0, sx1, sy1, sz1;
      sbb.Get(sx0, sy0, sz0, sx1, sy1, sz1);
      QString got;
      bool placed = at && s0 && s1;
      for (int mode : {0, 1}) {
        for (int sg : {-1, 1}) {
          Feature g;
          g.type = FT::Part;
          g.S["kind"] = "angle";
          g.S["acw"] = QString::number(am.feats[0].id);
          g.P["a"] = 75, g.P["b"] = 75, g.P["t"] = 6;
          const double ay = L.dM - 80;
          g.P["h"] = std::max(200.0, face + 80 - ay);
          g.P["aside"] = side, g.P["aline"] = line, g.P["amode"] = mode, g.P["aface"] = sg;
          g.P["az"] = mode == 0 ? top : bot, g.P["ay"] = ay;
          g.P["mdrill"] = 0;  // its own size here (drilled, the bolt through the mullion comes with it: below)
          placed = placed && Build::angleOnMullion(am, g).isEmpty();
          g.body = am.addBody("angle", "steel_galv");
          g.id = am.newId();
          am.feats.push_back(g);
          am.rebuild();
          Bnd_Box b;
          if (am.shape.contains(g.body) && !am.shape[g.body].IsNull()) BRepBndLib::Add(am.shape[g.body], b);
          if (b.IsVoid()) {
            placed = false;
            continue;
          }
          double x0, y0, z0, x1, y1, z1;
          b.Get(x0, y0, z0, x1, y1, z1);
          const double mx = 1500, hw = L.wM / 2;
          const bool xs = sg > 0 ? std::abs(x0 - (mx + hw)) < 1 && std::abs(x1 - (mx + hw + 75)) < 1 : std::abs(x1 - (mx - hw)) < 1 && std::abs(x0 - (mx - hw - 75)) < 1;
          const bool zs = mode == 0 ? std::abs(z0 - sz1) < 1 && std::abs(z1 - (sz1 + 75)) < 1 : std::abs(z1 - sz0) < 1 && std::abs(z0 - (sz0 - 75)) < 1;
          const bool ys = std::abs(y0 - ay) < 1 && y1 >= sy0 + 80 - 1;
          placed = placed && xs && zs && ys;
          got += QString(" [m%1 s%2: x %3..%4 y %5..%6 z %7..%8]").arg(mode).arg(sg).arg(x0, 0, 'f', 0).arg(x1, 0, 'f', 0).arg(y0, 0, 'f', 0).arg(y1, 0, 'f', 0).arg(z0, 0, 'f', 0).arg(z1, 0, 'f', 0);
        }
      }
      // drilled: the mullion's piece gets the bolt hole (Ø as set) where the angle's leg is on its side, and the bolt
      // goes through the mullion; moved up 300 its level follows, moved along the wall it goes to the next mullion
      {
        for (Feature& g : am.feats)
          if (g.type == FT::Part) g.off = true;
        Feature g;
        g.type = FT::Part;
        g.S["kind"] = "angle";
        g.S["acw"] = QString::number(am.feats[0].id);
        g.P["a"] = 75, g.P["b"] = 75, g.P["t"] = 6, g.P["h"] = 300;
        g.P["aside"] = side, g.P["aline"] = line, g.P["amode"] = 0, g.P["aface"] = 1;
        g.P["az"] = top, g.P["ay"] = L.dM - 80;
        g.P["nb"] = 1, g.P["db"] = 14, g.P["eb"] = 40, g.P["cb"] = 40;
        g.P["mdrill"] = 1, g.P["mdd"] = 16;
        Build::angleOnMullion(am, g);
        g.body = am.addBody("angle", "steel_galv");
        g.body2 = am.addBody("bolts", "steel_galv");
        g.id = am.newId();
        am.feats.push_back(g);
        am.rebuild();
        const QVector<Build::MullHole> mh = Build::angleMullHoles(g, am);
        int holes = 0;
        double hz = -1, hoff = 0;
        for (const Alu::Piece& p : Alu::pieces(am))
          if (p.spec.startsWith("MUL"))
            for (const Alu::Hole& h : p.holes)
              if (std::abs(h.dia - 16) < 0.01) ++holes, hz = h.at, hoff = h.off;
        Bnd_Box bb, ba;
        if (am.shape.contains(g.body2)) BRepBndLib::Add(am.shape[g.body2], bb);
        BRepBndLib::Add(am.shape[g.body], ba);
        double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
        if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
        const bool through = x0 < 1500 - L.wM / 2 - 5 && x1 > 1500 + L.wM / 2 + 5;  // the bolt past both faces of the mullion
        // the anchor in leg A goes down into the slab under it; both counted in the hardware list
        double ax0, ay0, az0, ax1, ay1, az1;
        ba.Get(ax0, ay0, az0, ax1, ay1, az1);
        const bool anchored = !bb.IsVoid() && z0 < az0 - 50;
        const Build::AngleBolts ab = Build::angleBolts(g);
        double nAnch = 0, nThru = 0;
        for (const Alu::HwRow& r : Alu::hardware(am)) {
          if (r.item.contains("ขา A") && r.spec.startsWith("M12")) nAnch += r.qty;
          if (r.item.contains("ทะลุเสา") && r.item.contains("ขา B")) nThru += r.qty;
        }
        check(ab.nA == 1 && ab.nB == 1 && ab.mA == 12 && ab.through && anchored && nAnch == 1 && nThru == 1,
              QString("angle bolts in its holes: leg A %1 anchor M%2 × %3 (down to %4, angle from %5), leg B %6 M%7 through %8 · listed %9 + %10")
                  .arg(ab.nA).arg(ab.mA).arg(ab.lenA).arg(z0, 0, 'f', 0).arg(az0, 0, 'f', 0).arg(ab.nB).arg(ab.mB).arg(ab.through).arg(nAnch).arg(nThru));
        gp_Trsf up;
        up.SetTranslation(gp_Vec(0, 0, 300));
        Feature moved, along;
        const bool m1 = Build::angleAt(am, g, up, moved);
        gp_Trsf side2;
        side2.SetTranslation(gp_Vec(1500, 0, 0));
        const bool m2 = Build::angleAt(am, g, side2, along);
        const bool okH = mh.size() == 1 && std::abs(mh[0].z - (top + 40 * 0 + 40)) < 1.5 && holes == 1 && through;
        const bool okM = m1 && std::abs(moved.p("az") - (top + 300)) < 0.5 && int(moved.p("aline")) == line && m2 && int(along.p("aline")) == line + 1 &&
                         std::abs(along.p("az") - top) < 0.5;
        check(okH && okM, QString("angle drills the mullion: %1 hole Ø16 at %2 (wall z %3, off %4), bolt through %5 · moved up 300: level %6 → %7, "
                                  "along 1500: mullion %8 → %9")
                              .arg(holes).arg(hz).arg(mh.isEmpty() ? -1 : mh[0].z).arg(hoff).arg(through).arg(top).arg(moved.p("az"))
                              .arg(line).arg(along.p("aline")));
      }
      check(placed && side == 0 && line == 1 && Build::mullionKind(L, 0, 1) == 0 && Build::mullionKind(L, 0, 0) == 1 &&
                Build::angleSizes().size() >= 20,
            QString("angles on a mullion: mullion %1/%2, slab top %3 bottom %4 face %5 (slab %6..%7, y from %8)%9")
                .arg(side).arg(line).arg(top).arg(bot).arg(face).arg(sz0).arg(sz1).arg(sy0).arg(got));
    }
    // one mullion cut to sit on a beam under it (found by itself from the point clicked): only that mullion shorter,
    // in the model, the piece list and its brackets; set back to the wall's ends
    {
      Model bm;
      Feature w;
      w.type = FT::Curtain;
      w.pts = {{0, 0}, {4500, 0}};
      w.h = 3500;
      w.P["sp"] = 1500;
      w.P["br"] = 1;
      w.body = bm.addBody("cw", "alu_white");
      w.body2 = bm.addBody("cw glass", "glass_clear");
      w.body3 = bm.addBody("cw br", "steel");
      w.id = bm.newId();
      bm.feats.push_back(w);
      Feature beam;
      beam.type = FT::Slab;
      beam.pl.o = gp_Pnt(1400, -100, 1300);
      beam.th = 300;
      beam.pts = {{0, 0}, {200, 0}, {200, 500}, {0, 500}};
      beam.body = bm.addBody("คาน", "steel");
      beam.id = bm.newId();
      bm.feats.push_back(beam);
      bm.rebuild();
      const int br0 = Build::curtainLayout(bm.feats[0], bm).bracketsAt(0, 1).size();
      Feature g = bm.feats[0];
      QString w1;
      const bool cut = Build::curtainMullToSupport(g, bm, 1500, 2000, true, &w1);
      bm.feats[0] = g;
      bm.rebuild();
      const Build::CwLayout L = Build::curtainLayout(bm.feats[0], bm);
      const double lo = L.mullLo(0, 1), other = L.mullLo(0, 2);
      int shortOnes = 0, fullOnes = 0;
      for (const Alu::Piece& p : Alu::pieces(bm))
        if (p.spec.startsWith("MUL")) {
          if (std::abs(p.len - 2200) < 0.5) shortOnes += p.qty;
          if (std::abs(p.len - 3500) < 0.5) fullOnes += p.qty;
        }
      const int br1 = L.bracketsAt(0, 1).size();
      // in the model: up a line through the mullion's side wall, the first aluminium is its new bottom
      double first = -1;
      if (bm.shape.contains(w.body) && !bm.shape[w.body].IsNull()) {
        IntCurvesFace_ShapeIntersector x;
        x.Load(bm.shape[w.body], 0.01);
        x.Perform(gp_Lin(gp_Pnt(1500 - L.wM / 2 + 1, 75, -500), gp_Dir(0, 0, 1)), 0, 5000);
        double best = 1e9;
        if (x.IsDone())
          for (int i = 1; i <= x.NbPnt(); ++i) best = std::min(best, x.WParameter(i));
        first = best - 500;
      }
      Feature h = bm.feats[0];
      QString w2;
      const bool back = Build::curtainMullEnds(h, bm, 1500, NAN, NAN, &w2) && !h.S.contains("mend");
      check(cut && std::abs(lo - 1300) < 0.5 && std::abs(other) < 0.5 && shortOnes == 1 && fullOnes == 3 && br1 < br0 && std::abs(first - 1300) < 1 && back,
            QString("mullion cut to sit on a beam: %1 (bottom %2, next one %3), pieces 2200 × %4 / 3500 × %5, brackets %6→%7, "
                    "model bottom %8, back to the wall %9")
                .arg(w1).arg(lo).arg(other).arg(shortOnes).arg(fullOnes).arg(br0).arg(br1).arg(first).arg(back));
    }
    // curtain walls round a corner (one mullion, two mullions, a corner post), a sloped transom line, unit sill and gutter
    {
      auto cwF = [&](Model& cm, int corner, int sys) {
        Feature f;
        f.type = FT::Curtain;
        f.pts = {{0, 0}, {3000, 0}, {3000, 3000}};
        f.h = sys ? 7000 : 3500;
        f.P["sp"] = 1500;
        f.P["corner"] = corner;
        f.P["sys"] = sys;
        f.P["br"] = 0;
        f.body = cm.addBody("cw", "alu_white");
        f.body2 = cm.addBody("cw glass", "glass_clear");
        f.body3 = cm.addBody("cw br", "steel");
        return f;
      };
      auto count = [](const Model& cm, int id) {
        int n = 0;
        if (cm.shape.contains(id))
          for (TopExp_Explorer ex(cm.shape[id], TopAbs_SOLID); ex.More(); ex.Next()) ++n;
        return n;
      };
      const int wantMull[3] = {5, 6, 4}, wantPost[3] = {0, 0, 1};
      for (int corner = 0; corner < 3; ++corner) {
        Model cm;
        Feature f = cwF(cm, corner, 0);
        Build::CwLayout L = Build::curtainLayout(f, cm);
        check(L.mullions() == wantMull[corner] && L.posts() == wantPost[corner] && L.panes().size() == 8,
              QString("curtain corner %1: %2 mullions, %3 posts, %4 panes").arg(corner).arg(L.mullions()).arg(L.posts()).arg(L.panes().size()));
        if (corner == 2) {
          check(Build::addTransomLine(f, 0, 2400, 6000, 2400 + std::tan(3 * M_PI / 180) * 6000), "sloped transom line added");
          L = Build::curtainLayout(f, cm);
          int sloped = 0;
          for (const Build::CwCut& c : L.cuts(1, 0))
            if (c.kind == 1 && c.zR > c.zL + 50) ++sloped;
          check(sloped == 1 && L.panes().size() == 12, QString("sloped transom in each bay: %1, panes %2").arg(sloped).arg(L.panes().size()));
        }
        f.id = cm.newId();
        cm.feats.push_back(f);
        cm.rebuild();
        check(cm.feats[0].err.isEmpty() && count(cm, f.body2) == L.panes().size() && count(cm, f.body) > 10,
              QString("curtain corner %1 builds: %2 frame parts, %3 panes %4").arg(corner).arg(count(cm, f.body)).arg(count(cm, f.body2)).arg(cm.feats[0].err));
        if (corner == 2) {
          int posts = 0, angled = 0, onPost = 0;
          for (const Alu::Piece& p : Alu::pieces(cm)) {
            if (p.sec.startsWith("เสามุม")) posts += p.qty;
            if (std::abs(p.angA - 87) < 0.05 && std::abs(p.angB - 87) < 0.05) angled += p.qty;
            if ((std::abs(p.angA - 45) < 0.05) != (std::abs(p.angB - 45) < 0.05) && p.sec.contains("เสามุม")) onPost += p.qty;
          }
          check(posts == 1 && angled == 2 && onPost == 8,
                QString("cut list: %1 corner post, %2 sloped transoms cut at 87°, %3 transoms cut at 45° onto the post").arg(posts).arg(angled).arg(onPost));
          // at the post: the transoms of the two sides meet on the corner line (mitre), notched round the post, none
          // in another; set to end on the post's side they stay apart
          auto atPost = [&](Model& mm, int body, int& levels, double& gap, double& inPost, double& inEach) {
            QVector<TopoDS_Shape> tr;
            TopoDS_Shape post;
            for (TopExp_Explorer ex(mm.shape[body], TopAbs_SOLID); ex.More(); ex.Next()) {
              Bnd_Box b;
              BRepBndLib::Add(ex.Current(), b);
              double x0, y0, z0, x1, y1, z1;
              b.Get(x0, y0, z0, x1, y1, z1);
              if (x0 > 3300 || x1 < 2700 || y0 > 300 || y1 < -300) continue;
              if (z1 - z0 > 2000) post = ex.Current();
              else if (z1 - z0 < 300 && (x1 - x0 > 300 || y1 - y0 > 300)) tr.push_back(ex.Current());
            }
            levels = 0, gap = 1e9, inPost = 0, inEach = 0;
            auto vol = [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
              BRepAlgoAPI_Common op(a, b);
              GProp_GProps g;
              if (op.IsDone() && !op.HasErrors()) BRepGProp::VolumeProperties(op.Shape(), g);
              return std::abs(g.Mass());
            };
            for (int a = 0; a < tr.size(); ++a) {
              if (!post.IsNull()) inPost = std::max(inPost, vol(tr[a], post));
              for (int b = a + 1; b < tr.size(); ++b) {
                Bnd_Box ba, bb;
                BRepBndLib::Add(tr[a], ba);
                BRepBndLib::Add(tr[b], bb);
                double ax0, ay0, az0, ax1, ay1, az1, bx0, by0, bz0, bx1, by1, bz1;
                ba.Get(ax0, ay0, az0, ax1, ay1, az1);
                bb.Get(bx0, by0, bz0, bx1, by1, bz1);
                if (std::abs((az0 + az1) - (bz0 + bz1)) > 20 || (ax1 - ax0 > ay1 - ay0) == (bx1 - bx0 > by1 - by0)) continue;
                ++levels;
                BRepExtrema_DistShapeShape d(tr[a], tr[b]);
                if (d.IsDone()) gap = std::min(gap, d.Value());
                inEach = std::max(inEach, vol(tr[a], tr[b]));
              }
            }
          };
          int lv = 0, lv2 = 0;
          double gap = 0, inPost = 0, inEach = 0, gap2 = 0, inPost2 = 0, inEach2 = 0;
          atPost(cm, f.body, lv, gap, inPost, inEach);
          cm.feats[0].P["cpj"] = 1;
          cm.rebuild();
          atPost(cm, f.body, lv2, gap2, inPost2, inEach2);
          cm.feats[0].P.remove("cpj");
          cm.rebuild();
          check(lv >= 2 && gap < 0.01 && inPost < 1 && inEach < 1 && lv2 == lv && gap2 > 5 && inPost2 < 1,
                QString("transoms at the corner post: mitre at %1 levels, gap %2, in the post %3, in each other %4 · on the post's side: gap %5, in the post %6")
                    .arg(lv).arg(gap).arg(inPost).arg(inEach).arg(gap2).arg(inPost2));
          int trap = 0;
          for (const Alu::HwRow& r : Alu::hardware(cm))
            if (r.item.startsWith("กระจก") && r.spec.contains("ตัดเอียง")) trap += r.qty;
          check(trap == 8, QString("sloped glass panes listed: %1").arg(trap));
        }
      }
      {
        // the divide tool on a curtain wall: a level transom, one in a bay only, one at an angle, then taking one away
        Model dm;
        Feature f = cwF(dm, 0, 0);
        double line[4];
        QString what;
        bool ok1 = Build::curtainEdit(f, dm, 1, 500, 2400, 0, false, 10, line, &what) && f.s("tr") == "1200, 2400";
        bool ok2 = !Build::curtainEdit(f, dm, 1, 500, 2410, 0, false, 10, line, &what);  // too near the one just added
        bool ok3 = Build::curtainEdit(f, dm, 1, 2000, 600, 0, true, 10, line, &what) && std::abs(line[0] - 1500) < 1 && std::abs(line[2] - 3000) < 1;
        bool ok4 = Build::curtainEdit(f, dm, 1, 3000, 3000, 5, false, 10, line, &what) && std::abs(line[3] - line[1] - std::tan(5 * M_PI / 180) * 6000) < 1;
        Build::CwLayout L = Build::curtainLayout(f, dm);
        const int panes = L.panes().size();  // 4 bays x 3 bands + 1 bay split again + sloped line in each bay
        bool ok5 = Build::curtainEdit(f, dm, 3, 2000, 610, 0, false, 10, line, &what) && Build::curtainEdit(f, dm, 3, 100, 2400, 0, false, 10, line, &what) &&
                   f.s("tr") == "1200";
        check(ok1 && ok2 && ok3 && ok4 && ok5 && panes == 4 * 4 + 1, QString("curtain divide: %1 %2 %3 %4 %5 panes %6 · %7").arg(ok1).arg(ok2).arg(ok3).arg(ok4).arg(ok5).arg(panes).arg(f.s("tr")));
      }
      {
        // one transom picked: moved to +1500 in its bay with its own profile; then the head of every bay given a profile
        Model tm;
        Feature f = cwF(tm, 0, 0);
        int sd = -1, bay = -1;
        Build::CwCut cut;
        const bool at = Build::curtainTransomAt(f, tm, 2000, 1230, sd, bay, cut) && sd == 0 && bay == 1 && std::abs(cut.org - 1200) < 0.5;
        Build::curtainSetTransom(f, sd, bay, cut.org, 1500, "ALU 50x150x2");
        Build::CwLayout L = Build::curtainLayout(f, tm);
        bool moved = false, other = false;
        for (const Build::CwCut& c : L.cuts(0, 1))
          if (std::abs(c.zL - 1500) < 0.5 && c.prof == "ALU 50x150x2" && std::abs(c.half - 25) < 0.5) moved = true;
        for (const Build::CwCut& c : L.cuts(0, 0))
          if (std::abs(c.zL - 1200) < 0.5 && c.prof.isEmpty()) other = true;
        const double head = L.cuts(0, 0).last().org;
        Build::curtainSetTransom(f, -1, -1, head, head, "ALU 44.5x101.6x1.6");
        L = Build::curtainLayout(f, tm);
        int heads = 0;
        for (int i = 0; i < L.sides.size(); ++i)
          for (int k = 0; k + 1 < L.sides[i].pos.size(); ++k)
            if (L.cuts(i, k).last().prof == "ALU 44.5x101.6x1.6") ++heads;
        f.id = tm.newId();
        tm.feats.push_back(f);
        tm.rebuild();
        int special = 0;
        for (const Alu::Piece& p : Alu::pieces(tm))
          if (p.spec == "ALU 50x150x2" || p.spec == "ALU 44.5x101.6x1.6") special += p.qty;
        Feature back = f;
        Build::curtainSetTransom(back, sd, bay, 1200, 1200, QString());
        Build::curtainSetTransom(back, -1, -1, head, head, QString());
        check(at && moved && other && heads == 4 && special == 5 && tm.feats[0].err.isEmpty() && !back.S.contains("to") && L.panes().size() == 8,
              QString("transom picked and changed: found %1, moved %2, others kept %3, heads %4, listed %5, undone %6")
                  .arg(at).arg(moved).arg(other).arg(heads).arg(special).arg(!back.S.contains("to")));
      }
      {
        // one transom's own settings: the glass runs on past it (one pane over both cells, the transom still made), its
        // section turned 90° (its height from the turned section), the glass in its pocket (edges by the bite), saved
        Model om;
        Feature f = cwF(om, 0, 0);
        const Build::CwLayout L0 = Build::curtainLayout(f, om);
        const int p0 = L0.panes().size(), c0 = L0.cuts(0, 1).size();
        Build::CwTrOpt thru;
        thru.gl = 1;
        Build::curtainSetTransom(f, 0, 1, 1200, 1200, QString(), thru);
        const Build::CwLayout L1 = Build::curtainLayout(f, om);
        const int p1 = L1.panes().size(), c1 = L1.cuts(0, 1).size();
        Feature g = cwF(om, 0, 0);
        Build::CwTrOpt turn;
        turn.rot = 90;
        turn.gl = 2;
        turn.bite = 10;
        Build::curtainSetTransom(g, 0, 1, 1200, 1200, "ALU 50x150x2", turn);
        const Build::CwLayout L2 = Build::curtainLayout(g, om);
        double half = 0, ge = 0, gap = 0;
        for (const Build::CwCut& c : L2.cuts(0, 1))
          if (std::abs(c.org - 1200) < 0.5) half = c.half, ge = c.ge;
        for (const Build::CwLayout::Pane& q : L2.panes())
          if (q.side == 0 && q.bay == 1 && std::abs(q.org - 1200) < 0.5) gap = q.sz[0].y() - 1200;
        g.id = om.newId();
        om.feats.push_back(g);
        om.rebuild();
        check(p1 == p0 - 1 && c1 == c0 && std::abs(half - 75) < 0.5 && std::abs(ge - 65) < 0.5 && std::abs(gap - 65) < 0.5 && om.feats[0].err.isEmpty() &&
                  g.s("to").contains("|90|0|2|10"),
              QString("transom options: glass past %1 -> %2 panes (%3 transoms kept), turned half %4, pocket edge %5 / pane %6 · %7")
                  .arg(p0).arg(p1).arg(c1).arg(half).arg(ge).arg(gap).arg(g.s("to")));
      }
      {
        // a transom taken out of one bay only (glass joins into one pane there), then out of the whole row; sill and head stay
        Model xm;
        Feature f = cwF(xm, 0, 0);
        Build::CwLayout L0 = Build::curtainLayout(f, xm);
        const int panes0 = L0.panes().size(), cuts0 = L0.cuts(0, 1).size();
        Build::curtainSetTransom(f, 0, 1, 1200, 1200, "-");
        Build::CwLayout L1 = Build::curtainLayout(f, xm);
        const int panes1 = L1.panes().size(), cuts1 = L1.cuts(0, 1).size(), cutsN = L1.cuts(0, 0).size();
        const double head = L1.cuts(0, 1).last().org;
        Build::curtainSetTransom(f, 0, 1, 0, 0, "-");      // the sill: never taken out
        Build::curtainSetTransom(f, 0, 1, head, head, "-");  // the head: never taken out
        const int cutsS = Build::curtainLayout(f, xm).cuts(0, 1).size();
        Feature row = cwF(xm, 0, 0);
        Build::curtainSetTransom(row, -1, -1, 1200, 1200, "-");
        Build::CwLayout L2 = Build::curtainLayout(row, xm);
        int left = 0, bays = 0;
        for (int i = 0; i < L2.sides.size(); ++i)
          for (int k = 0; k + 1 < L2.sides[i].pos.size(); ++k) left += L2.cuts(i, k).size(), ++bays;
        row.id = xm.newId();
        xm.feats.push_back(row);
        xm.rebuild();
        check(cuts1 == cuts0 - 1 && cutsN == cuts0 && panes1 == panes0 - 1 && cutsS == cuts1 && left == 2 * bays &&
                  L2.panes().size() == bays && xm.feats[0].err.isEmpty(),
              QString("transom deleted: bay %1→%2 transoms, others %3, panes %4→%5, sill/head kept %6 · whole row: %7 transoms, %8 panes")
                  .arg(cuts0).arg(cuts1).arg(cutsN).arg(panes0).arg(panes1).arg(cutsS).arg(left).arg(L2.panes().size()));
      }
      {
        // one pane of glass taken out (the frame stays), put back; the levels of a wall up on a floor read from ±0.00;
        // a transom clicked into one bay only, level and sloped
        Model xm;
        Feature f = cwF(xm, 0, 0);
        const Build::CwLayout L0 = Build::curtainLayout(f, xm);
        const double org = L0.cuts(0, 1).first().org;
        Build::curtainSetPane(f, 0, 1, org, false);
        const Build::CwLayout L1 = Build::curtainLayout(f, xm);
        const bool shape = !Build::curtainPaneShape(f, xm, 0, 1, org).IsNull();
        f.id = xm.newId();
        xm.feats.push_back(f);
        xm.rebuild();
        const int glass = count(xm, f.body2);
        Feature back = f;
        Build::curtainSetPane(back, -1, 0, 0, true);
        check(L1.panes().size() == L0.panes().size() - 1 && L1.panes(true).size() == L0.panes().size() && shape &&
                  glass == L0.panes().size() - 1 && !back.S.contains("ng") && xm.feats[0].err.isEmpty(),
              QString("pane taken out: %1 → %2 panes, %3 built, put back %4").arg(L0.panes().size()).arg(L1.panes().size()).arg(glass).arg(!back.S.contains("ng")));
        Feature up = cwF(xm, 0, 0);
        up.pl.o = gp_Pnt(0, 0, 3500);
        double line[4];
        QString what;
        const bool one = Build::curtainEdit(up, xm, 1, 2250, 1203, 0, true, 10, line, &what);
        const Build::CwLayout Lu = Build::curtainLayout(up, xm);
        const bool onlyThere = Lu.cuts(0, 1).size() == L0.cuts(0, 1).size() + 1 && Lu.cuts(0, 0).size() == L0.cuts(0, 0).size();
        const bool lv = std::abs(line[1] - 1200) < 0.01 && what.contains("+4,700") && Build::curtainBase(up) == 3500 && Build::levelText(0) == QString::fromUtf8("±0");
        Feature sl = cwF(xm, 0, 0);
        const bool slope = Build::curtainEdit(sl, xm, 1, 750, 2000, 10, true, 0, line, &what);
        const Build::CwLayout Ls = Build::curtainLayout(sl, xm);
        int sloped = 0;
        for (int i = 0; i < Ls.sides.size(); ++i)
          for (int k = 0; k + 1 < Ls.sides[i].pos.size(); ++k)
            for (const Build::CwCut& q : Ls.cuts(i, k)) sloped += std::abs(q.zL - q.zR) > 1;
        check(one && onlyThere && lv && slope && sloped == 1,
              QString("transom clicked into one bay: %1, only there %2, level from ±0.00 %3 (%4) · sloped in one bay %5").arg(one).arg(onlyThere).arg(lv).arg(what).arg(sloped));
      }
      {
        // groups: only made by hand (a wall's frame, glass and brackets each move on their own unless grouped)
        Model gm;
        Feature f = cwF(gm, 0, 0);
        f.id = gm.newId();
        gm.feats.push_back(f);
        Feature f2 = cwF(gm, 0, 0);
        f2.id = gm.newId();
        f2.body2 = f2.body3 = 0;
        gm.feats.push_back(f2);
        const int lone = f2.body;
        gm.rebuild();
        // a wall's frame, glass and brackets: made together (stepSet) but not a group - each moves on its own
        const bool wall = gm.groupKey(f.body2).isEmpty() && gm.stepSet(f.body2).size() >= 2 && gm.groupKey(lone).isEmpty();
        const bool loose = gm.partSet(f.body2).size() == 1;
        const int sid = gm.newSetId();
        if (Body* b = gm.body(lone)) b->set = sid;
        if (Body* b = gm.body(f.body)) b->set = sid;
        const bool made = gm.groupKey(lone) == QString("s%1").arg(sid) && gm.partSet(lone).size() == 2 && gm.newSetId() == sid + 1;
        check(wall && loose && made, QString("groups: a wall's parts %1, ungrouped %2, made by hand %3").arg(wall).arg(loose).arg(made));
      }
      {
        // an upright stretched over cells: panes split in each, the transoms between cut at it, stretched / shrunk, made
        // full height, and a mullion made one in a cell only
        Model um;
        Feature f = cwF(um, 0, 0);
        Build::addTransomLine(f, 0, 2400, 6000, 2400);
        const Build::CwLayout c0 = Build::curtainLayout(f, um);
        const QVector<Build::CwCut> cc0 = c0.cuts(0, 0, -1);
        const int cells = cc0.size() - 1, panes0 = c0.panes().size(), bays0 = c0.sides[0].pos.size() - 1;
        auto mid = [&](int j) { return (cc0[j].zL + cc0[j + 1].zL) / 2; };
        QString w;
        Feature a = f;
        const bool span = cells >= 3 && Build::curtainAddUprightSpan(a, um, 700, mid(0), mid(cells - 1), 0, 0, 0, &w);
        const Build::CwLayout c1 = Build::curtainLayout(a, um);
        const int panes1 = c1.panes().size(), thr = c1.subsThrough(0, 0, cc0[1].org).size(), nc = Build::curtainUprightCells(a, um, 750, mid(1));
        Feature b = a;
        const bool shrink = Build::curtainStretchUpright(b, um, 750, mid(1), 0, -1, &w) && Build::curtainUprightCells(b, um, 750, mid(0)) == cells - 1;
        const bool grow = Build::curtainStretchUpright(b, um, 750, mid(0), 0, 1, &w) && Build::curtainUprightCells(b, um, 750, mid(0)) == cells;
        const bool topStop = !Build::curtainStretchUpright(b, um, 750, mid(0), 0, 1, &w);
        Feature d = b;
        const bool full = Build::curtainUprightFull(d, um, 750, mid(1), &w) && Build::curtainLayout(d, um).sides[0].pos.size() - 1 == bays0 + 1 && !d.S.contains("sm");
        Feature e = d;
        const bool toCell = Build::curtainUprightToCell(e, um, 750, mid(1), &w) && Build::curtainLayout(e, um).sides[0].pos.size() - 1 == bays0 &&
                            Build::curtainUprightCells(e, um, 750, mid(1)) == 1;
        Feature r = a;
        const bool rem = Build::curtainRemoveUpright(r, um, 750, mid(cells - 1), &w) && Build::curtainLayout(r, um).panes().size() == panes0;
        // built: one piece the whole run, each transom between in two; listed so
        Model bm0;
        Feature f0 = f;
        f0.body = bm0.addBody("cw", "alu_white"), f0.body2 = bm0.addBody("g", "glass_clear"), f0.body3 = bm0.addBody("b", "steel");
        f0.id = bm0.newId();
        bm0.feats.push_back(f0);
        bm0.rebuild();
        a.id = um.newId();
        um.feats.push_back(a);
        um.rebuild();
        const int n0 = count(bm0, f0.body), n1 = count(um, a.body);
        int listed = 0, split = 0;
        for (const Alu::Piece& p : Alu::pieces(um)) {
          if (p.sec.startsWith("เสายืดผ่าน")) listed += p.qty;
          if (p.sec.contains("ทรานซัมขาดที่เสายืด")) split += p.qty;
        }
        check(span && panes1 == panes0 + cells && thr == 1 && nc == cells && shrink && grow && topStop && full && toCell && rem && n1 == n0 + cells &&
                  listed == 1 && split == 2 * (cells - 1) && um.feats.last().err.isEmpty(),
              QString("stretched upright: over %1 cells %2 (panes %3 -> %4, through %5, cells %6), shrunk %7 grown %8 stops at the top %9, full height %10, "
                      "back to one cell %11, taken out %12, frame pieces %13 -> %14, listed %15, transom pieces split %16")
                  .arg(cells).arg(span).arg(panes0).arg(panes1).arg(thr).arg(nc).arg(shrink).arg(grow).arg(topStop).arg(full).arg(toCell).arg(rem)
                  .arg(n0).arg(n1).arg(listed).arg(split));
      }
      {
        // a cell split left / right, a mullion added full height and one taken out, a cell opened down to the floor
        Model um;
        Feature f = cwF(um, 0, 0);
        const Build::CwLayout c0 = Build::curtainLayout(f, um);
        const int panes0 = c0.panes().size();
        QString w;
        Feature a = f;
        const bool split = Build::curtainAddUpright(a, um, 700, 600, true, 0, 0, 0, &w);
        const int panes1 = Build::curtainLayout(a, um).panes().size();
        Feature b = a;
        const bool full = Build::curtainAddUpright(b, um, 2250, 2000, false, 0, 0, 0, &w);
        const Build::CwLayout c2 = Build::curtainLayout(b, um);
        const int bays2 = c2.sides[0].pos.size() - 1, panes2 = c2.panes().size();
        Feature d = b;
        const bool gone = Build::curtainRemoveUpright(d, um, 1500, 2000, &w);
        const Build::CwLayout c3 = Build::curtainLayout(d, um);
        const int bays3 = c3.sides[0].pos.size() - 1;
        Feature e = d;
        const bool endNo = !Build::curtainRemoveUpright(e, um, 2, 2000, &w);
        Feature sub = a;
        const bool subGone = Build::curtainRemoveUpright(sub, um, 750, 600, &w) && Build::curtainLayout(sub, um).panes().size() == panes0;
        Feature o = f;
        const bool open = Build::curtainOpenCell(o, um, 700, 600, true, &w);
        const Build::CwLayout co = Build::curtainLayout(o, um);
        const QVector<Build::CwCut> cc = co.cuts(0, 0, -1);
        const bool sillGone = !cc.isEmpty() && cc.first().gone && !co.cuts(0, 1, -1).first().gone;
        const int panesO = co.panes().size();
        // built: the split cell's upright is a frame piece of its own, the opened sill is not made
        o.id = um.newId();
        um.feats.push_back(o);
        um.rebuild();
        const int nO = count(um, o.body);
        Model um2;
        Feature f2 = cwF(um2, 0, 0);
        f2.id = um2.newId();
        um2.feats.push_back(f2);
        um2.rebuild();
        const int n0 = count(um2, f2.body);
        check(split && panes1 == panes0 + 1 && full && bays2 == 3 && panes2 == panes1 + 2 && gone && bays3 == 2 && endNo && subGone && open &&
                  sillGone && panesO == panes0 - 1 && nO == n0 - 1,
              QString("curtain wall: split a cell %1 (panes %2 -> %3), mullion added %4 (bays %5, panes %6), taken out %7 (bays %8), end kept %9, "
                      "short upright out %10, cell opened %11 sill gone %12 panes %13, frame pieces %14 -> %15")
                  .arg(split).arg(panes0).arg(panes1).arg(full).arg(bays2).arg(panes2).arg(gone).arg(bays3).arg(endNo).arg(subGone).arg(open)
                  .arg(sillGone).arg(panesO).arg(n0).arg(nO));
      }
      {
        // the end angles clamp the mullions to a beam over them: the mullions run up to its underside, the top angles
        // hang under it; a bracket's middle moved to a typed level
        Model bm;
        Feature f = cwF(bm, 0, 0);
        f.P["br"] = 1;
        f.id = bm.newId();
        bm.feats.push_back(f);
        Feature beam;
        beam.type = FT::Import;
        beam.body = bm.addBody("beam", "steel");
        beam.data = Model::shapeToText(BRepPrimAPI_MakeBox(gp_Pnt(-500, -400, 3800), gp_Pnt(3500, 3500, 4100)).Shape());
        beam.id = bm.newId();
        bm.feats.push_back(beam);
        bm.rebuild();
        const double me1 = Build::curtainLayout(f, bm).me1;
        Feature g = f;
        QString w;
        const bool ok = Build::curtainClampEnds(g, bm, &w);
        const Build::CwLayout c = Build::curtainLayout(g, bm);
        const QVector<Build::CwLayout::Brk> bs = c.bracketsAt(0, 1);
        bool hung = false;
        for (const Build::CwLayout::Brk& b : bs) hung |= b.kind == 2 && b.lying && b.down && std::abs(b.zf - 3800) < 1;
        const bool reach = std::abs(c.H + c.me1 - 3800) < 1;
        // the middle angle of line 1 moved so its steel's middle is at 1500
        Build::CwLayout::BrkSet set;
        set.side = 0, set.k = 1, set.lv = 0;
        const double mid0 = (bs[0].zMin + bs[0].zMax) / 2;
        set.dz = 1500 - mid0;
        Build::curtainSetBracket(g, set);
        const Build::CwLayout::Brk b1 = Build::curtainLayout(g, bm).bracketsAt(0, 1)[0];
        const bool moved = std::abs((b1.zMin + b1.zMax) / 2 - 1500) < 0.5;
        check(ok && hung && reach && moved, QString("end angles clamp to the beam over the wall: found %1 (%2), mullions %3 -> %4 reach it %5, top angle hung under it %6, "
                                                    "bracket middle moved to a level %7")
                                            .arg(ok).arg(w).arg(me1).arg(c.me1).arg(reach).arg(hung).arg(moved));
      }
      {
        // stretch by a face: a panel wider (its flanges as they were), a line-drawn panel's end run longer, a piece
        // (solid of its own) truly stretched and shrunk, not scaled; the end of an open line has no flange folded in
        Model sm;
        Feature p;
        p.type = FT::Panel;
        p.S["kind"] = "sheet";
        p.P["w"] = 600, p.P["h"] = 1000, p.P["t"] = 1.5;
        for (int i = 0; i < 4; ++i) p.S[QString("e%1").arg(i)] = "20";
        p.pl.n = gp_Dir(0, -1, 0), p.pl.x = gp_Dir(1, 0, 0);
        p.body = sm.addBody("sheet", "alu_white");
        p.id = sm.newId();
        sm.feats.push_back(p);
        Feature l;
        l.type = FT::Panel;
        l.S["kind"] = "acp";
        l.S["sec"] = "0,0; 1000,0; 1000,500";
        l.P["t"] = 4, l.P["len"] = 1200, l.P["fe"] = 25, l.P["pw"] = 0;
        l.body = sm.addBody("acp", "acp_silver");
        l.id = sm.newId();
        sm.feats.push_back(l);
        Feature b;
        b.type = FT::Import;
        b.body = sm.addBody("piece", "steel");
        b.data = Model::shapeToText(BRepPrimAPI_MakeBox(gp_Pnt(5000, 0, 0), gp_Pnt(5100, 50, 1000)).Shape());
        b.id = sm.newId();
        sm.feats.push_back(b);
        sm.rebuild();
        auto vol = [&](int body) {
          GProp_GProps g;
          BRepGProp::VolumeProperties(sm.shape.value(body), g);
          return g.Mass();
        };
        int idx = -1;
        Feature nf;
        QString w;
        const bool wide = Build::stretchByFace(sm, p.body, gp_Pnt(600, 0, 500), gp_Dir(1, 0, 0), 300, idx, nf, &w) && std::abs(nf.p("w") - 900) < 1e-6;
        const bool left = Build::stretchByFace(sm, p.body, gp_Pnt(0, 0, 500), gp_Dir(-1, 0, 0), 100, idx, nf, &w) && std::abs(nf.p("w") - 700) < 1e-6 &&
                          std::abs(nf.pl.o.X() + 100) < 1e-6;
        const bool run = Build::stretchByFace(sm, l.body, gp_Pnt(0, 0, 600), gp_Dir(-1, 0, 0), 200, idx, nf, &w) &&
                         Build::panelSection(nf).first().x() < -199;
        // the flat of the line panel: flanges top and bottom only (its two ends follow the line)
        const QVector<Build::Flat> fl = Build::flatPieces(sm.feats[1], &sm);
        const bool ends = !fl.isEmpty() && fl[0].box.width() < 1500 + 1 && fl[0].box.height() > 1200;
        const double v0 = vol(b.body);
        const bool longer = Build::stretchByFace(sm, b.body, gp_Pnt(5050, 25, 1000), gp_Dir(0, 0, 1), 500, idx, nf, &w);
        const TopoDS_Shape s1 = Model::textToShape(nf.data);
        GProp_GProps g1;
        BRepGProp::VolumeProperties(s1, g1);
        const bool shorter = Build::stretchByFace(sm, b.body, gp_Pnt(5050, 25, 500), gp_Dir(0, 0, 1), -300, idx, nf, &w);
        GProp_GProps g2;
        BRepGProp::VolumeProperties(Model::textToShape(nf.data), g2);
        const bool solid = std::abs(g1.Mass() - v0 * 1.5) < 1 && std::abs(g2.Mass() - v0 * 0.7) < 1;
        check(wide && left && run && ends && longer && shorter && solid,
              QString("stretch by a face: panel wider %1, from its left %2, line panel's end run %3, open ends unflanged %4 (flat %5 x %6), "
                      "piece longer %7 shorter %8 volumes %9 / %10 / %11")
                  .arg(wide).arg(left).arg(run).arg(ends).arg(fl.isEmpty() ? 0 : fl[0].box.width()).arg(fl.isEmpty() ? 0 : fl[0].box.height())
                  .arg(longer).arg(shorter).arg(v0).arg(g1.Mass()).arg(g2.Mass()));
      }
      {
        // piece marks: a wall's alike pieces share a mark, a panel stretched is a mark of its own; the elevation with
        // the marks and a sheet per mark written
        Model fm;
        Feature f = cwF(fm, 0, 0);
        f.id = fm.newId();
        fm.feats.push_back(f);
        for (int i = 0; i < 3; ++i) {
          Feature p;
          p.type = FT::Panel;
          p.S["kind"] = "sheet";
          p.P["w"] = i == 2 ? 900 : 600, p.P["h"] = 1000, p.P["t"] = 1.5;
          for (int e = 0; e < 4; ++e) p.S[QString("e%1").arg(e)] = "20";
          p.pl.o = gp_Pnt(i * 1000.0, -2000, 0);
          p.pl.n = gp_Dir(0, -1, 0), p.pl.x = gp_Dir(1, 0, 0);
          p.body = fm.addBody("sheet", "alu_white");
          p.id = fm.newId();
          fm.feats.push_back(p);
        }
        fm.rebuild();
        const QVector<Fab::Group> gs = Fab::markSolids(fm, {});
        int sheets = 0, sheetMarks = 0, pieces = 0;
        for (const Fab::Group& g : gs) {
          pieces += g.qty;
          if (g.name == "sheet") ++sheetMarks, sheets += g.qty;
        }
        QString e1, e2, e3;
        const QString pe = outDir + "/elevation_marks.pdf", de = outDir + "/elevation_marks.dxf", ps = outDir + "/piece_sheets.pdf";
        const bool el = Fab::exportElevation(gs, gp_Dir(0, 1, 0), gp_Dir(0, 0, 1), pe, &e1) && QFileInfo(pe).size() > 3000;
        const bool dx = Fab::exportElevation(gs, gp_Dir(0, 1, 0), gp_Dir(0, 0, 1), de, &e2) && QFileInfo(de).size() > 3000;
        const bool sh = Fab::exportPieceSheets(gs, ps, &e3) && QFileInfo(ps).size() > 3000;
        check(sheets == 3 && sheetMarks == 2 && pieces > 20 && el && dx && sh,
              QString("piece marks: %1 pieces in %2 marks, sheets %3 in %4 marks (stretched one its own), elevation pdf %5 dxf %6, sheets pdf %7 %8")
                  .arg(pieces).arg(gs.size()).arg(sheets).arg(sheetMarks).arg(el).arg(dx).arg(sh).arg(e1 + e2 + e3));
      }
      {
        // a copy that cannot repeat its original's steps (the glass of a wall alone) is still a part of its own
        Model qm;
        Feature f = cwF(qm, 0, 0);
        f.id = qm.newId();
        qm.feats.push_back(f);
        Feature c;
        c.type = FT::Copy;
        c.src = f.body2;
        c.body = qm.addBody("copy", "glass_clear");
        c.trsf.SetTranslation(gp_Vec(0, -5000, 0));
        c.id = qm.newId();
        qm.feats.push_back(c);
        QString why;
        const bool linked = !qm.unlinkCopies({c.id}, &why, false);
        qm.rebuild();
        const double v0 = [&] {
          GProp_GProps g;
          BRepGProp::VolumeProperties(qm.shape.value(c.body), g);
          return g.Mass();
        }();
        const bool frozen = qm.freezeCopies({c.id}) == 1 && qm.feat(c.id)->type == FT::Import;
        qm.feats[0].P["gt"] = 20;  // the original's glass thicker: the copy stays as it was
        qm.rebuild();
        GProp_GProps g1;
        BRepGProp::VolumeProperties(qm.shape.value(c.body), g1);
        const bool alone = std::abs(g1.Mass() - v0) < 1 && v0 > 1;
        check(linked && frozen && alone, QString("copy of part of a set made its own part: linked %1 (%2), frozen %3, alone %4").arg(linked).arg(why).arg(frozen).arg(alone));
      }
      {
        // one piece of the wall's frame taken out into a part of its own: the frame leaves it out, also after the wall
        // is moved; put back again
        Model pm;
        Feature f = cwF(pm, 0, 0);
        f.id = pm.newId();
        pm.feats.push_back(f);
        pm.rebuild();
        const int n0 = Model::solidCount(pm.shape.value(f.body));
        TopoDS_Shape piece;
        for (TopExp_Explorer e(pm.shape.value(f.body), TopAbs_SOLID); e.More() && piece.IsNull(); e.Next()) piece = e.Current();
        const int nb = pm.detachPiece(f.body, piece, "piece");
        pm.rebuild();
        const int n1 = Model::solidCount(pm.shape.value(f.body)), np = Model::solidCount(pm.shape.value(nb));
        gp_Trsf t;
        t.SetTranslation(gp_Vec(1000, 500, 0));
        const bool moved = pm.movePlacement(pm.stepSet(f.body), t);
        pm.rebuild();
        const int n2 = Model::solidCount(pm.shape.value(f.body));
        Model rt;
        rt.fromJson(pm.toJson(), nullptr);
        rt.rebuild();
        const int n3 = Model::solidCount(rt.shape.value(f.body));
        const int back = pm.restorePieces(f.body);
        pm.rebuild();
        const int n4 = Model::solidCount(pm.shape.value(f.body));
        check(n0 > 5 && nb && n1 == n0 - 1 && np == 1 && moved && n2 == n1 && n3 == n1 && back == 1 && n4 == n0 && !pm.body(nb),
              QString("a piece out of the frame: %1 -> %2 (+%3), moved %4 -> %5, saved %6, put back %7").arg(n0).arg(n1).arg(np).arg(moved).arg(n2).arg(n3).arg(n4));
      }
      {
        // glass make-ups: market sizes and typed ones read right; an insulated wall's panes are two slabs each, one pane
        // set laminated by hand is three; the list names each
        const Build::GlassSpec l1 = Build::GlassSpec::make(1, "10.76", 2), l2 = Build::GlassSpec::make(0, "5+1.52+5", 0),
                               i1 = Build::GlassSpec::make(2, "6+12+6", 0), i2 = Build::GlassSpec::make(2, "28", 0),
                               i3 = Build::GlassSpec::make(2, "6+12+6.38", 0);
        const bool parsed = l1.kind == 1 && l1.layers() == "5+0.76+5" && std::abs(l1.total() - 10.76) < 1e-6 && l2.kind == 1 &&
                            std::abs(l2.total() - 11.52) < 1e-6 && i1.kind == 2 && std::abs(i1.total() - 24) < 1e-6 && i2.layers() == "8+12+8" &&
                            i3.slabs().size() == 4 && Build::GlassSpec::read(i1.store(), 0) == i1;
        Model gm;
        Feature f = cwF(gm, 0, 0);
        f.S["gls"] = i1.store();
        f.P["gt"] = i1.total();
        const Build::CwLayout L0 = Build::curtainLayout(f, gm);
        const Build::CwLayout::Pane p0 = L0.panes().value(0);
        Build::curtainSetPaneGlass(f, p0.side, p0.bay, p0.org, &l1);
        f.id = gm.newId();
        gm.feats.push_back(f);
        gm.rebuild();
        const Build::CwLayout L = Build::curtainLayout(f, gm);
        const int n = L.panes().size(), solids = count(gm, f.body2);
        int igu = 0, lam = 0;
        for (const Alu::HwRow& r : Alu::hardware(gm)) {
          if (r.item.contains("อินซูเลท 6+12+6")) igu += r.qty;
          if (r.item.contains("ลามิเนต 10.76") && r.item.contains("เทมเปอร์")) lam += r.qty;
        }
        check(parsed && std::abs(L.gt - 24) < 1e-6 && solids == 2 * (n - 1) + 3 && igu == n - 1 && lam == 1 && gm.feats[0].err.isEmpty(),
              QString("glass make-ups: parsed %1, %2 panes -> %3 slabs, listed insulated %4 laminated %5 · %6 · %7 · %8")
                  .arg(parsed).arg(n).arg(solids).arg(igu).arg(lam).arg(l1.label(), i1.label(), i3.layers()));
      }
      {
        // steel along CAD lines: a chord drawn in two pieces with a web leaving it is one straight run; a frame of four
        // lines goes round its corners and closes; then cut in two and joined back, and a piece on the same line joined
        QByteArray dx = "0\nSECTION\n2\nENTITIES\n";
        auto line = [&](double x0, double y0, double x1, double y1) {
          dx += QString("0\nLINE\n8\nSTEEL\n10\n%1\n20\n%2\n30\n0\n11\n%3\n21\n%4\n31\n0\n").arg(x0).arg(y0).arg(x1).arg(y1).toLatin1();
        };
        line(0, 0, 3000, 0), line(3000, 0, 6000, 0), line(3000, 0, 1500, 1500);
        line(10000, 0, 14000, 0), line(14000, 0, 14000, 3000), line(14000, 3000, 10000, 3000), line(10000, 3000, 10000, 0);
        dx += "0\nENDSEC\n0\nEOF\n";
        PlanData pd;
        QString pe;
        QVector<QPointF> run, ring, one;
        const bool parsed = Plan::parse(dx, 1, pd, &pe);
        const bool r1 = parsed && pd.chainAt(QPointF(1000, 8), 50, {}, true, run);
        const bool r2 = parsed && pd.chainAt(QPointF(12000, -6), 50, {}, true, ring);
        const bool r3 = parsed && pd.chainAt(QPointF(1000, 8), 50, {}, false, one);
        const bool runOk = r1 && run.size() == 2 && QLineF(run.first(), run.last()).length() > 5999;
        const bool ringOk = r2 && ring.size() == 5 && QLineF(ring.first(), ring.last()).length() < 1;
        Feature m;
        m.type = FT::Member;
        m.S["sec"] = "H 200x100x5.5x8";
        m.p3 = {gp_Pnt(0, 0, 3000), gp_Pnt(6000, 0, 3000)};
        Feature a, b, j, k, apart;
        const bool cut = Build::memberSplit(m, gp_Pnt(2000, 60, 3000), a, b);
        const bool joined = cut && Build::memberJoin(b, a, j);
        Feature next = m;
        next.p3 = {gp_Pnt(6500, 0, 3000), gp_Pnt(8000, 0, 3000)};
        const bool gapJoin = Build::memberJoin(m, next, k);
        Feature off = m;
        off.p3 = {gp_Pnt(6500, 900, 3000), gp_Pnt(8000, 900, 3000)};
        const bool noJoin = !Build::memberJoin(m, off, apart);
        check(runOk && ringOk && r3 && one.size() == 2 && cut && std::abs(Build::memberLength(a) - 2000) < 0.5 &&
                  std::abs(Build::memberLength(b) - 4000) < 0.5 && joined && j.p3.size() == 2 && std::abs(Build::memberLength(j) - 6000) < 0.5 &&
                  gapJoin && k.p3.size() == 2 && std::abs(Build::memberLength(k) - 8000) < 0.5 && noJoin,
              QString("steel along CAD lines: straight run %1 points (%2 mm), frame %3 points closed %4 · cut 2000 + 4000: %5 · "
                      "joined back %6 mm · joined on the line %7 mm · apart not joined %8")
                  .arg(run.size()).arg(run.size() >= 2 ? QLineF(run.first(), run.last()).length() : 0, 0, 'f', 0).arg(ring.size()).arg(ringOk)
                  .arg(cut).arg(Build::memberLength(j), 0, 'f', 0).arg(Build::memberLength(k), 0, 'f', 0).arg(noJoin));
      }
      {
        // a sloped truss: chords parallel 800 apart, zigzag webs from chord to chord, end posts; built as steel members
        // in one group, each listed for cutting
        const gp_Pnt A(0, 0, 3000), B(6000, 0, 4000);
        const QVector<Build::TrussBar> bars = Build::trussBars(A, B, 800, 1000, 0, true);
        const QVector<Build::TrussBar> pratt = Build::trussBars(A, B, 800, 1000, 2, true);
        int chords = 0, diag = 0, ups = 0;
        bool onChords = true;
        const gp_Lin bottom(A, gp_Dir(gp_Vec(A, B)));
        double topOff = 0;
        for (const Build::TrussBar& b : bars) {
          (b.role <= 1 ? chords : b.role == 2 ? diag : ups)++;
          if (b.role == 1) topOff = bottom.Distance(b.a);
          if (b.role >= 2) {
            const double da = bottom.Distance(b.a), db = bottom.Distance(b.b);
            onChords = onChords && (da < 0.5 || std::abs(da - 800) < 0.5) && (db < 0.5 || std::abs(db - 800) < 0.5) && std::abs(da - db) > 799;
          }
        }
        Model tm;
        for (const Build::TrussBar& b : bars) {
          Feature f;
          f.type = FT::Member;
          f.id = tm.newId();
          f.S["sec"] = b.role <= 1 ? "PIPE 60.5x3.2" : "PIPE 34x2.3";
          f.S["kind"] = "truss", f.S["group"] = "steel";
          f.p3 = {b.a, b.b};
          f.body = tm.addBody("truss", "steel_primer");
          tm.feats.push_back(f);
        }
        tm.rebuild();
        int built = 0, listed = 0;
        for (const Feature& f : tm.feats) built += f.err.isEmpty() && tm.shape.contains(f.body) && !tm.shape[f.body].IsNull();
        for (const Alu::Piece& p : Alu::pieces(tm)) listed += p.qty;
        check(chords == 2 && diag == 6 && ups == 2 && onChords && std::abs(topOff - 800) < 0.5 && pratt.size() == 2 + 6 + 7 &&
                  built == bars.size() && listed == bars.size(),
              QString("truss: %1 chords, %2 zigzag webs, %3 end posts, top chord %4 mm off, webs chord to chord %5 · Pratt %6 bars · "
                      "built %7 of %8, cut list %9 pieces")
                  .arg(chords).arg(diag).arg(ups).arg(topOff, 0, 'f', 1).arg(onChords).arg(pratt.size()).arg(built).arg(bars.size()).arg(listed));
      }
      {
        // the point of the section on the line: a beam with its top-left edge on the line (looking along it, left is
        // +y for a beam drawn along +x) lies below and to the right; a post with its north-west corner on the point
        // lies east and south of it
        Model am;
        auto mem = [&](const QVector<gp_Pnt>& p3, int av, int ah) {
          Feature f;
          f.type = FT::Member;
          f.id = am.newId();
          f.S["sec"] = "H 200x100x5.5x8";
          f.S["kind"] = "beam", f.S["group"] = "steel";
          f.P["anchor"] = av, f.P["ah"] = ah;
          f.p3 = p3;
          f.body = am.addBody("m", "steel_primer");
          am.feats.push_back(f);
          return f.body;
        };
        const int bm = mem({gp_Pnt(0, 0, 3000), gp_Pnt(4000, 0, 3000)}, 1, 1);
        const int pc = mem({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 3000)}, 1, 1);
        const int cc = mem({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 3000)}, 0, 0);
        am.rebuild();
        auto box = [&](int b) {
          Bnd_Box bb;
          if (am.shape.contains(b)) BRepBndLib::Add(am.shape[b], bb);
          double v[6] = {0, 0, 0, 0, 0, 0};
          if (!bb.IsVoid()) bb.Get(v[0], v[1], v[2], v[3], v[4], v[5]);
          return std::array<double, 6>{v[0], v[1], v[2], v[3], v[4], v[5]};
        };
        const auto b1 = box(bm), b2 = box(pc), b3 = box(cc);
        auto near0 = [](double a, double b) { return std::abs(a - b) < 1.5; };
        const bool beamOk = near0(b1[5], 3000) && near0(b1[2], 2800) && near0(b1[4], 0) && near0(b1[1], -100);
        const bool postOk = near0(b2[0], 0) && near0(b2[4], 0) && b2[3] > 90 && b2[1] < -90;
        const bool midOk = near0(b3[0] + b3[3], 0) && near0(b3[1] + b3[4], 0);
        check(beamOk && postOk && midOk, QString("section on its line: beam top-left on the line spans y %1..%2 z %3..%4 · post north-west corner "
                                                 "on the point spans x %5..%6 y %7..%8 · centred post %9")
                                             .arg(b1[1], 0, 'f', 0).arg(b1[4], 0, 'f', 0).arg(b1[2], 0, 'f', 0).arg(b1[5], 0, 'f', 0)
                                             .arg(b2[0], 0, 'f', 0).arg(b2[3], 0, 'f', 0).arg(b2[1], 0, 'f', 0).arg(b2[4], 0, 'f', 0).arg(midOk));
      }
      {
        // floor levels set one by one on a wall 20 m high (floors not alike): the wall's layout and its mullions follow them
        Model rm;
        Feature f = cwF(rm, 0, 0);
        f.h = 20000;
        f.P["lvlset"] = 1;
        f.S["lvls"] = "4500, 8000, 11500, 15000, 18500";
        const Build::CwLayout L = Build::curtainLayout(f, rm);
        const QVector<double> fl = Build::curtainFloors(f);
        f.id = rm.newId();
        rm.feats.push_back(f);
        rm.rebuild();
        QSet<int> lens;
        for (const Alu::Piece& p : Alu::pieces(rm))
          if (p.spec.startsWith("MUL")) lens.insert(int(std::lround(p.len)));
        auto has = [&](int want) {
          for (int x : lens)
            if (std::abs(x - want) <= 30) return true;
          return false;
        };
        check(fl.size() == 6 && L.levels == fl && has(4500) && has(3500) && has(1500),
              QString("floor levels one by one: %1 floors, layout floors %2, mullion lengths %3")
                  .arg(fl.size()).arg(L.levels.size()).arg([&] { QStringList t; for (int x : lens) t << QString::number(x); t.sort(); return t.join(" "); }()));
      }
      {
        // brackets set by the row and one by one: the bottom row 3 anchors and 2 through bolts per bracket, one bracket
        // with a wider leg, a row added at +1,800 (hung under it), the top row standing up over the head
        Model rm;
        Feature f = cwF(rm, 0, 0);
        f.h = 7000;
        f.P["br"] = 1;
        f.P["fh"] = 3500;
        f.S["bxz"] = "1800";
        Build::CwLayout L0 = Build::curtainLayout(f, rm);
        Build::CwLayout::BrkSet row;
        row.side = -1, row.k = -1, row.lv = -2;  // every bottom row
        row.na = 3, row.nt = 2;
        Build::curtainSetBracket(f, row);
        Build::CwLayout::BrkSet one;
        one.side = 0, one.k = 1, one.lv = 1;
        one.ba = 150;
        Build::curtainSetBracket(f, one);
        Build::CwLayout::BrkSet top;
        top.side = -1, top.k = -1, top.lv = -4;
        top.dir = 0;
        Build::curtainSetBracket(f, top);
        const Build::CwLayout L = Build::curtainLayout(f, rm);
        bool rowOk = true, oneOk = false, added = false;
        int bolts = 0;
        for (int i = 0; i < L.sides.size(); ++i)
          for (int k = 0; k < L.sides[i].pos.size(); ++k)
            for (const Build::CwLayout::Brk& b : L.bracketsAt(i, k)) {
              if (b.kind == 0) rowOk = rowOk && b.na == 3 && b.nt == 2 && b.bolts.size() == 2 && std::abs(b.bolts[1].y() - b.bolts[0].y() - 70) < 0.01;
              else rowOk = rowOk && b.na == 1 && b.nt == 1;
              if (i == 0 && k == 1 && b.lv == 1) oneOk = std::abs(b.ba - 150) < 0.01;
              else if (b.ba > 101) oneOk = false;
              if (b.kind == 3) added = added || std::abs(b.zMax - (1800 - 25)) < 0.5;
              if (b.left || b.right) bolts += b.nt;
            }
        f.id = rm.newId();
        rm.feats.push_back(f);
        rm.rebuild();
        int anchors = 0, listedBolts = 0;
        QSet<QString> sizes;
        for (const Alu::HwRow& r : Alu::hardware(rm)) {
          if (r.item.contains("พุก")) anchors += r.qty;
          if (r.item.contains("สลักเกลียวทะลุเสา")) listedBolts += r.qty;
          if (r.item.contains("เหล็กฉากยึดมัลเลียน")) sizes.insert(r.spec);
        }
        check(L.brkZ.size() == L0.brkZ.size() && L0.brkKind.contains(3) && rowOk && oneOk && added && listedBolts == bolts && sizes.size() == 2 &&
                  anchors > 0 && rm.feats[0].err.isEmpty(),
              QString("brackets by row / one: rows %1 (added %2), row ok %3, one ok %4, bolts %5 = %6, sizes %7, anchors %8 %9")
                  .arg(L.brkZ.size()).arg(added).arg(rowOk).arg(oneOk).arg(bolts).arg(listedBolts).arg(sizes.size()).arg(anchors).arg(rm.feats[0].err));
      }
      {
        // brackets lying on the slab top (the flat leg anchored down, the upright leg bolted through the mullion), one
        // turned back to standing by hand; the corner mullion's stay standing (2 levels)
        Model bm;
        Feature f = cwF(bm, 0, 0);
        f.P["br"] = 1;
        f.P["bpose"] = 1;
        Build::CwLayout::BrkSet one;
        one.side = 0, one.k = 1, one.lv = 0, one.pose = 0;
        Build::curtainSetBracket(f, one);
        const Build::CwLayout L = Build::curtainLayout(f, bm);
        int lying = 0, standing = 0;
        bool onSlab = true;
        for (int i = 0; i < L.sides.size(); ++i)
          for (int k = 0; k < L.sides[i].pos.size(); ++k)
            for (const Build::CwLayout::Brk& b : L.bracketsAt(i, k)) {
              (b.lying ? lying : standing) += 1;
              if (b.lying && !b.down) onSlab = onSlab && std::abs(b.zMin - L.levels.value(b.lv, b.zf)) < 0.01 && b.zb > b.zf;
            }
        f.id = bm.newId();
        bm.feats.push_back(f);
        bm.rebuild();
        int listed = 0;
        for (const Alu::HwRow& r : Alu::hardware(bm))
          if (r.item.contains("ท่านอน")) listed += r.qty;
        // the lying angles stay out of the mullions (only the through bolts pass through them)
        double inside = 0;
        for (TopExp_Explorer ex(bm.shape[f.body3], TopAbs_SOLID); ex.More(); ex.Next()) {
          GProp_GProps g;
          BRepGProp::VolumeProperties(ex.Current(), g);
          if (std::abs(g.Mass()) < 20000) continue;  // bolts, nuts, anchors
          BRepAlgoAPI_Common op(ex.Current(), bm.shape[f.body]);
          GProp_GProps gc;
          if (op.IsDone() && !op.HasErrors()) BRepGProp::VolumeProperties(op.Shape(), gc);
          inside = std::max(inside, std::abs(gc.Mass()));
        }
        check(lying > 0 && standing == 3 && onSlab && listed > 0 && count(bm, f.body3) > 0 && inside < 1 && bm.feats[0].err.isEmpty(),
              QString("lying brackets: %1 lying, %2 standing, on the slab %3, listed %4, in the frame %5").arg(lying).arg(standing).arg(onSlab).arg(listed).arg(inside));
      }
      {
        // lying brackets reach the mullion even when the transoms are as deep as it (bolts through the mullion, holes
        // in its fab list); a corner post lies too (plain angles either side, a bolt across the post); moved in / out
        // for the whole wall and one by hand (its length on the slab set too), kept in the file
        Model bm;
        Feature f = cwF(bm, 2, 0);
        f.P["br"] = 1;
        f.P["bpose"] = 1;
        f.S["t"] = "TR 65x150x2.5";
        Build::CwLayout L = Build::curtainLayout(f, bm);
        bool through = true;
        int mullBolts = 0;
        for (int i = 0; i < L.sides.size(); ++i)
          for (int k = 0; k < L.sides[i].pos.size(); ++k) {
            if (L.corner == 2 && k == 0 && L.sides[i].c0) continue;
            for (const Build::CwLayout::Brk& b : L.bracketsAt(i, k))
              for (const QPointF& bp : b.bolts) {
                through = through && bp.x() > 3 && bp.x() < L.dM - 3 && !b.miss;
                ++mullBolts;
              }
          }
        const QVector<Build::CwLayout::Brk> pb = L.bracketsAt(1, 0);
        bool postLies = !pb.isEmpty();
        for (const Build::CwLayout::Brk& b : pb) {
          postLies = postLies && b.lying && !b.miss && b.yB > b.ySlab;
          for (const QPointF& bp : b.bolts) postLies = postLies && bp.x() > 0 && bp.x() < L.sides[1].cpDepth;
        }
        const double y0 = L.bracketsAt(0, 1).value(0).yF;
        f.P["bdy"] = 30;
        const double y1 = Build::curtainLayout(f, bm).bracketsAt(0, 1).value(0).yF;
        Build::CwLayout::BrkSet one;
        one.side = 0, one.k = 1, one.lv = 0, one.dy = -20, one.ly = 300;
        Build::curtainSetBracket(f, one);
        L = Build::curtainLayout(f, bm);
        const Build::CwLayout::Brk b1 = L.bracketsAt(0, 1).value(0);
        const bool kept = L.brkSets.size() == 1 && std::abs(L.brkSets[0].dy + 20) < 0.01 && std::abs(L.brkSets[0].ly - 300) < 0.01;
        const bool moved = std::abs(y0 - 30 - y1) < 0.01 && std::abs(b1.yF - (y1 + 20)) < 0.01 && std::abs(b1.yB - (L.gs + 300 - 10)) < 0.01;
        f.id = bm.newId();
        bm.feats.push_back(f);
        bm.rebuild();
        int holes = 0;
        for (const Alu::Piece& p : Alu::pieces(bm)) holes += p.holes.size();
        check(through && mullBolts > 0 && postLies && kept && moved && holes > 0 && count(bm, f.body3) > 0 && bm.feats[0].err.isEmpty(),
              QString("brackets reach the mullion: bolts through %1 (%2), corner post lying %3, moved in / out %4 (%5 -> %6, one %7..%8), "
                      "kept %9, fab holes %10 %11")
                  .arg(through).arg(mullBolts).arg(postLies).arg(moved).arg(y0).arg(y1).arg(b1.yF).arg(b1.yB).arg(kept).arg(holes).arg(bm.feats[0].err));
      }
      {
        // a set with remembered sizes (as if stretched by hand once): put into the middle cell of bay 1 it comes out 600
        // high, its bottom 900 over the floor, the transom lines moved along the whole wall (row), mitred corners in 3D and
        // the cut list (every member its full length, 45° both ends); the frame standing in for the transom lines up with
        // it (top faces flush). The set's details kept and read back from text
        Model fm;
        Feature f = cwF(fm, 0, 0);
        f.h = 3500;
        f.S["tr"] = "1200, 2400";
        QString awn;
        for (const Build::VentFamily& x : Build::ventFamilies())
          if (x.v.kind == 1 && !x.own && x.v.rep == 0 && awn.isEmpty()) awn = x.name;
        Build::rememberFamilyKeys(awn, 600, 900);
        bool kept = false;
        for (const Build::VentFamily& x : Build::ventFamilies())
          if (x.name == awn) kept = x.kept && std::abs(x.h - 600) < 0.5 && std::abs(x.sill - 900) < 0.5 && x.v.joint == 3;
        QString what;
        int sd = -1, bay = -1;
        double org = 0;
        const bool put = Build::curtainPutFamily(f, fm, 750, 1800, awn, &what, &sd, &bay, &org, 2, true);
        Build::forgetFamilyKeys(awn);
        Build::CwLayout L = Build::curtainLayout(f, fm);
        double zb = 0, zt = 0, ftw = 0;
        for (const Build::CwLayout::VentGeo& g : L.ventGeos())
          if (g.why.isEmpty()) zb = g.zb, zt = g.zt, ftw = g.ftw;
        // the other bays' transoms moved the same (the line straight): bay 1's cuts at the window's head and sill
        bool straight = true;
        const QVector<Build::CwCut> c0 = L.cuts(0, 0, -1), c1 = L.cuts(0, 1, -1);
        straight = c0.size() == c1.size();
        for (int j = 0; straight && j < c0.size(); ++j) straight = std::abs(c0[j].zL - c1[j].zL) < 0.5;
        // top faces flush with the transom line it stands in for
        Build::CwLayout::Vent v = L.vents.value(0);
        v.al = 1;
        Build::curtainSetVent(f, v);
        L = Build::curtainLayout(f, fm);
        double flush = 1e9;
        for (const Build::CwLayout::VentGeo& g : L.ventGeos())
          for (const Build::CwCut& q : c0)
            if (std::abs(q.zL - (zt - ftw / 2)) < 1) flush = std::abs(g.zt - (q.zL + q.half));
        f.id = fm.newId();
        fm.feats.push_back(f);
        fm.rebuild();
        int mitred = 0, full = 0;
        for (const Alu::Piece& p : Alu::pieces(fm))
          if (p.sec.startsWith("บานกระทุ้ง กรอบ") && p.sec.contains("45")) {
            mitred += p.qty;
            if (std::abs(p.angA - 45) < 0.01 && std::abs(p.angB - 45) < 0.01) full += p.qty;
          }
        // a set of the user's with every detail, to text and back
        Build::VentFamily mine;
        mine.name = "selftest detail set";
        mine.v = v;
        mine.v.joint = 2, mine.v.gap = 4.5, mine.v.glz = 1, mine.v.hd = 2, mine.v.al = 2;
        mine.v.gls = Build::GlassSpec::make(2, "6+12+6", 2).store();
        mine.h = 650, mine.sill = 850;
        Build::saveVentFamily(mine);
        const QString text = Build::familiesText();
        Build::removeVentFamily(mine.name);
        const int readBack = Build::readFamiliesText(text);
        bool same = false;
        for (const Build::VentFamily& x : Build::ventFamilies())
          if (x.name == mine.name)
            same = x.own && x.v.joint == 2 && std::abs(x.v.gap - 4.5) < 0.01 && x.v.glz == 1 && x.v.hd == 2 && x.v.al == 2 && x.v.gls == mine.v.gls &&
                   std::abs(x.h - 650) < 0.5 && std::abs(x.sill - 850) < 0.5;
        Build::removeVentFamily(mine.name);
        check(kept && put && std::abs(zt - zb - 600) < 0.5 && std::abs(zb - 900) < 0.5 && straight && flush < 0.01 && mitred == 8 && full == 8 &&
                  readBack >= 1 && same && fm.feats[0].err.isEmpty(),
              QString("set sizes kept: %1, put %2 (%3), frame %4..%5, transom lines straight %6, top flush %7, mitred %8 / %9, read back %10 same %11")
                  .arg(kept).arg(put).arg(what).arg(zb).arg(zt).arg(straight).arg(flush).arg(mitred).arg(full).arg(readBack).arg(same));
      }
      {
        // sets: a double door from the list clicked into bay 2 (on the floor, its transom raised to the door, the sill gone),
        // an awning set above it; a set saved by the user and removed again
        Model dm;
        Feature f = cwF(dm, 0, 0);
        QString what;
        const QVector<Build::VentFamily> fams = Build::ventFamilies();
        QString dbl, awn;
        for (const Build::VentFamily& x : fams) {
          if (x.v.kind == 6 && x.v.hw == 1 && dbl.isEmpty()) dbl = x.name;
          if (x.v.kind == 1 && awn.isEmpty()) awn = x.name;
        }
        const bool put = Build::curtainPutFamily(f, dm, 2250, 2000, dbl, &what);  // clicked above the transom: still goes on the floor
        Build::CwLayout L = Build::curtainLayout(f, dm);
        const QVector<Build::CwCut> cc = L.cuts(0, 1, -1);
        const bool raised = cc.size() == 3 && std::abs((cc[1].zL + cc[1].zR) / 2 - (2400 + L.wT / 2)) < 0.5 && cc[0].byVent;
        bool fits = false;
        int leaves = 0;
        for (const Build::CwLayout::VentGeo& g : L.ventGeos())
          if (g.v->door()) fits = g.why.isEmpty() && std::abs(g.zt - g.zb - 2400) < 0.5, leaves = g.leaf.size();
        const bool put2 = Build::curtainPutFamily(f, dm, 2250, 3000, awn, &what);
        L = Build::curtainLayout(f, dm);
        f.id = dm.newId();
        dm.feats.push_back(f);
        dm.rebuild();
        int jambs = 0, leafSides = 0, springs = 0, bolts = 0, awnings = 0;
        for (const Alu::Piece& p : Alu::pieces(dm)) {
          if (p.sec.startsWith("ประตูบานคู่ วงกบข้าง")) jambs += p.qty;
          if (p.sec.startsWith("ประตูบานคู่ ขอบบานข้าง")) leafSides += p.qty;
          if (p.sec.startsWith("บานกระทุ้ง กรอบนอกข้าง")) awnings += p.qty;
        }
        for (const Alu::HwRow& r : Alu::hardware(dm)) {
          if (r.item.startsWith("ฟลอร์สปริง")) springs += int(r.qty);
          if (r.item.startsWith("กลอนฝัง")) bolts += int(r.qty);
        }
        Build::VentFamily mine;
        mine.name = "selftest set";
        mine.v = L.vents.first();
        mine.h = 2300;
        Build::saveVentFamily(mine);
        bool saved = false;
        for (const Build::VentFamily& x : Build::ventFamilies()) saved |= x.own && x.name == "selftest set" && x.v.kind == 6 && std::abs(x.h - 2300) < 0.5;
        Build::removeVentFamily("selftest set");
        bool gone = true;
        for (const Build::VentFamily& x : Build::ventFamilies()) gone &= x.name != "selftest set";
        check(fams.size() >= 10 && put && raised && fits && leaves == 2 && put2 && L.vents.size() == 2 && jambs == 2 && leafSides == 4 && springs == 2 &&
                  bolts == 2 && awnings == 2 && saved && gone && dm.feats[0].err.isEmpty(),
              QString("door sets: %1 sets, door put %2 raised %3 fits %4 leaves %5 · awning above %6 · jambs %7 leaf sides %8 springs %9 bolts %10 "
                      "awning sides %11 · saved %12 removed %13")
                  .arg(fams.size()).arg(put).arg(raised).arg(fits).arg(leaves).arg(put2).arg(jambs).arg(leafSides).arg(springs).arg(bolts).arg(awnings)
                  .arg(saved).arg(gone));
      }
      {
        // composite drawn along a line (L in plan, 3000 high): 5 x 2 panels with 10 mm joints, 25 mm flanges to the back,
        // a steel grid behind the joints / ends / the fold; then cut around a column crossing the face (10 mm clear)
        Model pm;
        Feature f;
        f.type = FT::Panel;
        f.S["kind"] = "acp";
        f.S["sec"] = Build::panelSectionText({{0, 0}, {3000, 0}, {3000, 2000}});
        f.P["t"] = 4;
        f.P["tside"] = -1;  // the back to the right of the line: +y side of the first run is the front... behind is -y
        f.P["len"] = 3000;
        f.P["dir"] = 1;
        f.P["pw"] = 1200;
        f.P["ph"] = 2400;
        f.P["jw"] = 10;
        f.P["fe"] = 25;
        f.P["frame"] = 1;
        f.S["fsec"] = "BOX 38x38x1.6";
        f.id = pm.newId();
        f.body = pm.addBody("acp", "acp_silver");
        f.body2 = pm.addBody("frame", "steel_primer");
        pm.feats.push_back(f);
        Feature col;
        col.type = FT::Member;
        col.S["sec"] = "RECT 300x300";
        col.S["kind"] = "column";
        col.S["group"] = "rc";
        col.p3 = {gp_Pnt(1500, -100, 0), gp_Pnt(1500, -100, 3500)};
        col.id = pm.newId();
        col.body = pm.addBody("col", "concrete");
        pm.feats.push_back(col);
        pm.rebuild();
        const QVector<Build::SecPiece> pcs = Build::sectionPieces(pm.feats[0]);
        const QVector<Build::Flat> fl0 = Build::flatPieces(pm.feats[0], &pm);
        QString spec;
        const QVector<Build::FrameBar> bars = Build::acpFrameBars(pm.feats[0], &spec);
        int ups = 0, rails = 0, listed = 0;
        for (const Build::FrameBar& b : bars) ++(b.vertical ? ups : rails);
        for (const Alu::Piece& p : Alu::pieces(pm))
          if (p.sec.startsWith("โครงเหล็กคอมโพสิต")) listed += p.qty;
        GProp_GProps g0;
        BRepGProp::VolumeProperties(pm.shape[f.body], g0);
        const bool frameShape = pm.shape.contains(f.body2) && !pm.shape[f.body2].IsNull();
        Feature ca;
        ca.type = FT::Boolean;
        ca.S["op"] = "subtract";
        ca.P["keep"] = 1;
        ca.P["gap"] = 10;
        ca.body = f.body;
        ca.src = col.body;
        ca.id = pm.newId();
        pm.feats.push_back(ca);
        pm.rebuild();
        GProp_GProps g1;
        BRepGProp::VolumeProperties(pm.shape[f.body], g1);
        const QVector<Build::Flat> fl1 = Build::flatPieces(pm.feats[0], &pm);
        double holeW = 0;
        int holes = 0;
        for (const Build::Flat& x : fl1) holes += x.holes.size();
        if (fl1.size() > 1 && !fl1[1].holes.isEmpty()) {
          QPolygonF hp;
          for (const QPointF& q : fl1[1].holes[0]) hp << q;
          holeW = hp.boundingRect().width();
        }
        check(pcs.size() == 10 && fl0.size() == 10 && std::abs(fl0[0].box.width() - 1017) < 0.6 && std::abs(fl0[0].box.height() - 1545) < 0.6 &&
                  ups == 6 && rails == 15 && listed == 21 && frameShape && pm.shape.contains(col.body) && g1.Mass() < g0.Mass() - 1000 &&
                  holes == 2 && std::abs(holeW - 320) < 1 && pm.feats[0].err.isEmpty() && pm.feats[2].err.isEmpty(),
              QString("composite along a line: %1 panels, flat %2 x %3 · frame %4 uprights %5 rails, cut list %6 · cut around column: "
                      "volume %7 -> %8 cm3, holes in flats %9, hole %10 wide %11")
                  .arg(pcs.size()).arg(fl0.isEmpty() ? 0 : fl0[0].box.width()).arg(fl0.isEmpty() ? 0 : fl0[0].box.height()).arg(ups).arg(rails)
                  .arg(listed).arg(g0.Mass() / 1000, 0, 'f', 0).arg(g1.Mass() / 1000, 0, 'f', 0).arg(holes).arg(holeW).arg(pm.feats[2].err + pm.feats[1].err));
      }
      {
        // a steel arm from a point on the frame square into a wall face at y = -1000: the angle on the wall beside the arm,
        // 2 anchor holes on the wall leg, 1 bolt through the arm; listed to cut with its holes, anchors and bolts counted
        Model am;
        Feature f;
        f.type = FT::Member;
        f.S["group"] = "steel";
        f.S["kind"] = "arm";
        f.S["sec"] = "BOX 50x50x2.3";
        f.p3 = {gp_Pnt(1000, -500, 1500), gp_Pnt(1000, -990, 1500)};
        f.P["gap"] = 10;
        f.P["a"] = 75, f.P["b"] = 75, f.P["t"] = 6, f.P["h"] = 100;
        f.P["na"] = 2, f.P["da"] = 12, f.P["pa"] = 60, f.P["nb"] = 1, f.P["db"] = 12, f.P["pb"] = 50;
        f.id = am.newId();
        f.body = am.addBody("arm", "steel_white");
        f.body2 = am.addBody("angle", "steel_galv");
        f.body3 = am.addBody("bolts", "steel_galv");
        am.feats.push_back(f);
        am.rebuild();
        Bnd_Box bb;
        if (am.shape.contains(f.body2) && !am.shape[f.body2].IsNull()) BRepBndLib::Add(am.shape[f.body2], bb);
        double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
        if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
        const bool placed = !bb.IsVoid() && std::abs(x0 - 1025) < 1.5 && std::abs(x1 - 1100) < 1.5 && std::abs(y0 + 1000) < 1.5 && std::abs(y1 + 925) < 1.5 &&
                            std::abs(z0 - 1450) < 1.5 && std::abs(z1 - 1550) < 1.5;
        int holes = 0, armLen = 0, anchors = 0, bolts = 0;
        for (const Alu::Piece& p : Alu::pieces(am)) {
          if (p.sec.startsWith("ฉากยึดขาเหล็ก")) holes += p.holes.size();
          else if (p.spec.startsWith("BOX 50")) armLen = int(std::lround(p.len));
        }
        for (const Alu::HwRow& r : Alu::hardware(am)) {
          if (r.item.startsWith("พุกเหล็ก / พุกเคมี ยึดฉากขาเหล็ก")) anchors += int(r.qty);
          if (r.item.startsWith("น็อต + แหวน ยึดฉากกับขาเหล็ก")) bolts += int(r.qty);
        }
        const bool parts3 = am.shape.contains(f.body3) && !am.shape[f.body3].IsNull();
        check(placed && holes == 3 && armLen == 490 && anchors == 2 && bolts == 1 && parts3 && am.feats[0].err.isEmpty(),
              QString("steel arm to the wall: angle box x %1..%2 y %3..%4 z %5..%6, holes %7, arm %8 mm, anchors %9, bolts %10, bolts made %11 %12")
                  .arg(x0, 0, 'f', 1).arg(x1, 0, 'f', 1).arg(y0, 0, 'f', 1).arg(y1, 0, 'f', 1).arg(z0, 0, 'f', 1).arg(z1, 0, 'f', 1)
                  .arg(holes).arg(armLen).arg(anchors).arg(bolts).arg(parts3).arg(am.feats[0].err));
      }
      {
        // the user's own mullion / transom drawn with the nose on the back: turned so the nose faces the glass, no nose
        // added, the transom's body cut back to the mullion's side and its nose run on to the mullion's nose
        Model nm;
        auto loop = [](const QVector<QPointF>& p) {
          SkShape s;
          s.t = "path";
          for (int i = 0; i < p.size(); ++i) {
            Seg g;
            g.t = 'L';
            g.a[0] = p[i].x(), g.a[1] = p[i].y(), g.a[2] = p[(i + 1) % p.size()].x(), g.a[3] = p[(i + 1) % p.size()].y();
            s.segs.push_back(g);
          }
          return s;
        };
        auto nosed = [&](const QString& name, double w, double d) {
          ProfileDef pd;
          pd.name = name;
          pd.loops = {loop({{-w / 2, 0}, {w / 2, 0}, {w / 2, d}, {10, d}, {10, d + 25}, {-10, d + 25}, {-10, d}, {-w / 2, d}}),
                      loop({{-w / 2 + 3, 3}, {w / 2 - 3, 3}, {w / 2 - 3, d - 3}, {-w / 2 + 3, d - 3}})};
          nm.profiles.push_back(pd);
        };
        nosed("NOSEMUL", 65, 150);
        nosed("NOSETR", 65, 100);
        Feature f;
        f.type = FT::Curtain;
        f.pts = {{0, 0}, {3000, 0}};
        f.h = 3500;
        f.P["sp"] = 1500;
        f.P["br"] = 0;
        f.P["glass"] = 0;
        f.S["m"] = "USER:NOSEMUL";
        f.S["t"] = "USER:NOSETR";
        f.body = nm.addBody("cw", "alu_white");
        f.body2 = nm.addBody("cw glass", "glass_clear");
        f.body3 = nm.addBody("cw br", "steel");
        const Build::CwLayout L = Build::curtainLayout(f, nm);
        f.id = nm.newId();
        nm.feats.push_back(f);
        nm.rebuild();
        Bnd_Box bb;
        if (nm.shape.contains(f.body)) BRepBndLib::Add(nm.shape[f.body], bb);
        double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
        if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
        double trLen = 0;
        bool notchNote = false;
        for (const Alu::Piece& p : Alu::pieces(nm))
          if (p.sec.contains("NOSETR")) {
            trLen = p.len;
            notchNote = p.sec.contains("บากจมูก");
          }
        Model plain;
        const Build::CwLayout L0 = Build::curtainLayout(cwF(plain, 0, 0), plain);
        check(std::abs(L.noseM - 25) < 0.01 && L.turnM && std::abs(L.gb - 20) < 0.01 && std::abs(L.dM - 150) < 0.01 && std::abs(L.noseT - 25) < 0.01 &&
                  L.turnT && std::abs((y1 - y0) - 175) < 0.5 && std::abs(trLen - 1480) < 0.6 && notchNote && L0.noseM == 0 && L0.nose > 0 &&
                  nm.feats[0].err.isEmpty(),
              QString("profile's own nose: mullion nose %1 turned %2 width %3 depth %4, transom nose %5 turned %6, frame depth %7, transom cut %8 "
                      "notched %9, box mullion nose added %10 %11")
                  .arg(L.noseM).arg(L.turnM).arg(L.gb).arg(L.dM).arg(L.noseT).arg(L.turnT).arg(y1 - y0, 0, 'f', 2).arg(trLen, 0, 'f', 1).arg(notchNote)
                  .arg(L0.nose).arg(nm.feats[0].err));
      }
      {
        // a transom drawn on its side (its nose pointing sideways) with a longer nose than the mullion's: turned a
        // quarter so the nose faces the glass, then moved back so its nose tip (glass face) is on the mullion's; by hand
        // the whole wall's transoms move in / out and one transom more
        Model nm;
        auto loop = [](const QVector<QPointF>& p) {
          SkShape s;
          s.t = "path";
          for (int i = 0; i < p.size(); ++i) {
            Seg g;
            g.t = 'L';
            g.a[0] = p[i].x(), g.a[1] = p[i].y(), g.a[2] = p[(i + 1) % p.size()].x(), g.a[3] = p[(i + 1) % p.size()].y();
            s.segs.push_back(g);
          }
          return s;
        };
        ProfileDef mul;
        mul.name = "NOSEMUL";
        mul.loops = {loop({{-32.5, 0}, {32.5, 0}, {32.5, 150}, {10, 150}, {10, 175}, {-10, 175}, {-10, 150}, {-32.5, 150}}),
                     loop({{-29.5, 3}, {29.5, 3}, {29.5, 147}, {-29.5, 147}})};
        nm.profiles.push_back(mul);
        ProfileDef side;  // lying: body 100 across, 65 high, a 30 long nose 20 wide out of its left side
        side.name = "SIDETR";
        side.loops = {loop({{0, -32.5}, {100, -32.5}, {100, 32.5}, {0, 32.5}, {0, 10}, {-30, 10}, {-30, -10}, {0, -10}}),
                      loop({{3, -29.5}, {97, -29.5}, {97, 29.5}, {3, 29.5}})};
        nm.profiles.push_back(side);
        Feature f;
        f.type = FT::Curtain;
        f.pts = {{0, 0}, {3000, 0}};
        f.h = 3500;
        f.P["sp"] = 1500;
        f.P["br"] = 0;
        f.P["glass"] = 0;
        f.S["m"] = "USER:NOSEMUL";
        f.S["t"] = "USER:SIDETR";
        f.body = nm.addBody("cw", "alu_white");
        f.body2 = nm.addBody("cw glass", "glass_clear");
        f.body3 = nm.addBody("cw br", "steel");
        f.id = nm.newId();
        nm.feats.push_back(f);
        // the frame's depth across the wall (y), its front and back
        auto across = [&](double& y0, double& y1) {
          nm.rebuild();
          Bnd_Box bb;
          if (nm.shape.contains(f.body)) BRepBndLib::Add(nm.shape[f.body], bb);
          double x0, z0, x1, z1;
          y0 = y1 = 0;
          if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
          return nm.feats[0].err;
        };
        const Build::CwLayout L = Build::curtainLayout(nm.feats[0], nm);
        double a0, a1, b0, b1, c0, c1;
        const QString e1 = across(a0, a1);
        nm.feats[0].P["talign"] = 0;
        const QString e2 = across(b0, b1);
        nm.feats[0].P["talign"] = 1;
        nm.feats[0].P["toff"] = 60;
        Build::CwTrOpt out;
        out.off = -100;
        Build::curtainSetTransom(nm.feats[0], 0, 1, 1200, 1200, QString(), out);
        const Build::CwLayout L2 = Build::curtainLayout(nm.feats[0], nm);
        const QString e3 = across(c0, c1);
        double offRead = 0;
        for (const Build::CwLayout::TrChange& ch : L2.changes) offRead = ch.opt.off;
        // auto: 175 deep (mullion 150 + nose 25, the transom's tip on the mullion's); as drawn: its 30 nose 5 past
        // it (180); moved in 60 (back 5 + 60 + 100 = 165 behind the line) and one transom out 100 more (tip at -65)
        check(L.quarterT != 0 && std::abs(L.noseT - 30) < 0.01 && std::abs(L.dT - 100) < 0.01 && std::abs(L.dyT - 5) < 0.01 &&
                  std::abs((a1 - a0) - 175) < 0.5 && std::abs((b1 - b0) - 180) < 0.5 && std::abs((c1 - c0) - 230) < 0.5 &&
                  std::abs(L2.dyT - 65) < 0.01 && std::abs(offRead + 100) < 0.01 && e1.isEmpty() && e2.isEmpty() && e3.isEmpty(),
              QString("transom finds the glass, then in / out: turned %1 quarter, nose %2 depth %3, moved in %4 · frame depth auto %5, "
                      "as drawn %6, wall +60 and one -100 %7 (wall %8, one %9) %10 %11 %12")
                  .arg(L.quarterT).arg(L.noseT).arg(L.dT).arg(L.dyT).arg(a1 - a0, 0, 'f', 1).arg(b1 - b0, 0, 'f', 1).arg(c1 - c0, 0, 'f', 1)
                  .arg(L2.dyT).arg(offRead).arg(e1, e2, e3));
      }
      {
        // the bottom / top transoms notched on their bottom face at each end (11 from the front, 16 from the back, 90
        // long, through the face's wall): what is cut out in 3D, the notches on their pieces; then routed full length
        Model nm;
        Feature f;
        f.type = FT::Curtain;
        f.pts = {{0, 0}, {3000, 0}};
        f.h = 3500;
        f.P["sp"] = 1500;
        f.P["br"] = 0;
        f.P["glass"] = 0;
        f.S["m"] = "MUL 65x150x2.5";
        f.S["t"] = "TR 64x133x2.5";
        f.body = nm.addBody("cw", "alu_white");
        f.body2 = nm.addBody("cw glass", "glass_clear");
        f.body3 = nm.addBody("cw br", "steel");
        f.id = nm.newId();
        nm.feats.push_back(f);
        auto vol = [&] {
          nm.rebuild();
          GProp_GProps g;
          if (nm.shape.contains(f.body)) BRepGProp::VolumeProperties(nm.shape[f.body], g);
          return g.Mass();
        };
        const double v0 = vol();
        nm.feats[0].P["en"] = 1;
        const double v1 = vol();
        int notched = 0, holes = 0;
        double nw = 0, nl = 0, nd = 0;
        QString label;
        for (const Alu::Piece& p : Alu::pieces(nm)) {
          int k = 0;
          for (const Alu::Hole& h : p.holes)
            if (h.dia <= 0 && h.deep > 0) ++k, nw = h.h, nl = h.w, nd = h.deep;
          if (k && label.isEmpty()) {
            // its fab sheet, to look at
            FabSheet::Info qi;
            qi.job = "ผนังทดสอบ บากทรานซัม";
            QImage im(2380, 1683, QImage::Format_RGB32);
            im.fill(Qt::white);
            QPainter g(&im);
            FabSheet::paint(g, FabSheet::pieceSheet(p, nm, qi), QRectF(0, 0, im.width(), im.height()));
            g.end();
            im.save(outDir + "/fab_transom_notch.png");
          }
          if (k) notched += p.qty, holes += k * p.qty, label = p.sec;
        }
        nm.feats[0].P["enp"] = 1;
        const double v2 = vol();
        const Build::CwLayout L = Build::curtainLayout(nm.feats[0], nm);
        const double span = 1500 - L.wM, ends = 4 * 2 * 90 * 106 * 2.5, full = 4 * span * 106 * 2.5;
        check(std::abs((v0 - v1) - ends) < 0.03 * ends && std::abs((v0 - v2) - full) < 0.03 * full && notched == 4 && holes == 8 && std::abs(nw - 106) < 0.5 &&
                  std::abs(nl - 90) < 0.5 && std::abs(nd - 3) < 0.05 && nm.feats[0].err.isEmpty(),
              QString("bottom / top transoms notched: ends cut %1 cm³ (expect %2), full length %3 (expect %4) · %5 pieces, %6 notches %7 × %8 deep %9 · %10 %11")
                  .arg((v0 - v1) / 1000, 0, 'f', 1).arg(ends / 1000, 0, 'f', 1).arg((v0 - v2) / 1000, 0, 'f', 1).arg(full / 1000, 0, 'f', 1).arg(notched).arg(holes)
                  .arg(nl).arg(nw).arg(nd).arg(label, nm.feats[0].err));
      }
      {
        // moving parts moves their own placement (no move step): a transom is found where the wall is now; a copy is
        // a part of its own: the steps that made it repeated, changed on its own
        Model mv;
        Feature f = cwF(mv, 0, 0);
        f.id = mv.newId();
        mv.feats.push_back(f);
        Feature w;
        w.type = FT::Wall;
        w.pts = {{0, 5000}, {4000, 5000}};
        w.th = 200;
        w.h = 2800;
        w.body = mv.addBody("wall", "plaster");
        w.id = mv.newId();
        mv.feats.push_back(w);
        Feature ho;
        ho.type = FT::Hole;
        ho.body = w.body;
        ho.pl.o = gp_Pnt(2000, 4900, 1400);
        ho.pl.n = gp_Dir(0, -1, 0);
        ho.pl.x = gp_Dir(1, 0, 0);
        ho.dia = 300;
        ho.depth = 0;
        ho.id = mv.newId();
        mv.feats.push_back(ho);
        mv.rebuild();
        auto volM = [&](int id) {
          GProp_GProps g;
          if (mv.shape.contains(id)) BRepGProp::VolumeProperties(mv.shape[id], g);
          return std::abs(g.Mass());
        };
        auto mid = [&](int id) {
          Bnd_Box b;
          if (mv.shape.contains(id)) BRepBndLib::Add(mv.shape[id], b);
          double a0, a1, a2, b0, b1, b2;
          if (b.IsVoid()) return gp_Pnt();
          b.Get(a0, a1, a2, b0, b1, b2);
          return gp_Pnt((a0 + b0) / 2, (a1 + b1) / 2, (a2 + b2) / 2);
        };
        const double vF = volM(f.body), vW = volM(w.body);
        const gp_Pnt cF = mid(f.body), cW = mid(w.body);
        gp_Trsf rot, mov;
        rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), M_PI / 2);
        mov.SetTranslation(gp_Vec(10000, 2000, 0));
        const gp_Trsf T = mov * rot;
        const QVector<int> set = mv.stepSet(f.body);
        gp_Trsf mir;
        mir.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)));
        QString why;
        const bool mirNo = !mv.movePlacement(set, mir, &why, false);
        const bool partNo = !mv.movePlacement({f.body}, T, nullptr, false);  // the glass and brackets stay: not alone
        const gp_Pnt p(750, 0, 1200);
        double s0 = 0, z0 = 0, s1 = -1, z1 = -1;
        Build::curtainPoint(f, p, s0, z0);
        QString w1, w2;
        const bool moved = mv.movePlacement(set, T, &w1) && mv.movePlacement({w.body}, T, &w2);
        if (!moved) why = QString("set %1: %2 / %3").arg(set.size()).arg(w1, w2);
        mv.rebuild();
        int moveSteps = 0;
        for (const Feature& g : mv.feats) moveSteps += g.type == FT::Move;
        Build::curtainPoint(*mv.feat(f.id), p.Transformed(T), s1, z1);
        int sd = -1, bay = -1;
        Build::CwCut cut;
        const bool pick = Build::curtainTransomAt(*mv.feat(f.id), mv, s1, z1, sd, bay, cut);
        const bool same = std::abs(volM(f.body) - vF) < 1 && std::abs(volM(w.body) - vW) < 1 && mid(f.body).Distance(cF.Transformed(T)) < 0.01 &&
                          mid(w.body).Distance(cW.Transformed(T)) < 0.01;
        // copy the wall (with its hole) and the curtain wall set
        auto copyOf = [&](int src, const gp_Vec& d) {
          Feature c;
          c.type = FT::Copy;
          c.src = src;
          c.body = mv.addBody("copy", "plaster");
          c.trsf.SetTranslation(d);
          c.id = mv.newId();
          mv.feats.push_back(c);
          return c;
        };
        const Feature cw = copyOf(w.body, gp_Vec(0, 3000, 0));
        const bool own1 = mv.unlinkCopies({cw.id});
        QVector<int> cids, cbodies;
        for (int b : set) {
          const Feature c = copyOf(b, gp_Vec(0, -8000, 0));
          cids.push_back(c.id);
          cbodies.push_back(c.body);
        }
        const bool own2 = mv.unlinkCopies(cids);
        mv.rebuild();
        int walls = 0, holes = 0, curtains = 0, copies = 0;
        for (const Feature& g : mv.feats) {
          walls += g.type == FT::Wall;
          holes += g.type == FT::Hole;
          curtains += g.type == FT::Curtain;
          copies += g.type == FT::Copy;
        }
        const double vC = volM(cw.body), vCF = volM(cbodies[0]);
        for (Feature& g : mv.feats)
          if (g.type == FT::Wall && g.body == cw.body) g.h = 2000;
        mv.rebuild();
        const bool alone = volM(cw.body) < vC - 1e6 && std::abs(volM(w.body) - vW) < 1;
        check(mirNo && partNo && moved && moveSteps == 0 && std::abs(s0 - s1) < 1e-6 && std::abs(z0 - z1) < 1e-6 && pick && same && own1 && own2 &&
                  walls == 2 && holes == 2 && curtains == 2 && copies == 0 && std::abs(vC - vW) < 1 && std::abs(vCF - vF) < 1 && alone,
              QString("move / copy as parts of their own: mirror refused %1, part of a set refused %2, moved %3, move steps %4, "
                      "point s %5→%6 z %7→%8, transom found %9, volumes and places %10, copies own %11 %12, walls %13 holes %14 curtains %15 "
                      "copy steps %16, copy changed alone %17 (%18)")
                  .arg(mirNo).arg(partNo).arg(moved).arg(moveSteps).arg(s0).arg(s1).arg(z0).arg(z1).arg(pick).arg(same).arg(own1).arg(own2)
                  .arg(walls).arg(holes).arg(curtains).arg(copies).arg(alone).arg(why));
      }
      {
        // an awning in the bottom cell of bay 1 (its outer frame replacing both transoms), a casement above it shown open
        Model vm;
        Feature f = cwF(vm, 0, 0);
        int sd = -1, bay = -1;
        Build::CwCut bot, top;
        const bool cell = Build::curtainCellAt(f, vm, 700, 600, sd, bay, bot, top) && sd == 0 && bay == 0;
        const int panes0 = Build::curtainLayout(f, vm).panes().size();
        Build::CwLayout::Vent v;
        v.side = sd, v.bay = bay, v.z = bot.org, v.kind = 1, v.rep = 3;
        v.fs = v.ft = v.fb = "ALU 44.5x101.6x1.6";
        v.ss = v.st = v.sb = "ALU 38.1x76.2x1.5";
        Build::curtainSetVent(f, v);
        Build::CwCut b2, t2;
        Build::curtainCellAt(f, vm, 700, 2000, sd, bay, b2, t2);
        Build::CwLayout::Vent w = v;
        w.z = b2.org, w.kind = 2, w.rep = 0, w.open = 30;
        Build::curtainSetVent(f, w);
        const Build::CwLayout L = Build::curtainLayout(f, vm);
        const QVector<Build::CwLayout::VentGeo> vg = L.ventGeos();
        int byVent = 0;
        for (const Build::CwCut& q : L.cuts(0, 0)) byVent += q.byVent;
        const bool sizes = vg.size() == 2 && vg[0].why.isEmpty() && std::abs((vg[0].zt - vg[0].zb) - (top.zL - bot.zL + 44.5)) < 0.01 &&
                           std::abs(vg[0].m1 - vg[0].m0 - (1500 - 65)) < 0.01;
        f.id = vm.newId();
        vm.feats.push_back(f);
        vm.rebuild();
        int vp = 0, sideLen = 0;
        for (const Alu::Piece& p : Alu::pieces(vm))
          if (p.sec.contains("บานกระทุ้ง") || p.sec.contains("บานเปิด")) {
            vp += p.qty;
            if (p.sec.contains("บานกระทุ้ง กรอบนอกข้าง") && std::abs(p.len - (vg.isEmpty() ? 0 : vg[0].zt - vg[0].zb)) < 0.6) sideLen = p.qty;
          }
        int stays = 0;
        for (const Alu::HwRow& r : Alu::hardware(vm))
          if (r.item.contains("แขนค้ำบานกระทุ้ง") || r.item.contains("บานพับบานเปิด")) stays += r.qty;
        check(cell && sizes && L.panes().size() == panes0 - 2 && byVent == 2 && vp == 16 && sideLen == 2 && stays == 2 && vm.feats[0].err.isEmpty() &&
                  count(vm, f.body2) == panes0,
              QString("windows in cells: cell %1, sizes %2, panes %3→%4, transoms replaced %5, pieces %6, stays/hinges %7, glass solids %8")
                  .arg(cell).arg(sizes).arg(panes0).arg(L.panes().size()).arg(byVent).arg(vp).arg(stays).arg(count(vm, f.body2)));
        // the casement up to the head made 1000 high: a transom of its own above it in this bay, fixed glass over it
        Feature h = f;
        double line[4];
        QString what;
        const bool added = Build::curtainEdit(h, vm, 1, 750, 1200 + 32.5 + 1000 + 32.5, 0, true, 0, line, &what);
        const Build::CwLayout L2 = Build::curtainLayout(h, vm);
        double hgt = 0;
        for (const Build::CwLayout::VentGeo& g : L2.ventGeos())
          if (g.v->kind == 2) hgt = g.zt - g.zb;
        check(added && std::abs(hgt - 1000) < 0.01 && L2.panes().size() == L.panes().size() + 1,
              QString("window made lower under the head: added %1, height %2, panes %3").arg(added).arg(hgt).arg(L2.panes().size()));
      }
      {
        // reinforcement steel: in a curtain wall mullion, in a transom, in an aluminium profile; all inside the chamber
        Model rm;
        Feature cw = cwF(rm, 0, 0);
        cw.id = rm.newId();
        rm.feats.push_back(cw);
        Build::ReinfOpt o;
        Feature rM, rT, rA;
        QString why;
        const bool okM = Build::curtainReinf(cw, rm, 1500, 1000, o, rM, &why);
        const bool okT = Build::curtainReinf(cw, rm, 2200, 1230, o, rT, &why);
        Feature al;
        al.type = FT::Member;
        al.S["group"] = "alu";
        al.S["sec"] = "ALU 50x100x2";
        al.p3 = {gp_Pnt(5000, 0, 0), gp_Pnt(5000, 0, 2400)};
        al.body = rm.addBody("alu", "alu_white");
        al.id = rm.newId();
        rm.feats.push_back(al);
        rm.rebuild();
        const bool okA = Alu::memberReinf(rm, al.body, o, rA, &why);
        double room[4] = {0, 0, 0, 0}, roomT[4] = {0, 0, 0, 0};
        const bool fitM = okM && Build::reinfFit(rM, rm, room), fitT = okT && Build::reinfFit(rT, rm, roomT);
        rM.P["len"] = 1200;
        rM.P["a0"] = 500;
        Build::reinfPlace(rM);
        const double lenM = rM.p3.size() == 2 ? rM.p3[0].Distance(rM.p3[1]) : 0;
        int bodies[3] = {0, 0, 0};
        Feature* rs[3] = {&rM, &rT, &rA};
        for (int i = 0; i < 3; ++i) {
          rs[i]->body = bodies[i] = rm.addBody("reinf", "steel_galv");
          rs[i]->id = rm.newId();
          rm.feats.push_back(*rs[i]);
        }
        rm.rebuild();
        // inside: the steel does not touch the aluminium
        auto clash = [&](int a, int b) {
          if (!rm.shape.contains(a) || !rm.shape.contains(b) || rm.shape[a].IsNull()) return -1.0;
          GProp_GProps g;
          BRepGProp::VolumeProperties(BRepAlgoAPI_Common(rm.shape[a], rm.shape[b]).Shape(), g);
          return g.Mass();
        };
        const double cM = clash(bodies[0], cw.body), cT = clash(bodies[1], cw.body), cA = clash(bodies[2], al.body);
        int steel = 0;
        for (const Alu::Piece& p : Alu::pieces(rm))
          if (p.spec == rM.s("sec") || p.spec == rT.s("sec") || p.spec == rA.s("sec")) steel += p.qty;
        bool errs = false;
        for (const Feature& f : rm.feats) errs |= !f.err.isEmpty();
        // the wind check counts the steel: a reinforced mullion row bends less than the plain one (EI adds)
        {
          Model wm2 = rm;
          for (Feature& g : wm2.feats)
            if (g.s("kind") == "reinf" && g.s("at").startsWith("m:")) g.P["len"] = 3500, g.P["a0"] = 0, Build::reinfPlace(g);
          double dPlain = 0, dSteel = 0, eiSteel = 0, iAl = 0;
          for (const Alu::WindRow& w : Alu::windCheck(wm2, 1.0, 0, 110, 1200)) {
            if (!w.what.startsWith("มัลเลียน")) continue;
            if (w.steel.isEmpty()) dPlain = w.delta / w.trib;
            else dSteel = w.delta / w.trib, eiSteel = w.EI, iAl = w.I;
            if (!w.steel.isEmpty()) {
              Alu::SecProps sp = Alu::secProps(w.steel, wm2);
              const double want = 70000 * iAl + 200000 * sp.ixx;
              check(std::abs(eiSteel - want) < want * 1e-6 && w.sigmaS > 0, QString("wind: mullion + steel EI %1 (hand %2), steel stress %3").arg(eiSteel).arg(want).arg(w.sigmaS));
            }
          }
          check(dPlain > 0 && dSteel > 0 && dSteel < dPlain * 0.8, QString("wind: reinforced mullion bends less %1 < %2 per mm of glass").arg(dSteel).arg(dPlain));
        }
        check(okM && okT && okA && fitM && fitT && std::abs(lenM - 1200) < 0.01 && cM >= 0 && cM < 1 && cT >= 0 && cT < 1 && cA >= 0 && cA < 1 && steel == 3 && !errs,
              QString("reinforcement inside: mullion %1 (%2), transom %3 (%4), profile %5 (%6), clash %7 / %8 / %9, listed %10 %11")
                  .arg(okM).arg(rM.s("sec")).arg(okT).arg(rT.s("sec")).arg(okA).arg(rA.s("sec"))
                  .arg(cM, 0, 'f', 1).arg(cT, 0, 'f', 1).arg(cA, 0, 'f', 1).arg(steel).arg(why));
        // a standalone angle bracket: two slots on leg A, a round hole on leg B; in the cut list with its holes
        Model am;
        Feature ang;
        ang.type = FT::Part;
        ang.S["kind"] = "angle";
        ang.P["a"] = 100;
        ang.P["b"] = 80;
        ang.P["t"] = 8;
        ang.P["h"] = 150;
        ang.P["na"] = 2;
        ang.P["pa"] = 80;
        ang.P["sa"] = 20;
        ang.P["nb"] = 1;
        ang.body = am.addBody("angle", "steel_galv");
        ang.id = am.newId();
        am.feats.push_back(ang);
        am.rebuild();
        GProp_GProps ga;
        if (am.shape.contains(ang.body)) BRepGProp::VolumeProperties(am.shape[ang.body], ga);
        const double full = (100 * 8 + 72 * 8) * 150.0;
        const double slotV = 2 * (M_PI * 49 + 20 * 14) * 8 + M_PI * 49 * 8;
        int nh = 0, nslot = 0;
        QString spec;
        for (const Alu::Piece& p : Alu::pieces(am)) {
          spec = p.spec;
          nh += p.holes.size();
          for (const Alu::Hole& hh : p.holes) nslot += hh.slot > 0;
        }
        check(std::abs(ga.Mass() - (full - slotV)) < 5 && spec == "L 100x80x8" && nh == 3 && nslot == 2,
              QString("angle bracket: volume %1 (want %2), %3, holes %4, slots %5").arg(ga.Mass(), 0, 'f', 0).arg(full - slotV, 0, 'f', 0).arg(spec).arg(nh).arg(nslot));
        // a ball: whole Ø30, then two flat halves with two pin holes each; its weight in PLA at 80 % infill
        auto quick = [](const QMap<QString, double>& P, const QString& kind) {
          Model qm;
          Feature q;
          q.type = FT::Part;
          q.S["kind"] = kind;
          q.P = P;
          q.body = qm.addBody(kind, "abs_red");
          q.id = qm.newId();
          qm.feats.push_back(q);
          qm.rebuild();
          GProp_GProps g;
          int solids = 0;
          bool valid = false;
          if (qm.shape.contains(q.body) && !qm.shape[q.body].IsNull()) {
            BRepGProp::VolumeProperties(qm.shape[q.body], g);
            for (TopExp_Explorer e(qm.shape[q.body], TopAbs_SOLID); e.More(); e.Next()) ++solids;
            valid = BRepCheck_Analyzer(qm.shape[q.body]).IsValid();
          }
          return std::make_tuple(g.Mass(), solids, valid);
        };
        {
          const double sph = 4.0 / 3 * M_PI * 15 * 15 * 15, pinV = 2 * 2 * M_PI * 0.95 * 0.95 * 4;
          auto [v1, n1, ok1] = quick({{"d", 30}}, "ball");
          auto [v2, n2, ok2] = quick({{"d", 30}, {"halves", 1}, {"pins", 2}}, "ball");
          Feature bf;
          bf.P = {{"d", 30}, {"fil", 0}, {"noz", 1}, {"walls", 3}, {"infill", 80}};
          const Build::BallWeight bw = Build::ballWeight(bf);
          const double inf = bw.infillFor(15);
          check(std::abs(v1 - sph) < sph * 0.002 && n1 == 1 && ok1 && std::abs(v2 - (sph - pinV)) < sph * 0.003 && n2 == 2 && ok2 &&
                    std::abs(bw.solid - 17.53) < 0.05 && bw.grams > 14 && bw.grams < 15.5 && inf > 75 && inf < 88,
                QString("ball: whole %1 mm³ (want %2), halves %3 in %4 pieces, PLA 80% %5 g (solid %6 g), 15 g at %7% infill")
                    .arg(v1, 0, 'f', 0).arg(sph, 0, 'f', 0).arg(v2, 0, 'f', 0).arg(n2).arg(bw.grams, 0, 'f', 2).arg(bw.solid, 0, 'f', 2).arg(inf, 0, 'f', 0));
        }
        // grilles: every pattern makes one valid solid lighter than the plain plate
        for (int pat = 0; pat < 4; ++pat) {
          QElapsedTimer gt;
          gt.start();
          auto [v, n, ok] = quick({{"w", 200}, {"h", 80}, {"t", 5}, {"mt", 3}, {"fw", 8}, {"pat", pat}, {"hd", 4}}, "grille");
          const double plate = 200 * 80 * 3.0 + (200 * 80 - 184 * 64) * 2.0;  // roughly: mesh layer + raised frame
          check(ok && n == 1 && v > 0 && v < plate * 0.85 && v > 184 * 64 * 3.0 * 0.15,
                QString("grille pattern %1: volume %2 mm³ (plate %3), %4 solid(s), valid %5, %6 ms").arg(pat).arg(v, 0, 'f', 0).arg(plate, 0, 'f', 0).arg(n).arg(ok).arg(gt.elapsed()));
        }
      }
      {
        // ACP drawn by its section (a U, then a closed box), unrolled with its grooves; the runs edited later
        Model sm;
        Feature u;
        u.type = FT::Panel;
        u.S["kind"] = "acp";
        u.S["sec"] = "0,0; 0,100; 600,100; 600,0";
        u.P["t"] = 4;
        u.P["len"] = 2000;
        u.P["tside"] = -1;
        u.body = sm.addBody("acp u", "acp_silver");
        u.id = sm.newId();
        sm.feats.push_back(u);
        Feature bx = u;
        bx.S["sec"] = "0,0; 400,0; 400,400; 0,400";
        bx.P["closed"] = 1;
        bx.pl.o = gp_Pnt(2000, 0, 0);
        bx.body = sm.addBody("acp box", "acp_silver");
        bx.id = sm.newId();
        sm.feats.push_back(bx);
        Feature sh = u;
        sh.S["kind"] = "sheet";
        sh.P["t"] = 1.5;
        sh.pl.o = gp_Pnt(4000, 0, 0);
        sh.body = sm.addBody("sheet u", "alu_raw");
        sh.id = sm.newId();
        sm.feats.push_back(sh);
        sm.rebuild();
        auto vol = [&](int id) {
          GProp_GProps g;
          if (sm.shape.contains(id)) BRepGProp::VolumeProperties(sm.shape[id], g);
          return g.Mass();
        };
        const Build::Flat fu = Build::flatPattern(sm.feats[0]), fb = Build::flatPattern(sm.feats[1]), fs = Build::flatPattern(sm.feats[2]);
        QVector<double> L, T;
        Build::sectionRuns(Build::panelSection(sm.feats[0]), false, L, T);
        Feature ed = sm.feats[0];
        ed.S["sec"] = Build::panelSectionText(Build::sectionFromRuns(QPointF(0, 0), 90, {150, 600, 150}, T));
        const QVector<QPointF> np = Build::panelSection(ed);
        const bool edited = np.size() == 4 && std::abs(np[2].x() - 600) < 0.1 && std::abs(np[2].y() - 150) < 0.1 && std::abs(np[3].y()) < 0.1;
        bool errs = false;
        for (const Feature& f : sm.feats) errs |= !f.err.isEmpty();
        const double vu = vol(u.body), vb = vol(bx.body);
        check(!errs && std::abs(vu - 800 * 4 * 2000) < 800 * 4 * 2000 * 0.02 && vb > 1600 * 4 * 2000 * 0.97 && vb < 1600 * 4 * 2000 * 1.03 &&
                  std::abs(fu.box.width() - 800) < 0.5 && fu.bends.size() == 2 && std::abs(fb.box.width() - 1600) < 0.5 && fb.bends.size() == 3 &&
                  fs.box.width() < 800 - 2 && fs.bends.size() == 2 && L.size() == 3 && T.size() == 2 && std::abs(T[0] + 90) < 0.01 && edited,
              QString("ACP by section: U %1 mm³ flat %2 (%3 grooves), box %4 mm³ flat %5 (%6), sheet flat %7, turns %8 %9, edited %10")
                  .arg(vu, 0, 'f', 0).arg(fu.box.width()).arg(fu.bends.size()).arg(vb, 0, 'f', 0).arg(fb.box.width()).arg(fb.bends.size())
                  .arg(fs.box.width()).arg(T.value(0)).arg(T.value(1)).arg(edited));
        // a sheet in a frame from four corners clicked (in any order), 2 mm all round, facing the viewer
        Plane3 pp;
        double W = 0, H = 0;
        const QVector<gp_Pnt> corners{gp_Pnt(1000, 0, 500), gp_Pnt(1000, 0, 2500), gp_Pnt(2200, 0, 2500), gp_Pnt(2200, 0, 500)};
        const bool fit = Build::panelInFrame(corners, gp_Dir(0, 1, 0), gp_Dir(0, 1, 0), 2, 0, pp, W, H);
        check(fit && std::abs(W - 1196) < 0.01 && std::abs(H - 1996) < 0.01 && pp.n.Y() < -0.99 && pp.o.Distance(gp_Pnt(1002, 0, 502)) < 0.01,
              QString("sheet in frame: %1 x %2 at %3,%4,%5 facing %6").arg(W).arg(H).arg(pp.o.X()).arg(pp.o.Y()).arg(pp.o.Z()).arg(pp.n.Y()));
        {
          // the same opening by a point anywhere on each face round it (any order, faces' normals either way),
          // seen from outside (looking into the building at +y): the sheet faces out, fills between the faces
          const QVector<gp_Pnt> fp{gp_Pnt(1000, 30, 1500), gp_Pnt(1300, 20, 2500), gp_Pnt(2200, 50, 900), gp_Pnt(1600, 40, 500)};
          const QVector<gp_Dir> fn{gp_Dir(1, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0), gp_Dir(0, 0, 1)};
          gp_Dir N, x, y;
          QVector<QPointF> cs;
          double cx = 0, cy = 0;
          const QString why = Build::openingFromFaces(fp, fn, gp_Dir(0, 1, 0), N, x, y, cs, cx, cy);
          QVector<gp_Pnt> c3;
          double x0 = 1e9, x1 = -1e9, z0 = 1e9, z1 = -1e9;
          for (const QPointF& c : cs) {
            const gp_Pnt P = fp[0].Translated(gp_Vec(x) * c.x() + gp_Vec(y) * c.y());
            c3.push_back(P.Translated(gp_Vec(0, -P.Y(), 0)));
            x0 = std::min(x0, P.X()), x1 = std::max(x1, P.X()), z0 = std::min(z0, P.Z()), z1 = std::max(z1, P.Z());
          }
          Plane3 fq;
          double fw = 0, fh = 0;
          const bool ok4 = why.isEmpty() && Build::panelInFrame(c3, N, gp_Dir(0, 1, 0), 2, 0, fq, fw, fh);
          // a face clicked twice on the same side cannot close an opening
          QVector<gp_Pnt> bad = fp;
          QVector<gp_Dir> badn = fn;
          bad[2] = gp_Pnt(1000, 30, 1800), badn[2] = gp_Dir(1, 0, 0);
          gp_Dir N2, x2, y2;
          const QString why2 = Build::openingFromFaces(bad, badn, gp_Dir(0, 1, 0), N2, x2, y2, cs, cx, cy);
          check(ok4 && N.Y() < -0.99 && std::abs(x0 - 1000) < 0.01 && std::abs(x1 - 2200) < 0.01 && std::abs(z0 - 500) < 0.01 &&
                    std::abs(z1 - 2500) < 0.01 && std::abs(fw - 1196) < 0.01 && std::abs(fh - 1996) < 0.01 && !why2.isEmpty(),
                QString("sheet by the 4 faces round an opening: x %1..%2 z %3..%4, sheet %5 x %6, facing %7; same face twice refused: %8")
                    .arg(x0).arg(x1).arg(z0).arg(z1).arg(fw).arg(fh).arg(N.Y()).arg(!why2.isEmpty()));
        }
      }
      {
        // bays: equal, or full bays of the spacing with the rest at both ends / the first / the last; a side of its own
        auto same = [](const QVector<double>& a, const QVector<double>& b) {
          if (a.size() != b.size()) return false;
          for (int i = 0; i < a.size(); ++i)
            if (std::abs(a[i] - b[i]) > 0.01) return false;
          return true;
        };
        const bool both = same(Build::bayWidths(7400, 1500, 0, 1), {1450, 1500, 1500, 1500, 1450});
        const bool left = same(Build::bayWidths(7400, 1500, 0, 2), {1400, 1500, 1500, 1500, 1500});
        const bool right = same(Build::bayWidths(6100, 1500, 0, 3), {1500, 1500, 1500, 1600});  // a sliver goes with a full bay
        const bool eq = same(Build::bayWidths(6000, 1400, 0, 0), {1200, 1200, 1200, 1200, 1200});
        const bool set = same(Build::bayWidths(7400, 1500, 4, 2), {2900, 1500, 1500, 1500});
        // a set end bay: vary right, the left bay 1000, the rest 1190 with the rest in the last bay; and both ends set
        const bool fixL = same(Build::bayWidths(6200, 1190, 0, 3, 0, 1000), {1000, 1190, 1190, 1190, 1190, 440});
        const bool fixLR = same(Build::bayWidths(6000, 1190, 0, 1, 800, 1000), {1000, 910, 1190, 1190, 910, 800});
        Model bm;
        Feature f = cwF(bm, 2, 0);
        f.P["lay"] = 3;
        f.P["sp.1"] = 1100;
        f.P["lay.1"] = 1;
        const Build::CwLayout L = Build::curtainLayout(f, bm);
        const bool sides = L.sides.size() == 2 && L.sides[0].pos.size() == 3 && L.sides[1].pos.size() == 4 &&
                           std::abs(L.sides[1].pos[1] - 950) < 0.01 && std::abs(L.sides[1].pos[2] - 2050) < 0.01;
        QStringList got;
        for (double x : Build::bayWidths(6000, 1190, 0, 1, 800, 1000)) got << QString::number(x);
        check(both && left && right && eq && set && sides && fixL && fixLR,
              QString("bays: both ends %1, first %2, last %3, equal %4, set number %5, a side of its own %6 (%7 bays), set left bay %8, "
                      "both end bays set %9 (%10)")
                  .arg(both).arg(left).arg(right).arg(eq).arg(set).arg(sides).arg(L.sides.value(1).pos.size() - 1).arg(fixL).arg(fixLR)
                  .arg(got.join(" ")));
      }
      {
        // four-sided: transoms cut to the nose and notched to meet the mullion's nose, bonded glass; stick cover: transoms
        // between the mullion sides, pressure plates and caps in the cut list and in the model, clear of the glass
        auto run = [&](int sty, double& notched, double& plain, int& plates, int& silicone, double& clash, int& solidsN) {
          Model sm;
          Feature f = cwF(sm, 0, 0);
          f.pts = {{0, 0}, {6000, 0}};
          f.P["sty"] = sty;
          f.id = sm.newId();
          sm.feats.push_back(f);
          sm.rebuild();
          notched = plain = 0, plates = silicone = 0;
          for (const Alu::Piece& p : Alu::pieces(sm)) {
            if (p.spec == "TR 65x100x2.2" && p.sec.contains("บากจมูก")) notched = std::max(notched, p.len);
            if (p.spec == "TR 65x100x2.2" && !p.sec.contains("บากจมูก")) plain = std::max(plain, p.len);
            if (p.sec.startsWith("เพรสเชอร์เพลท")) plates += p.qty;
          }
          for (const Alu::HwRow& r : Alu::hardware(sm))
            if (r.item.startsWith("ซิลิโคนโครงสร้าง")) ++silicone;
          GProp_GProps g;
          BRepGProp::VolumeProperties(BRepAlgoAPI_Common(sm.shape[f.body], sm.shape[f.body2]).Shape(), g);
          clash = g.Mass();
          if (qEnvironmentVariableIsSet("CW_DEBUG")) {
            TopTools_IndexedMapOfShape fs, gs;
            TopExp::MapShapes(sm.shape[f.body], TopAbs_SOLID, fs);
            TopExp::MapShapes(sm.shape[f.body2], TopAbs_SOLID, gs);
            for (int a = 1; a <= fs.Extent(); ++a)
              for (int b = 1; b <= gs.Extent(); ++b) {
                GProp_GProps q;
                BRepGProp::VolumeProperties(BRepAlgoAPI_Common(fs(a), gs(b)).Shape(), q);
                if (q.Mass() < 1) continue;
                Bnd_Box bx, by;
                BRepBndLib::Add(fs(a), bx);
                BRepBndLib::Add(gs(b), by);
                double x0, y0, z0, x1, y1, z1, u0, v0, w0, u1, v1, w1;
                bx.Get(x0, y0, z0, x1, y1, z1);
                by.Get(u0, v0, w0, u1, v1, w1);
                qDebug() << "clash" << sty << a << b << q.Mass() << "frame" << x0 << y0 << z0 << x1 << y1 << z1 << "glass" << u0 << v0 << w0 << u1 << v1 << w1;
              }
          }
          TopTools_IndexedMapOfShape so;
          TopExp::MapShapes(sm.shape[f.body], TopAbs_SOLID, so);
          solidsN = so.Extent();
          return sm.feats[0].err.isEmpty();
        };
        double n4 = 0, p4 = 0, nc = 0, pc = 0, c4 = 0, cc = 0;
        int pl4 = 0, plc = 0, si4 = 0, sic = 0, so4 = 0, soc = 0;
        const bool ok4 = run(0, n4, p4, pl4, si4, c4, so4), okc = run(1, nc, pc, plc, sic, cc, soc);
        check(ok4 && okc && std::abs(n4 - 1488) < 0.5 && si4 > 0 && pl4 == 0 && std::abs(pc - 1435) < 0.5 && nc == 0 && plc > 0 && sic == 0 &&
                  c4 < 1 && cc < 1 && soc > so4,
              QString("stick systems: four-sided transom %1 notched, silicone %2 · cover transom %3, plates %4, solids %5→%6, glass clash %7 / %8")
                  .arg(n4).arg(si4).arg(pc).arg(plc).arg(so4).arg(soc).arg(c4, 0, 'f', 1).arg(cc, 0, 'f', 1));
        // one mullion at an outside corner: the other side's glass starts behind it, not through it
        Model om;
        Feature o = cwF(om, 0, 0);
        o.id = om.newId();
        om.feats.push_back(o);
        om.rebuild();
        GProp_GProps og;
        BRepGProp::VolumeProperties(BRepAlgoAPI_Common(om.shape[o.body], om.shape[o.body2]).Shape(), og);
        check(og.Mass() < 1 && om.feats[0].err.isEmpty(), QString("one corner mullion: glass clear of it (%1)").arg(og.Mass(), 0, 'f', 1));
      }
      {
        // brackets at both ends of every mullion; not through the end transoms when the mullion stops there; the end
        // mullions clamped from the inside only; one angle taken out by hand, one bracket moved
        Model bm;
        Feature f = cwF(bm, 0, 0);
        f.P["br"] = 1;
        Build::CwLayout L = Build::curtainLayout(f, bm);
        const QVector<Build::CwLayout::Brk> mid = L.bracketsAt(0, 1), end = L.bracketsAt(0, 0), last = L.bracketsAt(1, 2);
        double sillTop = 0, headBot = 1e9;
        const QVector<Build::CwCut> cc = L.cuts(0, 0, -1);
        if (!cc.isEmpty()) sillTop = cc.first().zL + cc.first().half, headBot = cc.last().zL - cc.last().half;
        const bool ends = mid.size() == 2 && mid[0].z0 >= sillTop && mid[1].z0 + L.bh <= headBot && mid[0].moved && mid[1].moved &&
                          mid[0].left && mid[0].right && end.size() == 2 && !end[0].left && end[0].right && last.size() == 2 && last[1].left && !last[1].right;
        auto angles = [&] {
          int n = 0;
          for (const Alu::HwRow& r : Alu::hardware(bm))
            if (r.item.startsWith("เหล็กฉากยึดมัลเลียน")) n += r.qty;
          return n;
        };
        f.id = bm.newId();
        bm.feats.push_back(f);
        bm.rebuild();
        const int angles0 = angles();
        Build::CwLayout::BrkSet b;
        b.side = 0, b.k = 1, b.lv = 0, b.right = 0, b.dz = 100;
        Build::curtainSetBracket(f, b);
        bm.feats[0] = f;
        bm.rebuild();
        L = Build::curtainLayout(f, bm);
        const QVector<Build::CwLayout::Brk> ed = L.bracketsAt(0, 1);
        const int angles1 = angles();
        for (int level : {0, 1}) {
          Feature shifted = f;
          Build::CwLayout::BrkSet offset;
          offset.side = 0;
          offset.k = 1;
          offset.lv = level;
          offset.pose = 0;
          offset.slide = level ? -12.5 : 15;
          Build::curtainSetBracket(shifted, offset);
          const auto result = Build::curtainLayout(shifted, bm).bracketsAt(0, 1);
          check(result.size() == 2 && !result[level].lying &&
                std::abs(result[level].yb - mid[level].yb + offset.slide) < 1e-6 &&
                std::abs(result[level].bb - mid[level].bb) < 1e-6 &&
                std::abs(result[1-level].yb - mid[1-level].yb) < 1e-6,
                QString("standing clamp rigid shift at level %1").arg(level));
        }
        int sd = -1, k = -1, lv = -1;
        bool leftOne = false;
        const bool at = Build::curtainBracketAt(f, bm, 1500 + 80, 3400, sd, k, lv, leftOne) && sd == 0 && k == 1 && lv == 1 && !leftOne;
        check(ends && ed.size() == 2 && ed[0].left && !ed[0].right && std::abs(ed[0].z0 - mid[0].z0 - 100) < 0.01 && angles1 == angles0 - 1 && at && bm.feats[0].err.isEmpty(),
              QString("stick brackets: inside the end transoms %1 (%2 / %3 of %4 / %5), edited %6, angles %7, picked %8 %9 %10 %11")
                  .arg(ends).arg(mid.value(0).z0).arg(mid.value(1).z0).arg(sillTop).arg(headBot).arg(ed.value(0).z0).arg(QString("%1→%2").arg(angles0).arg(angles1)).arg(sd).arg(k).arg(lv).arg(leftOne));
      }
      {
        // glass inside the frame (6 mm from a 12 mm web), mullions past the end transoms, a corner post from a profile,
        // two clamping angles at the beam face, their bolt holes drilled in the mullion pieces
        Model bm;
        Feature f = cwF(bm, 2, 0);
        f.P["br"] = 1;
        f.P["me0"] = 300;
        f.P["me1"] = 500;
        Build::CwLayout L = Build::curtainLayout(f, bm);
        const QVector<Build::CwLayout::Pane> ps = L.panes();
        const bool inFrame = !ps.isEmpty() && std::abs(ps[0].sz[0].y() - (L.wT / 2 + 12)) < 0.01 && L.sides.size() == 2 &&
                             L.sides[1].cpSpec == "CPOST 65x150x3x90" && std::abs(L.sides[1].cp0 - 32.5 * std::sqrt(2.0)) < 0.01 && L.brkZ.size() == 2 &&
                             std::abs(L.brkZ[0] + 175) < 0.01 && std::abs(L.brkZ[1] - 3525) < 0.01;
        f.id = bm.newId();
        bm.feats.push_back(f);
        bm.rebuild();
        int mull = 0, holes = 0, posts = 0, angles = 0, plates = 0, postHoles = 0;
        double hAt = 0, hOff = 0;
        for (const Alu::Piece& p : Alu::pieces(bm)) {
          if (p.sec.startsWith("เสามุม") && std::abs(p.len - 4300) < 0.5) posts += p.qty, postHoles += p.holes.size();
          if (p.spec == "MUL 65x150x2.5" && std::abs(p.len - 4300) < 0.5) {
            mull += p.qty;
            holes = std::max(holes, int(p.holes.size()));  // per mark (mullions met by transoms on one side or both are marked apart)
            if (!p.holes.isEmpty()) hAt = p.holes[0].at, hOff = p.holes[0].off;
          }
        }
        for (const Alu::HwRow& r : Alu::hardware(bm))
          if (r.item.startsWith("เหล็กฉากยึดมัลเลียน")) angles += r.qty;
          else if (r.item.startsWith("เพลทเหล็กพับยึดเสามุม")) plates += r.qty;
        check(inFrame && bm.feats[0].err.isEmpty() && count(bm, f.body3) > 20 && mull == 4 && posts == 1 && holes == 2 && std::abs(hAt - 200) < 0.5 &&
                  std::abs(hOff - 40) < 0.5 && angles == 12 && plates == 4 && postHoles == 2,
              QString("curtain frame details: in frame %1, err '%2', bracket parts %3, mullions %4 (holes %5 at %6 off %7), posts %8 (holes %9), angles %10, plates %11")
                  .arg(inFrame).arg(bm.feats[0].err).arg(count(bm, f.body3)).arg(mull).arg(holes).arg(hAt).arg(hOff).arg(posts).arg(postHoles).arg(angles).arg(plates));
      }
      {
        // the corner post on the bisector: a steel tube up its middle clear of the aluminium, glass clear of the frame
        Model pm;
        Feature f = cwF(pm, 2, 0);
        f.P["br"] = 1;
        f.id = pm.newId();
        pm.feats.push_back(f);
        pm.rebuild();
        Build::ReinfOpt o;
        Feature r;
        QString why;
        const bool ok = Build::curtainReinf(f, pm, 3000, 1500, o, r, &why);
        r.body = pm.addBody("reinf", "steel_galv");
        r.id = pm.newId();
        pm.feats.push_back(r);
        pm.rebuild();
        auto common = [&](int a, int b) {
          if (!pm.shape.contains(a) || !pm.shape.contains(b) || pm.shape[a].IsNull() || pm.shape[b].IsNull()) return -1.0;
          GProp_GProps g;
          BRepGProp::VolumeProperties(BRepAlgoAPI_Common(pm.shape[a], pm.shape[b]).Shape(), g);
          return g.Mass();
        };
        const double cs = common(r.body, f.body), cg = common(f.body, f.body2);
        check(ok && r.s("in").startsWith("เสามุม") && cs >= 0 && cs < 1 && cg >= 0 && cg < 1 && pm.feats[0].err.isEmpty(),
              QString("corner post: steel %1 (%2) clash %3, glass in the frame %4 %5").arg(ok).arg(r.s("sec")).arg(cs, 0, 'f', 1).arg(cg, 0, 'f', 1).arg(why));
      }
      {
        // a gable roof 8 x 12 m: prefab trusses, purlins, sheet with ribs, gutters on both eaves
        Model rm;
        Feature rf;
        rf.type = FT::Roof;
        rf.P["w"] = 12000;
        rf.P["d"] = 8000;
        rf.body = rm.addBody("truss", "steel_galv");
        rf.body2 = rm.addBody("purlin", "steel_galv");
        rf.body3 = rm.addBody("sheet", "roof_red");
        const Build::RoofLayout r = Build::roofLayout(rf, rm);
        check(r.ok && r.trusses.size() == 5 && r.bars.size() == 20 && r.purlins.size() == 12 && std::abs(r.W - 8000) < 1,
              QString("roof layout: %1 trusses, %2 members each, %3 purlins, span %4").arg(r.trusses.size()).arg(r.bars.size()).arg(r.purlins.size()).arg(r.W));
        QVector<Feature> gs = Build::roofGutters(rf, rm);
        rf.id = rm.newId();
        rm.feats.push_back(rf);
        for (Feature& g : gs) {
          g.body = rm.addBody("gutter frame", "steel_primer");
          g.body2 = rm.addBody("gutter", "steel_galv");
          g.id = rm.newId();
          rm.feats.push_back(g);
        }
        rm.rebuild();
        bool errs = false;
        for (const Feature& f : rm.feats) errs |= !f.err.isEmpty();
        double zTop = 0;
        if (rm.shape.contains(rf.body3)) {
          Bnd_Box bb;
          BRepBndLib::Add(rm.shape[rf.body3], bb);
          double x0, y0, z0, x1, y1, z1;
          bb.Get(x0, y0, z0, x1, y1, z1);
          zTop = z1;
        }
        check(!errs && gs.size() == 2 && count(rm, rf.body) == 100 && count(rm, rf.body2) == 12 && count(rm, gs[0].body) == 44 && count(rm, gs[0].body2) == 4 &&
                  zTop > 1400 && zTop < 1600,
              QString("roof builds: %1 truss members, %2 purlins, gutter frame %3, gutter %4, top %5")
                  .arg(count(rm, rf.body)).arg(count(rm, rf.body2)).arg(count(rm, gs[0].body)).arg(count(rm, gs[0].body2)).arg(zTop));
        int chords = 0, purl = 0, sheets = 0;
        for (const Alu::Piece& p : Alu::pieces(rm)) {
          if (p.sec.startsWith("คอร์ดโครงถัก")) chords += p.qty;
          if (p.sec.startsWith("แป")) purl += p.qty;
        }
        for (const Alu::HwRow& h : Alu::hardware(rm))
          if (h.item == "แผ่นหลังคาเมทัลชีท") sheets += h.qty;
        check(chords == 15 && purl == 12 * 3 && sheets == 34, QString("roof lists: %1 chords, %2 purlin pieces, %3 sheets").arg(chords).arg(purl).arg(sheets));
      }
      Model um;
      Feature u = cwF(um, 0, 1);
      Build::CwLayout L = Build::curtainLayout(u, um);
      check(L.panes().size() == 12, QString("unitized corner wall panes %1").arg(L.panes().size()));
      u.id = um.newId();
      um.feats.push_back(u);
      um.rebuild();
      check(um.feats[0].err.isEmpty() && count(um, u.body2) == 12, QString("unitized corner wall builds (%1 panes)").arg(count(um, u.body2)));
      int male = 0, female = 0, sills = 0, gutters = 0;
      for (const Alu::Piece& p : Alu::pieces(um)) {
        if (p.sec.contains("ตัวผู้")) male += p.qty;
        if (p.sec.contains("ตัวเมีย")) female += p.qty;
        if (p.sec.startsWith("ซิลยูนิต")) sills += p.qty;
        if (p.sec.startsWith("รางน้ำยูนิต")) gutters += p.qty;
      }
      check(male == 8 && female == 8 && sills == 8 && gutters == 8,
            QString("unit cut list: male %1, female %2, sills %3, gutters %4").arg(male).arg(female).arg(sills).arg(gutters));
    }
    Build::Flat fl = Build::flatPattern(pn);
    double fa = 0;
    for (int i = 0; i < fl.outline.size(); ++i) {
      const QPointF& u = fl.outline[i];
      const QPointF& v = fl.outline[(i + 1) % fl.outline.size()];
      fa += u.x() * v.y() - v.x() * u.y();
    }
    fa = std::abs(fa) / 2;
    check(fl.bends.size() == 8 && fl.outline.size() == 12, QString("flat pattern: 12 corners, 8 bend lines (%1, %2)").arg(fl.outline.size()).arg(fl.bends.size()));
    check(std::abs(vol(pn.body) - fa * 4) < fa * 4 * 2e-3, QString("folded panel volume %1 = flat area x t %2").arg(vol(pn.body)).arg(fa * 4));
    check(std::abs(vol(pf.body) - fa * 4) < fa * 4 * 1e-6, QString("unfolded panel volume %1 = %2").arg(vol(pf.body)).arg(fa * 4));
    {
      Bnd_Box bb;
      BRepBndLib::Add(b.shape[pn.body], bb);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      check(std::abs(x1 - x0 - 600) < 0.5 && std::abs(y1 - y0 - 1200) < 0.5 && std::abs(z1 - z0 - 25) < 0.5,
            QString("folded panel outside size %1 x %2 x %3").arg(x1 - x0).arg(y1 - y0).arg(z1 - z0));
    }
    check(Build::writeFlatDxf(outDir + "/selftest-flat.dxf", {{"P1", fl}}, true, &err), "flat pattern DXF " + err);
    {
      Bnd_Box bb;
      BRepBndLib::Add(b.shape[beam.body], bb);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      check(std::abs(y0 + y1 - 1000) < 1 && std::abs(z1 - 3000) < 1e-3, QString("moved beam, top of steel at level (y %1, top %2)").arg((y0 + y1) / 2).arg(z1));
    }
    check(std::abs(vol(cp.body) - vol(col.body)) < 1e-3 && vol(cp.body) > 0, "copy has the same volume");
    check(before > 0 && vol(bm2.body) < before - 1000, QString("weld trims the beam to the column (%1 -> %2)").arg(before).arg(vol(bm2.body)));
    {
      // ตัดเจาะ: a room's walls, ACP cladding (moved into place) 25 mm off the front wall; an opening and a round
      // hole drawn on the ACP go through the ACP and the front wall but not the back wall of the same room
      Model c;
      auto addC = [&](Feature f) {
        f.id = c.newId();
        c.feats.push_back(f);
        return f.id;
      };
      Feature w;
      w.type = FT::Wall;
      w.pts = {{0, 0}, {4000, 0}, {4000, 3000}, {0, 3000}, {0, 0}};
      w.th = 200;
      w.h = 2800;
      w.body = c.addBody("walls", "plaster");
      addC(w);
      Feature ac;
      ac.type = FT::Panel;
      ac.pl.o = gp_Pnt(400, -154, 300);
      ac.pl.n = gp_Dir(0, -1, 0);
      ac.pl.x = gp_Dir(1, 0, 0);
      ac.P["w"] = 2000;
      ac.P["h"] = 2000;
      ac.P["t"] = 4;
      ac.S["kind"] = "acp";
      ac.S["e0"] = ac.S["e1"] = ac.S["e2"] = ac.S["e3"] = "25";
      ac.body = c.addBody("acp", "acp_silver");
      ac.id = addC(ac);
      Feature mvA;
      mvA.type = FT::Move;
      mvA.body = ac.body;
      mvA.trsf.SetTranslation(gp_Vec(100, 0, 0));
      addC(mvA);
      c.rebuild();
      auto cvol = [&](int body) {
        GProp_GProps g;
        if (c.shape.contains(body)) BRepGProp::VolumeProperties(c.shape[body], g);
        return std::abs(g.Mass());
      };
      const double w0 = cvol(w.body), a0 = cvol(ac.body);
      Feature cut;
      cut.type = FT::Cut;
      cut.pl.o = gp_Pnt(0, -154, 0);
      cut.pl.n = gp_Dir(0, -1, 0);
      cut.pl.x = gp_Dir(1, 0, 0);  // u = world x, v = world z
      SkShape r;
      r.t = "rect";
      r.v[0] = 1000, r.v[1] = 800, r.v[2] = 600, r.v[3] = 900;
      cut.shapes = {r};
      QString cerr;
      QVector<Feature> plan = Build::cutPlan(c, cut, ac.body, {w.body, ac.body}, 200, &cerr);
      check(plan.size() == 2, QString("opening goes through ACP + front wall only (%1 parts) %2").arg(plan.size()).arg(cerr));
      for (const Feature& f : plan) addC(f);
      SkShape ci;
      ci.t = "circle";
      ci.v[0] = 2000, ci.v[1] = 2000, ci.v[2] = 50;
      cut.shapes = {ci};
      QVector<Feature> plan2 = Build::cutPlan(c, cut, ac.body, {ac.body}, 0.5, &cerr);
      check(plan2.size() == 1, QString("round hole in the ACP only (%1)").arg(plan2.size()));
      for (const Feature& f : plan2) addC(f);
      c.rebuild();
      for (const Feature& f : c.feats) check(f.err.isEmpty(), QString("cut step %1 %2").arg(Model::featureTitle(f), f.err));
      double wCut = 600.0 * 900 * 200, aCut = 600.0 * 900 * 4 + M_PI * 2500 * 4;
      check(std::abs(w0 - cvol(w.body) - wCut) < 1, QString("wall opening %1 ~ %2 (back wall not cut)").arg(w0 - cvol(w.body)).arg(wCut));
      check(std::abs(a0 - cvol(ac.body) - aCut) < 1, QString("ACP opening + hole %1 ~ %2").arg(a0 - cvol(ac.body)).arg(aCut));
      Build::Flat fc = Build::flatPattern(*c.feat(ac.id), &c);
      bool holeOk = fc.holes.size() == 1 && fc.circles.size() == 1 && fc.skipped == 0;
      if (holeOk) {
        QRectF hb = QPolygonF(fc.holes[0]).boundingRect();
        holeOk = std::abs(hb.left() - 500) < 1e-6 && std::abs(hb.top() - 500) < 1e-6 && std::abs(hb.width() - 600) < 1e-6 &&
                 std::abs(hb.height() - 900) < 1e-6 && QLineF(fc.circles[0].first, QPointF(1500, 1700)).length() < 1e-6 &&
                 std::abs(fc.circles[0].second - 50) < 1e-9;
      }
      check(holeOk, QString("ACP flat pattern has the opening and the hole in place (%1 holes, %2 circles)").arg(fc.holes.size()).arg(fc.circles.size()));
      check(Build::writeFlatDxf(outDir + "/selftest-flat-cut.dxf", {{"ACP", fc}}, true, &err), "flat pattern with holes DXF " + err);
      QFile fd(outDir + "/selftest-flat-cut.dxf");
      check(fd.open(QIODevice::ReadOnly) && fd.readAll().contains("CIRCLE"), "DXF has the round hole as a CIRCLE");
      {
        // a through cut with no recorded reach (made with a depth, then set to through) still stops at the front wall
        Model c3 = c;
        for (Feature& f : c3.feats)
          if (f.type == FT::Cut && f.body == w.body) f.P.remove("tf"), f.P.remove("tb");
        c3.rebuild();
        GProp_GProps g3;
        BRepGProp::VolumeProperties(c3.shape[w.body], g3);
        check(std::abs(std::abs(g3.Mass()) - cvol(w.body)) < 1, QString("through cut without reach: same opening (%1)").arg(std::abs(g3.Mass()) - cvol(w.body)));
      }
      Model c2;
      check(c2.fromJson(QJsonDocument::fromJson(QJsonDocument(c.toJson()).toJson()).object(), &err), "load model with cuts");
      c2.rebuild();
      GProp_GProps g2;
      BRepGProp::VolumeProperties(c2.shape[w.body], g2);
      check(std::abs(std::abs(g2.Mass()) - cvol(w.body)) < 1e-3, "cuts saved and loaded");
    }
    {
      // ตัดแนวเส้นทุกองศา: a wall cut along a 60° line; ACP with 45° folds; ACP with a corner cut off (flat pattern)
      Model d;
      auto addD = [&](Feature f) {
        f.id = d.newId();
        d.feats.push_back(f);
        return f.id;
      };
      auto dvol = [&](int body) {
        GProp_GProps g;
        if (d.shape.contains(body)) BRepGProp::VolumeProperties(d.shape[body], g);
        return std::abs(g.Mass());
      };
      auto flatArea = [](const Build::Flat& fl) {
        double a = 0;
        for (int i = 0; i < fl.outline.size(); ++i) {
          const QPointF &u = fl.outline[i], &v = fl.outline[(i + 1) % fl.outline.size()];
          a += u.x() * v.y() - v.x() * u.y();
        }
        double h = 0;
        for (const auto& c : fl.circles) h += M_PI * c.second * c.second;
        for (const auto& q : fl.holes) {
          double k = 0;
          for (int i = 0; i < q.size(); ++i) k += q[i].x() * q[(i + 1) % q.size()].y() - q[(i + 1) % q.size()].x() * q[i].y();
          h += std::abs(k) / 2;
        }
        return std::abs(a) / 2 - h;
      };
      Feature w;
      w.type = FT::Wall;
      w.pl.o = gp_Pnt(0, 50000, 0);
      w.pts = {{0, 0}, {4000, 0}};
      w.th = 200;
      w.h = 2800;
      w.body = d.addBody("wall", "plaster");
      addD(w);
      Feature lc;
      lc.type = FT::Cut;
      lc.S["kind"] = "line";
      lc.pl.o = gp_Pnt(0, 49900, 0);
      lc.pl.n = gp_Dir(0, -1, 0);
      lc.pl.x = gp_Dir(1, 0, 0);
      const double a60 = M_PI / 3;
      lc.p3 = {lc.pl.at(1000, 0), lc.pl.at(1000 + 1000 * std::cos(a60), 1000 * std::sin(a60)), lc.pl.at(3000, 0)};
      lc.body = w.body;
      addD(lc);
      Feature p45;
      p45.type = FT::Panel;
      p45.pl.o = gp_Pnt(0, 60000, 0);
      p45.pl.n = gp_Dir(0, -1, 0);
      p45.pl.x = gp_Dir(1, 0, 0);
      p45.P["w"] = 600, p45.P["h"] = 1200, p45.P["t"] = 4;
      p45.S["kind"] = "acp";
      p45.S["e0"] = p45.S["e1"] = p45.S["e2"] = p45.S["e3"] = "25@45";
      p45.body = d.addBody("acp 45", "acp_silver");
      p45.id = addD(p45);
      Feature pc = p45;
      pc.pl.o = gp_Pnt(0, 70000, 0);
      pc.S["e0"] = pc.S["e1"] = pc.S["e2"] = pc.S["e3"] = "25";
      pc.body = d.addBody("acp corner", "acp_silver");
      pc.id = addD(pc);
      Feature cc;
      cc.type = FT::Cut;
      cc.S["kind"] = "line";
      cc.pl = pc.pl;
      cc.p3 = {pc.pl.at(300, 1300), pc.pl.at(700, 900), pc.pl.at(700, 1300)};  // the top right corner goes
      cc.body = pc.body;
      addD(cc);
      d.rebuild();
      for (const Feature& f : d.feats) check(f.err.isEmpty(), QString("line cut step %1 %2").arg(Model::featureTitle(f), f.err));
      double keep = 1100.0 * 2800 + 2800.0 * 2800 / 2 / std::tan(a60);
      check(std::abs(dvol(w.body) - keep * 200) < 10, QString("wall cut along a 60° line %1 ~ %2").arg(dvol(w.body)).arg(keep * 200));
      check(Model::featureTitle(d.feats[1]).contains("60"), "line cut title shows the angle " + Model::featureTitle(d.feats[1]));
      Build::Flat f45 = Build::flatPattern(*d.feat(p45.id), &d);
      check(std::abs(dvol(p45.body) - flatArea(f45) * 4) < flatArea(f45) * 4 * 3e-3,
            QString("45° folded ACP volume %1 = flat area x t %2").arg(dvol(p45.body)).arg(flatArea(f45) * 4));
      Build::Flat fcut = Build::flatPattern(*d.feat(pc.id), &d);
      check(fcut.outline.size() > 12 && fcut.skipped == 0, QString("flat pattern follows the corner cut (%1 corners)").arg(fcut.outline.size()));
      check(std::abs(dvol(pc.body) - flatArea(fcut) * 4) < flatArea(fcut) * 4 * 5e-3,
            QString("corner-cut ACP volume %1 = cut flat area x t %2").arg(dvol(pc.body)).arg(flatArea(fcut) * 4));
      check(Build::writeFlatDxf(outDir + "/selftest-flat-line.dxf", {{"ACP45", f45}, {"CORNER", fcut}}, true, &err), "flat patterns with angles DXF " + err);
    }
    // the parts cache gives the same result the second time, fast
    QElapsedTimer tm;
    tm.start();
    b.rebuild();
    check(std::abs(vol(beam.body) - hArea * 1000) < 1, QString("rebuild from cache %1 ms").arg(tm.elapsed()));
    // save and load
    QByteArray js = QJsonDocument(b.toJson()).toJson();
    Model b2;
    check(b2.fromJson(QJsonDocument::fromJson(js).object(), &err), "load building model");
    b2.rebuild();
    GProp_GProps g1, g2;
    BRepGProp::VolumeProperties(b.shape[cu.body], g1);
    BRepGProp::VolumeProperties(b2.shape[cu.body], g2);
    check(b2.shape.contains(cu.body) && std::abs(g1.Mass() - g2.Mass()) < 1e-3, "curtain wall round trip");
    // deleting a part that was copied keeps the copy
    b2.deleteBody(col.body);
    b2.rebuild();
    check(b2.shape.contains(cp.body) && !b2.shape.contains(col.body), "delete original, copy stays");
  }
  {
    // kits: stairs (straight / L / U / spiral), a sliding window set in a wall, composite cladding round a parapet
    Model k;
    auto addK = [&](Feature f) {
      f.id = k.newId();
      k.feats.push_back(f);
      return f.id;
    };
    auto kvol = [&](int body) {
      GProp_GProps g;
      if (body && k.shape.contains(body)) BRepGProp::VolumeProperties(k.shape[body], g);
      return std::abs(g.Mass());
    };
    auto kbox = [&](int body, double& z0, double& z1) {
      Bnd_Box bb;
      if (body && k.shape.contains(body)) BRepBndLib::Add(k.shape[body], bb);
      if (bb.IsVoid()) return false;
      double x0, y0, x1, y1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      return true;
    };
    QVector<int> stairs;
    for (int kind = 0; kind < 4; ++kind) {
      Feature st;
      st.type = FT::Stair;
      st.pl.o = gp_Pnt(kind * 5000, 10000, 0);
      st.P["kind"] = kind;
      st.P["H"] = 3000;
      st.P["par"] = kind == 2 ? 2 : 1;
      st.body = k.addBody("stair", "concrete");
      st.body2 = k.addBody("guard", "plaster");
      if (kind == 3) st.body3 = k.addBody("pole", "steel");
      stairs.push_back(addK(st));
    }
    Feature w;
    w.type = FT::Wall;
    w.pts = {{0, 0}, {4000, 0}};
    w.th = 200;
    w.h = 2800;
    w.body = k.addBody("wall", "plaster");
    addK(w);
    k.rebuild();
    const double wall0 = kvol(w.body);
    const char* names[] = {"straight", "L", "U", "spiral"};
    for (int i = 0; i < 4; ++i) {
      const Feature* st = k.feat(stairs[i]);
      double z0 = 0, z1 = 0;
      bool ok = st && kbox(st->body, z0, z1);
      check(ok && st->err.isEmpty() && std::abs(z1 - 3000) < 1 && z0 > -200, QString("%1 stair steps reach +3000 (%2 .. %3) %4").arg(names[i]).arg(z0).arg(z1).arg(st ? st->err : ""));
      double g0 = 0, g1 = 0;
      check(st && kbox(st->body2, g0, g1) && g0 > -1e-3 && g1 > 3000 + 500, QString("%1 stair guard above the top step, not below the floor (%2 .. %3)").arg(names[i]).arg(g0).arg(g1));
    }
    const Feature* sp = k.feat(stairs[3]);
    check(sp && kvol(sp->body3) > 0, "spiral stair centre pole");
    Feature op;
    op.type = FT::Opening;
    op.src = w.body;
    op.pl.o = gp_Pnt(2000, -100, 900);
    op.pl.n = gp_Dir(0, -1, 0);
    op.pl.x = gp_Dir(1, 0, 0);
    op.P["kind"] = 3;
    op.P["w"] = 1200;
    op.P["h"] = 1100;
    op.P["wt"] = Build::thicknessAt(k.shape[w.body], gp_Pnt(500, -100, 1500), gp_Dir(0, -1, 0));
    check(std::abs(op.P["wt"] - 200) < 1e-3, QString("wall thickness under the click %1").arg(op.P["wt"]));
    op.body = k.addBody("frame", "alu_white");
    op.body2 = k.addBody("glass", "glass_clear");
    op.body3 = k.addBody("leaf", "teak");
    addK(op);
    // cladding round the U stair's parapet (with the half-round end)
    Feature cl;
    cl.type = FT::Clad;
    cl.src = k.feat(stairs[2])->body2;
    cl.P["t"] = 4;
    cl.P["pw"] = 1220;
    cl.body = k.addBody("acp", "acp_silver");
    addK(cl);
    k.rebuild();
    for (const Feature& f : k.feats) check(f.err.isEmpty(), QString("kit step %1 %2").arg(Model::featureTitle(f), f.err));
    check(std::abs(wall0 - kvol(w.body) - 1200.0 * 1100 * 200) < 1, QString("window hole in the wall %1").arg(wall0 - kvol(w.body)));
    check(kvol(op.body) > 1e5 && kvol(op.body2) > 1e5, QString("window frame %1 and glass %2").arg(kvol(op.body)).arg(kvol(op.body2)));
    int panels = 0;
    if (k.shape.contains(cl.body))
      for (TopExp_Explorer ex(k.shape[cl.body], TopAbs_SOLID); ex.More(); ex.Next()) ++panels;
    check(kvol(cl.body) > 1e5 && panels >= 2, QString("composite cladding round the parapet: %1 panels, %2 cm3").arg(panels).arg(kvol(cl.body) / 1000));
    QVector<Build::CutRow> rows = Build::cutList(k);
    check(rows.size() >= 3, QString("cut list rows %1").arg(rows.size()));
    check(Build::barsNeeded({2500, 2500, 3000, 1000}, 6000, 5) == 2, "bars needed for the cut list");
    QByteArray js = QJsonDocument(k.toJson()).toJson();
    Model k2;
    check(k2.fromJson(QJsonDocument::fromJson(js).object(), &err), "load kits model");
    k2.rebuild();
    GProp_GProps g1;
    if (k2.shape.contains(w.body)) BRepGProp::VolumeProperties(k2.shape[w.body], g1);
    check(std::abs(std::abs(g1.Mass()) - kvol(w.body)) < 1, "kits round trip");
  }
  // ---- aluminium fabrication: library, corners, cleats, frames in bays, pieces, hardware, bars, nesting, wind
  {
    for (const Alu::LibItem& it : Alu::library())
      check(Alu::secProps(it.spec, Model()).ok, "library section " + it.spec);
    const double kgm = Alu::secProps("ALU 50.8x101.6x1.8", Model()).kgm;
    check(kgm > 1.40 && kgm < 1.55, QString("2x4 inch box weight %1 kg/m").arg(kgm));
    Model a;
    a.ws = "alu";
    auto addF = [&](Feature f) {
      f.id = a.newId();
      a.feats.push_back(f);
      return f.id;
    };
    auto member = [&](gp_Pnt p0, gp_Pnt p1) {
      Feature f;
      f.type = FT::Member;
      f.S["group"] = "alu";
      f.S["kind"] = "alu";
      f.S["sec"] = "ALU 50.8x50.8x1.5";
      f.p3 = {p0, p1};
      f.body = a.addBody(QString("m%1").arg(a.bodies.size() + 1), "alu_white");
      addF(f);
      return f.body;
    };
    const int m1 = member({0, 0, 0}, {1000, 0, 0}), m2 = member({0, 0, 0}, {0, 0, 1000}), m3 = member({0, 0, 500}, {600, 0, 500}),
              m4 = member({0, 0, 1000}, {1000, 0, 1000});
    a.rebuild();
    auto vol = [&](Model& mm, int id) {
      GProp_GProps g;
      if (mm.shape.contains(id)) BRepGProp::VolumeProperties(mm.shape[id], g);
      return std::abs(g.Mass());
    };
    const double v1 = vol(a, m1);
    {
      // a profile drawn up off the level: along X, straight up, then along Y at the top
      Model u;
      u.ws = "alu";
      Feature f;
      f.type = FT::Member;
      f.S["group"] = "alu";
      f.S["kind"] = "alu";
      f.S["sec"] = "ALU 50.8x50.8x1.5";
      f.p3 = {{0, 0, 0}, {1000, 0, 0}, {1000, 0, 1500}, {1000, 800, 1500}};
      f.body = u.addBody("up", "alu_white");
      f.id = u.newId();
      u.feats.push_back(f);
      u.rebuild();
      Bnd_Box bb;
      if (u.shape.contains(f.body)) BRepBndLib::Add(u.shape[f.body], bb);
      double x0, y0, z0, x1, y1, z1;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(!bb.IsVoid() && z1 > 1500 && z1 < 1560 && y1 > 790, "profile path going up in Z builds in 3D");
    }
    auto corner = [&](int A, int B, const QString& kind) {
      Feature f;
      f.type = FT::Corner;
      f.P["a"] = A;
      f.P["b"] = B;
      f.S["kind"] = kind;
      f.P["cleat"] = 1;
      f.body = a.addBody("cleat", "alu_raw");
      f.body2 = a.addBody("screw", "ss_hairline");
      return addF(f);
    };
    corner(m1, m2, "miter");
    corner(m2, m3, "butt");
    corner(m2, m4, "butt");
    a.rebuild();
    for (const Feature& f : a.feats) check(f.err.isEmpty(), QString("alu step %1 %2").arg(Model::featureTitle(f), f.err));
    check(std::abs(vol(a, m1) - v1) < 0.01 * v1, QString("mitred member keeps its volume %1 / %2").arg(vol(a, m1)).arg(v1));
    QMap<QString, Alu::Piece> byFrom;
    for (const Alu::Piece& p : Alu::pieces(a))
      for (const QString& w : p.from) byFrom[w] = p;
    auto pc = [&](int id) { return byFrom.value(a.body(id)->name); };
    check(std::abs(pc(m1).len - 1025.4) < 0.5 && std::abs(pc(m1).angA - 45) < 0.1 && std::abs(pc(m1).angB - 90) < 0.1,
          QString("mitred piece %1 mm %2°/%3°").arg(pc(m1).len).arg(pc(m1).angA).arg(pc(m1).angB));
    check(std::abs(pc(m3).len - 574.6) < 0.5, QString("butt piece cut to the face %1").arg(pc(m3).len));
    check(std::abs(pc(m4).len - 974.6) < 0.5, QString("top rail stops at the post %1").arg(pc(m4).len));
    check(std::abs(pc(m2).len - 1050.8) < 0.5, QString("post runs over the top rail %1").arg(pc(m2).len));
    int cleats = 0, screws = 0;
    for (const Alu::HwRow& r : Alu::hardware(a)) {
      if (r.item.startsWith("ฉากยึด")) cleats += r.qty;
      if (r.item.startsWith("สกรูปลายสว่าน")) screws += r.qty;
    }
    check(cleats == 4 && screws == 16, QString("cleats %1 screws %2").arg(cleats).arg(screws));
    int cleatSolids = 0;
    for (const Feature& f : a.feats)
      if (f.type == FT::Corner && a.shape.contains(f.body))
        for (TopExp_Explorer ex(a.shape[f.body], TopAbs_SOLID); ex.More(); ex.Next()) ++cleatSolids;
    check(cleatSolids == 4, QString("cleat parts %1").arg(cleatSolids));
    // a rectangle drawn as four members: every corner found
    Model r;
    auto rm = [&](gp_Pnt p0, gp_Pnt p1) {
      Feature f;
      f.type = FT::Member;
      f.S["group"] = "alu";
      f.S["sec"] = "ALU 25.4x76.2x1.2";
      f.p3 = {p0, p1};
      f.body = r.addBody("alu", "alu_white");
      f.id = r.newId();
      r.feats.push_back(f);
    };
    rm({0, 0, 0}, {1200, 0, 0});
    rm({1200, 0, 0}, {1200, 0, 900});
    rm({1200, 0, 900}, {0, 0, 900});
    rm({0, 0, 900}, {0, 0, 0});
    rm({600, 0, 0}, {600, 0, 900});
    r.rebuild();
    QString rep;
    QVector<Feature> auto4 = Alu::autoCorners(r, "miter", true, &rep);
    check(auto4.size() == 6, QString("corners found automatically: %1 (%2)").arg(auto4.size()).arg(rep));
    {
      // a wall drawn along its face: the wall lies left of the line, the face is on the line
      auto wallBox = [&](double just) {
        Model wm2;
        Feature w;
        w.type = FT::Wall;
        w.pts = {{0, 0}, {1000, 0}, {1000, 1000}};
        w.th = 200;
        w.h = 1000;
        if (just != 0) w.P["just"] = just;
        w.body = wm2.addBody("wall", "plaster");
        w.id = wm2.newId();
        wm2.feats.push_back(w);
        wm2.rebuild();
        Bnd_Box bb;
        if (!wm2.shape[w.body].IsNull()) BRepBndLib::Add(wm2.shape[w.body], bb);
        return bb;
      };
      Bnd_Box c = wallBox(0), l = wallBox(1), r = wallBox(-1);
      double x0, y0, z0, x1, y1, z1;
      c.Get(x0, y0, z0, x1, y1, z1);
      check(std::abs(x1 - 1100) < 1 && std::abs(y0 + 100) < 1, QString("centre-line wall %1 %2").arg(x1).arg(y0));
      l.Get(x0, y0, z0, x1, y1, z1);
      check(std::abs(x1 - 1000) < 1 && std::abs(y0) < 1 && std::abs(y1 - 1100) < 1, QString("wall left of its face line %1 %2 %3").arg(x1).arg(y0).arg(y1));
      r.Get(x0, y0, z0, x1, y1, z1);
      check(std::abs(x1 - 1200) < 1 && std::abs(y0 + 200) < 1, QString("wall right of its face line %1 %2").arg(x1).arg(y0));
    }
    {
      // stretch a member at its end, then a copy of it at its start (the copy becomes a member of its own)
      Model sm;
      Feature mb;
      mb.type = FT::Member;
      mb.S["group"] = "alu";
      mb.S["sec"] = "ALU 44.5x101.6x1.6";
      mb.p3 = {gp_Pnt(0, 0, 0), gp_Pnt(1000, 0, 0)};
      mb.body = sm.addBody("bar", "alu_white");
      mb.id = sm.newId();
      sm.feats.push_back(mb);
      sm.rebuild();
      int idx = -1;
      Feature nf;
      QString w;
      check(Alu::stretchPlan(sm, mb.body, 1, 1500, idx, nf, &w) && idx == 0 && std::abs(nf.p3[1].X() - 1500) < 1e-6 && nf.p3[0].Distance(gp_Pnt(0, 0, 0)) < 1e-6,
            "stretch the end: " + w);
      sm.feats[idx] = nf;
      Feature cp;
      cp.type = FT::Copy;
      cp.src = mb.body;
      cp.trsf.SetTranslation(gp_Vec(0, 500, 0));
      cp.body = sm.addBody("bar copy", "alu_white");
      cp.id = sm.newId();
      sm.feats.push_back(cp);
      Feature mv;
      mv.type = FT::Move;
      mv.body = cp.body;
      mv.trsf.SetTranslation(gp_Vec(0, 0, 300));
      mv.id = sm.newId();
      sm.feats.push_back(mv);
      sm.rebuild();
      check(Alu::stretchPlan(sm, cp.body, 0, 800, idx, nf, &w) && idx == 1 && nf.type == FT::Member && nf.body == cp.body &&
                nf.p3[0].Distance(gp_Pnt(700, 500, 0)) < 1e-6 && nf.p3[1].Distance(gp_Pnt(1500, 500, 0)) < 1e-6,
            "stretch a copy at its start: " + w);
      sm.feats[idx] = nf;
      sm.rebuild();
      Alu::Axis ax = Alu::axisOf(sm, cp.body);
      check(ax.ok && ax.path[0].Distance(gp_Pnt(700, 500, 300)) < 1e-6 && std::abs(vol(sm, cp.body) - vol(sm, mb.body) * 800 / 1500) < 1,
            "the stretched copy keeps its later move and its section");
      check(!Alu::stretchPlan(sm, cp.body, 0, 0.5, idx, nf, &w), "too short refused: " + w);
    }
    {
      // CAD drawings placed: a section standing along X / Y, a plan turned, each with its own base point
      Model pm;
      PlanRef r;
      r.id = 1;
      r.kind = 1;
      r.based = true;
      r.bx = 100, r.by = 50;
      r.ox = 1000, r.oy = 2000, r.z = 500;
      auto same = [](const gp_Pnt& a, const gp_Pnt& b) { return a.Distance(b) < 1e-6; };
      check(same(pm.planToWorld(r, {100, 50}), gp_Pnt(1000, 2000, 500)) && same(pm.planToWorld(r, {1100, 50}), gp_Pnt(2000, 2000, 500)) &&
                same(pm.planToWorld(r, {100, 1050}), gp_Pnt(1000, 2000, 1500)),
            "section standing along X: drawing x -> X, drawing y -> up");
      r.ang = 90;
      check(same(pm.planToWorld(r, {1100, 50}), gp_Pnt(1000, 3000, 500)), "section standing along Y");
      const QPointF back = pm.worldToPlan(r, gp_Pnt(1000, 3000, 900));
      check(std::abs(back.x() - 1100) < 1e-6 && std::abs(back.y() - 450) < 1e-6, "back from the model onto the drawing");
      r.kind = 0;
      check(same(pm.planToWorld(r, {100, 1050}), gp_Pnt(0, 2000, 500)), "plan turned 90 degrees");
      pm.plans.push_back(r);
      auto blob = std::make_shared<PlanBlob>();
      blob->dxf = "0\nSECTION\n2\nENTITIES\n0\nLINE\n8\n0\n10\n0\n20\n0\n11\n1000\n21\n0\n0\nENDSEC\n0\nEOF\n";
      pm.planStore[r.id] = blob;
      Model pm2;
      QString perr;
      check(pm2.fromJson(pm.toJson(), &perr) && pm2.plans.size() == 1 && pm2.plans[0].ang == 90 && pm2.plans[0].based &&
                pm2.plans[0].bx == 100 && pm2.plans[0].ox == 1000 && pm2.plans[0].oy == 2000,
            "drawing placement saved and read back");
    }
    // a window frame divided into bays
    Feature op;
    op.type = FT::Opening;
    op.P["kind"] = 3;
    op.P["w"] = 1800;
    op.P["h"] = 1500;
    op.P["wt"] = 200;
    op.pl.o = gp_Pnt(0, 0, 900);
    op.pl.n = gp_Dir(0, -1, 0);
    op.pl.x = gp_Dir(1, 0, 0);
    QString what;
    check(Alu::gridEdit(op, 1, 900, 1100, "", false, 10, &what), "add a transom: " + what);
    check(Alu::gridEdit(op, 2, 300, 1300, "A", false, 10, &what), "top bay awning: " + what);
    check(Alu::gridEdit(op, 0, 900, 1300, "", false, 10, &what), "split the top row: " + what);
    check(!Alu::gridEdit(op, 2, 300, 1300, "D", false, 10, &what), "no door leaf above: " + what);
    Alu::GridLayout L = Alu::layoutOf(op);
    check(L.bays.size() == 4 && L.bars.size() == 2, QString("bays %1 bars %2").arg(L.bays.size()).arg(L.bars.size()));
    {
      Feature o2 = op;
      check(Alu::gridEdit(o2, 0, 400, 1300, "", false, 10, &what) && Alu::layoutOf(o2).bays.size() == 5, "second mullion top row: " + what);
      Alu::gridSpread(o2);
      QVector<double> top;  // equal spacing = equal clear openings in the top row
      for (const Alu::Bay& b : Alu::layoutOf(o2).bays)
        if (b.row == 1) top << b.clear.width();
      const bool even = top.size() == 3 && std::abs(top[0] - top[1]) < 0.5 && std::abs(top[1] - top[2]) < 0.5;
      check(even, QString("equal clear bays top row %1, %2, %3").arg(top.value(0)).arg(top.value(1)).arg(top.value(2)));
      check(Alu::gridEdit(o2, 3, 610, 1300, "", false, 10, &what) && Alu::layoutOf(o2).bays.size() == 4, "remove nearest mullion: " + what);
    }
    Build::Parts pp = Build::opening(op);
    GProp_GProps go;
    if (!pp.a.IsNull()) BRepGProp::VolumeProperties(pp.a, go);
    check(!pp.a.IsNull() && !pp.b.IsNull() && std::abs(go.Mass()) > 1e5, QString("divided frame built %1").arg(std::abs(go.Mass())));
    Model wm;
    Feature col;
    col.type = FT::Member;
    col.S["group"] = "alu";
    col.S["sec"] = "ALU 50.8x101.6x1.8";
    col.p3 = {gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 3000)};
    col.body = wm.addBody("alu", "alu_white");
    col.id = wm.newId();
    wm.feats.push_back(col);
    wm.feats.push_back(op);
    wm.feats.last().id = wm.newId();
    QVector<Alu::WindRow> wr = Alu::windCheck(wm, 1.0, 0, 110, 1200);
    bool gotCol = false;
    for (const Alu::WindRow& w : wr)
      if (w.what.startsWith("เสาอลูมิเนียม")) {
        gotCol = true;
        const double Iy = (101.6 * std::pow(50.8, 3) - 98 * std::pow(47.2, 3)) / 12, d = 5 * 1.2 * std::pow(3000.0, 4) / (384 * 70000 * Iy);
        check(std::abs(w.delta - d) < 0.05 * d && !w.okD && !w.better.isEmpty(), QString("wind deflection %1 mm (hand %2) · %3").arg(w.delta).arg(d).arg(w.better));
      }
    check(gotCol && wr.size() >= 3, QString("wind rows %1").arg(wr.size()));
    QVector<Alu::Sheet> sh = Alu::nest({{600, 1200}, {600, 1200}, {600, 1200}, {600, 1200}}, 1220, 2440, 10);
    check(sh.size() == 1 && sh[0].items.size() == 4, QString("four panels on one sheet: %1 sheets").arg(sh.size()));
    sh = Alu::nest({{600, 1200}, {600, 1200}, {600, 1200}, {600, 1200}, {1200, 500}}, 1220, 2440, 10);
    check(sh.size() == 2, QString("five panels on two sheets: %1").arg(sh.size()));
    QVector<Alu::Bar> bars = Alu::barPlan(Alu::pieces(a), 6000, 5);
    check(bars.size() == 1, QString("bars for the frame %1").arg(bars.size()));
    QByteArray js = QJsonDocument(a.toJson()).toJson();
    Model a2;
    check(a2.fromJson(QJsonDocument::fromJson(js).object(), &err), "load alu model");
    a2.rebuild();
    check(std::abs(vol(a2, m2) - vol(a, m2)) < 1, "corners round trip");
  }
  {
    // SketchUp exports: COLLADA in inches with loose faces, a placed component and a group; OBJ with two groups
    const QString dae = QDir(outDir).filePath("su.dae");
    QFile fd(dae);
    if (fd.open(QIODevice::WriteOnly)) {
      fd.write(R"(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
 <asset><unit meter="0.0254" name="inch"/><up_axis>Z_UP</up_axis></asset>
 <library_effects><effect id="fx"><profile_COMMON><technique sid="c"><lambert><diffuse><color>0.8 0.1 0.1 1</color></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
 <library_materials><material id="red" name="red"><instance_effect url="#fx"/></material></library_materials>
 <library_geometries>
  <geometry id="cube"><mesh>
   <source id="cube-pos"><float_array id="cube-arr" count="24">0 0 0 10 0 0 10 10 0 0 10 0 0 0 10 10 0 10 10 10 10 0 10 10</float_array>
    <technique_common><accessor source="#cube-arr" count="8" stride="3"/></technique_common></source>
   <vertices id="cube-v"><input semantic="POSITION" source="#cube-pos"/></vertices>
   <polylist count="6" material="m"><input semantic="VERTEX" source="#cube-v" offset="0"/>
    <vcount>4 4 4 4 4 4</vcount><p>0 3 2 1 4 5 6 7 0 1 5 4 1 2 6 5 2 3 7 6 3 0 4 7</p></polylist>
  </mesh></geometry>
  <geometry id="quad"><mesh>
   <source id="quad-pos"><float_array id="quad-arr" count="12">0 0 0 100 0 0 100 100 0 0 100 0</float_array>
    <technique_common><accessor source="#quad-arr" count="4" stride="3"/></technique_common></source>
   <vertices id="quad-v"><input semantic="POSITION" source="#quad-pos"/></vertices>
   <triangles count="4"><input semantic="VERTEX" source="#quad-v" offset="0"/><p>0 1 2 0 2 3 0 2 1 0 3 2</p></triangles>
  </mesh></geometry>
 </library_geometries>
 <library_nodes><node id="comp" name="Box"><instance_geometry url="#cube"><bind_material><technique_common>
   <instance_material symbol="m" target="#red"/></technique_common></bind_material></instance_geometry></node></library_nodes>
 <library_visual_scenes><visual_scene id="scene">
  <node name="SketchUp">
   <instance_geometry url="#quad"/>
   <node name="instance_0"><matrix>1 0 0 50 0 1 0 0 0 0 1 20 0 0 0 1</matrix><instance_node url="#comp"/></node>
   <node name="Group A"><translate>0 0 100</translate><instance_geometry url="#cube"/></node>
  </node>
 </visual_scene></library_visual_scenes>
 <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
)");
      fd.close();
    }
    QVector<MeshImport::Mesh> ms;
    QString e;
    const bool okDae = MeshImport::readDae(dae, ms, &e);
    check(okDae && ms.size() == 3, QString("SketchUp DAE gives 3 parts (loose faces, component, group): %1 %2").arg(ms.size()).arg(e));
    if (okDae && ms.size() == 3) {
      const MeshImport::Mesh& loose = ms[0];
      check(loose.tris.size() == 2, QString("two-sided face kept once: %1 triangles").arg(loose.tris.size()));
      const MeshImport::Mesh& box = ms[1];
      check(box.name == "Box" && box.color.isValid() && box.color.red() > 150, "component named and coloured from its material: " + box.name);
      double zmin = 1e9, xmin = 1e9;
      for (const gp_Pnt& p : box.pts) {
        zmin = std::min(zmin, p.Z());
        xmin = std::min(xmin, p.X());
      }
      check(std::abs(xmin - 50 * 25.4) < 1e-3 && std::abs(zmin - 20 * 25.4) < 1e-3, QString("inches to mm with the placement: x %1 z %2").arg(xmin).arg(zmin));
      check(box.pts.size() == 8 && box.tris.size() == 12, QString("cube welded: %1 points %2 triangles").arg(box.pts.size()).arg(box.tris.size()));
      TopoDS_Shape sb = FileIO::meshShape(box, &e);
      int solids = 0, shells = 0;
      for (TopExp_Explorer ex(sb, TopAbs_SOLID); ex.More(); ex.Next()) ++solids;
      GProp_GProps g;
      if (solids) BRepGProp::VolumeProperties(sb, g);
      const double v = std::pow(10 * 25.4, 3);
      check(solids == 1 && std::abs(std::abs(g.Mass()) - v) < v * 1e-6, QString("closed SketchUp box is a solid, volume %1").arg(g.Mass()));
      Model exchange;
      const QString name = "เสา & คาน";
      const int first = exchange.addBody(name, "steel");
      const int second = exchange.addBody("second", "steel");
      exchange.shape[first] = sb;
      exchange.shape[second] = sb;
      const QString exported = outDir + "/exchange.dae";
      QVector<MeshImport::Mesh> again;
      check(FileIO::exportModel(exchange, exported, "dae", {first}, &e) &&
            MeshImport::readDae(exported, again, &e) && again.size() == 1 && again[0].name == name &&
            again[0].tris.size() == 12 && again[0].color.isValid(), "DAE selected body round trip " + e);
      QFile round(exported);
      if (round.open(QIODevice::ReadOnly)) {
        auto data = round.readAll();
        round.close();
        data.replace("<instance_geometry ", "<scale>-2 3 4</scale><instance_geometry ");
        if (round.open(QIODevice::WriteOnly)) { round.write(data); round.close(); }
        again.clear();
        bool ok = MeshImport::readDae(exported, again, &e) && again.size() == 1;
        GProp_GProps scaled;
        if (ok) BRepGProp::VolumeProperties(FileIO::meshShape(again[0], &e), scaled);
        check(ok && std::abs(scaled.Mass() - 24*g.Mass()) < v*1e-5, "DAE nonuniform mirrored scale");
      }
      // export for SketchUp: each face of a plate with a round hole goes out as whole polygons (no lines across a flat
      // face), the hole's flat strips as 4-sided faces, every polygon flat and the area the same as the triangles'
      {
        Model px;
        const int pb = px.addBody("plate", "steel");
        px.shape[pb] = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 400, 300, 10).Shape(),
                                       BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(200, 150, -5), gp::DZ()), 30, 20).Shape()).Shape();
        const QString pd = outDir + "/plate.dae";
        QVector<MeshImport::Mesh> back;
        bool ok = FileIO::exportModel(px, pd, "dae", {pb}, &e) && MeshImport::readDae(pd, back, &e) && back.size() == 1;
        QFile pf(pd);
        int polys = 0, tris = 0;
        if (ok && pf.open(QIODevice::ReadOnly)) {
          const QString x = QString::fromUtf8(pf.readAll());
          const QString vc = x.section("<vcount>", 1).section("</vcount>", 0, 0);
          for (const QString& n : vc.split(' ', Qt::SkipEmptyParts)) (n.toInt() > 3 ? polys : tris)++;
        }
        double area = 0;
        if (ok)
          for (const auto& t : back[0].tris)
            area += gp_Vec(back[0].pts[t[0]], back[0].pts[t[1]]).Crossed(gp_Vec(back[0].pts[t[0]], back[0].pts[t[2]])).Magnitude() / 2;
        const double want = 2 * (400 * 300 - M_PI * 900) + 2 * 10 * (400 + 300) + 2 * M_PI * 30 * 10;
        check(ok && tris == 0 && polys >= 6 && polys < 60 && std::abs(area - want) < want * 0.01,
              QString("SketchUp export: whole faces, no lines across flat faces (%1 polygons, %2 loose triangles, area %3 of %4)")
                  .arg(polys).arg(tris).arg(area, 0, 'f', 0).arg(want, 0, 'f', 0));
      }
      // a standing panel with a window, turned 30°: in the SketchUp and the CAD file only level and upright lines show
      // (the window's sides carried to the panel's edges), none corner to corner
      {
        Model px;
        const int pb = px.addBody("panel", "acp_silver");
        TopoDS_Shape pnl = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 3000, 20, 2400).Shape(),
                                           BRepPrimAPI_MakeBox(gp_Pnt(900, -5, 700), 1000, 30, 1100).Shape()).Shape();
        gp_Trsf rz;
        rz.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp::DZ()), 30 * M_PI / 180);
        rz.SetTranslationPart(gp_Vec(250000, 180000, 0));
        px.shape[pb] = BRepBuilderAPI_Transform(pnl, rz, true).Shape();
        const QString pd = outDir + "/panel.dae", px3 = outDir + "/panel_3d.dxf";
        bool ok = FileIO::exportModel(px, pd, "dae", {pb}, &e) && FileIO::exportModel(px, px3, "dxf3d", {pb}, &e);
        int polys = 0, tris = 0, slanted = 0, shown = 0;
        auto slant = [](const gp_Pnt& a, const gp_Pnt& b) {
          const double dz = std::abs(a.Z() - b.Z()), dh = std::hypot(a.X() - b.X(), a.Y() - b.Y());
          return dz > 0.05 && dh > 0.05;
        };
        QFile pf(pd);
        if (ok && pf.open(QIODevice::ReadOnly)) {
          const QString x = QString::fromUtf8(pf.readAll());
          QVector<gp_Pnt> P;
          const QStringList fa = x.section("<float_array", 1).section(">", 1).section("</float_array>", 0, 0).split(' ', Qt::SkipEmptyParts);
          for (int i = 0; i + 2 < fa.size(); i += 3) P << gp_Pnt(fa[i].toDouble(), fa[i + 1].toDouble(), fa[i + 2].toDouble());
          const QStringList vc = x.section("<vcount>", 1).section("</vcount>", 0, 0).split(' ', Qt::SkipEmptyParts);
          const QStringList ix = x.section("<p>", 1).section("</p>", 0, 0).split(' ', Qt::SkipEmptyParts);
          int at = 0;
          for (const QString& n : vc) {
            const int k = n.toInt();
            (k > 3 ? polys : tris)++;
            for (int j = 0; j < k && at + j < ix.size(); ++j) {
              const int a = ix[at + j].toInt(), b = ix[at + (j + 1) % k].toInt();
              if (a < P.size() && b < P.size() && slant(P[a], P[b])) ++slanted;
            }
            at += k;
          }
        }
        // 3D DXF: the sides of each 3DFACE not flagged hidden
        QFile df(px3);
        if (ok && df.open(QIODevice::ReadOnly)) {
          const QStringList L = QString::fromLatin1(df.readAll()).split("\r\n");
          for (int i = 0; i + 1 < L.size(); ++i) {
            if (L[i].trimmed() != "0" || L[i + 1].trimmed() != "3DFACE") continue;
            int hide = 0;
            gp_Pnt q[4];
            for (int j = i + 2; j + 1 < L.size() && L[j].trimmed() != "0"; j += 2) {
              const int code = L[j].trimmed().toInt();
              const double v = L[j + 1].toDouble();
              if (code == 70) hide = int(v);
              if (code >= 10 && code <= 13) q[code - 10].SetX(v);
              if (code >= 20 && code <= 23) q[code - 20].SetY(v);
              if (code >= 30 && code <= 33) q[code - 30].SetZ(v);
            }
            for (int k = 0; k < 4; ++k)
              if (!(hide & (1 << k)) && q[k].Distance(q[(k + 1) % 4]) > 1e-6) {
                ++shown;
                if (slant(q[k], q[(k + 1) % 4])) ++slanted;
              }
          }
        }
        check(ok && tris == 0 && polys >= 10 && polys <= 20 && slanted == 0 && shown > 0,
              QString("panel with a window to SketchUp and CAD: %1 polygons, %2 loose triangles, %3 lines corner to corner "
                      "(%4 lines shown in the DXF)").arg(polys).arg(tris).arg(slanted).arg(shown));
      }
      // AutoCAD: each solid a 3DSOLID (exact ACIS faces and edges), closed (every edge used by two faces); SketchUp: a
      // part of two pieces is a group holding two groups
      {
        Model sx;
        const int b1 = sx.addBody("panel", "acp_silver"), b2 = sx.addBody("tube", "steel_primer"), b3 = sx.addBody("two blocks", "alu_silver");
        TopoDS_Shape pnl = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 3000, 20, 2400).Shape(),
                                           BRepPrimAPI_MakeBox(gp_Pnt(900, -5, 700), 1000, 30, 1100).Shape()).Shape();
        sx.shape[b1] = pnl;
        sx.shape[b2] = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5000, 0, 0), gp::DZ()), 40, 600).Shape(),
                                       BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5000, 0, -1), gp::DZ()), 35, 602).Shape()).Shape();
        TopoDS_Compound two;
        BRep_Builder tb;
        tb.MakeCompound(two);
        tb.Add(two, BRepPrimAPI_MakeBox(gp_Pnt(7000, 0, 0), 100, 50, 200).Shape());
        tb.Add(two, BRepPrimAPI_MakeBox(gp_Pnt(7100, 0, 0), 100, 50, 200).Shape());  // touching the first
        sx.shape[b3] = two;
        // a plate with a slot: each half-round end cut along its cylinder's seam line (one edge with two curves on the
        // cylinder that the face uses once - a real edge, not a seam)
        const int b4 = sx.addBody("slotted plate", "steel_galv");
        {
          const double cx = 9100, r = 9;
          TopoDS_Shape slot = BRepAlgoAPI_Fuse(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(cx, 60, -1), gp::DZ(), gp::DX()), r, 10).Shape(),
                                               BRepPrimAPI_MakeBox(gp_Pnt(cx - r, 60, -1), 2 * r, 60, 10).Shape()).Shape();
          slot = BRepAlgoAPI_Fuse(slot, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(cx, 120, -1), gp::DZ(), gp::DX()), r, 10).Shape()).Shape();
          sx.shape[b4] = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(9000, 0, 0), 200, 200, 8).Shape(), slot).Shape();
        }
        const QString sd = outDir + "/solids.dxf", sdae = outDir + "/pieces.dae";
        const bool ok = FileIO::exportModel(sx, sd, "dxfsolid", {}, &e) && FileIO::exportModel(sx, sdae, "dae", {b3}, &e);
        int solidsIn = 0, faces = 0, closed = 0, open = 0;
        int wantFaces = 0;
        for (int b : {b1, b2, b3, b4})
          for (TopExp_Explorer fx(sx.shape[b], TopAbs_FACE); fx.More(); fx.Next()) ++wantFaces;
        QFile df(sd);
        if (ok && df.open(QIODevice::ReadOnly)) {
          const QList<QByteArray> L = df.readAll().split('\n');
          for (int i = 0; i + 1 < L.size(); i += 2) {
            if (L[i].trimmed() != "0" || L[i + 1].trimmed() != "3DSOLID") continue;
            ++solidsIn;
            // the ACIS text back: groups 1 (a new line) and 3 (more of it), each character turned back (159 - c)
            QByteArrayList lines;
            for (int j = i + 2; j + 1 < L.size() && L[j].trimmed() != "0"; j += 2) {
              const int code = L[j].trimmed().toInt();
              if (code != 1 && code != 3) continue;
              QByteArray dec;
              const QByteArray& v = L[j + 1];
              for (int k = 0; k < v.size(); ++k) {
                const unsigned char c = static_cast<unsigned char>(v[k]);
                if (c == ' ') dec += ' ';
                else {
                  dec += char(159 - c);
                  if (c == '^' && k + 1 < v.size() && v[k + 1] == ' ') ++k;
                }
              }
              if (code == 1) lines << dec;
              else if (!lines.isEmpty()) lines.last() += dec;
            }
            // records after the 3 header lines: an edge's uses (coedges) point at each other in pairs
            QVector<QByteArrayList> rec;
            for (int k = 3; k < lines.size(); ++k)
              if (lines[k].endsWith(" #")) rec << lines[k].split(' ');
            QHash<int, int> uses;
            bool pairs = true;
            for (int k = 0; k < rec.size(); ++k) {
              if (rec[k][0] == "face") ++faces;
              if (rec[k][0] != "coedge" || rec[k].size() < 11) continue;
              const int partner = rec[k][6].mid(1).toInt(), edge = rec[k][7].mid(1).toInt();
              uses[edge]++;
              pairs = pairs && partner >= 0 && partner < rec.size() && rec[partner][0] == "coedge" && rec[partner][6].mid(1).toInt() == k;
            }
            bool two = !uses.isEmpty();
            for (int n : uses) two = two && n == 2;
            (pairs && two ? closed : open)++;
          }
        }
        int groupsInGroup = 0;
        QFile pf(sdae);
        if (ok && pf.open(QIODevice::ReadOnly)) {
          const QString x = QString::fromUtf8(pf.readAll());
          groupsInGroup = x.section("<visual_scene", 1).count("<instance_geometry");
          if (!x.contains("<node id=\"p0\"")) groupsInGroup = 0;
        }
        check(ok && solidsIn == 5 && closed == 5 && open == 0 && faces == wantFaces && FileIO::lastSolids == 5 && FileIO::lastMeshed == 0 &&
                  groupsInGroup == 2,
              QString("export to AutoCAD as solids: %1 3DSOLIDs (%2 closed, %3 open), %4 faces of %5 · SketchUp: a part of 2 touching "
                      "pieces is %6 groups in a group %7")
                  .arg(solidsIn).arg(closed).arg(open).arg(faces).arg(wantFaces).arg(groupsInGroup).arg(e));
      }
      // SketchUp through the ChangCAD extension, CAD layers and groups by kind: a stick curtain wall's mullions,
      // transoms and glass each a kind (a tag / layer of their own), every piece closed, a hollow profile's end one face
      // with its hole (Push/Pull works on it), the solids of each part one CAD group
      {
        Model kx;
        Feature w;
        w.type = FT::Curtain;
        w.id = kx.newId();
        w.pts = {{0, 0}, {3000, 0}};
        w.h = 3500;
        w.P["sp"] = 1500;
        w.body = kx.addBody("ผนังกระจก", "alu_white");
        w.body2 = kx.addBody("กระจก", "glass_clear");
        w.body3 = kx.addBody("เหล็กฉาก", "steel");
        kx.feats.push_back(w);
        kx.rebuild();
        const QString su = outDir + "/kinds.ccsu", kd = outDir + "/kinds.dxf", rbz = outDir + "/ChangCAD-SketchUp.rbz";
        const bool ok2 = FileIO::exportModel(kx, su, "ccsu", {}, &e) && FileIO::exportModel(kx, kd, "dxfsolid", {}, &e) &&
                         MeshImport::writeSketchUpExtension(rbz, &e);
        QStringList tagNames;
        int pieces = 0, closedP = 0, holed = 0;
        QFile jf(su);
        if (ok2 && jf.open(QIODevice::ReadOnly)) {
          const QJsonObject d = QJsonDocument::fromJson(jf.readAll()).object();
          for (const QJsonValue& t : d["tags"].toArray()) tagNames << t.toObject()["name"].toString();
          for (const QJsonValue& p : d["parts"].toArray())
            for (const QJsonValue& pv : p.toObject()["pieces"].toArray()) {
              const QJsonObject pc = pv.toObject();
              ++pieces;
              // closed: every side of every face used once each way
              QHash<quint64, int> use;
              auto loop = [&](const QVector<int>& l) {
                for (int i = 0; i < l.size(); ++i) use[(quint64(quint32(l[i])) << 32) | quint32(l[(i + 1) % l.size()])]++;
              };
              for (const QJsonValue& f : pc["f"].toArray()) {
                const QJsonArray loops = f.toArray();
                if (loops.size() > 1) ++holed;
                for (const QJsonValue& l : loops) {
                  QVector<int> v;
                  for (const QJsonValue& k : l.toArray()) v << k.toInt();
                  loop(v);
                }
              }
              for (const QJsonValue& c : pc["c"].toArray()) {
                const QJsonArray t = c.toArray();
                for (int i = 0; i + 2 < t.size(); i += 3) loop({t[i].toInt(), t[i + 1].toInt(), t[i + 2].toInt()});
              }
              bool shut = !use.isEmpty();
              for (auto it = use.cbegin(); it != use.cend(); ++it) shut = shut && it.value() == 1 && use.value((it.key() << 32) | (it.key() >> 32)) == 1;
              closedP += shut;
            }
        }
        QByteArray dx, zb;
        QFile kf(kd), rf(rbz);
        if (kf.open(QIODevice::ReadOnly)) dx = kf.readAll();
        if (rf.open(QIODevice::ReadOnly)) zb = rf.readAll();
        const int groups = int(dx.count("\nGROUP\n"));
        const bool layers = dx.contains("\nAL-MULLION\n") && dx.contains("\nAL-TRANSOM\n") && dx.contains("\nGLASS\n");
        const bool ext = zb.startsWith("PK\x03\x04") && zb.contains("changcad_import/main.rb") && zb.contains("register_importer");
        check(ok2 && tagNames.contains("มัลเลียน") && tagNames.contains("ทรานซัม") && tagNames.contains("กระจก") && pieces > 10 && closedP == pieces &&
                  holed >= 2 && layers && groups >= 2 && ext,
              QString("SketchUp / CAD by kind: tags %1 · %2 pieces, %3 closed · %4 faces with holes (profile ends) · CAD layers by kind %5, "
                      "%6 groups · extension %7 %8")
                  .arg(tagNames.join(", ")).arg(pieces).arg(closedP).arg(holed).arg(layers ? "yes" : "no").arg(groups)
                  .arg(ext ? "ok" : "missing").arg(e));
      }
      TopoDS_Shape sq = FileIO::meshShape(loose, &e);
      solids = 0;
      for (TopExp_Explorer ex(sq, TopAbs_SOLID); ex.More(); ex.Next()) ++solids;
      for (TopExp_Explorer ex(sq, TopAbs_SHELL); ex.More(); ex.Next()) ++shells;
      check(solids == 0 && shells == 1, "an open SketchUp face stays a skin");
    }
    const QString obj = QDir(outDir).filePath("su.obj");
    QFile fo(obj);
    if (fo.open(QIODevice::WriteOnly)) {
      fo.write("# test\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng Floor\nf 1 2 3 4\n"
               "v 0 0 0\nv 0 2 0\nv 0 2 -1\ng Wall\nf 5 6 7\n");
      fo.close();
    }
    double dx = 0, dy = 0, dz = 0;
    check(MeshImport::objExtent(obj, dx, dy, dz, &e) && std::abs(dy - 2) < 1e-9, "OBJ size in its own units");
    ms.clear();
    const bool okObj = MeshImport::readObj(obj, 1000, true, ms, &e);
    check(okObj && ms.size() == 2 && ms[0].name == "Floor" && ms[1].name == "Wall", QString("OBJ groups become parts: %1").arg(ms.size()));
    if (okObj && ms.size() == 2) {
      double ztop = -1e9;
      for (const gp_Pnt& p : ms[1].pts) ztop = std::max(ztop, p.Z());
      check(std::abs(ztop - 2000) < 1e-6, QString("OBJ in metres with Y up stands up: top %1").arg(ztop));
    }
  }
  kitTest(outDir, check, out, false);
  out << (fails ? "SELFTEST FAILED " : "SELFTEST PASSED ") << fails << "\n";
  log << (fails ? "SELFTEST FAILED " : "SELFTEST PASSED ") << fails << "\n";
  return fails ? 1 : 0;
}

// Times each step of reading a DXF plan (for finding what makes big drawings slow): --bench-dxf file.dxf
static int benchDxf(const QString& path) {
  QTextStream out(stdout);
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    out << "cannot open " << path << "\n";
    return 1;
  }
  QElapsedTimer t;
  t.start();
  QByteArray raw = f.readAll();
  out << "read          " << t.restart() << " ms, " << raw.size() / 1024 << " KB\n";
  double unit = Plan::fileUnit(raw);
  PlanData pd;
  QString err;
  bool ok = Plan::parse(raw, unit > 0 ? unit : 1, pd, &err);
  int segs = 0, texts = 0;
  for (const PlanLayer& L : pd.layers) {
    texts += L.texts.size();
    for (const PlanGroup& g : L.groups) segs += g.segs.size();
  }
  out << "plan parse    " << t.restart() << " ms, ok " << ok << ", " << pd.layers.size() << " layers, " << segs << " segments, "
      << texts << " texts, " << pd.closed.size() << " closed\n";
  QPointF c = pd.bounds.center();
  pd.snap(c, 50, {});
  out << "snap index    " << t.restart() << " ms\n";
  for (int i = 0; i < 200; ++i) pd.snap(c + QPointF(i * 37.0, i * 23.0), 50, {});
  out << "200 snaps     " << t.restart() << " ms\n";
  QVector<Seg> loop;
  bool got = pd.loopAt(c + QPointF(300, 300), {}, loop);
  out << "loopAt        " << t.restart() << " ms, found " << got << "\n";
  FileIO::DxfResult r;
  bool shapes = FileIO::importDxf(path, r, &err);
  out << "solid outlines " << t.restart() << " ms, ok " << shapes << ", " << r.loops.size() << " loops\n";
  return 0;
}

// An error inside one command must not close the whole program: catch it where Qt hands out events,
// tell the user and carry on (the work is also backed up every 2 minutes).
static QPointer<MainWindow> gMain;
class SafeApp : public QApplication {
public:
  using QApplication::QApplication;
  bool notify(QObject* o, QEvent* e) override {
    try {
      return QApplication::notify(o, e);
    } catch (const Standard_Failure& f) {
      report(QString::fromUtf8(f.DynamicType()->Name()) + ": " + QString::fromUtf8(f.GetMessageString()));
    } catch (const std::bad_alloc&) {
      report("หน่วยความจำไม่พอ");
    } catch (const std::exception& x) {
      report(QString::fromUtf8(x.what()));
    } catch (...) {
      report("ไม่ทราบสาเหตุ");
    }
    return false;
  }
  static void report(const QString& what) {
    fprintf(stderr, "error caught: %s\n", what.toUtf8().constData());
    if (gMain) {
      QString w = what;
      QTimer::singleShot(0, gMain.data(), [w] {
        if (gMain) gMain->reportError(w);
      });
    }
  }
};

// every colour tool icon on one sheet (to review the icon set)
static int iconSheet(const QString& out) {
  QStringList names = toolIconNames();
  names.sort();
  const int cell = 92, px = 48, cols = 10;
  int rows = (int(names.size()) + cols - 1) / cols;
  QImage img(cols * cell, rows * cell, QImage::Format_ARGB32);
  img.fill(QColor(0xf3f4f6));
  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);
  int i = 0;
  for (const QString& n : names) {
    QString svg = toolIconSvg(n);
    if (svg.isEmpty()) continue;
    int x = (i % cols) * cell, y = (i / cols) * cell;
    QSvgRenderer r(svg.toUtf8());
    r.render(&p, QRectF(x + (cell - px) / 2.0, y + 8, px, px));
    p.setPen(QColor(0x30343b));
    p.drawText(QRect(x, y + px + 12, cell, 20), Qt::AlignCenter, n);
    ++i;
  }
  p.end();
  return img.save(out) ? 0 : 1;
}

int changMain(int argc, char** argv) {
  QStringList args;
  for (int i = 1; i < argc; ++i) args << QString::fromLocal8Bit(argv[i]);
  bool test = args.contains("--selftest");
  if (args.contains("--kittest")) qputenv("QT_QPA_PLATFORM", "offscreen");
  if (args.contains("--bench-dxf") || args.contains("--icons")) qputenv("QT_QPA_PLATFORM", "offscreen");
  if (test) qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication::setAttribute(Qt::AA_DontCreateNativeWidgetSiblings);
#ifdef _WIN32
  // turn crashes inside the geometry kernel (access violations, divide by zero) into errors we can catch
  OSD::SetSignal(Standard_False);
#endif
  SafeApp app(argc, argv);
  // --edition cad|maker picks the program when testing one build as the other
  if (int ei = args.indexOf("--edition"); ei >= 0 && ei + 1 < args.size())
    Edition::set(args[ei + 1] == "maker" ? Edition::Maker : Edition::Cad);
  app.setApplicationName(Edition::appId());
  app.setOrganizationName(Edition::appId());
  app.setApplicationDisplayName(Edition::name());
  app.setApplicationVersion(CHANGCAD_VERSION);
  for (const char* f : {":/fonts/IBMPlexSansThai-Regular.ttf", ":/fonts/IBMPlexSansThai-Medium.ttf", ":/fonts/IBMPlexSansThai-SemiBold.ttf"}) QFontDatabase::addApplicationFont(f);
  if (int bi = args.indexOf("--bench-dxf"); bi >= 0 && bi + 1 < args.size()) return benchDxf(args[bi + 1]);
  if (int ii = args.indexOf("--icons"); ii >= 0 && ii + 1 < args.size()) return iconSheet(args[ii + 1]);
  if (int ki = args.indexOf("--kittest"); ki >= 0 && ki + 1 < args.size()) {
    MatLib::get().init();
    QTextStream out(stdout);
    int fails = 0;
    kitTest(args[ki + 1], [&](bool ok, const QString& what) { out << (ok ? "ok   " : "FAIL ") << what << "\n"; out.flush(); fails += !ok; }, out, true);
    out << (fails ? "KITS FAILED " : "KITS PASSED ") << fails << "\n";
    return fails ? 1 : 0;
  }
  // --export IN.ccad OUT.ext: open a job and export it without the window (dae, dxf = 3D solids (--faces: 3D faces), ifc,
  // glb, obj, stl, step, igs)
  if (int xi = args.indexOf("--export"); xi >= 0 && xi + 2 < args.size()) {
    MatLib::get().init();
    QTextStream out(stdout);
    QFile f(args[xi + 1]);
    Model m;
    QString e;
    if (!f.open(QIODevice::ReadOnly) || !m.fromJson(QJsonDocument::fromJson(f.readAll()).object(), &e)) {
      out << "cannot open " << args[xi + 1] << " " << e << "\n";
      return 1;
    }
    m.rebuild();
    const QString to = args[xi + 2];
    QString ext = QFileInfo(to).suffix().toLower();
    if (ext == "dxf") ext = args.contains("--faces") ? "dxf3d" : "dxfsolid";  // AutoCAD solids, or SketchUp faces
    if (ext == "igs") ext = "iges";
    if (ext == "stp") ext = "step";
    bool ok = FileIO::exportModel(m, to, ext, {}, &e, args.contains("--assembled"));
    if (ok && ext == "ccsu") ok = MeshImport::writeSketchUpExtension(QFileInfo(to).absolutePath() + "/ChangCAD-SketchUp.rbz", &e);
    out << (ok ? "exported " : "FAILED ") << to << " " << e << "\n";
    return ok ? 0 : 1;
  }
  if (test) {
    int i = args.indexOf("--selftest");
    QString dir = i + 1 < args.size() && !args[i + 1].startsWith("--") ? args[i + 1] : QDir::tempPath() + "/changcad-selftest";
    return selftest(dir);
  }
  app.setStyle("Fusion");
  app.setStyleSheet(kStyle);

  MainWindow w;
  gMain = &w;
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
  bool opensFile = false;
  for (const QString& a : args) opensFile |= !a.startsWith("--") && a.endsWith(".ccad", Qt::CaseInsensitive);
  if (demo.isEmpty() && shot.isEmpty() && !opensFile && !args.contains("--no-restore"))
    QTimer::singleShot(300, &w, [&w] { w.checkAutosave(); });
  // --family: the window / door set editor opened over the window (to look at it)
  if (args.contains("--family"))
    QTimer::singleShot(900, &w, [&w] {
      Build::VentFamily x = Build::ventFamilies().value(0);
      x.v.gls = Build::GlassSpec::make(2, "6+12+6", 0).store();
      x.h = 900, x.sill = 900;
      w.familyEditor(x);
    });
  // --glide-test: a view button glides there (half way after a moment, there at the end), printed
  if (args.contains("--glide-test"))
    QTimer::singleShot(1500, &w, [&w] {
      Viewer* v = w.findChild<Viewer*>();
      if (!v) return;
      auto dir = [v] {
        gp_Dir e(0, 0, 1), u(0, 0, 1);
        v->viewDirs(e, u);
        return QString("%1,%2,%3").arg(e.X(), 0, 'f', 2).arg(e.Y(), 0, 'f', 2).arg(e.Z(), 0, 'f', 2);
      };
      fprintf(stderr, "glide start %s\n", qPrintable(dir()));
      v->setViewDir(1);
      fprintf(stderr, "glide 0ms %s\n", qPrintable(dir()));
      QTimer::singleShot(150, v, [dir] { fprintf(stderr, "glide 150ms %s\n", qPrintable(dir())); });
      QTimer::singleShot(600, v, [v, dir] {
        fprintf(stderr, "glide 600ms %s\n", qPrintable(dir()));
        v->setViewDir(0);
        // Shift + wheel button drag 200 px across on empty space: how far the view turned
        QTimer::singleShot(700, v, [v, dir] {
          fprintf(stderr, "orbit before %s\n", qPrintable(dir()));
          const QPointF a(30, 30);
          QMouseEvent p(QEvent::MouseButtonPress, a, v->mapToGlobal(a), Qt::MiddleButton, Qt::MiddleButton, Qt::ShiftModifier);
          QApplication::sendEvent(v, &p);
          for (int i = 1; i <= 10; ++i) {
            const QPointF b(30 + i * 20, 30);
            QMouseEvent m(QEvent::MouseMove, b, v->mapToGlobal(b), Qt::NoButton, Qt::MiddleButton, Qt::ShiftModifier);
            QApplication::sendEvent(v, &m);
            v->repaint();
          }
          const QPointF b(230, 30);
          QMouseEvent r(QEvent::MouseButtonRelease, b, v->mapToGlobal(b), Qt::MiddleButton, Qt::NoButton, Qt::ShiftModifier);
          QApplication::sendEvent(v, &r);
          v->repaint();
          fprintf(stderr, "orbit after %s (width %d)\n", qPrintable(dir()), v->width());
          qApp->quit();
        });
      });
    });
  int ti = args.indexOf("--tool");
  if (ti >= 0 && ti + 1 < args.size()) {
    int t = args[ti + 1].toInt();
    QTimer::singleShot(400, &w, [&w, t] { w.chooseTool(Tool(t)); });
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
  // --select n: part n selected after loading, its settings in the panel (for checking pictures)
  if (int bi = args.indexOf("--select"); bi >= 0 && bi + 1 < args.size()) {
    const int id = args[bi + 1].toInt();
    QTimer::singleShot(1800, &w, [&w, id] { w.pickPart(id); });
  }
  // --look ex,ey,ez,tx,ty,tz,width: a fixed camera (for checking pictures)
  if (int li = args.indexOf("--look"); li >= 0 && li + 1 < args.size()) {
    const QStringList q = args[li + 1].split(',');
    // --cut z: and cut level at z, the part above it taken away
    const int ci = args.indexOf("--cut");
    const double cz = ci >= 0 && ci + 1 < args.size() ? args[ci + 1].toDouble() : 1e18;
    if (q.size() == 7)
      QTimer::singleShot(3200, &w, [&w, q, cz] {
        if (Viewer* v = w.findChild<Viewer*>()) {
          if (cz < 1e17) v->setCustomSection(gp_Pln(gp_Pnt(0, 0, cz), gp_Dir(0, 0, 1)), true);
          QApplication::processEvents();
          QThread::msleep(500);
          QApplication::processEvents();
          v->lookAt(gp_Pnt(q[0].toDouble(), q[1].toDouble(), q[2].toDouble()), gp_Pnt(q[3].toDouble(), q[4].toDouble(), q[5].toDouble()), q[6].toDouble());
        }
      });
  }
  if (!shot.isEmpty()) {
    QTimer::singleShot(args.contains("--look") ? 4200 : 2500, &w, [&w, shot] {
      QApplication::processEvents();
      QThread::msleep(400);
      QApplication::processEvents();
      QPixmap pm = w.screen()->grabWindow(0, w.x(), w.y(), w.width(), w.height());
      pm.save(shot);
      QApplication::quit();
    });
  }
  return app.exec();
}
