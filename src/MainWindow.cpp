// ChangCAD - main window.
#include "MainWindow.h"
#include "ToyKit.h"
#include "Edition.h"
#include "Build.h"
#include <TopLoc_Location.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include "Alu.h"

#include "FileIO.h"
#include "Materials.h"
#include "Plan.h"
#include "IconArt.h"
#include <QElapsedTimer>
#include <QPointer>

#include <QAction>
#include <QActionGroup>
#include <QHash>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QAbstractSpinBox>
#include <QGroupBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QWheelEvent>
#include <QLabel>
#include <QLockFile>
#include <QSaveFile>
#include <QDateTime>
#include <QDir>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QScrollBar>
#include <QScrollArea>
#include <QSettings>
#include <QSlider>
#include <QStackedWidget>
#include <QShortcut>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStyle>
#include <QSvgRenderer>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <BRepBndLib.hxx>
#include <gp_Quaternion.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <functional>

// ---------------------------------------------------------------- icons (24x24 stroke paths)
static const QMap<QString, QString>& iconPaths() {
  static const QMap<QString, QString> I{
      {"select", "M6 3l13 8-6 1.6L9.6 19z"},
      {"rect", "M4 6h16v12H4z"},
      {"circle", "M20 12a8 8 0 1 1-16 0a8 8 0 1 1 16 0"},
      {"poly", "M12 3.5l7.4 4.25v8.5L12 20.5l-7.4-4.25v-8.5z"},
      {"line", "M4 19 9 8h6a5 5 0 0 1 5 5v6"},
      {"push", "M3 15l9 4.5 9-4.5-9-4.5zM12 13V3M8.5 6.5 12 3l3.5 3.5"},
      {"revolve", "M12 2v20M9 4h6M9 4c0 3-3 4-3 8s3 5 3 8h6c0-3 3-4 3-8s-3-5-3-8"},
      {"fillet", "M4 20V11a7 7 0 0 1 7-7h9M4 20h3M20 4v3"},
      {"chamfer", "M4 20V10l6-6h10M4 20h3M20 4v3"},
      {"shell", "M4 8l8-4 8 4v8l-8 4-8-4zM7 9.5l5-2.5 5 2.5v5l-5 2.5-5-2.5z"},
      {"measure", "M3 16 16 3l5 5L8 21zM7 12l2 2M10 9l2 2M13 6l2 2"},
      {"paint", "M12 3a9 9 0 1 0 0 18c1.1 0 2-.9 2-2 0-1.3-1.2-1.6-1.2-3 0-1.1.9-2 2-2H17a4 4 0 0 0 4-4c0-3.9-4-7-9-7zM7.5 11.5h.01M10 7.5h.01M15 7.5h.01"},
      {"wall", "M3 6h18v12H3zM3 10h18M3 14h18M9 6v4M15 10v4M9 14v4"},
      {"door", "M6 21V3h12v18M3 21h18M15 12v1"},
      {"window", "M4 4h16v16H4zM12 4v16M4 12h16"},
      {"roof", "M2 12 12 4l10 8M5 10v10h14V10"},
      {"stair", "M3 20h5v-5h5v-5h5V5h3"},
      {"room", "M4 4h16v16H4zM4 10h7v10"},
      {"profile", "M4 4h16v16H4zM10 4v3h4V4M10 20v-3h4v3M4 10h3v4H4M20 10h-3v4h3"},
      {"frame", "M3 3h18v18H3zM7 7h10v10H7zM3 3l4 4M21 3l-4 4M3 21l4-4M21 21l-4-4"},
      {"miter", "M3 17h18v3H3zM8 17l9-9M14 5l5 5"},
      {"sash", "M3 4h18v16H3zM12 4v16M9 11v2M15 11v2"},
      {"glass", "M4 4h16v16H4zM8 15l7-7M8 10l2-2"},
      {"cut", "M3 6h18M3 12h12M3 18h8M18 12v6M15 15h6"},
      {"gear", "M12 2.5v3M12 18.5v3M2.5 12h3M18.5 12h3M5.3 5.3l2.1 2.1M16.6 16.6l2.1 2.1M5.3 18.7l2.1-2.1M16.6 7.4l2.1-2.1M17.2 12a5.2 5.2 0 1 1-10.4 0a5.2 5.2 0 1 1 10.4 0"},
      {"shaft", "M2 10h5v4H2zM7 8h10v8H7zM17 10h5v4h-5z"},
      {"hole", "M8 3h8M8 21h8M8 6l8 2M8 10l8 2M8 14l8 2M8 18l8 2"},
      {"bolt", "M7 3h10l2 4H5zM10 7v14h4V7M10 11h4M10 15h4"},
      {"bearing", "M21 12a9 9 0 1 1-18 0a9 9 0 1 1 18 0M15 12a3 3 0 1 1-6 0a3 3 0 1 1 6 0"},
      {"spring", "M6 3h12M6 21h12M6 6l12 2-12 2 12 2-12 2 12 2-12 2"},
      {"handle", "M7 4v16M7 7h5a5 5 0 0 1 0 10H7"},
      {"lid", "M4 11h16v9H4zM4 8l14-4 1 3"},
      {"text", "M5 19 12 5l7 14M8 14h8"},
      {"loft", "M4 19c4 0 4-14 8-14s4 14 8 14M4 19h16"},
      {"divider", "M4 4h16v16H4zM12 4v16M4 12h8"},
      {"wheel", "M21 12a9 9 0 1 1-18 0a9 9 0 1 1 18 0M15 12a3 3 0 1 1-6 0a3 3 0 1 1 6 0M12 3v6M12 15v6M3 12h6M15 12h6"},
      {"brick", "M3 10h18v9H3zM6 7h3v3H6zM15 7h3v3h-3z"},
      {"joint", "M15 12a3 3 0 1 1-6 0a3 3 0 1 1 6 0M12 9V3M14.5 13.5l5 5"},
      {"snap", "M7 3v18M7 6h6l4 4-4 1H7"},
      {"pip", "M8 12a4 4 0 1 0 8 0a4 4 0 1 0-8 0M2 12h3M19 12h3"},
      {"ball", "M21 12a9 9 0 1 1-18 0a9 9 0 1 1 18 0M3 12c3 2.5 15 2.5 18 0M9 6.5a3 2 -30 0 1 3-1.5"},
      {"grille", "M3 5h18v14H3zM7 9l2-1.2 2 1.2v2.3l-2 1.2-2-1.2zM13 9l2-1.2 2 1.2v2.3l-2 1.2-2-1.2zM10 13.5l2-1.2 2 1.2v2.3l-2 1.2-2-1.2z"},
      {"reinf", "M6 3h12v18H6zM9.5 6h5v12h-5z"},
      {"arm", "M3 3v18M3 10h4M7 7v6M7 10h14M17 8v4"},
      {"cutaround", "M3 6h18v12H3zM9 3h6v18H9z"},
      {"angle", "M5 3v18h15v-4H9V3zM7 7.5h.01M14 19h.01"},
      {"safe", "M12 3l8 3v6c0 5-3.5 8-8 9-4.5-1-8-4-8-9V6zM9 12l2 2 4-4"},
      {"menu", "M4 6h16M4 12h16M4 18h16"},
      {"undo", "M9 14 4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3"},
      {"redo", "M15 14l5-5-5-5M20 9H10a6 6 0 0 0 0 12h3"},
      {"save", "M5 3h11l3 3v15H5zM8 3v5h8V3M8 21v-7h8v7"},
      {"fit", "M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"},
      {"ws_arch", "M3 11l9-7 9 7M5 10v10h14V10M10 20v-6h4v6"},
      {"ws_alu", "M4 3h16v18H4zM12 3v18M8 10v4"},
      {"ws_goods", "M5 8h11v8a4 4 0 0 1-4 4H9a4 4 0 0 1-4-4zM16 10h2a2 2 0 0 1 0 4h-2M8 3v2M12 3v2"},
      {"ws_toy", "M3 16v-4l2-4h9l4 4h3v4zM5.5 17a1.5 1.5 0 1 0 3 0a1.5 1.5 0 1 0-3 0M15.5 17a1.5 1.5 0 1 0 3 0a1.5 1.5 0 1 0-3 0"},
      {"sketch", "M4 20l4-1L19 8l-3-3L5 16zM14 7l3 3"},
      {"import", "M12 3v12M7 10l5 5 5-5M4 21h16"},
      {"move", "M12 3v18M3 12h18M9 6l3-3 3 3M9 18l3 3 3-3M6 9l-3 3 3 3M18 9l3 3-3 3"},
      {"rotate", "M20 12a8 8 0 1 1-2.4-5.7M20 4v5h-5M12 12h.01"},
      {"mirror", "M12 2v3M12 8v3M12 14v3M12 20v2M9 6L3 18h6zM15 6l6 12h-6z"},
      {"cutout", "M3 3h18v18H3zM8 8h8v8H8zM8 8l8 8M16 8l-8 8"},
      {"mate", "M4 4h7v7H4zM13 13h7v7h-7zM7.5 11v6.5H13"},
      {"jrev", "M12 3v18M4.5 10.5a7.5 3.5 0 0 0 15 0M16.5 7.5l3 3-3.5 1"},
      {"jslide", "M3 18h18M7 8h7v6H7zM16.5 11H21M19 9l2 2-2 2"},
      {"jfix", "M7 11V8a5 5 0 0 1 10 0v3M5 11h14v10H5zM12 15v2"},
      {"couple", "M13 9a5 5 0 1 1-10 0a5 5 0 1 1 10 0M21 15.5a4 4 0 1 1-8 0a4 4 0 1 1 8 0M8 4v2M8 12v2M17 10.5v2M17 18.5v2"},
      {"play", "M7 4l13 8-13 8z"},
      {"pause", "M7 4h3.5v16H7zM13.5 4H17v16h-3.5z"},
      {"restart", "M4 4v6h6M4.6 10A8 8 0 1 1 6 16.5"},
      {"explode", "M9 9h6v6H9zM4 4l3 3M20 4l-3 3M4 20l3-3M20 20l-3-3"},
      {"column", "M8 4h8v16H8zM5 4h14M5 20h14M8 9h8"},
      {"tcol", "M3 8h6v8H3zM15 8h6v8h-6zM9.5 7h5v10h-5zM3 12h6M15 12h6"},
      {"beam", "M2 8h20v5H2zM5 13v8M19 13v8M2 10.5h20"},
      {"scol", "M7 3v18M17 3v18M7 12h10M5 3h4M15 3h4M5 21h4M15 21h4"},
      {"sbeam", "M4 5h16M4 19h16M12 5v14"},
      {"plate", "M4 5h16v14H4zM7.5 8.5h1M15.5 8.5h1M7.5 15.5h1M15.5 15.5h1"},
      {"weld", "M15 3v18M19 3v18M3 9h12M3 15h12M12 7l3 2-3 2M12 13l3 2-3 2"},
      {"slab", "M3 10l9-5 9 5-9 5zM3 10v3l9 5 9-5v-3"},
      {"drop", "M2 8h6v6h8V8h6M2 8v4h6M22 8v4h-6M8 14v3h8v-3"},
      {"curtain", "M3 3h18v18H3zM9 3v18M15 3v18M3 12h18"},
      {"acp", "M6 4h14v14H6zM6 4 3 7v14h14l3-3M3 7h3"},
      {"sheet", "M3 18h12l5-5V5M3 18V8M15 18V6l5-1"},
      {"copy", "M8 8h12v12H8zM4 16V4h12"},
      {"trash", "M4 7h16M10 11v6M14 11v6M5 7l1 13h12l1-13M9 7V4h6v3"},
      {"layers", "M12 3 3 8l9 5 9-5zM3 12l9 5 9-5M3 16l9 5 9-5"},
      {"planicon", "M3 3h18v18H3zM3 9h18M9 9v12M15 3v6"},
  };
  return I;
}

static QPixmap renderPath(const QString& d, const QColor& c, int px) {
  QString svg = QString("<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 24 24'><path d='%1' fill='none' stroke='%2' "
                        "stroke-width='1.8' stroke-linecap='round' stroke-linejoin='round'/></svg>")
                    .arg(d, c.name());
  QSvgRenderer r(svg.toUtf8());
  QPixmap pm(px * 2, px * 2);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  r.render(&p);
  p.end();
  pm.setDevicePixelRatio(2);
  return pm;
}

static QPixmap renderSvg(const QString& svg, int px) {
  QSvgRenderer r(svg.toUtf8());
  QPixmap pm(px * 2, px * 2);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  r.render(&p);
  p.end();
  pm.setDevicePixelRatio(2);
  return pm;
}

// tool icons: shaded colour pictures (IconArt) where there is one, otherwise a dark line drawing
static QIcon icon(const QString& name, int px = 24) {
  QIcon ic;
  QString art = toolIconSvg(name);
  if (!art.isEmpty()) {
    QPixmap pm = renderSvg(art, px);
    for (QIcon::Mode md : {QIcon::Normal, QIcon::Active, QIcon::Selected})
      for (QIcon::State st : {QIcon::Off, QIcon::On}) ic.addPixmap(pm, md, st);
    return ic;
  }
  QString d = iconPaths().value(name, iconPaths()["select"]);
  QPixmap pm = renderPath(d, QColor(0x3a4049), px);
  for (QIcon::Mode md : {QIcon::Normal, QIcon::Active, QIcon::Selected})
    for (QIcon::State st : {QIcon::Off, QIcon::On}) ic.addPixmap(pm, md, st);
  ic.addPixmap(renderPath(d, QColor(0xb3b7c0), px), QIcon::Disabled, QIcon::Off);
  return ic;
}

// line icon for the dark application bar
static QIcon lightIcon(const QString& name, int px) {
  QString d = iconPaths().value(name, iconPaths()["select"]);
  QIcon ic(renderPath(d, QColor(0xe4e7eb), px));
  ic.addPixmap(renderPath(d, QColor(0x6b727c), px), QIcon::Disabled, QIcon::Off);
  return ic;
}

QIcon mwIcon(const QString& name, int px) { return icon(name, px); }

static QIcon logoIcon(int px) {
  // ChangCAD: a blue tile with a cube · ChangMaker: an orange tile with a toy brick
  QString svg = Edition::maker()
                    ? QString("<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 34 34'><rect width='34' height='34' rx='9' fill='#ff6a1a'/>"
                              "<path d='M17 9 28 14.5 17 20 6 14.5Z' fill='#ffd23e'/><path d='M6 14.5v7.5L17 27.5V20Z' fill='#fff' opacity='.95'/>"
                              "<path d='M28 14.5v7.5L17 27.5V20Z' fill='#fff' opacity='.7'/>"
                              "<ellipse cx='13' cy='13' rx='2.6' ry='1.4' fill='#e8a800'/><rect x='10.4' y='10.6' width='5.2' height='2.4' fill='#e8a800'/><ellipse cx='13' cy='10.6' rx='2.6' ry='1.4' fill='#ffe066'/>"
                              "<ellipse cx='21' cy='13' rx='2.6' ry='1.4' fill='#e8a800'/><rect x='18.4' y='10.6' width='5.2' height='2.4' fill='#e8a800'/><ellipse cx='21' cy='10.6' rx='2.6' ry='1.4' fill='#ffe066'/>"
                              "<ellipse cx='17' cy='16' rx='2.6' ry='1.4' fill='#e8a800'/><rect x='14.4' y='13.6' width='5.2' height='2.4' fill='#e8a800'/><ellipse cx='17' cy='13.6' rx='2.6' ry='1.4' fill='#ffe066'/></svg>")
                    : QString("<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 34 34'><rect width='34' height='34' rx='9' fill='#2546f0'/>"
                              "<path d='M17 6 27 11.5 17 17 7 11.5Z' fill='#ffc82e'/><path d='M7 11.5v11L17 28V17Z' fill='#fff' opacity='.9'/>"
                              "<path d='M27 11.5v11L17 28V17Z' fill='#fff' opacity='.6'/></svg>");
  QSvgRenderer r(svg.toUtf8());
  QPixmap pm(px * 2, px * 2);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  r.render(&p);
  p.end();
  pm.setDevicePixelRatio(2);
  return QIcon(pm);
}

static QString fmt(double v) {
  QString s = QString::number(v, 'f', 2);
  while (s.contains('.') && (s.endsWith('0') || s.endsWith('.'))) s.chop(1);
  return s == "-0" ? "0" : s;
}

// ---------------------------------------------------------------- workspaces
namespace {
struct WsTool {
  const char* icon;
  const char* label;
  Tool tool;
  bool ready;
  const char* tip;
};
struct Ws {
  const char* id;
  const char* name;
  const char* icon;
  const char* mat;
  double grid, extent, snap;
  QVector<WsTool> tools;
};
const QVector<Ws>& allWorkspaces() {
  static const QVector<Ws> W{
      {"arch", "สถาปัตย์", "ws_arch", "plaster", 1000, 20000, 50,
       {{"column", "เสา", Tool::Column, true, ""},
        {"tcol", "เสาเอ็น", Tool::TieCol, true, ""},
        {"beam", "คาน", Tool::Beam, true, ""},
        {"scol", "เสาเหล็ก", Tool::SteelCol, true, ""},
        {"sbeam", "คานเหล็ก", Tool::SteelBeam, true, ""},
        {"plate", "เพลท", Tool::Plate, true, ""},
        {"weld", "เชื่อม", Tool::Weld, true, ""},
        {"slab", "พื้น", Tool::Slab, true, ""},
        {"drop", "ดรอปพื้น", Tool::Drop, true, ""},
        {"roof", "หลังคา", Tool::Roof, true, ""},
        {"wall", "ผนัง", Tool::Wall, true, ""},
        {"stair", "บันได", Tool::Stair, true, ""},
        {"spiral", "บันไดวน", Tool::Spiral, true, ""},
        {"doorset", "ประตูหน้าต่าง", Tool::DoorWin, true, ""},
        {"clad", "หุ้มคอมโพสิต", Tool::Clad, true, ""}}},
      {"alu", "อลูมิเนียม", "ws_alu", "alu_white", 10, 1500, 1,
       {{"profile", "โปรไฟล์", Tool::AluProfile, true, ""},
        {"proflib", "คลังหน้าตัด", Tool::ProfLib, true, ""},
        {"corner", "ต่อมุม", Tool::Corner, true, ""},
        {"curtain", "Curtain wall", Tool::Curtain, true, ""},
        {"glass", "กระจก", Tool::Glass, true, ""},
        {"doorset", "ชุดประตูหน้าต่าง", Tool::DoorWin, true, ""},
        {"divide", "แบ่งช่อง", Tool::Divide, true, ""},
        {"notch", "บาก", Tool::Notch, true, ""},
        {"drill", "เจาะรู", Tool::Drill, true, ""},
        {"plate", "เพลท", Tool::Plate, true, ""},
        {"reinf", "เหล็กเสริม", Tool::Reinf, true, ""},
        {"angle", "เหล็กฉาก", Tool::Angle, true, ""},
        {"wind", "ตรวจแรงลม", Tool::Wind, true, ""},
        {"cutlist", "รายการผลิต", Tool::CutList, true, ""}}},
      {"sheet", "งานแผ่น", "acp", "acp_silver", 10, 1500, 1,
       {{"acp", "คอมโพสิต", Tool::Panel, true, ""},
        {"sheet", "แผ่นชีท", Tool::Sheet, true, ""},
        {"clad", "หุ้มคอมโพสิต", Tool::Clad, true, ""},
        {"arm", "ขาเหล็ก", Tool::Arm, true, ""},
        {"cutaround", "ตัดหลบ", Tool::CutAround, true, ""},
        {"drill", "เจาะรู", Tool::Drill, true, ""},
        {"plate", "เพลท", Tool::Plate, true, ""},
        {"cutlist", "รายการผลิต", Tool::CutList, true, ""}}},
      {"mech", "เครื่องกล", "gear", "alu_raw", 10, 200, 1,
       {{"gear", "เฟือง", Tool::Gear, true, "วางเฟืองฟันอินโวลูต แก้จำนวนฟันและโมดูลในแผงค่า"},
        {"hole", "รูเจาะ", Tool::Hole, true, "คลิกบนหน้าชิ้นงานเพื่อเจาะรู (H)"},
        {"shaft", "เพลา", Tool::Select, false, "เพลาขั้นบันได ร่องลิ่ม · มาในรอบถัดไป"},
        {"bolt", "น็อต", Tool::Select, false, "คลังน็อต สกรู แหวน · มาในรอบถัดไป"},
        {"bearing", "ลูกปืน", Tool::Select, false, "ลูกปืนตามเบอร์ เช่น 6204 · มาในรอบถัดไป"},
        {"spring", "สปริง", Tool::Select, false, "สปริงขด · มาในรอบถัดไป"}}},
      {"toy", "ของเล่น", "ws_toy", "abs_red", 10, 200, 1,
       {{"rccar", "รถบังคับ", Tool::Select, false, "รถบังคับประกอบเอง: รถยนต์ สิบล้อ มอเตอร์ไซค์ แมคโคร · เลือกแผงวงจร (รีโมท / Wi-Fi / บลูทูธ) ได้ชิ้นพิมพ์ 3 มิติ รายการของซื้อ ผังต่อสาย วิธีประกอบ และโค้ด Arduino"},
        {"brick", "ตัวต่อ", Tool::Brick, true, "คลิกเพื่อวางตัวต่อ ปรับจำนวนปุ่มในแผงค่า"},
        {"wheel", "ล้อ+เพลา", Tool::Select, false, "ล้อพร้อมเพลาและระยะเผื่อ · มาในรอบถัดไป"},
        {"joint", "ข้อต่อ", Tool::Select, false, "บานพับ ลูกหมาก · มาพร้อมหน้าประกอบ"},
        {"snap", "สแนปล็อก", Tool::Select, false, "เขี้ยวล็อกกดติด · มาในรอบถัดไป"},
        {"pip", "ขยับในชิ้นเดียว", Tool::Select, false, "พิมพ์ 3D ครั้งเดียวขยับได้ · มาในรอบถัดไป"},
        {"ball", "ลูกบอล", Tool::Select, false, "ลูกกลมตั้งขนาดได้ บอกน้ำหนักตามเส้นพลาสติกและ infill · แบ่งสองซีกพิมพ์ไม่ต้องใช้ซัพพอร์ต · มีค่าลูกแก่นเปตอง"},
        {"grille", "ตะแกรง", Tool::Select, false, "ตะแกรงซิ่ง: รังผึ้ง ข้าวหลามตัด รูกลม ร่องยาว พร้อมขอบและรูยึด"},
        {"safe", "ตรวจปลอดภัย", Tool::Select, false, "หาชิ้นเล็กและมุมแหลม · มาในรอบถัดไป"}}},
      {"goods", "ของใช้", "ws_goods", "ceramic", 10, 200, 1,
       {{"shell", "เปลือกบาง", Tool::Shell, true, "คลิกหน้าที่จะเปิด แล้วพิมพ์ความหนาผนัง"},
        {"handle", "หูจับ", Tool::Select, false, "หูจับตามเส้นทาง · มาในรอบถัดไป"},
        {"lid", "ฝา", Tool::Select, false, "แยกฝาพร้อมบ่าสวม · มาในรอบถัดไป"},
        {"text", "ตัวอักษร", Tool::Select, false, "ตัวอักษรนูน/จม · มาในรอบถัดไป"},
        {"loft", "ผิวโค้ง", Tool::Select, false, "ต่อผิวโค้งระหว่าง 2 รูป · มาในช่วงที่ 4"},
        {"divider", "แบ่งช่อง", Tool::Select, false, "แบ่งช่องในกล่อง · มาในรอบถัดไป"},
        {"ball", "ลูกบอล", Tool::Select, false, "ลูกกลมตั้งขนาดได้ บอกน้ำหนักตามเส้นพลาสติกและ infill · แบ่งสองซีกพิมพ์ไม่ต้องใช้ซัพพอร์ต"},
        {"grille", "ตะแกรง", Tool::Select, false, "ตะแกรง: รังผึ้ง ข้าวหลามตัด รูกลม ร่องยาว พร้อมขอบและรูยึด"}}},
  };
  return W;
}
// the workspaces of this program (ChangCAD or ChangMaker), in tab order
const QVector<Ws>& workspaces() {
  static const QVector<Ws> W = [] {
    QVector<Ws> v;
    for (const Ws& w : allWorkspaces())
      if (Edition::has(QString::fromUtf8(w.id))) v << w;
    return v;
  }();
  return W;
}
const Ws& wsById(const QString& id) {
  for (const Ws& w : workspaces()) if (id == w.id) return w;
  for (const Ws& w : workspaces()) if (Edition::wsDefault() == w.id) return w;
  return workspaces()[0];
}
}  // namespace

// The mouse wheel over a number box or a list in the side panel scrolls the panel; it changes the value only
// after the box was clicked (no more sizes changing by themselves while scrolling)
namespace {
class WheelGuard : public QObject {
public:
  using QObject::QObject;
  // the number box or list a widget belongs to (a number box's text field is its child)
  static QWidget* box(QObject* o) {
    QWidget* w = qobject_cast<QWidget*>(o);
    for (int i = 0; w && i < 2; ++i, w = w->parentWidget())
      if (qobject_cast<QAbstractSpinBox*>(w) || qobject_cast<QComboBox*>(w)) return w;
    return nullptr;
  }
  bool eventFilter(QObject* o, QEvent* e) override {
    switch (e->type()) {
      case QEvent::MouseButtonPress:
        if (QWidget* b = box(o)) b->setProperty("wheelOk", true);
        break;
      case QEvent::FocusOut:
        if (QWidget* b = box(o)) b->setProperty("wheelOk", false);
        break;
      case QEvent::Wheel:
        if (QWidget* b = box(o)) {
          if (b->property("wheelOk").toBool() && b->hasFocus()) break;
          if (QWidget* p = b->parentWidget()) QCoreApplication::sendEvent(p, e);
          return true;
        }
        break;
      default:
        break;
    }
    return false;
  }
};
}  // namespace

// ---------------------------------------------------------------- construction
MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  qApp->installEventFilter(new WheelGuard(this));
  setWindowIcon(logoIcon(32));
  QWidget* root = new QWidget;
  root->setObjectName("root");
  QVBoxLayout* v = new QVBoxLayout(root);
  v->setContentsMargins(0, 0, 0, 0);
  v->setSpacing(0);
  headerW = buildHeader();
  // the header picks short labels when the window is narrow, so it must not hold the window wide
  headerW->setMinimumWidth(640);
  v->addWidget(headerW);
  // the ribbon scrolls sideways (mouse wheel) when the window is narrower than all its tools
  ribbonScroll = new QScrollArea;
  ribbonScroll->setObjectName("ribbonScroll");
  ribbonScroll->setFrameShape(QFrame::NoFrame);
  ribbonScroll->setWidgetResizable(true);
  ribbonScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  ribbonScroll->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  ribbonScroll->setWidget(buildRibbon());
  ribbonScroll->setFixedHeight(ribbonScroll->widget()->sizeHint().height());
  ribbonScroll->viewport()->installEventFilter(this);
  v->addWidget(ribbonScroll);
  QSplitter* sp = new QSplitter(Qt::Horizontal);
  sp->setHandleWidth(4);  // wide enough to take with the mouse: drag it to make the side panels wider
  sp->addWidget(buildLeft());
  sp->addWidget(buildCenter());
  sp->addWidget(buildRight());
  sp->setStretchFactor(0, 0);
  sp->setStretchFactor(1, 1);
  sp->setStretchFactor(2, 0);
  sp->setSizes({240, 1000, 320});
  sp->setCollapsible(1, false);
  v->addWidget(sp, 1);
  v->addWidget(buildTimeline());
  setCentralWidget(root);
  applyToolNames();  // names under the icons in the chosen language, panels included

  view->setModel(&model);
  view->onAsmEdit = [this](const QString& what, std::function<void()> edit) { asmChange(what, std::move(edit)); };
  connect(view, &Viewer::commit, this, &MainWindow::onCommit);
  connect(view, &Viewer::appendShape, this, &MainWindow::onAppendShape);
  connect(view, &Viewer::editLast, this, &MainWindow::onEditLast);
  connect(view, &Viewer::commitMany, this, &MainWindow::onCommitMany);
  connect(view, &Viewer::toolSettingsChanged, this, [this] { fillProps(); });
  connect(view, &Viewer::pickMany, this, &MainWindow::onPickMany);
  connect(view, &Viewer::contextAt, this, &MainWindow::viewMenu);
  view->onDetach = [this](int body, const TopoDS_Shape& piece) { return detachPiece(body, piece); };
  // Move / Rotate: the piece clicked goes on its own (a mullion, one bracket, one ACP sheet); the whole part goes when
  // it was selected first (or grouped)
  view->tp["mv.piece"] = 1;
  connect(view, &Viewer::divideAt, this, &MainWindow::onDivide);
  connect(view, &Viewer::editFeature, this, [this](Feature g, QString what) {
    if (!model.feat(g.id)) return;
    pushUndo();
    *model.feat(g.id) = g;
    rebuild();
    const Feature* f = model.feat(g.id);
    if (f && !f->err.isEmpty()) toast(f->err, true);
    else toast(what + " · Ctrl+Z ย้อนได้");
    if (view->cwSelF == g.id) {
      view->showCwSel();
      fillProps();
    }
  });
  connect(view, &Viewer::transomPicked, this, [this] { fillProps(); });
  connect(view, &Viewer::stretchMember, this, &MainWindow::onStretch);
  connect(view, &Viewer::stretchFace, this, [this](int body, gp_Pnt p, gp_Dir d, double dist) {
    int idx = -1;
    Feature nf;
    QString what;
    if (!Build::stretchByFace(model, body, p, d, dist, idx, nf, &what)) {
      toast(what, true);
      return;
    }
    pushUndo();
    model.feats[idx] = nf;
    rebuild();
    const Feature* f = model.feat(nf.id);
    if (f && !f->err.isEmpty()) toast(f->err, true);
    else toast(what + " · Ctrl+Z ย้อนได้");
  });
  connect(view, &Viewer::planMoved, this, &MainWindow::onPlanMoved);
  connect(view, &Viewer::addDim, this, [this](Dim d) {
    pushUndo();
    model.dims.push_back(d);
    view->showDims();
    view->update();
    setTitle();
    if (undoBtn) undoBtn->setEnabled(true);
    fillProps();
  });
  connect(view, &Viewer::bodyPicked, this, &MainWindow::selectBody);
  connect(view, &Viewer::paintBody, this, [this](int id) { paintBody(id, curMat); });
  connect(view, &Viewer::hint, this, [this](const QString& t, const QString& s) {
    hintTitle->setText(t + ":");
    hintText->setText(s);
  });
  connect(view, &Viewer::status, this, [this](const QString& s) {
    statusText->setStyleSheet("color:#2546f0;font-weight:600");
    statusText->setText(s);
  });
  view->installEventFilter(this);

  // keyboard shortcuts (single keys like Fusion / SketchUp)
  auto sc = [&](const QKeySequence& k, std::function<void()> f) {
    QShortcut* s = new QShortcut(k, this);
    s->setContext(Qt::WindowShortcut);
    connect(s, &QShortcut::activated, this, f);
  };
  sc(QKeySequence::Undo, [this] { undo(); });
  sc(QKeySequence::Redo, [this] { redo(); });
  sc(QKeySequence("Ctrl+Y"), [this] { redo(); });
  sc(QKeySequence::Save, [this] { save(false); });
  sc(QKeySequence("Ctrl+Shift+S"), [this] { save(true); });
  sc(QKeySequence::Open, [this] { open(); });
  sc(QKeySequence::New, [this] { newDoc(); });
  sc(QKeySequence("Ctrl+I"), [this] { importFile(); });
  sc(QKeySequence("Ctrl+E"), [this] { exportFile("step"); });
  sc(QKeySequence("R"), [this] { setTool(Tool::Rect); });
  sc(QKeySequence("C"), [this] { setTool(Tool::Circle); });
  sc(QKeySequence("L"), [this] { setTool(Tool::Line); });
  sc(QKeySequence("P"), [this] { setTool(Tool::Push); });
  sc(QKeySequence("F"), [this] { setTool(Tool::Fillet); });
  sc(QKeySequence("S"), [this] { setTool(Tool::Stretch); });
  sc(QKeySequence("Shift+X"), [this] { setTool(Tool::Section); });
  sc(QKeySequence(Qt::Key_F7), [this] {
    if (gridAct) gridAct->toggle();
  });
  sc(QKeySequence("H"), [this] { setTool(Tool::Hole); });
  sc(QKeySequence("X"), [this] {
    if (!asmStage) setTool(Tool::Cut);
  });
  sc(QKeySequence("W"), [this] { setTool(Tool::Wall); });
  sc(QKeySequence("B"), [this] { setTool(Tool::Paint); });
  sc(QKeySequence("M"), [this] { setTool(Tool::Move); });
  sc(QKeySequence("G"), [this] { setTool(Tool::Move); });
  sc(QKeySequence("Ctrl+C"), [this] {
    if (!asmStage) setTool(Tool::Copy);
  });
  sc(QKeySequence("Q"), [this] {
    if (!asmStage) setTool(Tool::Rotate);
  });
  sc(QKeySequence("Ctrl+A"), [this] {
    if (asmStage) return;
    QVector<int> all;
    for (const Body& b : model.bodies)
      if (model.bodyShown(b) && model.shape.contains(b.id)) all.push_back(b.id);
    setSelection(all);
  });
  sc(QKeySequence("D"), [this] {
    if (!asmStage) setTool(Tool::Measure);
  });
  sc(QKeySequence("Shift+M"), [this] {
    if (!asmStage) setTool(Tool::Mirror);
  });
  sc(QKeySequence("Space"), [this] { setTool(Tool::Select); });
  sc(QKeySequence("Ctrl+0"), [this] { view->fitAll(); });
  sc(QKeySequence("Ctrl+G"), [this] {
    if (!asmStage) groupSelection();
  });
  sc(QKeySequence("Ctrl+Shift+G"), [this] {
    if (!asmStage) ungroupSelection();
  });

  MatLib::get().init();
  curMat = defaultMat();
  setWorkspace(Edition::wsDefault());
  fillMaterials();
  rebuild();
  setTool(Tool::Select);
  setTitle();
  initAutosave();
}

MainWindow::~MainWindow() {
  Model::busyTick = nullptr;
  Model::stepTick = nullptr;
  delete autosaveLock;
}

// ---------------------------------------------------------------- automatic backup
void MainWindow::initAutosave() {
  autosaveDir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/autosave";
  if (!QDir().mkpath(autosaveDir)) return;
  autosaveTag = QString::number(QCoreApplication::applicationPid());
  autosaveLock = new QLockFile(autosaveDir + "/run-" + autosaveTag + ".lock");
  autosaveLock->setStaleLockTime(0);  // a lock is only stale when its program is gone
  autosaveLock->tryLock(0);
  autosaveTimer = new QTimer(this);
  connect(autosaveTimer, &QTimer::timeout, this, [this] { autosave(); });
  autosaveTimer->start(2 * 60 * 1000);
}

void MainWindow::autosave() {
  if (autosaveTag.isEmpty() || !dirty || (model.feats.isEmpty() && model.plans.isEmpty())) return;
  try {
    QSaveFile f(autosaveDir + "/work-" + autosaveTag + ".ccad");
    if (!f.open(QIODevice::WriteOnly)) return;
    f.write(QJsonDocument(model.toJson()).toJson(QJsonDocument::Compact));
    if (!f.commit()) return;
    QFile p(autosaveDir + "/work-" + autosaveTag + ".path");
    if (p.open(QIODevice::WriteOnly)) p.write(filePath.toUtf8());
  } catch (...) {
  }
}

void MainWindow::dropAutosave() {
  if (autosaveTag.isEmpty()) return;
  QFile::remove(autosaveDir + "/work-" + autosaveTag + ".ccad");
  QFile::remove(autosaveDir + "/work-" + autosaveTag + ".path");
}

void MainWindow::checkAutosave() {
  if (autosaveTag.isEmpty()) return;
  QDir d(autosaveDir);
  // locks left by runs that ended without a backup (closed by the system): nothing to restore
  for (const QFileInfo& fi : d.entryInfoList({"run-*.lock"}, QDir::Files)) {
    const QString tag = fi.completeBaseName().mid(4);
    if (tag == autosaveTag || QFile::exists(autosaveDir + "/work-" + tag + ".ccad")) continue;
    QLockFile lk(fi.absoluteFilePath());
    lk.setStaleLockTime(0);
    if (lk.tryLock(0)) lk.unlock();  // unlock removes the file
  }
  QFileInfoList found;
  for (const QFileInfo& fi : d.entryInfoList({"work-*.ccad"}, QDir::Files, QDir::Time)) {
    QString tag = fi.completeBaseName().mid(5);
    if (tag == autosaveTag) continue;
    QLockFile lk(autosaveDir + "/run-" + tag + ".lock");
    lk.setStaleLockTime(0);
    if (!lk.tryLock(0)) continue;  // that program is still open
    lk.unlock();
    found.push_back(fi);
  }
  if (found.isEmpty()) return;
  const QFileInfo last = found.first();
  const QString lastTag = last.completeBaseName().mid(5);
  QMessageBox box(QMessageBox::Question, Edition::name(),
                  QString("ครั้งก่อนโปรแกรมปิดไปโดยงานยังไม่ได้บันทึก\nมีงานที่สำรองไว้อัตโนมัติเมื่อ %1\n\nเปิดงานนั้นกลับมาไหม")
                      .arg(last.lastModified().toString("d/M/yyyy HH:mm")),
                  QMessageBox::NoButton, this);
  QPushButton* yes = box.addButton("เปิดงานที่สำรองไว้", QMessageBox::AcceptRole);
  box.addButton("ไม่ต้อง", QMessageBox::RejectRole);
  box.setDefaultButton(yes);
  box.exec();
  const auto r = box.clickedButton() == yes ? QMessageBox::Yes : QMessageBox::No;
  QString orig;
  QFile p(autosaveDir + "/work-" + lastTag + ".path");
  if (p.open(QIODevice::ReadOnly)) orig = QString::fromUtf8(p.readAll());
  p.close();
  if (r == QMessageBox::Yes && openFile(last.absoluteFilePath())) {
    filePath = orig;
    dirty = true;
    setTitle();
    // keep it as this run's backup until the work is saved
    QFile::remove(autosaveDir + "/work-" + autosaveTag + ".ccad");
    QFile::rename(last.absoluteFilePath(), autosaveDir + "/work-" + autosaveTag + ".ccad");
    toast("เปิดงานที่สำรองไว้แล้ว · กด Ctrl+S เพื่อบันทึก");
  }
  for (const QFileInfo& fi : found) {
    QString tag = fi.completeBaseName().mid(5);
    QFile::remove(fi.absoluteFilePath());
    QFile::remove(autosaveDir + "/work-" + tag + ".path");
    QFile::remove(autosaveDir + "/run-" + tag + ".lock");
  }
}

void MainWindow::reportError(const QString& what) {
  static bool inside = false;
  if (inside) return;
  inside = true;
  QFile log(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/errors.log");
  if (log.open(QIODevice::Append)) log.write(QString("%1  %2\n").arg(QDateTime::currentDateTime().toString(Qt::ISODate), what).toUtf8());
  try {
    view->cancel();
  } catch (...) {
  }
  toast("คำสั่งนี้ทำไม่สำเร็จ (" + what.left(80) + ") · ยกเลิกให้แล้ว งานเดิมยังอยู่ ควรกด Ctrl+S บันทึก", true);
  inside = false;
}

// short names under the tool icons (like a CAD ribbon): English, or Thai shortened so neighbours never touch
static QString toolNameEn(const QString& ic) {
  static const QHash<QString, QString> m = {
      {"select", "Select"},   {"rect", "Rect"},        {"circle", "Circle"},    {"poly", "Polygon"},    {"line", "Line"},
      {"push", "Push/Pull"},  {"revolve", "Revolve"},  {"fillet", "Fillet"},    {"chamfer", "Chamfer"}, {"shell", "Shell"},
      {"cutout", "Cut"},      {"move", "Move"},        {"copy", "Copy"},        {"rotate", "Rotate"},   {"mirror", "Mirror"},
      {"stretch", "Stretch"}, {"trash", "Delete"},     {"paint", "Material"},   {"measure", "Measure"}, {"mate", "Mate"},
      {"jrev", "Pivot"},      {"jslide", "Slide"},     {"jfix", "Fix"},         {"couple", "Couple"},   {"restart", "Reset"},
      {"play", "Play"},       {"column", "Column"},    {"tcol", "Tie col"},     {"beam", "Beam"},       {"scol", "St. col"},
      {"sbeam", "St. beam"},  {"plate", "Plate"},      {"weld", "Weld"},        {"slab", "Slab"},       {"drop", "Drop"},
      {"wall", "Wall"},       {"stair", "Stair"},      {"spiral", "Spiral"},    {"doorset", "Door/Win"}, {"clad", "Clad"},
      {"profile", "Profile"}, {"proflib", "Library"},  {"corner", "Corner"},    {"curtain", "Curtain"}, {"glass", "Glass"},
      {"divide", "Divide"},   {"acp", "ACP"},          {"sheet", "Sheet"},      {"notch", "Notch"},     {"drill", "Drill"},
      {"wind", "Wind"},       {"cutlist", "Cut list"}, {"gear", "Gear"},        {"hole", "Hole"},       {"shaft", "Shaft"},
      {"bolt", "Bolt"},       {"bearing", "Bearing"},  {"spring", "Spring"},    {"handle", "Handle"},   {"lid", "Lid"},
      {"text", "Text"},       {"loft", "Loft"},        {"divider", "Divider"},  {"brick", "Brick"},     {"wheel", "Wheel"},
      {"joint", "Joint"},     {"snap", "Snap fit"},    {"pip", "In-place"},     {"safe", "Safety"},     {"truss", "Truss"},
      {"purlin", "Purlin"},   {"roof", "Roof"},        {"gutter", "Gutter"},    {"section", "Section"}, {"reinf", "Reinforce"},
      {"angle", "Angle"},     {"arm", "Arm"},          {"cutaround", "Around"}, {"rccar", "RC car"},
      {"ball", "Ball"},       {"grille", "Grille"}};
  return m.value(ic);
}
static QString toolNameTh(const QString& ic, const QString& full) {
  static const QHash<QString, QString> m = {
      {"doorset", "ชุดบาน"},  {"clad", "หุ้ม ACP"},    {"curtain", "Curtain"}, {"wind", "แรงลม"},  {"cutlist", "รายการ"},
      {"pip", "ขยับในชิ้น"},   {"safe", "ปลอดภัย"},    {"jrev", "หมุนแกน"},    {"poly", "หลายมุม"}, {"proflib", "คลังหน้าตัด"}};
  QString s = m.value(ic);
  if (s.isEmpty()) s = full;
  return s.remove(' ');
}
static QString groupNameEn(const QString& th) {
  static const QHash<QString, QString> m = {{"เลือก", "Select"},     {"ร่าง", "Draw"},          {"สร้าง", "Create"},
                                           {"แต่ง", "Detail"},       {"แก้ไข", "Modify"},       {"วัสดุ", "Material"},
                                           {"ตรวจสอบ", "Inspect"},  {"จัดวาง", "Place"},       {"ข้อต่อ", "Joints"},
                                           {"ขับเคลื่อน", "Drive"},  {"จำลองการทำงาน", "Simulate"}};
  return m.value(th, th);
}

// the text under one ribbon button for the current setting (0 icons only, 1 Thai, 2 English)
void MainWindow::applyToolName(QToolButton* b) {
  const QString ic = b->property("ic").toString(), full = b->property("full").toString();
  if (toolLabels == 0 || full.isEmpty()) {
    b->setToolButtonStyle(Qt::ToolButtonIconOnly);
    if (!full.isEmpty()) b->setText(full);
    b->setMinimumWidth(0);
    b->setMaximumWidth(QWIDGETSIZE_MAX);
    return;
  }
  QString t = toolLabels == 2 ? toolNameEn(ic) : QString();
  if (t.isEmpty()) t = toolNameTh(ic, full);
  QFont f = b->font();
  f.setPixelSize(11);
  const QFontMetrics fm(f);
  const int maxW = 56;
  if (fm.horizontalAdvance(t) > maxW) t = fm.elidedText(t, Qt::ElideRight, maxW);
  b->setText(t);
  b->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
  const int w = std::clamp(fm.horizontalAdvance(t) + 8, 40, maxW + 8);
  b->setMinimumWidth(w);
  b->setMaximumWidth(w);
}

QToolButton* MainWindow::toolButton(const QString& ic, const QString& label, Tool t, const QString& key) {
  QToolButton* b = new QToolButton;
  b->setObjectName("tb");
  b->setIcon(icon(ic, 28));
  b->setIconSize(QSize(28, 28));
  b->setText(label);
  b->setProperty("ic", ic);
  b->setProperty("full", label);
  applyToolName(b);
  b->setCheckable(true);
  b->setAutoRaise(true);
  b->setCursor(Qt::PointingHandCursor);
  b->setToolTip(toolTipFor(t, label, key));
  b->setProperty("key", key);
  b->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
  b->setProperty("tool", int(t));
  connect(b, &QToolButton::clicked, this, [this, t] { setTool(t); });
  return b;
}

QWidget* MainWindow::buildHeader() {
  QWidget* top = new QWidget;
  top->setObjectName("headerWrap");
  QVBoxLayout* tv = new QVBoxLayout(top);
  tv->setContentsMargins(0, 0, 0, 0);
  tv->setSpacing(0);

  // dark application bar: file menu, name, undo/redo, file name, import / export
  QWidget* h = new QWidget;
  h->setObjectName("header");
  QHBoxLayout* l = new QHBoxLayout(h);
  l->setContentsMargins(6, 3, 8, 3);
  l->setSpacing(2);
  auto hdrBtn = [&](const QString& ic, const QString& tip) {
    QToolButton* b = new QToolButton;
    b->setObjectName("hdr");
    b->setIcon(lightIcon(ic, 18));
    b->setIconSize(QSize(18, 18));
    b->setToolTip(tip);
    b->setCursor(Qt::PointingHandCursor);
    return b;
  };

  QToolButton* menuBtn = hdrBtn("menu", "ไฟล์");
  menuBtn->setPopupMode(QToolButton::InstantPopup);
  QMenu* m = new QMenu(menuBtn);
  m->addAction("งานใหม่", this, [this] { newDoc(); }, QKeySequence::New);
  m->addAction("เปิดงาน…", this, [this] { open(); }, QKeySequence::Open);
  m->addAction("บันทึก", this, [this] { save(false); }, QKeySequence::Save);
  m->addAction("บันทึกเป็น…", this, [this] { save(true); }, QKeySequence("Ctrl+Shift+S"));
  m->addSeparator();
  m->addAction("นำเข้า DXF / STEP / IGES / STL / SketchUp…", this, [this] { importFile(); }, QKeySequence("Ctrl+I"));
  m->addAction("นำเข้าแปลน CAD (DXF) เป็นเส้นช่วยวาด…", this, [this] {
    QString path = QFileDialog::getOpenFileName(this, "นำเข้าแปลน", QString(), "DXF (*.dxf)");
    if (!path.isEmpty()) importPlan(path);
  });
  QMenu* work=m->addMenu("โครงเหล็กและผนังกระจก");
  work->addAction("ปรับความยาวและหน้าตัดหลายชิ้น…",this,[this]{workshop();});
  work->addAction("ยืด / ตัดให้ถึงผิวชิ้นสุดท้าย…",this,[this]{workshop(1);});
  work->addAction("เพลทปลายพร้อมน็อต…",this,[this]{workshop(2);});
  work->addAction("ผูกผนังกับแนวคาน…",this,[this]{workshop(3);});
  work->addAction("ยกเลิกการผูกแนว…",this,[this]{workshop(4);});
  work->addAction("ตรวจปริมาตรชนกัน…",this,[this]{checkInterference();});
  QMenu* ex = m->addMenu("ส่งออก");
  ex->addAction("Excel · รายการผลิตและแผนตัด (.xlsx)",this,[this]{exportWorkbook();});
  ex->addAction("BIM · IFC4 (.ifc)",this,[this]{exportFile("ifc");});
  ex->addAction("STEP (.step) – ส่งต่อโปรแกรม CAD", this, [this] { exportFile("step"); });
  ex->addAction("IGES (.igs)", this, [this] { exportFile("iges"); });
  ex->addAction("STL (.stl) – พิมพ์ 3D", this, [this] { exportFile("stl"); });
  ex->addAction("AutoCAD / CAD · โซลิด 3 มิติ (.dxf) – ทำงานต่อได้ ตำแหน่งตรงเดิม", this, [this] { exportFile("dxfsolid"); });
  ex->addAction("SketchUp · ส่วนเสริม ChangCAD (.ccsu) – กลุ่ม + Tag ตามชนิด หน้าตัดดันดึงต่อได้", this, [this] { exportFile("ccsu"); });
  ex->addAction("SketchUp · COLLADA (.dae) – ชิ้นละกลุ่ม เป็นโซลิด", this, [this] { exportFile("dae"); });
  ex->addAction("SketchUp Pro · DXF ผิว 3 มิติ (.dxf)", this, [this] { exportFile("dxf3d"); });
  ex->addAction("OBJ + วัสดุ (.obj)", this, [this] { exportFile("obj"); });
  ex->addAction("GLB + วัสดุ (.glb)", this, [this] { exportFile("glb"); });
  ex->addAction("BREP (.brep)", this, [this] { exportFile("brep"); });
  ex->addSeparator();
  ex->addAction("รูปด้านพร้อมเบอร์ชิ้น ตามมุมมองนี้ (PDF / DXF)", this, [this] { exportFab(false, false); });
  ex->addAction("แบบผลิตทีละเบอร์ชิ้น 3 ด้าน + ขนาด (PDF)", this, [this] { exportFab(true, false); });
  ex->addSeparator();
  ex->addAction("แผ่นคลี่คอมโพสิต / แผ่นชีท (DXF) – ส่งตัด CNC", this, [this] { exportFlat(0); });
  m->addAction("บันทึกภาพหน้าจอ (PNG)…", this, [this] { saveImage(); });
  m->addSeparator();
  {
    QMenu* nm = m->addMenu("ชื่อใต้ไอคอนเครื่องมือ");
    toolLabels = std::clamp(QSettings().value("ui/toolLabels", 2).toInt(), 0, 2);
    QActionGroup* ng = new QActionGroup(nm);
    const char* opts[] = {"ไม่แสดง (ไอคอนอย่างเดียว)", "ภาษาไทย (ย่อ)", "English (short)"};
    for (int i = 0; i < 3; ++i) {
      QAction* a = nm->addAction(QString::fromUtf8(opts[i]));
      a->setCheckable(true);
      a->setChecked(toolLabels == i);
      ng->addAction(a);
      connect(a, &QAction::triggered, this, [this, i] {
        toolLabels = i;
        QSettings().setValue("ui/toolLabels", i);
        applyToolNames();
      });
    }
  }
  {
    // easy on the eyes: a calmer turn of the view, and view changes that glide instead of jumping
    QMenu* cm = m->addMenu("มุมมองสบายตา (ไม่มึนหัว)");
    QSettings st;
    const int sp = std::clamp(st.value("view/orbit", 1).toInt(), 0, 2);
    const bool gl = st.value("view/glide", true).toBool();
    static const double speeds[] = {0.55, 0.8, 1.0};
    QActionGroup* sg = new QActionGroup(cm);
    const char* names[] = {"หมุนมุมมองช้า (สบายตาสุด)", "หมุนมุมมองปกติ", "หมุนมุมมองเร็ว (แบบเดิม)"};
    for (int i = 0; i < 3; ++i) {
      QAction* a = cm->addAction(QString::fromUtf8(names[i]));
      a->setCheckable(true);
      a->setChecked(i == sp);
      sg->addAction(a);
      connect(a, &QAction::triggered, this, [this, i] {
        QSettings().setValue("view/orbit", i);
        view->setComfort(speeds[i], QSettings().value("view/glide", true).toBool());
      });
    }
    cm->addSeparator();
    QAction* g = cm->addAction("เปลี่ยนมุมมองแบบเลื่อนนุ่ม (ไม่กระโดด)");
    g->setCheckable(true);
    g->setChecked(gl);
    g->setToolTip("ปุ่ม บน / หน้า / ขวา / พอดีจอ และลูกบาศก์: ภาพค่อยๆ เลื่อนไป 0.3 วินาที ตาตามทันว่าหันไปทางไหน");
    connect(g, &QAction::toggled, this, [this](bool on) {
      QSettings().setValue("view/glide", on);
      view->setComfort(speeds[std::clamp(QSettings().value("view/orbit", 1).toInt(), 0, 2)], on);
    });
  }
  QAction* steps = m->addAction("แสดงแถบขั้นตอนด้านล่าง");
  steps->setCheckable(true);
  showSteps = QSettings().value("ui/steps", false).toBool();
  steps->setChecked(showSteps);
  connect(steps, &QAction::toggled, this, [this](bool on) {
    showSteps = on;
    QSettings().setValue("ui/steps", on);
    if (bottomStack) bottomStack->setVisible(asmStage || showSteps);
  });
  {
    QAction* mk = m->addAction("แสดงเบอร์ Fab บนชิ้นงาน");
    mk->setCheckable(true);
    mk->setToolTip("เบอร์ชิ้นงานตามรายการผลิต (A1, B2 ...) บนเสา ทรานซัม เหล็กฉาก โปรไฟล์ · ชี้เมาส์หรือคลิกชิ้นงานก็ขึ้นเบอร์");
    connect(mk, &QAction::toggled, this, [this](bool on) {
      marksOn = on;
      showMarkLabels();
      toast(on ? "แสดงเบอร์ Fab บนชิ้นงานแล้ว · ชี้เมาส์ที่ชิ้นงานเพื่อดูเบอร์ ขนาด และความยาว" : "ซ่อนเบอร์ Fab แล้ว (ชี้เมาส์ยังขึ้นเบอร์)");
    });
  }
  gridAct = m->addAction("แสดงเส้นกริด\tF7");
  gridAct->setCheckable(true);
  gridAct->setChecked(QSettings().value("ui/grid", true).toBool());
  connect(gridAct, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("ui/grid", on);
    if (view) view->setGridShown(on);
    toast(on ? "เปิดเส้นกริดแล้ว · กด F7 เพื่อปิด" : "ปิดเส้นกริดแล้ว · กด F7 เพื่อเปิด");
  });
  m->addSeparator();
  m->addAction("ออกจากโปรแกรม", this, [this] { close(); });
  menuBtn->setMenu(m);
  l->addWidget(menuBtn);
  l->addSpacing(4);

  QLabel* logo = new QLabel;
  logo->setPixmap(logoIcon(22).pixmap(22, 22));
  l->addWidget(logo);
  l->addSpacing(4);
  QLabel* brand = new QLabel(Edition::name());
  brand->setObjectName("brand");
  l->addWidget(brand);
  brandLbl = brand;
  l->addSpacing(10);
  QFrame* sep = new QFrame;
  sep->setObjectName("hsep");
  sep->setFixedSize(1, 18);
  l->addWidget(sep);
  l->addSpacing(6);

  QToolButton* saveBtn = hdrBtn("save", "บันทึก (Ctrl+S)");
  connect(saveBtn, &QToolButton::clicked, this, [this] { save(false); });
  l->addWidget(saveBtn);
  undoBtn = hdrBtn("undo", "ย้อนกลับ (Ctrl+Z)");
  connect(undoBtn, &QToolButton::clicked, this, [this] { undo(); });
  redoBtn = hdrBtn("redo", "ทำซ้ำ (Ctrl+Y)");
  connect(redoBtn, &QToolButton::clicked, this, [this] { redo(); });
  l->addWidget(undoBtn);
  l->addWidget(redoBtn);

  l->addStretch(1);
  fileLbl = new QLabel("งานใหม่");
  fileLbl->setObjectName("fileLbl");
  l->addWidget(fileLbl);
  l->addStretch(1);

  impBtn = new QToolButton;
  impBtn->setObjectName("hdrBtn");
  impBtn->setIcon(lightIcon("import", 16));
  impBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  impBtn->setText("นำเข้า");
  impBtn->setCursor(Qt::PointingHandCursor);
  impBtn->setToolTip("นำเข้า DXF / STEP / IGES / STL / SketchUp (.dae .obj) (Ctrl+I)");
  connect(impBtn, &QToolButton::clicked, this, [this] { importFile(); });
  l->addWidget(impBtn);
  l->addSpacing(6);
  expBtn = new QToolButton;
  expBtn->setObjectName("hdrAccent");
  expBtn->setText("ส่งออก 3D");
  expBtn->setCursor(Qt::PointingHandCursor);
  expBtn->setPopupMode(QToolButton::InstantPopup);
  expBtn->setMenu(ex);
  expBtn->setToolTip("ส่งออก STEP / IGES / STL / OBJ / GLB / แผ่นคลี่ DXF");
  l->addWidget(expBtn);
  tv->addWidget(h);

  // trade tabs (like the SOLID / SURFACE / SHEET METAL tabs of big CAD programs)
  QWidget* bar = new QWidget;
  bar->setObjectName("wsbar");
  QHBoxLayout* bl = new QHBoxLayout(bar);
  bl->setContentsMargins(8, 0, 8, 0);
  bl->setSpacing(0);
  wsGroup = new QButtonGroup(this);
  wsGroup->setExclusive(true);
  for (const Ws& w : workspaces()) {
    QToolButton* b = new QToolButton;
    b->setObjectName("wstab");
    b->setText(QString::fromUtf8(w.name));
    b->setCheckable(true);
    b->setCursor(Qt::PointingHandCursor);
    b->setProperty("ws", QString(w.id));
    b->setToolTip(QString("เครื่องมือเฉพาะงาน%1").arg(QString::fromUtf8(w.name)));
    wsGroup->addButton(b);
    bl->addWidget(b);
    QString id = w.id;
    connect(b, &QToolButton::clicked, this, [this, id] {
      if (model.ws != id) {
        model.ws = id;
        dirty = true;
        setWorkspace(id);
      }
    });
  }
  bl->addStretch(1);
  tv->addWidget(bar);
  return top;
}

// a panel's name under its icons opens a menu of every tool in it (the same tools, with names and keys)
static void fillPanelMenu(QMenu* menu, QLayout* row) {
  menu->clear();
  for (int i = 0; row && i < row->count(); ++i) {
    QToolButton* b = qobject_cast<QToolButton*>(row->itemAt(i)->widget());
    if (!b) continue;
    QString text = b->text();
    if (!b->isEnabled()) text += "  (เร็วๆ นี้)";
    QAction* a = menu->addAction(b->icon(), text);
    QString key = b->property("key").toString();
    if (!key.isEmpty()) {
      a->setShortcut(QKeySequence(key));
      a->setShortcutContext(Qt::WidgetShortcut);  // shows the key only; the window's own shortcuts do the work
    }
    a->setEnabled(b->isEnabled());
    a->setCheckable(b->isCheckable());
    a->setChecked(b->isChecked());
    QPointer<QToolButton> pb(b);
    QObject::connect(a, &QAction::triggered, b, [pb] {
      if (pb) pb->click();
    });
  }
}

static QToolButton* panelLabel(const QString& text, QLayout* row) {
  QToolButton* lab = new QToolButton;
  lab->setObjectName("grpLabel");
  lab->setText(text);
  lab->setProperty("th", text);
  lab->setCursor(Qt::PointingHandCursor);
  lab->setPopupMode(QToolButton::InstantPopup);
  QMenu* menu = new QMenu(lab);
  QObject::connect(menu, &QMenu::aboutToShow, lab, [menu, row] { fillPanelMenu(menu, row); });
  lab->setMenu(menu);
  return lab;
}

QString MainWindow::wsLabelText() const {
  const Ws& w = wsById(model.ws);
  if (toolLabels == 2) {
    static const QHash<QString, QString> en = {
        {"arch", "Architecture"}, {"alu", "Aluminium"}, {"mech", "Mechanical"}, {"sheet", "Sheet work"}, {"goods", "Products"}, {"toy", "Toys"}};
    const QString e = en.value(QString::fromUtf8(w.id));
    if (!e.isEmpty()) return e;
  }
  return QString("งาน%1").arg(QString::fromUtf8(w.name));
}

void MainWindow::applyToolNames() {
  for (QToolButton* b : findChildren<QToolButton*>("tb")) applyToolName(b);
  for (QToolButton* g : findChildren<QToolButton*>("grpLabel")) {
    const QString th = g->property("th").toString();
    if (!th.isEmpty()) g->setText(toolLabels == 2 ? groupNameEn(th) : th);
  }
  if (wsLabel) wsLabel->setText(wsLabelText());
  if (ribbonScroll && ribbonScroll->widget()) {
    ribbonScroll->widget()->adjustSize();
    ribbonScroll->setFixedHeight(ribbonScroll->widget()->sizeHint().height());
  }
  fitRibbonLater();
}

QWidget* MainWindow::buildRibbon() {
  QWidget* host = new QWidget;
  host->setObjectName("ribbon");
  QHBoxLayout* hl = new QHBoxLayout(host);
  hl->setContentsMargins(8, 4, 8, 2);
  hl->setSpacing(0);

  // design / assemble switch, at the left of the toolbar
  stageDrop = new QToolButton;
  stageDrop->setObjectName("stageDrop");
  stageDrop->setIcon(icon("push", 28));
  stageDrop->setIconSize(QSize(28, 28));
  stageDrop->setText("ออกแบบ");
  stageDrop->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
  stageDrop->setPopupMode(QToolButton::InstantPopup);
  stageDrop->setCursor(Qt::PointingHandCursor);
  stageDrop->setToolTip("สลับหน้าออกแบบชิ้นงาน / ประกอบและจำลองการทำงาน");
  {
    QMenu* sm = new QMenu(stageDrop);
    QAction* a1 = sm->addAction(icon("push", 20), "ออกแบบชิ้นงาน", this, [this] { setStage(false); });
    QAction* a2 = sm->addAction(icon("mate", 20), "ประกอบ && จำลองการทำงาน", this, [this] { setStage(true); });
    a1->setCheckable(true);
    a2->setCheckable(true);
    connect(sm, &QMenu::aboutToShow, this, [this, a1, a2] {
      a1->setChecked(!asmStage);
      a2->setChecked(asmStage);
    });
    stageDrop->setMenu(sm);
  }
  hl->addWidget(stageDrop, 0, Qt::AlignTop);
  QFrame* sep = new QFrame;
  sep->setObjectName("vsep");
  sep->setFixedWidth(1);
  hl->addSpacing(6);
  hl->addWidget(sep);
  hl->addSpacing(2);

  QWidget* r = new QWidget;
  QHBoxLayout* l = new QHBoxLayout(r);
  l->setContentsMargins(0, 0, 0, 0);
  l->setSpacing(0);
  toolGroup = new QButtonGroup(this);
  toolGroup->setExclusive(false);
  auto group = [&](const QString& label, const QVector<QToolButton*>& btns, const QString& obj = "grp") {
    QFrame* g = new QFrame;
    g->setObjectName(obj);
    QVBoxLayout* gv = new QVBoxLayout(g);
    gv->setContentsMargins(6, 0, 6, 0);
    gv->setSpacing(0);
    QHBoxLayout* row = new QHBoxLayout;
    row->setSpacing(1);
    for (auto* b : btns) {
      row->addWidget(b);
      toolGroup->addButton(b);
      toolBtns.insert(Tool(b->property("tool").toInt()), b);
    }
    gv->addLayout(row);
    gv->addStretch(1);
    QToolButton* lab = panelLabel(label, row);
    gv->addWidget(lab, 0, Qt::AlignHCenter);
    addRibbonGroup(g, row, lab, label);
    l->addWidget(g);
    return g;
  };
  group("เลือก", {toolButton("select", "เลือก", Tool::Select, "Space")});
  group("ร่าง", {toolButton("rect", "สี่เหลี่ยม", Tool::Rect, "R"), toolButton("circle", "วงกลม", Tool::Circle, "C"),
                 toolButton("poly", "หลายเหลี่ยม", Tool::Poly), toolButton("line", "เส้น", Tool::Line, "L")});
  group("สร้าง", {toolButton("push", "ดึง / ดัน", Tool::Push, "P"), toolButton("revolve", "กลึง", Tool::Revolve)});
  group("แต่ง", {toolButton("fillet", "มน", Tool::Fillet, "F"), toolButton("chamfer", "ลบเหลี่ยม", Tool::Chamfer),
                 toolButton("shell", "เปลือก", Tool::Shell), toolButton("cutout", "ตัดเจาะ", Tool::Cut, "X")});

  wsFrame = new QFrame;
  wsFrame->setObjectName("grpW");
  QVBoxLayout* wv = new QVBoxLayout(wsFrame);
  wv->setContentsMargins(6, 0, 6, 0);
  wv->setSpacing(0);
  wsTools = new QHBoxLayout;
  wsTools->setSpacing(1);
  wv->addLayout(wsTools);
  wv->addStretch(1);
  wsLabel = panelLabel(QString(), wsTools);
  wv->addWidget(wsLabel, 0, Qt::AlignHCenter);
  addRibbonGroup(wsFrame, wsTools, wsLabel, QString());
  l->addWidget(wsFrame);

  {
    QFrame* g = group("แก้ไข", {toolButton("move", "ย้าย", Tool::Move, "M"), toolButton("copy", "คัดลอก", Tool::Copy, "Ctrl+C"),
                                toolButton("rotate", "หมุน", Tool::Rotate, "Q"), toolButton("mirror", "สะท้อน", Tool::Mirror, "Shift+M"),
                                toolButton("stretch", "ยืด/หด", Tool::Stretch, "S")});
    QToolButton* del = new QToolButton;
    del->setObjectName("tb");
    del->setIcon(icon("trash", 28));
    del->setIconSize(QSize(28, 28));
    del->setText("ลบ");
    del->setProperty("ic", "trash");
    del->setProperty("full", "ลบ");
    del->setProperty("key", "Delete");
    del->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    del->setAutoRaise(true);
    del->setCursor(Qt::PointingHandCursor);
    del->setToolTip("<table width=300><tr><td><b>ลบ</b> <span style='color:#7a7f87'>(Delete)</span><br>"
                    "ลบชิ้นงานที่เลือก · กด Ctrl+Z เอาคืนได้</td></tr></table>");
    connect(del, &QToolButton::clicked, this, [this] { deleteSelection(); });
    QLayout* gl = g->layout();
    for (int i = 0; i < gl->count(); ++i)
      if (QHBoxLayout* row = qobject_cast<QHBoxLayout*>(gl->itemAt(i)->layout())) {
        row->addWidget(del);
        break;
      }
  }
  group("วัสดุ", {toolButton("paint", "ใส่วัสดุ", Tool::Paint, "B")});
  group("ตรวจสอบ", {toolButton("measure", "วัดระยะ", Tool::Measure, "D"), toolButton("section", "ตัด Section", Tool::Section, "Shift+X")});
  l->addStretch(1);

  // assembly page toolbar
  QWidget* r2 = new QWidget;
  QHBoxLayout* l2 = new QHBoxLayout(r2);
  l2->setContentsMargins(0, 0, 0, 0);
  l2->setSpacing(0);
  l = l2;  // the group() helper adds to `l`
  group("เลือก", {toolButton("select", "เลือก", Tool::Select, "Space")});
  group("จัดวาง", {toolButton("move", "ย้าย / หมุน", Tool::Move, "G"), toolButton("mate", "ประกบ", Tool::Mate)});
  group("ข้อต่อ", {toolButton("jrev", "หมุนรอบแกน", Tool::JRevolve), toolButton("jslide", "เลื่อน", Tool::JSlide),
                   toolButton("jfix", "ยึดติด", Tool::JFix)});
  group("ขับเคลื่อน", {toolButton("couple", "ขบกัน", Tool::Couple)});
  {
    QFrame* g = new QFrame;
    g->setObjectName("grpW");
    QVBoxLayout* gv = new QVBoxLayout(g);
    gv->setContentsMargins(6, 0, 6, 0);
    gv->setSpacing(0);
    QHBoxLayout* row = new QHBoxLayout;
    row->setSpacing(1);
    playBtn = new QToolButton;
    playBtn->setObjectName("tb");
    playBtn->setIconSize(QSize(28, 28));
    playBtn->setAutoRaise(true);
    playBtn->setCursor(Qt::PointingHandCursor);
    playBtn->setToolTip("เล่น / หยุดการทำงานของเครื่อง");
    playBtn->setProperty("ic", "play");
    playBtn->setProperty("full", "เล่น/หยุด");
    connect(playBtn, &QToolButton::clicked, this, [this] { setPlaying(!playing); });
    QToolButton* rs = new QToolButton;
    rs->setObjectName("tb");
    rs->setIcon(icon("restart", 28));
    rs->setIconSize(QSize(28, 28));
    rs->setText("เริ่มใหม่");
    rs->setProperty("ic", "restart");
    rs->setProperty("full", "เริ่มใหม่");
    rs->setToolTip("กลับไปท่าเริ่มต้น");
    rs->setAutoRaise(true);
    rs->setCursor(Qt::PointingHandCursor);
    connect(rs, &QToolButton::clicked, this, [this] { resetMotion(); });
    row->addWidget(playBtn);
    row->addWidget(rs);
    gv->addLayout(row);
    gv->addStretch(1);
    QToolButton* lab = panelLabel("จำลองการทำงาน", row);
    gv->addWidget(lab, 0, Qt::AlignHCenter);
    addRibbonGroup(g, row, lab, "จำลองการทำงาน");
    l2->addWidget(g);
  }
  group("วัสดุ", {toolButton("paint", "ใส่วัสดุ", Tool::Paint, "B")});
  l2->addStretch(1);

  ribbonStack = new QStackedWidget;
  ribbonStack->addWidget(r);
  ribbonStack->addWidget(r2);
  ribbonStack->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  hl->addWidget(ribbonStack, 1);
  return host;
}

void MainWindow::rebuildWorkspaceGroup() {
  while (QLayoutItem* it = wsTools->takeAt(0)) {
    if (QWidget* w = it->widget()) {
      toolGroup->removeButton(qobject_cast<QAbstractButton*>(w));
      w->deleteLater();
    }
    delete it;
  }
  const Ws& w = wsById(model.ws);
  for (const WsTool& t : w.tools) {
    QToolButton* b = toolButton(t.icon, QString::fromUtf8(t.label), t.tool, t.tool == Tool::Wall ? "W" : t.tool == Tool::Hole ? "H" : QString());
    if (!t.ready) {
      QString kind = QString::fromUtf8(t.icon);
      QString tip = QString::fromUtf8(t.tip);
      tip.replace(" · มาในรอบถัดไป", "").replace(" · มาในช่วงที่ 4", "").replace(" · มาพร้อมหน้าประกอบ", "");
      b->setToolTip(QString("<table width=300><tr><td><b>%1</b><br>%2 · คลิกเพื่อวางทันทีแล้วปรับขนาดที่แผงขวา</td></tr></table>")
                        .arg(QString::fromUtf8(t.label), tip));
      b->setCheckable(false);
      b->disconnect(SIGNAL(clicked()));
      if (kind == "rccar")
        b->setToolTip(QString("<table width=300><tr><td><b>%1</b><br>%2</td></tr></table>").arg(QString::fromUtf8(t.label), tip));
      connect(b, &QToolButton::clicked, this, [this, kind, b] {
        if (kind == "safe") checkToySafety();
        else if (kind == "rccar") kitMenu(b);
        else quickPart(kind);
      });
    } else {
      if (t.tool == Tool::Select) b->setToolTip(QString::fromUtf8(t.tip));
      toolGroup->addButton(b);
    }
    wsTools->addWidget(b);
  }
  wsLabel->setText(wsLabelText());
}

QWidget* MainWindow::buildLeft() {
  QWidget* w = new QWidget;
  w->setObjectName("side");
  w->setMinimumWidth(200);
  QVBoxLayout* l = new QVBoxLayout(w);
  l->setContentsMargins(12, 12, 8, 12);
  l->setSpacing(6);
  QHBoxLayout* top = new QHBoxLayout;
  QLabel* t = new QLabel("ชิ้นส่วน");
  t->setObjectName("h2");
  top->addWidget(t);
  top->addStretch(1);
  QLabel* unit = new QLabel("หน่วย มม.");
  unit->setObjectName("muted");
  top->addWidget(unit);
  l->addLayout(top);
  treeSub = new QLabel;
  treeSub->setObjectName("muted");
  l->addWidget(treeSub);
  tree = new QTreeWidget;
  tree->setHeaderHidden(true);
  tree->setIndentation(14);
  tree->setIconSize(QSize(18, 18));
  tree->setContextMenuPolicy(Qt::CustomContextMenu);
  l->addWidget(tree, 1);
  tree->setSelectionMode(QAbstractItemView::ExtendedSelection);
  connect(tree, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it) {
    int b = it->data(0, Qt::UserRole).toInt(), f = it->data(0, Qt::UserRole + 1).toInt();
    const Qt::KeyboardModifiers km = QApplication::keyboardModifiers();
    if (b && (km & (Qt::ControlModifier | Qt::ShiftModifier))) onPickMany({b}, km & Qt::ShiftModifier ? 2 : 1);
    else if (b) { view->cwSelF = 0; onPickMany({b}, 0); }
    else if (f) selectFeature(f);
  });
  connect(tree, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* it) {
    if (treeItemChanged(it)) return;
    int b = it->data(0, Qt::UserRole).toInt();
    if (!b) return;
    Body* body = model.body(b);
    bool vis = it->checkState(0) == Qt::Checked;
    if (body && body->visible != vis) {
      body->visible = vis;
      dirty = true;
      view->refresh();
      setTitle();
    }
  });
  connect(tree, &QTreeWidget::customContextMenuRequested, this, [this](const QPoint& p) {
    QTreeWidgetItem* it = tree->itemAt(p);
    if (!it) return;
    if (it->data(0, Qt::UserRole + 3).toInt()) {
      planMenu(it, tree->viewport()->mapToGlobal(p));
      return;
    }
    int b = it->data(0, Qt::UserRole).toInt();
    const QVariant lay = it->data(0, Qt::UserRole + 2);
    if (!b && lay.isValid()) {
      // a layer: pick, hide or delete everything on it
      const QString L = lay.toString() == "\x01" ? QString() : lay.toString();
      const QVector<int> ids = bodiesOfLayer(L);
      const QString nm = L.isEmpty() ? QString("ชิ้นงาน") : L;
      QMenu m;
      m.addAction(QString("เลือกทั้งเลเยอร์ «%1» (%2 ชิ้น)").arg(nm).arg(ids.size()), [this, ids] { setSelection(ids); });
      QAction* del = m.addAction(QString("ลบทั้งเลเยอร์ «%1» (%2 ชิ้น)").arg(nm).arg(ids.size()),
                                 [this, ids, nm] { deleteBodies(ids, QString("เลเยอร์ %1 (%2 ชิ้น)").arg(nm).arg(ids.size())); });
      del->setEnabled(!ids.isEmpty());
      m.exec(tree->viewport()->mapToGlobal(p));
      return;
    }
    if (!b) return;
    if (selMany.size() > 1 && selMany.contains(b)) {
      viewMenu(b, tree->viewport()->mapToGlobal(p));
      return;
    }
    QMenu m;
    m.addAction("เปลี่ยนชื่อ…", [this, b] {
      Body* body = model.body(b);
      if (!body) return;
      bool ok;
      QString n = QInputDialog::getText(this, "เปลี่ยนชื่อ", "ชื่อชิ้นงาน", QLineEdit::Normal, body->name, &ok);
      if (ok && !n.trimmed().isEmpty()) {
        pushUndo();
        body->name = n.trimmed();
        fillTree();
        fillProps();
      }
    });
    m.addAction("ส่งออกเฉพาะชิ้นนี้ (STL)…", [this, b] {
      selBody = b;
      exportFile("stl", true);
    });
    m.addAction("ย้าย (M)", [this, b] {
      selectBody(b);
      setTool(Tool::Move);
    });
    m.addAction("คัดลอก (Ctrl+C)", [this, b] {
      selectBody(b);
      setTool(Tool::Copy);
    });
    m.addAction("หมุน (Q)", [this, b] {
      selectBody(b);
      setTool(Tool::Rotate);
    });
    m.addAction("สะท้อน (Shift+M)", [this, b] {
      selectBody(b);
      setTool(Tool::Mirror);
    });
    m.addAction("ลบชิ้นนี้ (Delete)", [this, b] { deleteBody(b); });
    m.addSeparator();
    addGroupMenus(m, {b});
    m.exec(tree->viewport()->mapToGlobal(p));
  });
  QLabel* tip = new QLabel("ทุกงานใช้หลักเดียวกัน: <b>วาด → ขึ้นรูป → แต่ง</b> ต่างกันแค่เครื่องมือเฉพาะงาน (เลือกแท็บงานด้านบน) · ไม่จำชื่อเครื่องมือ? คลิกชื่อกลุ่มใต้ไอคอนจะมีรายการพร้อมคีย์ลัด");
  tip->setObjectName("tipbox");
  tip->setWordWrap(true);
  l->addWidget(tip);
  return w;
}

QWidget* MainWindow::buildCenter() {
  QWidget* c = new QWidget;
  QVBoxLayout* l = new QVBoxLayout(c);
  l->setContentsMargins(0, 0, 0, 0);
  l->setSpacing(0);

  QWidget* bar = new QWidget;
  bar->setObjectName("viewbar");
  QHBoxLayout* bl = new QHBoxLayout(bar);
  bl->setContentsMargins(10, 6, 10, 6);
  bl->setSpacing(6);
  QFrame* pill = new QFrame;
  pill->setObjectName("pill");
  QHBoxLayout* pl = new QHBoxLayout(pill);
  pl->setContentsMargins(3, 3, 3, 3);
  pl->setSpacing(2);
  const char* names[] = {"เอียง", "บน", "หน้า", "ขวา"};
  for (int i = 0; i < 4; ++i) {
    QToolButton* b = new QToolButton;
    b->setObjectName("seg");
    b->setText(QString::fromUtf8(names[i]));
    b->setCursor(Qt::PointingHandCursor);
    connect(b, &QToolButton::clicked, this, [this, i] { view->setViewDir(i); });
    pl->addWidget(b);
  }
  QToolButton* fit = new QToolButton;
  fit->setObjectName("seg");
  fit->setIcon(icon("fit", 18));
  fit->setText("พอดีจอ");
  fit->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  fit->setToolTip("ซูมให้เห็นทั้งหมด (Ctrl+0)");
  connect(fit, &QToolButton::clicked, this, [this] { view->fitAll(); });
  pl->addWidget(fit);
  bl->addWidget(pill);
  QComboBox* style = new QComboBox;
  style->addItems({"ผิว + เส้นขอบ", "ผิวอย่างเดียว", "เส้นโครง"});
  connect(style, &QComboBox::currentIndexChanged, this, [this](int i) { view->setStyle(i); });
  bl->addWidget(style);
  QComboBox* proj = new QComboBox;
  proj->addItems({"มุมมองขนาน", "มุมมองสมจริง"});
  connect(proj, &QComboBox::currentIndexChanged, this, [this](int i) { view->setProjection(i == 1); });
  bl->addWidget(proj);

  QToolButton* btn2d = new QToolButton;
  btn2d->setObjectName("ws");
  btn2d->setText("โหมด 2D");
  btn2d->setCheckable(true);
  btn2d->setCursor(Qt::PointingHandCursor);
  btn2d->setToolTip("สลับเข้าโหมดทำงาน 2D (มุมมองบนขนาน ล็อคการหมุน เลื่อนจอแบบ AutoCAD)");
  connect(btn2d, &QToolButton::toggled, this, [this, proj](bool on) {
    view->set2DMode(on);
    if (on) proj->setCurrentIndex(0);
    toast(on ? "เข้าสู่โหมดทำงาน 2D แล้ว · วาดเส้น/สี่เหลี่ยม/วงกลม และกดล้อลากเพื่อเลื่อนจอได้ทันที" : "กลับสู่โหมด 3D แล้ว");
  });
  bl->addWidget(btn2d);

  QComboBox* secBox = new QComboBox;
  secBox->addItems({"ปิดตัด Section", "ตัดนอน (แกน Z)", "ตัดตั้ง (แกน X)", "ตัดตั้ง (แกน Y)", "ตัดตามที่คลิก"});
  secBox->setToolTip("ตัดผ่าดูภายในชิ้นงาน (Section Cut) ทั้งแนวตั้งและแนวนอน");
  QSlider* secSlider = new QSlider(Qt::Horizontal);
  secSlider->setRange(0, 100);
  secSlider->setValue(50);
  secSlider->setFixedWidth(100);
  secSlider->setVisible(false);
  secSlider->setToolTip("เลื่อนตำแหน่งระนาบตัด Section");
  connect(secBox, &QComboBox::currentIndexChanged, this, [this, secSlider](int idx) {
    secSlider->setVisible(idx > 0);
    view->setSectionCut(idx, secSlider->value() / 100.0);
  });
  connect(secSlider, &QSlider::valueChanged, this, [this, secBox](int val) {
    view->setSectionCut(secBox->currentIndex(), val / 100.0);
  });
  bl->addWidget(secBox);
  bl->addWidget(secSlider);
  // the level every tool draws new parts on, and snapping to parts at any height
  QLabel* lvL = new QLabel("ระดับวาด");
  lvL->setObjectName("muted");
  QDoubleSpinBox* lv = new QDoubleSpinBox;
  drawLvBox = lv;
  lv->setRange(-1e6, 1e6);
  lv->setDecimals(0);
  lv->setSingleStep(100);
  lv->setSuffix(" มม.");
  lv->setValue(0);  // the view is made after this bar
  lv->setKeyboardTracking(false);
  lv->setToolTip("ระดับที่ทุกเครื่องมือใช้วาด / สร้างชิ้นงานใหม่ นับจาก ±0.00 (ฐานอ้างอิงของงาน · แบบ CAD ไม่ใช่ฐาน) · "
                 "เส้นกริดย้ายไปอยู่ที่ระดับนี้ · เช่น 3000 = วาดบนชั้น 2 · ค่าระดับของแต่ละเครื่องมือ (เช่น ระดับคาน) นับต่อจากระดับนี้ "
                 "(ระดับวาด 0 = นับจาก ±0.00 ตรงๆ)");
  QCheckBox* lf = new QCheckBox("สแนปทุกระดับ");
  lf->setChecked(true);
  lf->setToolTip("จุดแรกที่สแนปบนชิ้นงาน (มุม ปลาย กึ่งกลาง ศูนย์กลาง) ให้ชิ้นใหม่อยู่ที่ความสูงของจุดนั้นเลย "
                 "เช่น วางเสาบนพื้นชั้นบน วาดผนัง/คาน/โปรไฟล์ต่อจากหัวเสา · ปิด = วาดที่ระดับวาดเสมอ (สแนปแค่ตำแหน่ง)");
  auto applyLv = [this, lv, lf] {
    view->setDrawLevel(lv->value(), lf->isChecked());
    toast(QString("วาดที่ระดับ %1 (จาก ±0.00)%2").arg(Build::levelText(lv->value()), lf->isChecked() ? " · สแนปจุดบนชิ้นงานได้ทุกระดับ" : ""));
  };
  connect(lv, &QDoubleSpinBox::valueChanged, this, [applyLv](double) { applyLv(); });
  connect(lv, &QDoubleSpinBox::editingFinished, this, [this] { view->setFocus(); });
  connect(lf, &QCheckBox::toggled, this, [applyLv](bool) { applyLv(); });
  // the bar may get narrow: the lists shrink rather than push the window wider
  for (QComboBox* c : {style, proj, secBox}) {
    c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    c->setMinimumContentsLength(7);
  }
  lv->setMaximumWidth(100);
  bl->addSpacing(8);
  bl->addWidget(lvL);
  bl->addWidget(lv);
  bl->addWidget(lf);
  bl->addStretch(1);
  QLabel* nav = new QLabel("Shift + กดล้อลาก = หมุน · กดล้อลาก = เลื่อน · หมุนล้อ = ซูม · คลิกขวา = เมนู");
  nav->setObjectName("muted");
  nav->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  nav->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  navHint = nav;
  bl->addWidget(nav);
  l->addWidget(bar);

  view = new Viewer;
  // a click on a piece of a many-piece part (a wall's frame): that piece type alone
  view->typeShapes = [this](int body, const gp_Pnt& at, QString* what) -> QVector<TopoDS_Shape> {
    if (!model.shape.contains(body) || Model::solidCount(model.shape[body]) < 2) return {};
    const int i = Alu::pieceAt(markList(), body, at);
    return i < 0 ? QVector<TopoDS_Shape>() : typeCopies(i, what);
  };
  // the fab mark of the piece the mouse is on (as in the production list)
  view->markText = [this](int body, const gp_Pnt& at) -> QString {
    const QVector<Alu::Piece>& ps = markList();
    QVector<int> alike;
    const int i = Alu::pieceAt(ps, body, at, &alike);
    if (i < 0) return QString();
    const Alu::Piece& p = ps[i];
    QString t = QString("เบอร์ Fab %1 · %2 · ยาว %3 มม. · ทั้งหมด %4 ท่อน").arg(p.mark, p.sec).arg(p.len, 0, 'f', std::abs(p.len - std::round(p.len)) < 0.05 ? 0 : 1).arg(p.qty);
    if (alike.size() > 1) {
      QStringList o;
      for (int k : alike) o << ps[k].mark;
      t += " (ตรงนี้: " + o.join(", ") + ")";
    }
    return t;
  };
  {
    // easy on the eyes (menu: View > มุมมองสบายตา)
    static const double speeds[] = {0.55, 0.8, 1.0};
    QSettings st;
    view->setComfort(speeds[std::clamp(st.value("view/orbit", 1).toInt(), 0, 2)], st.value("view/glide", true).toBool());
  }
  l->addWidget(view, 1);
  // the section tool moves the cut: show it here, so the slider then slides that cut
  connect(view, &Viewer::sectionChanged, this, [secBox, secSlider](int axis, int percent) {
    QSignalBlocker b1(secBox), b2(secSlider);
    secBox->setCurrentIndex(axis);
    secSlider->setValue(percent);
    secSlider->setVisible(axis > 0);
  });

  QWidget* hb = new QWidget;
  hb->setObjectName("hintbar");
  QHBoxLayout* hl = new QHBoxLayout(hb);
  hl->setContentsMargins(14, 8, 10, 8);
  hl->setSpacing(10);
  QVBoxLayout* txt = new QVBoxLayout;
  txt->setSpacing(2);
  QHBoxLayout* line1 = new QHBoxLayout;
  line1->setSpacing(6);
  hintTitle = new QLabel;
  hintTitle->setObjectName("hintTitle");
  hintText = new QLabel;
  hintText->setObjectName("hintText");
  hintText->setWordWrap(true);
  line1->addWidget(hintTitle, 0, Qt::AlignTop);
  line1->addWidget(hintText, 1);
  txt->addLayout(line1);
  statusText = new QLabel;
  // long builds (toy kits) run on other threads: the window keeps drawing and says how far it got
  Model::busyTick = [this](int done, int total) {
    if (done >= total) {
      if (statusText->text().startsWith("กำลังสร้าง")) statusText->clear();
      return;
    }
    statusText->setStyleSheet("color:#2563eb;font-weight:600");
    statusText->setText(QString("กำลังสร้างชิ้นส่วน %1/%2 … ครั้งแรกใช้เวลาสักครู่ ครั้งต่อไปเร็ว").arg(done).arg(total));
    ++pumping;
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    --pumping;
  };
  statusText->setObjectName("status");
  txt->addWidget(statusText);
  // a long rebuild: "processing" floats over the 3D view (a window of its own, above the native view) and the
  // window keeps drawing; clicks wait until it is done
  Model::stepTick = [this](int done, int total) {
    static QLabel* busy = nullptr;
    if (!busy) {
      busy = new QLabel(this, Qt::ToolTip | Qt::FramelessWindowHint);
      busy->setStyleSheet("background:#1e293b;color:white;font-size:15px;font-weight:600;padding:10px 18px;border-radius:8px");
    }
    if (done >= total) {
      busy->hide();
      return;
    }
    busy->setText(QString("⏳ กำลังประมวลผล… %1%").arg(100 * done / std::max(1, total)));
    busy->adjustSize();
    const QPoint c = view->mapToGlobal(QPoint(view->width() / 2, 24));
    busy->move(c.x() - busy->width() / 2, c.y());
    busy->show();
    busy->raise();
    ++pumping;
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    --pumping;
  };
  hl->addLayout(txt, 1);
  QLabel* vl = new QLabel("ค่า");
  hl->addWidget(vl);
  valueEdit = new QLineEdit;
  valueEdit->setObjectName("value");
  valueEdit->setPlaceholderText("พิมพ์ตัวเลข");
  valueEdit->setFixedWidth(150);
  connect(valueEdit, &QLineEdit::returnPressed, this, [this] {
    QString t = valueEdit->text().trimmed();
    valueEdit->clear();
    if (t.isEmpty()) view->enter();
    else view->typed(t);
    view->setFocus();
  });
  hl->addWidget(valueEdit);
  l->addWidget(hb);
  return c;
}

QWidget* MainWindow::buildRight() {
  tabs = new QTabWidget;
  tabs->setObjectName("rtabs");
  tabs->setMinimumWidth(280);
  QScrollArea* ps = new QScrollArea;
  ps->setWidgetResizable(true);
  ps->setFrameShape(QFrame::NoFrame);
  propsHost = new QWidget;
  propsLay = new QVBoxLayout(propsHost);
  propsLay->setContentsMargins(14, 12, 14, 12);
  propsLay->setSpacing(10);
  ps->setWidget(propsHost);
  ps->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);  // only if something still cannot get narrower
  propsHost->installEventFilter(this);   // long choice lists must not push the panel wider than the window
  ps->viewport()->installEventFilter(this);  // rows that do not fit are stacked again when the panel is resized
  tabs->addTab(ps, "ค่า");

  QWidget* mw = new QWidget;
  QVBoxLayout* ml = new QVBoxLayout(mw);
  ml->setContentsMargins(12, 12, 12, 12);
  ml->setSpacing(8);
  QHBoxLayout* filt = new QHBoxLayout;
  matCat = new QComboBox;
  matSearch = new QLineEdit;
  matSearch->setPlaceholderText("ค้นหาวัสดุ");
  filt->addWidget(matCat, 1);
  filt->addWidget(matSearch, 1);
  ml->addLayout(filt);
  matList = new QListWidget;
  matList->setViewMode(QListView::IconMode);
  matList->setIconSize(QSize(54, 54));
  matList->setGridSize(QSize(88, 100));
  matList->setResizeMode(QListView::Adjust);
  matList->setMovement(QListView::Static);
  matList->setWordWrap(true);
  matList->setUniformItemSizes(true);
  ml->addWidget(matList, 1);
  matInfo = new QLabel;
  matInfo->setObjectName("muted");
  matInfo->setWordWrap(true);
  ml->addWidget(matInfo);
  QPushButton* apply = new QPushButton("ใส่ให้ชิ้นที่เลือก");
  apply->setObjectName("primary");
  ml->addWidget(apply);
  QPushButton* impTex = new QPushButton("นำเข้ารูปพื้นผิว (JPG/PNG)…");
  QPushButton* impLib = new QPushButton("นำเข้าคลังวัสดุ (.json / .mtl)…");
  QPushButton* expLib = new QPushButton("ส่งออกคลังวัสดุ…");
  QPushButton* del = new QPushButton("ลบวัสดุที่นำเข้า");
  ml->addWidget(impTex);
  ml->addWidget(impLib);
  QHBoxLayout* row = new QHBoxLayout;
  row->addWidget(expLib);
  row->addWidget(del);
  ml->addLayout(row);
  tabs->addTab(mw, "วัสดุ");

  connect(matCat, &QComboBox::currentIndexChanged, this, [this] { fillMaterials(); });
  connect(matSearch, &QLineEdit::textChanged, this, [this] { fillMaterials(); });
  connect(matList, &QListWidget::itemClicked, this, [this](QListWidgetItem* it) {
    curMat = it->data(Qt::UserRole).toString();
    view->setPaintMaterial(curMat);
    const Mat* m = MatLib::get().find(curMat);
    if (m)
      matInfo->setText(QString("<b>%1</b> · %2%3").arg(m->name, m->cat,
                                                       m->tex.isEmpty() ? QString() : QString(" · ลายขนาด %1 มม.").arg(fmt(m->texSize))));
    if (selBody) paintBody(selBody, curMat);
    else if (view->tool() != Tool::Paint) setTool(Tool::Paint);
  });
  connect(apply, &QPushButton::clicked, this, [this] {
    if (!selBody) {
      toast("เลือกชิ้นงานก่อน หรือใช้เครื่องมือใส่วัสดุคลิกที่ชิ้นงาน");
      return;
    }
    paintBody(selBody, curMat);
  });
  connect(impTex, &QPushButton::clicked, this, [this] {
    QString f = QFileDialog::getOpenFileName(this, "เลือกรูปพื้นผิว", QString(), "รูปภาพ (*.jpg *.jpeg *.png *.bmp)");
    if (f.isEmpty()) return;
    bool ok;
    QString name = QInputDialog::getText(this, "ตั้งชื่อวัสดุ", "ชื่อวัสดุ", QLineEdit::Normal, QFileInfo(f).completeBaseName(), &ok);
    if (!ok) return;
    double size = QInputDialog::getDouble(this, "ขนาดลาย", "รูปนี้ 1 แผ่นกว้างจริงกี่มิลลิเมตร", 500, 1, 100000, 0, &ok);
    if (!ok) return;
    QString err;
    QString id = MatLib::get().importTexture(f, name, size, &err);
    if (id.isEmpty()) {
      toast(err, true);
      return;
    }
    curMat = id;
    view->setPaintMaterial(id);
    matCat->setCurrentIndex(0);
    fillMaterials();
    toast("เพิ่มวัสดุ " + name + " แล้ว คลิกชิ้นงานเพื่อใส่");
    if (selBody) paintBody(selBody, id);
  });
  connect(impLib, &QPushButton::clicked, this, [this] {
    QString f = QFileDialog::getOpenFileName(this, "นำเข้าคลังวัสดุ", QString(), "คลังวัสดุ (*.json *.ccmat *.mtl)");
    if (f.isEmpty()) return;
    int n = 0;
    QString err;
    if (!MatLib::get().importLibrary(f, &n, &err)) {
      toast(err, true);
      return;
    }
    fillMaterials();
    toast(QString("นำเข้าวัสดุ %1 รายการ").arg(n));
  });
  connect(expLib, &QPushButton::clicked, this, [this] {
    QString f = QFileDialog::getSaveFileName(this, "ส่งออกคลังวัสดุ", "วัสดุ-" + Edition::name() + ".json", "คลังวัสดุ (*.json)");
    if (f.isEmpty()) return;
    QString err;
    if (!MatLib::get().exportLibrary(f, &err)) toast(err, true);
    else toast("ส่งออกคลังวัสดุแล้ว");
  });
  connect(del, &QPushButton::clicked, this, [this] {
    if (!MatLib::get().removeUser(curMat)) {
      toast("ลบได้เฉพาะวัสดุที่นำเข้าเอง");
      return;
    }
    curMat = defaultMat();
    fillMaterials();
    view->refresh();
  });
  return tabs;
}

QWidget* MainWindow::buildTimeline() {
  QWidget* t = new QWidget;
  t->setObjectName("timeline");
  QHBoxLayout* l = new QHBoxLayout(t);
  l->setContentsMargins(14, 6, 14, 6);
  l->setSpacing(10);
  QLabel* lab = new QLabel("ขั้นตอน");
  lab->setObjectName("h3");
  l->addWidget(lab);
  chipsScroll = new QScrollArea;
  chipsScroll->setFrameShape(QFrame::NoFrame);
  chipsScroll->setWidgetResizable(true);
  chipsScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  chipsScroll->viewport()->installEventFilter(this);
  chipsScroll->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  chipsScroll->setFixedHeight(44);
  chipsHost = new QWidget;
  chipsHost->setObjectName("chips");
  chipsLay = new QHBoxLayout(chipsHost);
  chipsLay->setContentsMargins(0, 0, 0, 0);
  chipsLay->setSpacing(6);
  chipsScroll->setWidget(chipsHost);
  l->addWidget(chipsScroll, 1);
  QLabel* tip = new QLabel("คลิกขั้นไหนก็แก้ตัวเลขได้ · คลิกขวาเพื่อลบหรือปิดชั่วคราว");
  tip->setObjectName("muted");
  l->addWidget(tip);
  bottomStack = new QStackedWidget;
  bottomStack->addWidget(t);
  bottomStack->addWidget(buildPlayBar());
  bottomStack->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  showSteps = QSettings().value("ui/steps", false).toBool();
  bottomStack->setVisible(showSteps);
  view->setGridShown(QSettings().value("ui/grid", true).toBool());
  return bottomStack;
}

QWidget* MainWindow::buildPlayBar() {
  QWidget* t = new QWidget;
  t->setObjectName("timeline");
  QHBoxLayout* l = new QHBoxLayout(t);
  l->setContentsMargins(14, 6, 14, 6);
  l->setSpacing(10);
  playBtn2 = new QToolButton;
  playBtn2->setObjectName("chip");
  playBtn2->setIconSize(QSize(16, 16));
  playBtn2->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  playBtn2->setCursor(Qt::PointingHandCursor);
  connect(playBtn2, &QToolButton::clicked, this, [this] { setPlaying(!playing); });
  l->addWidget(playBtn2);
  playTime = new QLabel("0.0 วิ");
  playTime->setObjectName("muted");
  playTime->setMinimumWidth(56);
  l->addWidget(playTime);
  QLabel* sp = new QLabel("ความเร็ว");
  sp->setObjectName("h3");
  l->addWidget(sp);
  QComboBox* rate = new QComboBox;
  rate->addItems({"¼×", "½×", "1×", "2×", "4×"});
  rate->setCurrentIndex(2);
  connect(rate, &QComboBox::currentIndexChanged, this, [this](int i) {
    static const double r[] = {0.25, 0.5, 1, 2, 4};
    playRate = r[std::clamp(i, 0, 4)];
  });
  l->addWidget(rate);
  QLabel* ex = new QLabel("แยกชิ้น");
  ex->setObjectName("h3");
  l->addWidget(ex);
  explodeSlider = new QSlider(Qt::Horizontal);
  explodeSlider->setRange(0, 100);
  explodeSlider->setFixedWidth(150);
  explodeSlider->setToolTip("เลื่อนไปขวาเพื่อแยกชิ้นส่วนออกจากกัน เลื่อนกลับเพื่อรวม");
  connect(explodeSlider, &QSlider::valueChanged, this, [this](int v) { view->setExplode(v / 100.0); });
  l->addWidget(explodeSlider);
  QFrame* sep = new QFrame;
  sep->setFrameShape(QFrame::VLine);
  sep->setStyleSheet("color:#e2e0db");
  l->addWidget(sep);
  QLabel* jl = new QLabel("ข้อต่อ");
  jl->setObjectName("h3");
  l->addWidget(jl);
  QScrollArea* sc = new QScrollArea;
  sc->setFrameShape(QFrame::NoFrame);
  sc->setWidgetResizable(true);
  sc->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  sc->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  sc->setFixedHeight(44);
  sc->viewport()->installEventFilter(this);
  jointScroll = sc;
  QWidget* host = new QWidget;
  host->setObjectName("chips");
  jointLay = new QHBoxLayout(host);
  jointLay->setContentsMargins(0, 0, 0, 0);
  jointLay->setSpacing(6);
  sc->setWidget(host);
  l->addWidget(sc, 1);

  playTimer = new QTimer(this);
  playTimer->setInterval(16);
  connect(playTimer, &QTimer::timeout, this, [this] {
    double dt = playClock.restart() / 1000.0;
    playT += std::min(dt, 0.1) * playRate;
    view->setTime(playT);
    playTime->setText(QString::number(playT, 'f', 1) + " วิ");
  });
  setPlaying(false);
  return t;
}

// ---------------------------------------------------------------- document state
void MainWindow::pushUndo() {
  undoStack.push_back(QJsonDocument(model.toJson(false)).toJson(QJsonDocument::Compact));
  if (undoStack.size() > 200) undoStack.removeFirst();
  redoStack.clear();
  dirty = true;
}

void MainWindow::undo() {
  if (undoStack.isEmpty()) return;
  redoStack.push_back(QJsonDocument(model.toJson(false)).toJson(QJsonDocument::Compact));
  QString err;
  model.fromJson(QJsonDocument::fromJson(undoStack.takeLast()).object(), &err);
  dirty = true;
  setWorkspace(model.ws, true);
  rebuild();
}

void MainWindow::redo() {
  if (redoStack.isEmpty()) return;
  undoStack.push_back(QJsonDocument(model.toJson(false)).toJson(QJsonDocument::Compact));
  QString err;
  model.fromJson(QJsonDocument::fromJson(redoStack.takeLast()).object(), &err);
  dirty = true;
  setWorkspace(model.ws, true);
  rebuild();
}

QVector<TopoDS_Shape> MainWindow::typeCopies(int i, QString* what) {
  const QVector<Alu::Piece>& ps = markList();
  if (i < 0 || i >= ps.size()) return {};
  const Alu::Piece& p = ps[i];
  if (what) *what = QString("เลือกไทป %1 · %2 ยาว %3 มม. · %4 ท่อน (สีส้ม) · ชิ้นที่ต่างกันเป็นคนละไทป").arg(p.mark, p.sec).arg(p.len, 0, 'f', 0).arg(p.qty);
  return Alu::pieceShapes(p, model);
}

QString MainWindow::fabTypeOf(int body) {
  // a part that is one listed piece (an angle, a member): its mark
  QString mark;
  for (const Alu::Piece& p : markList())
    for (const Alu::Loc& l : p.locs)
      if (l.body == body) {
        if (!mark.isEmpty() && mark != p.mark) return QString();
        mark = p.mark;
      }
  return mark;
}

QString MainWindow::followAngles(const QVector<int>& bodies, const gp_Trsf& t) {
  // angles held to a mullion: their level, depth, mullion and turn follow the move (the panel shows where they are)
  QString said;
  for (Feature& g : model.feats) {
    if (g.type != FT::Part || g.s("kind") != "angle" || !g.S.contains("acw") || !bodies.contains(g.body)) continue;
    // where it was before the move (the move already moved its plane): worked out from its own values
    Feature was = g, now;
    if (Build::angleAt(model, was, t, now)) {
      g = now;
      if (const Feature* cw = model.feat(g.s("acw").toInt()))
        said = QString(" · เหล็กฉากที่ระดับ %1").arg(Build::levelText(g.p("az") + Build::curtainBase(*cw)));
    } else {
      g.S.remove("acw");  // away from every mullion: a part of its own where it was put
      said = " · เหล็กฉากออกห่างเสา: เป็นชิ้นอิสระ";
    }
  }
  return said;
}

const QVector<Alu::Piece>& MainWindow::markList() {
  if (!markValid) {
    markPieces = Alu::pieces(model);
    markValid = true;
  }
  return markPieces;
}

void MainWindow::showMarkLabels() {
  QVector<QPair<gp_Pnt, QString>> ls;
  if (marksOn)
    for (const Alu::Piece& p : markList())
      for (const Alu::Loc& l : p.locs) {
        const Body* b = model.body(l.body);
        if (b && !model.bodyShown(*b)) continue;
        ls.push_back({gp_Pnt((l.a.XYZ() + l.b.XYZ()) / 2), p.mark});
      }
  view->setMarkLabels(ls);
}

void MainWindow::rebuild(bool) {
  if (pumping) {  // asked while a build is still drawing its progress: do it after
    QTimer::singleShot(60, this, [this] { rebuild(); });
    return;
  }
  static const bool prof = qEnvironmentVariableIsSet("CHANGCAD_PROF");
  QElapsedTimer pt;
  pt.start();
  auto lap = [&](const char* what) {
    if (prof) fprintf(stderr, "PROF %s %lld ms\n", what, pt.restart());
  };
  // angles made before their bolts were a part of their own: given one (once; taking it out later stays out)
  for (Feature& f : model.feats)
    if (f.type == FT::Part && f.s("kind") == "angle" && f.body && !f.body2 && !f.P.contains("bolts")) {
      f.P["bolts"] = 1;
      f.body2 = model.addBody("น็อต / พุก ยึดเหล็กฉาก", "steel_galv");
      if (Body* b = model.body(f.body2)) b->layer = "น็อต / พุก";
    }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  model.rebuild();
  model.pruneJoints();
  QApplication::restoreOverrideCursor();
  lap("model");
  markValid = false;
  view->clearTypeHi();  // a piece type shown picked: its copies may have changed
  if (selBody && !model.body(selBody)) selBody = 0;
  for (int i = selMany.size() - 1; i >= 0; --i)
    if (!model.body(selMany[i])) selMany.remove(i);
  if (selBody && !selMany.contains(selBody)) selMany.push_back(selBody);
  if (!selBody && !selMany.isEmpty()) selBody = selMany.last();
  if (selFeature && !model.feat(selFeature)) selFeature = 0;
  view->setSelectedBodies(selMany);
  view->refresh();
  if (marksOn) showMarkLabels();
  lap("view");
  fillTree();
  lap("tree");
  fillTimeline();
  lap("timeline");
  fillProps();
  lap("props");
  fillJointChips();
  setTitle();
  undoBtn->setEnabled(!undoStack.isEmpty());
  redoBtn->setEnabled(!redoStack.isEmpty());
  lap("rest");
}

void MainWindow::setWorkspace(const QString& wsIn, bool) {
  // a workspace of the other program (a file made there, or a demo) opens in this program's own
  QString ws = wsIn;
  if (!Edition::has(ws)) ws = Edition::has(model.ws) ? model.ws : Edition::wsDefault();
  model.ws = ws;
  const Ws& w = wsById(ws);
  for (QAbstractButton* b : wsGroup->buttons()) b->setChecked(b->property("ws").toString() == ws);
  rebuildWorkspaceGroup();
  fitRibbonLater();
  view->setGrid(w.grid, w.extent, w.snap);
  if (!view->isVisible()) return;
  curMat = defaultMat();
  setTool(view->tool());
  treeSub->setText(QString("โหมด%1").arg(QString::fromUtf8(w.name)));
}

QString MainWindow::defaultMat() const { return QString::fromUtf8(wsById(model.ws).mat); }

QString MainWindow::bodyName(FT t) {
  QString base = t == FT::Gear ? "เฟือง" : t == FT::Brick ? "ตัวต่อ" : t == FT::Wall ? "ผนัง" : t == FT::Import ? "ชิ้นนำเข้า" : "ชิ้นงาน";
  int n = 1;
  for (const Body& b : model.bodies) if (b.name.startsWith(base)) ++n;
  return QString("%1 %2").arg(base).arg(n);
}

void MainWindow::setTitle() {
  QString name = filePath.isEmpty() ? QString("งานใหม่") : QFileInfo(filePath).completeBaseName();
  setWindowTitle(QString("%1%2 — %3").arg(name, dirty ? " *" : "", Edition::name()));
  if (fileLbl) fileLbl->setText(QString("%1%2").arg(name, dirty ? "  •" : ""));
  if (treeSub) treeSub->setText(QString("%1 · โหมด%2").arg(name, QString::fromUtf8(wsById(model.ws).name)));
}

bool MainWindow::maybeSave() {
  if (!dirty || model.feats.isEmpty()) return true;
  auto r = QMessageBox::question(this, Edition::name(), "งานนี้ยังไม่ได้บันทึก จะบันทึกก่อนไหม",
                                 QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
  if (r == QMessageBox::Cancel) return false;
  if (r == QMessageBox::Save) return save(false);
  return true;
}

bool MainWindow::save(bool as) {
  QString path = filePath;
  if (as || path.isEmpty()) {
    QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
    path = QFileDialog::getSaveFileName(this, "บันทึกงาน", dir + "/งานใหม่.ccad", "งาน" + Edition::name() + " (*.ccad)");
    if (path.isEmpty()) return false;
    if (!path.endsWith(".ccad", Qt::CaseInsensitive)) path += ".ccad";
  }
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly)) {
    toast("บันทึกไม่ได้: " + f.errorString(), true);
    return false;
  }
  f.write(QJsonDocument(model.toJson()).toJson(QJsonDocument::Indented));
  filePath = path;
  dirty = false;
  dropAutosave();
  setTitle();
  toast("บันทึกแล้ว");
  return true;
}

void MainWindow::newDoc() {
  if (!maybeSave()) return;
  QString ws = model.ws;
  model.clear();
  model.ws = ws;
  filePath.clear();
  undoStack.clear();
  redoStack.clear();
  selBody = selFeature = 0;
  selMany.clear();
  dirty = false;
  model.prunePlanStore();
  rebuild();
  view->fitAll();
}

void MainWindow::open() {
  if (!maybeSave()) return;
  QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
  QString path = QFileDialog::getOpenFileName(this, "เปิดงาน", dir,
                                              "งาน" + Edition::name() + " (*.ccad);;SketchUp (*.skp *.dae *.obj);;"
                                              "ไฟล์ 3D อื่น (*.step *.stp *.iges *.igs *.stl *.brep *.dae *.obj)");
  if (path.isEmpty()) return;
  if (QFileInfo(path).suffix().toLower() == "ccad") {
    openFile(path);
    return;
  }
  // a model from another program opens as a new job holding it
  dirty = false;
  newDoc();
  importPath(path);
}

bool MainWindow::openFile(const QString& path) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    toast("เปิดไฟล์ไม่ได้", true);
    return false;
  }
  QJsonParseError pe;
  QJsonDocument d = QJsonDocument::fromJson(f.readAll(), &pe);
  QString err;
  if (d.isNull() || !model.fromJson(d.object(), &err)) {
    toast(err.isEmpty() ? "ไฟล์เสียหรือไม่ใช่ไฟล์งานช่างแคด / ช่างเมกเกอร์" : err, true);
    return false;
  }
  filePath = path;
  dirty = false;
  undoStack.clear();
  redoStack.clear();
  model.prunePlanStore();
  selBody = selFeature = 0;
  selMany.clear();
  setWorkspace(model.ws, true);
  rebuild();
  view->fitAll();
  return true;
}

void MainWindow::importFile() {
  QString path = QFileDialog::getOpenFileName(
      this, "นำเข้าไฟล์", QString(),
      "ไฟล์ที่รองรับ (*.dxf *.step *.stp *.iges *.igs *.stl *.brep *.dae *.obj *.skp);;SketchUp (*.skp *.dae *.obj);;DXF (*.dxf);;"
      "STEP (*.step *.stp);;IGES (*.iges *.igs);;STL (*.stl);;COLLADA (*.dae);;OBJ (*.obj)");
  if (!path.isEmpty()) importPath(path);
}

// the library material closest to a colour from another program (glass when it is see-through)
static QString nearestMat(const QColor& c, const QString& fallback) {
  if (!c.isValid()) return fallback;
  const bool see = c.alphaF() < 0.9;
  double best = 1e18;
  QString id = fallback;
  for (const Mat& m : MatLib::get().mats) {
    if (!m.tex.isEmpty() || see != (m.alpha < 0.95)) continue;
    const double dr = m.color.redF() - c.redF(), dg = m.color.greenF() - c.greenF(), db = m.color.blueF() - c.blueF();
    const double d = 0.3 * dr * dr + 0.59 * dg * dg + 0.11 * db * db;
    if (d < best) {
      best = d;
      id = m.id;
    }
  }
  return id;
}

// SketchUp: .skp is a closed format, so explain the export; .dae / .obj come in one part per group
bool MainWindow::importSketchUp(const QString& path) {
  const QString ext = QFileInfo(path).suffix().toLower();
  if (ext == "skp") {
    QMessageBox::information(
        this, "ไฟล์ SketchUp (.skp)",
        "ไฟล์ .skp เป็นรูปแบบปิดของ SketchUp โปรแกรมอื่นอ่านตรงๆ ไม่ได้\n\n"
        "ให้ส่งออกจาก SketchUp ก่อน แล้วนำเข้าไฟล์นั้น (ได้ทีละกลุ่ม/คอมโพเนนต์ แยกเป็นชิ้น):\n"
        "• SketchUp Pro / Make: ไฟล์ › ส่งออก › โมเดล 3D › COLLADA (.dae)  (แนะนำ หน่วยถูกเอง)\n"
        "   หรือ OBJ (.obj)\n"
        "• SketchUp เว็บ (ฟรี): ดาวน์โหลด › STL\n\n"
        "จากนั้นกด นำเข้า (Ctrl+I) แล้วเลือกไฟล์ .dae / .obj / .stl");
    return false;
  }
  QVector<MeshImport::Mesh> meshes;
  QString err;
  if (ext == "obj") {
    double dx = 0, dy = 0, dz = 0;
    if (!MeshImport::objExtent(path, dx, dy, dz, &err)) {
      QMessageBox::warning(this, "นำเข้า OBJ", err);
      return false;
    }
    // OBJ carries no units: choose them, seeing the size each one gives
    QDialog dlg(this);
    dlg.setWindowTitle("นำเข้า OBJ");
    QVBoxLayout* v = new QVBoxLayout(&dlg);
    v->addWidget(new QLabel("ไฟล์ OBJ ไม่บอกหน่วย · เลือกหน่วยที่ใช้ตอนส่งออก (ดูขนาดที่จะได้)"));
    QComboBox* unit = new QComboBox;
    const double sc[] = {1, 10, 1000, 25.4, 304.8};
    const char* nm[] = {"มิลลิเมตร", "เซนติเมตร", "เมตร", "นิ้ว", "ฟุต"};
    const double big = std::max({dx, dy, dz});
    int guess = big < 300 ? 2 : big < 3000 ? 1 : 0;
    for (int i = 0; i < 5; ++i)
      unit->addItem(QString("%1  →  %2 × %3 × %4 มม.").arg(QString::fromUtf8(nm[i]), QString::number(dx * sc[i], 'f', 0),
                                                         QString::number(dy * sc[i], 'f', 0), QString::number(dz * sc[i], 'f', 0)));
    unit->setCurrentIndex(guess);
    v->addWidget(unit);
    QCheckBox* yUp = new QCheckBox("แกน Y ชี้ขึ้น (ค่าปกติของ SketchUp 'Swap YZ' และโปรแกรมส่วนใหญ่)");
    yUp->setChecked(true);
    v->addWidget(yUp);
    QDialogButtonBox* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    v->addWidget(bb);
    if (dlg.exec() != QDialog::Accepted) return false;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const bool ok = MeshImport::readObj(path, sc[unit->currentIndex()], yUp->isChecked(), meshes, &err);
    QApplication::restoreOverrideCursor();
    if (!ok) {
      QMessageBox::warning(this, "นำเข้า OBJ", err);
      return false;
    }
  } else {
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const bool ok = MeshImport::readDae(path, meshes, &err);
    QApplication::restoreOverrideCursor();
    if (!ok) {
      QMessageBox::warning(this, "นำเข้า COLLADA", err);
      return false;
    }
  }
  qint64 tris = 0;
  for (const auto& m : meshes) tris += m.tris.size();
  if (tris > 600000) {
    QMessageBox::warning(this, "นำเข้า",
                         QString("โมเดลมี %L1 สามเหลี่ยม มากเกินไป (เกิน 600,000) · ลบของตกแต่งหรือต้นไม้/คนใน SketchUp ก่อนส่งออก").arg(tris));
    return false;
  }
  if(meshes.size()>400){
    auto choice=QMessageBox::question(this,"นำเข้าโมเดลขนาดใหญ่",
      QString("พบ %1 กลุ่ม ต้องการเก็บแยกทุกกลุ่มหรือไม่? เลือก No เพื่อรวมเป็นชิ้นเดียวและใช้สีเดียว").arg(meshes.size()),
      QMessageBox::Yes|QMessageBox::No|QMessageBox::Cancel,QMessageBox::Yes);
    if(choice==QMessageBox::Cancel) return false;
    if(choice==QMessageBox::No){
      MeshImport::Mesh merged;
      merged.name=QFileInfo(path).completeBaseName();
      for(const auto& part:meshes){
        int offset=merged.pts.size();
        merged.pts+=part.pts;
        if(!merged.color.isValid()) merged.color=part.color;
        for(auto tri:part.tris){
          for(int& n:tri)n+=offset;
          merged.tris.push_back(tri);
        }
      }
      meshes={merged};
    }
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  pushUndo();
  int added = 0, skipped = 0;
  for (const auto& m : meshes) {
    QString e;
    TopoDS_Shape s = FileIO::meshShape(m, &e);
    if (s.IsNull()) {
      ++skipped;
      continue;
    }
    Feature f;
    f.type = FT::Import;
    f.id = model.newId();
    f.name = m.name;
    f.data = Model::shapeToText(s);
    f.mode = M_NEW;
    f.body = model.addBody(m.name, nearestMat(m.color, defaultMat()));
    model.feats.push_back(f);
    ++added;
  }
  rebuild();
  view->fitAll();
  QApplication::restoreOverrideCursor();
  if (!added) {
    QMessageBox::warning(this, "นำเข้า", "ไม่ได้ชิ้นงานจากไฟล์นี้");
    return false;
  }
  toast(QString("นำเข้า %1 ชิ้น (%L2 สามเหลี่ยม)%3 · แต่ละกลุ่ม/คอมโพเนนต์เป็น 1 ชิ้น ย้าย หมุน ใส่วัสดุ ตัด Section ได้")
            .arg(added)
            .arg(tris)
            .arg(skipped ? QString(" · ข้าม %1 กลุ่มที่ไม่มีผิว").arg(skipped) : QString()));
  return true;
}

void MainWindow::importPath(const QString& path) {
  QString ext = QFileInfo(path).suffix().toLower();
  if (ext == "dxf") {
    importDxf(path);
    return;
  }
  if (ext == "skp" || ext == "dae" || ext == "obj") {
    importSketchUp(path);
    return;
  }
  TopoDS_Shape s;
  QString err;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  bool ok = FileIO::importShape(path, s, &err);
  QApplication::restoreOverrideCursor();
  if (!ok) {
    QMessageBox::warning(this, "นำเข้า", err);
    return;
  }
  pushUndo();
  Feature f;
  f.type = FT::Import;
  f.id = model.newId();
  f.name = QFileInfo(path).fileName();
  f.data = Model::shapeToText(s);
  f.mode = M_NEW;
  f.body = model.addBody(QFileInfo(path).completeBaseName(), defaultMat());
  model.feats.push_back(f);
  rebuild();
  view->fitAll();
}

void MainWindow::exportFile(const QString& fmtName, bool selectedOnly) {
  static const QMap<QString, QPair<QString, QString>> F{{"ifc", {"ifc", "IFC4 (*.ifc)"}}, {"dae", {"dae", "SketchUp COLLADA (*.dae)"}}, {"ccsu", {"ccsu", "ChangCAD สำหรับ SketchUp (*.ccsu)"}}, {"dxf3d", {"dxf", "DXF 3 มิติ (*.dxf)"}}, {"dxfsolid", {"dxf", "DXF โซลิด 3 มิติ (*.dxf)"}}, {"step", {"step", "STEP (*.step *.stp)"}}, {"iges", {"igs", "IGES (*.igs *.iges)"}},
                                                       {"stl", {"stl", "STL (*.stl)"}},           {"obj", {"obj", "OBJ (*.obj)"}},
                                                       {"glb", {"glb", "glTF Binary (*.glb)"}},  {"brep", {"brep", "BREP (*.brep)"}}};
  auto it = F.find(fmtName);
  if (it == F.end()) return;
  QString base = filePath.isEmpty() ? QString("งาน") + Edition::name() : QFileInfo(filePath).completeBaseName();
  if (selectedOnly && model.body(selBody)) base = model.body(selBody)->name;
  QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
  QString path = QFileDialog::getSaveFileName(this, "ส่งออก", dir + "/" + base + "." + it->first, it->second);
  if (path.isEmpty()) return;
  QString err;
  QVector<int> ids;
  if (selectedOnly) ids = selMany.isEmpty() && selBody ? QVector<int>{selBody} : selMany;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  bool ok = FileIO::exportModel(model, path, fmtName, ids, &err, asmStage);
  QApplication::restoreOverrideCursor();
  if (ok && fmtName == "dxfsolid")
    toast("ส่งออกแล้ว: " + QFileInfo(path).fileName() + QString(" · โซลิด %1 ชิ้น").arg(FileIO::lastSolids) +
          (FileIO::lastMeshed ? QString(" (ผิวที่ไม่ปิดเป็นก้อน %1 ชิ้นส่งเป็น 3D Face)").arg(FileIO::lastMeshed) : QString()) +
          " · เลเยอร์ตามชนิด (AL-MULLION, AL-TRANSOM, GLASS, STEEL-BRACKET ...) ชิ้นงานละ GROUP · เปิดใน AutoCAD ได้เลย แก้ต่อด้วย "
          "UNION / SUBTRACT / SLICE / PRESSPULL ได้ · หน่วยมิลลิเมตร");
  else if (ok && fmtName == "ccsu") {
    // the extension that reads it, next to it (installed once in SketchUp)
    const QString rbz = QFileInfo(path).absolutePath() + "/ChangCAD-SketchUp.rbz";
    QString e2;
    const bool ext = MeshImport::writeSketchUpExtension(rbz, &e2);
    QMessageBox::information(this, "ส่งไป SketchUp",
                             QString("ส่งออกแล้ว: %1\n\n").arg(QFileInfo(path).fileName()) +
                                 (ext ? QString("ส่วนเสริม ChangCAD-SketchUp.rbz อยู่โฟลเดอร์เดียวกัน\n\n") : "บันทึกส่วนเสริมไม่ได้: " + e2 + "\n\n") +
                                 "ครั้งแรกครั้งเดียว: SketchUp › Extensions › Extension Manager › Install Extension › เลือก ChangCAD-SketchUp.rbz "
                                 "(เครื่องบริษัทอาจต้องให้ IT อนุญาต)\n\n"
                                 "นำเข้า: File › Import › เลือกชนิดไฟล์ ChangCAD (*.ccsu)\n"
                                 "• ชิ้นงานละกลุ่ม ในนั้นแต่ละท่อนเป็นกลุ่มของตัวเอง\n"
                                 "• Tag แยกตามชนิด: มัลเลียน ทรานซัม กระจก เหล็กฉากยึด น็อต-พุก ...\n"
                                 "• หน้าตัดปลายท่อนเป็นหน้าเดียวมีรูกลวง ดับเบิลคลิกเข้ากลุ่มแล้ว Push/Pull ยืดต่อได้\n"
                                 "• ตำแหน่งตรงกับในงาน หน่วยมิลลิเมตร");
  } else if (ok && fmtName == "dae")
    toast("ส่งออกแล้ว: " + QFileInfo(path).fileName() +
          " · ชิ้นงาน › กลุ่มตามชนิด › ท่อนละกลุ่ม (Solid Group ใน SketchUp) · SketchUp: Import › Options ติ๊ก Merge coplanar faces · "
          "อยากได้ Tag ตามชนิดและหน้าตัด Push/Pull ได้ ใช้ ส่วนเสริม ChangCAD (.ccsu) · ถ้าโมเดลติดเมาส์ให้คลิกวางที่จุดกำเนิด (0,0,0)");
  else if (ok && fmtName == "dxf3d")
    toast("ส่งออกแล้ว: " + QFileInfo(path).fileName() +
          " · ท่อนอยู่บนเลเยอร์ตามชนิด (AL-MULLION, GLASS ...) ในบล็อกของชิ้นงาน · SketchUp Pro: Import › Options ติ๊ก Preserve drawing origin "
          "และ Merge coplanar faces หน่วยมิลลิเมตร · สีดูได้ด้วย Color by tag");
  else if (ok) toast("ส่งออกแล้ว: " + QFileInfo(path).fileName());
  else QMessageBox::warning(this, "ส่งออก", err);
}

void MainWindow::saveImage() {
  QImage img;
  if (!view->grab(img, view->width() * 2, view->height() * 2)) {
    toast("บันทึกภาพไม่สำเร็จ", true);
    return;
  }
  QString dir = QStandardPaths::writableLocation(QStandardPaths::PicturesLocation);
  QString path = QFileDialog::getSaveFileName(this, "บันทึกภาพ", dir + "/" + Edition::name() + ".png", "PNG (*.png)");
  if (path.isEmpty()) return;
  if (img.save(path)) toast("บันทึกภาพแล้ว");
}

void MainWindow::closeEvent(QCloseEvent* e) {
  if (maybeSave()) {
    dropAutosave();
    e->accept();
  } else {
    e->ignore();
  }
}

// ---------------------------------------------------------------- viewer events
void MainWindow::setTool(Tool t) {
  // the list and check windows open as dialogs: the tool in the view stays a plain pick
  if (t == Tool::CutList || t == Tool::ProfLib || t == Tool::Wind) {
    QTimer::singleShot(0, this, [this, t] {
      if (t == Tool::CutList) showProduction();
      else if (t == Tool::ProfLib) showProfileLibrary(selBody);
      else showWindCheck();
    });
    t = Tool::Select;
  }
  // assembly edits work on the parts at rest: stop the motion and gather exploded parts first
  if (asmStage && t != Tool::Select && t != Tool::Paint && (playT != 0 || explodeSlider->value() != 0)) resetMotion();
  for (QAbstractButton* b : toolGroup->buttons()) b->setChecked(Tool(b->property("tool").toInt()) == t && b->isEnabled());
  view->setTool(t);
  view->setPaintMaterial(curMat);
  statusText->clear();
  if (!asmStage) fillProps();
}

void MainWindow::onCommit(Feature f) {
  // a move moves the part's own placement (no move step), so every tool works on it where it is now
  if (f.type == FT::Move && model.stopAt < 0 && model.movePlacement({f.body}, f.trsf, nullptr, false)) {
    pushUndo();
    model.movePlacement({f.body}, f.trsf);
    const QString lv = followAngles({f.body}, f.trsf);
    selFeature = 0;
    rebuild();
    const bool turn = std::abs(f.trsf.GetRotation().GetRotationAngle()) > 1e-9;
    toast((turn ? "หมุนแล้ว" : "ย้ายแล้ว") + lv + " · Ctrl+Z ย้อน");
    return;
  }
  // moving the same part again: one step, not many
  if (f.type == FT::Move && !model.feats.isEmpty() && model.feats.last().type == FT::Move && model.feats.last().body == f.body &&
      model.stopAt < 0) {
    pushUndo();
    model.feats.last().trsf = f.trsf * model.feats.last().trsf;
    rebuild();
    toast("ย้ายแล้ว · กด Ctrl+Z เพื่อย้อน");
    return;
  }
  pushUndo();
  f.id = model.newId();
  if (assignParts(f)) {
    model.feats.push_back(f);
    // a copy is a part of its own (the steps that made the original, repeated), unless asked to follow the original
    QString linkWhy;
    const bool own = f.type == FT::Copy && copyOwn(QVector<int>{f.id}, &linkWhy);
    // building tools stay on: keep the panel on the tool's settings unless the step needs fixing
    selFeature = 0;
    rebuild();
    if (own) {
      toast("คัดลอกเป็นชิ้นใหม่แล้ว แก้ได้อิสระ · คลิกวางต่อได้อีก · Esc จบ");
      return;
    }
    if (!linkWhy.isEmpty()) {
      // still a part of its own (not tied to the original), kept as it is now
      freezeLater.clear();
      if (model.freezeCopies({f.id})) rebuild();
      toast("คัดลอกเป็นชิ้นใหม่แล้ว (เป็นชิ้นแยก ไม่ผูกกับต้นแบบ แก้/ย้าย/ลบ ได้อิสระ) · คลิกวางต่อได้อีก · Esc จบ");
      return;
    }
    const Feature* nf = model.feat(f.id);
    if (nf && !nf->err.isEmpty()) {
      selFeature = f.id;
      fillProps();
      toast(nf->err, true);
    } else if (f.type == FT::Move || f.type == FT::Copy) {
      const bool mirror = f.trsf.IsNegative(), turn = !mirror && std::abs(f.trsf.GetRotation().GetRotationAngle()) > 1e-9;
      if (mirror) toast(f.type == FT::Copy ? "สะท้อนเป็นชิ้นใหม่แล้ว · Ctrl+Z ย้อน" : "สะท้อนแล้ว · Ctrl+Z ย้อน");
      else if (turn) toast(f.type == FT::Copy ? "หมุนคัดลอกแล้ว · Ctrl+Z ย้อน" : "หมุนแล้ว · Ctrl+Z ย้อน");
      else if (f.type == FT::Move) toast("ย้ายแล้ว · พิมพ์ระยะทับได้ที่ช่องค่า · Ctrl+Z ย้อน");
      else toast("คัดลอกแล้ว · คลิกวางต่อได้อีก · Esc จบ");
    }
    if (model.bodies.size() <= 3 && model.feats.size() <= 3 && model.plans.isEmpty()) view->fitAll();
    return;
  }
  switch (f.type) {
    case FT::Extrude:
    case FT::Revolve:
      if (f.body == 0 || !model.body(f.body)) f.body = model.addBody(bodyName(f.type), curMat.isEmpty() ? defaultMat() : defaultMat());
      break;
    case FT::Gear:
      f.body = model.addBody(bodyName(f.type), model.ws == "mech" ? "brass" : defaultMat());
      break;
    case FT::Brick: {
      static const char* cols[] = {"abs_red", "abs_yellow", "abs_blue", "abs_green", "abs_white"};
      int n = 0;
      for (const Feature& g : model.feats) if (g.type == FT::Brick) ++n;
      f.body = model.addBody(bodyName(f.type), cols[n % 5]);
      break;
    }
    case FT::Wall:
      f.body = model.addBody(bodyName(f.type), model.ws == "arch" ? "plaster" : defaultMat());
      break;
    default:
      break;
  }
  model.feats.push_back(f);
  selFeature = f.id;
  rebuild();
  const Feature* nf = model.feat(f.id);
  if (nf && !nf->err.isEmpty()) toast(nf->err, true);
  else if (f.type == FT::Sketch) toast("วาดต่อได้ หรือกด P เพื่อดึงขึ้นเป็นชิ้นงาน");
  if (model.bodies.size() == 1 && model.feats.size() <= 3) view->fitAll();
}

void MainWindow::onAppendShape(int sketchId, SkShape s) {
  Feature* f = model.feat(sketchId);
  if (!f) return;
  pushUndo();
  f->shapes.push_back(s);
  selFeature = sketchId;
  rebuild();
}

void MainWindow::onEditLast(const QString& text) {
  QVector<double> n;
  QRegularExpression re("[-+]?\\d*\\.?\\d+");
  auto it = re.globalMatch(text);
  while (it.hasNext()) n.push_back(it.next().captured(0).toDouble());
  if (n.isEmpty()) return;
  int id = selFeature ? selFeature : (model.feats.isEmpty() ? 0 : model.feats.last().id);
  Feature* f = model.feat(id);
  if (!f) return;
  pushUndo();
  double a = n[0], b = n.size() > 1 ? n[1] : n[0];
  switch (f->type) {
    case FT::Extrude: f->dist = f->dist < 0 && a > 0 ? -a : a; break;
    case FT::Revolve: f->angle = std::clamp(a, 1.0, 360.0); break;
    case FT::Fillet:
    case FT::Chamfer:
    case FT::Shell: f->r = std::abs(a); break;
    case FT::Hole: f->dia = std::abs(a); if (n.size() > 1) f->depth = std::abs(b); break;
    case FT::Cut:
      if (f->shapes.size() == 1 && f->shapes[0].t == "rect") {
        SkShape& s = f->shapes[0];
        s.v[2] = (s.v[2] < 0 ? -1 : 1) * std::abs(a);
        s.v[3] = (s.v[3] < 0 ? -1 : 1) * std::abs(b);
      } else if (f->shapes.size() == 1 && f->shapes[0].t == "circle") {
        f->shapes[0].v[2] = std::abs(a) / 2;
      }
      break;
    case FT::Gear: f->z = std::max(6, int(a)); if (n.size() > 1) f->m = std::abs(b); break;
    case FT::Brick: f->nx = std::max(1, int(a)); f->ny = std::max(1, int(b)); break;
    case FT::Wall: f->th = std::abs(a); if (n.size() > 1) f->h = std::abs(b); break;
    case FT::Sketch:
      if (!f->shapes.isEmpty()) {
        SkShape& s = f->shapes.last();
        if (s.t == "rect") { s.v[2] = (s.v[2] < 0 ? -1 : 1) * std::abs(a); s.v[3] = (s.v[3] < 0 ? -1 : 1) * std::abs(b); }
        else if (s.t == "circle") s.v[2] = std::abs(a) / 2;
        else if (s.t == "poly") { s.v[2] = std::abs(a); if (n.size() > 1) s.v[3] = std::max(3, int(b)); }
      }
      break;
    default: break;
  }
  selFeature = id;
  rebuild();
  toast("แก้ " + Model::featureTitle(*model.feat(id)));
}

// Everything in the panel on the right fits its width, however deep in a section it sits: choice lists show
// a short part of a long name, buttons may get narrower than their text (the whole text is their tip), and
// long notes wrap. Sections get this watcher too, so rows added to them later fit as well.
void MainWindow::fitPanelTree(QWidget* top) {
  if (!top) return;
  QList<QWidget*> all = top->findChildren<QWidget*>();
  all.prepend(top);
  for (QWidget* w : all) {
    if (w == propsHost) continue;
    QWidget* par = w->parentWidget();
    if (qobject_cast<QComboBox*>(par) || qobject_cast<QAbstractSpinBox*>(par)) continue;  // their own inner parts
    if (QComboBox* cb = qobject_cast<QComboBox*>(w)) {
      cb->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
      cb->setMinimumContentsLength(6);
      if (QLineEdit* le = cb->lineEdit()) {
        // a long name in a narrow field: show its beginning, not its end
        le->setCursorPosition(0);
        if (!cb->property("ccStart").toBool()) {
          cb->setProperty("ccStart", true);
          connect(cb, &QComboBox::currentIndexChanged, le, [le] { le->setCursorPosition(0); });
        }
      }
    } else if (QAbstractSpinBox* sb = qobject_cast<QAbstractSpinBox*>(w)) {
      sb->setMinimumWidth(84);
    } else if (QLineEdit* le = qobject_cast<QLineEdit*>(w)) {
      le->setMinimumWidth(70);
    } else if (QAbstractButton* b = qobject_cast<QAbstractButton*>(w)) {
      if (b->minimumWidth() == 0 || b->minimumWidth() > 40) b->setMinimumWidth(40);
      if (b->toolTip().isEmpty() && !b->text().isEmpty()) b->setToolTip(QString(b->text()).remove('&'));
    } else if (QLabel* l = qobject_cast<QLabel*>(w)) {
      if (l->text().isEmpty() || !l->pixmap().isNull()) continue;
      // a note on a line of its own wraps; a name beside a field may be cut short (its whole text is the tip),
      // wrapping it there makes the rows lose their height
      QLayout* in = nullptr;
      std::function<QLayout*(QLayout*)> find = [&](QLayout* lay) -> QLayout* {
        if (!lay) return nullptr;
        if (lay->indexOf(l) >= 0) return lay;
        for (int i = 0; i < lay->count(); ++i)
          if (QLayout* sub = lay->itemAt(i)->layout())
            if (QLayout* r = find(sub)) return r;
        return nullptr;
      };
      if (par) in = find(par->layout());
      QBoxLayout* box = qobject_cast<QBoxLayout*>(in);
      const bool alone = box && (box->direction() == QBoxLayout::TopToBottom || box->direction() == QBoxLayout::BottomToTop);
      if (alone) {
        if (!l->wordWrap() && l->sizeHint().width() > 120) {
          l->setWordWrap(true);
          l->setMinimumWidth(0);
        }
      } else if (!l->wordWrap()) {
        l->setMinimumWidth(std::min(l->sizeHint().width(), 48));
        if (l->toolTip().isEmpty()) l->setToolTip(l->text());
      }
    } else if (w->metaObject() == &QWidget::staticMetaObject || qobject_cast<QGroupBox*>(w) ||
               w->metaObject() == &QFrame::staticMetaObject) {
      w->installEventFilter(this);
    }
  }
  for (QFormLayout* f : top->findChildren<QFormLayout*>()) f->setRowWrapPolicy(QFormLayout::WrapLongRows);  // field under its name when both do not fit
  QTimer::singleShot(0, this, [this] { stackWideRows(); });
}

// A row of several fields and buttons side by side that is wider than the panel is put one under the other,
// and side by side again once the panel is made wider.
void MainWindow::stackWideRows() {
  if (!propsHost || !propsHost->parentWidget()) return;
  const int avail = propsHost->parentWidget()->width() - 28;
  if (avail < 80) return;
  for (QBoxLayout* b : propsHost->findChildren<QBoxLayout*>()) {
    const bool horiz = b->direction() == QBoxLayout::LeftToRight || b->direction() == QBoxLayout::RightToLeft;
    if (!horiz && !b->property("ccWasRow").toBool()) continue;
    int need = 0, n = 0;
    for (int i = 0; i < b->count(); ++i) {
      QLayoutItem* it = b->itemAt(i);
      if (it->isEmpty()) continue;
      need += it->minimumSize().width();
      ++n;
    }
    if (n < 3) continue;  // a name and its field, or two buttons: these fit
    const QMargins m = b->contentsMargins();
    need += std::max(0, n - 1) * std::max(0, b->spacing()) + m.left() + m.right();
    // the row's own place: the panel less the margins of the sections and names around it
    int room = avail;
    for (QWidget* p = b->parentWidget(); p && p != propsHost; p = p->parentWidget())
      if (p->layout()) room -= p->layout()->contentsMargins().left() + p->layout()->contentsMargins().right();
    if (QWidget* pw = b->parentWidget())
      if (QWidget* gp = pw->parentWidget())
        if (QFormLayout* f = qobject_cast<QFormLayout*>(gp->layout()); f && f->indexOf(pw) >= 0 && f->rowWrapPolicy() != QFormLayout::WrapLongRows)
          room -= 60;
    if (horiz && need > room) {
      b->setProperty("ccWasRow", true);
      b->setDirection(QBoxLayout::TopToBottom);
    } else if (!horiz && need <= room) {
      b->setDirection(QBoxLayout::LeftToRight);
    }
  }
}

bool MainWindow::eventFilter(QObject* o, QEvent* e) {
  if (e->type() == QEvent::ChildAdded && propsHost && (o == propsHost || propsHost->isAncestorOf(qobject_cast<QWidget*>(o)))) {
    // fitted once it is fully made (a child added by its constructor is not yet its own type here)
    if (QWidget* w = qobject_cast<QWidget*>(static_cast<QChildEvent*>(e)->child()))
      QTimer::singleShot(0, w, [this, w] { fitPanelTree(w); });
    return false;
  }
  if (e->type() == QEvent::Resize && propsHost && propsHost->parentWidget() == o) {
    static QTimer* again = nullptr;
    if (!again) {
      again = new QTimer(this);
      again->setSingleShot(true);
      connect(again, &QTimer::timeout, this, [this] { stackWideRows(); });
    }
    again->start(60);
    return false;
  }
  QScrollArea* side = nullptr;
  for (QScrollArea* a : {chipsScroll, ribbonScroll, jointScroll})
    if (a && o == a->viewport()) side = a;
  if (side && e->type() == QEvent::Wheel) {
    QWheelEvent* w = static_cast<QWheelEvent*>(e);
    QScrollBar* sb = side->horizontalScrollBar();
    sb->setValue(sb->value() - (w->angleDelta().y() + w->angleDelta().x()));
    return true;
  }
  if (o == view && (e->type() == QEvent::KeyPress || e->type() == QEvent::KeyRelease) &&
      static_cast<QKeyEvent*>(e)->key() == Qt::Key_Control && !static_cast<QKeyEvent*>(e)->isAutoRepeat()) {
    view->ctrlKey(e->type() == QEvent::KeyPress);
    return false;
  }
  if (o == view && e->type() == QEvent::KeyPress) {
    QKeyEvent* k = static_cast<QKeyEvent*>(e);
    view->otherKey();
    QString t = k->text();
    bool moveWord = view->busy() && (t == "*" || t == "r" || t == "R");
    if (!t.isEmpty() && (t[0].isDigit() || t == "." || t == "-" || t == "," || moveWord) && !(k->modifiers() & Qt::ControlModifier)) {
      valueEdit->setFocus();
      valueEdit->insert(t);
      return true;
    }
    if (k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) {
      view->enter();
      return true;
    }
    if (k->key() == Qt::Key_Escape) {
      // first Esc stops what is being drawn / moved, the next one goes back to Select
      if (view->busy()) {
        view->cancel();
        return true;
      }
      if (view->tool() == Tool::Select) selectBody(0);
      setTool(Tool::Select);
      return true;
    }
    if (k->key() == Qt::Key_Delete || k->key() == Qt::Key_Backspace) {
      if (!view->busy()) deleteSelection();
      return true;
    }
    if ((k->key() == Qt::Key_Left || k->key() == Qt::Key_Right || k->key() == Qt::Key_Up || k->key() == Qt::Key_Down) &&
        (view->busy() || view->isBuildTool())) {
      view->axisKey(k->key());
      return true;
    }
  }
  return QMainWindow::eventFilter(o, e);
}

void MainWindow::selectBody(int id) {
  selBody = id;
  selMany = id ? QVector<int>{id} : QVector<int>();
  if (id) selFeature = 0;
  view->setSelectedBody(id);
  fillTree();
  fillProps();
  if (asmStage) fillJointChips();
  if (id) tabs->setCurrentIndex(tabs->currentIndex());
}

void MainWindow::selectFeature(int id) {
  selFeature = id;
  const Feature* f = model.feat(id);
  int sk = 0;
  if (f) sk = f->type == FT::Sketch ? f->id : ((f->type == FT::Extrude || f->type == FT::Revolve) && !f->fromFace ? f->sketch : 0);
  view->showSketch(sk);
  view->refresh();
  fillTimeline();
  fillProps();
  tabs->setCurrentIndex(0);
}

void MainWindow::deleteFeature(int id) {
  int idx = model.indexOf(id);
  if (idx < 0) return;
  pushUndo();
  int removed = 1;
  if (model.feats[idx].type == FT::Sketch) {
    for (int i = model.feats.size() - 1; i > idx; --i)
      if ((model.feats[i].type == FT::Extrude || model.feats[i].type == FT::Revolve) && !model.feats[i].fromFace && model.feats[i].sketch == id) {
        model.feats.remove(i);
        ++removed;
      }
  }
  model.feats.remove(model.indexOf(id));
  selFeature = 0;
  rebuild();
  toast(removed > 1 ? QString("ลบภาพร่างพร้อมขั้นที่ใช้ภาพร่างนี้ รวม %1 ขั้น").arg(removed) : QString("ลบขั้นตอนแล้ว · กด Ctrl+Z เพื่อเอาคืน"));
}

void MainWindow::paintBody(int id, const QString& mat) {
  Body* b = model.body(id);
  if (!b || mat.isEmpty()) return;
  pushUndo();
  if (selMany.size() > 1 && selMany.contains(id)) {
    for (int k : selMany)
      if (Body* o = model.body(k)) o->mat = mat;
    view->refresh();
    fillTree();
    fillProps();
    setTitle();
    if (const Mat* m = MatLib::get().find(mat)) toast(QString("ใส่วัสดุ %1 ให้ %2 ชิ้น").arg(m->name).arg(selMany.size()));
    return;
  }
  b->mat = mat;
  view->refresh();
  fillTree();
  fillProps();
  setTitle();
  const Mat* m = MatLib::get().find(mat);
  if (m) toast(QString("ใส่วัสดุ %1 ให้ %2").arg(m->name, b->name));
}

void MainWindow::toast(const QString& s, bool error) {
  statusText->setStyleSheet(error ? "color:#c1121f;font-weight:600" : "color:#06a77d;font-weight:600");
  statusText->setText(s);
  QString copy = s;
  QTimer::singleShot(error ? 9000 : 5000, this, [this, copy] {
    if (statusText->text() == copy) statusText->clear();
  });
}

// ---------------------------------------------------------------- panels
void MainWindow::fillTree() {
  QSignalBlocker block(tree);
  // groups stay folded until clicked open, and stay as they were left when the tree is made again
  static QSet<QString> open;
  {
    std::function<void(QTreeWidgetItem*, const QString&)> keep = [&](QTreeWidgetItem* it, const QString& path) {
      for (int i = 0; i < it->childCount(); ++i) {
        QTreeWidgetItem* c = it->child(i);
        if (c->childCount() == 0) continue;
        const QString key = path + "/" + c->text(0).section(" (", 0, 0);
        if (c->isExpanded()) open.insert(key);
        else open.remove(key);
        keep(c, key);
      }
    };
    for (int i = 0; i < tree->topLevelItemCount(); ++i) keep(tree->topLevelItem(i), tree->topLevelItem(i)->text(0).section(" (", 0, 0));
  }
  tree->clear();
  QTreeWidgetItem* bodies = new QTreeWidgetItem(tree, {QString("ชิ้นงาน (%1)").arg(model.bodies.size())});
  bodies->setFlags(Qt::ItemIsEnabled);
  QFont bf = bodies->font(0);
  bf.setWeight(QFont::DemiBold);
  bodies->setFont(0, bf);
  // parts in their layers (เสา, คาน, กระจก …) when the work has layers
  QMap<QString, QTreeWidgetItem*> layerItem;
  bool layered = false;
  for (const Body& b : model.bodies) layered |= !b.layer.isEmpty();
  if (layered) {
    QMap<QString, int> count;
    for (const Body& b : model.bodies) count[b.layer.isEmpty() ? QString("ชิ้นงาน") : b.layer]++;
    for (const Body& b : model.bodies) {
      QString L = b.layer.isEmpty() ? QString("ชิ้นงาน") : b.layer;
      if (layerItem.contains(L)) continue;
      QTreeWidgetItem* li = new QTreeWidgetItem(bodies, {QString("%1 (%2)").arg(L).arg(count[L])});
      li->setIcon(0, icon("layers", 18));
      li->setData(0, Qt::UserRole + 2, b.layer.isEmpty() ? QString("\x01") : b.layer);
      li->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
      li->setCheckState(0, model.layerVisible(b.layer) ? Qt::Checked : Qt::Unchecked);
      li->setToolTip(0, "เลเยอร์ · เอาเครื่องหมายออกเพื่อซ่อนทั้งเลเยอร์");
      layerItem[L] = li;
    }
  }
  const QSet<int> picked(selMany.begin(),selMany.end());
  for (const Body& b : model.bodies) {
    QString label = b.name;
    if (b.set && !asmStage) label += QString("  ·  กลุ่ม %1").arg(b.set);
    if (asmStage)
      if (const Joint* j = model.jointOf(b.id)) label += "  ·  " + jointText(*j);
    QTreeWidgetItem* it = new QTreeWidgetItem(layered ? layerItem.value(b.layer.isEmpty() ? QString("ชิ้นงาน") : b.layer) : bodies, {label});
    const Mat* m = MatLib::get().find(b.mat);
    if (m) it->setIcon(0, MatLib::get().swatch(*m, 18));
    it->setData(0, Qt::UserRole, b.id);
    it->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsUserCheckable);
    it->setCheckState(0, b.visible ? Qt::Checked : Qt::Unchecked);
    it->setToolTip(0, m ? m->name : QString());
    if (picked.contains(b.id)) it->setSelected(true);
  }
  if (asmStage) {
    tree->expandAll();
    return;
  }
  fillLayerTree();
  int nsk = 0;
  for (const Feature& f : model.feats) if (f.type == FT::Sketch) ++nsk;
  QTreeWidgetItem* sks = new QTreeWidgetItem(tree, {QString("ภาพร่าง (%1)").arg(nsk)});
  sks->setFlags(Qt::ItemIsEnabled);
  sks->setFont(0, bf);
  for (const Feature& f : model.feats) {
    if (f.type != FT::Sketch) continue;
    QTreeWidgetItem* it = new QTreeWidgetItem(sks, {f.name.isEmpty() ? Model::featureTitle(f) : f.name});
    it->setIcon(0, icon("sketch", 18));
    it->setData(0, Qt::UserRole + 1, f.id);
    if (f.id == selFeature) it->setSelected(true);
  }
  // the top headings open; a group opens when remembered open or when it holds the part picked
  std::function<void(QTreeWidgetItem*, const QString&)> unfold = [&](QTreeWidgetItem* it, const QString& path) {
    for (int i = 0; i < it->childCount(); ++i) {
      QTreeWidgetItem* c = it->child(i);
      if (c->childCount() == 0) continue;
      const QString key = path + "/" + c->text(0).section(" (", 0, 0);
      bool want = open.contains(key);
      for (int k = 0; k < c->childCount() && !want; ++k) want = c->child(k)->isSelected();
      c->setExpanded(want);
      unfold(c, key);
    }
  };
  for (int i = 0; i < tree->topLevelItemCount(); ++i) {
    QTreeWidgetItem* t = tree->topLevelItem(i);
    t->setExpanded(true);
    unfold(t, t->text(0).section(" (", 0, 0));
  }
}

void MainWindow::fillTimeline() {
  while (QLayoutItem* it = chipsLay->takeAt(0)) {
    if (it->widget()) it->widget()->deleteLater();
    delete it;
  }
  static const QMap<FT, const char*> ic{{FT::Sketch, "sketch"}, {FT::Extrude, "push"},  {FT::Revolve, "revolve"}, {FT::Fillet, "fillet"},
                                        {FT::Chamfer, "chamfer"}, {FT::Shell, "shell"}, {FT::Hole, "hole"},       {FT::Import, "import"},
                                        {FT::Gear, "gear"},       {FT::Brick, "brick"}, {FT::Wall, "wall"},
                                        {FT::Member, "sbeam"},    {FT::Plate, "plate"}, {FT::Weld, "weld"},
                                        {FT::Slab, "slab"},       {FT::Drop, "drop"},   {FT::Curtain, "curtain"},
                                        {FT::Panel, "acp"},       {FT::Move, "move"},   {FT::Copy, "copy"},
                                        {FT::Stair, "stair"},     {FT::Opening, "doorset"}, {FT::Clad, "clad"}, {FT::Cut, "cutout"},
                                        {FT::Roof, "roof"},       {FT::Gutter, "roof"}};
  int i = 0;
  for (int fi = 0; fi < model.feats.size(); ++fi) {
    const Feature& f = model.feats[fi];
    ++i;
    // a toy vehicle kit is one chip, not forty
    const int kit = kitOf(f);
    if (kit && fi > 0 && kitOf(model.feats[fi - 1]) == kit) continue;
    if (kit) {
      int last = fi, errs = 0;
      while (last + 1 < model.feats.size() && kitOf(model.feats[last + 1]) == kit) ++last;
      for (int k = fi; k <= last; ++k) errs += !model.feats[k].err.isEmpty();
      QToolButton* b = new QToolButton;
      b->setObjectName("chip");
      b->setText(QString("%1–%2  ชุด%3").arg(i).arg(i + last - fi).arg(Kit::vehicleName(f.s("veh"))));
      b->setIcon(icon("rc_" + f.s("veh"), 16));
      b->setIconSize(QSize(16, 16));
      b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
      b->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
      b->setCheckable(true);
      bool on = false;
      for (int k = fi; k <= last; ++k) on |= model.feats[k].id == selFeature;
      b->setChecked(on);
      b->setProperty("err", errs > 0);
      b->setCursor(Qt::PointingHandCursor);
      b->setToolTip(errs ? QString("มี %1 ชิ้นที่สร้างไม่สำเร็จ").arg(errs) : QString("%1 ชิ้น · คลิกเพื่อตั้งค่าชุดรถ").arg(last - fi + 1));
      b->setContextMenuPolicy(Qt::CustomContextMenu);
      const int id = f.id;
      connect(b, &QToolButton::clicked, this, [this, id] {
        const Feature* g = model.feat(id);
        if (g && g->body) selectBody(g->body);
        else selectFeature(id);
      });
      connect(b, &QToolButton::customContextMenuRequested, this, [this, kit, id, b](const QPoint& p) {
        QMenu m;
        m.addAction("ตั้งค่าชุดรถ", [this, id] { selectFeature(id); });
        m.addAction("รายการชิ้น · วิธีประกอบ", [this, id] { showKitReport(id); });
        m.addAction("ลบทั้งชุด", [this, kit] { deleteKit(kit); });
        m.exec(b->mapToGlobal(p));
      });
      chipsLay->addWidget(b);
      i += last - fi;
      continue;
    }
    QToolButton* b = new QToolButton;
    b->setObjectName("chip");
    b->setText(QString("%1  %2").arg(i).arg(f.name.isEmpty() || f.type != FT::Import ? Model::featureTitle(f) : f.name));
    b->setIcon(icon(ic.value(f.type, "sketch"), 16));
    b->setIconSize(QSize(16, 16));
    b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    b->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    b->setCheckable(true);
    b->setChecked(f.id == selFeature);
    b->setProperty("err", !f.err.isEmpty());
    b->setProperty("off", f.off);
    b->setCursor(Qt::PointingHandCursor);
    b->setToolTip(f.err.isEmpty() ? QString("คลิกเพื่อแก้ค่า") : f.err);
    b->setContextMenuPolicy(Qt::CustomContextMenu);
    int id = f.id;
    connect(b, &QToolButton::clicked, this, [this, id] { selectFeature(id); });
    connect(b, &QToolButton::customContextMenuRequested, this, [this, id, b](const QPoint& p) {
      QMenu m;
      Feature* f = model.feat(id);
      if (!f) return;
      m.addAction("แก้ค่า", [this, id] { selectFeature(id); });
      m.addAction(f->off ? "เปิดใช้ขั้นนี้" : "ปิดขั้นนี้ชั่วคราว", [this, id] {
        Feature* g = model.feat(id);
        if (!g) return;
        pushUndo();
        g->off = !g->off;
        rebuild();
      });
      m.addAction("ลบขั้นนี้", [this, id] { deleteFeature(id); });
      m.exec(b->mapToGlobal(p));
    });
    chipsLay->addWidget(b);
  }
  if (model.feats.isEmpty()) {
    QLabel* e = new QLabel("ยังไม่มีขั้นตอน · เริ่มจากวาดรูปบนพื้น แล้วดึงขึ้น");
    e->setObjectName("muted");
    chipsLay->addWidget(e);
  }
  chipsLay->addStretch(1);
  QTimer::singleShot(0, this, [this] {
    if (chipsScroll->horizontalScrollBar()) chipsScroll->horizontalScrollBar()->setValue(chipsScroll->horizontalScrollBar()->maximum());
  });
}

void MainWindow::fillProps() {
  if (asmStage) {
    fillAsmProps();
    return;
  }
  // hide at once: the old rows must not show through the new ones until Qt gets round to deleting them
  std::function<void(QLayout*)> clearLay = [&](QLayout* lay) {
    while (lay->count() > 0) {
      QLayoutItem* it = lay->takeAt(0);  // an empty form layout warns on takeAt
      if (!it) break;
      if (QWidget* w = it->widget()) {
        w->hide();
        w->deleteLater();
      } else if (QLayout* sub = it->layout()) {
        clearLay(sub);
        delete it;  // the item is the layout itself
        continue;
      }
      delete it;
    }
  };
  // the panel is made again after every change: keep it where it was scrolled to (the rows just hidden would
  // otherwise shrink it to nothing and it would come back at another place)
  auto* propsArea = qobject_cast<QScrollArea*>(propsHost->parentWidget() ? propsHost->parentWidget()->parentWidget() : nullptr);
  const int keepScroll = propsArea ? propsArea->verticalScrollBar()->value() : 0;
  propsHost->setMinimumHeight(propsHost->height());
  clearLay(propsLay);
  {
    // a different part, transom, window or tool picked: show the panel from its top (its own section is there)
    static QString lastPick;
    const QString pick = QString("%1|%2|%3|%4|%5|%6|%7|%8|%9").arg(view->selectedBody()).arg(view->cwSelF).arg(view->cwSelSide).arg(view->cwSelBay)
                             .arg(view->cwSelOrg).arg(int(view->cwSelVent) + 2 * int(view->cwSelPane)).arg(view->cwBrkK).arg(int(view->tool())).arg(selFeature);
    const int to = pick != lastPick ? 0 : keepScroll;
    lastPick = pick;
    if (propsArea)
      QTimer::singleShot(0, propsArea, [this, propsArea, to] {
        fitPanelTree(propsHost);
        propsHost->setMinimumHeight(0);
        QScrollBar* sb = propsArea->verticalScrollBar();
        sb->setValue(std::min(to, sb->maximum()));
        // the layout can still grow once the new rows are shown: put it back once more after that
        QTimer::singleShot(30, propsArea, [propsArea, to] {
          QScrollBar* b = propsArea->verticalScrollBar();
          b->setValue(std::min(to, b->maximum()));
        });
      });
  }
  auto title = [&](const QString& t, const QString& sub = QString()) {
    QLabel* l = new QLabel(t);
    l->setObjectName("h2");
    l->setWordWrap(true);
    propsLay->addWidget(l);
    if (!sub.isEmpty()) {
      QLabel* s = new QLabel(sub);
      s->setObjectName("muted");
      s->setWordWrap(true);
      propsLay->addWidget(s);
    }
  };
  auto newForm = [] {
    QFormLayout* fl = new QFormLayout;
    fl->setLabelAlignment(Qt::AlignLeft);
    fl->setHorizontalSpacing(10);
    fl->setVerticalSpacing(8);
    return fl;
  };
  QFormLayout* form = newForm();
  int editing = selFeature;  // the step whose values the fields below change
  // deferred apply: the panel is rebuilt after every change, so never rebuild inside the widget's own signal
  auto later = [this](std::function<void()> fn) {
    QTimer::singleShot(0, this, [this, fn] {
      pushUndo();
      fn();
      rebuild();
    });
  };
  auto num = [&](const QString& label, double val, double lo, double hi, int dec, const QString& suffix, std::function<void(Feature&, double)> set) {
    QDoubleSpinBox* sb = new QDoubleSpinBox;
    sb->setRange(lo, hi);
    sb->setDecimals(dec);
    sb->setValue(val);
    sb->setSuffix(suffix);
    sb->setKeyboardTracking(false);
    sb->setAccelerated(true);
    int id = editing;
    connect(sb, &QDoubleSpinBox::valueChanged, this, [this, id, set, later](double v) {
      later([this, id, set, v] {
        if (Feature* f = model.feat(id)) set(*f, v);
      });
    });
    form->addRow(label, sb);
  };
  auto choice = [&](const QString& label, const QStringList& items, int cur, std::function<void(Feature&, int)> set) {
    QComboBox* cb = new QComboBox;
    cb->addItems(items);
    cb->setCurrentIndex(cur);
    int id = editing;
    connect(cb, &QComboBox::currentIndexChanged, this, [this, id, set, later](int v) {
      later([this, id, set, v] {
        if (Feature* f = model.feat(id)) set(*f, v);
      });
    });
    form->addRow(label, cb);
  };

  const bool toolPanel = view->isBuildTool() || view->tool() == Tool::Measure || view->tool() == Tool::Cut || view->tool() == Tool::Wall;
  if (toolPanel) fillToolSettings();
  // the value fields of one step (used when a step is picked, and right away when a part is clicked)
  auto fields = [&](const Feature* f) {
    editing = f->id;
    if (!form) form = newForm();
      const QString mm = " มม.";
      switch (f->type) {
        case FT::Sketch:
          for (int i = 0; i < f->shapes.size() && i < 6; ++i) {
            const SkShape& s = f->shapes[i];
            auto setv = [i](int k, double scale = 1) {
              return [i, k, scale](Feature& g, double v) { if (i < g.shapes.size()) g.shapes[i].v[k] = v * scale; };
            };
            if (s.t == "rect") {
              num(QString("รูปที่ %1 กว้าง").arg(i + 1), std::abs(s.v[2]), 0.01, 1e6, 2, mm,
                  [i](Feature& g, double v) { if (i < g.shapes.size()) g.shapes[i].v[2] = (g.shapes[i].v[2] < 0 ? -v : v); });
              num("ยาว", std::abs(s.v[3]), 0.01, 1e6, 2, mm,
                  [i](Feature& g, double v) { if (i < g.shapes.size()) g.shapes[i].v[3] = (g.shapes[i].v[3] < 0 ? -v : v); });
              num("มุมมน R", s.v[4], 0, 1e5, 2, mm, setv(4));
              num("ตำแหน่ง X", s.v[0], -1e6, 1e6, 2, mm, setv(0));
              num("ตำแหน่ง Y", s.v[1], -1e6, 1e6, 2, mm, setv(1));
            } else if (s.t == "circle") {
              num(QString("รูปที่ %1 Ø").arg(i + 1), s.v[2] * 2, 0.01, 1e6, 2, mm, setv(2, 0.5));
              num("ศูนย์กลาง X", s.v[0], -1e6, 1e6, 2, mm, setv(0));
              num("ศูนย์กลาง Y", s.v[1], -1e6, 1e6, 2, mm, setv(1));
            } else if (s.t == "poly") {
              num(QString("รูปที่ %1 รัศมี").arg(i + 1), s.v[2], 0.01, 1e6, 2, mm, setv(2));
              num("จำนวนเหลี่ยม", s.v[3], 3, 64, 0, QString(), setv(3));
            }
          }
          break;
        case FT::Extrude:
          num("ระยะ", f->dist, -1e6, 1e6, 2, mm, [](Feature& g, double v) { if (std::abs(v) > 1e-6) g.dist = v; });
          choice("แบบ", {"อัตโนมัติ", "เพิ่มเนื้อ", "เจาะออก", "แยกเป็นชิ้นใหม่"}, f->mode, [](Feature& g, int v) { g.mode = v; });
          break;
        case FT::Revolve:
          num("มุม", f->angle, 1, 360, 1, "°", [](Feature& g, double v) { g.angle = v; });
          choice("แกนหมุน", {"แกน X ของภาพร่าง", "แกน Y ของภาพร่าง", "ขอบซ้ายของรูป", "ขอบล่างของรูป"}, f->axis, [](Feature& g, int v) { g.axis = v; });
          choice("แบบ", {"อัตโนมัติ", "เพิ่มเนื้อ", "เจาะออก", "แยกเป็นชิ้นใหม่"}, f->mode, [](Feature& g, int v) { g.mode = v; });
          break;
        case FT::Fillet: num("รัศมี R", f->r, 0.01, 1e5, 2, mm, [](Feature& g, double v) { g.r = v; }); break;
        case FT::Chamfer: num("ระยะลบเหลี่ยม", f->r, 0.01, 1e5, 2, mm, [](Feature& g, double v) { g.r = v; }); break;
        case FT::Shell: num("ความหนาผนัง", f->r, 0.01, 1e5, 2, mm, [](Feature& g, double v) { g.r = v; }); break;
        case FT::Cut: {
          if (f->s("kind") == "line" && f->p3.size() >= 3) {
            QPointF a = f->pl.uv(f->p3[0]), b = f->pl.uv(f->p3[1]);
            double ang = std::atan2(b.y() - a.y(), b.x() - a.x()) * 180 / M_PI;
            // turning the line keeps the side that is cut off
            num("มุมเส้นตัด", ang, -360, 360, 2, "°", [](Feature& g, double v) {
              if (g.p3.size() < 3) return;
              QPointF a = g.pl.uv(g.p3[0]), b = g.pl.uv(g.p3[1]), sp = g.pl.uv(g.p3[2]);
              QPointF d = b - a;
              double side = d.x() * (sp.y() - a.y()) - d.y() * (sp.x() - a.x()) >= 0 ? 1 : -1;
              double len = std::max(1.0, std::hypot(d.x(), d.y())), r = v * M_PI / 180;
              QPointF nd(std::cos(r), std::sin(r));
              QPointF nb = a + nd * len, ns = a + QPointF(-nd.y(), nd.x()) * (100 * side);
              g.p3[1] = g.pl.at(nb.x(), nb.y());
              g.p3[2] = g.pl.at(ns.x(), ns.y());
            });
            num("เอียงใบตัด", f->p("bevel"), -89, 89, 1, "°", [](Feature& g, double v) { g.P["bevel"] = v; });
            const Body* tb = model.body(f->body);
            QLabel* info = new QLabel(QString("ตัดชิ้น: %1 · มุมนับจากแนวนอนของหน้าที่คลิก · เอียงใบตัด 45° = ตัดเฉียงชนมุม").arg(tb ? tb->name : QString("-")));
            info->setObjectName("muted");
            info->setWordWrap(true);
            propsLay->addLayout(form);
            form = new QFormLayout;
            propsLay->addWidget(info);
            break;
          }
          if (f->shapes.size() == 1 && f->shapes[0].t == "rect") {
            const SkShape& s = f->shapes[0];
            num("กว้าง", std::abs(s.v[2]), 0.1, 1e6, 1, mm, [](Feature& g, double v) { g.shapes[0].v[2] = g.shapes[0].v[2] < 0 ? -v : v; });
            num("สูง", std::abs(s.v[3]), 0.1, 1e6, 1, mm, [](Feature& g, double v) { g.shapes[0].v[3] = g.shapes[0].v[3] < 0 ? -v : v; });
            num("มุมเริ่ม X", s.v[0], -1e7, 1e7, 1, mm, [](Feature& g, double v) { g.shapes[0].v[0] = v; });
            num("มุมเริ่ม Y", s.v[1], -1e7, 1e7, 1, mm, [](Feature& g, double v) { g.shapes[0].v[1] = v; });
          } else if (f->shapes.size() == 1 && f->shapes[0].t == "circle") {
            const SkShape& s = f->shapes[0];
            num("Ø รู", s.v[2] * 2, 0.1, 1e6, 2, mm, [](Feature& g, double v) { g.shapes[0].v[2] = v / 2; });
            num("ศูนย์กลาง X", s.v[0], -1e7, 1e7, 1, mm, [](Feature& g, double v) { g.shapes[0].v[0] = v; });
            num("ศูนย์กลาง Y", s.v[1], -1e7, 1e7, 1, mm, [](Feature& g, double v) { g.shapes[0].v[1] = v; });
          }
          num("ความลึก (0 = ทะลุ)", f->p("depth"), 0, 1e6, 1, mm, [](Feature& g, double v) { g.P["depth"] = v; });
          const Body* tb = model.body(f->body);
          QLabel* info = new QLabel(QString("ตัดชิ้น: %1 · ตำแหน่งนับบนหน้าที่คลิก").arg(tb ? tb->name : QString("-")));
          info->setObjectName("muted");
          info->setWordWrap(true);
          propsLay->addLayout(form);
          form = new QFormLayout;
          propsLay->addWidget(info);
          break;
        }
        case FT::Hole:
          num("Ø รู", f->dia, 0.1, 1e5, 2, mm, [](Feature& g, double v) { g.dia = v; });
          num("ความลึก (0 = ทะลุ)", f->depth, 0, 1e6, 2, mm, [](Feature& g, double v) { g.depth = v; });
          break;
        case FT::Gear: {
          num("จำนวนฟัน", f->z, 6, 400, 0, QString(), [](Feature& g, double v) { g.z = int(v); });
          num("โมดูล", f->m, 0.2, 50, 2, QString(), [](Feature& g, double v) { g.m = v; });
          num("มุมกดฟัน", f->pa, 14.5, 30, 1, "°", [](Feature& g, double v) { g.pa = v; });
          num("ความหนา", f->th, 0.5, 1e4, 2, mm, [](Feature& g, double v) { g.th = v; });
          num("รูเพลา Ø", f->bore, 0, 1e4, 2, mm, [](Feature& g, double v) { g.bore = v; });
          QLabel* info = new QLabel(QString("วงพิตช์ Ø%1 · วงนอก Ø%2 มม.<br>คู่ขบกันต้องใช้โมดูลเท่ากัน ระยะแกน = m×(z1+z2)/2")
                                        .arg(fmt(f->m * f->z), fmt(f->m * (f->z + 2))));
          info->setObjectName("muted");
          info->setWordWrap(true);
          propsLay->addLayout(form);
          form = new QFormLayout;
          propsLay->addWidget(info);
          break;
        }
        case FT::Brick:
          num("ปุ่มแนว X", f->nx, 1, 16, 0, QString(), [](Feature& g, double v) { g.nx = int(v); });
          num("ปุ่มแนว Y", f->ny, 1, 16, 0, QString(), [](Feature& g, double v) { g.ny = int(v); });
          break;
        case FT::Wall: {
          num("ความหนา", f->th, 1, 1e4, 0, mm, [](Feature& g, double v) { g.th = v; });
          num("ความสูง", f->h, 1, 1e5, 0, mm, [](Feature& g, double v) { g.h = v; });
          const double j = f->p("just", 0);
          choice("แนวที่วาด", {"เซนเตอร์ (กึ่งกลางผนัง)", "ริม · ผนังอยู่ซ้ายของแนว", "ริม · ผนังอยู่ขวาของแนว"}, j > 0.5 ? 1 : j < -0.5 ? 2 : 0,
                 [](Feature& g, int v) { g.P["just"] = v == 1 ? 1 : v == 2 ? -1 : 0; });
          break;
        }
        case FT::Import:
          break;
        default:
          fillBuildProps(*f, form);
          break;
      }
      propsLay->addLayout(form);
    form = nullptr;
  };
  // a clicked part: the step that made it (with its sketch) and the last cut on it, editable here at once
  auto stepsOf = [this](int bodyId) {
    QVector<int> out;
    int maker = 0, last = 0;
    QVector<int> corners;  // the joints at its ends (ต่อมุม)
    for (const Feature& g : model.feats) {
      if (g.type == FT::Sketch || g.type == FT::Move || g.type == FT::Import) continue;
      if (g.type == FT::Corner && (int(g.p("a")) == bodyId || int(g.p("b")) == bodyId)) {
        corners << g.id;
        continue;
      }
      if (g.body != bodyId && g.body2 != bodyId && g.body3 != bodyId) continue;
      if (!maker) maker = g.id;
      last = g.id;
    }
    if (!maker) return corners;
    const Feature* m = model.feat(maker);
    if (m && (m->type == FT::Extrude || m->type == FT::Revolve) && !m->fromFace && m->sketch && model.feat(m->sketch)) out << m->sketch;
    out << maker;
    if (last != maker) out << last;
    for (int c : corners)
      if (!out.contains(c)) out << c;
    return out;
  };

  const Feature* f = model.feat(selFeature);
  if (f) {
    title(Model::featureTitle(*f), QString("ขั้นที่ %1").arg(model.indexOf(f->id) + 1));
    if (!f->err.isEmpty()) {
      QLabel* e = new QLabel(f->err);
      e->setObjectName("error");
      e->setWordWrap(true);
      propsLay->addWidget(e);
    }
    fields(f);
    QHBoxLayout* row = new QHBoxLayout;
    QPushButton* off = new QPushButton(f->off ? "เปิดใช้ขั้นนี้" : "ปิดชั่วคราว");
    QPushButton* del = new QPushButton("ลบขั้นนี้");
    del->setObjectName("danger");
    int id = f->id;
    connect(off, &QPushButton::clicked, this, [this, id] {
      QTimer::singleShot(0, this, [this, id] {
        if (Feature* g = model.feat(id)) {
          pushUndo();
          g->off = !g->off;
          rebuild();
        }
      });
    });
    connect(del, &QPushButton::clicked, this, [this, id] { QTimer::singleShot(0, this, [this, id] { deleteFeature(id); }); });
    row->addWidget(off);
    row->addWidget(del);
    propsLay->addLayout(row);
  } else if (selMany.size() > 1) {
    int hidden = 0;
    for (int id : selMany)
      if (const Body* b = model.body(id); b && !model.bodyShown(*b)) ++hidden;
    title(QString("เลือกไว้ %1 ชิ้น").arg(selMany.size()) + (hidden ? QString(" · ซ่อนอยู่ %1").arg(hidden) : QString()), "ลากกรอบ · Ctrl+คลิก = เพิ่ม · Shift+คลิก = เอาออก · Alt+คลิก = เลือกชิ้นเดียว · Esc = เลิกเลือก");
    QMap<QString, int> per;
    for (int id : selMany)
      if (const Body* b = model.body(id)) per[b->layer.isEmpty() ? QString("ชิ้นงาน") : b->layer]++;
    QStringList parts;
    for (auto it = per.begin(); it != per.end(); ++it) parts << QString("%1 %2").arg(it.key()).arg(it.value());
    QLabel* sum = new QLabel(parts.join(" · "));
    sum->setObjectName("muted");
    sum->setWordWrap(true);
    propsLay->addWidget(sum);
    auto btnRow = [&](const QString& a, std::function<void()> fa, const QString& b, std::function<void()> fb) {
      QHBoxLayout* row = new QHBoxLayout;
      QPushButton* x = new QPushButton(a);
      connect(x, &QPushButton::clicked, this, [fa] { fa(); });
      row->addWidget(x);
      if (!b.isEmpty()) {
        QPushButton* y = new QPushButton(b);
        connect(y, &QPushButton::clicked, this, [fb] { fb(); });
        row->addWidget(y);
      }
      propsLay->addLayout(row);
    };
    btnRow("แก้หลายชิ้น…", [this]{ workshop(); }, "ตรวจชน…", [this]{ checkInterference(); });
    btnRow("จัดกลุ่ม Ctrl+G", [this] { QTimer::singleShot(0, this, [this] { groupSelection(); }); },
           "แยกกลุ่ม Ctrl+Shift+G", [this] { QTimer::singleShot(0, this, [this] { ungroupSelection(); }); });
    btnRow("SketchUp (.dae)", [this] { exportFile("dae", true); }, "BIM (.ifc)", [this]{exportFile("ifc",true);});
    btnRow("ย้าย (M)", [this] { setTool(Tool::Move); }, "คัดลอก (Ctrl+C)", [this] { setTool(Tool::Copy); });
    btnRow("หมุน (Q)", [this] { setTool(Tool::Rotate); }, "สะท้อน (Shift+M)", [this] { setTool(Tool::Mirror); });
    btnRow("ซ่อนที่เลือก", [this] {
      pushUndo();
      for (int id : selMany)
        if (Body* b = model.body(id)) b->visible = false;
      selMany.clear();
      selBody = 0;
      view->setSelectedBodies({});
      view->refresh();
      fillTree();
      fillProps();
      setTitle();
    }, QString(), nullptr);
    QLabel* hint = new QLabel("คลิกวัสดุในแท็บวัสดุ = ใส่ให้ทุกชิ้นที่เลือก · คลิกขวาที่ชิ้นงาน = เลือก/ลบทั้งเลเยอร์ หรือทุกชิ้นแบบเดียวกัน");
    hint->setObjectName("muted");
    hint->setWordWrap(true);
    propsLay->addWidget(hint);
    QPushButton* dl = new QPushButton(QString("ลบที่เลือก %1 ชิ้น (Delete)").arg(selMany.size()));
    dl->setObjectName("danger");
    connect(dl, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { deleteSelection(); }); });
    propsLay->addWidget(dl);
  } else if (Body* b = model.body(selBody)) {
    const QVector<int> steps = stepsOf(b->id);
    const Feature* mk = nullptr;
    for (int sid : steps)
      if (const Feature* g = model.feat(sid); g && g->type != FT::Sketch) {
        mk = g;
        break;
      }
    title(b->name, mk ? Model::featureTitle(*mk) : QString("ชิ้นงาน"));
    // the sizes of the part, editable right here (no need to find its step)
    for (int sid : steps) {
      const Feature* g = model.feat(sid);
      if (!g) continue;
      if (steps.size() > 1) {
        QLabel* h = new QLabel(g->type == FT::Sketch ? QString("รูปที่วาด") : Model::featureTitle(*g));
        h->setObjectName("h3");
        h->setWordWrap(true);
        propsLay->addWidget(h);
      }
      if (!g->err.isEmpty()) {
        QLabel* e = new QLabel(g->err);
        e->setObjectName("error");
        e->setWordWrap(true);
        propsLay->addWidget(e);
      }
      fields(g);
    }
    if (!steps.isEmpty()) {
      QFrame* line = new QFrame;
      line->setFrameShape(QFrame::HLine);
      line->setObjectName("hline");
      propsLay->addWidget(line);
    }
    if (!form) form = newForm();
    QLineEdit* name = new QLineEdit(b->name);
    int id = b->id;
    connect(name, &QLineEdit::editingFinished, this, [this, id, name] {
      QString n = name->text().trimmed();
      Body* bb = model.body(id);
      if (!bb || n.isEmpty() || n == bb->name) return;
      QTimer::singleShot(0, this, [this, id, n] {
        if (Body* bb2 = model.body(id)) {
          pushUndo();
          bb2->name = n;
          fillTree();
          fillProps();
          setTitle();
        }
      });
    });
    form->addRow("ชื่อ", name);
    const Mat* m = MatLib::get().find(b->mat);
    QPushButton* mb = new QPushButton(m ? m->name : QString("ไม่มีวัสดุ"));
    if (m) mb->setIcon(MatLib::get().swatch(*m, 22));
    connect(mb, &QPushButton::clicked, this, [this] { tabs->setCurrentIndex(1); });
    form->addRow("วัสดุ", mb);
    propsLay->addLayout(form);
    if (model.shape.contains(id)) {
      GProp_GProps g;
      BRepGProp::VolumeProperties(model.shape[id], g);
      Bnd_Box bb;
      BRepBndLib::Add(model.shape[id], bb);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      QLabel* info = new QLabel(QString("ขนาด %1 × %2 × %3 มม.<br>ปริมาตร %4 ซม³")
                                    .arg(fmt(x1 - x0), fmt(y1 - y0), fmt(z1 - z0), fmt(std::abs(g.Mass()) / 1000.0)));
      info->setObjectName("muted");
      propsLay->addWidget(info);
    }
    {
      // its group: what moves with it
      const QVector<int> set = model.partSet(id);
      QHBoxLayout* gl = new QHBoxLayout;
      QLabel* gi = new QLabel(set.size() > 1 ? QString("อยู่ในกลุ่ม %1 ชิ้น · ย้ายไปด้วยกัน").arg(set.size()) : QString("ชิ้นเดี่ยว · ย้ายชิ้นเดียว"));
      gi->setObjectName("muted");
      gi->setWordWrap(true);
      gl->addWidget(gi, 1);
      QPushButton* gb = new QPushButton(set.size() > 1 ? "แยกกลุ่ม" : "รวมกลุ่ม…");
      gb->setToolTip(set.size() > 1 ? "แยกเป็นชิ้นเดี่ยว ย้ายทีละชิ้น (Ctrl+Shift+G)" : "เลือกหลายชิ้น (Ctrl+คลิก / ลากกรอบ) แล้วกด Ctrl+G");
      const bool grouped = set.size() > 1;
      connect(gb, &QPushButton::clicked, this, [this, grouped] {
        QTimer::singleShot(0, this, [this, grouped] {
          if (grouped) ungroupSelection();
          else if (selMany.size() > 1) groupSelection();
          else toast("เลือกชิ้นที่จะรวมเพิ่ม: Ctrl+คลิก หรือลากกรอบ แล้วกด Ctrl+G");
        });
      });
      gl->addWidget(gb);
      propsLay->addLayout(gl);
    }
    QHBoxLayout* mv = new QHBoxLayout;
    QPushButton* bm = new QPushButton("ย้าย (M)");
    QPushButton* bc = new QPushButton("คัดลอก (Ctrl+C)");
    connect(bm, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { setTool(Tool::Move); }); });
    connect(bc, &QPushButton::clicked, this, [this] { QTimer::singleShot(0, this, [this] { setTool(Tool::Copy); }); });
    mv->addWidget(bm);
    mv->addWidget(bc);
    propsLay->addLayout(mv);
    QPushButton* ex = new QPushButton("ส่งออกเฉพาะชิ้นนี้ (STL)…");
    connect(ex, &QPushButton::clicked, this, [this] { exportFile("stl", true); });
    propsLay->addWidget(ex);
    QPushButton* dae = new QPushButton("ส่งออกชิ้นนี้ · SketchUp (.dae)");
    connect(dae, &QPushButton::clicked, this, [this] { exportFile("dae", true); });
    propsLay->addWidget(dae);
    QPushButton* dl = new QPushButton("ลบชิ้นนี้ (Delete)");
    dl->setObjectName("danger");
    connect(dl, &QPushButton::clicked, this, [this, id] { QTimer::singleShot(0, this, [this, id] { deleteBody(id); }); });
    propsLay->addWidget(dl);
  } else if (toolPanel) {
    delete form;
    form = nullptr;
  } else {
    title("ยังไม่ได้เลือกอะไร", "คลิกชิ้นงานในจอ แล้วแก้ขนาดได้ที่นี่ทันที");
    QLabel* how = new QLabel(
        "<b>หลัก 3 ท่า</b><br>1. <b>วาด</b> สี่เหลี่ยม วงกลม หรือเส้น บนพื้นหรือบนหน้าชิ้นงาน<br>"
        "2. <b>ดึง</b> พื้นที่ที่วาดขึ้นเป็นชิ้นงาน ลากลงเพื่อเจาะ<br>3. <b>แต่ง</b> ลบมุมมน ลบเหลี่ยม ทำเปลือกบาง<br><br>"
        "คลิกชิ้นงานไหนก็แก้ตัวเลขย้อนหลังได้ตลอด ชิ้นอื่นที่ต่อกันปรับตามให้เอง<br><br>"
        "<b>คีย์ลัด</b> R สี่เหลี่ยม · C วงกลม · L เส้น · P ดึง · F มน · H รู · M ย้าย · Ctrl+C คัดลอก · Delete ลบ · "
        "B วัสดุ · Esc ยกเลิก · Ctrl+Z ย้อนกลับ<br><br>"
        "<b>ย้ายชิ้นงาน</b> ลากชิ้นงานด้วยเมาส์ซ้ายได้เลย กด Ctrl ค้าง = คัดลอก · ระหว่างลากกดลูกศร → ← ↑ ล็อคแกน X Y Z "
        "หรือกด Shift ค้างเพื่อล็อคแนวที่ขึ้นอยู่");
    how->setObjectName("muted");
    how->setWordWrap(true);
    propsLay->addWidget(how);
    delete form;
    form = nullptr;
  }
  propsLay->addStretch(1);
}

void MainWindow::fillMaterials() {
  MatLib& lib = MatLib::get();
  QString cat = matCat->currentData().toString();
  {
    QSignalBlocker b(matCat);
    QString keep = matCat->currentText();
    matCat->clear();
    matCat->addItem("วัสดุทั้งหมด", QString());
    for (const QString& c : lib.cats()) matCat->addItem(c, c);
    int i = matCat->findData(cat);
    matCat->setCurrentIndex(i < 0 ? 0 : i);
  }
  QString q = matSearch->text().trimmed();
  matList->clear();
  for (const Mat& m : lib.mats) {
    if (!cat.isEmpty() && m.cat != cat) continue;
    if (!q.isEmpty() && !m.name.contains(q, Qt::CaseInsensitive)) continue;
    QListWidgetItem* it = new QListWidgetItem(lib.swatch(m, 54), m.name);
    it->setData(Qt::UserRole, m.id);
    it->setToolTip(m.name);
    it->setTextAlignment(Qt::AlignHCenter | Qt::AlignTop);
    matList->addItem(it);
    if (m.id == curMat) it->setSelected(true);
  }
}

// ---------------------------------------------------------------- demo documents (also used for screenshots and tests)
static EdgeRef findEdge(const TopoDS_Shape& s, std::function<bool(const EdgeRef&, const TopoDS_Edge&)> pred);

void MainWindow::loadDemo(const QString& which) {
  if (which.startsWith("rc:")) {  // a toy vehicle kit, e.g. rc:truck, rc:digger:3 (control board 3), rc:car:1:x (exploded), rc:pickup:1:2 (style 2)
    const QStringList a = which.split(':');
    model.clear();
    model.ws = "toy";
    setWorkspace("toy", true);
    addVehicleKit(a.value(1));
    if (a.size() > 2) editKit(1, [a](Feature& g) { g.P["ctl"] = a[2].toInt(); }, "demo");
    if (a.size() > 3) editKit(1, [a](Feature& g) { (a[3] == "x" ? g.P["exp"] : g.P["style"]) = a[3] == "x" ? 1 : a[3].toInt(); }, "demo");
    dirty = false;
    setTitle();
    return;
  }
  model.clear();
  auto add = [&](Feature f) {
    f.id = model.newId();
    model.feats.push_back(f);
    return f.id;
  };
  if (which == "arch") {
    model.ws = "arch";
    Feature sk;
    sk.type = FT::Sketch;
    SkShape r;
    r.t = "rect";
    r.v[0] = -300; r.v[1] = -300; r.v[2] = 8600; r.v[3] = 6600;
    sk.shapes = {r};
    int skid = add(sk);
    Feature ex;
    ex.type = FT::Extrude;
    ex.sketch = skid;
    ex.picks = {QPointF(0, 0)};
    ex.dist = 150;
    ex.body = model.addBody("พื้น ค.ส.ล.", "concrete");
    add(ex);
    Feature w;
    w.type = FT::Wall;
    w.pl.o = gp_Pnt(0, 0, 150);
    w.pts = {{0, 0}, {8000, 0}, {8000, 6000}, {0, 6000}, {0, 0}};
    w.th = 150;
    w.h = 2800;
    w.body = model.addBody("ผนังภายนอก", "brick");
    add(w);
    Feature w2;
    w2.type = FT::Wall;
    w2.pl.o = gp_Pnt(0, 0, 150);
    w2.pts = {{4500, 0}, {4500, 6000}};
    w2.th = 100;
    w2.h = 2800;
    w2.body = model.addBody("ผนังกั้นห้อง", "plaster");
    add(w2);
    // door and windows cut through the front wall (face at y = -75)
    Feature op;
    op.type = FT::Sketch;
    op.pl.o = gp_Pnt(0, -75, 0);
    op.pl.n = gp_Dir(0, -1, 0);
    op.pl.x = gp_Dir(1, 0, 0);
    SkShape d;
    d.t = "rect";
    d.v[0] = 1800; d.v[1] = 150; d.v[2] = 1000; d.v[3] = 2200;
    SkShape w1 = d;
    w1.v[0] = 5200; w1.v[1] = 1050; w1.v[2] = 1200; w1.v[3] = 1200;
    SkShape w3 = w1;
    w3.v[0] = 3000;
    op.shapes = {d, w1, w3};
    op.host = 0;
    int opid = add(op);
    Feature cut;
    cut.type = FT::Extrude;
    cut.sketch = opid;
    cut.picks = {QPointF(2300, 1000), QPointF(5800, 1600), QPointF(3600, 1600)};
    cut.dist = -150;
    cut.mode = M_CUT;
    cut.body = model.bodies[1].id;
    add(cut);
    filePath.clear();
  } else if (which == "gears") {
    // a small gearbox for the assembly page: plate, three meshing gears, a shaft and a sliding rack-like bar
    model.ws = "mech";
    Feature pl;
    pl.type = FT::Sketch;
    SkShape r;
    r.t = "rect";
    r.v[0] = -70; r.v[1] = -45; r.v[2] = 150; r.v[3] = 130; r.v[4] = 8;
    pl.shapes = {r};
    int plid = add(pl);
    Feature ex;
    ex.type = FT::Extrude;
    ex.sketch = plid;
    ex.picks = {QPointF(0, 0)};
    ex.dist = 8;
    ex.body = model.addBody("แผ่นฐาน", "alu_raw");
    add(ex);
    struct G { const char* name; const char* mat; int z; double x, y; };
    const G gs[] = {{"เฟืองขับ 30 ฟัน", "brass", 30, -25, 0}, {"เฟือง 15 ฟัน", "steel", 15, 20, 0}, {"เฟือง 20 ฟัน", "abs_blue", 20, 20 + 35 * 0.80901699, 35 * 0.58778525}};
    int gb[3];
    for (int i = 0; i < 3; ++i) {
      Feature g;
      g.type = FT::Gear;
      g.z = gs[i].z;
      g.m = 2;
      g.th = 10;
      g.bore = 8;
      g.pl.o = gp_Pnt(gs[i].x, gs[i].y, 12);
      g.body = gb[i] = model.addBody(QString::fromUtf8(gs[i].name), gs[i].mat);
      add(g);
    }
    // shaft through the driving gear
    Feature sh;
    sh.type = FT::Sketch;
    sh.pl.o = gp_Pnt(-25, 0, 8);
    SkShape c;
    c.t = "circle";
    c.v[2] = 4;
    sh.shapes = {c};
    int shid = add(sh);
    Feature se;
    se.type = FT::Extrude;
    se.sketch = shid;
    se.picks = {QPointF(0, 0)};
    se.dist = 40;
    se.mode = M_NEW;
    se.body = model.addBody("เพลา", "steel");
    add(se);
    // a sliding block next to the gears
    Feature bk;
    bk.type = FT::Sketch;
    bk.pl.o = gp_Pnt(0, 0, 8);
    SkShape br;
    br.t = "rect";
    br.v[0] = -60; br.v[1] = 50; br.v[2] = 40; br.v[3] = 22; br.v[4] = 3;
    bk.shapes = {br};
    int bkid = add(bk);
    Feature be;
    be.type = FT::Extrude;
    be.sketch = bkid;
    be.picks = {QPointF(-40, 61)};
    be.dist = 16;
    be.mode = M_NEW;
    be.body = model.addBody("แท่นเลื่อน", "abs_red");
    add(be);
    model.rebuild();
    auto joint = [&](int body, int type, gp_Pnt o, gp_Dir d) {
      Joint j;
      j.id = model.newId();
      j.type = type;
      j.body = body;
      j.o = o;
      j.d = d;
      model.joints.push_back(j);
      return j.id;
    };
    int j0 = joint(gb[0], Joint::Revolute, gp_Pnt(-25, 0, 0), gp::DZ());
    model.joints.last().speed = 20;
    int j1 = joint(gb[1], Joint::Revolute, gp_Pnt(20, 0, 0), gp::DZ());
    model.joints.last().follow = j0;
    model.joints.last().ratio = -30.0 / 15.0;
    model.joints.last().drive = false;
    joint(gb[2], Joint::Revolute, gp_Pnt(gs[2].x, gs[2].y, 0), gp::DZ());
    model.joints.last().follow = j1;
    model.joints.last().ratio = -15.0 / 20.0;
    model.joints.last().drive = false;
    int shaftBody = se.body;
    Joint jf;
    jf.id = model.newId();
    jf.type = Joint::Fixed;
    jf.body = shaftBody;
    jf.base = gb[0];
    model.joints.push_back(jf);
    joint(be.body, Joint::Slider, gp_Pnt(-40, 61, 8), gp::DX());
    model.joints.last().stroke = 30;
    model.joints.last().speed = 30;
  } else if (which == "print") {
    // print parts: a pétanque jack whole and in halves, and two racing grilles
    model.ws = "toy";
    auto part = [&](const QString& kind, double x, double y, const QString& name, const char* mat, QMap<QString, double> P) {
      Feature q;
      q.type = FT::Part;
      q.S["kind"] = kind;
      q.P = P;
      q.pl.o = gp_Pnt(x, y, 0);
      q.body = model.addBody(name, mat);
      add(q);
    };
    part("ball", -150, 40, "ลูกแก่นเปตอง", "abs_red", {{"d", 30}, {"target", 15}, {"infill", 81}});
    part("ball", -150, -30, "ลูกแก่นสองซีก", "abs_red", {{"d", 30}, {"halves", 1}, {"pins", 2}});
    part("grille", 30, 60, "ตะแกรงรังผึ้ง", "pla_gunmetal", {{"w", 200}, {"h", 80}, {"pat", 0}, {"hd", 4}});
    part("grille", 30, -50, "ตะแกรงข้าวหลามตัด", "pla_gunmetal", {{"w", 200}, {"h", 80}, {"pat", 1}, {"rib", 1.2}});
  } else if (which == "toy") {
    model.ws = "toy";
    const char* cols[] = {"abs_red", "abs_yellow", "abs_blue"};
    int nx[] = {2, 2, 2}, ny[] = {4, 2, 3};
    double xs[] = {0, 24, 0}, ys[] = {0, 0, 40};
    for (int i = 0; i < 3; ++i) {
      Feature b;
      b.type = FT::Brick;
      b.pl.o = gp_Pnt(xs[i], ys[i], 0);
      b.nx = nx[i];
      b.ny = ny[i];
      b.body = model.addBody(QString("ตัวต่อ %1").arg(i + 1), cols[i]);
      add(b);
    }
  } else {
    model.ws = "mech";
    // flange: rounded base 80 x 80 x 10, boss Ø44 x 25, bore Ø20, 4 x M6 clearance holes, fillets
    Feature sk;
    sk.type = FT::Sketch;
    SkShape r;
    r.t = "rect";
    r.v[0] = -40; r.v[1] = -40; r.v[2] = 80; r.v[3] = 80; r.v[4] = 8;
    sk.shapes = {r};
    int s1 = add(sk);
    int body = model.addBody("หน้าแปลนยึดเพลา", "alu_raw");
    Feature e1;
    e1.type = FT::Extrude;
    e1.sketch = s1;
    e1.picks = {QPointF(0, 0)};
    e1.dist = 10;
    e1.body = body;
    add(e1);
    Feature sk2;
    sk2.type = FT::Sketch;
    sk2.pl.o = gp_Pnt(0, 0, 10);
    sk2.host = body;
    SkShape c;
    c.t = "circle";
    c.v[2] = 22;
    sk2.shapes = {c};
    int s2 = add(sk2);
    Feature e2;
    e2.type = FT::Extrude;
    e2.sketch = s2;
    e2.picks = {QPointF(0, 0)};
    e2.dist = 25;
    e2.body = body;
    add(e2);
    Feature h;
    h.type = FT::Hole;
    h.pl.o = gp_Pnt(0, 0, 35);
    h.dia = 20;
    h.body = body;
    add(h);
    for (int i = 0; i < 4; ++i) {
      Feature hh;
      hh.type = FT::Hole;
      hh.pl.o = gp_Pnt(i % 2 ? 28 : -28, i / 2 ? 28 : -28, 10);
      hh.dia = 6.6;
      hh.body = body;
      add(hh);
    }
    model.rebuild();
    Feature fl;
    fl.type = FT::Fillet;
    fl.body = body;
    fl.r = 3;
    fl.edges.push_back(findEdge(model.shape[body], [](const EdgeRef& e, const TopoDS_Edge&) {
      return std::abs(e.p.Z() - 10) < 1e-3 && std::abs(std::hypot(e.p.X(), e.p.Y()) - 22) < 1e-3;
    }));
    add(fl);
    model.rebuild();
    Feature f2;
    f2.type = FT::Fillet;
    f2.body = body;
    f2.r = 1.5;
    f2.edges.push_back(findEdge(model.shape[body], [](const EdgeRef& e, const TopoDS_Edge&) {
      return std::abs(e.p.Z() - 35) < 1e-3 && std::abs(std::hypot(e.p.X(), e.p.Y()) - 22) < 1e-3;
    }));
    add(f2);
    Feature g;
    g.type = FT::Gear;
    g.pl.o = gp_Pnt(110, 0, 0);
    g.z = 24;
    g.m = 2.5;
    g.th = 12;
    g.bore = 20;
    g.body = model.addBody("เฟือง 24 ฟัน", "brass");
    add(g);
  }
  if (which == "plan" || which == "building") {
    // the sample architect's plan, and (building) a small structure drawn on it with the building tools
    model.reset();
    model.ws = "arch";
    QFile pf(":/sample-plan.dxf");
    pf.open(QIODevice::ReadOnly);
    std::shared_ptr<PlanBlob> blob = std::make_shared<PlanBlob>();
    blob->dxf = pf.readAll();
    blob->data = std::make_shared<PlanData>();
    QString perr;
    Plan::parse(blob->dxf, 1, *blob->data, &perr);
    PlanRef ref;
    ref.id = model.newId();
    ref.name = "แปลนพื้นชั้น 2";
    model.planStore[ref.id] = blob;
    model.plans.push_back(ref);
    model.planOrigin = true;
    if (which == "building") {
      auto mk = [&](const QString& name, const QString& mat, const QString& layer) {
        int id = model.addBody(name, mat);
        model.body(id)->layer = layer;
        return id;
      };
      const double xs[] = {0, 5000, 10000, 12800}, ys[] = {0, 6000};
      int n = 0;
      for (double x : xs)
        for (double y : ys) {
          Feature c;
          c.type = FT::Member;
          c.S["sec"] = "RECT 300x300";
          c.S["kind"] = "column";
          c.S["group"] = "rc";
          c.p3 = {gp_Pnt(x, y, 0), gp_Pnt(x, y, 3000)};
          c.body = mk(QString("เสา %1").arg(++n), "concrete", "เสา");
          add(c);
        }
      n = 0;
      for (double y : ys)
        for (int i = 0; i + 1 < 4; ++i) {
          Feature b;
          b.type = FT::Member;
          b.S["sec"] = "RECT 200x500";
          b.S["kind"] = "beam";
          b.S["group"] = "rc";
          b.P["anchor"] = 1;
          b.p3 = {gp_Pnt(xs[i], y, 3000), gp_Pnt(xs[i + 1], y, 3000)};
          b.body = mk(QString("คาน %1").arg(++n), "concrete", "คาน");
          add(b);
        }
      Feature sl;
      sl.type = FT::Slab;
      sl.pl.o = gp_Pnt(0, 0, 3150);
      sl.pts = {{-600, -600}, {13400, -600}, {13400, 6600}, {-600, 6600}};
      sl.th = 150;
      sl.body = mk("พื้น 1", "concrete", "พื้น");
      add(sl);
      Feature dr;
      dr.type = FT::Drop;
      dr.pl = sl.pl;
      dr.pts = {{1000, 3600}, {4000, 3600}, {4000, 5600}, {1000, 5600}};
      dr.P["d"] = 50;
      dr.P["t"] = 150;
      dr.body = sl.body;
      add(dr);
      // a steel frame beside the building: H columns on base plates, an I beam trimmed to the columns
      int sc[2];
      for (int k = 0; k < 2; ++k) {
        Feature c;
        c.type = FT::Member;
        c.S["sec"] = "H 150x150x7x10";
        c.S["kind"] = "column";
        c.S["group"] = "steel";
        c.p3 = {gp_Pnt(16000, k * 6000, 20), gp_Pnt(16000, k * 6000, 3000)};
        c.body = sc[k] = mk(QString("เสาเหล็ก %1").arg(k + 1), "steel_primer", "เหล็กรูปพรรณ");
        add(c);
        Feature p;
        p.type = FT::Plate;
        p.pl.o = gp_Pnt(16000, k * 6000, 0);
        p.P["w"] = 300;
        p.P["h"] = 300;
        p.P["t"] = 20;
        p.P["bd"] = 16;
        p.P["bl"] = 150;
        p.body = mk(QString("เพลทฐาน %1").arg(k + 1), "steel_primer", "แผ่นเหล็ก");
        p.body2 = mk(QString("น็อตฐาน %1").arg(k + 1), "steel_galv", "น็อต");
        add(p);
      }
      Feature sb;
      sb.type = FT::Member;
      sb.S["sec"] = "H 200x100x5.5x8";
      sb.S["kind"] = "beam";
      sb.S["group"] = "steel";
      sb.P["anchor"] = 1;
      sb.p3 = {gp_Pnt(16000, -200, 3000), gp_Pnt(16000, 6200, 3000)};
      sb.body = mk("คานเหล็ก 1", "steel_primer", "เหล็กรูปพรรณ");
      add(sb);
      for (int k = 0; k < 2; ++k) {
        Feature w;
        w.type = FT::Weld;
        w.body = sc[k];
        w.src = sb.body;
        add(w);
      }
      // stick curtain wall on the glass line of the plan
      Feature cw;
      cw.type = FT::Curtain;
      cw.pts = {{-600, -781}, {13400, -781}};
      cw.h = 3500;
      cw.P["sp"] = 1400;
      cw.P["fh"] = 3500;
      cw.body = mk("โครงผนังกระจก 1", "alu_silver", "อลูมิเนียม");
      cw.body2 = mk("กระจก 1", "glass_blue", "กระจก");
      cw.body3 = mk("เหล็กฉากยึด 1", "steel_galv", "ขายึดเหล็ก");
      add(cw);
      // composite panels on the back, flanges folded towards the building
      for (int k = 0; k < 3; ++k) {
        Feature pn;
        pn.type = FT::Panel;
        pn.pl.o = gp_Pnt(13400 - k * 1000, 6650, 600);
        pn.pl.n = gp_Dir(0, 1, 0);
        pn.pl.x = gp_Dir(-1, 0, 0);
        pn.S["kind"] = "acp";
        pn.P["w"] = 990;
        pn.P["h"] = 2400;
        pn.P["t"] = 4;
        for (int e = 0; e < 4; ++e) pn.S[QString("e%1").arg(e)] = "25, 15";
        pn.body = mk(QString("แผ่นคอมโพสิต %1").arg(k + 1), k == 1 ? "acp_champagne" : "acp_grey", "แผ่นคอมโพสิต");
        add(pn);
      }
    }
    filePath.clear();
  }
  if (which == "roof") {
    // a gable roof of prefab steel trusses on six columns, with purlins, the sheet and gutters on both eaves
    model.reset();
    model.ws = "arch";
    auto mk = [&](const QString& name, const QString& mat, const QString& layer) {
      int id = model.addBody(name, mat);
      model.body(id)->layer = layer;
      return id;
    };
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 2; ++j) {
        Feature c;
        c.type = FT::Member;
        c.S["group"] = "steel";
        c.S["kind"] = "column";
        c.S["sec"] = "H 150x150x7x10";
        c.p3 = {gp_Pnt(i * 6000, j * 8000, 0), gp_Pnt(i * 6000, j * 8000, 3000)};
        c.body = mk(QString("เสาเหล็ก %1").arg(i * 2 + j + 1), "steel_primer", "เหล็กรูปพรรณ");
        add(c);
      }
    Feature rf;
    rf.type = FT::Roof;
    rf.pl.o = gp_Pnt(0, 0, 3000);
    rf.P["w"] = 12000;
    rf.P["d"] = 8000;
    rf.body = mk("โครงถักหลังคา 1", "steel_galv", "โครงหลังคา");
    rf.body2 = mk("แป 1", "steel_galv", "โครงหลังคา");
    rf.body3 = mk("แผ่นหลังคา 1", "roof_red", "หลังคา");
    QVector<Feature> gs = Build::roofGutters(rf, model);
    add(rf);
    for (int k = 0; k < gs.size(); ++k) {
      gs[k].body = mk(QString("โครงรางน้ำ %1").arg(k + 1), "steel_primer", "รางน้ำ");
      gs[k].body2 = mk(QString("รางน้ำ %1").arg(k + 1), "steel_galv", "รางน้ำ");
      add(gs[k]);
    }
    filePath.clear();
  }
  if (which == "kits") {
    // stairs, a spiral stair, composite cladding round a U stair's parapet, door and window sets in a wall
    model.reset();
    model.ws = "arch";
    auto mk = [&](const QString& name, const QString& mat, const QString& layer) {
      int id = model.addBody(name, mat);
      model.body(id)->layer = layer;
      return id;
    };
    Feature us;
    us.type = FT::Stair;
    us.P["kind"] = 2;
    us.P["w"] = 1100;
    us.P["gap"] = 200;
    us.P["par"] = 2;
    us.body = mk("บันได 1", "concrete", "บันได");
    us.body2 = mk("ผนังราวบันได 1", "plaster", "บันได");
    add(us);
    Feature cl;
    cl.type = FT::Clad;
    cl.src = us.body2;
    cl.P["t"] = 4;
    cl.P["gap"] = 20;
    cl.P["pw"] = 1220;
    cl.body = mk("หุ้มคอมโพสิต 1", "acp_champagne", "แผ่นคอมโพสิต");
    add(cl);
    Feature sp;
    sp.type = FT::Stair;
    sp.pl.o = gp_Pnt(7000, 1200, 0);
    sp.P["kind"] = 3;
    sp.P["R"] = 900;
    sp.P["sweep"] = 330;
    sp.P["style"] = 1;
    sp.P["par"] = 1;
    sp.body = mk("บันไดวน 1", "steel_primer", "บันได");
    sp.body2 = mk("ราวบันไดวน 1", "ss_hairline", "บันได");
    sp.body3 = mk("เสากลางบันไดวน 1", "steel_primer", "บันได");
    add(sp);
    Feature w;
    w.type = FT::Wall;
    w.pts = {{-1000, -2500}, {9000, -2500}};
    w.th = 200;
    w.h = 2800;
    w.body = mk("ผนัง 1", "plaster", "ผนัง");
    add(w);
    const double xs[] = {0, 2600, 5200, 7600}, ws[] = {900, 1800, 1200, 1000}, hs[] = {2100, 1200, 1200, 600}, sill[] = {0, 900, 900, 1500};
    const int kinds[] = {0, 3, 4, 6};
    for (int i = 0; i < 4; ++i) {
      Feature op;
      op.type = FT::Opening;
      op.src = w.body;
      op.pl.o = gp_Pnt(xs[i], -2600, sill[i]);
      op.pl.n = gp_Dir(0, -1, 0);
      op.pl.x = gp_Dir(1, 0, 0);
      op.P["kind"] = kinds[i];
      op.P["w"] = ws[i];
      op.P["h"] = hs[i];
      op.P["wt"] = 200;
      op.body = mk(QString("วงกบ %1").arg(i + 1), "alu_black", "ประตูหน้าต่าง");
      op.body2 = mk(QString("กระจก %1").arg(i + 1), "glass_tint", "กระจก");
      if (kinds[i] <= 1) op.body3 = mk(QString("บานประตู %1").arg(i + 1), "teak", "ประตูหน้าต่าง");
      add(op);
    }
    filePath.clear();
  }
  if (which == "alu") {
    // aluminium shop: a frame of members not joined yet, a window divided into bays, a door with a side light,
    // a tall aluminium post for the wind check, a stick curtain wall and composite panels
    model.reset();
    model.ws = "alu";
    auto mk = [&](const QString& name, const QString& mat, const QString& layer) {
      int id = model.addBody(name, mat);
      model.body(id)->layer = layer;
      return id;
    };
    int n = 0;
    auto member = [&](gp_Pnt p0, gp_Pnt p1, const QString& sec) {
      Feature f;
      f.type = FT::Member;
      f.S["group"] = "alu";
      f.S["kind"] = "alu";
      f.S["sec"] = sec;
      f.p3 = {p0, p1};
      f.body = mk(QString("อลูมิเนียม %1").arg(++n), "alu_white", "อลูมิเนียม");
      add(f);
      return f.body;
    };
    const QString box = "ALU 44.5x101.6x1.6";
    member({0, 0, 0}, {1800, 0, 0}, box);
    member({1800, 0, 0}, {1800, 0, 1500}, box);
    member({1800, 0, 1500}, {0, 0, 1500}, box);
    member({0, 0, 1500}, {0, 0, 0}, box);
    member({900, 0, 0}, {900, 0, 1500}, box);
    member({-900, 0, 0}, {-900, 0, 3600}, "ALU 50.8x101.6x1.8");
    Feature w;
    w.type = FT::Wall;
    w.pts = {{-600, 1500}, {5400, 1500}};
    w.th = 200;
    w.h = 2800;
    w.body = mk("ผนัง 1", "plaster", "ผนัง");
    add(w);
    for (int i = 0; i < 2; ++i) {
      Feature op;
      op.type = FT::Opening;
      op.src = w.body;
      op.pl.o = gp_Pnt(i ? 3800 : 1000, 1400, i ? 0 : 800);
      op.pl.n = gp_Dir(0, -1, 0);
      op.pl.x = gp_Dir(1, 0, 0);
      op.P["kind"] = i ? 0 : 3;
      op.P["w"] = i ? 1600 : 2000;
      op.P["h"] = i ? 2400 : 1600;
      op.P["wt"] = 200;
      Alu::Grid g;
      if (i) {
        g.rows = {2100};
        g.cols = {{900}, {}};
        g.cells = {{"D", "F"}, {"F"}};
      } else {
        g.rows = {1150};
        g.cols = {{1000}, {700, 1300}};
        g.cells = {{"S", "S"}, {"F", "A", "F"}};
      }
      Alu::setGrid(op, g);
      op.body = mk(QString("วงกบ %1").arg(i + 1), "alu_black", "ประตูหน้าต่าง");
      op.body2 = mk(QString("กระจก %1").arg(i + 1), "glass_tint", "กระจก");
      op.body3 = mk(QString("บานและอุปกรณ์ %1").arg(i + 1), "alu_black", "ประตูหน้าต่าง");
      add(op);
    }
    // round a corner on a corner post, with one transom drawn at a slope
    Feature cw;
    cw.type = FT::Curtain;
    cw.pts = {{6400, 1500}, {10600, 1500}, {10600, 4300}};
    cw.h = 7000;
    cw.P["sp"] = 1400;
    cw.P["fh"] = 3500;
    cw.P["corner"] = 2;
    cw.S["tl"] = "0 5000 4200 5400";
    cw.body = mk("โครงผนังกระจก 1", "alu_silver", "อลูมิเนียม");
    cw.body2 = mk("กระจก ผนังกระจก", "glass_blue", "กระจก");
    cw.body3 = mk("เหล็กฉากยึด 1", "steel_galv", "ขายึดเหล็ก");
    add(cw);
    for (int k = 0; k < 4; ++k) {
      Feature pn;
      pn.type = FT::Panel;
      pn.pl.o = gp_Pnt(k < 2 ? -1300 - k * 1250 : -3800 - (k - 2) * 650, 1700, 300);
      pn.pl.n = gp_Dir(0, -1, 0);
      pn.pl.x = gp_Dir(1, 0, 0);
      pn.S["kind"] = "acp";
      pn.P["w"] = k < 2 ? 1150 : 560;
      pn.P["h"] = k < 2 ? 2350 : 1150;
      pn.P["t"] = 4;
      for (int e = 0; e < 4; ++e) pn.S[QString("e%1").arg(e)] = "25";
      pn.body = mk(QString("แผ่นคอมโพสิต %1").arg(k + 1), "acp_grey", "แผ่นคอมโพสิต");
      add(pn);
    }
    filePath.clear();
  }
  undoStack.clear();
  redoStack.clear();
  selBody = selFeature = 0;
  selMany.clear();
  dirty = false;
  setWorkspace(model.ws, true);
  rebuild();
  view->plansChanged();
  view->fitAll();
}

static EdgeRef findEdge(const TopoDS_Shape& s, std::function<bool(const EdgeRef&, const TopoDS_Edge&)> pred) {
  for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More(); ex.Next()) {
    TopoDS_Edge e = TopoDS::Edge(ex.Current());
    EdgeRef r = Model::edgeRef(e);
    if (pred(r, e)) return r;
  }
  return EdgeRef();
}

// ---------------------------------------------------------------- assembly page
QString MainWindow::jointText(const Joint& j) const {
  auto nameOf = [this](int id) {
    for (const Body& b : model.bodies)
      if (b.id == id) return b.name;
    return QString("พื้น");
  };
  if (j.type == Joint::Fixed) return "ยึดกับ " + nameOf(j.base);
  QString kind = j.type == Joint::Revolute ? "หมุน" : "เลื่อน";
  if (j.follow) {
    for (const Joint& f : model.joints)
      if (f.id == j.follow) return QString("%1 ตาม %2 ×%3").arg(kind, nameOf(f.body), fmt(j.ratio));
  }
  if (!j.drive) return kind + " (ไม่มีมอเตอร์)";
  return j.type == Joint::Revolute ? QString("หมุน %1 รอบ/นาที").arg(fmt(j.speed)) : QString("เลื่อน %1 มม. · %2 มม./วิ").arg(fmt(j.stroke), fmt(j.speed));
}

void MainWindow::setStage(bool on) {
  setPlaying(false);
  playT = 0;
  if (playTime) playTime->setText("0.0 วิ");
  {
    QSignalBlocker b(explodeSlider);
    explodeSlider->setValue(0);
  }
  if (asmStage != on) {
    asmStage = on;
    view->setAssembly(on);
  }
  stageDrop->setText(on ? "ประกอบ" : "ออกแบบ");
  stageDrop->setIcon(icon(on ? "mate" : "push", 28));
  ribbonStack->setCurrentIndex(on ? 1 : 0);
  fitRibbonLater();
  bottomStack->setCurrentIndex(on ? 1 : 0);
  bottomStack->setVisible(on || showSteps);
  setTool(Tool::Select);
  if (on) view->fitAll();
  fillTree();
  fillProps();
  fillJointChips();
}

void MainWindow::asmChange(const QString& what, std::function<void()> edit) {
  setPlaying(false);
  pushUndo();
  edit();
  model.pruneJoints();
  view->refresh();
  fillTree();
  fillProps();
  fillJointChips();
  setTitle();
  undoBtn->setEnabled(!undoStack.isEmpty());
  redoBtn->setEnabled(!redoStack.isEmpty());
  Q_UNUSED(what);
}

void MainWindow::setPlaying(bool on) {
  if (on) {
    bool any = false;
    for (const Joint& j : model.joints)
      if (j.type != Joint::Fixed && (j.drive || j.follow)) any = true;
    if (!any) {
      toast("ยังไม่มีชิ้นไหนขยับ: ใส่ข้อต่อหมุนหรือเลื่อนก่อน แล้วค่อยกดเล่น", true);
      on = false;
    }
  }
  playing = on;
  if (on) {
    if (view->tool() != Tool::Select && view->tool() != Tool::Paint) setTool(Tool::Select);
    playClock.restart();
    playTimer->start();
  } else if (playTimer) {
    playTimer->stop();
  }
  for (QToolButton* b : {playBtn, playBtn2}) {
    if (!b) continue;
    b->setIcon(icon(on ? "pause" : "play", b == playBtn ? 28 : 16));
    b->setText(on ? "หยุด" : "เล่น");
  }
}

void MainWindow::resetMotion() {
  setPlaying(false);
  playT = 0;
  if (playTime) playTime->setText("0.0 วิ");
  {
    QSignalBlocker b(explodeSlider);
    explodeSlider->setValue(0);
  }
  view->setExplode(0);
  view->setTime(0);
}

void MainWindow::fillJointChips() {
  if (!jointLay) return;
  while (QLayoutItem* it = jointLay->takeAt(0)) {
    if (it->widget()) it->widget()->deleteLater();
    delete it;
  }
  for (const Joint& j : model.joints) {
    const Body* b = model.body(j.body);
    if (!b) continue;
    QToolButton* c = new QToolButton;
    c->setObjectName("chip");
    // the light "checked" chip needs the dark icon, not the white one made for filled buttons
    c->setIcon(QIcon(icon(j.type == Joint::Revolute ? "jrev" : j.type == Joint::Slider ? "jslide" : "jfix", 16).pixmap(16, QIcon::Normal, QIcon::Off)));
    c->setIconSize(QSize(16, 16));
    c->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    c->setText(b->name);
    c->setToolTip(jointText(j));
    c->setCheckable(true);
    c->setChecked(j.body == selBody);
    c->setCursor(Qt::PointingHandCursor);
    int id = j.body;
    connect(c, &QToolButton::clicked, this, [this, id] { selectBody(id); });
    jointLay->addWidget(c);
  }
  if (model.joints.isEmpty()) {
    QLabel* l = new QLabel("ยังไม่มีข้อต่อ · ใช้เครื่องมือกลุ่ม 2 ข้อต่อ");
    l->setObjectName("muted");
    jointLay->addWidget(l);
  }
  jointLay->addStretch(1);
}

void MainWindow::fillAsmProps() {
  while (QLayoutItem* it = propsLay->takeAt(0)) {
    if (it->widget()) it->widget()->deleteLater();
    else if (QLayout* sub = it->layout()) {
      while (sub->count() > 0) {
        QLayoutItem* c = sub->takeAt(0);
        if (!c) break;
        if (c->widget()) c->widget()->deleteLater();
        delete c;
      }
    }
    delete it;
  }
  auto label = [&](const QString& t, const char* obj) {
    QLabel* l = new QLabel(t);
    l->setObjectName(obj);
    l->setWordWrap(true);
    propsLay->addWidget(l);
    return l;
  };
  // edits from this panel go through the same undo-able path, after the widget's own signal has returned
  auto later = [this](const QString& what, std::function<void()> fn) {
    QTimer::singleShot(0, this, [this, what, fn] { asmChange(what, fn); });
  };
  const Body* b = model.body(selBody);
  if (!b) {
    label("หน้าประกอบ & เล่นการทำงาน", "h2");
    label("<b>1 จัดวาง</b> ย้าย / หมุนด้วยลูกศรบนชิ้นงาน หรือใช้ <b>ประกบ</b> คลิกหน้าชิ้นหนึ่งแล้วคลิกหน้าอีกชิ้น ให้แปะชิดหรือสวมแกนเดียวกัน"
          "<br><br><b>2 ข้อต่อ</b> บอกว่าชิ้นไหน <b>หมุนรอบแกน</b> ไหน <b>เลื่อน</b> ไปทางไหน หรือ <b>ยึดติด</b> ไปกับชิ้นไหน"
          "<br><br><b>3 ขับเคลื่อน</b> ตั้งมอเตอร์ในแผงนี้ และใช้ <b>ขบกัน</b> ให้เฟืองหมุนตามกัน (คิดอัตราทดจากจำนวนฟันให้) แล้วกด <b>เล่น</b>"
          "<br><br>แถบ <b>แยกชิ้น</b> ด้านล่างใช้ดูชิ้นส่วนแบบกระจายออก",
          "muted");
    label(QString("ชิ้นงาน %1 ชิ้น · ข้อต่อ %2").arg(model.bodies.size()).arg(model.joints.size()), "muted");
    propsLay->addStretch(1);
    return;
  }
  const int bid = b->id;
  label(b->name, "h2");
  const Joint* j = model.jointOf(bid);
  label(j ? jointText(*j) : QString("อยู่กับที่"), "muted");
  QFormLayout* form = new QFormLayout;
  form->setLabelAlignment(Qt::AlignLeft);
  form->setHorizontalSpacing(10);
  form->setVerticalSpacing(8);
  propsLay->addLayout(form);

  QComboBox* kind = new QComboBox;
  kind->addItems({"อยู่กับที่", "หมุนรอบแกน", "เลื่อนไปกลับ", "ยึดติดกับชิ้นอื่น"});
  kind->setCurrentIndex(j ? j->type + 1 : 0);
  connect(kind, &QComboBox::currentIndexChanged, this, [this, bid, later](int k) {
    later("เปลี่ยนการเคลื่อนที่", [this, bid, k] {
      if (k == 0) {
        for (int i = 0; i < model.joints.size(); ++i)
          if (model.joints[i].body == bid) model.joints.removeAt(i--);
        return;
      }
      Joint* jj = model.jointOf(bid);
      if (!jj) {
        Joint n;
        n.id = model.newId();
        n.body = bid;
        Bnd_Box bb;
        BRepBndLib::Add(model.placedShape(bid), bb);
        if (!bb.IsVoid()) n.o = gp_Pnt((bb.CornerMin().XYZ() + bb.CornerMax().XYZ()) / 2);
        model.joints.push_back(n);
        jj = &model.joints.last();
      }
      jj->type = k - 1;
      if (jj->type == Joint::Fixed && !jj->base)
        for (const Body& o : model.bodies)
          if (o.id != bid && !model.dependsOn(o.id, bid)) {
            jj->base = o.id;
            break;
          }
    });
  });
  form->addRow("การเคลื่อนที่", kind);

  if (j) {
    QComboBox* base = new QComboBox;
    base->addItem(j->type == Joint::Fixed ? "— เลือกชิ้น —" : "พื้น (อยู่กับที่)", 0);
    for (const Body& o : model.bodies)
      if (o.id != bid && !model.dependsOn(o.id, bid)) base->addItem(o.name, o.id);
    base->setCurrentIndex(std::max(0, base->findData(j->base)));
    connect(base, &QComboBox::currentIndexChanged, this, [this, bid, base, later](int) {
      int to = base->currentData().toInt();
      later("เปลี่ยนชิ้นที่ติดอยู่", [this, bid, to] {
        if (Joint* jj = model.jointOf(bid)) jj->base = to;
      });
    });
    form->addRow(j->type == Joint::Fixed ? "ยึดกับ" : "ติดอยู่กับ", base);
  }

  if (j && j->type != Joint::Fixed) {
    const bool rev = j->type == Joint::Revolute;
    auto spin = [&](const QString& name, double v, double lo, double hi, int dec, const QString& suffix, std::function<void(Joint&, double)> set) {
      QDoubleSpinBox* sb = new QDoubleSpinBox;
      sb->setRange(lo, hi);
      sb->setDecimals(dec);
      sb->setValue(v);
      sb->setSuffix(suffix);
      sb->setKeyboardTracking(false);
      sb->setAccelerated(true);
      connect(sb, &QDoubleSpinBox::valueChanged, this, [this, bid, set, later](double nv) {
        later("แก้ค่าข้อต่อ", [this, bid, set, nv] {
          if (Joint* jj = model.jointOf(bid)) set(*jj, nv);
        });
      });
      form->addRow(name, sb);
    };
    if (j->follow) {
      QString leader;
      for (const Joint& f : model.joints)
        if (f.id == j->follow)
          if (const Body* lb = model.body(f.body)) leader = lb->name;
      QLabel* fl = new QLabel(leader);
      form->addRow("หมุนตาม", fl);
      spin("อัตราทด", j->ratio, -1000, 1000, 3, QString(), [](Joint& jj, double v) { jj.ratio = v; });
      QPushButton* un = new QPushButton("เลิกขบ ให้มีมอเตอร์ของตัวเอง");
      connect(un, &QPushButton::clicked, this, [this, bid, later] {
        later("เลิกขบ", [this, bid] {
          if (Joint* jj = model.jointOf(bid)) {
            jj->follow = 0;
            jj->drive = true;
          }
        });
      });
      propsLay->addWidget(un);
    } else {
      QCheckBox* motor = new QCheckBox("มีมอเตอร์ขับ");
      motor->setChecked(j->drive);
      connect(motor, &QCheckBox::toggled, this, [this, bid, later](bool on) {
        later("มอเตอร์", [this, bid, on] {
          if (Joint* jj = model.jointOf(bid)) jj->drive = on;
        });
      });
      form->addRow(QString(), motor);
      const bool swing = j->swingLo != 0 || j->swingHi != 0;
      if (rev) spin(swing ? "จังหวะแกว่ง" : "ความเร็ว", j->speed, -3000, 3000, 1, swing ? " ครั้ง/นาที" : " รอบ/นาที", [](Joint& jj, double v) { jj.speed = v; });
      else spin("ความเร็วเฉลี่ย", j->speed, 0.1, 5000, 1, " มม./วิ", [](Joint& jj, double v) { jj.speed = v; });
    }
    if (!rev) spin("ระยะเลื่อน", j->stroke, -100000, 100000, 1, " มม.", [](Joint& jj, double v) { jj.stroke = v; });
    if (rev && !j->follow) {
      // swing back and forth (steering, a boom) instead of turning round
      QCheckBox* sw = new QCheckBox("แกว่งไปมา (ไม่หมุนรอบ)");
      sw->setChecked(j->swingLo != 0 || j->swingHi != 0);
      connect(sw, &QCheckBox::toggled, this, [this, bid, later](bool on) {
        later("แกว่งไปมา", [this, bid, on] {
          if (Joint* jj = model.jointOf(bid)) {
            jj->swingLo = on ? -30 : 0;
            jj->swingHi = on ? 30 : 0;
            if (on) jj->speed = std::min(std::abs(jj->speed), 20.0);
          }
        });
      });
      form->addRow(QString(), sw);
      if (sw->isChecked()) {
        spin("มุมต่ำสุด", j->swingLo, -360, 360, 0, "°", [](Joint& jj, double v) { jj.swingLo = v; });
        spin("มุมสูงสุด", j->swingHi, -360, 360, 0, "°", [](Joint& jj, double v) { jj.swingHi = v; });
      }
    }
    auto axisName = [](const gp_Dir& d) {
      if (std::abs(d.X()) > 0.9999) return QString(d.X() > 0 ? "+X" : "−X");
      if (std::abs(d.Y()) > 0.9999) return QString(d.Y() > 0 ? "+Y" : "−Y");
      if (std::abs(d.Z()) > 0.9999) return QString(d.Z() > 0 ? "+Z" : "−Z");
      return QString("(%1, %2, %3)").arg(d.X(), 0, 'f', 2).arg(d.Y(), 0, 'f', 2).arg(d.Z(), 0, 'f', 2);
    };
    QWidget* axRow = new QWidget;
    QHBoxLayout* ah = new QHBoxLayout(axRow);
    ah->setContentsMargins(0, 0, 0, 0);
    QLabel* al = new QLabel(axisName(j->d));
    ah->addWidget(al, 1);
    QPushButton* flip = new QPushButton("กลับทิศ");
    connect(flip, &QPushButton::clicked, this, [this, bid, later] {
      later("กลับทิศ", [this, bid] {
        if (Joint* jj = model.jointOf(bid)) jj->d.Reverse();
      });
    });
    ah->addWidget(flip);
    form->addRow(rev ? "แกนหมุน" : "ทิศเลื่อน", axRow);
    label(rev ? "เปลี่ยนแกน: ใช้เครื่องมือ หมุนรอบแกน แล้วคลิกหน้ากลมหรือขอบวงกลมใหม่"
              : "เปลี่ยนทิศ: ใช้เครื่องมือ เลื่อน แล้วคลิกหน้าเรียบหรือขอบตรงใหม่",
          "muted");
  }
  if (j) {
    QPushButton* del = new QPushButton("ลบข้อต่อ (ให้อยู่กับที่)");
    del->setObjectName("danger");
    connect(del, &QPushButton::clicked, this, [this, bid, later] {
      later("ลบข้อต่อ", [this, bid] {
        for (int i = 0; i < model.joints.size(); ++i)
          if (model.joints[i].body == bid) model.joints.removeAt(i--);
      });
    });
    propsLay->addWidget(del);
  }
  propsLay->addStretch(1);
}

void MainWindow::showAssembly(double seconds, double explode, bool play) {
  setStage(true);
  playT = seconds;
  view->setTime(seconds);
  if (playTime) playTime->setText(QString::number(seconds, 'f', 1) + " วิ");
  explodeSlider->setValue(int(std::lround(explode * 100)));
  if (play) setPlaying(true);
}

// ---------------------------------------------------------------- narrow screens
void MainWindow::resizeEvent(QResizeEvent* e) {
  QMainWindow::resizeEvent(e);
  fitHeader();
  fitRibbonLater();
}

// ---------------------------------------------------------------- ribbon that always fits
// When the window is too narrow for every tool, whole panels fold into one button (its first icon and
// the panel's name) that drops down the panel's tools, like a CAD ribbon; the least used panels fold first.
void MainWindow::addRibbonGroup(QFrame* frame, QLayout* row, QWidget* label, const QString& name) {
  static const QHash<QString, int> order = {{"แต่ง", 1},       {"สร้าง", 2},  {"ร่าง", 3},       {"วัสดุ", 4},
                                           {"ตรวจสอบ", 5},    {"แก้ไข", 6},  {"ขับเคลื่อน", 1}, {"ข้อต่อ", 2},
                                           {"จำลองการทำงาน", 3}, {"จัดวาง", 5}, {"เลือก", -1}};
  RibbonGroup g;
  g.frame = frame;
  g.row = row;
  g.label = label;
  g.order = name.isEmpty() ? 20 : order.value(name, 10);  // the trade's own panel folds last
  if (g.order < 0) return;                                  // Select never folds
  g.fold = new QToolButton;
  g.fold->setObjectName("tbFold");
  g.fold->setIconSize(QSize(28, 28));
  g.fold->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
  g.fold->setPopupMode(QToolButton::InstantPopup);
  g.fold->setAutoRaise(true);
  g.fold->setCursor(Qt::PointingHandCursor);
  g.fold->setVisible(false);
  QMenu* menu = new QMenu(g.fold);
  QObject::connect(menu, &QMenu::aboutToShow, g.fold, [menu, row] { fillPanelMenu(menu, row); });
  g.fold->setMenu(menu);
  static_cast<QVBoxLayout*>(frame->layout())->insertWidget(0, g.fold, 0, Qt::AlignHCenter);
  ribbonGroups.push_back(g);
}

void MainWindow::foldRibbonGroup(RibbonGroup& g, bool on) {
  for (int i = 0; i < g.row->count(); ++i)
    if (QWidget* w = g.row->itemAt(i)->widget()) w->setVisible(!on);
  g.label->setVisible(!on);
  g.fold->setVisible(on);
  if (on) {
    QToolButton* first = nullptr;
    for (int i = 0; i < g.row->count() && !first; ++i) first = qobject_cast<QToolButton*>(g.row->itemAt(i)->widget());
    if (first) g.fold->setIcon(first->icon());
    g.fold->setText(qobject_cast<QToolButton*>(g.label) ? qobject_cast<QToolButton*>(g.label)->text() : QString());
    g.fold->setToolTip(QString("กลุ่ม %1 · คลิกเพื่อเลือกเครื่องมือในกลุ่ม (ขยายหน้าต่างให้กว้างขึ้นจะกางออกเอง)").arg(g.fold->text()));
  }
  g.folded = on;
}

void MainWindow::fitRibbonLater() {
  if (fitPending) return;
  fitPending = true;
  QTimer::singleShot(0, this, [this] {
    fitPending = false;
    fitRibbon();
  });
}

void MainWindow::fitRibbon() {
  if (!ribbonScroll || !ribbonScroll->widget() || !ribbonStack) return;
  QWidget* page = ribbonStack->currentWidget();
  QWidget* top = ribbonScroll->widget();
  auto need = [&] {
    for (QWidget* w = page; w; w = w == top ? nullptr : w->parentWidget())
      if (w->layout()) w->layout()->invalidate();
    return top->sizeHint().width();
  };
  QVector<int> mine;
  for (int i = 0; i < ribbonGroups.size(); ++i)
    if (page->isAncestorOf(ribbonGroups[i].frame)) mine.push_back(i);
  for (int i : mine)
    if (ribbonGroups[i].folded) foldRibbonGroup(ribbonGroups[i], false);
  const int avail = ribbonScroll->viewport()->width();
  if (need() <= avail) return;
  std::stable_sort(mine.begin(), mine.end(), [&](int a, int b) { return ribbonGroups[a].order < ribbonGroups[b].order; });
  QVector<int> folded;
  for (int i : mine) {
    if (ribbonGroups[i].row->count() < 2) continue;  // one tool: folding saves nothing
    foldRibbonGroup(ribbonGroups[i], true);
    folded.push_back(i);
    if (need() <= avail) break;
  }
  // a smaller panel folded early may fit open again now that a bigger one is folded
  for (int k = folded.size() - 2; k >= 0; --k) {
    foldRibbonGroup(ribbonGroups[folded[k]], false);
    if (need() > avail) foldRibbonGroup(ribbonGroups[folded[k]], true);
  }
}

void MainWindow::fitHeader() {
  if (!headerW) return;
  for (int guard = 0; guard < 3; ++guard) {
    int need = headerW->layout()->minimumSize().width();
    headerNeed[compact] = need;
    if (need > width() && compact < 2) setCompact(compact + 1);
    else if (compact > 0 && headerNeed[compact - 1] > 0 && width() >= headerNeed[compact - 1]) setCompact(compact - 1);
    else break;
  }
}

void MainWindow::setCompact(int level) {
  if (level == compact || !impBtn) return;
  compact = level;
  brandLbl->setVisible(level < 1);
  fileLbl->setVisible(level < 2);
  impBtn->setToolButtonStyle(level >= 2 ? Qt::ToolButtonIconOnly : Qt::ToolButtonTextBesideIcon);
  headerW->layout()->invalidate();
}
