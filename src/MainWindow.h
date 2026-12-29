// ChangCAD - main window: workspaces, ribbon, part tree, viewport, properties, materials, timeline.
#pragma once

#include <QElapsedTimer>
#include <QMainWindow>
#include <QMap>

#include <functional>

#include "Build.h"
#include "Alu.h"
#include "Model.h"
#include "Viewer.h"

class QButtonGroup;
class QComboBox;
class QFormLayout;
class QFrame;
class QHBoxLayout;
class QLabel;
class QLineEdit;
class QListWidget;
class QLockFile;
class QPushButton;
class QScrollArea;
class QSlider;
class QStackedWidget;
class QTimer;
class QTabWidget;
class QToolButton;
class QTreeWidget;
class QTreeWidgetItem;
class QMenu;
class QVBoxLayout;

class MainWindow : public QMainWindow {
  Q_OBJECT
public:
  void familyEditor(const Build::VentFamily& start);  // make / change a window / door set and save it
  explicit MainWindow(QWidget* parent = nullptr);
  bool openFile(const QString& path);
  void loadDemo(const QString& which);
  // open the assembly page at a moment of the motion (used for screenshots and the tests)
  void showAssembly(double seconds, double explode, bool play);
  Viewer* viewer() const { return view; }
  void chooseTool(Tool t) { setTool(t); }
  void pickPart(int id) { selectBody(id); }  // a part selected with its settings shown (screenshots)
  Model& doc() { return model; }
  ~MainWindow() override;
  // work saved automatically by a run that ended without closing (crash, power cut): offer to open it
  void checkAutosave();
  // something went wrong inside a command: tell the user, cancel the command, keep the program running
  void reportError(const QString& what);

protected:
  void closeEvent(QCloseEvent* e) override;
  void resizeEvent(QResizeEvent* e) override;
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  // building the UI
  QWidget* buildHeader();
  QWidget* buildRibbon();
  QWidget* buildLeft();
  QWidget* buildCenter();
  QWidget* buildRight();
  QWidget* buildTimeline();
  void rebuildWorkspaceGroup();
  QToolButton* toolButton(const QString& icon, const QString& label, Tool t, const QString& key = QString());
  static QString toolTipFor(Tool t, const QString& label, const QString& key);

  // document
  void pushUndo();
  void undo();
  void redo();
  void rebuild(bool keepCamera = true);
  void setWorkspace(const QString& ws, bool fromDoc = false);
  bool maybeSave();
  bool save(bool as);
  void newDoc();
  void open();
  void importFile();
  void importPath(const QString& path);
  bool importSketchUp(const QString& path);
  void fitPanelTree(QWidget* top);
  void stackWideRows();
  void exportFile(const QString& fmt, bool selectedOnly = false);
  void workshop(int mode = 0);
  void checkInterference();
  void exportWorkbook();
  void saveImage();
  void setTitle();
  QString defaultMat() const;
  QString bodyName(FT t);

  // handlers
  void onCommit(Feature f);
  void onAppendShape(int sketchId, SkShape s);
  void onEditLast(const QString& text);
  void selectBody(int id);
  void selectFeature(int id);
  void deleteFeature(int id);
  void paintBody(int id, const QString& mat);
  void setTool(Tool t);

  // panels
  void fillTree();
  void fillTimeline();
  void fillProps();
  void fillMaterials();
  void toast(const QString& s, bool error = false);
  // fabrication: the pieces (selected, or all shown) marked; an elevation with the marks as seen now, or a sheet per mark
  void exportFab(bool sheets, bool selectedOnly);

  // assembly page
  QWidget* buildPlayBar();
  void setStage(bool assemblyPage);
  void asmChange(const QString& what, std::function<void()> edit);
  void fillAsmProps();
  void fillJointChips();
  void setPlaying(bool on);
  void resetMotion();
  QString jointText(const Joint& j) const;

  // building, aluminium and sheet work (MainWindowBuild.cpp)
  void importPlan(const QString& path);
  void deleteBody(int id);
  void deleteBodies(QVector<int> ids, const QString& what = QString());
  void deleteSelection();
  void groupSelection();
  void ungroupSelection();
  // several parts picked: box, Ctrl / Shift click, a whole layer or every part of one kind
  void setSelection(const QVector<int>& ids);
  void onPickMany(QVector<int> ids, int mode);
  void viewMenu(int body, const QPoint& global);
  int detachPiece(int body, const TopoDS_Shape& piece);  // one piece of a many-piece part into a part of its own
  void addGroupMenus(QMenu& m, const QVector<int>& sel);
  QString kindOf(int body) const;               // "เสา RECT 300x300": parts made the same way
  QVector<int> bodiesOfLayer(const QString& layer) const;
  QVector<int> bodiesOfKind(const QString& kind) const;
  bool copyOwn(const QVector<int>& copyFeats, QString* why = nullptr);
  QVector<int> freezeLater;  // copy steps to make parts of their own (solids) once built
  void onCommitMany(QVector<Feature> fs, QString what);
  bool assignParts(Feature& f);                 // bodies, materials and layers of a new step
  void fillToolSettings();                       // side panel while a building tool is on
  void fillBuildProps(const Feature& f, QFormLayout*& form);
  // the picked transom of a curtain wall: profile, level, this bay or the whole level, take it out
  bool transomEditor(int fid, int side, int bay, double org, QFormLayout* form);
  bool ventEditor(int fid, int side, int bay, double org, QFormLayout* form);  // the window / door in a stick wall's cell
  void familiesFile(bool save);                       // the user's sets to / from a file
  void familyRows(QFormLayout* form, const Build::VentFamily* fam);  // how the chosen set goes in, its sizes, set buttons
  void fillLayerTree();
  void exportFlat(int featureId);                // 0 = every folded panel
  QString nextName(const QString& base) const;
  void importDxf(const QString& path);
  void planMenu(QTreeWidgetItem* it, const QPoint& globalPos);
  bool treeItemChanged(QTreeWidgetItem* it);     // layer / plan check boxes
  void addProfileFrom(bool fromDxf);              // a custom aluminium section
  void quickPart(const QString& kind);            // 1-click parametric parts from yellow toolbar
  void checkToySafety();                          // toy safety check (choking hazard / thin walls)
  // toy vehicle kits (MainWindowKit.cpp): every part is a step (FT::Part, kind "rc") carrying the kit's settings
  static int kitOf(const Feature& f);             // the kit number of a kit part step, else 0
  QVector<int> kitSteps(int kitNo) const;         // indexes into model.feats
  void kitMenu(QWidget* under);                   // pick a vehicle
  void addVehicleKit(const QString& veh);
  void makeKitJoints(int kitNo);
  void editKit(int kitNo, const std::function<void(Feature&)>& edit, const QString& what);
  void deleteKit(int kitNo);
  void fillKitProps(const Feature& f, QFormLayout*& form);
  void showKitReport(int featureId);
  bool writeKitSketch(const Feature& f, const QString& path);
  void exportKitSketch(int featureId);
  void exportKit(int featureId);

  Model model;
  Viewer* view = nullptr;
  QAction* gridAct = nullptr;  // menu: show the grid lines (F7)
  QString filePath;
  bool dirty = false;
  // automatic backup every 2 minutes while there is unsaved work
  QString autosaveDir, autosaveTag;
  QLockFile* autosaveLock = nullptr;
  QTimer* autosaveTimer = nullptr;
  void initAutosave();
  void autosave();
  void dropAutosave();
  QVector<QByteArray> undoStack, redoStack;
  int selFeature = 0;
  int selBody = 0;
  QVector<int> selMany;                          // every picked part (selBody is the last one)
  QString curMat;

  QButtonGroup* wsGroup = nullptr;
  QButtonGroup* toolGroup = nullptr;
  QMap<Tool, QToolButton*> toolBtns;
  QFrame* wsFrame = nullptr;
  QHBoxLayout* wsTools = nullptr;
  QToolButton* wsLabel = nullptr;   // the trade panel's name, opens a menu of all its tools
  int toolLabels = 2;                // names under the tool icons: 0 none, 1 Thai, 2 English
  void applyToolName(QToolButton* b);
  QString wsLabelText() const;
  void applyToolNames();
  // aluminium production (AluUi.cpp): cut list, bar plan, sheet nesting, hardware, shop drawings; profile library; wind check
  void showProduction();
  void showProfileLibrary(int body);
  void showWindCheck();
  void onDivide(int feat, double x, double y);
  void onStretch(int body, int end, double len);
  void planPlaceDialog(int pid);
  void onPlanMoved(int pid, gp_Vec by);
  void autoCorners();
  QTreeWidget* tree = nullptr;
  QLabel* treeSub = nullptr;
  QLabel* hintTitle = nullptr;
  QLabel* hintText = nullptr;
  QLabel* statusText = nullptr;
  int pumping = 0;  // > 0 while the window keeps drawing during a long build (no rebuild may start then)
  QLineEdit* valueEdit = nullptr;
  QTabWidget* tabs = nullptr;
  QWidget* propsHost = nullptr;
  QVBoxLayout* propsLay = nullptr;
  QComboBox* matCat = nullptr;
  QLineEdit* matSearch = nullptr;
  QListWidget* matList = nullptr;
  QLabel* matInfo = nullptr;
  QWidget* chipsHost = nullptr;
  QHBoxLayout* chipsLay = nullptr;
  QScrollArea* chipsScroll = nullptr;
  QScrollArea* ribbonScroll = nullptr;
  QScrollArea* jointScroll = nullptr;
  // narrow screens (laptops 1366 px and smaller): shorter labels in the header
  // 0 = full labels, 1 = short labels, 2 = workspace buttons as icons only
  void setCompact(int level);
  int compact = 0;
  int headerNeed[3] = {0, 0, 0};  // header width each level needed, measured when it was in use
  QWidget* headerW = nullptr;
  void fitHeader();
  QLabel* brandLbl = nullptr;
  QToolButton* impBtn = nullptr;
  QToolButton* expBtn = nullptr;
  QLabel* fileLbl = nullptr;
  QLabel* navHint = nullptr;
  QLabel* toastLabel = nullptr;
  QToolButton* undoBtn = nullptr;
  QToolButton* redoBtn = nullptr;

  bool asmStage = false;
  QToolButton* stageDrop = nullptr;   // "ออกแบบ ▾ / ประกอบ ▾" at the left of the toolbar
  QStackedWidget* ribbonStack = nullptr;
  struct RibbonGroup {
    QFrame* frame = nullptr;
    QLayout* row = nullptr;
    QWidget* label = nullptr;
    QToolButton* fold = nullptr;
    int order = 10;
    bool folded = false;
  };
  QVector<RibbonGroup> ribbonGroups;
  bool fitPending = false;
  void addRibbonGroup(QFrame* frame, QLayout* row, QWidget* label, const QString& name);
  void foldRibbonGroup(RibbonGroup& g, bool on);
  void fitRibbon();
  void fitRibbonLater();
  QStackedWidget* bottomStack = nullptr;
  bool showSteps = false;  // the bar of build steps under the view (off: click a part to edit it)
  // fab marks: the pieces as listed for production (kept until the next rebuild), labels on every piece in the view
  QVector<Alu::Piece> markPieces;
  bool markValid = false, marksOn = false;
  const QVector<Alu::Piece>& markList();
  // angles on mullions among parts moved by t: their level etc. follow (a note for the message)
  QString followAngles(const QVector<int>& bodies, const gp_Trsf& t);
  class QDoubleSpinBox* drawLvBox = nullptr;  // the drawing level (from ±0.00)
  // piece types (fab marks): every copy of a type, as solids where they are; a part that is one piece: its type
  QVector<TopoDS_Shape> typeCopies(int mark, QString* what);
  QString fabTypeOf(int body);
  // steel members: cut where clicked / at a distance / into equal pieces; pieces picked joined into one
  void cutMember(int body, const gp_Pnt& at);
  void cutMemberEqual(int body, int pieces);
  void joinMembers(const QVector<int>& bodies);
  Feature* memberOf(int body);
  void showMarkLabels();
  QTimer* playTimer = nullptr;
  QElapsedTimer playClock;
  double playT = 0, playRate = 1;
  bool playing = false;
  QToolButton* playBtn = nullptr;
  QToolButton* playBtn2 = nullptr;
  QLabel* playTime = nullptr;
  QSlider* explodeSlider = nullptr;
  QHBoxLayout* jointLay = nullptr;
};
