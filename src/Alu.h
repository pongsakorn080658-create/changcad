// ChangCAD - aluminium fabrication: the profile library with weights, corner joints (mitre / butt / cope) with
// cleats and screws, door and window frames divided into bays, the hardware and glass list, the pieces for
// shop drawings, bar cutting plans, sheet nesting for composite panels, and the wind check for mullions.
#pragma once

#include <QPointF>
#include <QRectF>
#include <QSizeF>
#include <QString>
#include <QStringList>
#include <QVector>

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Shape.hxx>

#include "Model.h"

namespace Build {
struct ReinfOpt;
}

namespace Alu {

// ---------------------------------------------------------------- profile library
struct LibItem {
  QString spec;   // section as understood by Build::section, e.g. "ALU 44.5x101.6x1.6"
  QString label;  // shown in lists
  QString cat;    // group in the library
};
const QVector<LibItem>& library();
QStringList libCats();
QString libLabel(const QString& spec);  // the library name of a section, or the spec itself

// section properties: area mm², weight kg/m, second moments about the centroid (mm⁴) for bending
// up / down (ixx: about the section's x axis) and sideways (iyy), centroid and box
struct SecProps {
  bool ok = false;
  double area = 0, kgm = 0, ixx = 0, iyy = 0;
  double cx = 0, cy = 0;
  QRectF box;
  QVector<SkShape> loops;
};
SecProps secProps(const QString& spec, const Model& m, double density = 2.70);  // density g/cm³ (aluminium 2.70, steel 7.85)
SecProps loopProps(const QVector<SkShape>& loops, double density = 2.70);
double densityOf(const QString& spec, const QString& group);  // 2.70 for aluminium, 7.85 for steel

// ---------------------------------------------------------------- members as they are in the work
// A part that is a member (or a copy of one): its axis and section in world coordinates.
struct Axis {
  bool ok = false;
  int feat = 0;               // the Member step
  int body = 0;
  QString sec, group;         // section spec; "alu", "steel", "rc"
  QVector<gp_Pnt> path;       // world
  QVector<gp_Dir> d, xs, ys;  // per segment: direction and section axes (world)
  QVector<SkShape> loops;     // section as placed on the axis (in xs, ys)
  QRectF env;                 // its box
  gp_Trsf T;                  // member coordinates -> world
  bool closed = false;
  double segLen(int i) const { return path[i].Distance(path[(i + 1) % path.size()]); }
  int segs() const { return closed ? path.size() : path.size() - 1; }
};
Axis axisOf(const Model& m, int body, int before = -1);  // before: only the steps before this index count
// stretch or shorten a member at one end (0 = its start, 1 = its end) to a new total length: the step to change
// (the member itself, or the copy that made the part, which then becomes a member of its own) · false + why
bool stretchPlan(const Model& m, int body, int end, double len, int& index, Feature& out, QString* what);

// ---------------------------------------------------------------- corner joints (FT::Corner)
// f.P a, b: the two parts (a = the main one, b = the one that is cut to it) · f.S kind: miter | butt | cope ·
// f.P cleat: 1 = angle cleats + screws (body: cleats, body2: screws)
QStringList cornerKinds();         // names shown, in order: miter, butt, cope
QString cornerKindKey(int i);
int cornerKindIndex(const QString& k);
struct EndCut {
  int kind = 0;     // 0 none, 1 plane, 2 cope (cut to the other part's outline)
  int end = -1;     // 0 start of the path, 1 end
  gp_Pnt p;         // plane point
  gp_Dir n;         // plane normal, pointing to the side taken off
  double angle = 90;  // saw angle: 90 = square cut, 45 = mitre
};
struct CornerGeo {
  bool ok = false;
  QString err;
  Axis A, B;
  int segA = 0, segB = 0, endA = -1, endB = -1;  // -1: runs through
  gp_Pnt XA, XB;
  gp_Dir uA, uB, nn;
  EndCut cutA, cutB;
  int cleats = 0, screws = 0;
};
CornerGeo cornerGeo(const Model& m, const Feature& f, int idx);
// the parts after the joint: new shapes of a and b, cleats and screws
struct CornerOut {
  TopoDS_Shape a, b, cleats, screws;
  QString err;
};
CornerOut corner(const Model& m, const Feature& f, int idx);
// corners for every place where two members meet and are not joined yet
QVector<Feature> autoCorners(const Model& m, const QString& kind, bool cleat, QString* report = nullptr);
// end cuts of a part from the corners on it (and on the part it was copied from)
void endCutsOf(const Model& m, int body, int before, EndCut& start, EndCut& end);

// ---------------------------------------------------------------- frames divided into bays (FT::Opening with S grid)
// cells: F fixed glass, S sliding sash, C casement (side hung), A awning (top hung), D door leaf
struct Grid {
  QVector<double> rows;              // transoms: height from the bottom of the frame
  QVector<QVector<double>> cols;     // per row (bottom first): mullions, distance from the left of the frame
  QVector<QStringList> cells;        // per row: cell types, left to right
};
QStringList cellCodes();             // F S C A D
QStringList cellNames();             // names shown
Grid gridOf(const Feature& f);       // the grid of a set (the default for its kind when not divided yet)
void setGrid(Feature& f, const Grid& g);
bool hasGrid(const Feature& f);
bool gridHasDoor(const Grid& g);
// what a click at (x from the left, y from the bottom) does: 0 add a mullion, 1 add a transom, 2 set the cell type,
// 3 remove the nearest divider · false if nothing changed
bool gridEdit(Feature& f, int mode, double x, double y, const QString& cell, bool equal, double snap, QString* what = nullptr);
// the bays of a frame with their sashes (x from the left, y from the bottom of the frame)
struct Bay {
  int row = 0, col = 0;
  QString type;               // F S C A D
  QRectF clear;               // clear opening between frame, mullions and transoms
  QRectF sash;                // sash / leaf outline (F: the glass)
  int hinge = 0;              // C / D: 0 left, 1 right · A: 2 top
  double depth = 0;           // S: sash offset from the frame's middle (front / back track)
};
struct GridLayout {
  double w = 0, h = 0, fw = 0, fb = 0;
  QVector<Bay> bays;
  QVector<QRectF> bars;       // mullions and transoms (x, y extent)
  QVector<bool> barVertical;
};
GridLayout layoutOf(const Feature& f);
void gridSpread(Feature& f);         // every mullion and transom spaced equally
// the bay at a point: row, column and its extent
bool gridCellAt(const Feature& f, double x, double y, int& row, int& col, QRectF& r);

// ---------------------------------------------------------------- hardware and glass
struct HwRow {
  QString group;   // อุปกรณ์ประตูหน้าต่าง · ยึดติดตั้ง · ข้อต่อ · ยาง / ซิลิโคน · กระจก
  QString item, spec, unit;
  double qty = 0;
  QString from;
};
QVector<HwRow> hardware(const Model& m);

// ---------------------------------------------------------------- pieces to cut (cut list, shop drawings)
struct Hole {
  double at = 0;      // from end A along the piece (mm)
  double off = 0;     // across the face from its middle (mm)
  double dia = 0;     // round hole Ø; 0 = rectangular notch / opening
  double w = 0, h = 0;  // notch / opening: along, across
  QString face;
  double slot = 0;       // a slot: its length between the centres of its two ends (0 = round)
  bool slotAlong = false;  // the slot along the piece (else across it)
  double deep = 0;         // a notch into one face only, this deep (0: right through)
  bool fromMax = false;    // that face: the section's maximum side (x for a side one, y for a front one), else its minimum
  bool front = false;      // drilled through the front / back (section y): a circle seen from the front, off across x;
                           // else through the sides (section x): a circle seen from the side, off across y (depth)
};
// a member that comes in square to a piece: its section is drawn on the piece's fab sheet where it meets it
struct Butt {
  double at = 0;      // its middle from end A along the piece (mm); an end one: 0 or the length (it stands past that end)
  QString spec;       // its section
  QString name;       // what it is (ทรานซัม, มัลเลียน)
  int side = 0;       // comes in from the left (-1), the right (+1) or both (0)
  bool end = false;   // the piece butts into it at an end (the section stands past the end)
};
// where one of a piece's copies is in the model: the part (body) it is in, its axis from a to b (world, placed)
struct Loc {
  int body = 0;
  gp_Pnt a, b;
  bool world = false;  // a / b already placed (else in the body's own frame, placed at the end)
};
struct Piece {
  QString mark;       // A1, A2, B1 ...
  QString sec;        // name shown
  QString spec;       // section for weight and the section drawing
  double len = 0;     // long point to long point (mm)
  double angA = 90, angB = 90;  // saw angle at each end (90 = square)
  int qty = 0;
  QStringList from;
  QVector<Hole> holes;
  QVector<Butt> butts;  // members that meet it (front faces flush: the glass side, the section's y minimum)
  double kgm = 0;
  QVector<Loc> locs;  // each copy in the model (not every kind of piece knows: only those that can be pointed at)
};
QVector<Piece> pieces(const Model& m);
// the piece under a point on a part (the nearest copy's axis); -1 none. alike: every piece that close (same place)
QVector<TopoDS_Shape> pieceShapes(const Piece& p, const Model& m);
int pieceAt(const QVector<Piece>& ps, int body, const gp_Pnt& p, QVector<int>* alike = nullptr);
// steel inside the biggest chamber of an aluminium member, along its whole path · false + why
bool memberReinf(const Model& m, int body, const Build::ReinfOpt& o, Feature& out, QString* why);

// bars: pieces of one section laid along stock bars (first fit, longest first)
struct Bar {
  QString sec;
  double stock = 6000;
  QVector<QPair<QString, double>> cuts;  // mark, length
  double left = 0;
};
QVector<Bar> barPlan(const QVector<Piece>& ps, double stock, double kerf);

// sheets: rectangles (flat patterns) nested on stock sheets, turned 90° where it fits better
struct Placed {
  int idx = 0;
  double x = 0, y = 0, w = 0, h = 0;  // as placed
  bool rot = false;
};
struct Sheet {
  double W = 1220, H = 2440;
  QVector<Placed> items;
  double used = 0;  // fraction of the sheet
};
QVector<Sheet> nest(const QVector<QSizeF>& sizes, double W, double H, double gap, QVector<int>* tooBig = nullptr);

// ---------------------------------------------------------------- wind check
struct WindRow {
  QString what, sec;
  double L = 0, trib = 0;      // span and width of glass it carries (mm)
  double I = 0, c = 0;         // mm⁴, distance to the outer fibre (mm)
  double w = 0;                // load per length (N/mm)
  double delta = 0, lim = 0;   // deflection and allowed (mm)
  double sigma = 0, allow = 0; // bending stress and allowed (MPa)
  double reaction = 0;         // at each support (N)
  bool okD = true, okS = true;
  QString better;              // a library section that passes, if this one does not
  // steel inside, bending with the aluminium (same deflection, each takes its share by stiffness EI)
  QString steel;               // its section, empty = none
  double Is = 0, cs = 0;       // its I (mm⁴) and outer fibre (mm)
  double sigmaS = 0, allowS = 0;
  double EI = 0;               // the whole member's stiffness (N·mm²)
};
// q: wind pressure kPa · lim: 0 = L/175 (≤ 19 mm), 1 = L/240, 2 = L/360 · fy: alloy yield (MPa) · tribMember: width for loose members
QVector<WindRow> windCheck(const Model& m, double q, int lim, double fy, double tribMember);

}  // namespace Alu
