// ChangCAD - building, aluminium and sheet parts: sections, members, plates and bolts, slabs,
// curtain walls, folded panels (ACP / aluminium sheet) and their flat patterns.
#pragma once

#include <QLineF>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <QVector>

#include <TopoDS_Face.hxx>
#include <gp_Pln.hxx>

#include "Model.h"

namespace Build {

// ---- sections
struct Preset {
  QString name;    // e.g. "H 200x100x5.5x8"
  QString label;   // shown in lists
};
QVector<Preset> presets(const QString& group);  // "steel", "concrete", "alu", "mullion", "transom"
// outlines of a section, centred on its bounding box; false if the name is not understood
bool section(const QString& name, const Model& m, const Feature* f, QVector<SkShape>& loops, QRectF& box, QString* err = nullptr);
// the outline of one loop as points (arcs and circles as short lines)
QVector<QPointF> loopPoints(const SkShape& s);
// the face of a section placed in a plane (holes cut out)
TopoDS_Shape sectionFace(const QVector<SkShape>& loops, const Plane3& pl);

// ---- folded panels
struct Fold {
  double len;      // outside length (mm)
  double ang;      // bend before this piece (degrees, + = towards the back)
};
QVector<Fold> parseFolds(const QString& spec);   // "25" · "25, 15" · "25@90, 15@-90"
struct Flat {
  QVector<QPointF> outline;          // cut line (closed)
  QVector<QLineF> bends;             // bend / groove lines
  QRectF box;
  double bendDeduction = 0;          // per 90° bend, for the record
  QVector<QVector<QPointF>> holes;   // cut-outs made later on the face (closed)
  QVector<QPair<QPointF, double>> circles;  // round holes: centre, radius
  int skipped = 0;                   // cuts on a flange or only part way through: not in the flat sheet
};
Flat flatPattern(const Feature& f, const Model* m = nullptr);  // m: also the openings cut into the panel later
// a panel drawn by its section (S sec: x,y; x,y ... on its plane; closed; t; tside ±1; len pushed along the normal, dir ±1)
QVector<QPointF> panelSection(const Feature& f);
QString panelSectionText(const QVector<QPointF>& pts);
// the section as runs and turns (degrees, + to the left) and back: from a start point and the first run's direction
void sectionRuns(const QVector<QPointF>& pts, bool closed, QVector<double>& lens, QVector<double>& turns);
QVector<QPointF> sectionFromRuns(const QPointF& start, double dirDeg, const QVector<double>& lens, const QVector<double>& turns);
// A section panel cut into panels at joints: pw the widest panel along the unrolled section, ph along the length
// (0 = not cut), jw the joint · fe a flange (return) on every edge, folded to the back (the tside side of the drawn line)
// · frame: a steel tube grid behind the joints, the panel edges and the folds (fsec BOX WxDxt, fsp most spacing, 0 = joints only)
struct SecPiece {
  double s0 = 0, s1 = 0, z0 = 0, z1 = 0;  // along the unrolled section and along the length
  int col = 0, row = 0;
};
QVector<SecPiece> sectionPieces(const Feature& f);  // a closed loop not cut: none (one seamless piece)
bool sectionInPieces(const Feature& f);             // cut at joints or with flanges
struct FrameBar {
  gp_Pnt a, b;
  gp_Dir wd;          // the tube's width across the bar (the other side is its depth)
  bool vertical = true;
  double len = 0;
};
QVector<FrameBar> acpFrameBars(const Feature& f, QString* spec = nullptr);
void frameTube(const QString& spec, double& W, double& D, double& th);
QVector<Flat> flatPieces(const Feature& f, const Model* m);  // every panel to cut: one for a panel not in pieces
// the part that cuts another one in a "cut around" step (Boolean subtract): grown by the clearance gap
TopoDS_Shape cutterWithGap(const TopoDS_Shape& tool, double gap);
// closed outlines where a solid crosses a plane (points in order)
QVector<QVector<gp_Pnt>> planeLoops(const TopoDS_Shape& s, const gp_Pln& pln);
// a sheet filling a frame from its corners clicked (4, or 2 opposite): the plane facing the viewer (eye: the view
// direction), the rectangle inside the corners less gap all round, pushed back by inset. pl.o is its lower left corner.
bool panelInFrame(const QVector<gp_Pnt>& pts, const gp_Dir& fallback, const gp_Dir& eye, double gap, double inset, Plane3& pl, double& W, double& H);
// an opening from a point clicked on each of the 4 faces round it (with the faces' normals): the plane square to them
// facing the viewer (N; x across, y up it), the opening's corners in that plane from pts[0], and its middle (cx, cy).
// Empty when it works, else why not (in Thai, for the status line).
QString openingFromFaces(const QVector<gp_Pnt>& pts, const QVector<gp_Dir>& ns, const gp_Dir& eye, gp_Dir& N, gp_Dir& x, gp_Dir& y,
                         QVector<QPointF>& corners, double& cx, double& cy);

// ---- openings (ตัดเจาะ)
// the cutting solid of a Cut step: its drawing pushed from `front` mm in front of the face to `back` mm behind it
TopoDS_Shape cutTool(const Feature& f, double front, double back);
// a line cut: the solid that takes off one side of the plane through the line (see FT::Cut, S kind "line")
TopoDS_Shape lineCutTool(const Feature& f, const TopoDS_Shape& target);
// the Cut steps for an opening drawn on a face of `clicked`: one per part it goes through, among `cand`
// (through: the clicked part and the parts stacked on it with gaps up to `gap`)
QVector<Feature> cutPlan(const Model& m, const Feature& base, int clicked, QVector<int> cand, double gap, QString* err = nullptr);
bool writeFlatDxf(const QString& path, const QVector<QPair<QString, Flat>>& flats, bool acp, QString* err);

// ---- curtain wall layout (shared by the 3D wall, the cut list, the glass list and the wind check)
// one transom's own settings: its section turned / flipped (on top of the wall's), and the glass at it: 0 a pane above
// and below, the edges by its section (its nose, else the wall's web); 1 the glass runs on past it (one pane over both
// cells, the transom behind it); 2 the panes end in its pocket, `bite` in from its faces
struct CwTrOpt {
  double rot = 0;
  bool flip = false;
  int gl = 0;
  double bite = 12;
  double off = 0;  // moved in (+, toward the building) / out (-, toward the glass), on top of the wall's setting
  bool any() const { return std::abs(rot) > 0.01 || flip || gl != 0 || std::abs(off) > 0.01; }
};
struct CwCut {
  double zL = 0, zR = 0;  // centre height at the bay's left and right line (different = sloped)
  double half = 0;        // half the member's height
  int kind = 0;           // 0 transom, 1 drawn / sloped transom, 2 unit sill, 3 unit gutter (stack joint)
  double org = 0;         // its centre before a change made to this one (moved / other profile)
  QString prof;           // its own profile (empty: the wall's transom)
  bool changed = false;
  bool byVent = false;    // a window's outer frame top / bottom stands in for it (not made, not listed)
  bool gone = false;      // taken out of this bay by hand
  CwTrOpt opt;            // its own turn / flip and how the glass meets it
  double ge = -1;         // the glass edge from its centre (-1: the wall's)
};
struct CwSide {
  gp_Pnt A;
  gp_Dir d{1, 0, 0}, n{0, 1, 0};  // along the side, towards the building
  double L = 0, s = 0;             // length, where it starts along the whole wall
  QVector<double> pos;             // bay lines along the side
  QVector<bool> mull;              // a mullion of this side stands on the line
  bool c0 = false, c1 = false;     // a corner at the start / the end
  bool convex0 = true, convex1 = true;
  double k0 = 0, k1 = 0;           // tan(half the turn) at those corners
  // a corner post at the start of this side (it stands on the corner's bisector, its front corner on the corner point)
  gp_Dir pb{0, 1, 0}, px{1, 0, 0};  // into the building along the bisector; across it (the section's x)
  QString cpSpec;                   // its section
  double cpHalf = 0, cpDepth = 0;   // half its width across, its depth along the bisector
  double cpTurn = 90;               // how far the wall turns there (degrees)
  double cpBolt = 0;                // the bracket bolt across it, this far along the bisector from its front corner
  // where the post's front meets this side's line (s from the corner), and how its side runs back (ds per depth)
  double cp0 = 0, cp1 = 0, cpSlope0 = 0, cpSlope1 = 0;
  bool hasG0 = false, hasG1 = false;  // the glass's end at a corner post (glass meets glass there)
  double g0c = 0, g1c = 0;
};
// a curtain wall member's section as the wall uses it: turned / flipped as set, a nose drawn in the profile turned to
// face the glass (toGlass), the body's front face on the wall line (y = 0, the building at y > 0) and the profile's own
// nose in front of it (y < 0). detect = false (unitized): no nose looked for, the whole section behind the line
struct CwSec {
  QVector<SkShape> loops;
  double w = 0, d = 0;          // the body's width across and depth behind the line
  double nose = 0, noseW = 0;   // the profile's own nose: how far it stands in front of the body, its width (0: none)
  bool turned = false;          // the nose was on the back: turned round to face the glass
  int quarter = 0;              // drawn on its side: turned this many quarter turns to find its glass face (auto)
  double dy = 0;                // moved in (+) / out (-) from the line (glass face put on the mullions', by hand)
  // back to the profile as drawn: these loops = M (as drawn) + t, M a turn / mirror (row by row)
  int mx[4] = {1, 0, 0, 1};
  double tx = 0, ty = 0;
  void turn(int q, bool flip);
  QPointF toRaw(const QPointF& p) const;
};
void shiftSec(CwSec& s, double dy);
bool cwSection(const QString& name, const Model& m, const Feature& f, double rot, bool flip, bool toGlass, bool detect, CwSec& out,
               QString* err = nullptr);

// ---- glass make-ups: single, laminated (glass + film + glass) or insulated (panes with air gaps between), any of
// them float, heat strengthened or tempered; the market sizes or typed by hand
struct GlassSpec {
  int kind = 0;          // 0 single, 1 laminated, 2 insulated (double / triple glazed)
  QVector<double> lay;   // the layers from outside in: single {t}; laminated {glass, film, glass}; insulated {pane, gap, pane ...}
  int treat = 0;         // 0 float, 1 heat strengthened, 2 tempered
  double total() const;
  QString layers() const;   // as typed: "10", "5+1.52+5", "6+12+6.38"
  QString label() const;    // for lists: "กระจกลามิเนต 11.52 มม. (5+1.52+5) เทมเปอร์"
  QString store() const;    // "1|5+1.52+5|2"
  QVector<QPair<double, double>> slabs() const;  // the solid layers: from the outer face, thickness (a laminated pane split)
  static GlassSpec read(const QString& stored, double t);       // empty: single t
  static GlassSpec make(int kind, const QString& typed, int treat);  // "10", "6.38", "5+1.52+5", "6+12+6"
  bool operator==(const GlassSpec& o) const { return kind == o.kind && treat == o.treat && layers() == o.layers(); }
};
QStringList glassMarket(int kind);
QString glassKindName(int kind);
QString glassTreatName(int treat);

struct CwLayout {
  bool unit = false;
  double H = 0, wM = 65, dM = 150, wT = 65, dT = 100, gt = 10, ug = 12, sillH = 70, gutH = 90;
  QVector<double> levels, trs;
  QVector<CwSide> sides;
  QVector<QVector<double>> lines;  // drawn transoms: s0, z0, s1, z1 along the whole wall
  QVector<QVector<double>> noGlass;  // panes taken out: side, bay, the cell's bottom transom (its level as made)
  // a cell split left / right by a short upright (the transom's section) standing between its bottom and top transoms:
  // side, s from the side's start, the cell's bottom transom (its level as made)
  // one stretched over several cells (top: the bottom transom of its highest cell; = org for one cell) runs through
  // the transoms between, which are cut at it
  struct SubM {
    int side = 0;
    double s = 0, org = 0, top = 0;
  };
  QVector<SubM> subs;
  // the uprights splitting the cell of bay `bay` over the transom at org (s from the side's start, sorted)
  QVector<double> subsIn(int side, int bay, double org) const;
  // the uprights of a bay as made: from the cell over cut j0 to the one over cut j1 (cc = cuts(side, bay, -1))
  struct SubRun {
    double s = 0;
    int j0 = 0, j1 = 0;
  };
  QVector<SubRun> subRuns(int side, int bay, const QVector<CwCut>& cc) const;
  // stretched uprights running through the transom at org (s from the side's start): it is cut there
  QVector<double> subsThrough(int side, int bay, double org) const;
  GlassSpec glass;                 // the wall's glass (gt its whole thickness)
  struct PaneGlass { int side = 0, bay = 0; double org = 0; GlassSpec g; };
  QVector<PaneGlass> paneGlass;    // panes given another glass by hand
  const GlassSpec& glassAt(int side, int bay, double org) const {
    for (const PaneGlass& q : paneGlass)
      if (q.side == side && q.bay == bay && std::abs(q.org - org) < 1) return q.g;
    return glass;
  }
  bool paneGone(int side, int bay, double org) const {
    for (const auto& q : noGlass)
      if (int(q[0]) == side && int(q[1]) == bay && std::abs(q[2] - org) < 1) return true;
    return false;
  }
  struct TrChange {                // one transom (a bay's, or one level in every bay: side = bay = -1) moved / given a profile
    int side = -1, bay = -1;
    double z0 = 0, z1 = 0;
    QString prof;
    CwTrOpt opt;
  };
  QVector<TrChange> changes;
  // each section given to a transom (profile, turned, flipped): half its height, its nose's width (0 none)
  struct TrSec {
    double half = 0, noseW = 0;
  };
  QMap<QString, TrSec> trSecs;
  QString wallT;                   // the wall's transom profile
  static QString trKey(const QString& prof, double rot, bool flip) { return prof + "|" + QString::number(rot, 'f', 0) + (flip ? "|f" : ""); }
  // an opening window in a cell of a bay (between two transoms): awning or casement, its six members' profiles
  struct Vent {
    int side = 0, bay = 0;
    double z = 0;        // the cell's bottom transom (its centre before any change)
    int kind = 1;        // 1 awning (hung at the top), 2 casement hinged left, 3 casement hinged right,
                         // 4 door hinged left, 5 door hinged right, 6 double door (a door stands on the floor: the sill goes)
    int rep = 0;         // the outer frame stands in for the transom: 1 the bottom one, 2 the top one, 3 both
    double open = 0;     // shown open by this many degrees
    QString fs, ft, fb;  // outer frame side / top / bottom (a door: no bottom)
    QString ss, st, sb;  // sash / leaf side / top / bottom
    int hw = 0;          // a door: 0 hinges + closer, 1 floor spring
    QString fam;         // the set it came from (its name)
    int al = 0;          // a frame member standing in for a transom: 0 on the transom's centre line, 1 its top face flush
                         // with the transom's top face, 2 its bottom face with the transom's bottom face
    int joint = 0;       // corners cut at 45° (mitred): 1 the outer frame, 2 the sash, 3 both (0: butt, the sides full length)
    double gap = 3;      // between the outer frame and the sash
    QString gls;         // its own glass make-up (GlassSpec::store, empty: the wall's)
    int glz = 0;         // its glass held by: 0 structural silicone on spacer tape, 1 gaskets and a glazing bead
    int hd = 1;          // handles
    bool door() const { return kind >= 4; }
    int leaves() const { return kind == 6 ? 2 : 1; }
  };
  QVector<Vent> vents;
  QMap<QString, QSizeF> secSize;   // width (in the wall's face) and depth of each window profile
  const Vent* ventAt(int side, int bay, double z) const;
  // a window as built: outer frame (s m0..m1, z zb..zt), sash (a0..a1, c0..c1), the members' face widths, the glass
  struct VentGeo {
    const Vent* v = nullptr;
    double m0 = 0, m1 = 0, zb = 0, zt = 0, fsw = 0, ftw = 0, fbw = 0;
    double a0 = 0, a1 = 0, c0 = 0, c1 = 0, ssw = 0, stw = 0, sbw = 0;
    QRectF glass;        // s, z
    QString why;         // empty when it fits
    // a door's leaves (s from..to, hinged at the start)
    QVector<QPair<double, double>> leaf;
    QVector<bool> hingeAtStart;
  };
  QVector<VentGeo> ventGeos() const;
  VentGeo ventGeo(const Vent& v, const CwCut& bottom, const CwCut& top) const;  // why stays empty when it fits
  int corner = 0;                  // 0 one mullion, 1 two mullions, 2 corner post on the bisector
  QString post;                    // the corner post's section set by the user (empty: a corner mullion CPOST w x d x t x turn)
  double cpw = 65, cpd = 150, cpt = 3;  // the corner mullion's width across, depth along the bisector, wall
  bool cpMitre = true;  // at a corner post the transoms run on to the corner line and meet there (mitre), notched round
                        // the post; false: each ends on the post's side
  // a transom of bay k ending on a corner post (start: at the side's start) with the mitre: how far its end reaches (s)
  // over its depth ylo..yhi (along the side's normal; the nose in front is negative) and the in-plan cut angle (90 =
  // square); false when it doesn't end on a corner post there or ends on the post's side
  bool mitreReach(int side, int k, bool start, double ylo, double yhi, double& s, double* ang = nullptr) const;
  double me0 = 0, me1 = 0;         // the mullions run on past the bottom / top transom
  // one mullion's own ends set by hand (cut to sit on a beam, or run on further): side, where along the side (s from
  // its start), its bottom / top (wall z; NAN: as the wall)
  struct MEnd {
    int side = 0;
    double x = 0, lo = NAN, hi = NAN;
  };
  QVector<MEnd> mends;
  const MEnd* mendAt(int side, int k) const;
  double mullLo(int side, int k) const;  // the mullion's bottom (wall z): -me0 unless set by hand
  double mullHi(int side, int k) const;  // its top: H + me1 unless set by hand
  double gy = 15, gc = 6, gb = 12; // glass: back face in front of the mullion face; gap to the frame; the frame's middle web
  // stick system: 0 four-sided (glass bonded on the frame's nose, transoms notched so their nose meets the mullion's),
  // 1 stick cover (pressure plate + cover cap outside, gaskets; transoms butt the mullion sides unless notched)
  int sty = 0;
  bool notch = true;
  double nose = 0;                 // how far the nose (gb wide) stands in front of the members' face
  double noseM = 0, noseT = 0;     // the mullion's / transom's own nose drawn in its profile (0: none, one is added)
  bool turnM = false, turnT = false;  // that profile was turned round so its nose faces the glass
  int quarterM = 0, quarterT = 0;     // drawn on its side: turned a quarter (auto) to face the glass
  // the transoms in / out: talign puts a transom's own nose tip (its glass face) on the mullions' glass face, toff
  // moves them all by hand (+ in toward the building); dyT the wall transom's shift as made
  bool talign = true;
  double toff = 0, dyT = 0;
  double trShift(double secNose, double own) const;
  // the bottom / top transoms notched on a face: en 0 none, 1 both, 2 bottom only, 3 top only; enf the face (0 bottom,
  // 1 top, 2 the wall's edge side), enp 0 at each end (enl long) / 1 its whole length; ena / enb from the profile's
  // front / back, enh deep (0: through that face's wall)
  int en = 0, enf = 0, enp = 0;
  double ena = 11, enb = 16, enl = 90, enh = 0;
  // its outline on a transom's section as the wall makes it (x across the bar, y its depth); false: none there
  bool endNotch(const CwSec& s, bool topEnd, double sideSign, QRectF& r, bool* full = nullptr, bool* bottomFace = nullptr) const;
  double ppW = 50, ppT = 3, capD = 15, gk = 3;  // stick cover: pressure plate width / thickness, cap depth, gasket
  double capFront() const { return gy + gt + gk + ppT + capD; }  // the cap's face in front of the mullion line
  // a transom's nose ends: notched to the mullion nose (four-sided) or at the mullion sides
  double noseFrom(const CwSide& S, int k) const;
  double noseTo(const CwSide& S, int k) const;
  double edge() const { return gb / 2 + gc; }  // the glass edge from a member's centre line
  // stick brackets (two steel angles on the slab / beam face clamping the mullion with a through bolt)
  double gs = 200;                 // the slab / beam face from the wall line
  double ba = 100, bb = 120, bt = 8, bh = 150, bo = 85, bd = 12, bp = 2, bae = 60, bad = 10, bsl = 30, bsa = 0, bz = -25;
  int bn = 1;
  // the angles' pose: 0 standing on the slab / beam face (long side up), 1 lying on the slab top (long side into the
  // building, the flat leg anchored down, the upright leg bolted through the mullion); bly its length on the slab
  int bpose = 0;
  double bly = 120;
  double bdy = 0;                  // every bracket moved in / out: + out to the mullion / glass, - into the building
  // a lying angle starts behind the transoms (so it never meets one) and its bolt goes through the mullion behind them
  double lyFront() const { return std::max({2.0, dT + 3, std::min(boltY() - std::max(25.0, 2 * bd), gs - 10)}); }
  double lyBolt() const { return std::max(boltY(), lyFront() + bd / 2 + 10); }
  double lyBack() const { return gs + bly; }
  QVector<double> brkZ;            // each bracket level's bottom as wanted: every floor, then the top (kept on the mullions)
  QVector<double> brkF;            // the slab top each level's lying angles sit on (the top one: the head, hung under it)
  QVector<int> brkKind;            // each level's row: 0 the bottom, 1 a middle floor, 2 the top, 3 a row added by hand
  int bnt = 1;                     // through bolts per bracket (through the mullion)
  double bnp = 70;                 // their pitch
  // brackets changed by hand: one mullion's at one level, or many at once: side / k -1 every side / mullion, lv -1 every
  // level, -2 / -3 / -4 / -5 every bottom / middle / top / added row. -1 = as the wall (or a wider change); the most
  // particular change wins. An angle left out / put back, moved up / down, its pose and direction, sizes and bolts
  struct BrkSet {
    int side = 0, k = 0, lv = -1, left = -1, right = -1;
    double dz = 0;
    int pose = -1;  // -1 as the wall, 0 standing, 1 lying
    double ba = -1, bb = -1, bt = -1, bh = -1;  // the angle's legs (on the face / slab, along the mullion), thickness, length
    int na = -1, nt = -1;                      // anchors per angle, through bolts
    int dir = -1;   // 0 down (standing: hung under the floor level; lying: under the slab, the leg down), 1 up
    double slide = 0;  // rigid offset of standing bracket, positive toward glass
    double dy = 0;  // moved in / out (+ out towards the glass): lying, the whole angle on the slab; standing, its clamping leg
    double ly = -1; // lying: its length on the slab (from the slab edge)
    int specific() const { return (side >= 0 ? 4 : 0) + (k >= 0 ? 2 : 0) + (lv >= 0 ? 2 : lv < -1 ? 1 : 0); }
    bool covers(int sd, int kk, int l, int kind) const {
      return (side < 0 || side == sd) && (k < 0 || k == kk) && (lv == -1 || lv == l || (lv <= -2 && -2 - lv == kind));
    }
    bool any() const {
      return left >= 0 || right >= 0 || std::abs(dz) > 1e-6 || pose >= 0 || ba > 0 || bb > 0 || bt > 0 || bh > 0 || na > 0 || nt > 0 || dir >= 0 ||
             std::abs(slide) > 1e-6 || std::abs(dy) > 1e-6 || ly > 0;
    }
  };
  QVector<BrkSet> brkSets;
  struct Brk {
    int lv = 0;
    double z0 = 0;                 // its bottom
    bool left = true, right = true;  // the angle before / after the line (along the side); a corner post: its two plates
    bool moved = false;            // moved off where it was wanted, clear of a transom
    bool lying = false, down = false;  // lying on the slab top (down: hung under the head, the upright leg down)
    double zf = 0;                 // lying: the slab top / head it sits on
    double zb = 0;                 // the through bolt's height
    double yb = 0;                 // and its distance in from the wall line (through the mullion)
    double zMin = 0, zMax = 0;     // how far it reaches up and down
    double ba = 0, bb = 0, bt = 0, bh = 0;  // its angles: legs, thickness, length (the wall's, or set for it)
    int na = 1, nt = 1;            // anchors per angle, through bolts
    QVector<QPointF> bolts;        // the through bolts: distance in from the wall line (a corner post: along its bisector), height
    int kind = 0;                  // its row (as brkKind)
    // lying: where the angle runs, in from the wall line (a corner post: along the bisector from its front corner), and
    // where the slab starts under it (the anchors behind that)
    double yF = 0, yB = 0, ySlab = 0;
    double slide = 0;  // rigid offset of standing bracket, positive toward glass
    double dy = 0;                 // moved in / out as set (wall + by hand)
    bool miss = false;             // its clamping leg does not reach the mullion / post (no bolt through it)
    bool hitsTr = false;           // lying in front of a transom at that height (it would meet the transom)
  };
  // the brackets on mullion line k of a side (k = 0 at a corner post: the post), every level: clear of the transoms
  // there (unless the mullion runs on past them), only the inside angle on an end mullion; changes by hand applied
  QVector<Brk> bracketsAt(int side, int k) const;
  double boltY() const { return gs - bo; }
  int mullions() const;
  // where a bay's transoms start and end along its side: at the mullion faces, a corner post's face, or past the
  // mullion the side before put on a shared corner
  double transomFrom(const CwSide& S, int k) const;
  double transomTo(const CwSide& S, int k) const;            // mullion lines (unitized: each is two halves)
  int posts() const;
  // the horizontal members of one bay (and one unit band for unitized walls), bottom to top
  QVector<CwCut> cuts(int side, int bay, int band = -1) const;
  int bands() const { return unit ? levels.size() : 1; }
  // the glass: each pane's corners (s along its side, z), bottom left, bottom right, top right, top left
  struct Pane {
    int side = 0;
    QVector<QPointF> sz;
    int bay = -1;
    double org = 0;  // the cell's bottom transom
    GlassSpec glass;  // its glass (the wall's, or set for it)
  };
  QVector<Pane> panes(bool all = false) const;  // all: the panes taken out too
};
CwLayout curtainLayout(const Feature& f, const Model& m);
QStringList cornerKinds();
// a drawn transom line added / removed (s along the whole wall, z up); returns false when nothing matched
bool addTransomLine(Feature& f, double s0, double z0, double s1, double z1);
bool removeTransomNear(Feature& f, const Model& m, double s, double z, double tol, double* line = nullptr);
// the divide tool on a curtain wall. mode 1: a transom through (s, z), across the whole wall or this bay only, level or at
// an angle (degrees, rising to the right); mode 3: the nearest transom goes. The line added / taken away comes back in line.
bool curtainEdit(Feature& f, const Model& m, int mode, double s, double z, double ang, bool bayOnly, double snap, double line[4], QString* what);
// the cell of a bay at a point of the wall (s along the whole wall, z up): its bottom and top transoms
bool curtainCellAt(const Feature& f, const Model& m, double s, double z, int& side, int& bay, CwCut& bottom, CwCut& top);
// upright lines on a curtain wall (s along the whole wall). A mullion added full height (a bay split in two) or a cell
// split by a short upright between its transoms (cellOnly); at s, or the middle of the bay / cell when mid
// how: 0 the middle of the bay / cell, 1 where clicked (rounded to `snap`), 2 `typed` mm from the left mullion / upright
bool curtainAddUpright(Feature& f, const Model& m, double s, double z, bool cellOnly, int how, double typed, double snap, QString* what,
                       double* at = nullptr);
// the mullion or short upright nearest s (within reach) taken out: the bays either side become one (the end mullions and
// corners stay). Returns false when there is none near
bool curtainRemoveUpright(Feature& f, const Model& m, double s, double z, QString* what, double* at = nullptr);
// a short upright stretched over cells from the cell at (s, z0) to the one at (s, z1) in the same bay (s placed as
// curtainAddUpright does): it runs through the transoms between
bool curtainAddUprightSpan(Feature& f, const Model& m, double s, double z0, double z1, int how, double typed, double snap, QString* what,
                           double* at = nullptr);
// the short upright at (s, z): its cells (0 when there is none there), and the bay's cell count
int curtainUprightCells(const Feature& f, const Model& m, double s, double z, int* cellsInBay = nullptr);
// the short upright at (s, z) stretched or shrunk: its bottom by `down` cells (+ lower), its top by `up` cells (+ higher);
// full: made a mullion the full height instead; cell: a mullion (full height) made a short upright in this cell only
bool curtainStretchUpright(Feature& f, const Model& m, double s, double z, int down, int up, QString* what);
bool curtainUprightFull(Feature& f, const Model& m, double s, double z, QString* what);
bool curtainUprightToCell(Feature& f, const Model& m, double s, double z, QString* what);
// a strip standing at s from z0 to z1 (a preview of an upright)
TopoDS_Shape curtainUprightStrip(const Feature& f, const Model& m, double s, double z0, double z1);
// a cell made an opening: its glass out, and its bottom transom too when that is the wall's sill (a way through)
bool curtainOpenCell(Feature& f, const Model& m, double s, double z, bool sillToo, QString* what);
// the top / bottom brackets clamp the mullion to the beam above / below it: the beams found in the model (over the
// mullion tops, or standing behind them), the mullions run on to touch a beam over / under them
bool curtainClampEnds(Feature& f, const Model& m, QString* what);
// the distance along a ray to the parts of the model (reach when none): glass 1 only glass, -1 none of it, 0 any;
// farthest: the last face hit within reach, not the first
double modelRay(const Model& m, const gp_Pnt& p, const gp_Dir& d, double reach, int glass, bool farthest);
// a true stretch of a solid: cut across at P (square to D), the far side moved d along D and the gap filled with
// the section there (d < 0: a slice d thick taken out); its proportions kept, not scaled
TopoDS_Shape stretchShape(const TopoDS_Shape& s, const gp_Pnt& P, const gp_Dir& D, double d);
// the face of a part at P (its outward normal D, as seen) pulled d mm: the step that made the part changed so it is
// made that much longer (a panel's width / height / length or a run of its section, a wall's end or height, a
// piece's solid stretched); idx = that step in m.feats
bool stretchByFace(const Model& m, int body, gp_Pnt P, gp_Dir D, double d, int& idx, Feature& nf, QString* what);
// put, change or take out (kind 0) the window of a cell
void curtainSetVent(Feature& f, const CwLayout::Vent& v);
// the glass of one cell taken out (on = false) or put back; side -1: every pane back
void curtainSetPane(Feature& f, int side, int bay, double org, bool on);
// one pane given its own glass (null: back to the wall's); side -1: every pane back
void curtainSetPaneGlass(Feature& f, int side, int bay, double org, const GlassSpec* g);
// one pane (taken out or not) as a thin slab, to show it picked
TopoDS_Shape curtainPaneShape(const Feature& f, const Model& m, int side, int bay, double org);
// the widths of the bays along a run of length Le: lay 0 equal (want bays, or by the spacing; the last one `last` wide
// when given), 1 full bays of the spacing with the rest shared by both ends, 2 the rest in the first bay, 3 in the last
// the bays along a side: lay 0 equal, 1 the rest split between both ends (vary left-right), 2 the rest in the first bay
// (vary left), 3 in the last (vary right). first / last > 0: that end bay has this width, the rest is divided as set.
// want = the number of bays (0: by the spacing), the fixed end bays counted
QVector<double> bayWidths(double Le, double sp, int want, int lay, double last = 0, double first = 0);
// a bracket changed by hand (lv -1: every level of that mullion); all -1 / 0 takes the change away
void curtainSetBracket(Feature& f, const CwLayout::BrkSet& b);
// a box round one bracket's angle (sd -1 / 1: before / after the line), to show it picked
TopoDS_Shape curtainBracketBox(const Feature& f, const Model& m, int side, int k, int lv, int sd);
// the bracket nearest a point of the wall (s along the whole wall, z up): its mullion line and level, which angle
bool curtainBracketAt(const Feature& f, const Model& m, double s, double z, int& side, int& k, int& lv, bool& leftOne);
QStringList ventKinds();  // names for kind 1 .. 6
// window and door sets to put into a cell of a stick wall: the ones that come with the program, then the user's own
struct VentFamily {
  QString name;
  CwLayout::Vent v;   // its kind, profiles, hardware (side / bay / z set where it goes)
  double h = 0;       // its frame height (a door's from the floor; 0: as the cell is)
  double sill = -1;   // a window's frame bottom above the floor level under it (-1: as the cell is)
  bool own = false;   // saved by the user (can be removed)
  bool kept = false;  // h / sill remembered from a window stretched by hand
};
QVector<VentFamily> ventFamilies();
void saveVentFamily(const VentFamily& fam);
void removeVentFamily(const QString& name);
// a set's key sizes remembered after one was stretched by hand: the next one put in goes in at that size
void rememberFamilyKeys(const QString& name, double h, double sill);
void forgetFamilyKeys(const QString& name);
// all the user's sets as text (one per line) to keep in a file / read back; the count read
QString familiesText();
int readFamiliesText(const QString& text);
// the floor level (from the wall's foot) at or under z
double curtainFloorBelow(const CwLayout& c, double z);
// the window / door in a cell stretched: its outer frame from zb to zt (NaN keeps that edge) by moving the cell's
// transoms: row, the whole line at that level (the transom lines stay straight), else in this bay only; where the cell
// ends at the sill / head a transom is added. org: the cell's bottom transom now (orgOut: after)
bool curtainFitVent(Feature& f, const Model& m, int side, int bay, double org, double zb, double zt, bool row, QString* what = nullptr,
                    double* orgOut = nullptr);
// a set put into the cell (s, z) of a stick wall: a window fills the cell clicked; a door takes the bottom cell of the bay
// and its top transom is moved / added there to the door's height (in this bay only). An empty name: the cell back to
// fixed glass.
// rep: where its frame goes (-1 as the set says, 0 in the cell, 1 / 2 / 3 standing in for the bottom / top / both
// transoms); row: a window set to its remembered size moves the transom lines of the whole wall (kept straight)
bool curtainPutFamily(Feature& f, const Model& m, double s, double z, const QString& family, QString* what, int* side = nullptr, int* bay = nullptr,
                      double* org = nullptr, int rep = -1, bool row = false);
// a steel angle: its outer corner at heel, leg 1 (a long) along u1, leg 2 (b long) along u2, t thick, h long along w.
// Holes through the legs: x from the outer corner along the leg, z along w; slot = extra length (0 round), along the
// leg or along w (vertical)
struct AngleHole {
  double x = 0, z = 0, d = 12, slot = 0;
  bool vertical = false;
};
// a standalone angle bracket (FT::Part kind "angle"): its holes on each leg from its settings
// a, b legs, t thickness, h length · per leg (A, B): n holes, Ø, distance from the heel, spacing, slot length and direction
void angleHoles(const Feature& f, QVector<AngleHole>& legA, QVector<AngleHole>& legB);
// the same along the part as it is made (an angle on a mullion made from its far end: measured from there)
void angleHolesPlaced(const Feature& f, QVector<AngleHole>& legA, QVector<AngleHole>& legB);
// the bolts in an angle's holes (P "bolts" on/off): leg A anchors into what it sits on, leg B bolts through what it
// holds (through the mullion when that is drilled). Size by hand (P "ma" / "mb", mm) or from the hole (Ø less the
// clearance); anchor embedment P "la", the part held by leg B P "lg" thick
struct AngleBolts {
  int nA = 0, nB = 0;
  double mA = 0, mB = 0;    // M size
  double lenA = 0, lenB = 0;  // ordered length (rounded up to 10 mm)
  bool through = false;     // leg B bolts go through a mullion
};
double boltForHole(double holeD);  // the largest standard bolt that goes through a hole this size
// where a member's section sits on its line: P "anchor" up/down (0 middle, 1 top on the line, 2 bottom) and P "ah"
// across (0 middle, 1 its left edge, 2 its right edge as seen looking along the line from its start; a post standing
// up: as seen from above, on the plan), plus the offsets P "ox" / "oy". sx, sy: the shift of the section drawing
void sectionAnchor(const Feature& f, const QRectF& box, double& sx, double& sy);
AngleBolts angleBolts(const Feature& f);

// ---------------------------------------------------------------- reinforcement steel inside a hollow profile
// the free space inside a hollow section: its biggest chamber, in the section's own coordinates · false if solid
bool hollowOf(const QVector<SkShape>& loops, QRectF& hole);
struct ReinfOpt {
  int kind = 0;        // 0 a steel box filling the chamber, 1 a flat bar, 2 a section given
  double clr = 2;      // clearance all round
  double ft = 10;      // flat bar thickness
  QString spec;        // kind 2
};
// the steel section for a chamber (w across, h deep) · upright: the flat bar's long side along h, else along w
QString reinfSpec(const ReinfOpt& o, double w, double h, bool alongH);
// a reinforcement member (FT::Member group steel, kind reinf) inside the mullion or transom of a curtain wall nearest
// a point of the wall (s along the wall, z up) · false + why
bool curtainReinf(const Feature& cw, const Model& m, double s, double z, const ReinfOpt& o, Feature& out, QString* why);
// a reinforcement member's fit: inside its chamber, and the room left on each side (negative = into the wall)
bool reinfFit(const Feature& r, const Model& m, double room[4]);
// put a reinforcement member's ends where its start (from the host's start) and length say
void reinfPlace(Feature& r);

// a steel arm from the composite frame square into the wall: an angle on the wall face bolted to its side,
// anchors into the wall (Member kind "arm": a,b,t,h the angle, na/da/pa anchors, nb/db/pb bolts, gap to the wall, two = both sides)
struct ArmGeo {
  bool ok = false;
  gp_Pnt wall;          // where the arm's line meets the wall
  gp_Dir n, s, w;       // out of the wall, to the side the angle sits on, along the angle
  double halfW = 25, a = 75, b = 75, t = 6, h = 100;
  int sides = 1;
  QVector<AngleHole> ha, hb;
};
ArmGeo armGeo(const Feature& f, const gp_Pnt& A, const gp_Pnt& B, double halfW);
// steel angles in the sizes stocked (equal and unequal legs)
struct AngleSize {
  QString name;
  double a = 0, b = 0, t = 0;
};
const QVector<AngleSize>& angleSizes();
// mullions of a curtain wall: 0 an inner one, 1 at a free end of the wall, 2 at a corner
int mullionKind(const CwLayout& L, int side, int line);
// the mullion nearest s along the whole wall
bool mullionAt(const CwLayout& L, double s, int& side, int& line);
// what an angle on a mullion is fixed to near height z (up the wall from its base): a slab or beam behind the mullion.
// mode 0 its top, 1 its bottom, 2 its front face (the angle's middle at the support's middle height); ay how far in
// (from the wall line) its front face is
bool angleSupport(const Model& m, const Feature& cw, int side, int line, int mode, double z, double& az, double& ay);
// a steel angle part (kind angle) held to a curtain wall mullion: S acw the wall's step, P aside / aline the mullion,
// amode (0 on top of the slab / beam, 1 under it, 2 on its front face), aface (+1 / -1: which side of the mullion),
// az height up the wall, ay how far in it starts (0, 1) or where the support's face is (2), arot turned (degrees).
// Sets its plane; empty when it works, else why not
QString angleOnMullion(const Model& m, Feature& g);
// an angle on a mullion moved by t (up / down, in / out, along the wall to another mullion, turned): its level, depth,
// mullion and turn worked out again from where it went · false: no mullion there (it stays where it was moved)
bool angleAt(const Model& m, const Feature& g, const gp_Trsf& t, Feature& out);
// the holes an angle on a mullion drills through the mullion (its bolts on the leg against the mullion side): the
// mullion (side, line), wall z and depth from the wall line · none when not drilled
struct MullHole {
  int side = 0, line = 0;
  double z = 0, y = 0, dia = 14;
};
QVector<MullHole> angleMullHoles(const Feature& g, const Model& m);
TopoDS_Shape angleBracket(const gp_Pnt& heel, const gp_Dir& u1, const gp_Dir& u2, const gp_Dir& w, double a, double b, double t, double h,
                          const QVector<AngleHole>& h1, const QVector<AngleHole>& h2);
// the transom of a bay nearest a point of the wall (s along the whole wall, z up)
bool curtainTransomAt(const Feature& f, const Model& m, double s, double z, int& side, int& bay, CwCut& cut);
// a full-height mullion's own ends: lo / hi wall z (NAN keeps that end as it is); both NAN = both back to the wall's
bool curtainMullEnds(Feature& f, const Model& m, double s, double lo, double hi, QString* what = nullptr);
// cut a mullion to sit on what is under it (bottom = true: the top of the beam / slab below the point clicked at z) or
// to stop under what is over it (the underside of the beam above); what tells what was found
bool curtainMullToSupport(Feature& f, const Model& m, double s, double z, bool bottom, QString* what = nullptr);
// move one transom (this bay, or this level in every bay) and / or give it its own profile; z1 = org and no profile undoes it
void curtainSetTransom(Feature& f, int side, int bay, double org, double z1, const QString& prof, const CwTrOpt& opt = CwTrOpt());
// a strip along the wall from (s0, z0) to (s1, z1), for showing a transom before it is made
TopoDS_Shape curtainStrip(const Feature& f, const Model& m, double s0, double z0, double s1, double z1);
// where a point of the wall lies: side, s along the whole wall, height
bool curtainPoint(const Feature& f, const gp_Pnt& p, double& s, double& z);
// the wall's bottom as a level from ±0.00 of the job (heights up the wall + this = the level)
double curtainBase(const Feature& f);
// steel (any member along a path): cut in two at the point of the path nearest at (both ends square, each its own
// piece; a closed ring opens there), and two pieces that meet end to end (or lie on one line) joined into one
double memberLength(const Feature& f);
bool memberSplit(const Feature& f, const gp_Pnt& at, Feature& first, Feature& second, QString* why = nullptr);
bool memberJoin(const Feature& a, const Feature& b, Feature& out, QString* why = nullptr);
// a steel truss along A-B (its bottom chord, any slope) in the upright plane through it: the top chord parallel at
// depth, webs between them. web 0 zigzag (Warren) · 1 zigzag with uprights · 2 Pratt · 3 Howe · 4 uprights only
// (Vierendeel). role per bar: 0 bottom chord, 1 top chord, 2 diagonal, 3 upright
struct TrussBar {
  gp_Pnt a, b;
  int role = 0;
};
QVector<TrussBar> trussBars(const gp_Pnt& A, const gp_Pnt& B, double depth, double panel, int web, bool endPosts, bool down = false);
// the point on a member's path at distance s from its start
gp_Pnt memberPointAt(const Feature& f, double s);
// a curtain wall's floor levels up from its base (the first 0): set one by one, else every floor height
QVector<double> curtainFloors(const Feature& f);
// a level as written on drawings: ±0, +4,700, -350
QString levelText(double z);

// ---- roofs: prefab steel trusses (lattice, any slope), purlins, roof sheet; a steel gutter on its frame
struct RoofBar {
  QPointF a, b;  // in a truss's plane: x across the span from the wall line, z up from the wall top
  int kind = 0;  // 0 top chord, 1 bottom chord, 2 post, 3 diagonal
};
struct RoofLayout {
  bool ok = false;
  int kind = 0;  // 0 gable (two slopes), 1 lean-to (one slope)
  gp_Pnt O;
  gp_Dir u{0, 1, 0}, v{1, 0, 0}, Z{0, 0, 1};  // across the span, along the ridge, up
  double W = 0, L = 0, t = 0.27, hd = 200, oh = 600, og = 300, chordH = 100, purlinH = 100, sheetT = 0.5, zb = 50;
  QString chord, web, purlin;
  QVector<double> trusses;  // where the trusses stand along the ridge
  QVector<RoofBar> bars;    // the members of one truss
  struct Purlin {
    QPointF at, up;  // on the top chord's centre line; the slope's upward normal
    int side = 0;
  };
  QVector<Purlin> purlins;
  struct Slope {
    QPointF a, b;  // eave tip to ridge (high end) on the top chord's centre line
  };
  QVector<Slope> slopes;
  double topAt(double x) const;  // the top chord's centre line
  double run() const { return L + 2 * og; }
};
RoofLayout roofLayout(const Feature& f, const Model& m);
QStringList roofKinds();

// ---- 3D print weight of a ball (quick part "ball"): walls of filament lines, then infill
QStringList filaments();                     // PLA, PETG, ABS, ASA, TPU, Nylon
double filamentDensity(int i);               // g/cm³
QStringList nozzles();                       // 0.2, 0.4, 0.6 mm
struct BallWeight {
  double solid = 0;   // grams at 100 %
  double grams = 0;   // grams at the chosen walls and infill
  double infillFor(double g) const;  // percent infill for a wanted weight (-1: out of reach)
  double shell = 0, inner = 0, rho = 0;  // cm³, cm³, g/cm³
};
BallWeight ballWeight(const Feature& f);
QStringList grillePatterns();                // honeycomb, diamond mesh, round holes, slots
// the eaves of a roof as gutter steps (one for each eave)
QVector<Feature> roofGutters(const Feature& roof, const Model& m);

// ---- generated parts of a step (no dependence on earlier steps)
struct Parts {
  TopoDS_Shape a, b, c, env;
  QString err;
  QVector<SolidTag> ta, tb, tc;  // what each solid of a, b, c is (empty: the part's own kind)
};
Parts make(const Feature& f, const Model& m);

// helpers shared with the model
TopoDS_Face outlineFaceOf(const Feature& f, const Plane3& pl);   // f.shapes[0] or the f.pts polygon
TopoDS_Shape offsetOf(const TopoDS_Face& face, double d, const Plane3& pl);
TopoDS_Shape fuseShapes(const QVector<TopoDS_Shape>& v);

}  // namespace Build
