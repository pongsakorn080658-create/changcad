// ChangCAD - import / export.
#include "FileIO.h"
#include "Sat.h"
#include "Workshop.h"

#include "Materials.h"

#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QMap>
#include <QRegularExpression>
#include <QPair>
#include <QTextStream>
#include <QtMath>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Reader.hxx>
#include <Image_Texture.hxx>
#include <Message_ProgressRange.hxx>
#include <Poly_Triangulation.hxx>
#include <RWGltf_CafWriter.hxx>
#include <RWObj_CafWriter.hxx>
#include <RWStl.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <StlAPI_Writer.hxx>
#include <TColStd_IndexedDataMapOfStringString.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>
#include <gp_Pln.hxx>

#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>

namespace FileIO {

int lastSolids = 0, lastMeshed = 0;

static std::string nativePath(const QString& p) { return p.toUtf8().toStdString(); }

static Quantity_Color qcol(const QColor& c) { return Quantity_Color(c.redF(), c.greenF(), c.blueF(), Quantity_TOC_sRGB); }

// ---------------------------------------------------------------- what each exported solid is
// kinds: the key the builders tag solids with, the name people see (SketchUp tag) and the CAD layer
namespace {
struct KindName {
  const char* key;
  const char* label;
  const char* cad;
};
const KindName kKinds[] = {
    {"mullion", "มัลเลียน", "AL-MULLION"},          {"transom", "ทรานซัม", "AL-TRANSOM"},
    {"post", "เสามุม", "AL-CORNER-POST"},           {"pplate", "เพรสเชอร์เพลท", "AL-PRESSURE-PLATE"},
    {"cap", "ฝาครอบ", "AL-COVER-CAP"},              {"vent", "บานเปิด-ประตู", "AL-WINDOW-DOOR"},
    {"unit", "ขอแขวนยูนิต", "AL-UNIT-HOOK"},          {"glass", "กระจก", "GLASS"},
    {"bracket", "เหล็กฉากยึด", "STEEL-BRACKET"},      {"fastener", "น็อต-พุก", "BOLT-ANCHOR"},
    {"column", "เสา", "COLUMN"},                    {"tiecol", "เสาเอ็น", "TIE-COLUMN"},
    {"beam", "คาน", "BEAM"},                        {"steel", "เหล็กรูปพรรณ", "STEEL-MEMBER"},
    {"alu", "อลูมิเนียม", "AL-PROFILE"},              {"reinf", "เหล็กเสริม", "STEEL-REINF"},
    {"plate", "เพลทเหล็ก", "STEEL-PLATE"},            {"slab", "พื้น", "SLAB"},
    {"wall", "ผนัง", "WALL"},                        {"panel", "แผ่นผนัง", "PANEL"},
    {"stair", "บันได", "STAIR"},                      {"roof", "หลังคา", "ROOF"},
    {"gutter", "รางน้ำ", "GUTTER"},                   {"opening", "ประตูหน้าต่าง", "WINDOW-DOOR"},
    {"other", "อื่นๆ", "OTHER"},
};
struct Kind {
  QString label, cad;
};
Kind kindByKey(const QString& key) {
  for (const KindName& k : kKinds)
    if (key == k.key) return {QString::fromUtf8(k.label), k.cad};
  return {QString::fromUtf8("อื่นๆ"), "OTHER"};
}
QString asciiLayer(const QString& s) {
  QString o;
  for (QChar ch : s) o += (ch.isLetterOrNumber() && ch.unicode() < 128) || ch == '-' || ch == '_' ? ch.toUpper() : QChar('-');
  while (o.contains("--")) o.replace("--", "-");
  return o;
}
// the kind of each solid of a part: the builder's tag nearest the solid's middle (a curtain wall's mullions, transoms,
// glass, brackets, bolts ...), else what the step that made the part is, else the part's own layer
class Kinds {
 public:
  Kinds(const Model& m, bool assembled) : m(m), assembled(assembled) {}
  Kind of(const Body& b, const TopoDS_Shape& solid) const {
    // a piece taken out of a wall: its own kind, or the one it had in the wall
    const Feature* own = owner(b.id);
    int tagBody = b.id;
    if (own && own->type == FT::Import) {
      if (own->S.contains("kind")) return kindByKey(own->s("kind"));
      if (own->S.contains("from")) tagBody = own->s("from").toInt();
    }
    if (m.tags.contains(tagBody) && !solid.IsNull()) {
      Bnd_Box bx;
      BRepBndLib::Add(solid, bx, Standard_False);
      if (!bx.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        bx.Get(x0, y0, z0, x1, y1, z1);
        gp_Pnt c((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
        if (assembled && tagBody == b.id) c.Transform(m.placed(b.id, 0).Inverted());
        double best = 1e300;
        QString key;
        for (const SolidTag& t : m.tags[tagBody]) {
          const double d = t.c.SquareDistance(c);
          if (d < best) best = d, key = t.kind;
        }
        if (!key.isEmpty()) return kindByKey(key);
      }
    }
    return ofPart(b, own);
  }

 private:
  const Model& m;
  bool assembled;
  const Feature* owner(int body) const {
    for (const Feature& f : m.feats)
      if (!f.off && (f.body == body || f.body2 == body || f.body3 == body) && f.type != FT::Move && f.type != FT::Cut) return &f;
    return nullptr;
  }
  Kind ofPart(const Body& b, const Feature* f) const {
    const QString mat = b.mat.toLower();
    if (mat.contains("glass")) return kindByKey("glass");
    if (b.layer.contains(QString::fromUtf8("น็อต"))) return kindByKey("fastener");
    if (f) {
      const bool first = f->body == b.id;
      switch (f->type) {
        case FT::Member: {
          const QString k = f->s("kind");
          if (k == "column" || k == "tiecol" || k == "beam" || k == "reinf" || k == "steel" || k == "alu") return kindByKey(k);
          return kindByKey(mat.contains("alu") ? "alu" : "steel");
        }
        case FT::Plate: return kindByKey(first ? "plate" : "fastener");
        case FT::Slab:
        case FT::Drop: return kindByKey("slab");
        case FT::Wall:
        case FT::Brick: return kindByKey("wall");
        case FT::Panel:
        case FT::Clad: return kindByKey("panel");
        case FT::Stair: return kindByKey("stair");
        case FT::Roof: return kindByKey("roof");
        case FT::Gutter: return kindByKey("gutter");
        case FT::Opening: return kindByKey(first ? "opening" : "glass");
        case FT::Curtain: return kindByKey(first ? "mullion" : f->body2 == b.id ? "glass" : "bracket");
        case FT::Part:
          if (f->s("kind") == "angle" && first) {
            // each size its own layer, as in ChangCAD
            const QString sz = f->s("asz", QString("L%1x%2x%3").arg(f->p("a", 100)).arg(f->p("b", 100)).arg(f->p("t", 8)));
            return {b.layer.isEmpty() ? QString::fromUtf8("เหล็กฉากยึด ") + sz : b.layer, "STEEL-BRACKET-" + asciiLayer(sz)};
          }
          break;
        default: break;
      }
    }
    if (!b.layer.isEmpty()) return {b.layer, b.layer};  // its own layer name (CAD writers spell it as they can)
    return kindByKey("other");
  }
};
}  // namespace

bool exportModel(const Model& m, const QString& path, const QString& fmt, const QVector<int>& ids, QString* err, bool assembled) {
  QVector<QPair<const Body*, TopoDS_Shape>> items;
  for (const Body& b : m.bodies) {
    if (!ids.isEmpty() && !ids.contains(b.id)) continue;
    if (ids.isEmpty() && !m.bodyShown(b)) continue;
    if (!m.shape.contains(b.id) || m.shape[b.id].IsNull()) continue;
    items.push_back({&b, assembled ? m.placedShape(b.id) : m.shape[b.id]});
  }
  if (items.isEmpty()) {
    if (err) *err = "ยังไม่มีชิ้นงานให้ส่งออก";
    return false;
  }
  std::string out = nativePath(path);
  try {
    // CAD: every solid as a real 3DSOLID (exact faces and edges), on the part's layer, ready to edit further
    if (fmt == "dxfsolid") {
      // each solid on its kind's layer (mullions, transoms, glass, brackets, bolts ...), each part's solids one group
      const Kinds kinds(m, assembled);
      QVector<Sat::Part> sp;
      int group = 0;
      for (const auto& item : items) {
        Sat::Part p;
        p.name = item.first->name;
        p.group = group++;
        if (const Mat* mat = MatLib::get().find(item.first->mat)) p.color = mat->color;
        BRep_Builder rb;
        TopoDS_Compound rest;
        rb.MakeCompound(rest);
        bool loose = false;
        for (TopExp_Explorer ex(item.second, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) rb.Add(rest, ex.Current()), loose = true;
        for (TopExp_Explorer ex(item.second, TopAbs_SOLID); ex.More(); ex.Next()) {
          p.shape = ex.Current();
          p.layer = kinds.of(*item.first, p.shape).cad;
          sp.push_back(p);
        }
        if (loose) {
          p.shape = rest;
          p.layer = kinds.of(*item.first, TopoDS_Shape()).cad;
          sp.push_back(p);
        }
      }
      Sat::Stats st;
      const bool ok = Sat::writeDxf(path, sp, err, &st);
      lastSolids = st.solids, lastMeshed = st.meshed;
      return ok;
    }
    if (fmt == "dae" || fmt == "ifc" || fmt == "dxf3d" || fmt == "ccsu") {
      QHash<int,QString> type;
      if(fmt=="ifc") for(const Feature& f:m.feats) {
        if(f.off) continue;
        if(f.type==FT::Member) type[f.body]=f.s("kind")=="column"?"IFCCOLUMN":f.s("kind")=="beam"?"IFCBEAM":"IFCMEMBER";
        if(f.type==FT::Curtain) {type[f.body]="IFCCURTAINWALL";type[f.body2]="IFCPLATE";}
        if(f.type==FT::Plate) type[f.body]="IFCPLATE";
        if(f.type==FT::Slab) type[f.body]="IFCSLAB";
        if(f.type==FT::Wall) type[f.body]="IFCWALL";
      }
      QStringList classes;
      QVector<MeshImport::Mesh> parts;
      const Kinds kinds(m, assembled);
      int itemNo = 0;
      for (const auto& item : items) {
        const int group = itemNo++;
        MeshImport::Mesh part;
        part.name = item.first->name;
        part.mat = item.first->mat;
        if (const Mat* mat = MatLib::get().find(item.first->mat)) {
          part.color = mat->color;
          part.color.setAlphaF(std::clamp(mat->alpha, 0.0, 1.0));  // glass stays see-through
          part.matName = mat->name;
        }
        // a mesh of its own, not the one on screen: the screen mesh can be finer than other programs take
        // (SketchUp drops faces with sides under 0.025 mm and leaves only their edges)
        TopoDS_Shape bare = item.second;
        const TopLoc_Location at = bare.Location();
        bare.Location(TopLoc_Location());
        TopoDS_Shape own = BRepBuilderAPI_Copy(bare, Standard_True, Standard_False).Shape();
        own.Location(at);
        Bnd_Box bounds;
        BRepBndLib::Add(own, bounds);
        IMeshTools_Parameters mp;
        mp.Deflection = std::clamp(std::sqrt(bounds.SquareExtent()) * 0.0005, 0.05, 1.0);
        mp.Angle = 0.35;  // 20 degrees round a curve
        mp.MinSize = 0.1;
        mp.InParallel = Standard_True;
        BRepMesh_IncrementalMesh mesh(own, mp);
        // the pieces: for IFC the part whole · for SketchUp each closed solid a group of its own inside the part's
        // group (two pieces touching in one mesh would share faces and neither would count as a solid), loose faces
        // one more
        QVector<TopoDS_Shape> subs;
        if (fmt == "ifc") subs << own;
        else {
          for (TopExp_Explorer ex(own, TopAbs_SOLID); ex.More(); ex.Next()) subs << ex.Current();
          TopoDS_Compound rest;
          BRep_Builder rb;
          rb.MakeCompound(rest);
          bool loose = false;
          for (TopExp_Explorer ex(own, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) rb.Add(rest, ex.Current()), loose = true;
          if (loose || subs.isEmpty()) subs << (subs.isEmpty() ? own : TopoDS_Shape(rest));
        }
        int made = 0;
        QHash<QString, int> kindNo;  // pieces of each kind so far in this part: mullion 1, mullion 2 ...
        for (int si = 0; si < subs.size(); ++si) {
        MeshImport::Mesh piece = part;
        piece.group = group;
        piece.part = part.name;
        {
          const bool solid = subs[si].ShapeType() == TopAbs_SOLID;
          const Kind k = kinds.of(*item.first, solid ? subs[si] : TopoDS_Shape());
          piece.kind = k.label, piece.cad = k.cad;
          if (subs.size() > 1) piece.name = k.label + QString(" %1").arg(++kindNo[k.label]);
        }
        {
        MeshImport::Mesh& part = piece;
        for (TopExp_Explorer faces(subs[si], TopAbs_FACE); faces.More(); faces.Next()) {
          const auto& face = TopoDS::Face(faces.Current());
          TopLoc_Location loc;
          auto tri = BRep_Tool::Triangulation(face, loc);
          if (tri.IsNull()) continue;  // a face that will not mesh is left out, not the whole export
          const int faceId = int(part.flat.size());  // flat faces go out whole (one polygon) where the format can
          part.flat.push_back(BRepAdaptor_Surface(face, Standard_False).GetType() == GeomAbs_Plane);
          const int base = int(part.pts.size()) - 1;
          const auto tr = loc.Transformation();
          for (int i = 1; i <= tri->NbNodes(); ++i)
            part.pts.push_back(tri->Node(i).Transformed(tr));
          for (int i = 1; i <= tri->NbTriangles(); ++i) {
            int a, b, c;
            tri->Triangle(i).Get(a,b,c);
            if ((face.Orientation() == TopAbs_REVERSED) != tr.IsNegative()) std::swap(b,c);
            part.tris.push_back({base+a, base+b, base+c});
            part.face.push_back(faceId);
          }
        }
        MeshImport::weld(part);
        MeshImport::tidyForExport(part, 0.05, fmt != "ccsu");
        if (fmt != "ccsu") MeshImport::splitHoledFaces(part);  // panels with windows: straight cuts, not lines corner to corner
        }
        if (piece.tris.isEmpty()) continue;
        ++made;
        classes<<type.value(item.first->id,"IFCBUILDINGELEMENTPROXY");
        parts.push_back(std::move(piece));
        }
        if (!made) {
          if (err) *err = "สร้างผิวสามเหลี่ยมไม่ได้ / ไม่มีผิวสำหรับส่งออก: " + part.name;
          return false;
        }
      }
      if(fmt=="ifc") return Workshop::ifc(path,parts,classes,err);
      if (fmt == "dxf3d") return MeshImport::writeDxf3d(path, parts, err);
      if (fmt == "ccsu") return MeshImport::writeCcsu(path, parts, err);
      return MeshImport::writeDae(path, parts, err);
    }
    if (fmt == "brep" || fmt == "stl") {
      TopoDS_Compound c;
      BRep_Builder b;
      b.MakeCompound(c);
      for (auto& it : items) b.Add(c, it.second);
      if (fmt == "brep") return BRepTools::Write(c, out.c_str());
      Bnd_Box bb;
      BRepBndLib::Add(c, bb);
      double defl = std::clamp(std::sqrt(bb.SquareExtent()) * 0.0004, 0.005, 0.5);
      BRepMesh_IncrementalMesh mesh(c, defl, Standard_False, 0.2, Standard_True);
      StlAPI_Writer w;
      w.ASCIIMode() = Standard_False;
      if (!w.Write(c, out.c_str())) {
        if (err) *err = "เขียนไฟล์ STL ไม่สำเร็จ";
        return false;
      }
      return true;
    }

    // XCAF document keeps names, colors and materials
    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
    Handle(TDocStd_Document) doc;
    app->NewDocument("MDTV-XCAF", doc);
    Handle(XCAFDoc_ShapeTool) st = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_ColorTool) ct = XCAFDoc_DocumentTool::ColorTool(doc->Main());
    Handle(XCAFDoc_VisMaterialTool) mt = XCAFDoc_DocumentTool::VisMaterialTool(doc->Main());
    Bnd_Box bb;
    for (auto& it : items) BRepBndLib::Add(it.second, bb);
    double defl = std::clamp(std::sqrt(bb.SquareExtent()) * 0.0004, 0.005, 0.5);
    for (auto& it : items) {
      if (fmt == "obj" || fmt == "glb") {
        // faces only: loose edges would come out as lines in glTF / OBJ viewers
        TopoDS_Compound faces;
        BRep_Builder fb;
        fb.MakeCompound(faces);
        for (TopExp_Explorer fx(it.second, TopAbs_FACE); fx.More(); fx.Next()) fb.Add(faces, fx.Current());
        it.second = faces;
        BRepMesh_IncrementalMesh(it.second, defl, Standard_False, 0.2, Standard_True);
      }
      TDF_Label l = st->AddShape(it.second, Standard_False);
      TDataStd_Name::Set(l, TCollection_ExtendedString(it.first->name.toUtf8().constData(), Standard_True));
      const Mat* mat = MatLib::get().find(it.first->mat);
      if (!mat) continue;
      Quantity_Color c = qcol(mat->color);  // the same colour as the material (a texture is not carried)
      ct->SetColor(l, c, XCAFDoc_ColorSurf);
      Handle(XCAFDoc_VisMaterial) vm = new XCAFDoc_VisMaterial();
      XCAFDoc_VisMaterialPBR pbr;
      pbr.IsDefined = Standard_True;
      pbr.BaseColor = Quantity_ColorRGBA(qcol(mat->color), float(mat->alpha));
      pbr.Metallic = float(mat->metal);
      pbr.Roughness = float(std::max(0.04, mat->rough));
      if (!mat->tex.isEmpty() && QFile::exists(mat->tex))
        pbr.BaseColorTexture = new Image_Texture(TCollection_AsciiString(mat->tex.toUtf8().constData()));
      vm->SetPbrMaterial(pbr);
      XCAFDoc_VisMaterialCommon com;
      com.IsDefined = Standard_True;
      com.DiffuseColor = qcol(mat->color);
      com.Transparency = float(1 - mat->alpha);
      com.Shininess = float(1 - mat->rough);
      vm->SetCommonMaterial(com);
      if (mat->alpha < 0.999) vm->SetAlphaMode(Graphic3d_AlphaMode_Blend);
      TDF_Label ml = mt->AddMaterial(vm, TCollection_AsciiString(mat->name.toUtf8().constData()));
      mt->SetShapeMaterial(l, ml);
    }
    TColStd_IndexedDataMapOfStringString info;
    info.Add("Author", "ChangCAD");
    if (fmt == "step") {
      STEPCAFControl_Writer w;
      w.SetColorMode(Standard_True);
      w.SetNameMode(Standard_True);
      if (!w.Transfer(doc, STEPControl_AsIs) || w.Write(out.c_str()) != IFSelect_RetDone) {
        if (err) *err = "เขียนไฟล์ STEP ไม่สำเร็จ";
        return false;
      }
      return true;
    }
    if (fmt == "iges") {
      IGESCAFControl_Writer w;
      w.SetColorMode(Standard_True);
      w.SetNameMode(Standard_True);
      if (!w.Transfer(doc) || !w.Write(out.c_str())) {
        if (err) *err = "เขียนไฟล์ IGES ไม่สำเร็จ";
        return false;
      }
      return true;
    }
    if (fmt == "glb") {
      RWGltf_CafWriter w(TCollection_AsciiString(out.c_str()), Standard_True);
      w.ChangeCoordinateSystemConverter().SetInputLengthUnit(0.001);
      w.ChangeCoordinateSystemConverter().SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup);
      if (!w.Perform(doc, info, Message_ProgressRange())) {
        if (err) *err = "เขียนไฟล์ GLB ไม่สำเร็จ";
        return false;
      }
      return true;
    }
    if (fmt == "obj") {
      RWObj_CafWriter w(TCollection_AsciiString(out.c_str()));
      w.ChangeCoordinateSystemConverter().SetInputLengthUnit(0.001);
      w.ChangeCoordinateSystemConverter().SetOutputLengthUnit(0.001);
      w.ChangeCoordinateSystemConverter().SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup);
      w.ChangeCoordinateSystemConverter().SetOutputCoordinateSystem(RWMesh_CoordinateSystem_Yup);
      if (!w.Perform(doc, info, Message_ProgressRange())) {
        if (err) *err = "เขียนไฟล์ OBJ ไม่สำเร็จ";
        return false;
      }
      return true;
    }
  } catch (Standard_Failure& e) {
    if (err) *err = QString("ส่งออกไม่สำเร็จ: %1").arg(e.GetMessageString());
    return false;
  }
  if (err) *err = "ไม่รู้จักชนิดไฟล์นี้";
  return false;
}

// Build a real B-Rep solid from an STL mesh (shared edges, so booleans work).
static TopoDS_Shape meshToSolid(const Handle(Poly_Triangulation)& tri, QString* err) {
  if (tri.IsNull() || tri->NbTriangles() == 0) {
    if (err) *err = "ไฟล์ STL ว่างหรืออ่านไม่ได้";
    return TopoDS_Shape();
  }
  if (tri->NbTriangles() > 200000) {
    if (err) *err = QString("ไฟล์มี %1 สามเหลี่ยม เกิน 200,000 ให้ลดจำนวนก่อนนำเข้า").arg(tri->NbTriangles());
    return TopoDS_Shape();
  }
  BRep_Builder b;
  QVector<TopoDS_Vertex> vs(tri->NbNodes() + 1);
  for (int i = 1; i <= tri->NbNodes(); ++i) b.MakeVertex(vs[i], tri->Node(i), 1e-6);
  QHash<quint64, TopoDS_Edge> edges;
  auto edge = [&](int a, int c) -> TopoDS_Edge {
    int lo = std::min(a, c), hi = std::max(a, c);
    quint64 key = (quint64(lo) << 32) | quint64(hi);
    auto it = edges.find(key);
    TopoDS_Edge e;
    if (it == edges.end()) {
      e = BRepBuilderAPI_MakeEdge(vs[lo], vs[hi]).Edge();
      edges.insert(key, e);
    } else {
      e = it.value();
    }
    return a == lo ? e : TopoDS::Edge(e.Reversed());
  };
  TopoDS_Shell shell;
  b.MakeShell(shell);
  int faces = 0;
  QHash<quint64, int> uses;  // a closed solid uses every edge twice
  for (int t = 1; t <= tri->NbTriangles(); ++t) {
    int i1, i2, i3;
    tri->Triangle(t).Get(i1, i2, i3);
    gp_Pnt p1 = tri->Node(i1), p2 = tri->Node(i2), p3 = tri->Node(i3);
    gp_Vec n = gp_Vec(p1, p2).Crossed(gp_Vec(p1, p3));
    if (n.Magnitude() < 1e-14 || i1 == i2 || i2 == i3 || i1 == i3) continue;
    TopoDS_Wire w;
    b.MakeWire(w);
    b.Add(w, edge(i1, i2));
    b.Add(w, edge(i2, i3));
    b.Add(w, edge(i3, i1));
    BRepBuilderAPI_MakeFace mf(gp_Pln(p1, gp_Dir(n)), w, Standard_True);
    if (!mf.IsDone()) continue;
    b.Add(shell, mf.Face());
    ++faces;
    for (auto [a, c] : {std::pair{i1, i2}, std::pair{i2, i3}, std::pair{i3, i1}})
      ++uses[(quint64(std::min(a, c)) << 32) | quint64(std::max(a, c))];
  }
  if (faces == 0) {
    if (err) *err = "ไม่พบสามเหลี่ยมที่ใช้ได้ในไฟล์";
    return TopoDS_Shape();
  }
  bool closed = true;
  for (int u : uses)
    if (u != 2) closed = false;
  if (!closed) return shell;  // open surfaces (a SketchUp wall, a single face) stay a skin, not a fake solid
  shell.Closed(Standard_True);
  BRepBuilderAPI_MakeSolid ms(shell);
  if (ms.IsDone()) {
    TopoDS_Solid so = ms.Solid();
    BRepLib::OrientClosedSolid(so);
    return so;
  }
  return shell;
}

TopoDS_Shape meshShape(const MeshImport::Mesh& m, QString* err) {
  if (m.pts.isEmpty() || m.tris.isEmpty()) {
    if (err) *err = "ไม่มีผิวในชิ้นนี้";
    return TopoDS_Shape();
  }
  Handle(Poly_Triangulation) tri = new Poly_Triangulation(int(m.pts.size()), int(m.tris.size()), Standard_False);
  for (int i = 0; i < m.pts.size(); ++i) tri->SetNode(i + 1, m.pts[i]);
  for (int i = 0; i < m.tris.size(); ++i) tri->SetTriangle(i + 1, Poly_Triangle(m.tris[i][0] + 1, m.tris[i][1] + 1, m.tris[i][2] + 1));
  try {
    return meshToSolid(tri, err);
  } catch (Standard_Failure& e) {
    if (err) *err = QString("สร้างผิวไม่สำเร็จ: %1").arg(e.GetMessageString());
  }
  return TopoDS_Shape();
}

bool importShape(const QString& path, TopoDS_Shape& out, QString* err) {
  QString ext = QFileInfo(path).suffix().toLower();
  std::string p = nativePath(path);
  try {
    if (ext == "step" || ext == "stp") {
      STEPControl_Reader r;
      if (r.ReadFile(p.c_str()) != IFSelect_RetDone) {
        if (err) *err = "อ่านไฟล์ STEP ไม่ได้";
        return false;
      }
      r.TransferRoots();
      out = r.OneShape();
    } else if (ext == "iges" || ext == "igs") {
      IGESControl_Reader r;
      if (r.ReadFile(p.c_str()) != IFSelect_RetDone) {
        if (err) *err = "อ่านไฟล์ IGES ไม่ได้";
        return false;
      }
      r.TransferRoots();
      out = r.OneShape();
    } else if (ext == "stl") {
      out = meshToSolid(RWStl::ReadFile(p.c_str()), err);
    } else if (ext == "brep" || ext == "brp") {
      BRep_Builder b;
      if (!BRepTools::Read(out, p.c_str(), b)) {
        if (err) *err = "อ่านไฟล์ BREP ไม่ได้";
        return false;
      }
    } else {
      if (err) *err = "รองรับ STEP, IGES, STL และ BREP";
      return false;
    }
  } catch (Standard_Failure& e) {
    if (err) *err = QString("นำเข้าไม่สำเร็จ: %1").arg(e.GetMessageString());
    return false;
  }
  if (out.IsNull()) {
    if (err && err->isEmpty()) *err = "ไม่พบรูปทรงในไฟล์";
    return false;
  }
  return true;
}

// ---------------------------------------------------------------- DXF
namespace {
struct Ent {
  QString type;
  QVector<QPair<int, QString>> g;
  double num(int code, double def = 0) const {
    for (auto& p : g) if (p.first == code) return p.second.toDouble();
    return def;
  }
};
struct S2 {
  Seg s;
  QPointF p0() const {
    if (s.t == 'L') return {s.a[0], s.a[1]};
    return {s.a[0] + s.a[2] * std::cos(s.a[3]), s.a[1] + s.a[2] * std::sin(s.a[3])};
  }
  QPointF p1() const {
    if (s.t == 'L') return {s.a[2], s.a[3]};
    return {s.a[0] + s.a[2] * std::cos(s.a[4]), s.a[1] + s.a[2] * std::sin(s.a[4])};
  }
};
Seg line(QPointF a, QPointF b) {
  Seg s;
  s.t = 'L';
  s.a[0] = a.x();
  s.a[1] = a.y();
  s.a[2] = b.x();
  s.a[3] = b.y();
  return s;
}
Seg arc(double cx, double cy, double r, double a0, double a1) {
  Seg s;
  s.t = 'A';
  while (a1 <= a0) a1 += 2 * M_PI;
  s.a[0] = cx;
  s.a[1] = cy;
  s.a[2] = std::abs(r);
  s.a[3] = a0;
  s.a[4] = a1;
  return s;
}
// polyline segment with bulge -> line or arc
Seg bulgeSeg(QPointF p, QPointF q, double bulge) {
  if (std::abs(bulge) < 1e-12) return line(p, q);
  double th = 4 * std::atan(bulge), dx = q.x() - p.x(), dy = q.y() - p.y(), c = std::hypot(dx, dy);
  if (c < 1e-12) return line(p, q);
  double r = c / (2 * std::sin(th / 2)), h = r * std::cos(th / 2);
  double cx = (p.x() + q.x()) / 2 - dy / c * h, cy = (p.y() + q.y()) / 2 + dx / c * h;
  double ap = std::atan2(p.y() - cy, p.x() - cx), aq = std::atan2(q.y() - cy, q.x() - cx);
  return bulge > 0 ? arc(cx, cy, r, ap, aq) : arc(cx, cy, r, aq, ap);
}
}  // namespace

bool importDxf(const QString& path, DxfResult& res, QString* err) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    if (err) *err = "เปิดไฟล์ไม่ได้";
    return false;
  }
  QByteArray raw = f.readAll();
  if (raw.startsWith("AutoCAD Binary DXF")) {
    if (err) *err = "ไฟล์นี้เป็น DXF แบบ Binary ให้บันทึกเป็น DXF แบบ ASCII";
    return false;
  }
  QStringList L = QString::fromUtf8(raw).split(QRegularExpression("\r\n|\r|\n"));
  QVector<QPair<int, QString>> pr;
  for (int i = 0; i + 1 < L.size(); i += 2) pr.push_back({L[i].trimmed().toInt(), L[i + 1].trimmed()});
  double unit = 1;
  for (int i = 0; i + 1 < pr.size(); ++i)
    if (pr[i].first == 9 && pr[i].second == "$INSUNITS") {
      static const QMap<int, double> U{{1, 25.4}, {2, 304.8}, {4, 1}, {5, 10}, {6, 1000}, {8, 2.54e-5}, {9, 0.0254}, {10, 914.4}};
      unit = U.value(pr[i + 1].second.toInt(), 1);
      break;
    }
  int start = -1;
  for (int k = 1; k < pr.size(); ++k)
    if (pr[k].first == 2 && pr[k].second == "ENTITIES" && pr[k - 1].second == "SECTION") { start = k; break; }
  QVector<Ent> ents;
  for (int i = start < 0 ? 0 : start + 1; i < pr.size(); ++i) {
    if (pr[i].first == 0) {
      if (pr[i].second == "ENDSEC" && start >= 0) break;
      ents.push_back(Ent{pr[i].second, {}});
    } else if (!ents.isEmpty()) {
      ents.last().g.push_back(pr[i]);
    }
  }
  QVector<Seg> segs;              // pieces to be chained
  QVector<QVector<Seg>> closed;   // already closed outlines
  struct V { double x, y, b; };
  auto poly = [&](const QVector<V>& vs, bool isClosed) {
    if (vs.size() < 2) return;
    QVector<Seg> out;
    int n = isClosed ? vs.size() : vs.size() - 1;
    for (int i = 0; i < n; ++i) {
      const V& a = vs[i];
      const V& b = vs[(i + 1) % vs.size()];
      if (std::hypot(b.x - a.x, b.y - a.y) < 1e-12) continue;
      out.push_back(bulgeSeg({a.x, a.y}, {b.x, b.y}, a.b));
    }
    if (isClosed && out.size() >= 2) closed.push_back(out);
    else segs += out;
  };
  QVector<V> pl;
  bool inPoly = false, polyClosed = false;
  for (const Ent& e : ents) {
    const QString& t = e.type;
    if (t == "LINE") {
      segs.push_back(line({e.num(10), e.num(20)}, {e.num(11), e.num(21)}));
    } else if (t == "CIRCLE") {
      closed.push_back({arc(e.num(10), e.num(20), e.num(40), 0, 2 * M_PI)});
    } else if (t == "ARC") {
      segs.push_back(arc(e.num(10), e.num(20), e.num(40), e.num(50) * M_PI / 180, e.num(51) * M_PI / 180));
    } else if (t == "LWPOLYLINE") {
      QVector<V> vs;
      for (auto& g : e.g) {
        if (g.first == 10) vs.push_back({g.second.toDouble(), 0, 0});
        else if (g.first == 20 && !vs.isEmpty()) vs.last().y = g.second.toDouble();
        else if (g.first == 42 && !vs.isEmpty()) vs.last().b = g.second.toDouble();
      }
      poly(vs, (int(e.num(70)) & 1) == 1);
    } else if (t == "POLYLINE") {
      int fl = int(e.num(70));
      inPoly = !(fl & 80);
      polyClosed = fl & 1;
      pl.clear();
      if (!inPoly) res.skipped++;
    } else if (t == "VERTEX") {
      if (inPoly) pl.push_back({e.num(10), e.num(20), e.num(42)});
    } else if (t == "SEQEND") {
      if (inPoly) poly(pl, polyClosed);
      inPoly = false;
    } else if (t == "ELLIPSE") {
      double cx = e.num(10), cy = e.num(20), mx = e.num(11), my = e.num(21), ra = e.num(40, 1);
      double s0 = e.num(41, 0), s1 = e.num(42, 2 * M_PI);
      while (s1 <= s0) s1 += 2 * M_PI;
      int n = std::max(12, int((s1 - s0) / (2 * M_PI) * 96));
      QVector<V> vs;
      for (int k = 0; k <= n; ++k) {
        double a = s0 + (s1 - s0) * k / n;
        vs.push_back({cx + mx * std::cos(a) - my * ra * std::sin(a), cy + my * std::cos(a) + mx * ra * std::sin(a), 0});
      }
      bool full = std::abs(s1 - s0 - 2 * M_PI) < 1e-6;
      if (full) vs.pop_back();
      poly(vs, full);
    } else if (t == "SPLINE") {
      int deg = int(e.num(71, 3));
      QVector<double> knots;
      QVector<QPointF> ctrl;
      for (auto& g : e.g) {
        if (g.first == 40) knots.push_back(g.second.toDouble());
        else if (g.first == 10) ctrl.push_back({g.second.toDouble(), 0});
        else if (g.first == 20 && !ctrl.isEmpty()) ctrl.last().setY(g.second.toDouble());
      }
      if (ctrl.size() < 2 || knots.size() < ctrl.size() + deg + 1) { res.skipped++; continue; }
      auto deboor = [&](double u) {
        int n = ctrl.size() - 1, s = deg;
        while (s < n && u >= knots[s + 1]) ++s;
        QVector<QPointF> d;
        for (int j = 0; j <= deg; ++j) d.push_back(ctrl[std::clamp(j + s - deg, 0, n)]);
        for (int r = 1; r <= deg; ++r)
          for (int j = deg; j >= r; --j) {
            int i = j + s - deg;
            double den = knots[i + deg - r + 1] - knots[i];
            double a = den != 0 ? (u - knots[i]) / den : 0;
            d[j] = d[j - 1] * (1 - a) + d[j] * a;
          }
        return d[deg];
      };
      double u0 = knots[deg], u1 = knots[ctrl.size()];
      int n = std::max(16, int(ctrl.size()) * 8);
      QVector<V> vs;
      for (int k = 0; k <= n; ++k) {
        QPointF q = deboor(u0 + (u1 - u0) * k / n);
        vs.push_back({q.x(), q.y(), 0});
      }
      bool isClosed = (int(e.num(70)) & 1) || QLineF(QPointF(vs.first().x, vs.first().y), QPointF(vs.last().x, vs.last().y)).length() < 1e-6;
      if (isClosed) vs.pop_back();
      poly(vs, isClosed);
    } else if (t == "INSERT") {
      res.skipped++;
    }
  }
  // chain loose pieces into closed outlines
  const double tol = 1e-4 / unit + 1e-7;
  QVector<bool> used(segs.size(), false);
  // ends of the pieces by position, so finding the next piece does not scan the whole drawing
  // (a whole building plan has hundreds of thousands of pieces)
  const double cell = std::max(tol * 4, 1e-9);
  auto cellKey = [&](const QPointF& p, int dx, int dy) {
    qint64 i = qint64(std::floor(p.x() / cell)) + dx, j = qint64(std::floor(p.y() / cell)) + dy;
    return (i << 32) ^ (j & 0xffffffff);
  };
  QHash<qint64, QVector<int>> ends;  // piece * 2 + (0 = start, 1 = end)
  ends.reserve(segs.size() * 2);
  for (int i = 0; i < segs.size(); ++i) {
    S2 c{segs[i]};
    ends[cellKey(c.p0(), 0, 0)].push_back(2 * i);
    ends[cellKey(c.p1(), 0, 0)].push_back(2 * i + 1);
  }
  auto nextAt = [&](const QPointF& p) {
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        auto it = ends.constFind(cellKey(p, dx, dy));
        if (it == ends.constEnd()) continue;
        for (int code : it.value()) {
          if (used[code / 2]) continue;
          S2 c{segs[code / 2]};
          if (QLineF(code & 1 ? c.p1() : c.p0(), p).length() <= tol) return code;
        }
      }
    return -1;
  };
  for (int i = 0; i < segs.size(); ++i) {
    if (used[i]) continue;
    used[i] = true;
    QVector<Seg> chain{segs[i]};
    QPointF startP = S2{segs[i]}.p0(), end = S2{segs[i]}.p1();
    while (QLineF(startP, end).length() > tol) {
      int code = nextAt(end);
      if (code < 0) break;
      int j = code / 2;
      S2 c{segs[j]};
      end = code & 1 ? c.p0() : c.p1();
      used[j] = true;
      chain.push_back(segs[j]);
    }
    if (QLineF(startP, end).length() <= tol && (chain.size() >= 2 || chain[0].t == 'A')) closed.push_back(chain);
    else res.open++;
  }
  if (closed.isEmpty()) {
    if (err)
      *err = res.open ? QString("ไม่พบรูปปิด มีเส้นที่ปลายไม่ชนกัน %1 ชุด ตรวจในโปรแกรม CAD ว่าปลายเส้นต่อกันพอดี").arg(res.open)
                      : (res.skipped ? QString("ไฟล์ใช้บล็อก (INSERT) ให้ Explode ในโปรแกรม CAD ก่อนบันทึก") : QString("ไม่พบรูปปิดในไฟล์นี้"));
    return false;
  }
  // scale to mm and centre on the origin
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  auto grow = [&](double x, double y) { x0 = std::min(x0, x); y0 = std::min(y0, y); x1 = std::max(x1, x); y1 = std::max(y1, y); };
  for (auto& c : closed)
    for (auto& s : c) {
      if (s.t == 'L') { grow(s.a[0], s.a[1]); grow(s.a[2], s.a[3]); }
      else { grow(s.a[0] - s.a[2], s.a[1] - s.a[2]); grow(s.a[0] + s.a[2], s.a[1] + s.a[2]); }
    }
  double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  for (auto& c : closed) {
    SkShape sh;
    sh.t = "path";
    for (Seg s : c) {
      if (s.t == 'L') {
        s.a[0] = (s.a[0] - cx) * unit;
        s.a[1] = (s.a[1] - cy) * unit;
        s.a[2] = (s.a[2] - cx) * unit;
        s.a[3] = (s.a[3] - cy) * unit;
      } else {
        s.a[0] = (s.a[0] - cx) * unit;
        s.a[1] = (s.a[1] - cy) * unit;
        s.a[2] *= unit;
      }
      sh.segs.push_back(s);
    }
    res.loops.push_back(sh);
  }
  res.w = (x1 - x0) * unit;
  res.h = (y1 - y0) * unit;
  return true;
}

QVector<QPointF> solidPicks(const Feature& sk) {
  QVector<QPointF> picks;
  QVector<TopoDS_Face> regions = Model::sketchRegions(sk);
  // outline faces, to count how deep each region is nested
  QVector<TopoDS_Face> outlines;
  for (const SkShape& s : sk.shapes) {
    Feature one = sk;
    one.shapes = {s};
    QVector<TopoDS_Face> f = Model::sketchRegions(one);
    if (!f.isEmpty()) outlines.push_back(f[0]);
  }
  for (const TopoDS_Face& r : regions) {
    BRepMesh_IncrementalMesh(r, 0.5);
    TopLoc_Location loc;
    Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(r, loc);
    if (tri.IsNull() || tri->NbTriangles() == 0) continue;
    // centroid of the largest triangle lies safely inside the region
    double best = -1;
    gp_Pnt in;
    for (int t = 1; t <= tri->NbTriangles(); ++t) {
      int a, b, c;
      tri->Triangle(t).Get(a, b, c);
      gp_Pnt pa = tri->Node(a), pb = tri->Node(b), pc = tri->Node(c);
      double area = gp_Vec(pa, pb).Crossed(gp_Vec(pa, pc)).Magnitude();
      if (area > best) {
        best = area;
        in = gp_Pnt((pa.XYZ() + pb.XYZ() + pc.XYZ()) / 3).Transformed(loc.Transformation());
      }
    }
    int depth = 0;
    for (const TopoDS_Face& o : outlines) {
      BRepClass_FaceClassifier cl(o, in, 1e-6);
      if (cl.State() == TopAbs_IN) ++depth;
    }
    if (depth % 2 == 1) picks.push_back(sk.pl.uv(in));
  }
  return picks;
}

}  // namespace FileIO
