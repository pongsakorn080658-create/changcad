// ChangCAD - 3D view internals shared by Viewer.cpp and ViewerTools.cpp: part presentation, colours.
#pragma once

#include <QString>
#include <QColor>

#include <string>

#include <AIS_Shape.hxx>
#include <BRepGProp_Face.hxx>
#include <BRep_Tool.hxx>
#include <Graphic3d_ArrayOfSegments.hxx>
#include <Graphic3d_ArrayOfTriangles.hxx>
#include <Graphic3d_Group.hxx>
#include <Graphic3d_PBRMaterial.hxx>
#include <Graphic3d_Texture2Dmanual.hxx>
#include <Graphic3d_TextureParams.hxx>
#include <Graphic3d_TextureSet.hxx>
#include <Image_PixMap.hxx>
#include <Poly_Triangulation.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <StdPrs_ShadedShape.hxx>
#include <StdPrs_ToolTriangulatedShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include "Materials.h"
#include "Model.h"

// name of the Thai UI font registered with OpenCascade (labels, plan texts)
inline std::string& uiFontName() {
  static std::string s;
  return s;
}

inline Quantity_Color rgb(QRgb c) {
  return Quantity_Color(qRed(c) / 255.0, qGreen(c) / 255.0, qBlue(c) / 255.0, Quantity_TOC_sRGB);
}
inline const QRgb BLUE = 0x2546f0, BLUE2 = 0x3d74ff, ORANGE = 0xff8c00, ADDC = 0x06a77d, CUTC = 0xe63946;

inline QString fmt(double v) {
  QString s = QString::number(v, 'f', 2);
  while (s.contains('.') && (s.endsWith('0') || s.endsWith('.'))) s.chop(1);
  return s == "-0" ? "0" : s;
}

// ---------------------------------------------------------------- body presentation (materials + textures)
class BodyPrs : public AIS_Shape {
  DEFINE_STANDARD_RTTI_INLINE(BodyPrs, AIS_Shape)
public:
  explicit BodyPrs(const TopoDS_Shape& s) : AIS_Shape(s) {}
  int bodyId = 0;
  Handle(Image_PixMap) tex;
  double texSize = 200;

  void setMat(const Mat* m) {
    Mat def;
    def.color = QColor(0xb9bec4);
    def.metal = 0.6;
    def.rough = 0.4;
    if (!m) m = &def;
    Quantity_Color c(m->color.redF(), m->color.greenF(), m->color.blueF(), Quantity_TOC_sRGB);
    Graphic3d_MaterialAspect ma(Graphic3d_NameOfMaterial_UserDefined);
    ma.SetMaterialType(Graphic3d_MATERIAL_PHYSIC);
    ma.SetDiffuseColor(c);
    NCollection_Vec3<float> lin = c.Rgb();
    ma.SetAmbientColor(Quantity_Color(lin.r() * 0.35, lin.g() * 0.35, lin.b() * 0.35, Quantity_TOC_RGB));
    if (m->metal > 0.5) {
      ma.SetSpecularColor(Quantity_Color(std::min(1.f, lin.r() * 0.9f + 0.1f), std::min(1.f, lin.g() * 0.9f + 0.1f),
                                         std::min(1.f, lin.b() * 0.9f + 0.1f), Quantity_TOC_RGB));
      ma.SetDiffuseColor(Quantity_Color(lin.r() * 0.6, lin.g() * 0.6, lin.b() * 0.6, Quantity_TOC_RGB));
    } else {
      double s = 0.5 * (1 - m->rough);
      ma.SetSpecularColor(Quantity_Color(s, s, s, Quantity_TOC_RGB));
    }
    ma.SetShininess(float(std::clamp(1 - m->rough, 0.05, 0.95)));
    Graphic3d_PBRMaterial pbr;
    pbr.SetColor(Quantity_ColorRGBA(c, float(m->alpha)));
    // viewport only: without a reflection map a pure metal shows almost no shading on flat faces,
    // so soften it here (exports keep the real values)
    pbr.SetMetallic(float(m->metal * 0.45));
    pbr.SetRoughness(float(std::max(m->metal > 0.5 ? 0.32 : 0.04, m->rough)));
    ma.SetPBRMaterial(pbr);
    SetMaterial(ma);
    if (m->alpha < 0.999) SetTransparency(1 - m->alpha);
    tex.Nullify();
    if (!m->tex.isEmpty()) {
      tex = MatLib::get().pixmap(m->tex);
      texSize = std::max(1.0, m->texSize);
      if (!tex.IsNull()) {
        Handle(Graphic3d_Texture2Dmanual) t = new Graphic3d_Texture2Dmanual(tex);
        t->EnableModulate();
        t->EnableRepeat();
        t->GetParams()->SetFilter(Graphic3d_TOTF_TRILINEAR);
        Handle(Graphic3d_AspectFillArea3d) asp = myDrawer->ShadingAspect()->Aspect();
        asp->SetTextureSet(new Graphic3d_TextureSet(t));
        asp->SetTextureMapOn();
      }
    }
  }

protected:
  void Compute(const Handle(PrsMgr_PresentationManager)& pm, const Handle(Prs3d_Presentation)& prs,
               const Standard_Integer mode) override {
    if (mode != AIS_Shaded || tex.IsNull()) {
      AIS_Shape::Compute(pm, prs, mode);
      return;
    }
    StdPrs_ToolTriangulatedShape::Tessellate(myshape, myDrawer);
    int nbNodes = 0, nbTris = 0;
    for (TopExp_Explorer ex(myshape, TopAbs_FACE); ex.More(); ex.Next()) {
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
      if (tri.IsNull()) continue;
      nbNodes += tri->NbNodes();
      nbTris += tri->NbTriangles();
    }
    if (nbTris == 0) {
      AIS_Shape::Compute(pm, prs, mode);
      return;
    }
    // world-space box projection gives textures a real size (e.g. bricks 300 mm per tile) on every face
    Handle(Graphic3d_ArrayOfTriangles) arr =
        new Graphic3d_ArrayOfTriangles(nbNodes, nbTris * 3, Graphic3d_ArrayFlags_VertexNormal | Graphic3d_ArrayFlags_VertexTexel);
    for (TopExp_Explorer ex(myshape, TopAbs_FACE); ex.More(); ex.Next()) {
      TopoDS_Face face = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) continue;
      gp_Trsf T = loc.Transformation();
      bool rev = face.Orientation() == TopAbs_REVERSED;
      BRepGProp_Face gf(face);
      gp_Dir fn = Model::faceNormal(face);
      int base = arr->VertexNumber();
      for (int i = 1; i <= tri->NbNodes(); ++i) {
        gp_Pnt p = tri->Node(i).Transformed(T);
        gp_Vec n(fn);
        if (tri->HasUVNodes()) {
          gp_Pnt pp;
          gf.Normal(tri->UVNode(i).X(), tri->UVNode(i).Y(), pp, n);
          if (n.Magnitude() < 1e-12) n = gp_Vec(fn);
        }
        double ax = std::abs(n.X()), ay = std::abs(n.Y()), az = std::abs(n.Z());
        double u, v;
        if (az >= ax && az >= ay) { u = p.X(); v = p.Y(); }
        else if (ax >= ay) { u = p.Y(); v = p.Z(); }
        else { u = p.X(); v = p.Z(); }
        arr->AddVertex(p, gp_Dir(n), gp_Pnt2d(u / texSize, v / texSize));
      }
      for (int t = 1; t <= tri->NbTriangles(); ++t) {
        int a, b, c;
        tri->Triangle(t).Get(a, b, c);
        if (rev) std::swap(b, c);
        arr->AddEdges(base + a, base + b, base + c);
      }
    }
    Handle(Graphic3d_Group) g = prs->NewGroup();
    g->SetClosed(true);
    g->SetGroupPrimitivesAspect(myDrawer->ShadingAspect()->Aspect());
    g->AddPrimitiveArray(arr);
    if (myDrawer->FaceBoundaryDraw()) {
      Handle(Graphic3d_ArrayOfSegments) segs = StdPrs_ShadedShape::FillFaceBoundaries(myshape);
      if (!segs.IsNull()) {
        Handle(Graphic3d_Group) g2 = prs->NewGroup();
        g2->SetGroupPrimitivesAspect(myDrawer->FaceBoundaryAspect()->Aspect());
        g2->AddPrimitiveArray(segs);
      }
    }
  }
};

