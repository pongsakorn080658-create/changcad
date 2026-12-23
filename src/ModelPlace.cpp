// Moving and copying parts as parts of their own: a move moves the placement of the steps that made the part
// (planes, paths, picked faces and edges), a copy repeats those steps for the new part. Click tools (transoms,
// bays, brackets, panels) then work on the part where it is, and a copy is edited on its own.
#include "Model.h"

#include <QSet>
#include <TopLoc_Location.hxx>
#include <gp_Quaternion.hxx>

namespace {

// the parts a step makes / changes (out) and the parts it reads (in)
struct Io {
  QVector<int> out, in;
  QVector<int> drop;  // made too, but a copy can leave them out (glass, brackets, bolts, cleats)
  int wall = 0;       // a door / window set: the wall it makes its hole in (it may stay where it is)
};

bool isMaker(FT t) {
  switch (t) {
    case FT::Member:
    case FT::Plate:
    case FT::Slab:
    case FT::Curtain:
    case FT::Panel:
    case FT::Stair:
    case FT::Roof:
    case FT::Gutter:
    case FT::Opening:
    case FT::Part:
      return true;
    default:
      return false;
  }
}

Io ioOf(const Feature& g) {
  Io r;
  auto add = [](QVector<int>& v, int id) {
    if (id && !v.contains(id)) v.push_back(id);
  };
  if (isMaker(g.type)) {
    add(r.out, g.body), add(r.out, g.body2), add(r.out, g.body3);
    add(r.drop, g.body2), add(r.drop, g.body3);
    if (g.type == FT::Opening && g.src) {
      add(r.out, g.src);
      r.wall = g.src;
    }
    return r;
  }
  switch (g.type) {
    case FT::Sketch:
      break;
    case FT::Clad:
      add(r.out, g.body), add(r.in, g.src);
      break;
    case FT::Corner: {
      const int a = int(g.p("a")), b = int(g.p("b"));
      add(r.out, a), add(r.out, b), add(r.out, g.body), add(r.out, g.body2);
      add(r.drop, g.body), add(r.drop, g.body2);
      add(r.in, a), add(r.in, b);
      break;
    }
    case FT::Weld:
      add(r.out, g.src), add(r.in, g.src), add(r.in, g.body);
      break;
    case FT::Copy:
      add(r.out, g.body), add(r.in, g.src);
      break;
    case FT::Boolean:
      add(r.out, g.body), add(r.in, g.body), add(r.in, g.src);
      break;
    default:  // made or changed in place: extrude, revolve, import, hole, fillet, chamfer, shell, cut, drop, move, ...
      add(r.out, g.body), add(r.in, g.body);
      break;
  }
  return r;
}

// a turn about a vertical axis (or none), not mirrored: what placements can follow (members, walls and curtain walls
// stand up by the world's up)
bool upright(const gp_Trsf& t) {
  if (t.IsNegative() || std::abs(t.ScaleFactor() - 1) > 1e-9) return false;
  gp_Dir z(0, 0, 1);
  z.Transform(t);
  return z.Z() > 1 - 1e-9;
}

bool sameTrsf(const gp_Trsf& a, const gp_Trsf& b) {
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 4; ++c)
      if (std::abs(a.Value(r, c) - b.Value(r, c)) > 1e-6) return false;
  return a.IsNegative() == b.IsNegative();
}

// a step's own placement moved by t (planes, paths, picked faces and edges)
void moveData(Feature& g, const gp_Trsf& t) {
  g.pl.o.Transform(t);
  g.pl.n.Transform(t);
  g.pl.x.Transform(t);
  for (gp_Pnt& p : g.p3) p.Transform(t);
  g.face.c.Transform(t);
  g.face.n.Transform(t);
  for (EdgeRef& e : g.edges) {
    e.p.Transform(t);
    e.t.Transform(t);
  }
  for (FaceRef& f : g.faces) {
    f.c.Transform(t);
    f.n.Transform(t);
  }
  if (g.type == FT::Import) g.trsf = t * g.trsf;
}

}  // namespace

bool Model::movePlacement(const QVector<int>& bodies, const gp_Trsf& t, QString* why, bool apply) {
  auto fail = [&](const QString& w) {
    if (why) *why = w;
    return false;
  };
  if (bodies.isEmpty()) return fail("ไม่มีชิ้นที่จะย้าย");
  if (!upright(t)) return fail("สะท้อน หรือหมุนรอบแกนเอียง");
  const QSet<int> X(bodies.begin(), bodies.end());
  // every step that made or changed these parts
  QVector<int> chain;
  for (int i = 0; i < feats.size(); ++i) {
    const Io io = ioOf(feats[i]);
    for (int o : io.out)
      if (X.contains(o)) {
        chain.push_back(i);
        break;
      }
  }
  if (chain.isEmpty()) return fail("ไม่พบขั้นที่สร้างชิ้นนี้");
  QSet<int> inChain(chain.begin(), chain.end());
  for (int i : chain) {
    const Feature& g = feats[i];
    const Io io = ioOf(g);
    if (g.type == FT::Pattern) return fail("ชิ้นที่ทำซ้ำ (Pattern)");
    for (int o : io.out)  // (a part not made, e.g. no brackets, has nothing to leave behind)
      if (!X.contains(o) && o != io.wall && shape.contains(o) && !shape[o].IsNull()) return fail("ชิ้นที่สร้างมาด้วยกันไม่ได้ย้ายไปด้วย");
    for (int in : io.in)
      if (!X.contains(in) && g.type != FT::Copy) return fail("ติดกับชิ้นอื่นที่ไม่ได้ย้าย");
    if (g.sketch)
      for (int k = 0; k < feats.size(); ++k)
        if (feats[k].sketch == g.sketch && !inChain.contains(k)) return fail("ภาพร่างใช้ร่วมกับชิ้นอื่น");
  }
  // steps that only read these parts: a linked copy stays where it is; anything else stays as a move step
  for (int i = 0; i < feats.size(); ++i) {
    if (inChain.contains(i)) continue;
    const Feature& g = feats[i];
    if (g.type == FT::Copy) continue;
    for (int in : ioOf(g).in)
      if (X.contains(in)) return fail("มีชิ้นอื่นอ้างอิงชิ้นนี้อยู่");
  }
  if (!apply) return true;
  const gp_Trsf ti = t.Inverted();
  QSet<int> sketches;
  for (int i : chain) {
    Feature& g = feats[i];
    if (g.type == FT::Move) {
      g.trsf = t * g.trsf * ti;  // an earlier move: the same move, about the moved part
    } else if (g.type == FT::Copy) {
      g.trsf = X.contains(g.src) ? t * g.trsf * ti : t * g.trsf;
    } else {
      moveData(g, t);
      if (g.sketch) sketches.insert(g.sketch);
    }
  }
  for (Feature& g : feats) {
    if (sketches.contains(g.id)) moveData(g, t);
    else if (g.type == FT::Copy && X.contains(g.src) && !X.contains(g.body)) g.trsf = g.trsf * ti;  // stays put
  }
  // the pieces taken out of the moved parts are found where they are now
  for (Body& b : this->bodies)
    if (X.contains(b.id))
      for (PieceGone& g : b.gone) g.c.Transform(t);
  // the joints of the moved parts go along (their axes are in assembly coordinates)
  for (Joint& j : joints)
    if (X.contains(j.body)) {
      j.o.Transform(t);
      j.d.Transform(t);
    }
  return true;
}

bool Model::unlinkCopies(const QVector<int>& copyFeats, QString* why, bool apply) {
  auto fail = [&](const QString& w) {
    if (why) *why = w;
    return false;
  };
  QMap<int, int> map;  // original part -> its copy
  gp_Trsf t;
  int at = feats.size();
  bool first = true;
  for (int fid : copyFeats) {
    const Feature* c = feat(fid);
    if (!c || c->type != FT::Copy || !c->src || !c->body) return fail("ไม่ใช่ขั้นคัดลอก");
    if (first) t = c->trsf, first = false;
    else if (!sameTrsf(t, c->trsf)) return fail("ระยะคัดลอกไม่เท่ากัน");
    map[c->src] = c->body;
    at = std::min(at, indexOf(fid));
  }
  if (map.isEmpty()) return fail("ไม่มีชิ้นที่คัดลอก");
  if (!upright(t)) return fail("สะท้อน หรือหมุนรอบแกนเอียง");
  const QSet<int> X(map.keyBegin(), map.keyEnd());
  // the steps that made the originals, up to the copy
  QVector<int> chain;
  for (int i = 0; i < at; ++i) {
    const Io io = ioOf(feats[i]);
    for (int o : io.out)
      if (X.contains(o)) {
        chain.push_back(i);
        break;
      }
  }
  if (chain.isEmpty()) return fail("ไม่พบขั้นที่สร้างชิ้นต้นแบบ");
  for (int i : chain) {
    const Feature& g = feats[i];
    const Io io = ioOf(g);
    if (g.type == FT::Pattern) return fail("ชิ้นที่ทำซ้ำ (Pattern)");
    if (isMaker(g.type) && !X.contains(g.body)) return fail("คัดลอกเฉพาะชิ้นย่อย (เช่น กระจกอย่างเดียว)");
    for (int o : io.out)
      if (!X.contains(o) && !io.drop.contains(o) && o != io.wall) return fail("ชิ้นที่สร้างมาด้วยกันไม่ได้คัดลอกไปด้วย");
    for (int in : io.in)
      if (!X.contains(in) && g.type != FT::Copy) return fail("ติดกับชิ้นอื่นที่ไม่ได้คัดลอก");
  }
  if (!apply) return true;
  const gp_Trsf ti = t.Inverted();
  auto keep = [&](int id) { return map.value(id, id); };               // a part it may share (the wall, a source)
  auto made = [&](int id) { return id && map.contains(id) ? map[id] : 0; };  // made for the copy, or left out
  QMap<int, int> sk;  // sketch -> its copy
  QVector<Feature> add;
  for (int i : chain) {
    Feature g = feats[i];
    if (g.sketch) {
      if (!sk.contains(g.sketch))
        if (const Feature* s = feat(g.sketch)) {
          Feature d = *s;
          d.id = newId();
          d.host = keep(d.host);
          moveData(d, t);
          sk[g.sketch] = d.id;
          add.push_back(d);
        }
      g.sketch = sk.value(g.sketch, g.sketch);
    }
    g.id = newId();
    g.err.clear();
    if (g.type == FT::Corner) {
      g.P["a"] = map.value(int(g.p("a")));
      g.P["b"] = map.value(int(g.p("b")));
      g.body = made(g.body), g.body2 = made(g.body2);
    } else if (g.type == FT::Weld) {
      g.src = map.value(g.src), g.body = map.value(g.body);
    } else if (g.type == FT::Copy) {
      g.trsf = X.contains(g.src) ? t * g.trsf * ti : t * g.trsf;
      g.src = keep(g.src), g.body = map.value(g.body);
    } else if (g.type == FT::Clad || g.type == FT::Boolean) {
      g.src = map.value(g.src), g.body = map.value(g.body);
    } else if (isMaker(g.type)) {
      g.body = map.value(g.body), g.body2 = made(g.body2), g.body3 = made(g.body3);
      if (g.type == FT::Opening) g.src = keep(g.src);  // its hole: in the copied wall, or the same wall
    } else {
      g.body = map.value(g.body);
    }
    if (g.type == FT::Move) g.trsf = t * g.trsf * ti;
    else if (g.type != FT::Copy) moveData(g, t);
    add.push_back(g);
  }
  // the copies' own steps take the place of the copy steps
  for (int fid : copyFeats) {
    const int k = indexOf(fid);
    if (k >= 0) feats.removeAt(k);
  }
  for (int k = 0; k < add.size(); ++k) feats.insert(at + k, add[k]);
  return true;
}
