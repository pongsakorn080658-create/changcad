// ChangCAD - material library implementation.
#include "Materials.h"

#include <QBuffer>
#include <QDateTime>
#include <QRegularExpression>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPainter>
#include <QPainterPath>
#include <QRandomGenerator>
#include <QStandardPaths>
#include <QTextStream>
#include <QtMath>

#include <cmath>
#include <cstring>

MatLib& MatLib::get() {
  static MatLib lib;
  return lib;
}

QString MatLib::dataDir() const {
  QString d = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
  QDir().mkpath(d + "/textures");
  return d;
}

// ---------------------------------------------------------------- procedural textures (tileable)
namespace {
struct Noise {
  int period;
  quint32 seed;
  float lattice(int x, int y) const {
    x = ((x % period) + period) % period;
    y = ((y % period) + period) % period;
    quint32 h = quint32(x) * 374761393u + quint32(y) * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return float(h & 0xffff) / 65535.f;
  }
  float at(float x, float y) const {
    int xi = int(std::floor(x)), yi = int(std::floor(y));
    float fx = x - xi, fy = y - yi;
    float sx = fx * fx * (3 - 2 * fx), sy = fy * fy * (3 - 2 * fy);
    float a = lattice(xi, yi), b = lattice(xi + 1, yi), c = lattice(xi, yi + 1), d = lattice(xi + 1, yi + 1);
    return (a + (b - a) * sx) + ((c + (d - c) * sx) - (a + (b - a) * sx)) * sy;
  }
};
// fractal noise tileable over [0,1)
float fbm(float u, float v, int base, quint32 seed, int oct = 5) {
  float s = 0, amp = 0.5f, norm = 0;
  int p = base;
  for (int i = 0; i < oct; ++i) {
    Noise n{p, seed + quint32(i) * 17};
    s += amp * n.at(u * p, v * p);
    norm += amp;
    amp *= 0.5f;
    p *= 2;
  }
  return s / norm;
}
QRgb mix(QColor a, QColor b, float t) {
  t = std::clamp(t, 0.f, 1.f);
  return qRgb(int(a.red() + (b.red() - a.red()) * t), int(a.green() + (b.green() - a.green()) * t),
              int(a.blue() + (b.blue() - a.blue()) * t));
}
QRgb shade(QRgb c, float k) {
  return qRgb(std::clamp(int(qRed(c) * k), 0, 255), std::clamp(int(qGreen(c) * k), 0, 255), std::clamp(int(qBlue(c) * k), 0, 255));
}
}  // namespace

QString MatLib::genTexture(const QString& key) {
  QString path = dataDir() + "/textures/builtin_" + key + "_v1.png";
  if (QFile::exists(path)) return path;
  const int S = 512;
  QImage img(S, S, QImage::Format_RGB32);
  for (int y = 0; y < S; ++y) {
    QRgb* row = reinterpret_cast<QRgb*>(img.scanLine(y));
    for (int x = 0; x < S; ++x) {
      float u = float(x) / S, v = float(y) / S;
      QRgb c = 0;
      if (key == "teak" || key == "oak" || key == "altwood") {
        QColor a = key == "teak" ? QColor(0x7a4a26) : key == "oak" ? QColor(0xb98a55) : QColor(0x8a5c34);
        QColor b = key == "teak" ? QColor(0xa86c3c) : key == "oak" ? QColor(0xd8b07a) : QColor(0xb07a48);
        float warp = fbm(u, v, 4, 7) * 6.f;
        float grain = 0.5f + 0.5f * std::sin((v * 18.f + warp) * 2 * float(M_PI));
        float fine = fbm(u * 0.25f, v, 16, 3, 3);
        c = mix(a, b, grain * 0.7f + fine * 0.3f);
        c = shade(c, 0.9f + 0.2f * fbm(u, v, 32, 11, 2));
      } else if (key == "concrete") {
        float n = fbm(u, v, 8, 5);
        float p = fbm(u, v, 64, 9, 2);
        c = mix(QColor(0x8e8f8b), QColor(0xb4b4ae), n);
        if (p < 0.22f) c = shade(c, 0.78f);
      } else if (key == "brick") {
        const int rows = 4;
        float ry = v * rows;
        int r = int(ry);
        float fy = ry - r;
        float bx = u * 2 + (r % 2 ? 0.5f : 0.f);
        int b = int(std::floor(bx));
        float fx = bx - b;
        bool mortar = fy < 0.12f || fx < 0.05f;
        Noise k{97, 31};
        float var = k.lattice(((b % 2) + 2) % 2 + r * 7, r);
        QColor base = QColor::fromHsvF(0.03 + 0.02 * var, 0.62 + 0.15 * var, 0.62 + 0.18 * var);
        c = mortar ? mix(QColor(0xbdb6a8), QColor(0xd6d0c4), fbm(u, v, 32, 2, 2)) : shade(base.rgb(), 0.85f + 0.3f * fbm(u, v, 32, 4, 3));
      } else if (key == "tiles") {
        float tx = std::fmod(u * 2, 1.f), ty = std::fmod(v * 2, 1.f);
        bool grout = tx < 0.015f || ty < 0.015f;
        c = grout ? qRgb(0xa8, 0xa2, 0x9a) : mix(QColor(0xe9e2d4), QColor(0xd8cfbd), fbm(u, v, 8, 21) * 1.2f - 0.1f);
      } else if (key == "granite") {
        float n = fbm(u, v, 64, 41, 3);
        float m = fbm(u, v, 16, 43, 3);
        c = mix(QColor(0x3a3a3c), QColor(0xc9c6c0), m);
        if (n > 0.7f) c = qRgb(0x1c, 0x1c, 0x1e);
        else if (n < 0.28f) c = qRgb(0xe8, 0xe4, 0xde);
      } else if (key == "fabric") {
        float wx = 0.5f + 0.5f * std::sin(u * 64 * 2 * float(M_PI));
        float wy = 0.5f + 0.5f * std::sin(v * 64 * 2 * float(M_PI));
        bool over = (int(u * 64) + int(v * 64)) % 2;
        c = mix(QColor(0x5d6270), QColor(0x8a8f9c), over ? wx : wy);
        c = shade(c, 0.9f + 0.15f * fbm(u, v, 16, 51, 2));
      }
      row[x] = c;
    }
  }
  img.save(path, "PNG");
  return path;
}

// ---------------------------------------------------------------- library
void MatLib::init() {
  mats.clear();
  auto add = [&](const char* id, const char* name, const char* cat, QRgb col, double metal, double rough,
                 double alpha = 1, const QString& tex = QString(), double texSize = 200) {
    Mat m;
    m.id = id;
    m.name = QString::fromUtf8(name);
    m.cat = QString::fromUtf8(cat);
    m.color = QColor(col);
    m.metal = metal;
    m.rough = rough;
    m.alpha = alpha;
    m.tex = tex;
    m.texSize = texSize;
    mats.push_back(m);
  };
  const char* METAL = "โลหะ";
  add("steel", "เหล็กกล้า", METAL, 0x8c9096, 1, 0.35);
  add("ss_polish", "สแตนเลสขัดเงา", METAL, 0xc8ccd0, 1, 0.12);
  add("ss_hairline", "สแตนเลสแฮร์ไลน์", METAL, 0xb6babe, 1, 0.3);
  add("cast_iron", "เหล็กหล่อ", METAL, 0x4a4d52, 0.9, 0.62);
  add("brass", "ทองเหลือง", METAL, 0xc9a24a, 1, 0.25);
  add("copper", "ทองแดง", METAL, 0xc77d52, 1, 0.25);
  add("chrome", "โครเมียม", METAL, 0xe6e8ea, 1, 0.06);
  add("steel_primer", "เหล็กทาสีกันสนิม", METAL, 0x9a3b2e, 0.2, 0.6);
  add("steel_galv", "เหล็กชุบกัลวาไนซ์", METAL, 0xa9aeb2, 0.9, 0.45);
  add("steel_white", "เหล็กทาสีขาว", METAL, 0xeeeeea, 0.1, 0.5);
  const char* ALU = "อลูมิเนียม";
  add("alu_raw", "อลูมิเนียมดิบ", ALU, 0xb9bec4, 1, 0.35);
  add("alu_white", "อลูมิเนียมสีอบขาว", ALU, 0xf1f1ee, 0, 0.35);
  add("alu_black", "อลูมิเนียมอโนไดซ์ดำ", ALU, 0x2b2d31, 0.6, 0.4);
  add("alu_bronze", "อลูมิเนียมสีชา", ALU, 0x6b5440, 0.6, 0.4);
  add("alu_silver", "อลูมิเนียมอโนไดซ์เงิน", ALU, 0xc7cacd, 0.8, 0.3);
  add("alu_wood", "อลูมิเนียมลายไม้", ALU, 0xffffff, 0.15, 0.5, 1, genTexture("altwood"), 400);
  const char* ACP = "แผ่นคอมโพสิต";
  add("acp_silver", "คอมโพสิตสีเงิน", ACP, 0xc3c6c9, 0.7, 0.3);
  add("acp_white", "คอมโพสิตสีขาว", ACP, 0xf3f3f0, 0.05, 0.3);
  add("acp_black", "คอมโพสิตสีดำ", ACP, 0x2a2c30, 0.3, 0.35);
  add("acp_champagne", "คอมโพสิตสีแชมเปญ", ACP, 0xc9b48a, 0.6, 0.32);
  add("acp_grey", "คอมโพสิตสีเทาเข้ม", ACP, 0x5b5f66, 0.5, 0.35);
  const char* PLASTIC = "พลาสติกและยาง";
  add("abs_white", "พลาสติกขาว", PLASTIC, 0xf4f4f2, 0, 0.45);
  add("abs_black", "พลาสติกดำ", PLASTIC, 0x26282c, 0, 0.45);
  add("abs_red", "พลาสติกแดง", PLASTIC, 0xe63946, 0, 0.4);
  add("abs_yellow", "พลาสติกเหลือง", PLASTIC, 0xffc82e, 0, 0.4);
  add("abs_blue", "พลาสติกน้ำเงิน", PLASTIC, 0x2546f0, 0, 0.4);
  add("abs_green", "พลาสติกเขียว", PLASTIC, 0x06a77d, 0, 0.4);
  add("pla_orange", "พลาสติกส้ม (PLA)", PLASTIC, 0xff8c42, 0, 0.5);
  add("nylon", "ไนลอน", PLASTIC, 0xece6d6, 0, 0.7);
  add("acrylic", "อะคริลิกใส", PLASTIC, 0xe8f4ff, 0, 0.05, 0.35);
  add("rubber", "ยางดำ", PLASTIC, 0x1e1f22, 0, 0.92);
  add("silicone", "ซิลิโคนฟ้า", PLASTIC, 0x8ecae6, 0, 0.6);
  add("abs_grey", "พลาสติกเทา", PLASTIC, 0x8a9099, 0, 0.45);
  add("tpu_black", "ยาง TPU ดำ (พิมพ์ได้)", PLASTIC, 0x232427, 0, 0.85);
  add("smoke_clear", "พลาสติกใสสีชา (PETG/ฟิล์ม)", PLASTIC, 0x55606b, 0, 0.05, 0.45);
  // filament colours for the toy vehicles (silk and metallic PLA print with a paint-like shine)
  add("pla_bronze", "PLA ซิลค์ทองแดง", PLASTIC, 0xa8552f, 0.55, 0.28);
  add("pla_purple", "PLA ซิลค์ม่วง", PLASTIC, 0x5a3aa8, 0.5, 0.28);
  add("pla_teal", "PLA เขียวมิ้นต์", PLASTIC, 0x2fbfa8, 0.1, 0.35);
  add("pla_gunmetal", "PLA เทาดำเมทัลลิก", PLASTIC, 0x3b3f46, 0.55, 0.32);
  add("pla_silver", "PLA ซิลค์เงิน", PLASTIC, 0xc4c9cf, 0.75, 0.25);
  add("pla_pearl", "PLA ขาวมุก", PLASTIC, 0xf1eee6, 0.2, 0.28);
  add("pla_navy", "PLA น้ำเงินเมทัลลิก", PLASTIC, 0x1d3270, 0.5, 0.3);
  add("pla_gold", "PLA ซิลค์ทอง", PLASTIC, 0xc9a04a, 0.7, 0.25);
  add("pla_matte_black", "PLA ดำด้าน", PLASTIC, 0x202124, 0, 0.8);
  add("pla_carbon", "PLA คาร์บอนไฟเบอร์", PLASTIC, 0x2c2d31, 0.3, 0.55);
  add("pla_chrome", "PLA ซิลค์โครเมียม", PLASTIC, 0xdde2e8, 0.9, 0.12);
  add("acrylic_tint", "อะคริลิกใสสีชาเข้ม (หน้าต่างรถ)", PLASTIC, 0x1c232b, 0.1, 0.05, 0.72);
  add("lamp_clear", "PETG ใส (เลนส์ไฟหน้า)", PLASTIC, 0xeef4fa, 0.1, 0.08, 0.7);
  add("lamp_red", "PETG ใสแดง (ไฟท้าย)", PLASTIC, 0xc8102e, 0.05, 0.12, 0.85);
  add("lamp_amber", "PETG ใสส้ม (ไฟเลี้ยว)", PLASTIC, 0xf59e0b, 0.05, 0.12, 0.85);
  const char* ELEC = "อิเล็กทรอนิกส์";
  add("pcb_green", "แผงวงจรเขียว", ELEC, 0x1f7a3a, 0.1, 0.5);
  add("pcb_blue", "แผงวงจรน้ำเงิน", ELEC, 0x1d4fa0, 0.1, 0.5);
  add("pcb_black", "แผงวงจรดำ", ELEC, 0x1b1c1f, 0.1, 0.5);
  add("pcb_red", "แผงวงจรแดง", ELEC, 0xb5222a, 0.1, 0.5);
  add("tt_yellow", "มอเตอร์เกียร์เหลือง", ELEC, 0xf2c230, 0, 0.45);
  add("servo_blue", "เซอร์โวสีฟ้า", ELEC, 0x3a7bd5, 0, 0.35, 0.85);
  add("cell_blue", "ถ่าน 18650", ELEC, 0x2f6fb5, 0.2, 0.35);
  const char* WOOD = "ไม้";
  add("teak", "ไม้สัก", WOOD, 0xffffff, 0, 0.55, 1, genTexture("teak"), 600);
  add("oak", "ไม้โอ๊ค", WOOD, 0xffffff, 0, 0.55, 1, genTexture("oak"), 600);
  add("wood_white", "ไม้ทาสีขาว", WOOD, 0xf6f3ec, 0, 0.5);
  const char* GLASS = "กระจก";
  add("glass_clear", "กระจกใส", GLASS, 0xdff1f7, 0, 0.02, 0.25);
  add("glass_green", "กระจกเขียว", GLASS, 0x9fd8c4, 0, 0.03, 0.35);
  add("glass_tint", "กระจกตัดแสงสีชา", GLASS, 0x6a5f52, 0, 0.03, 0.5);
  add("glass_blue", "กระจกสะท้อนแสงฟ้า", GLASS, 0x6f9fc0, 0.3, 0.05, 0.55);
  add("glass_frost", "กระจกฝ้า", GLASS, 0xeef3f5, 0, 0.6, 0.7);
  const char* BUILD = "งานก่อสร้าง";
  add("concrete", "คอนกรีต", BUILD, 0xffffff, 0, 0.85, 1, genTexture("concrete"), 1200);
  add("plaster", "ปูนฉาบทาสีขาว", BUILD, 0xf1ede4, 0, 0.85);
  add("brick", "อิฐมอญ", BUILD, 0xffffff, 0, 0.8, 1, genTexture("brick"), 300);
  add("tiles", "กระเบื้องปูพื้น", BUILD, 0xffffff, 0, 0.3, 1, genTexture("tiles"), 1200);
  add("granite", "หินแกรนิต", BUILD, 0xffffff, 0, 0.25, 1, genTexture("granite"), 600);
  add("roof_red", "หลังคาสีแดงอิฐ", BUILD, 0xc8553d, 0, 0.6);
  const char* OTHER = "ผ้าและอื่นๆ";
  add("fabric", "ผ้าทอสีเทา", OTHER, 0xffffff, 0, 0.9, 1, genTexture("fabric"), 60);
  add("leather", "หนังสีน้ำตาล", OTHER, 0x6b3e26, 0, 0.55);
  add("ceramic", "เซรามิกขาว", OTHER, 0xf7f5f0, 0, 0.15);
  loadUser();
}

const Mat* MatLib::find(const QString& id) const {
  for (const Mat& m : mats) if (m.id == id) return &m;
  return nullptr;
}

QStringList MatLib::cats() const {
  QStringList c;
  for (const Mat& m : mats) if (!c.contains(m.cat)) c << m.cat;
  return c;
}

static QString userCat() { return QString::fromUtf8("วัสดุที่นำเข้า"); }

void MatLib::saveUser() const {
  QJsonArray a;
  for (const Mat& m : mats) {
    if (!m.user) continue;
    QJsonObject o;
    o["id"] = m.id;
    o["name"] = m.name;
    o["color"] = m.color.name();
    o["metal"] = m.metal;
    o["rough"] = m.rough;
    o["alpha"] = m.alpha;
    o["texture"] = m.tex;
    o["texSize"] = m.texSize;
    a.append(o);
  }
  QFile f(dataDir() + "/materials.json");
  if (f.open(QIODevice::WriteOnly)) f.write(QJsonDocument(QJsonObject{{"materials", a}}).toJson());
}

void MatLib::loadUser() {
  QFile f(dataDir() + "/materials.json");
  if (!f.open(QIODevice::ReadOnly)) return;
  QJsonArray a = QJsonDocument::fromJson(f.readAll()).object()["materials"].toArray();
  for (const QJsonValue& v : a) {
    QJsonObject o = v.toObject();
    Mat m;
    m.id = o["id"].toString();
    if (m.id.isEmpty() || find(m.id)) continue;
    m.name = o["name"].toString();
    m.cat = userCat();
    m.color = QColor(o["color"].toString("#ffffff"));
    m.metal = o["metal"].toDouble(0);
    m.rough = o["rough"].toDouble(0.5);
    m.alpha = o["alpha"].toDouble(1);
    m.tex = o["texture"].toString();
    m.texSize = o["texSize"].toDouble(200);
    m.user = true;
    mats.push_back(m);
  }
}

static QString storeImage(const QString& dir, const QImage& src) {
  QImage img = src.convertToFormat(QImage::Format_RGB32);
  if (img.width() > 2048 || img.height() > 2048) img = img.scaled(2048, 2048, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  QByteArray png;
  QBuffer buf(&png);
  buf.open(QIODevice::WriteOnly);
  img.save(&buf, "PNG");
  QString hash = QString::fromLatin1(QCryptographicHash::hash(png, QCryptographicHash::Sha1).toHex().left(16));
  QString path = dir + "/textures/user_" + hash + ".png";
  if (!QFile::exists(path)) {
    QFile f(path);
    if (f.open(QIODevice::WriteOnly)) f.write(png);
  }
  return path;
}

QString MatLib::importTexture(const QString& imagePath, const QString& name, double sizeMm, QString* err) {
  QImage img(imagePath);
  if (img.isNull()) {
    if (err) *err = QString::fromUtf8("เปิดรูปนี้ไม่ได้ ใช้ไฟล์ JPG หรือ PNG");
    return QString();
  }
  Mat m;
  m.id = "user_" + QString::number(QDateTime::currentMSecsSinceEpoch(), 36);
  m.name = name.isEmpty() ? QFileInfo(imagePath).completeBaseName() : name;
  m.cat = userCat();
  m.color = Qt::white;
  m.rough = 0.6;
  m.tex = storeImage(dataDir(), img);
  m.texSize = sizeMm > 0 ? sizeMm : 500;
  m.user = true;
  mats.push_back(m);
  saveUser();
  return m.id;
}

static QImage decodeEmbedded(const QString& s) {
  int comma = s.indexOf(',');
  QByteArray raw = QByteArray::fromBase64(s.mid(comma + 1).toLatin1());
  QImage img;
  img.loadFromData(raw);
  return img;
}

bool MatLib::importLibrary(const QString& path, int* added, QString* err) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    if (err) *err = QString::fromUtf8("เปิดไฟล์ไม่ได้");
    return false;
  }
  QByteArray data = f.readAll();
  int n = 0;
  QString dir = QFileInfo(path).absolutePath();
  auto addMat = [&](Mat m) {
    m.id = "user_" + QString::number(QDateTime::currentMSecsSinceEpoch(), 36) + QString::number(n);
    m.cat = userCat();
    m.user = true;
    mats.push_back(m);
    ++n;
  };
  if (path.endsWith(".mtl", Qt::CaseInsensitive)) {
    // Wavefront material library (exported by most 3D programs)
    QTextStream ts(data);
    Mat cur;
    bool open = false;
    auto flush = [&]() { if (open) addMat(cur); open = false; };
    while (!ts.atEnd()) {
      QString line = ts.readLine().trimmed();
      if (line.isEmpty() || line.startsWith('#')) continue;
      QStringList p = line.split(QRegularExpression("\\s+"));
      QString k = p[0];
      if (k == "newmtl") {
        flush();
        cur = Mat();
        cur.name = line.mid(7).trimmed();
        cur.color = QColor(200, 200, 200);
        cur.rough = 0.5;
        open = true;
      } else if (k == "Kd" && p.size() >= 4) {
        cur.color = QColor::fromRgbF(p[1].toFloat(), p[2].toFloat(), p[3].toFloat());
      } else if (k == "Ns" && p.size() >= 2) {
        cur.rough = std::clamp(1.0 - std::sqrt(p[1].toDouble() / 1000.0), 0.05, 1.0);
      } else if (k == "d" && p.size() >= 2) {
        cur.alpha = std::clamp(p[1].toDouble(), 0.05, 1.0);
      } else if (k == "Tr" && p.size() >= 2) {
        cur.alpha = std::clamp(1 - p[1].toDouble(), 0.05, 1.0);
      } else if (k == "Pm" && p.size() >= 2) {
        cur.metal = std::clamp(p[1].toDouble(), 0.0, 1.0);
      } else if (k == "Pr" && p.size() >= 2) {
        cur.rough = std::clamp(p[1].toDouble(), 0.0, 1.0);
      } else if (k == "map_Kd" && p.size() >= 2) {
        QString tp = p.last();
        QString full = QFileInfo(tp).isAbsolute() ? tp : dir + "/" + tp;
        QImage img(full);
        if (!img.isNull()) {
          cur.tex = storeImage(dataDir(), img);
          cur.color = Qt::white;
          cur.texSize = 500;
        }
      }
    }
    flush();
  } else {
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(data, &pe);
    if (doc.isNull()) {
      if (err) *err = QString::fromUtf8("ไฟล์คลังวัสดุไม่ถูกต้อง");
      return false;
    }
    for (const QJsonValue& v : doc.object()["materials"].toArray()) {
      QJsonObject o = v.toObject();
      Mat m;
      m.name = o["name"].toString(QString::fromUtf8("วัสดุ"));
      m.color = QColor(o["color"].toString("#cccccc"));
      m.metal = o["metal"].toDouble(0);
      m.rough = o["rough"].toDouble(0.5);
      m.alpha = o["alpha"].toDouble(1);
      m.texSize = o["texSize"].toDouble(500);
      QString t = o["texture"].toString();
      if (t.startsWith("data:")) {
        QImage img = decodeEmbedded(t);
        if (!img.isNull()) m.tex = storeImage(dataDir(), img);
      } else if (!t.isEmpty()) {
        QString full = QFileInfo(t).isAbsolute() ? t : dir + "/" + t;
        QImage img(full);
        if (!img.isNull()) m.tex = storeImage(dataDir(), img);
      }
      addMat(m);
    }
  }
  if (added) *added = n;
  if (n == 0) {
    if (err) *err = QString::fromUtf8("ไม่พบวัสดุในไฟล์นี้");
    return false;
  }
  saveUser();
  return true;
}

bool MatLib::exportLibrary(const QString& path, QString* err) const {
  QJsonArray a;
  bool onlyUser = false;
  for (const Mat& m : mats) if (m.user) onlyUser = true;
  for (const Mat& m : mats) {
    if (onlyUser && !m.user) continue;
    QJsonObject o;
    o["name"] = m.name;
    o["color"] = m.color.name();
    o["metal"] = m.metal;
    o["rough"] = m.rough;
    o["alpha"] = m.alpha;
    o["texSize"] = m.texSize;
    if (!m.tex.isEmpty()) {
      QFile tf(m.tex);
      if (tf.open(QIODevice::ReadOnly)) o["texture"] = "data:image/png;base64," + QString::fromLatin1(tf.readAll().toBase64());
    }
    a.append(o);
  }
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly)) {
    if (err) *err = QString::fromUtf8("บันทึกไฟล์ไม่ได้");
    return false;
  }
  f.write(QJsonDocument(QJsonObject{{"changcad_materials", 1}, {"materials", a}}).toJson());
  return true;
}

bool MatLib::removeUser(const QString& id) {
  for (int i = 0; i < mats.size(); ++i)
    if (mats[i].id == id && mats[i].user) {
      mats.remove(i);
      icons.remove(id);
      saveUser();
      return true;
    }
  return false;
}

// ---------------------------------------------------------------- swatches
QIcon MatLib::swatch(const Mat& m, int size) const {
  QString key = m.id + "@" + QString::number(size);
  if (icons.contains(key)) return icons[key];
  const int S = size * 2;
  QImage img(S, S, QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::transparent);
  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);
  QRectF r(S * 0.06, S * 0.06, S * 0.88, S * 0.88);
  QPainterPath circle;
  circle.addEllipse(r);
  p.setClipPath(circle);
  if (m.alpha < 0.99) {  // checkerboard behind transparent materials
    int c = S / 8;
    for (int y = 0; y < S; y += c)
      for (int x = 0; x < S; x += c) p.fillRect(x, y, c, c, ((x + y) / c) % 2 ? QColor(0xd8d8d8) : QColor(0xffffff));
  }
  QColor base = m.color;
  if (!m.tex.isEmpty()) {
    QImage t(m.tex);
    if (!t.isNull()) p.drawImage(r, t.scaled(int(r.width()), int(r.height()), Qt::KeepAspectRatioByExpanding, Qt::SmoothTransformation));
    base = QColor(0, 0, 0, 0);
  }
  if (base.alpha() > 0) {
    QColor b = base;
    b.setAlphaF(m.alpha);
    QRadialGradient g(r.left() + r.width() * 0.38, r.top() + r.height() * 0.32, r.width() * 0.75);
    QColor hi = b.lighter(m.metal > 0.5 ? 135 : 118), lo = b.darker(m.metal > 0.5 ? 230 : 160);
    hi.setAlphaF(m.alpha);
    lo.setAlphaF(m.alpha);
    g.setColorAt(0, hi);
    g.setColorAt(0.55, b);
    g.setColorAt(1, lo);
    p.fillRect(r, g);
  } else {
    QRadialGradient g(r.left() + r.width() * 0.38, r.top() + r.height() * 0.32, r.width() * 0.75);
    g.setColorAt(0, QColor(255, 255, 255, 40));
    g.setColorAt(0.6, QColor(0, 0, 0, 0));
    g.setColorAt(1, QColor(0, 0, 0, 110));
    p.fillRect(r, g);
  }
  if (m.metal > 0.5) {  // environment reflection band
    QLinearGradient e(r.topLeft(), r.bottomLeft());
    e.setColorAt(0.0, QColor(255, 255, 255, 70));
    e.setColorAt(0.48, QColor(255, 255, 255, 25));
    e.setColorAt(0.52, QColor(0, 0, 0, 60));
    e.setColorAt(1.0, QColor(0, 0, 0, 20));
    p.fillRect(r, e);
  }
  // specular highlight, smaller and sharper for smooth materials
  double hs = r.width() * (0.12 + 0.22 * m.rough);
  QRadialGradient h(r.left() + r.width() * 0.33, r.top() + r.height() * 0.28, hs);
  h.setColorAt(0, QColor(255, 255, 255, int(230 * (1 - m.rough * 0.8))));
  h.setColorAt(1, QColor(255, 255, 255, 0));
  p.fillRect(r, h);
  p.setClipping(false);
  p.setPen(QPen(QColor(0, 0, 0, 50), S * 0.012));
  p.setBrush(Qt::NoBrush);
  p.drawEllipse(r);
  p.end();
  QIcon icon(QPixmap::fromImage(img.scaled(size, size, Qt::IgnoreAspectRatio, Qt::SmoothTransformation)));
  icons[key] = icon;
  return icon;
}

Handle(Image_PixMap) MatLib::pixmap(const QString& path) const {
  if (cache.contains(path)) return cache[path];
  QImage img(path);
  if (img.isNull()) return Handle(Image_PixMap)();
  if (img.width() > 1024 || img.height() > 1024) img = img.scaled(1024, 1024, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  img = img.convertToFormat(QImage::Format_RGBA8888);
  Handle(Image_PixMap) pm = new Image_PixMap();
  pm->SetTopDown(true);
  if (!pm->InitTrash(Image_Format_RGBA, img.width(), img.height())) return Handle(Image_PixMap)();
  pm->SetTopDown(true);
  for (int y = 0; y < img.height(); ++y) std::memcpy(pm->ChangeRow(y), img.constScanLine(y), size_t(img.width()) * 4);
  cache[path] = pm;
  return pm;
}
