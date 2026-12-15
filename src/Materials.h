// ChangCAD - material library (built-in + imported), procedural textures, swatches.
#pragma once

#include <QColor>
#include <QIcon>
#include <QImage>
#include <QMap>
#include <QString>
#include <QVector>

#include <Image_PixMap.hxx>

struct Mat {
  QString id;
  QString name;
  QString cat;
  QColor color;          // base color (tint when textured)
  double metal = 0;      // 0..1
  double rough = 0.5;    // 0..1
  double alpha = 1;      // 1 = opaque
  QString tex;           // absolute path of base-color texture (optional)
  double texSize = 200;  // mm covered by one texture tile
  bool user = false;     // imported by the user
};

class MatLib {
public:
  static MatLib& get();
  void init();                                   // build library, generate textures, load user materials

  QVector<Mat> mats;
  const Mat* find(const QString& id) const;
  QStringList cats() const;

  QString importTexture(const QString& imagePath, const QString& name, double sizeMm, QString* err);
  bool importLibrary(const QString& path, int* added, QString* err);
  bool exportLibrary(const QString& path, QString* err) const;
  bool removeUser(const QString& id);

  QIcon swatch(const Mat& m, int size = 64) const;
  Handle(Image_PixMap) pixmap(const QString& path) const;  // cached texture for OpenCascade
  QString dataDir() const;

private:
  void saveUser() const;
  void loadUser();
  QString genTexture(const QString& key);
  mutable QMap<QString, Handle(Image_PixMap)> cache;
  mutable QMap<QString, QIcon> icons;
};
