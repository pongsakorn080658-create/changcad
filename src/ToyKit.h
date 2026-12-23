// ChangCAD - toy vehicles to print and put together yourself: car, 10-wheel truck, scooter, excavator,
// with a choice of remote control electronics (2.4 GHz radio, ESP32 over Wi-Fi, Arduino Nano + Bluetooth).
//
// A kit is a set of part steps (FT::Part, S "kind" = "rc"); every step of a kit carries the same settings,
// its own S "role" and P "i", and the kit's P "kit" number. The parts are made in kit coordinates
// (x forward, y left, z up, ground at z = 0) and placed on the step's plane.
#pragma once

#include <functional>

#include <QString>
#include <QStringList>
#include <QVector>

#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include "Model.h"

namespace Kit {

struct Item {
  QString role;           // chassis, shell, rim, tire, tt, servo ...
  int i = 0;              // number among the parts with the same role
  QString title;          // name in the part tree
  QString mat;            // material id
  bool printed = true;    // printed (else bought: motors, boards, battery)
  QString note;           // how to print it / what to buy
  QString slot;           // which colour of the kit panel paints it: body, trim, rim ("" = its own colour)
};

struct JointSpec {
  QString role;           // the part that moves
  int i = 0;
  QString baseRole;       // the part it rides on ("" = stays still)
  int baseI = 0;
  int type = 0;           // Joint::T
  gp_Pnt o;
  gp_Dir d{0, 0, 1};
  bool drive = false;
  double speed = 30;      // rpm, or swings a minute
  double lo = 0, hi = 0;  // swing range in degrees (both 0 = turns round)
  QString followRole;     // geared to the joint of this part
  int followI = 0;
  double ratio = 1;
};

QStringList vehicleIds();                          // car, truck, moto, digger
QString vehicleName(const QString& id);
QStringList controlNames();                        // index = P "ctl"
Feature defaults(const QString& veh);              // a part step with the kit settings (no role yet)
QStringList keys();                                // the settings every part of a kit carries
QVector<Item> items(const Feature& kit);
QVector<JointSpec> joints(const Feature& kit);     // kit coordinates (assembled)
gp_Vec explodeOf(const Feature& f);                // how far the part moves out in the exploded view (kit coordinates)
TopoDS_Shape shape(const Feature& f, QString* err = nullptr);  // the part, placed on the step's plane
// builds the parts on all cores; with a tick, the calling thread calls it now and then (done, total) while it waits
void warm(const QVector<Feature>& fs, const std::function<void(int, int)>& tick = {});
gp_Trsf placeOf(const Feature& f);                 // kit coordinates -> where the step stands             // make the kit parts among these steps on all cores (before a rebuild)
TopoDS_Shape printShape(const Feature& f);         // the part lying the way it prints, on z = 0, in the middle
QString report(const Feature& kit);                // html: parts to print, what to buy, wiring, steps
QStringList problems(const Feature& kit);          // parts larger than the print bed ...
QString sketch(const Feature& kit);                // Arduino code for the chosen board ("" for radio / none)
QString sketchName(const Feature& kit);            // e.g. "changcad_car_esp32.ino"
QString mainMat(const QString& veh);               // the body colour a vehicle starts with
QString colourOf(const Feature& f);                // a kit part's colour: its slot's colour from the kit panel, or its own

}  // namespace Kit
