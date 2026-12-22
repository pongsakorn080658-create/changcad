// ChangCAD (ช่างแคด): architecture, aluminium, sheet work, mechanical.
#include "Edition.h"

int changMain(int argc, char** argv);

int main(int argc, char** argv) {
  Edition::set(Edition::Cad);
  return changMain(argc, argv);
}
