// ChangMaker (ช่างเมกเกอร์): toys and household goods to 3D print.
#include "Edition.h"

int changMain(int argc, char** argv);

int main(int argc, char** argv) {
  Edition::set(Edition::Maker);
  return changMain(argc, argv);
}
