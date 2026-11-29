#include "check.h"

// `coproc_tests [substring]` runs the cases whose name contains it.
int main(int argc, char** argv) { return check::run(argc > 1 ? argv[1] : nullptr); }
