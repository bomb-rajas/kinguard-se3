// Intentionally ill-typed: must NOT compile (see neg_mix_quat_must_not_compile in CMakeLists.txt).
#include "kinguard/math/quat.hpp"

int main() {
  kinguard::QuatWxyz a = kinguard::QuatWxyz::from_wxyz(1, 0, 0, 0);
  kinguard::QuatXyzw b = a;  // no implicit conversion between the two types
  (void)b;
  return 0;
}
