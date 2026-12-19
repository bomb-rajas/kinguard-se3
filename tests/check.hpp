#pragma once
// Plain check macro. Unlike assert(), it stays active under -DNDEBUG (Release).
#include <cstdio>
#include <cstdlib>

#define KG_CHECK(cond)                                                          \
  do {                                                                          \
    if (!(cond)) {                                                              \
      std::fprintf(stderr, "CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      std::abort();                                                             \
    }                                                                           \
  } while (0)
