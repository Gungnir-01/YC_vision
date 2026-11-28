#include "tools/version.hpp"

#include <sstream>

#ifndef YC_BUILD_TYPE
#define YC_BUILD_TYPE "unknown"
#endif

namespace tools
{
const char * version_string() { return YC_VERSION; }

std::string build_info()
{
  std::ostringstream os;
  os << "YC_vision " << YC_VERSION << '\n';
  os << "  compiler     : " << __VERSION__ << '\n';
  os << "  c++ standard : " << __cplusplus << " (C++17 或更高)\n";
  os << "  opencv       : " << CV_VERSION << '\n';
  os << "  build type   : " << YC_BUILD_TYPE << '\n';
  os << "  date         : " << __DATE__ << ' ' << __TIME__ << '\n';
  return os.str();
}
}  // namespace tools
