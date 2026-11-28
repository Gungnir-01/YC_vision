// tools/exiter.hpp — Ctrl-C / SIGTERM 优雅退出
#ifndef TOOLS__EXITER_HPP
#define TOOLS__EXITER_HPP

namespace tools
{
class Exiter
{
public:
  Exiter();
  bool exit() const;
};
}  // namespace tools

#endif  // TOOLS__EXITER_HPP
