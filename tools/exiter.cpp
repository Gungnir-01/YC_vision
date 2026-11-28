#include "tools/exiter.hpp"

#include <csignal>
#include <stdexcept>

namespace tools
{
namespace
{
volatile std::sig_atomic_t exit_requested = 0;
bool exiter_created = false;

void handle_signal(int) { exit_requested = 1; }
}  // namespace

Exiter::Exiter()
{
  if (exiter_created) throw std::runtime_error("Multiple Exiter instances!");
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);
  exiter_created = true;
}

bool Exiter::exit() const { return exit_requested != 0; }
}  // namespace tools
