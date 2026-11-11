#pragma once
#include "aris.hpp"
#include <functional>
#include <string>
#include <string_view>
namespace runtime_log {
// Called after the real SDK initialization, before its control loop starts.
void install(aris::server::ControlServer&);
void sample_callback(aris::server::ControlServer&) noexcept;
void controller_stopped() noexcept;
// Shared SDK event bridge. Ignores events from every other interface.
void connection_event(const aris::server::Interface*,bool connected);
// Return true only for recorder commands. All other commands pass unchanged.
bool handle_command(std::string_view, const std::function<void(std::string)>&,
                    aris::server::Interface*);
}
