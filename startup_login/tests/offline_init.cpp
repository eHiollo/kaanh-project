#include "aris.hpp"
// Test double: never initialize controller hardware or network interfaces.
static int calls = 0;
void aris::server::ControlServer::init() { ++calls; }
extern "C" int offline_init_calls() { return calls; }
