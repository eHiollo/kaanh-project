#include "aris.hpp"
#include "a10_startup_login.hpp"
#include "../runtime_recorder/sdk_adapter.hpp"
#include <dlfcn.h>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <iostream>
#include <stdexcept>

// Linux ELF adapter for this binary-only distribution. Always finish the real
// initialization first, and retain its exception behavior.
void aris::server::ControlServer::init() {
    using Init = void (*)(aris::server::ControlServer*);
    static const auto original = reinterpret_cast<Init>(
        dlsym(RTLD_NEXT, "_ZN4aris6server13ControlServer4initEv"));
    if (!original) throw std::runtime_error("startup login: cannot resolve ControlServer::init");
    // The launcher sets this solely for the controller. Do not pass it to
    // external commands that the controller may launch later.
    unsetenv("LD_PRELOAD");
    original(this);
    if (this == &aris::server::ControlServer::instance()) {
        static std::once_flag once;
        std::call_once(once, [] {
            const auto* enabled = std::getenv("KAANH_STARTUP_AUTO_LOGIN");
            if (enabled && std::strcmp(enabled, "1") == 0)
                a10_auth::auto_login_manufacturer(std::cout, std::cerr);
        });
        // Optional recording adapter. Failure disables recording and leaves the
        // existing controller startup and authentication behavior intact.
        try { runtime_log::install(*this); }
        catch (const std::exception& e) { std::cerr << "[runtime_recorder] install failed: " << e.what() << std::endl; }
    }
}
