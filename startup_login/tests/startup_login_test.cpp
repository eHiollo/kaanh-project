#include "a10_startup_login.hpp"
#include "aris.hpp"
#include "kaanh/middleware/shell.hpp"
#include "kaanhbot/log/log.hpp"
#include "kaanh/robot/robot.hpp"
#include "kaanhbot/authority/authority.hpp"
#include <iostream>
#include <dlfcn.h>
#include <sstream>
#include <stdexcept>
using kaanhbot::user::User;
using kaanhbot::user::UserManagement;
void require(bool value, const char* msg) { if (!value) (std::cerr << "assertion: " << msg << std::endl, throw std::runtime_error("assertion")); }
int main(int argc, char** argv) {
    bool authentication_started = false;
    try {
        const std::string scenario = argc > 1 ? argv[1] : "normal";
        auto& cs = aris::server::ControlServer::instance();
        auto* shell = new kaanh::middleware::Shell;

        cs.resetModel(new aris::dynamic::MultiModel);
        auto* robot = new kaanh::robot::Robot;
        cs.resetCustomModule(robot);

        auto* modules = new aris::core::PointerArray<kaanh::module::MiddleModule>;
        auto* authority = new kaanhbot::authority::Authority;
        authority->setName("Authority");
        modules->push_back(authority);
        if (scenario != "missing") {
            auto* log = new kaanhbot::log::Log;
            log->setName("Log");
            log->resetPath("startup_login_test_" + scenario + ".db");
            modules->push_back(log);
            auto* users = new UserManagement;
            users->setName("UserManagement");
            modules->push_back(users);
        }
        shell->setModulePool(modules);
        cs.resetMiddleWare(shell);
        std::cout << "initializing offline modules" << std::endl;
        try { shell->init(); } catch (const std::exception& e) { std::cerr << "module setup: " << e.what() << std::endl; throw; }
        std::cout << "offline modules ready" << std::endl;
        if (scenario == "audit") kaanh::log::Sqlite3Log::instance().close();
        authentication_started = true;
        std::ostringstream out, err;
        if (scenario == "missing") {
            require(!a10_auth::auto_login_manufacturer(out, err), "missing module accepted");
        } else {
            auto& users = UserManagement::instanceInCs();
            if (scenario == "hook" || scenario == "hook_off") {
                auto count = reinterpret_cast<int (*)()>(dlsym(RTLD_DEFAULT, "offline_init_calls"));
                require(count != nullptr, "missing offline init double");
                cs.init();
                require(count() == 1, "original init not called");
                require(users.user() == (scenario == "hook" ? User::kManufacturer : User::kNone), "hook login mode mismatch");
                users.logout();
                cs.init();
                require(count() == 2, "repeated original init not called");
                require(users.user() == User::kNone, "hook logged in again after logout");
            } else if (scenario == "other") {
                users.resetEnPwd(kaanh::general::md5("offline-test"));
                try { users.login(User::kEngineer, kaanh::general::md5("offline-test")); } catch (...) {}
                require(users.user() == User::kEngineer, "Engineer setup failed");
                require(!a10_auth::auto_login_manufacturer(out, err), "other role replaced");
                require(users.user() == User::kEngineer, "role changed");
            } else {
                try { users.login(User::kManufacturer, "invalid-offline-credential"); } catch (...) {}
                require(users.user() == User::kNone, "invalid credential accepted");
                require(a10_auth::auto_login_manufacturer(out, err), "login failed");
                require(users.user() == User::kManufacturer, "wrong final role");
                if (scenario == "audit") require(!err.str().empty(), "missing audit warning");
                else require(err.str().empty(), "unexpected audit warning");
                require(a10_auth::auto_login_manufacturer(out, err), "repeat failed");
                require(out.str().find(a10_auth::manufacturer_password(std::time(nullptr))) == std::string::npos, "credential leaked");
                if (scenario == "audit") kaanh::log::Sqlite3Log::instance().open("startup_login_test_audit.db");
                users.logout();
                require(users.user() == User::kNone, "logout failed");
            }
        }
        std::cout << "PASS " << scenario << std::endl;
        return 0;
    } catch (const std::exception& e) { if (!authentication_started) std::cerr << "setup: " << e.what() << std::endl; std::cerr << "offline test failed" << std::endl; return 1; }
}
