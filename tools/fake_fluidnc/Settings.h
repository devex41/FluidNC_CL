#pragma once
#include <vector>
#include "Channel.h"
#include "Error.h"

enum class AuthenticationLevel { LEVEL_GUEST };
typedef Error (*fake_action_t)(const char*, AuthenticationLevel, Channel&);
inline bool anyState() { return false; }

class ReportCommand {
public:
    static std::vector<ReportCommand*>& list() {
        static std::vector<ReportCommand*> l;
        return l;
    }
    const char*   grbl_name;
    const char*   name;
    fake_action_t action;
    bool (*checker)();
    ReportCommand(const char* g, const char* n, fake_action_t a, bool (*c)()) : grbl_name(g), name(n), action(a), checker(c) {
        list().push_back(this);
    }
};

/* Как в FluidNC: перед такой командой планировщик уже опустошён (здесь это не моделируется) */
class UserCommand {
public:
    static std::vector<UserCommand*>& list() {
        static std::vector<UserCommand*> l;
        return l;
    }
    const char*   grbl_name;
    const char*   name;
    fake_action_t action;
    bool (*checker)();
    UserCommand(const char* g, const char* n, fake_action_t a, bool (*c)()) : grbl_name(g), name(n), action(a), checker(c) {
        list().push_back(this);
    }
};
