#pragma once
#include <iomanip>
#include <ios>
#include <sstream>
#include <string>
#include <vector>
#include "Channel.h"

inline std::vector<std::string> fake_info, fake_warn, fake_error, fake_config_error;

/* В FluidNC setprecision задаёт знаки после точки, поэтому fixed */
struct fake_precision {
    int n;
};
inline fake_precision setprecision(int n) { return { n }; }
inline std::ostream& operator<<(std::ostream& s, fake_precision p) { return s << std::fixed << std::setprecision(p.n); }

#define FAKE_LOG(where, x)        \
    do {                          \
        std::ostringstream ss;    \
        ss << x;                  \
        where.push_back(ss.str()); \
    } while (0)
#define log_info(x) FAKE_LOG(fake_info, x)
#define log_warn(x) FAKE_LOG(fake_warn, x)
#define log_error(x) FAKE_LOG(fake_error, x)
#define log_config_error(x) FAKE_LOG(fake_config_error, x)
/* Как LogStream в FluidNC: строке, начатой с '[', закрывающая скобка дописывается сама */
#define log_stream(out, x)                          \
    do {                                            \
        FAKE_LOG((out).lines, x);                   \
        if ((out).lines.back().rfind("[", 0) == 0) { \
            (out).lines.back() += ']';              \
        }                                           \
    } while (0)
