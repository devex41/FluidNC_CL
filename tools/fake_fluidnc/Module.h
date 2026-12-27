#pragma once
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <map>
#include <string>
#include "Config.h"
#include "Pin.h"

namespace Configuration {
    class HandlerBase;
    class Configurable {
    public:
        virtual void group(HandlerBase& handler) = 0;
        virtual ~Configurable()                  = default;
    };

    /* Вместо разбора YAML: пары "x/a_pin" -> "gpio.18". Настоящий разбор FluidNC этим тестом не проверяется. */
    class HandlerBase {
        std::string _path;
        bool        find(const char* name, std::string& v) const {
            auto it = values.find(_path + name);
            if (it == values.end()) {
                return false;
            }
            v = it->second;
            return true;
        }

    public:
        std::map<std::string, std::string>                values;
        std::map<std::string, std::pair<double, double>> limits; /* пределы, которые задал модуль */

        void item(const char* name, Pin& value) {
            std::string v;
            if (find(name, v)) {
                value.set(v);
            }
        }
        void item(const char* name, bool& value) {
            std::string v;
            if (find(name, v)) {
                value = v == "true";
            }
        }
        void item(const char* name, float& value, float lo, float hi) {
            limits[name] = { lo, hi };
            std::string v;
            if (find(name, v)) {
                value = std::stof(v);
            }
        }
        void item(const char* name, uint32_t& value, uint32_t lo, uint32_t hi) {
            limits[name] = { lo, hi };
            std::string v;
            if (find(name, v)) {
                value = (uint32_t)std::stoul(v);
            }
        }
        template <typename T>
        void section(const char* name, T*& value) {
            std::string prefix = _path;
            for (const char* p = name; *p; p++) {
                prefix += (char)std::tolower((unsigned char)*p);
            }
            prefix += "/";
            auto it = values.lower_bound(prefix);
            if (it == values.end() || it->first.rfind(prefix, 0) != 0) {
                return;
            }
            value                  = new T();
            const std::string saved = _path;
            _path                   = prefix;
            value->group(*this);
            _path = saved;
        }
    };
}

class ConfigurableModule : public Configuration::Configurable {
    const char* _name;

public:
    ConfigurableModule(const char* name) : _name(name) {}
    virtual void init() {}
    virtual void deinit() {}
};

/* Как в FluidNC: регистрация сама по себе объект не создаёт, его создаёт секция конфига */
struct ConfigurableModuleFactory {
    static std::map<std::string, ConfigurableModule* (*)()>& builders() {
        static std::map<std::string, ConfigurableModule* (*)()> b;
        return b;
    }
    template <typename T>
    struct InstanceBuilder {
        InstanceBuilder(const char* name) {
            static const char* saved;
            saved            = name;
            builders()[name] = []() -> ConfigurableModule* { return new T(saved); };
        }
    };
};
