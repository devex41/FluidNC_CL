#pragma once
#include <string>

/* "gpio.18", "gpio.18:low" - GPIO; "i2so.1" - не GPIO; "" - NO_PIN */
class Pin {
    std::string _name = "NO_PIN";

public:
    struct Capabilities {
        int bits;
        static const Capabilities Input, Native;
        Capabilities operator|(Capabilities o) const { return { bits | o.bits }; }
        bool         has(Capabilities o) const { return (bits & o.bits) == o.bits; }
    };

    void set(const std::string& s) { _name = s.empty() ? "NO_PIN" : s; }
    bool undefined() const { return _name == "NO_PIN"; }
    const char* name() const { return _name.c_str(); }
    Capabilities capabilities() const { return { _name.rfind("gpio.", 0) == 0 ? 3 : 0 }; }
    int getNative(Capabilities) const { return std::stoi(_name.substr(5)); }
};
inline const Pin::Capabilities Pin::Capabilities::Input { 1 };
inline const Pin::Capabilities Pin::Capabilities::Native { 2 };
