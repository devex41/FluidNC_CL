#pragma once
class Event {
    void (*_fn)();

public:
    explicit Event(void (*fn)()) : _fn(fn) {}
    void run() const { _fn(); }
};
using NoArgEvent = Event;
