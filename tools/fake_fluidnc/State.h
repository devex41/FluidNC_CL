#pragma once
/* Состояние задаёт тест; Jog ещё и длится, пока не вызвали protocol_execute_realtime() нужное число раз */
enum class State { Idle, Alarm, CheckMode, Homing, Cycle, Hold, Held, Jog, SafetyDoor, Sleep, ConfigAlarm, Critical, Starting };
inline int   fake_jog_polls = 0;
inline State fake_state     = State::Idle;
/* Имена state_is и sys заняты настоящим степпером, когда тест собирается вместе с ним */
#define state_is fake_state_is
inline State fake_state_now() { return fake_jog_polls > 0 ? State::Jog : fake_state; }
inline bool  state_is(State s) { return s == fake_state_now(); }
