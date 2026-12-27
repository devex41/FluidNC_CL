#pragma once
/* Только Jog: он длится, пока не вызвали protocol_execute_realtime() нужное число раз */
enum class State { Idle, Jog };
inline int  fake_jog_polls = 0;
inline bool state_is(State s) { return s == (fake_jog_polls > 0 ? State::Jog : State::Idle); }
