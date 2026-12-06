#ifndef __ORTSNETZAUSLASTUNG_H__
#define __ORTSNETZAUSLASTUNG_H__
bool ONA_sendMeasurement();
void ONA_Setup();
void ONA_loop_state_machine();
extern String ona_lastResponse;
#endif