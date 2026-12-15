#ifndef PARSERS_H
#define PARSERS_H

#include <Arduino.h>
#include "SunspecParser.h"

void queryHTTP();
void mqtt_callback(char *topic, byte *payload, unsigned int length);
void mqtt_reconnect();
void parseSHRDZM();
void parseSMA();
void parseSUNSPEC();
void parseTibberPulse();
bool pollTibberPulse();
void parseRCT();
void setupSMLSerial();
void parseSMLSerial();
void initMarstekCT002QueryPacket();
void pollMarstek();
void parseMarstekCT00X();

#endif // PARSERS_H