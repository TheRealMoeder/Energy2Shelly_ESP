#include "DataStructures.h"
#include "DataProcessing.h"
#include "../config/Configuration.h"

// Global data structures
PowerData PhasePower[3];
EnergyData PhaseEnergy[3];

double round2(double value) {
  return round(value * 100.0) / 100.0;
}

bool isValidIPAddress(const char* ipString) {
  IPAddress ip;
  return ip.fromString(ipString);
}

JsonVariant resolveJsonPath(JsonVariant variant, const char *path) {
  if (path == nullptr || *path == '\0') {
    return variant;
  }

  while (*path != '\0' && !variant.isNull()) {
    // Nächstes Trennzeichen ('.' oder '[') suchen
    size_t n = 0;
    while (path[n] != '\0' && path[n] != '.' && path[n] != '[') {
      n++;
    }
    if (n > 0) {
      variant = variant[JsonString(path, n)];
      path += n;
    }
    if (*path == '[') {
      char *endBracket = nullptr;
      long idx = strtol(path + 1, &endBracket, 10);
      if (endBracket == path + 1 || *endBracket != ']' || idx < 0) {
        return JsonVariant();
      }

      variant = variant[static_cast<size_t>(idx)];
      path = endBracket + 1;
    }
    if (*path == '.') {
      path++;
    }
  }
  return variant;
}

void setPowerData(double totalPower) {
  double adjustedPower = totalPower + offsetPerPhase * 3;

  switch(phase_number) {
    case 1: // monophase
      PhasePower[0].power = round2(adjustedPower);
      PhasePower[1].power = 0.0;
      PhasePower[2].power = 0.0;
      break;
    case 3: // triphase
    default:
      PhasePower[0].power = round2(adjustedPower * 0.3333);
      PhasePower[1].power = round2(adjustedPower * 0.3333);
      PhasePower[2].power = round2(adjustedPower * 0.3333);
      break;
  }
  for (int i = 0; i <= 2; i++) {
    PhasePower[i].voltage = round2(defaultVoltage);
    PhasePower[i].current = round2(PhasePower[i].power / PhasePower[i].voltage);
    PhasePower[i].apparentPower = round2(PhasePower[i].power);
    PhasePower[i].powerFactor = round2(defaultPowerFactor);
    PhasePower[i].frequency = defaultFrequency;
  }
  #ifdef ONA_ACTIVE
  ONA_validVoltage=false;
  ONA_validfrequency=false;
  #endif
  DEBUG_SERIAL.print(F("Current total power (with offset): "));
  DEBUG_SERIAL.println(adjustedPower);
}

void setPowerData(double phase1Power, double phase2Power, double phase3Power) {
  switch(phase_number) {
    case 1: // monophase
      PhasePower[0].power = round2(phase1Power) + round2(phase2Power) + round2(phase3Power) + offsetPerPhase * 3;
      PhasePower[1].power = 0.0;
      PhasePower[2].power = 0.0;
      break;
    case 3: // triphase
    default:
      PhasePower[0].power = round2(phase1Power + offsetPerPhase);
      PhasePower[1].power = round2(phase2Power + offsetPerPhase);
      PhasePower[2].power = round2(phase3Power + offsetPerPhase);
      break;
  }
  for (int i = 0; i <= 2; i++) {
    PhasePower[i].voltage = round2(defaultVoltage);
    PhasePower[i].current = round2(PhasePower[i].power / PhasePower[i].voltage);
    PhasePower[i].apparentPower = round2(PhasePower[i].power);
    PhasePower[i].powerFactor = round2(defaultPowerFactor);
    PhasePower[i].frequency = defaultFrequency;
  }
  #ifdef ONA_ACTIVE
  ONA_validVoltage=false;
  ONA_validfrequency=false;
  #endif
  
  DEBUG_SERIAL.print(F("Current power (with offset) L1: "));
  DEBUG_SERIAL.print(phase1Power + offsetPerPhase);
  DEBUG_SERIAL.print(F(" - L2: "));
  DEBUG_SERIAL.print(phase2Power + offsetPerPhase);
  DEBUG_SERIAL.print(F(" - L3: "));
  DEBUG_SERIAL.println(phase3Power + offsetPerPhase);
}

static double sumIfAny(const double values[3]) {
  double sum = NAN;
  for (int i = 0; i <= 2; i++) {
    if (!isnan(values[i]))
      sum = isnan(sum) ? values[i] : sum + values[i];
  }
  return sum;
}

void setGridData(const double voltage[3], const double current[3], const double apparentPower[3], double frequency) {
  double v[3], c[3], s[3];
  bool voltage_test=true;
  
  for (int i = 0; i <= 2; i++) {
    v[i] = voltage[i];
    c[i] = current[i];
    s[i] = apparentPower[i];
    if (isnan(s[i]) && !isnan(v[i]) && !isnan(c[i]))
      s[i] = v[i] * c[i];
    voltage_test &= !isnan(v[i]);
  }
  #ifdef ONA_ACTIVE
    ONA_validVoltage=voltage_test;
  #endif


  if (phase_number == 1) {
    // monophase: setPowerData() puts the sum of all phases on L1, do the same with current and apparent power
    c[0] = sumIfAny(c);
    s[0] = sumIfAny(s);
    for (int i = 1; i <= 2; i++)
      v[i] = c[i] = s[i] = NAN;
  }
  for (int i = 0; i <= 2; i++) {
    if (!isnan(v[i]))
      PhasePower[i].voltage = round2(v[i]);
    if (!isnan(c[i]))
      PhasePower[i].current = round2(c[i]);
    else if (!isnan(v[i]) && v[i] > 0.0)
      PhasePower[i].current = round2(isnan(s[i]) ? PhasePower[i].power / v[i] : fabs(s[i]) / v[i]);
    if (!isnan(s[i])) {
      // Shelly reports pf as an unsigned 0..1 factor, the direction is carried by the sign of act_power
      double apparent = fabs(s[i]);
      double pf = (apparent > 0.0) ? fabs(PhasePower[i].power) / apparent : 1.0;
      PhasePower[i].apparentPower = round2(apparent);
      PhasePower[i].powerFactor = round2(pf > 1.0 ? 1.0 : pf);
    }
    if (!isnan(frequency)) {  
      PhasePower[i].frequency = round2(frequency);
      #ifdef ONA_ACTIVE
      ONA_validfrequency=true;
      #endif
    }
    else {
      PhasePower[i].frequency = defaultFrequency;
      #ifdef ONA_ACTIVE
      ONA_validfrequency=false;
      #endif   
    }
  }
}

void setEnergyData(double totalEnergyGridSupply, double totalEnergyGridFeedIn) {
  switch (phase_number) {
  case 1: // monophase
    for (int i = 0; i <= 2; i++) {
      PhaseEnergy[i].consumption = (i == 0) ? round2(totalEnergyGridSupply) : 0.0;
      PhaseEnergy[i].gridfeedin = (i == 0) ? round2(totalEnergyGridFeedIn) : 0.0;
    }
    break;
  case 3: // triphase
  default:
    for (int i = 0; i <= 2; i++){
      PhaseEnergy[i].consumption = round2(totalEnergyGridSupply * 0.3333);
      PhaseEnergy[i].gridfeedin = round2(totalEnergyGridFeedIn * 0.3333);
    }
    break;
  }
  DEBUG_SERIAL.print(F("Total Consumption (Grid Supply): "));
  DEBUG_SERIAL.print(totalEnergyGridSupply);
  DEBUG_SERIAL.print(F(" - Total Production (Grid Feed-In): "));
  DEBUG_SERIAL.println(totalEnergyGridFeedIn);
}

void setJsonPathPower(JsonDocument &json) {
  // If the incoming JSON already uses Shelly 3EM field names, parse directly
  double offsetPerPhase = power_offset / 3.0;  // distribute offset equally across phases
  
  if (json["a_current"].is<JsonVariant>() || json["a_act_power"].is<JsonVariant>()) {
    DEBUG_SERIAL.println(F("Parsing direct Shelly 3EM payload"));
    PhasePower[0].current = round2((double)json["a_current"].as<double>());
    PhasePower[0].voltage = round2((double)json["a_voltage"].as<double>());
    PhasePower[0].power = round2((double)json["a_act_power"].as<double>() + offsetPerPhase);
    PhasePower[0].apparentPower = round2((double)json["a_aprt_power"].as<double>() + offsetPerPhase);
    PhasePower[0].powerFactor = round2((double)json["a_pf"].as<double>());
    PhasePower[0].frequency = json["a_freq"].as<int>();

    PhasePower[1].current = round2((double)json["b_current"].as<double>());
    PhasePower[1].voltage = round2((double)json["b_voltage"].as<double>());
    PhasePower[1].power = round2((double)json["b_act_power"].as<double>() + offsetPerPhase);
    PhasePower[1].apparentPower = round2((double)json["b_aprt_power"].as<double>() + offsetPerPhase);
    PhasePower[1].powerFactor = round2((double)json["b_pf"].as<double>());
    PhasePower[1].frequency = json["b_freq"].as<int>();

    PhasePower[2].current = round2((double)json["c_current"].as<double>());
    PhasePower[2].voltage = round2((double)json["c_voltage"].as<double>());
    PhasePower[2].power = round2((double)json["c_act_power"].as<double>() + offsetPerPhase);
    PhasePower[2].apparentPower = round2((double)json["c_aprt_power"].as<double>() + offsetPerPhase);
    PhasePower[2].powerFactor = round2((double)json["c_pf"].as<double>());
    PhasePower[2].frequency = json["c_freq"].as<int>();

    #ifdef ONA_ACTIVE
    ONA_validVoltage=true;
    ONA_validfrequency=true;
 #endif

    // Optionally use total fields if present
    if (json["total_act_power"].is<JsonVariant>()) {
      double total = json["total_act_power"].as<double>() + offsetPerPhase * 3;
      // distribute if individual phases missing or for logging
      DEBUG_SERIAL.print(F("Total power from payload: "));
      DEBUG_SERIAL.println(total);
    }
    // Pick up energy counters if the Shelly-style payload includes them
    // (e.g. SMLReader publishes energy_in/energy_out in Wh).
    if (json["energy_in"].is<JsonVariant>() && json["energy_out"].is<JsonVariant>()) {
      setEnergyData(json["energy_in"].as<double>(), json["energy_out"].as<double>());
    }
    return;
  }
  if (strcmp(power_path, "TRIPHASE") == 0) {
    DEBUG_SERIAL.println(F("resolving triphase"));
    double power1 = resolveJsonPath(json, power_l1_path);
    double power2 = resolveJsonPath(json, power_l2_path);
    double power3 = resolveJsonPath(json, power_l3_path);
    DEBUG_SERIAL.println(power1);
    setPowerData(power1, power2, power3);
  } else {
    // Check if BOTH paths (Import = power_path, Export = pwr_export_path) are defined
    if ((strcmp(power_path, "") != 0) && (strcmp(pwr_export_path, "") != 0)) {
      DEBUG_SERIAL.println(F("Resolving net power (import - export)"));
      double importPower = resolveJsonPath(json, power_path).as<double>();
      double exportPower = resolveJsonPath(json, pwr_export_path).as<double>();
      double netPower = importPower - exportPower;
      setPowerData(netPower);
    }
    // (FALLBACK): Only the normal power_path (import path) is defined (old logic)
    else if (strcmp(power_path, "") != 0) {
      DEBUG_SERIAL.println(F("Resolving monophase (single path only)"));
      double power = resolveJsonPath(json, power_path).as<double>();
      setPowerData(power);
    }
  }
  if ((strcmp(energy_in_path, "") != 0) && (strcmp(energy_out_path, "") != 0)) {
    double energyIn = resolveJsonPath(json, energy_in_path);
    double energyOut = resolveJsonPath(json, energy_out_path);
    setEnergyData(energyIn, energyOut);
  }
}
