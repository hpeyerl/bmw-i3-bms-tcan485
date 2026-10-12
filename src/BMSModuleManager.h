#pragma once
// =============================================================================
// BMSModuleManager.h - Pack-level BMS manager (BMW i3 CAN only)
// =============================================================================
#include "bms_config.h"
#include "BMSModule.h"
#include "CANManager.h"

class BMSModuleManager
{
public:
    BMSModuleManager();

    // Data acquisition from CAN staging buffers
    void getAllVoltTempFromCAN();

    // Fault detection (called after getAllVoltTempFromCAN)
    void checkFaults();

    // Pack-level data
    float   getPackVoltage()      const;
    float   getAvgTemperature()   const;
    float   getHighTemperature()   const;
    float   getLowTemperature()   const;
    float   getAvgCellVolt()      const;
    float   getLowCellVolt()      const;
    float   getHighCellVolt()     const;
    int     getNumModules()       const;
    bool    isFaultedState()      const;
    // ms since the last pass that had >=1 live module (0xFFFFFFFF if never valid).
    // Lets the CAN TX throw out pack data once it is too stale to trust.
    uint32_t packDataAgeMs()      const;

    // Per-module accessor by GLOBAL index (g = bus*BMW_I3_MAX_MODS + addr; for a
    // single-bus board g == addr). Out-of-range returns the index-0 sentinel.
    BMSModule& getModule(int gidx);

    // Configuration
    void setBatteryID(int id);
    void setPstrings(int p);
    void setSensors(int sensor, float ignoreV);

    // Balance inhibit (drive mode or CAN charger heartbeat timeout)
    void setBalanceInhibit(bool inhibit);
    bool getBalanceInhibit()      const;

    // Serial console debug output
    void printPackSummary();
    void printPackDetails();

    // SOC (saved to NVS periodically as no LVD ISR on ESP32)
    float getSoCPercent() const;

private:
    BMSModule modules[MAX_MODULES_TOTAL + 1];   // 1-based global index; [0] = sentinel
    float     packVolt;
    float     lowCellVolt;
    float     highCellVolt;
    float     lowestPackVolt;
    float     highestPackVolt;
    int       numFoundModules;
    uint32_t  lastValidMs;    // millis() of newest module data in last good pass
    int       Pstring;
    int       batteryID;
    bool      isFaulted;
    bool      balanceInhibit;
};
