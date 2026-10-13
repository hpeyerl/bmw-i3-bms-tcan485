#pragma once
// =============================================================================
// SdoServer.h - CANopen-style SDO server (node 5) for the evj55 dashboard.
//
// Request-response only (never broadcasts): the dashboard polls these objects
// only while its BMS screen is on-screen, so background bus load is zero.
// Requests arrive on 0x605, responses go out on 0x585 (the vehicle bus).
//
// Object dictionary (see evj55_contexts/BMS_SDO_CONTEXT.md):
//   0x2000  Topology        RECORD, expedited  (module/cell/temp counts)
//   0x2002  Pack Summary    DOMAIN, segmented  (36-byte packed struct, ~3Hz poll)
//   0x2010  Cell Voltages   DOMAIN, segmented  (total_cells x U16 LE mV)
//   0x2011  Temperatures    DOMAIN, segmented  (total_temps x I16 LE 0.1C)
// Everything is sized off the runtime module count, so the same code serves
// 96S / 120S / 192S with no changes.
// =============================================================================
#include <stdint.h>
#include "bms_config.h"
#include "can/ICanBackend.h"   // CanFrame (not used directly; kept for parity)

// Largest segmented object = cell-voltage domain: 2 bytes * every cell slot.
#define SDO_BUF_MAX  (2 * MAX_MODULES_TOTAL * BMW_I3_CELLS_PER_MOD)

class SdoServer {
public:
    SdoServer();

    // Handle one SDO request frame (COB-ID 0x605). Emits one 0x585 response.
    // Called from the CAN RX task when a vehicle-bus 0x605 frame arrives.
    void handleRequest(const uint8_t *data, uint8_t len);

private:
    // In-flight segmented-upload state (single client, single transfer).
    uint8_t  buf_[SDO_BUF_MAX];
    uint16_t bufLen_;
    uint16_t bufPos_;
    bool     toggle_;
    bool     active_;
    uint16_t curIndex_;
    uint8_t  curSub_;

    void handleInitiateUpload(uint16_t index, uint8_t sub);
    void handleUploadSegment(uint8_t cmd);

    // Object builders. Return byte count written (0 = no such object/subindex).
    uint8_t  buildTopologyScalar(uint8_t sub, uint8_t out[4]);
    uint16_t buildSummary(uint8_t *out);
    uint16_t buildCells(uint8_t *out);
    uint16_t buildTemps(uint8_t *out);

    // Response emitters (all send on the vehicle bus at 0x585).
    void send(const uint8_t resp[8]);
    void sendExpedited(uint16_t index, uint8_t sub, const uint8_t *d, uint8_t n);
    void sendInitSegmented(uint16_t index, uint8_t sub, uint32_t total);
    void sendAbort(uint16_t index, uint8_t sub, uint32_t code);
};
