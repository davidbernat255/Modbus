#include "modbus/slave.hpp"
#include "modbus/crc16.hpp"

namespace modbus {
namespace {
size_t finish(uint8_t* resp, size_t len) {
    const uint16_t c = crc16(resp, len);
    resp[len]     = static_cast<uint8_t>(c & 0xFF);
    resp[len + 1] = static_cast<uint8_t>(c >> 8);
    return len + 2;
}
uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
}  // namespace

size_t Slave::process(const uint8_t* req, size_t len, uint8_t* resp, size_t cap) {
    if (len < 4 || cap < 5) return 0;

    const uint16_t rx_crc = static_cast<uint16_t>(req[len - 2] | (req[len - 1] << 8));
    if (crc16(req, len - 2) != rx_crc) return 0;           // zlé CRC: ticho

    const uint8_t addr = req[0];
    const bool broadcast = (addr == 0);
    if (!broadcast && addr != address_) return 0;

    const size_t pdu_len = len - 2;                         // bez CRC
    size_t n = 0;
    switch (req[1]) {
        case 0x03: n = read_holding(req, pdu_len, resp, cap); break;
        case 0x06: n = write_single(req, pdu_len, resp, cap); break;
        default:   n = exception(req[1], Exception::IllegalFunction, resp); break;
    }
    return broadcast ? 0 : n;
}

size_t Slave::read_holding(const uint8_t* req, size_t len, uint8_t* resp, size_t cap) {
    if (len != 6) return 0;
    const uint16_t start = be16(&req[2]);
    const uint16_t qty   = be16(&req[4]);
    if (qty < 1 || qty > 125) return exception(0x03, Exception::IllegalDataValue, resp);
    if (cap < 5u + 2u * qty)  return 0;

    resp[0] = address_;
    resp[1] = 0x03;
    resp[2] = static_cast<uint8_t>(qty * 2);
    for (uint16_t i = 0; i < qty; ++i) {
        uint16_t v = 0;
        if (!bank_.read(static_cast<uint16_t>(start + i), v))
            return exception(0x03, Exception::IllegalDataAddress, resp);
        resp[3 + 2 * i] = static_cast<uint8_t>(v >> 8);
        resp[4 + 2 * i] = static_cast<uint8_t>(v & 0xFF);
    }
    return finish(resp, 3 + 2u * qty);
}

size_t Slave::write_single(const uint8_t* req, size_t len, uint8_t* resp, size_t cap) {
    if (len != 6 || cap < 8) return 0;
    if (!bank_.write(be16(&req[2]), be16(&req[4])))
        return exception(0x06, Exception::IllegalDataAddress, resp);
    for (size_t i = 0; i < 6; ++i) resp[i] = req[i];       // odpoveď = echo požiadavky
    resp[0] = address_;
    return finish(resp, 6);
}

size_t Slave::exception(uint8_t fc, Exception e, uint8_t* resp) {
    resp[0] = address_;
    resp[1] = static_cast<uint8_t>(fc | 0x80);
    resp[2] = static_cast<uint8_t>(e);
    return finish(resp, 3);
}

}  // namespace modbus