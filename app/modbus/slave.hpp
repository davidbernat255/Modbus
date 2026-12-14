#pragma once
#include <cstddef>
#include <cstdint>

namespace modbus {

class IRegisterBank {
public:
    virtual bool read(uint16_t reg, uint16_t& value) = 0;
    virtual bool write(uint16_t reg, uint16_t value) = 0;
protected:
    ~IRegisterBank() = default;   // bez virtuálneho dtoru: žiadne delete cez rozhranie
};

enum class Exception : uint8_t { IllegalFunction = 1, IllegalDataAddress = 2, IllegalDataValue = 3 };

class Slave {
public:
    Slave(uint8_t address, IRegisterBank& bank) : address_(address), bank_(bank) {}

    // Spracuje jeden RTU rámec. Vráti dĺžku odpovede, 0 = neodpovedať.
    size_t process(const uint8_t* req, size_t len, uint8_t* resp, size_t cap);

private:
    size_t read_holding(const uint8_t* req, size_t len, uint8_t* resp, size_t cap);
    size_t write_single(const uint8_t* req, size_t len, uint8_t* resp, size_t cap);
    size_t exception(uint8_t fc, Exception e, uint8_t* resp);

    uint8_t address_;
    IRegisterBank& bank_;
};

}  // namespace modbus