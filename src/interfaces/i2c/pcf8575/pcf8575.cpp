#include "pcf8575.h"
#include "BoardConfig.h"

#include <cstring>

void PCF8575::begin() {
    reset();
}

void PCF8575::reset(){
#ifdef PCF8575_USE_PCAL6416A
    // Preserve the XS-2040 expander's pull and direction settings.
    uint8_t pullSelection[] = {0x48, 0xfb, 0xbf};
    uint8_t pullEnable[] = {0x46, 0xfb, 0xbf};
    uint8_t direction[] = {0x06, 0xff, 0xbf};
    i2c->write(address, pullSelection, sizeof(pullSelection));
    i2c->write(address, pullEnable, sizeof(pullEnable));
    i2c->write(address, direction, sizeof(direction));
#endif
    send(initialValue);
}

void PCF8575::send(uint16_t value) {
    dataSent = value;
#ifdef PCF8575_USE_PCAL6416A
    constexpr uint8_t offset = 1;
    uc[0] = 0x02; // Output port 0
#else
    constexpr uint8_t offset = 0;
#endif
    uc[offset] = static_cast<uint8_t>(dataSent);
    uc[offset + 1] = static_cast<uint8_t>(dataSent >> 8);
    i2c->write(address, uc, offset + 2);
}

uint16_t PCF8575::receive() {
    uint8_t readBytes[2];
#ifdef PCF8575_USE_PCAL6416A
    // Select input port 0 before reading the two input banks.
    if (i2c->readRegister(address, 0x00, readBytes, sizeof(readBytes)) <= 0) {
        return dataReceived;
    }
#else
    i2c->read(address, readBytes, 2);
#endif
    dataReceived = ((readBytes[0] << 0) | (readBytes[1] << 8));
    return dataReceived;
}

void PCF8575::setPin(uint8_t pinNumber, uint8_t value) {
    if (pinNumber < 16) {
        if (value == 0) {
            dataSent &= ~(1 << pinNumber);
        } else {
            dataSent |= (1 << pinNumber);
        }
        send(dataSent);
    }
}

bool PCF8575::getPin(uint8_t pinNumber) {
    uint16_t value = receive();

    return (value & (1 << pinNumber)) > 0;
}
