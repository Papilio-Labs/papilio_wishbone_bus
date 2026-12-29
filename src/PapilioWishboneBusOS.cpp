#include "PapilioWishboneBusOS.h"

#ifdef ENABLE_PAPILIO_OS

#include <PapilioOS.h>
#include <stdlib.h>
#include "WishboneSPI.h"

namespace {

// Parse a decimal or 0x number; the whole token must be a number
bool parseNum(const char* s, uint32_t& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    unsigned long v = strtoul(s, &end, 0);
    if (*end != '\0') return false;
    out = (uint32_t)v;
    return true;
}

bool parseWidth(int argc, char** argv, int index, int& width) {
    width = 8;
    if (argc <= index) return true;
    uint32_t w;
    if (!parseNum(argv[index], w) || (w != 8 && w != 16 && w != 24 && w != 32)) {
        PapilioOS.out().println("Error: width must be 8, 16, 24 or 32");
        return false;
    }
    width = (int)w;
    return true;
}

bool parseAddr(const char* s, uint16_t& addr) {
    uint32_t a;
    if (!parseNum(s, a)) {
        PapilioOS.out().printf("Error: bad address '%s'\n", s ? s : "");
        return false;
    }
    if (a > 0xFFFF) {
        PapilioOS.out().printf("Error: address 0x%lX is above 0xFFFF; this library version reaches the slot and extended tiers only\n", (unsigned long)a);
        return false;
    }
    addr = (uint16_t)a;
    return true;
}

bool ensureBus() {
    if (!wishboneIsInitialized()) {
        PapilioOS.out().println("Error: bus not initialised (call wishboneInit first)");
        return false;
    }
    return true;
}

uint32_t maskFor(int width) {
    return width == 32 ? 0xFFFFFFFFUL : ((1UL << width) - 1);
}

void handleRead(int argc, char** argv) {
    uint16_t addr;
    int width;
    if (!ensureBus() || !parseAddr(argv[1], addr) || !parseWidth(argc, argv, 2, width)) return;
    uint32_t v = 0;
    switch (width) {
        case 8:  v = wishboneRead8(addr); break;
        case 16: v = wishboneRead16(addr); break;
        case 24: v = wishboneRead24(addr); break;
        default: v = wishboneRead32(addr); break;
    }
    PapilioOS.out().printf("0x%04X [%d] = 0x%0*lX (%lu)\n", addr, width, width / 4, (unsigned long)v, (unsigned long)v);
}

void handleWrite(int argc, char** argv) {
    uint16_t addr;
    uint32_t value;
    int width;
    if (!ensureBus() || !parseAddr(argv[1], addr)) return;
    if (!parseNum(argv[2], value)) {
        PapilioOS.out().printf("Error: bad value '%s'\n", argv[2]);
        return;
    }
    if (!parseWidth(argc, argv, 3, width)) return;
    if (value > maskFor(width)) {
        PapilioOS.out().printf("Error: value 0x%lX does not fit in %d bits\n", (unsigned long)value, width);
        return;
    }
    switch (width) {
        case 8:  wishboneWrite8(addr, (uint8_t)value); break;
        case 16: wishboneWrite16(addr, (uint16_t)value); break;
        case 24: wishboneWrite24(addr, value); break;
        default: wishboneWrite32(addr, value); break;
    }
    PapilioOS.out().printf("0x%04X [%d] <= 0x%0*lX\n", addr, width, width / 4, (unsigned long)value);
}

void handleDump(int argc, char** argv) {
    uint16_t addr;
    uint32_t count;
    int width;
    if (!ensureBus() || !parseAddr(argv[1], addr)) return;
    if (!parseNum(argv[2], count) || count < 1 || count > 256) {
        PapilioOS.out().println("Error: count must be 1-256");
        return;
    }
    if (!parseWidth(argc, argv, 3, width)) return;
    const int bytes = width / 8;
    if ((uint32_t)addr + count * bytes > 0x10000UL) {
        PapilioOS.out().println("Error: range runs past 0xFFFF");
        return;
    }
    uint32_t* buf = new uint32_t[count];
    if (!buf) { PapilioOS.out().println("Error: out of memory"); return; }
    if (width == 8) {
        uint8_t* b8 = new uint8_t[count];
        wishboneReadBurst8(addr, b8, (uint16_t)count);
        for (uint32_t i = 0; i < count; i++) buf[i] = b8[i];
        delete[] b8;
    } else if (width == 16) {
        uint16_t* b16 = new uint16_t[count];
        wishboneReadBurst16(addr, b16, (uint16_t)count);
        for (uint32_t i = 0; i < count; i++) buf[i] = b16[i];
        delete[] b16;
    } else if (width == 24) {
        wishboneReadBurst24(addr, buf, (uint16_t)count);
    } else {
        wishboneReadBurst32(addr, buf, (uint16_t)count);
    }
    const int perLine = width == 8 ? 16 : (width == 16 ? 8 : 4);
    for (uint32_t i = 0; i < count; i++) {
        if (i % perLine == 0) PapilioOS.out().printf("%s0x%04X:", i ? "\n" : "", (unsigned)(addr + i * bytes));
        PapilioOS.out().printf(" %0*lX", width / 4, (unsigned long)buf[i]);
    }
    PapilioOS.out().println();
    delete[] buf;
}

void handleReady(int, char**) {
    PapilioOS.out().println(wishboneIsInitialized() ? "bus initialised" : "bus not initialised");
}

}  // namespace

void papilioWishboneBusOSRegister() {
    static bool done = false;
    if (done) return;
    done = true;
    static const PapilioArgSpec readArgs[] = {
        {"addr", PAPILIO_ARG_INT, true, "Address 0-0xFFFF"},
        {"width", PAPILIO_ARG_INT, false, "Bits: 8, 16, 24 or 32 (default 8)"},
    };
    static const PapilioArgSpec writeArgs[] = {
        {"addr", PAPILIO_ARG_INT, true, "Address 0-0xFFFF"},
        {"value", PAPILIO_ARG_INT, true, "Value that fits the width"},
        {"width", PAPILIO_ARG_INT, false, "Bits: 8, 16, 24 or 32 (default 8)"},
    };
    static const PapilioArgSpec dumpArgs[] = {
        {"addr", PAPILIO_ARG_INT, true, "Start address 0-0xFFFF"},
        {"count", PAPILIO_ARG_INT, true, "Number of words, 1-256"},
        {"width", PAPILIO_ARG_INT, false, "Bits: 8, 16, 24 or 32 (default 8)"},
    };
    PapilioOS.registerCommand("wb", "read", handleRead, "Read a bus address: wb read <addr> [width]", readArgs, 2, true);
    PapilioOS.registerCommand("wb", "write", handleWrite, "Write a bus address: wb write <addr> <value> [width]", writeArgs, 3, false);
    PapilioOS.registerCommand("wb", "dump", handleDump, "Burst read as a hex table: wb dump <addr> <count> [width]", dumpArgs, 3, true);
    PapilioOS.registerCommand("wb", "ready", handleReady, "Is the bus initialised", nullptr, 0, true);
}

#endif  // ENABLE_PAPILIO_OS
